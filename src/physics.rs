//! 240 Hz 6-DOF FPV quadcopter physics engine with Betaflight Actual rates,
//! Acro / Horizon / Angle modes, StickTime-inspired aerodynamic inflow damping (climb thrust loss,
//! descent cushion, translational lift, rotor H-force grip), custom Drone Tuning sliders,
//! radio AUX Arm/Mode/Turtle support, solid gate & structure collisions, and post-flight stats.

use crate::config::{AuxBinding, BatteryPack, Config, FlightMode, GameMode, PropWashLevel};
use crate::input::{AuxInputs, FlightControlSource};
use crate::math::{clampf, Quat, Vec3};
use crate::tracks::{
    GateKind, StructureColor, Track, GATE_BANNER_H, GATE_BANNER_HD, GATE_DIVE_HW, GATE_POST_HW, GATE_STILT_HW,
    GATE_TOP_HW,
};

pub const PHYSICS_HZ: f32 = 240.0;
pub const PHYSICS_DT: f32 = 1.0 / PHYSICS_HZ;
/// ~1.80g world-scale planted FPV gravity (matched to 2.8m-4.8m track gate scale & wide FPV FOV
/// so tinywhoops and 5" quads feel crisp, agile, and never floaty while preserving exact hover TWR)
const GRAVITY: f32 = 17.6;
const AIR_RHO: f32 = 1.225;
/// Per-second drag applied while brushing tree canopy tops/upper sides (branch snag feel).
const CANOPY_SNAG_DRAG: f32 = 7.0;
/// Minimum drop height (`6.7 ft = 2.04216 m`) before a ground/roof impact triggers the red hit indicator.
const MIN_GROUND_HIT_DROP_M: f32 = 6.7 * 0.3048;

// Ducted tinywhoop & open-prop aero / propulsion tuning
const WHOOP_EDGE_IDLE_K: f32 = 1.65;
const WHOOP_EDGE_POWER_K: f32 = 1.30;
const WHOOP_AXIAL_IDLE_K: f32 = 0.42;
const WHOOP_AXIAL_K: f32 = 0.85;
/// Shrouded-duct ram-intake momentum drag (`m_dot / m` from 4 cylindrical ducts ingesting air)
const WHOOP_DUCT_LIN: f32 = 0.62;
const WHOOP_DUCT_IDLE: f32 = 0.08;
const WHOOP_FALL_DRAG: f32 = 0.58;
const WHOOP_H_FORCE_K: f32 = 1.95;
const OPEN_H_FORCE_K: f32 = 1.55;
const WHOOP_THR_EXP: f32 = 1.44;
const OPEN_THR_EXP: f32 = 1.38;
const WHOOP_CLIMB_INFLOW: f32 = 0.022;
const WHOOP_PITCH_KNEE_MPS: f32 = 7.2;
const WHOOP_PITCH_SPEED_K: f32 = 0.018;
const WHOOP_YAW_RESP_SCALE: f32 = 0.82;

// Positive-AoA braking flare cushion when opposing horizontal velocity under power
const FLARE_RAM_LIFT_K: f32 = 0.075;

/// Normalized RC stick inputs.
#[derive(Copy, Clone, Debug, Default)]
pub struct StickInput {
    /// Throttle: 0.0 ..= 1.0
    pub throttle: f32,
    /// Yaw: -1.0 (left) ..= +1.0 (right)
    pub yaw: f32,
    /// Pitch: -1.0 (nose up / pull back) ..= +1.0 (nose down / push forward)
    pub pitch: f32,
    /// Roll: -1.0 (left) ..= +1.0 (right)
    pub roll: f32,
}

#[derive(Clone, Debug)]
pub struct QuadState {
    pub pos: Vec3,
    pub vel: Vec3,
    pub rot: Quat,
    /// Body-frame angular velocity (rad/s): x=pitch, y=yaw, z=roll
    pub omega: Vec3,
    /// Smoothed effective motor throttle (0..1)
    pub motor_thr: f32,
    pub on_ground: bool,
    pub inverted: bool,
    pub crashed: bool,
    pub hit_flash: f32,
    pub hit_edge_left: f32,
    pub hit_edge_right: f32,
    pub hit_edge_top: f32,
    pub hit_edge_bottom: f32,
    /// Airborne peak height (meters) tracked since leaving ground or powered climb/hover.
    pub fall_peak_y: f32,
    pub hit_sound_cooldown: f32,
    pub pending_hit_sound: f32,
    pub object_proximity_age: f32,
    pub crash_penalty_cooldown: f32,
    pub prop_wash_phase: f32,
    pub prop_wash_level: f32,
    pub hover_drift_phase: f32,
    pub turtle_cooldown: f32,
    /// Y-position of the last surface the quad rested on (floor or top of an object)
    /// so Crash Flip stays active during the small pivot hop on elevated roofs/crates/tables.
    pub support_y: f32,

    // Object-collision angled wall-slide state
    pub wall_slide: bool,
    pub wall_normal: Vec3,
    pub wall_slide_time: f32,
    pub wall_contact_age: f32,
    pub wall_escape_cooldown: f32,

    // Betaflight arming & mode state
    pub armed: bool,
    pub arm_blocked_throttle: bool,
    pub arm_aux_connected: bool,
    pub turtle_mode: bool,
    pub turtle_active: bool,
    pub turtle_aux_connected: bool,
    pub horizon_smooth: f32,
    pub has_flown: bool,
    pub throttle_pct: u8,

    // Active input mode (Controller vs CardputerZero IMU simplified flight)
    pub control_source: FlightControlSource,
    /// Vertical climb/descend command in IMU simplified mode (-1 descend, 0 auto-hover, +1 climb)
    pub imu_climb_cmd: f32,

    // Battery, thermal & post-flight telemetry
    pub cell_voltage: f32,
    pub min_cell_voltage: f32,
    pub mah_used: f32,
    pub battery_empty: bool,
    pub core_temp_c: f32,
    pub batt_temp_c: f32,
    pub overheated: bool,
    pub disarmed_on_low_battery: bool,
    pub manual_disarmed: bool,
    pub flight_time: f32,
    pub max_speed_kmh: f32,

    // Race / lap state
    pub next_gate: usize,
    pub lap: u32,
    pub lap_time: f32,
    pub last_lap_ms: u32,
    pub lap_started: bool,
    pub race_finished: bool,
    pub race_time: f32,
    pub gate_cooldowns: [f32; 16],

    // Freestyle trick state
    pub score: u32,
    pub combo_text: &'static str,
    pub combo_timer: f32,
    pub flip_accum: f32,
    pub roll_accum: f32,
    pub flip_saw_inverted: bool,
    pub roll_saw_inverted: bool,
    pub inverted_time: f32,
}

impl QuadState {
    pub fn spawn(track: &Track, cfg: &Config) -> Self {
        let start_v = if cfg.battery_pack.is_lihv() || cfg.battery_pack == BatteryPack::Off {
            4.35
        } else {
            4.20
        };
        let start_armed = cfg.aux_arm == AuxBinding::None;
        let half_h = cfg.quad.collision_half_height();
        let seed_phase = (track.start_pos.x * 0.73 + track.start_pos.z * 0.41 + track.start_yaw * 1.17).abs();
        Self {
            pos: Vec3::new(track.start_pos.x, half_h, track.start_pos.z),
            vel: Vec3::ZERO,
            rot: Quat::from_axis_angle(Vec3::UP, track.start_yaw),
            omega: Vec3::ZERO,
            motor_thr: 0.0,
            on_ground: true,
            inverted: false,
            crashed: false,
            hit_flash: 0.0,
            hit_edge_left: 0.0,
            hit_edge_right: 0.0,
            hit_edge_top: 0.0,
            hit_edge_bottom: 0.0,
            fall_peak_y: half_h,
            hit_sound_cooldown: 0.0,
            pending_hit_sound: 0.0,
            object_proximity_age: 10.0,
            crash_penalty_cooldown: 0.0,
            prop_wash_phase: 0.0,
            prop_wash_level: 0.0,
            hover_drift_phase: seed_phase,
            turtle_cooldown: 0.0,
            support_y: half_h,
            wall_slide: false,
            wall_normal: Vec3::ZERO,
            wall_slide_time: 0.0,
            wall_contact_age: 0.0,
            wall_escape_cooldown: 0.0,
            armed: start_armed,
            arm_blocked_throttle: false,
            arm_aux_connected: false,
            turtle_mode: false,
            turtle_active: false,
            turtle_aux_connected: false,
            horizon_smooth: 1.0,
            has_flown: false,
            throttle_pct: 0,
            control_source: FlightControlSource::Controller,
            imu_climb_cmd: 0.0,
            cell_voltage: start_v,
            min_cell_voltage: start_v,
            mah_used: 0.0,
            battery_empty: false,
            core_temp_c: 36.0,
            batt_temp_c: 26.0,
            overheated: false,
            disarmed_on_low_battery: false,
            manual_disarmed: false,
            flight_time: 0.0,
            max_speed_kmh: 0.0,
            next_gate: 0,
            lap: 1,
            lap_time: 0.0,
            last_lap_ms: 0,
            lap_started: false,
            race_finished: false,
            race_time: 0.0,
            gate_cooldowns: [0.0; 16],
            score: 0,
            combo_text: "",
            combo_timer: 0.0,
            flip_accum: 0.0,
            roll_accum: 0.0,
            flip_saw_inverted: false,
            roll_saw_inverted: false,
            inverted_time: 0.0,
        }
    }

    pub fn respawn_at_start(&mut self, track: &Track, cfg: &Config) {
        let best_score = self.score;
        let ctrl_src = self.control_source;
        *self = Self::spawn(track, cfg);
        self.score = best_score;
        self.control_source = ctrl_src;
    }

    pub fn speed_kmh(&self) -> f32 {
        self.vel.len() * 3.6
    }

    /// Read-only rounded core/VTX/ESC temperature in °C for OSD telemetry across all drones.
    #[inline]
    pub fn display_temp_c(&self) -> u8 {
        self.core_temp_c.round().clamp(20.0, 125.0) as u8
    }

    /// Read-only thermal overheat flag.
    #[inline]
    pub fn is_overheated(&self) -> bool {
        self.overheated
    }

    /// True when the active battery pack is in a low-voltage state (`< 3.52V` or depleted).
    #[inline]
    pub fn is_low_battery(&self, cfg: &Config) -> bool {
        cfg.battery_pack != BatteryPack::Off
            && (self.battery_empty
                || self.cell_voltage < 3.52
                || (self.has_flown && self.min_cell_voltage < 3.40 && self.mah_used > 0.0))
    }

    /// Returns true if the quad is upside down, tilted over, crashed, or in turtle mode.
    /// Used to suppress the post-flight / disarm stats card during crash recovery.
    #[cfg(test)]
    #[inline]
    pub fn is_upside_down_or_crashed(&self) -> bool {
        self.inverted
            || self.crashed
            || self.hit_flash > 0.0
            || self.turtle_mode
            || self.rot.basis().1.y < 0.35
    }

    /// True when the end-of-flight stats card should be displayed (only when out of battery).
    pub fn show_post_flight_stats(&self) -> bool {
        self.battery_empty
    }

    /// Consume the peak qualifying collision sound intensity (`0.0..=1.0`) accumulated since last frame.
    #[inline]
    pub fn take_hit_sound(&mut self) -> f32 {
        let v = self.pending_hit_sound;
        self.pending_hit_sound = 0.0;
        v
    }

    fn maybe_record_hit_sound(
        &mut self,
        impact_speed: f32,
        r_y: f32,
        is_ground: bool,
        was_on_ground: bool,
        near_object_repeat: bool,
    ) {
        if impact_speed <= 0.0
            || self.hit_sound_cooldown > 0.0
            || self.turtle_active
            || (!self.armed && impact_speed < 3.5)
        {
            return;
        }
        let near_ground = is_ground || self.on_ground || was_on_ground || self.pos.y <= r_y + 0.45;
        let near_surface = near_ground || near_object_repeat;
        let min_v = if is_ground {
            5.5
        } else if near_surface {
            3.4
        } else {
            1.8
        };
        if impact_speed < min_v {
            return;
        }
        let raw = ((impact_speed - min_v) / (11.5 - min_v)).clamp(0.0, 1.0);
        let mut intensity = 0.22 + 0.78 * raw.sqrt();
        if near_surface {
            intensity *= 0.80;
        }
        self.pending_hit_sound = self.pending_hit_sound.max(intensity.clamp(0.05, 1.0));
        self.hit_sound_cooldown = if near_surface { 0.65 } else { 0.35 };
    }

    /// Apply radio AUX switches / buttons and keyboard flight toggles.
    /// Returns `true` if the quad just transitioned from disarmed to armed.
    pub fn apply_aux(&mut self, aux: AuxInputs, input: StickInput, cfg: &mut Config) -> bool {
        let was_armed = self.armed;
        let was_arm_aux = self.arm_aux_connected;
        let mut just_armed = false;

        // 1. Flight Mode switch / toggle (Acro / Horizon / Angle) — disabled in IMU Simplified mode
        if self.control_source != FlightControlSource::ImuSimplified {
            if let Some(target) = aux.mode_switch {
                if cfg.flight_mode != target {
                    cfg.flight_mode = target;
                    self.combo_text = target.name();
                    self.combo_timer = 0.8;
                }
            } else if aux.mode_toggle {
                cfg.flight_mode = cfg.flight_mode.next();
                self.combo_text = cfg.flight_mode.name();
                self.combo_timer = 0.8;
            }
        }

        // 2. Arm / Disarm switch / toggle with Betaflight throttle-low safety.
        // Note: Betaflight allows arming into Crash Flip (`self.turtle_mode`) regardless of throttle
        // stick position because normal throttle is completely locked out in Crash Flip.
        self.arm_aux_connected = aux.arm_aux_connected;
        if was_arm_aux && !self.arm_aux_connected {
            self.manual_disarmed = false;
        }
        let throttle_safe = input.throttle <= 0.15
            || self.turtle_mode
            || self.control_source == FlightControlSource::ImuSimplified;
        if throttle_safe {
            self.arm_blocked_throttle = false;
        }

        if !self.arm_aux_connected {
            if aux.arm_toggle {
                if self.armed {
                    self.armed = false;
                    self.manual_disarmed = true;
                    self.arm_blocked_throttle = false;
                    self.combo_text = "DISARMED";
                    self.combo_timer = 0.8;
                } else if self.battery_empty && cfg.battery_pack != BatteryPack::Off {
                    // Wait for fresh pack
                } else if !throttle_safe {
                    self.arm_blocked_throttle = true;
                    self.combo_text = "LOWER THROTTLE";
                    self.combo_timer = 1.0;
                } else {
                    self.armed = true;
                    self.manual_disarmed = false;
                    self.arm_blocked_throttle = false;
                    just_armed = true;
                    if self.turtle_mode {
                        self.turtle_active = true;
                        self.combo_text = "CRASH FLIP ARMED";
                        self.combo_timer = 0.9;
                    } else {
                        self.combo_text = "ARMED";
                        self.combo_timer = 0.8;
                    }
                }
            } else if !self.manual_disarmed && !self.battery_empty && !self.armed {
                // Auto-arm on initial launch when no ARM AUX is connected and not manually disarmed
                self.armed = true;
                self.arm_blocked_throttle = false;
                just_armed = true;
            }
        } else {
            let want_arm = if let Some(sw) = aux.arm_switch {
                Some(sw)
            } else if aux.arm_toggle {
                Some(!self.armed)
            } else {
                None
            };

            if let Some(want) = want_arm {
                if want && !self.armed {
                    if self.battery_empty && cfg.battery_pack != BatteryPack::Off {
                        // Wait for fresh pack
                    } else if !throttle_safe {
                        self.arm_blocked_throttle = true;
                    } else {
                        self.armed = true;
                        self.manual_disarmed = false;
                        self.arm_blocked_throttle = false;
                        just_armed = true;
                        if self.turtle_mode {
                            self.turtle_active = true;
                        }
                    }
                } else if !want && self.armed {
                    self.armed = false;
                    self.manual_disarmed = true;
                    self.arm_blocked_throttle = false;
                }
            }
        }

        if was_armed && !self.armed {
            self.turtle_active = false;
            self.disarmed_on_low_battery = self.has_flown && self.is_low_battery(cfg);
        } else if self.armed {
            self.disarmed_on_low_battery = false;
        }

        // 3. Strict Betaflight 4.x Crash Flip (Turtle Mode) safety across ALL control setups:
        // Both engaging AND exiting Crash Flip strictly require disarming first (`!self.armed`).
        // Flipping Crash Flip OFF while armed in Crash Flip keeps normal motors locked out
        // (`turtle_active = true`, `turtle_mode = true`) until the pilot disarms and re-arms.
        let was_aux_turtle = self.turtle_aux_connected;
        self.turtle_aux_connected = aux.turtle_switch.is_some();
        if let Some(on) = aux.turtle_switch {
            if !self.armed {
                self.turtle_mode = on;
            } else if on && !self.turtle_mode {
                self.combo_text = "DISARM FOR CRASH FLIP";
                self.combo_timer = 1.1;
            } else if !on && (self.turtle_mode || self.turtle_active) {
                self.turtle_mode = true;
                self.turtle_active = true;
                self.combo_text = "DISARM TO EXIT TURTLE";
                self.combo_timer = 1.1;
            }
        } else {
            if was_aux_turtle && !self.armed {
                self.turtle_mode = false;
            }
            if aux.turtle_toggle {
                if !self.armed {
                    self.turtle_mode = !self.turtle_mode;
                    self.combo_text = if self.turtle_mode {
                        "CRASH FLIP READY"
                    } else {
                        "CRASH FLIP OFF"
                    };
                    self.combo_timer = 0.8;
                } else if self.turtle_mode || self.turtle_active {
                    self.turtle_mode = true;
                    self.turtle_active = true;
                    self.combo_text = "DISARM TO EXIT TURTLE";
                    self.combo_timer = 1.1;
                } else {
                    self.combo_text = "DISARM FOR CRASH FLIP";
                    self.combo_timer = 1.1;
                }
            }
        }

        just_armed
    }

    /// Betaflight Actual rates formula (single axis): returns target angular rate in rad/s.
    #[inline]
    pub fn betaflight_actual(stick: f32, center_sens: f32, max_rate: f32, expo: f32) -> f32 {
        let s = clampf(stick, -1.0, 1.0);
        let a = s.abs();
        let expof = a * (a.powi(3) * expo + a * (1.0 - expo));
        let deg_s = center_sens * s + (max_rate - center_sens) * expof.copysign(s);
        deg_s * (std::f32::consts::PI / 180.0)
    }

    /// Polar / radial 2D Betaflight Actual rates for the right gimbal `(roll, pitch)`.
    ///
    /// Physical square-gate gimbals, gamepads, and keyboard `K/N/B/M` emit independent
    /// `roll ∈ [-1, 1]` and `pitch ∈ [-1, 1]` (`mag = sqrt(2)` in corners). Circularly clamping
    /// `(roll, pitch)` to unit radius `mag_1 <= 1.0` and evaluating radial Betaflight Actual expo
    /// `expof(mag_1)` preserves 100% identical single-axis response while eliminating the >2.0x
    /// corner rotational-rate spike across all 360° of stick deflection.
    ///
    /// Returns `(roll_rad_s, pitch_rad_s)`.
    #[inline]
    pub fn betaflight_actual_2d(
        roll: f32,
        pitch: f32,
        roll_rates: (f32, f32, f32),
        pitch_rates: (f32, f32, f32),
    ) -> (f32, f32) {
        let (r_c, p_c, mag_1) = Self::clamp_stick_circle(roll, pitch);
        if mag_1 < 1e-6 {
            return (0.0, 0.0);
        }
        let inv_mag = 1.0 / mag_1;
        let expof_r = mag_1 * (mag_1.powi(3) * roll_rates.2 + mag_1 * (1.0 - roll_rates.2));
        let roll_deg_s =
            roll_rates.0 * r_c + (roll_rates.1 - roll_rates.0) * expof_r * (r_c * inv_mag);

        let expof_p = mag_1 * (mag_1.powi(3) * pitch_rates.2 + mag_1 * (1.0 - pitch_rates.2));
        let pitch_deg_s =
            pitch_rates.0 * p_c + (pitch_rates.1 - pitch_rates.0) * expof_p * (p_c * inv_mag);

        let deg_to_rad = std::f32::consts::PI / 180.0;
        (roll_deg_s * deg_to_rad, pitch_deg_s * deg_to_rad)
    }

    /// Circularly clamp square-gate `(roll, pitch)` stick input to unit disc `mag_1 <= 1.0`.
    #[inline]
    fn clamp_stick_circle(roll: f32, pitch: f32) -> (f32, f32, f32) {
        let r = clampf(roll, -1.0, 1.0);
        let p = clampf(pitch, -1.0, 1.0);
        let mag = (r * r + p * p).sqrt();
        if mag > 1.0 {
            (r / mag, p / mag, 1.0)
        } else {
            (r, p, mag)
        }
    }

    /// Gimbal-lock-free 3D shortest-arc attitude error `(err_pitch_rad, err_roll_omega_rad)`
    /// from circularly clamped stick `(r_c, p_c)` with radial deflection `mag_1 <= 1.0`.
    /// Guarantees total 3D tilt angle is strictly `<= max_tilt_rad` even in full gimbal corners.
    #[inline]
    fn shortest_arc_level_err(
        sky_body: Vec3,
        r_c: f32,
        p_c: f32,
        mag_1: f32,
        max_tilt_rad: f32,
        fallback_omega: Vec3,
    ) -> (f32, f32) {
        let desired_sky = if mag_1 > 1e-6 {
            let theta = mag_1 * max_tilt_rad;
            let (sin_t, cos_t) = theta.sin_cos();
            let inv_m = 1.0 / mag_1;
            Vec3::new(-(r_c * inv_m) * sin_t, cos_t, -(p_c * inv_m) * sin_t)
        } else {
            Vec3::UP
        };
        let cross = desired_sky.cross(sky_body);
        let cross_len = (cross.x * cross.x + cross.y * cross.y + cross.z * cross.z).sqrt();
        let dot = clampf(desired_sky.dot(sky_body), -1.0, 1.0);
        let err_angle = dot.acos();
        if cross_len > 1e-4 {
            let scale = err_angle / cross_len;
            (cross.x * scale, cross.z * scale)
        } else if dot < 0.0 {
            if fallback_omega.x.abs() >= fallback_omega.z.abs() {
                let sx = if fallback_omega.x >= 0.0 { 1.0 } else { -1.0 };
                (sx * std::f32::consts::PI, 0.0)
            } else {
                let sz = if fallback_omega.z >= 0.0 { 1.0 } else { -1.0 };
                (0.0, sz * std::f32::consts::PI)
            }
        } else {
            (0.0, 0.0)
        }
    }

    /// Apply immediate rigid-body Coulomb friction impulse on fresh touchdown (`Jt <= mu * Jn`).
    #[inline]
    fn apply_touchdown_friction_impulse(&mut self, impact_vn: f32, is_whoop: bool, is_roof: bool) {
        let horiz_spd = (self.vel.x * self.vel.x + self.vel.z * self.vel.z).sqrt();
        if horiz_spd <= 1e-5 || impact_vn <= 0.15 {
            return;
        }
        let mut mu = if is_roof {
            0.85
        } else if is_whoop {
            1.15
        } else {
            1.25
        };
        if self.inverted {
            mu *= 1.3;
        }
        let scrub = mu * impact_vn;
        let new_spd = (horiz_spd - scrub).max(0.0);
        if new_spd < 0.12 {
            self.vel.x = 0.0;
            self.vel.z = 0.0;
        } else {
            let scale = new_spd / horiz_spd;
            self.vel.x *= scale;
            self.vel.z *= scale;
        }
    }

    /// Apply mass-independent Coulomb + static stiction horizontal ground/roof skid deceleration.
    #[inline]
    fn apply_surface_slide_friction(
        &mut self,
        is_whoop: bool,
        is_roof: bool,
        vertical_lift: f32,
        dt: f32,
    ) {
        let horiz_spd = (self.vel.x * self.vel.x + self.vel.z * self.vel.z).sqrt();
        if horiz_spd <= 1e-5 {
            self.vel.x = 0.0;
            self.vel.z = 0.0;
            return;
        }
        let mut mu = if is_roof {
            0.95
        } else if is_whoop {
            1.28
        } else {
            1.38
        };
        if self.inverted {
            mu *= 1.35;
        }
        if horiz_spd < 0.45 {
            mu *= 1.25; // static stiction bite at low crawl speed
        }
        let normal_f = ((GRAVITY - vertical_lift.max(0.0) * 0.72) / GRAVITY).clamp(0.48, 1.35);
        let decel = (mu * GRAVITY + horiz_spd * 2.4) * normal_f * dt;
        let new_spd = (horiz_spd - decel).max(0.0);
        if new_spd < 0.12 {
            self.vel.x = 0.0;
            self.vel.z = 0.0;
        } else {
            let scale = new_spd / horiz_spd;
            self.vel.x *= scale;
            self.vel.z *= scale;
        }
    }

    /// Betaflight throttle mid + expo curve (flattens sensitivity around `thr_mid`)
    /// with a smooth C1 bottom-stop taper up to 16% stick so low-stick cuts never create a floaty shelf.
    #[inline]
    pub fn apply_throttle_expo(raw: f32, mid_pct: u8, expo_pct: u8) -> f32 {
        let x = clampf(raw, 0.0, 1.0);
        if x <= 0.010 {
            return 0.0;
        }
        let e = (expo_pct as f32 / 100.0).clamp(0.0, 0.80);
        let mid = (mid_pct as f32 / 100.0).clamp(0.20, 0.70);
        let curved = if e < 1e-3 {
            x
        } else if x < mid {
            let u = (x - mid) / mid; // -1..0
            mid + mid * ((1.0 - e) * u + e * u * u * u)
        } else {
            let u = (x - mid) / (1.0 - mid); // 0..1
            mid + (1.0 - mid) * ((1.0 - e) * u + e * u * u * u)
        };
        if x < 0.16 {
            let t = ((x - 0.010) / 0.150).clamp(0.0, 1.0);
            let g = 0.25 * t * (2.0 - t) + 0.75 * t * t * (3.0 - 2.0 * t);
            curved * g
        } else {
            curved
        }
    }

    /// Extract horizontal (XZ) right and forward unit vectors from the quad's basis,
    /// avoiding degeneracy when pitched or rolled steeply.
    #[inline]
    fn horizontal_basis(right: Vec3, forward: Vec3) -> (Vec3, Vec3) {
        let f_sq = forward.x * forward.x + forward.z * forward.z;
        let r_sq = right.x * right.x + right.z * right.z;
        if f_sq >= r_sq && f_sq > 1e-4 {
            let fwd_h = Vec3::new(forward.x, 0.0, forward.z).scale(1.0 / f_sq.sqrt());
            let right_h = Vec3::UP.cross(fwd_h);
            (right_h, fwd_h)
        } else if r_sq > 1e-4 {
            let right_h = Vec3::new(right.x, 0.0, right.z).scale(1.0 / r_sq.sqrt());
            let fwd_h = right_h.cross(Vec3::UP);
            (right_h, fwd_h)
        } else {
            (Vec3::RIGHT, Vec3::FORWARD)
        }
    }

    /// Project a qualifying world-space collision normal onto camera-space screen edges
    /// (`left`, `right`, `top`, `bottom`) scaled by impact strength (`0.0..=1.0`).
    /// Suppressed during Crash Flip (`turtle_active`).
    fn record_directional_hit_indicator(&mut self, normal: Vec3, strength: f32, cam_tilt_deg: u8) {
        if self.turtle_active || strength <= 0.01 {
            return;
        }
        let s = strength.clamp(0.0, 1.0);
        let tilt = -(cam_tilt_deg as f32).to_radians();
        let cam_rot = self.rot.mul(Quat::from_axis_angle(Vec3::RIGHT, tilt)).normalized();
        // Vector pointing from quad toward the impacted obstacle
        let hit_dir_cam = cam_rot.conjugate().rotate(normal.scale(-1.0));
        let planar = (hit_dir_cam.x * hit_dir_cam.x + hit_dir_cam.y * hit_dir_cam.y).sqrt();
        if planar >= 0.22 {
            let ux = hit_dir_cam.x / planar;
            let uy = hit_dir_cam.y / planar;
            let w_left = ((-ux - 0.18).max(0.0) / 0.82).clamp(0.0, 1.0);
            let w_right = ((ux - 0.18).max(0.0) / 0.82).clamp(0.0, 1.0);
            let w_top = ((uy - 0.18).max(0.0) / 0.82).clamp(0.0, 1.0);
            let w_bottom = ((-uy - 0.18).max(0.0) / 0.82).clamp(0.0, 1.0);
            self.hit_edge_left = self.hit_edge_left.max(s * w_left);
            self.hit_edge_right = self.hit_edge_right.max(s * w_right);
            self.hit_edge_top = self.hit_edge_top.max(s * w_top);
            self.hit_edge_bottom = self.hit_edge_bottom.max(s * w_bottom);
        } else {
            let all = 0.65 * s;
            self.hit_edge_left = self.hit_edge_left.max(all);
            self.hit_edge_right = self.hit_edge_right.max(all);
            self.hit_edge_top = self.hit_edge_top.max(all);
            self.hit_edge_bottom = self.hit_edge_bottom.max(all);
        }
        self.hit_flash = self.hit_flash.max((0.10 + 0.18 * s).min(0.28));
    }

    /// Resolve a collision against a solid 3D object (structure face or gate frame).
    /// Side/overhang impacts absorb rebound and enter/refresh the angled wall-slide state
    /// so the drone slowly falls angled towards the ground against the object until grounded,
    /// unless the pilot flies away to regain balance.
    #[allow(clippy::too_many_arguments)]
    fn resolve_object_contact(
        &mut self,
        normal: Vec3,
        quad_hh: f32,
        is_whoop: bool,
        was_on_ground: bool,
        flying_away: bool,
        was_wall_sliding: bool,
        substep_wall_norm: &mut Vec3,
        substep_wall_hits: &mut u32,
        had_object_hit: &mut bool,
        max_impact_speed: &mut f32,
        object_impact_speed: &mut f32,
        cam_tilt_deg: u8,
    ) {
        self.object_proximity_age = 0.0;
        let vn = self.vel.dot(normal);

        // Flat top / roof surface: settle cleanly on top instead of wall-sliding
        if normal.y >= 0.70 {
            if !was_on_ground && vn < -0.15 {
                self.apply_touchdown_friction_impulse(-vn, is_whoop, true);
            }
            if vn < -1.35 {
                *had_object_hit = true;
                *max_impact_speed = max_impact_speed.max(-vn);
                *object_impact_speed = object_impact_speed.max(-vn);
                let drop_height = (self.fall_peak_y - self.pos.y).max(0.0);
                if (drop_height >= MIN_GROUND_HIT_DROP_M && -vn >= 5.0)
                    || (self.armed && self.motor_thr > 0.25 && -vn >= 13.5)
                {
                    let strength = ((-vn - 5.0) / 11.0).clamp(0.18, 1.0);
                    self.record_directional_hit_indicator(normal, strength, cam_tilt_deg);
                }
            }
            if vn < -5.5 {
                self.vel = self.vel.sub(normal.scale(vn * 1.08));
            } else if vn < 0.0 {
                self.vel = self.vel.sub(normal.scale(vn));
            }
            self.apply_surface_slide_friction(is_whoop, true, 0.0, PHYSICS_DT);
            if self.vel.y <= 0.1 {
                self.on_ground = true;
                self.support_y = self.pos.y;
                self.wall_slide = false;
                self.wall_slide_time = 0.0;
                self.flip_accum = 0.0;
                self.roll_accum = 0.0;
                self.flip_saw_inverted = false;
                self.roll_saw_inverted = false;
                self.inverted_time = 0.0;
            }
            return;
        }

        // Underside / ceiling / overhang impact (bridge deck, roof beam, tree canopy bottom, gate top):
        // resolve cleanly without ever latching into a downward wall-slide trap.
        if normal.y <= -0.50 {
            if vn < -0.95 {
                *had_object_hit = true;
                *max_impact_speed = max_impact_speed.max(-vn);
                *object_impact_speed = object_impact_speed.max(-vn);
                if -vn >= 3.2 {
                    let strength = ((-vn - 3.2) / 10.5).clamp(0.15, 1.0);
                    self.record_directional_hit_indicator(normal, strength, cam_tilt_deg);
                }
            }
            if vn < 0.0 {
                self.vel = self.vel.sub(normal.scale(vn));
            }
            return;
        }

        // Side wall / pillar / gate post impact
        if vn < -1.5 || (!was_wall_sliding && vn < -0.80) {
            *had_object_hit = true;
            *max_impact_speed = max_impact_speed.max(-vn);
            *object_impact_speed = object_impact_speed.max(-vn);
            if (!was_wall_sliding && -vn >= 3.2) || (was_wall_sliding && -vn >= 5.5) {
                let strength = ((-vn - 3.2) / 10.5).clamp(0.15, 1.0);
                self.record_directional_hit_indicator(normal, strength, cam_tilt_deg);
            }
        }

        // Absorb inward velocity cleanly so the quad stops against the object instead of tunneling
        if vn < 0.0 {
            self.vel = self.vel.sub(normal.scale(vn));
        }

        // Already grounded at the base of an object: stay grounded rather than starting a wall-slide
        if self.on_ground || self.pos.y <= quad_hh + 0.04 {
            return;
        }

        // Recently escaped a wall or actively flying away: block clipping without re-latching
        // unless slamming hard inward again.
        if (self.wall_escape_cooldown > 0.0 || flying_away) && vn > -3.0 {
            return;
        }

        // Gentle grazing or hovering near an object must never grab and pull the drone downward;
        // only genuine inward impacts enter wall-slide.
        if !was_wall_sliding && vn > -1.0 {
            return;
        }

        // On fresh airborne impact, damp tangential & upward speed so the drone settles into
        // a controlled slide against the object rather than shooting sideways or climbing the wall.
        if !was_wall_sliding && *substep_wall_hits == 0 {
            self.vel.x *= 0.45;
            self.vel.z *= 0.45;
            if self.vel.y > 0.0 {
                self.vel.y *= 0.25;
            }
            self.flip_accum = 0.0;
            self.roll_accum = 0.0;
            self.flip_saw_inverted = false;
            self.roll_saw_inverted = false;
            self.inverted_time = 0.0;
        }

        // Horizontal outward normal pointing away from the object
        let horiz_sq = normal.x * normal.x + normal.z * normal.z;
        if horiz_sq <= 0.04 {
            return;
        }
        let inv = 1.0 / horiz_sq.sqrt();
        let wall_n = Vec3::new(normal.x * inv, 0.0, normal.z * inv);

        *substep_wall_norm = substep_wall_norm.add(wall_n);
        *substep_wall_hits += 1;
    }

    /// Collide oblate quad envelope `(r_xy, r_y)` against a yaw-oriented 3D solid box
    /// (gate posts, solid bottom/top crossbars, top banner, stilts, dive frame beams).
    #[allow(clippy::too_many_arguments)]
    fn collide_oriented_box(
        &mut self,
        center: Vec3,
        ax_x: Vec3,
        ax_z: Vec3,
        hx: f32,
        hy: f32,
        hz: f32,
        r_xy: f32,
        r_y: f32,
        is_whoop: bool,
        was_on_ground: bool,
        flying_away: bool,
        was_wall_sliding: bool,
        substep_wall_norm: &mut Vec3,
        substep_wall_hits: &mut u32,
        had_object_hit: &mut bool,
        max_impact_speed: &mut f32,
        object_impact_speed: &mut f32,
        cam_tilt_deg: u8,
    ) {
        let rel = self.pos.sub(center);
        let lx = rel.dot(ax_x);
        let ly = rel.y;
        let lz = rel.dot(ax_z);
        let ex = hx + r_xy;
        let ey = hy + r_y;
        let ez = hz + r_xy;
        if lx.abs() < ex && ly.abs() < ey && lz.abs() < ez {
            let px = ex - lx.abs();
            let py = ey - ly.abs();
            let pz = ez - lz.abs();
            let normal = if py <= px && py <= pz {
                if ly >= 0.0 {
                    self.pos.y = center.y + ey;
                    Vec3::UP
                } else {
                    self.pos.y = center.y - ey;
                    Vec3::new(0.0, -1.0, 0.0)
                }
            } else if px <= pz {
                let s = if lx >= 0.0 { 1.0 } else { -1.0 };
                let n = ax_x.scale(s);
                self.pos = self.pos.add(n.scale(px));
                n
            } else {
                let s = if lz >= 0.0 { 1.0 } else { -1.0 };
                let n = ax_z.scale(s);
                self.pos = self.pos.add(n.scale(pz));
                n
            };
            self.resolve_object_contact(
                normal,
                r_y,
                is_whoop,
                was_on_ground,
                flying_away,
                was_wall_sliding,
                substep_wall_norm,
                substep_wall_hits,
                had_object_hit,
                max_impact_speed,
                object_impact_speed,
                cam_tilt_deg,
            );
        }
    }

    /// Advance physics by one fixed substep (`PHYSICS_DT`).
    pub fn step(&mut self, input: StickInput, cfg: &mut Config, track: &Track) {
        let dt = PHYSICS_DT;
        let params = cfg.quad.params();
        let is_whoop = cfg.quad.is_ducted();
        let r_xy = cfg.quad.collision_radius_xy();
        let r_y = cfg.quad.collision_half_height();
        let thr_exp = if is_whoop { WHOOP_THR_EXP } else { OPEN_THR_EXP };

        if self.hit_flash > 0.0 {
            self.hit_flash = (self.hit_flash - dt).max(0.0);
        }
        let edge_decay = 3.4 * dt;
        if self.hit_edge_left > 0.0 {
            self.hit_edge_left = (self.hit_edge_left - edge_decay).max(0.0);
        }
        if self.hit_edge_right > 0.0 {
            self.hit_edge_right = (self.hit_edge_right - edge_decay).max(0.0);
        }
        if self.hit_edge_top > 0.0 {
            self.hit_edge_top = (self.hit_edge_top - edge_decay).max(0.0);
        }
        if self.hit_edge_bottom > 0.0 {
            self.hit_edge_bottom = (self.hit_edge_bottom - edge_decay).max(0.0);
        }
        if self.hit_sound_cooldown > 0.0 {
            self.hit_sound_cooldown = (self.hit_sound_cooldown - dt).max(0.0);
        }
        self.object_proximity_age = (self.object_proximity_age + dt).min(10.0);
        if self.crash_penalty_cooldown > 0.0 {
            self.crash_penalty_cooldown = (self.crash_penalty_cooldown - dt).max(0.0);
        }
        if self.combo_timer > 0.0 {
            self.combo_timer = (self.combo_timer - dt).max(0.0);
        }
        if self.turtle_cooldown > 0.0 {
            self.turtle_cooldown = (self.turtle_cooldown - dt).max(0.0);
        }
        if self.wall_escape_cooldown > 0.0 {
            self.wall_escape_cooldown = (self.wall_escape_cooldown - dt).max(0.0);
        }

        let prev_pos = self.pos;
        let batt_on = cfg.battery_pack != BatteryPack::Off;
        let (pack_mah, pack_batt_g, pack_sag) = cfg.battery_pack.specs(&params);

        // Direct physical Drone Tuning values ("The Zone"-style real units, preserving sub-gram battery steps)
        let base_exact_g = params.dry_mass_g + pack_batt_g + cfg.vtx_antenna.weight_delta_g() as f32;
        let user_weight_delta_g = cfg.weight_g as f32 - base_exact_g.round();
        let weight_g = (base_exact_g + user_weight_delta_g).max(15.0);
        let thrust_g = (cfg.thrust_g as f32).max(40.0);
        let ref_auw_g = (params.dry_mass_g + params.ref_batt_g).max(15.0);
        let mass_ratio = (weight_g / ref_auw_g).clamp(0.35, 3.0);
        // Underslung battery inertia: extra pack mass sits below the frame CG, increasing
        // pendulum swing, rotational braking carry, and cornering slide super-linearly.
        let batt_over = (mass_ratio - 1.0).max(0.0);
        let pack_heavy_over = if is_whoop {
            ((pack_batt_g - 11.5) / 11.5).max(0.0)
        } else {
            batt_over
        };
        // Frame-relative battery overload: strapping a 16.9g 680mAh brick onto a 21g Air75 II
        // (0.80x dry frame mass!) overloads frame CG, inertia, thrust efficiency, and propwash
        // much harder than on a stiffer 31g Meteor75 Pro II (0.54x dry mass).
        let batt_overload = if is_whoop {
            ((pack_batt_g / params.dry_mass_g.max(10.0)) - 0.68).max(0.0)
        } else {
            0.0
        };
        // Ultralight 65mm whoop factor (26g Whoop65 = 0.82, 28g Mobula6 HD = 0.45, >=30.5g = 0.0)
        // so 65mm builds feel noticeably nimbler and less weighted in contrast to 75mm builds.
        let light_whoop = if is_whoop {
            ((30.5 - weight_g) / 5.5).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let whoop_weight_scale = (weight_g / 33.0).clamp(0.72, 1.85);
        let inertia_mult = if is_whoop {
            whoop_weight_scale.powf(0.70) * (1.0 + 0.38 * pack_heavy_over + 1.50 * batt_overload)
        } else {
            mass_ratio * (1.0 + 0.90 * batt_over)
        };
        // Absolute tinywhoop disc loading (normalized to a nimble 31g whoop baseline) so heavier
        // 75mm Pro frames & 580/680mAh packs sling noticeably more weight than ultralight 65mm builds.
        let disc_loading = if is_whoop {
            (weight_g / 31.0).clamp(0.65, 2.8)
        } else {
            mass_ratio
        };
        let thrust_ratio = (thrust_g / (params.thrust_g as f32).max(40.0)).clamp(0.35, 3.0);
        let overload_thrust_mult = if is_whoop {
            (1.0 - 0.55 * batt_overload).clamp(0.88, 1.0)
        } else {
            1.0
        };
        // Exact Newtonian max upward acceleration from thrust (g) / weight (g) * g
        let max_accel = (thrust_g / weight_g) * GRAVITY * overload_thrust_mult;
        let eff_motor_tau = (cfg.motor_lag_ms as f32 / 1000.0).clamp(0.005, 0.050);

        // Orientation & body-frame airflow decomposition (computed first so Crash Flip can silence throttle!)
        let (right, up, forward) = self.rot.basis();
        self.inverted = up.y < -0.35;
        if self.crashed && self.armed && !self.on_ground && !self.wall_slide && !self.turtle_active && up.y > 0.6 {
            self.crashed = false;
        }

        // Track ongoing wall-slide contact and release immediately once separated from the object
        if self.wall_slide {
            self.wall_slide_time += dt;
            self.wall_contact_age += dt;
            if self.on_ground || self.wall_contact_age > 0.04 {
                self.wall_slide = false;
                self.wall_slide_time = 0.0;
            }
        }

        let (right_h, fwd_h) = Self::horizontal_basis(right, forward);
        let stick_world = fwd_h.scale(input.pitch).add(right_h.scale(input.roll));
        let stick_mag = (input.pitch * input.pitch + input.roll * input.roll).sqrt();
        let away_cmd = stick_world.dot(self.wall_normal);
        let up_away = up.dot(self.wall_normal);
        let can_fly_away = self.armed && !self.turtle_active && (!self.battery_empty || !batt_on);
        let imu_climb = self.control_source == FlightControlSource::ImuSimplified && self.imu_climb_cmd > 0.10;
        let punch_lift = input.throttle > 0.68 && away_cmd >= -0.20;
        let flying_away = can_fly_away
            && ((input.throttle > 0.20
                && (away_cmd > 0.12
                    || (stick_mag > 0.25 && away_cmd >= -0.10)
                    || up_away > 0.12))
                || punch_lift
                || imu_climb);

        if self.wall_slide && self.wall_slide_time > 0.02 && flying_away {
            self.wall_slide = false;
            self.wall_slide_time = 0.0;
            self.wall_escape_cooldown = 0.50;
            // Peel cleanly off the object surface and un-tip out of the inward wall lean
            // so Acro/Horizon/Angle thrust immediately carries the quad away instead of back in.
            let vn = self.vel.dot(self.wall_normal);
            if vn < 1.85 {
                self.vel = self.vel.add(self.wall_normal.scale(1.85 - vn));
            }
            if self.vel.y < 0.25 {
                self.vel.y = 0.25;
            }
            let away_up = Vec3::new(
                self.wall_normal.x * 0.22,
                0.975,
                self.wall_normal.z * 0.22,
            )
            .normalized();
            let tx = away_up.dot(right);
            let ty = away_up.dot(up);
            let tz = away_up.dot(forward);
            let cl = (tz * tz + tx * tx).sqrt();
            if cl > 1e-4 {
                let err = clampf(ty, -1.0, 1.0).acos();
                let s = (err * 0.65) / cl;
                self.rot = self.rot.integrate_body_omega(Vec3::new(tz * s, 0.0, -tx * s), 1.0);
            }
            self.omega.x = 0.0;
            self.omega.z = 0.0;
        }

        // Strict Betaflight 4.x Crash Flip (Turtle Mode) latch:
        // - Never auto-engages; requires disarming first, enabling Crash Flip, and re-arming.
        // - Once armed in Crash Flip on the ground, `turtle_active` stays latched until disarmed.
        // - Completely locks out normal throttle (`throttle_pct = 0`, `base_thrust = 0.0`) and
        //   drives proportional DShot reverse-prop rotation from circularly clamped roll/pitch stick.
        if !self.armed {
            self.turtle_active = false;
        } else if self.turtle_mode {
            if self.on_ground || self.turtle_active {
                self.turtle_active = true;
            }
        } else {
            self.turtle_active = false;
        }

        let (t_rc, t_pc, flip_mag) = Self::clamp_stick_circle(input.roll, input.pitch);
        let near_support_surface = self.on_ground
            || self.pos.y <= r_y + 0.35
            || (self.pos.y >= self.support_y - 0.25 && self.pos.y <= self.support_y + 0.35);
        const TURTLE_DEADBAND: f32 = 0.14;
        let turtle_cmd = self.turtle_active && flip_mag > TURTLE_DEADBAND;
        let turtle_strength = if turtle_cmd {
            ((flip_mag - TURTLE_DEADBAND) / (1.0 - TURTLE_DEADBAND)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let imu_simplified = self.control_source == FlightControlSource::ImuSimplified;

        // 1. Throttle control:
        //    - Controller mode: Betaflight throttle mid + expo + motor spool lag
        //    - IMU Simplified mode: Automatic hover-hold & smooth vertical velocity control
        //      (stays grounded until Climb is pressed, auto-hovers when released, lands cleanly on Descend)
        let target_thr = if !self.armed || (self.battery_empty && batt_on) {
            0.0
        } else if self.turtle_active {
            0.55 * turtle_strength
        } else if imu_simplified {
            let climb = clampf(self.imu_climb_cmd, -1.0, 1.0);
            if (self.on_ground && climb <= 0.05)
                || (!self.on_ground && climb < -0.1 && self.pos.y <= r_y + 0.28 && self.vel.y <= 0.25)
            {
                0.0
            } else {
                let up_y_eff = up.y.clamp(0.55, 1.0);
                let sag_est = if batt_on {
                    (self.cell_voltage / 4.15).clamp(0.72, 1.03)
                } else {
                    1.0
                };
                let idle_a = params.idle_accel / mass_ratio;
                let needed_curve = ((GRAVITY / (sag_est * up_y_eff) - idle_a).max(0.5) / max_accel).clamp(0.05, 0.90);
                let hover_thr = needed_curve.powf(1.0 / thr_exp);
                let target_vy = if climb > 0.05 {
                    3.2 * climb
                } else if climb < -0.05 {
                    let h_agl = (self.pos.y - r_y).max(0.0);
                    let flare = (h_agl / 0.85).clamp(0.45, 1.0);
                    let sink_spd = (3.6 + 1.4 * ((weight_g - 26.0) / 14.0).clamp(0.0, 1.4)) * flare;
                    sink_spd * climb
                } else {
                    0.0
                };
                let vy_err = target_vy - self.vel.y;
                clampf(hover_thr + vy_err * 0.085, 0.06, 0.92)
            }
        } else {
            Self::apply_throttle_expo(input.throttle, cfg.thr_mid, cfg.thr_expo)
        };

        self.throttle_pct = if self.turtle_active {
            0
        } else if imu_simplified {
            (clampf(target_thr, 0.0, 1.0) * 100.0).round() as u8
        } else {
            (clampf(input.throttle, 0.0, 1.0) * 100.0).round() as u8
        };

        // DShot Damped Light active regenerative braking spools props down crisply on throttle chop
        let eff_tau = if target_thr < self.motor_thr {
            eff_motor_tau * 0.38
        } else {
            eff_motor_tau
        };
        let alpha = dt / (eff_tau + dt);
        self.motor_thr += (target_thr - self.motor_thr) * alpha;
        if (target_thr <= 0.008 || !self.armed || (self.turtle_active && !turtle_cmd))
            && self.motor_thr < 0.015
        {
            self.motor_thr = 0.0;
        }

        // 2. Thermal simulation, Vbat sag & battery depletion (LiHV 4.35V -> 3.30V for Lava II packs)
        //    Propulsion & Vbat Audit:
        //    - Vbat Sag Compensation: Disabled / not active (`sag_factor = (cell_voltage / 4.15).clamp(0.72, 1.03)`
        //      naturally reduces motor thrust & rotational authority as cell voltage sags).
        //    - Thrust Linearization: Disabled / non-linear (`thr_curve = motor_thr.powf(thr_exp)` with
        //      `WHOOP_THR_EXP = 1.44`, `OPEN_THR_EXP = 1.38` on top of Betaflight throttle mid + expo).
        let twr_est = ((thrust_g * overload_thrust_mult) / weight_g).max(1.5);
        let hover_motor_est = (1.0 / twr_est).powf(1.0 / thr_exp).clamp(0.14, 0.42);
        let cut_floor = 0.04;
        let active_span = (hover_motor_est * 0.88 - cut_floor).max(0.08);
        let raw_prop = ((self.motor_thr - cut_floor) / active_span).clamp(0.0, 1.0);
        let active_prop = raw_prop * raw_prop * (3.0 - 2.0 * raw_prop);
        // Sub-hover descent depth (`0.0` at/above hover, `1.0` at 0% throttle) scaled for tilt and sag
        // so chopping throttle out of pitched/banked flight immediately sheds float while leaving
        // steady upright hover and powered banked turns untouched.
        let sag_est_cut = if batt_on {
            (self.cell_voltage / 4.15).clamp(0.72, 1.03)
        } else {
            1.0
        };
        let level_motor_est = (1.0 / (twr_est * sag_est_cut * up.y.clamp(0.65, 1.0)).max(1.15))
            .powf(1.0 / thr_exp)
            .clamp(hover_motor_est, 0.52);
        let cut_ref = (level_motor_est * 0.90).max(0.12);
        let hover_frac = (self.motor_thr / cut_ref).clamp(0.0, 1.0);
        let raw_cut = 1.0 - hover_frac;
        let cut_depth = raw_cut * (0.72 + 0.28 * raw_cut);
        let active_prop_est = active_prop;
        let airflow_cool = if self.on_ground {
            active_prop_est * 2.5
        } else {
            (self.vel.len() * 2.2 + active_prop_est * 5.0).min(40.0)
        };
        let target_core = (25.0
            + cfg.vtx_power.idle_heat_c()
            + if self.armed && !self.turtle_active {
                8.0 + 48.0 * self.motor_thr.powf(2.1)
            } else {
                0.0
            }
            - airflow_cool)
            .clamp(24.0, 115.0);
        let tau_core = if target_core > self.core_temp_c { 11.0 } else { 14.0 };
        self.core_temp_c += (target_core - self.core_temp_c) * (dt / (tau_core + dt));

        let target_batt = (25.0
            + if self.armed {
                30.0 * self.motor_thr * self.motor_thr
            } else {
                0.0
            }
            + 0.16 * (self.core_temp_c - 25.0).max(0.0)
            - if self.on_ground {
                0.0
            } else {
                (self.vel.len() * 0.55).min(12.0)
            })
            .clamp(22.0, 85.0);
        self.batt_temp_c += (target_batt - self.batt_temp_c) * (dt / (18.0 + dt));

        if !self.overheated && self.core_temp_c >= 86.0 {
            self.overheated = true;
            self.combo_text = "OVERHEAT!";
            self.combo_timer = 1.4;
        } else if self.overheated && self.core_temp_c <= 80.0 {
            self.overheated = false;
        }

        if batt_on {
            let draw_active = self.armed && !self.battery_empty;
            let idle_amps = cfg.vtx_power.idle_amps();
            let thermal_loss = 1.0 + 0.18 * ((self.core_temp_c - 82.0) / 25.0).clamp(0.0, 1.0);
            let amps = if draw_active {
                let high_thr_surge = if self.motor_thr > 0.72 {
                    1.0 + 0.30 * ((self.motor_thr - 0.72) / 0.28).powi(2)
                } else {
                    1.0
                };
                (idle_amps
                    + (0.65
                        + params.full_amp
                            * thrust_ratio
                            * self.motor_thr
                            * self.motor_thr
                            * high_thr_surge)
                        * mass_ratio.sqrt())
                    * thermal_loss
            } else {
                idle_amps * thermal_loss
            };
            if !self.battery_empty {
                self.mah_used += amps * (dt / 3.6);
            }
            let soc = (1.0 - self.mah_used / pack_mah).clamp(0.0, 1.0);
            let full_v = if cfg.battery_pack.is_lihv() { 4.35 } else { 4.20 };
            let resting = 3.30 + (full_v - 3.30) * soc;
            let thermal_sag = ((self.core_temp_c - 84.0).max(0.0) * 0.010).min(0.26);
            let sag = if draw_active {
                pack_sag * self.motor_thr * self.motor_thr + thermal_sag
            } else {
                0.0
            };
            self.cell_voltage = (resting - sag).max(3.0);
            if self.armed && self.cell_voltage < self.min_cell_voltage {
                self.min_cell_voltage = self.cell_voltage;
            }
            if soc <= 0.0 {
                self.disarmed_on_low_battery = self.has_flown || self.mah_used > 1.0;
                self.battery_empty = true;
                self.armed = false;
            }
        } else {
            self.cell_voltage = 4.35;
            self.battery_empty = false;
        }

        if self.armed {
            if self.arm_aux_connected || self.has_flown {
                self.flight_time += dt;
            }
            let spd = self.speed_kmh();
            if spd > self.max_speed_kmh {
                self.max_speed_kmh = spd;
            }
            if !self.on_ground && self.pos.y > r_y + 0.25 && !self.turtle_active {
                self.has_flown = true;
            }
        }

        let v_up = self.vel.dot(up);
        let v_right = self.vel.dot(right);
        let v_fwd = self.vel.dot(forward);
        let edge_sq = v_right * v_right + v_fwd * v_fwd;
        let edge_speed = edge_sq.sqrt();

        // Rotor disc geometry for Cheeseman-Bennett ground effect, Glauert inflow, and H-force
        let prop_r = cfg.quad.prop_radius_m();
        let disc_area = 4.0 * std::f32::consts::PI * prop_r * prop_r;
        let mass_kg = weight_g * 0.001;

        // Compute static + aerodynamic thrust (Cheeseman-Bennett ground effect, climb inflow, VRS, Glauert ETL)
        let thr_curve = self.motor_thr.powf(thr_exp);
        let sag_factor = if batt_on {
            (self.cell_voltage / 4.15).clamp(0.72, 1.03)
        } else {
            1.0
        };
        let ge = if up.y > 0.20 {
            let h = (self.pos.y - r_y).max(0.0);
            let r_eff = 2.0 * prop_r;
            if h < r_eff * 6.0 {
                let hh = h.max(0.5 * r_eff);
                let x = r_eff / (4.0 * hh);
                let ige = (1.0 / (1.0 - x * x).max(0.85)).min(1.10);
                1.0 + (ige - 1.0) * up.y / (1.0 + edge_sq / 36.0)
            } else {
                1.0
            }
        } else {
            1.0
        };
        // Betaflight airmode idle: props only produce static idle lift once the pilot is actually
        // feeding throttle. At 0% stick the props freewheel in the oncoming airflow (zero net
        // lift), so zero-throttle drops & throws fall with the quad's full weight instead of
        // hanging on phantom idle thrust (or being pushed sideways when banked/inverted).
        let idle_thrust_est = if !self.armed || self.turtle_active {
            0.0
        } else {
            (params.idle_accel / mass_ratio) * sag_factor * ge * active_prop
        };
        let thermal_thrust_mult = 1.0 - 0.18 * ((self.core_temp_c - 88.0) / 22.0).clamp(0.0, 1.0);
        let base_thrust = if !self.armed || self.turtle_active {
            0.0
        } else {
            (idle_thrust_est + max_accel * thr_curve * sag_factor * ge) * thermal_thrust_mult
        };

        // First-principles Glauert induced velocity & blade-element axial inflow + Vortex Ring State
        // (derived from real SI units matching WebFPV plant.c; zero artificial descent parachute float).
        let base_thrust_n = mass_kg * (base_thrust * (9.80665 / GRAVITY));
        let vh_base = (base_thrust_n / (2.0 * AIR_RHO * disc_area)).max(0.0).sqrt();
        let vi_base = if vh_base > 1e-4 && edge_speed > 1e-4 {
            let x = edge_speed / vh_base;
            let x2 = x * x;
            let y2 = 2.0 / ((x2 * x2 + 4.0).sqrt() + x2);
            vh_base * y2.sqrt()
        } else {
            vh_base
        };

        let climb_inflow = if is_whoop { WHOOP_CLIMB_INFLOW } else { 0.028 };
        let pitch_sat = if is_whoop { WHOOP_PITCH_SPEED_K } else { 0.0 };
        let eff_climb_v = v_up.max(0.0);
        let climb_loss = if eff_climb_v > 0.0 {
            let knee = (eff_climb_v - WHOOP_PITCH_KNEE_MPS).max(0.0);
            1.0 / (1.0 + eff_climb_v * climb_inflow + knee * knee * pitch_sat)
        } else {
            1.0
        };
        let descent_vrs = if v_up < 0.0 && up.y > 0.10 && vh_base > 0.5 {
            let sink_ratio = (-v_up) / vh_base;
            let vrs_flush = 1.0 / (1.0 + (edge_speed / vh_base.max(1.2)).powi(2));
            if sink_ratio <= 0.35 {
                // Shallow windmill-brake efficiency gain (zero when dipping below hover)
                1.0 + 0.025 * (1.0 - cut_depth) * (sink_ratio / 0.35)
            } else {
                // Vortex Ring State thrust dip in steep vertical descent, flushed by edgewise speed
                let k = ((sink_ratio - 0.35) / 0.65).clamp(0.0, 1.0);
                1.0 - 0.08 * k * vrs_flush
            }
        } else {
            1.0
        };
        let raw_inflow = climb_loss * descent_vrs;
        let inflow_factor = 1.0 + active_prop * (raw_inflow - 1.0);
        // Subtle Glauert Effective Translational Lift (no bank-angle inflation)
        let etl_frac = if vh_base > 0.3 {
            ((vh_base - vi_base) / (vh_base * 1.45)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let trans_lift = 1.0 + active_prop * (if is_whoop { 0.055 } else { 0.075 }) * etl_frac;

        // Smooth prop wash buildup: vertical descent into own wake + opposing-underside braking washout
        // (clean sideways/backwards edgewise crossflow in a sideways throw or trippy spin clears propwash!)
        let wash_overload = if is_whoop {
            1.0 + 4.0 * batt_overload + 0.35 * pack_heavy_over
        } else {
            1.0
        };
        let target_wash = match cfg.prop_wash {
            PropWashLevel::Off => 0.0,
            PropWashLevel::Stock | PropWashLevel::Max => {
                if self.armed && !self.on_ground && !self.turtle_active {
                    let descent_wash = if v_up < -0.6 && up.y > 0.25 {
                        let sink_f = ((-v_up - 0.6) / 6.0).clamp(0.0, 1.0);
                        let clear_f = 1.0 / (1.0 + edge_speed * 0.32);
                        sink_f * clear_f
                    } else {
                        0.0
                    };
                    let speed_now = self.vel.len();
                    let catch_wash = if speed_now > 2.6 && self.motor_thr > 0.22 {
                        let oppose = (-self.vel.dot(up) / speed_now).clamp(0.0, 1.0);
                        let opp_f = ((oppose - 0.30) / 0.52).clamp(0.0, 1.0);
                        let spd_f = ((speed_now - 2.6) / 7.0).clamp(0.0, 1.0);
                        opp_f
                            * spd_f
                            * (0.35 + 0.65 * self.motor_thr)
                            * disc_loading.clamp(0.8, 1.65)
                            * 0.80
                            * wash_overload
                    } else {
                        0.0
                    };
                    descent_wash.max(catch_wash).min(1.0)
                } else {
                    0.0
                }
            }
        };
        let wash_alpha = (dt / 0.20).min(1.0);
        self.prop_wash_level += (target_wash - self.prop_wash_level) * wash_alpha;
        let (wash_loss_coeff, wash_shake_coeff) = match cfg.prop_wash {
            PropWashLevel::Off => (0.0, 0.0),
            PropWashLevel::Stock => (0.09, 0.26),
            PropWashLevel::Max => (0.18, 0.52),
        };
        let wash_thrust_mult = 1.0 - self.prop_wash_level * wash_loss_coeff;

        let aero_thrust = base_thrust * inflow_factor * trans_lift * wash_thrust_mult;
        let vertical_lift = up.y * aero_thrust;
        let pinned_on_ground =
            self.on_ground && !turtle_cmd && (!self.armed || self.turtle_active || up.y < 0.25 || vertical_lift <= GRAVITY * 1.04);

        // 4. Rotational control (Acro / Horizon / Angle / Grounded Yaw / Turtle)
        let (roll_center, roll_max, roll_expo) = cfg.roll_rates.as_f32();
        let (pitch_center, pitch_max, pitch_expo) = cfg.pitch_rates.as_f32();
        let (yaw_center, yaw_max, yaw_expo) = cfg.yaw_rates.as_f32();

        if turtle_cmd {
            if self.turtle_cooldown <= 0.0 {
                self.combo_text = "CRASH FLIP";
                self.combo_timer = 0.8;
                self.turtle_cooldown = 0.7;
            }
            let spool = (self.motor_thr / 0.55).clamp(0.15, 1.0);
            let auth = (thrust_ratio / mass_ratio.sqrt()).clamp(0.75, 1.35);
            if near_support_surface {
                // Small physical pivot clearance while resting on floor/roof (never rockets upward)
                if self.on_ground && turtle_strength > 0.22 && spool > 0.30 {
                    let pivot_vy = (0.74 * turtle_strength * (1.0 - up.y.abs() * 0.35)).min(0.80);
                    self.vel.y = self.vel.y.max(pivot_vy);
                }
                // Reverse props drive torque in the commanded direction even past upright,
                // so holding roll/pitch too long over-flips back upside down.
                let max_flip = (if is_whoop { 10.8 } else { 9.8 }) * auth * turtle_strength * spool;
                let target_omega = Vec3::new(
                    (t_pc / flip_mag) * max_flip,
                    0.0,
                    -(t_rc / flip_mag) * max_flip,
                );
                let rot_alpha = (16.5 * dt).min(1.0);
                self.omega = self.omega.add(target_omega.sub(self.omega).scale(rot_alpha));
                self.rot = self.rot.integrate_body_omega(self.omega, dt);
            } else {
                // Mid-air in turtle mode: weak air-only reverse torque, zero upward lift
                let max_flip = 4.5 * turtle_strength * spool;
                let target_omega = Vec3::new(
                    (t_pc / flip_mag) * max_flip,
                    0.0,
                    -(t_rc / flip_mag) * max_flip,
                );
                let rot_alpha = (9.0 * dt).min(1.0);
                self.omega = self.omega.add(target_omega.sub(self.omega).scale(rot_alpha));
                self.rot = self.rot.integrate_body_omega(self.omega, dt);
            }
        } else if self.turtle_active && !self.on_ground {
            // Stick released mid-air in turtle mode: free rigid-body coasting with light air damping
            // (no artificial self-leveling PID).
            let damp = (1.0 - 3.2 * dt).max(0.0);
            self.omega = self.omega.scale(damp);
            self.rot = self.rot.integrate_body_omega(self.omega, dt);
        } else if pinned_on_ground {
            let target_up = if up.y >= 0.0 { 1.0f32 } else { -1.0f32 };
            let cur_pitch = clampf(-forward.y * target_up, -1.0, 1.0).asin();
            let cur_roll = clampf(-right.y * target_up, -1.0, 1.0).asin();

            if self.turtle_active {
                // Ground-contact gravity settling toward whichever face the quad leans toward,
                // carrying blip momentum naturally instead of snapping flat immediately.
                let gravity_omega = Vec3::new(-cur_pitch * 9.5, 0.0, cur_roll * 9.5);
                let settle_alpha = (11.0 * dt).min(1.0);
                self.omega = self.omega.add(gravity_omega.sub(self.omega).scale(settle_alpha));
                self.rot = self.rot.integrate_body_omega(self.omega, dt);
            } else {
                let yaw_rate = if self.armed && up.y >= 0.25 {
                    Self::betaflight_actual(input.yaw, yaw_center, yaw_max * 0.85, yaw_expo)
                } else {
                    0.0
                };

                let ground_omega = Vec3::new(-cur_pitch * 18.0, yaw_rate, cur_roll * 18.0);
                self.rot = self.rot.integrate_body_omega(ground_omega, dt);
                self.omega = Vec3::new(0.0, yaw_rate, 0.0);
            }
        } else if self.wall_slide {
            // Angled towards the ground against the object: lean `up` into `-wall_normal`
            // so the wall-facing side tips downward until grounded (unless flying away).
            let tilt_rad = ((cfg.camera_tilt_deg as f32) + 23.0).clamp(42.0, 56.0).to_radians();
            let (sin_t, cos_t) = tilt_rad.sin_cos();
            let target_up = Vec3::new(
                -self.wall_normal.x * sin_t,
                cos_t,
                -self.wall_normal.z * sin_t,
            )
            .normalized();

            let tx = target_up.dot(right);
            let ty = target_up.dot(up);
            let tz = target_up.dot(forward);
            let cross_len = (tz * tz + tx * tx).sqrt();
            let err_angle = clampf(ty, -1.0, 1.0).acos();
            let (err_x, err_z) = if cross_len > 1e-4 {
                let s = err_angle / cross_len;
                (tz * s, -tx * s)
            } else if ty < 0.0 {
                (std::f32::consts::PI, 0.0)
            } else {
                (0.0, 0.0)
            };

            let yaw_cmd = if self.armed && !self.turtle_active {
                Self::betaflight_actual(input.yaw, yaw_center * 0.75, yaw_max * 0.65, yaw_expo)
            } else {
                0.0
            };

            let target_omega = Vec3::new(
                clampf(err_x * 6.0, -5.5, 5.5),
                yaw_cmd,
                clampf(err_z * 6.0, -5.5, 5.5),
            );
            let rot_alpha = (14.0 * dt).min(1.0);
            self.omega = self.omega.add(target_omega.sub(self.omega).scale(rot_alpha));
            self.rot = self.rot.integrate_body_omega(self.omega, dt);
        } else if imu_simplified {
            // Simplified CardputerZero IMU flight: always self-levels (capped at 38 deg total tilt
            // via circular clamping + 3D shortest-arc attitude error) with smooth yaw.
            let sky_body = Vec3::new(right.y, up.y, forward.y);
            let (r_c, p_c, mag_1) = Self::clamp_stick_circle(input.roll, input.pitch);
            let (err_x, err_z) = Self::shortest_arc_level_err(
                sky_body,
                r_c,
                p_c,
                mag_1,
                38.0_f32.to_radians(),
                self.omega,
            );
            let target_omega = Vec3::new(
                clampf(err_x * 8.0, -6.5, 6.5),
                clampf(input.yaw, -1.0, 1.0) * 145.0_f32.to_radians(),
                clampf(err_z * 8.0, -6.5, 6.5),
            );
            let rot_alpha = (18.0 * dt).min(1.0);
            self.omega = self.omega.add(target_omega.sub(self.omega).scale(rot_alpha));
            self.rot = self.rot.integrate_body_omega(self.omega, dt);
        } else {
            let (roll_rate, pitch_rate) = Self::betaflight_actual_2d(
                input.roll,
                input.pitch,
                (roll_center, roll_max, roll_expo),
                (pitch_center, pitch_max, pitch_expo),
            );
            let acro_omega = Vec3::new(
                pitch_rate,
                Self::betaflight_actual(input.yaw, yaw_center, yaw_max, yaw_expo),
                -roll_rate,
            );
            let (r_c, p_c, mag_1) = Self::clamp_stick_circle(input.roll, input.pitch);
            let sky_body = Vec3::new(right.y, up.y, forward.y);

            let (mut target_omega, acro_wander_scale) = match cfg.flight_mode {
                FlightMode::Acro => (acro_omega, 1.0),
                FlightMode::Angle => {
                    // Strict Betaflight ANGLE mode: circularly clamped 3D shortest-arc tilt (<= 55 deg, never flips)
                    let (err_x, err_z) = Self::shortest_arc_level_err(
                        sky_body,
                        r_c,
                        p_c,
                        mag_1,
                        55.0_f32.to_radians(),
                        self.omega,
                    );
                    (
                        Vec3::new(
                            clampf(err_x * 8.5, -7.5, 7.5),
                            Self::betaflight_actual(input.yaw, yaw_center, yaw_max * 0.92, yaw_expo),
                            clampf(err_z * 8.5, -7.5, 7.5),
                        ),
                        0.0,
                    )
                }
                FlightMode::Horizon => {
                    // Verified Betaflight HORIZON mode (`pidLevel` crossfade + radial stick deflection `mag_1`
                    // + asymmetric PT1 smoothing + gimbal-lock-free 3D shortest-arc `desired_sky x sky`).
                    let def = mag_1;
                    let t = clampf((def - 0.15) / 0.60, 0.0, 1.0); // 0.0 at <=15%, 1.0 at >=75% radial stick
                    let raw_s = 1.0 - t * t;
                    let smooth_alpha = dt / (0.12 + dt);
                    let pt1_s = self.horizon_smooth + (raw_s - self.horizon_smooth) * smooth_alpha;
                    let level_s = raw_s.min(pt1_s);
                    self.horizon_smooth = level_s;

                    let (err_x, err_z) = Self::shortest_arc_level_err(
                        sky_body,
                        r_c,
                        p_c,
                        mag_1,
                        65.0_f32.to_radians(),
                        self.omega,
                    );
                    let angle_omega_x = clampf(err_x * 6.2, -7.5, 7.5);
                    let angle_omega_z = clampf(err_z * 6.2, -7.5, 7.5);

                    (
                        Vec3::new(
                            acro_omega.x * (1.0 - level_s) + angle_omega_x * level_s,
                            acro_omega.y,
                            acro_omega.z * (1.0 - level_s) + angle_omega_z * level_s,
                        ),
                        1.0 - level_s,
                    )
                }
            };

            // Subtle Acro hover attitude micro-wander from recirculating rotor inflow & air currents
            // (fades out completely at speed or when Horizon/Angle self-leveling is engaged)
            if self.armed && !self.on_ground && acro_wander_scale > 0.01 {
                let horiz_spd = (self.vel.x * self.vel.x + self.vel.z * self.vel.z).sqrt();
                let rot_hover_env = (1.0 - (horiz_spd / 3.8).min(1.0)).powi(2)
                    * active_prop
                    * up.y.clamp(0.0, 1.0)
                    * acro_wander_scale;
                if rot_hover_env > 1e-3 {
                    let p = self.hover_drift_phase;
                    let w_scale = rot_hover_env * if is_whoop { 0.042 } else { 0.028 } / mass_ratio.powf(0.30);
                    target_omega.x += (0.65 * (p * 0.61 + 0.4).sin() + 0.35 * (p * 1.73 - 0.9).cos()) * w_scale;
                    target_omega.y += (0.55 * (p * 0.47 + 1.7).cos() + 0.45 * (p * 1.29).sin()) * w_scale * 0.75;
                    target_omega.z += (0.65 * (p * 0.71 - 0.5).cos() + 0.35 * (p * 1.97 + 0.8).sin()) * w_scale;
                }
            }

            let motor_resp_scale =
                (params.motor_lag_ms as f32 / (cfg.motor_lag_ms as f32).max(5.0)).clamp(0.4, 2.5);
            let base_rot_resp = if is_whoop { 44.0 + 5.0 * light_whoop } else { 36.0 };
            // Throttle-cut Airmode headroom + underslung heavy-battery rotational inertia:
            // chopping throttle reduces differential prop torque, and heavy 580/680mAh packs add
            // real angular momentum when stopping fast snap turns / flips (`decel_scale`).
            let thr_auth = if is_whoop {
                0.65 + 0.35 * (self.motor_thr / 0.38).clamp(0.0, 1.0)
            } else {
                0.72 + 0.28 * (self.motor_thr / 0.38).clamp(0.0, 1.0)
            };
            let inertia_div = inertia_mult.powf(0.78)
                * if is_whoop {
                    disc_loading.powf(0.24) * (1.0 + 1.10 * batt_overload)
                } else {
                    1.0
                };
            if !self.armed {
                target_omega = Vec3::ZERO;
            }
            let rot_resp_rp = if self.armed {
                (base_rot_resp * motor_resp_scale.sqrt() * thr_auth * sag_factor.sqrt()) / inertia_div
            } else {
                0.65
            };
            let rot_resp_yaw = if self.armed {
                rot_resp_rp * if is_whoop { WHOOP_YAW_RESP_SCALE } else { 0.85 }
            } else {
                0.65
            };
            let decel_mult = if self.armed {
                ((0.90 + 0.05 * light_whoop)
                    / (inertia_mult.powf(0.58)
                        * disc_loading.powf(0.22)
                        * (1.0 + 0.90 * batt_overload)))
                .clamp(0.42, 0.96)
            } else {
                1.0
            };
            let step_axis = |cur: f32, tgt: f32, resp: f32| -> f32 {
                let braking = cur.abs() > 0.35 && tgt * cur < cur * cur * 0.75;
                let eff_resp = if braking { resp * decel_mult } else { resp };
                cur + (tgt - cur) * (eff_resp * dt).min(1.0)
            };
            self.omega.x = step_axis(self.omega.x, target_omega.x, rot_resp_rp);
            self.omega.y = step_axis(self.omega.y, target_omega.y, rot_resp_yaw);
            self.omega.z = step_axis(self.omega.z, target_omega.z, rot_resp_rp);

            // Prop wash high-frequency micro-shudder (tinywhoop ~38 Hz)
            if self.prop_wash_level > 0.05 && wash_shake_coeff > 0.0 {
                self.prop_wash_phase += dt * 235.0;
                let amp = self.prop_wash_level
                    * wash_shake_coeff
                    * wash_overload
                    * (0.4 + 0.6 * self.motor_thr);
                self.omega.x += self.prop_wash_phase.sin() * amp;
                self.omega.z += (self.prop_wash_phase * 1.31).cos() * amp * 1.2;
            }

            // Overloaded underslung battery pendulum sway during fast Acro turns/sweeps
            if cfg.flight_mode == FlightMode::Acro
                && batt_overload > 0.02
                && self.armed
                && !self.on_ground
                && !self.turtle_active
                && edge_speed > 3.0
            {
                let spd_f = ((edge_speed - 3.0) / 8.0).clamp(0.0, 1.0);
                let sway_amp = (batt_overload * spd_f * (0.30 + 0.70 * self.motor_thr) * 2.5).min(0.35);
                let p = self.hover_drift_phase * 2.3 + self.flight_time * 9.5;
                self.omega.x += p.sin() * sway_amp * dt * 8.0;
                self.omega.z += (p * 1.27 + 0.9).cos() * sway_amp * dt * 8.0;
            }

            if self.armed || !self.on_ground {
                self.rot = self.rot.integrate_body_omega(self.omega, dt);
            }
        }

        // 5. Linear Forces: Thrust + Aerodynamic Body Drag + In-Plane Rotor Grip + Hover Drift + Gravity
        if self.wall_slide {
            // Slowly fall against the object with wall-scrape drag while actively touching,
            // without magnetically pulling the drone back into the wall once separated.
            let target_fall = if self.armed && !self.turtle_active {
                2.6 - 0.9 * self.motor_thr.clamp(0.0, 1.0)
            } else {
                4.2
            };
            let fall_rate = if self.vel.y > 0.0 { 9.0 } else { 5.5 };
            self.vel.y += (-target_fall - self.vel.y) * (fall_rate * dt).min(1.0);

            let vn = self.vel.dot(self.wall_normal);
            let v_horiz = Vec3::new(self.vel.x, 0.0, self.vel.z);
            let v_tan = v_horiz.sub(self.wall_normal.scale(vn));
            let hold_vn = if self.wall_contact_age < 0.015 { -0.06 } else { 0.0 };
            let new_vn = vn + (hold_vn - vn) * (8.0 * dt).min(1.0);
            let new_v_tan = v_tan.scale((1.0 - 6.0 * dt).max(0.0));
            let new_horiz = new_v_tan.add(self.wall_normal.scale(new_vn));
            self.vel.x = new_horiz.x;
            self.vel.z = new_horiz.z;
            self.pos = self.pos.add(self.vel.scale(dt));
        } else {
            let (right_now, up_now, fwd_now) = self.rot.basis();
            let thrust_mag = if pinned_on_ground { 0.0 } else { aero_thrust };

            let mut thrust_accel = up_now.scale(thrust_mag);
            // Surface drag resistance while ducts/skids are still touching the ground under marginal lift
            // prevents pitching forward at partial throttle from skating like a hovercraft.
            if self.on_ground && !turtle_cmd && !pinned_on_ground && up_now.y < 0.94 && vertical_lift < GRAVITY * 1.18 {
                thrust_accel.x *= 0.30;
                thrust_accel.z *= 0.30;
            }
            if self.wall_escape_cooldown > 0.0 && flying_away {
                let tn = thrust_accel.dot(self.wall_normal);
                if tn < 0.0 {
                    thrust_accel = thrust_accel.sub(self.wall_normal.scale(tn));
                }
            }

            let u_y_now = up_now.y;
            let horiz_sq = self.vel.x * self.vel.x + self.vel.z * self.vel.z;
            let horiz_spd = horiz_sq.sqrt();

            // Authentic positive-AoA braking flare cushion when opposing horizontal velocity under throttle
            // (all artificial banked anti-gravity lift removed so turns obey real T * cos(theta)).
            let side_thr_gate = ((self.motor_thr - hover_motor_est * 0.74)
                / (hover_motor_est * 0.38).max(0.05))
            .clamp(0.0, 1.0);
            let oppose_horiz = (-(self.vel.x * up_now.x + self.vel.z * up_now.z)).max(0.0);
            let flare_lift = if !pinned_on_ground && side_thr_gate > 1e-4 && u_y_now > 0.10 {
                (oppose_horiz * FLARE_RAM_LIFT_K * side_thr_gate * u_y_now.clamp(0.0, 1.0))
                    .min(thrust_mag * 0.28)
            } else {
                0.0
            };
            thrust_accel.y += flare_lift;

            let v_axial = up_now.scale(self.vel.dot(up_now));
            let v_plane = right_now
                .scale(self.vel.dot(right_now))
                .add(fwd_now.scale(self.vel.dot(fwd_now)));
            let plane_speed = v_plane.len();
            // Decouple off-throttle horizontal drag from vertical freefall speed so fast drops
            // never act as an artificial horizontal airbrake, while keeping full 3D intake drag under power.
            let horiz_flow_spd =
                (horiz_sq + (0.10 + 0.90 * active_prop) * self.vel.y * self.vel.y).sqrt();

            // Aerodynamic drag & shrouded-duct ram-intake momentum drag (`m_dot / m`):
            // - Passive frame drag on throttle cut lets battery mass sling along a clean ballistic arc.
            // - Powered duct intake drag combines with Glauert rotor H-force for locked-in whoop bite.
            let mass_drag_scale =
                1.0 / (inertia_mult * if is_whoop { disc_loading.powf(0.25) } else { 1.0 });
            let base_area_ratio = (35.0 / ref_auw_g).cbrt();
            let area_to_mass = base_area_ratio * mass_drag_scale;
            let drag_coeff = (cfg.air_drag as f32 / 100.0) * 0.048 * area_to_mass;
            let axial_drag_coeff = (cfg.air_drag as f32 / 100.0) * 0.048 * area_to_mass;
            let whoop_edge_mult = WHOOP_EDGE_IDLE_K + WHOOP_EDGE_POWER_K * active_prop;
            let whoop_axial_mult =
                WHOOP_AXIAL_IDLE_K + (WHOOP_AXIAL_K - WHOOP_AXIAL_IDLE_K) * active_prop;
            let k_edge = drag_coeff * if is_whoop { whoop_edge_mult } else { 1.0 };
            let k_axial = axial_drag_coeff * if is_whoop {
                whoop_axial_mult
            } else {
                0.36 + 0.89 * active_prop
            };
            let low_spd_relief = if is_whoop {
                0.85 + 0.15 * (plane_speed / 1.5).min(1.0)
            } else {
                1.0
            };
            let duct_lin = if is_whoop {
                (cfg.air_drag as f32 / 100.0)
                    * WHOOP_DUCT_LIN
                    * (WHOOP_DUCT_IDLE + (1.0 - WHOOP_DUCT_IDLE) * active_prop)
                    * low_spd_relief
                    * mass_drag_scale
            } else {
                0.0
            };
            let lat_spd_f = ((plane_speed - 1.4) / 3.6).clamp(0.0, 1.0);
            let lat_orbit = if plane_speed > 1.4 {
                (self.vel.dot(right_now).abs() / plane_speed).clamp(0.0, 1.0) * lat_spd_f
            } else {
                0.0
            };
            let mut plane_drag = v_plane.scale(-(k_edge * horiz_flow_spd + duct_lin));
            if is_whoop {
                let throw_relief = WHOOP_FALL_DRAG + (1.0 - WHOOP_FALL_DRAG) * active_prop;
                let bank_throw = ((1.0 - up_now.y.abs()) * 1.35).clamp(0.0, 1.0);
                let horiz_relief = 1.0 - bank_throw * (1.0 - throw_relief);
                plane_drag.x *= horiz_relief;
                plane_drag.z *= horiz_relief;
            }
            let axial_drag = v_axial.scale(-k_axial * horiz_flow_spd);

            // Vertical quadratic air drag opposes actual vertical velocity `vel.y` ONLY
            // (no artificial linear parachute drag on whoops).
            let flat_exposure = 0.45 + 0.55 * up_now.y.abs();
            let climb_flow_boost = if self.vel.y > 0.0 {
                active_prop * 0.55 * horiz_spd * (self.vel.y / (self.vel.y + 2.0))
            } else {
                0.0
            };
            let eff_vert_spd = self.vel.y.abs() + climb_flow_boost;
            let power_vert = (1.0 - cut_depth) * active_prop;
            let k_vert = drag_coeff
                * flat_exposure
                * if is_whoop {
                    0.65 + 0.63 * power_vert + 0.18 * light_whoop * (1.0 - power_vert)
                } else {
                    0.72 * (ref_auw_g / 95.0).powf(0.45) + 0.55 * power_vert
                };
            let drag_y = -self.vel.y * (k_vert * eff_vert_spd);
            let drag_accel = Vec3::new(
                plane_drag.x + axial_drag.x,
                drag_y,
                plane_drag.z + axial_drag.z,
            );

            // First-principles Glauert edgewise rotor H-force (cancellation-free quartic from WebFPV plant.c):
            // - Linear damping at low speed stops whoops from ice-skating into a hover.
            // - Saturates cleanly at high speed (`vi -> vh^2 / v_perp`) so top end stays crisp.
            // - Strictly zero when `thrust_mag == 0.0` (throttle cut freefall carries real ballistic arcs).
            let eff_grip = (cfg.rotor_grip as f32) / 100.0;
            let grip_mass_div = inertia_mult
                * if is_whoop {
                    disc_loading.powf(0.42) * (1.0 + 1.45 * batt_overload)
                } else {
                    1.0
                };
            let light_grip_boost = if is_whoop { 1.0 + 0.10 * light_whoop } else { 1.0 };
            let h_rate = if thrust_mag > 1e-4 {
                let thrust_n = mass_kg * (thrust_mag * (9.80665 / GRAVITY));
                let vh = (thrust_n / (2.0 * AIR_RHO * disc_area)).max(0.0).sqrt();
                let vi = if vh > 1e-4 && plane_speed > 1e-4 {
                    let x = plane_speed / vh;
                    let x2 = x * x;
                    let y2 = 2.0 / ((x2 * x2 + 4.0).sqrt() + x2);
                    vh * y2.sqrt()
                } else {
                    vh
                };
                let k_h = eff_grip * if is_whoop { WHOOP_H_FORCE_K } else { OPEN_H_FORCE_K };
                ((k_h * AIR_RHO * disc_area * vi / mass_kg) / grip_mass_div) * light_grip_boost
            } else {
                0.0
            };
            let horiz_grip_scale = 1.0 - 0.14 * lat_orbit;
            let raw_grip_y = -v_plane.y * h_rate * 0.20 * (1.0 - cut_depth);
            let grip_y = if cut_depth > 0.05 {
                raw_grip_y.min(0.0)
            } else {
                raw_grip_y
            };
            let mut grip_accel = Vec3::new(
                -v_plane.x * h_rate * horiz_grip_scale,
                grip_y,
                -v_plane.z * h_rate * horiz_grip_scale,
            );

            // Subtle slender-body crossflow side-lift steers velocity gently toward nose in rudder turns
            if horiz_spd > 1.5 {
                let v_side_body = self.vel.dot(right_now);
                let body_side_k = (if is_whoop { 0.012 } else { 0.008 }) * area_to_mass;
                let s_mag = v_side_body * horiz_spd * body_side_k;
                grip_accel.x -= right_now.x * s_mag;
                grip_accel.z -= right_now.z * s_mag;
            }

            // Organic stationary hover breath (tight 0.42m ground-effect cushion so hovering low never skates)
            let hover_drift_accel = if !pinned_on_ground && !self.on_ground && self.armed && !self.turtle_active {
                self.hover_drift_phase += dt * (0.85 + 0.45 * active_prop);
                let hover_env =
                    (1.0 - (horiz_spd / 1.8).min(1.0)).powi(2) * active_prop * up_now.y.clamp(0.0, 1.0);
                if hover_env > 1e-3 {
                    let h = (self.pos.y - r_y).max(0.0);
                    let ge_cushion = (1.0 - (h / 0.42).min(1.0)).powi(2);
                    let gain = hover_env
                        * (1.0 + 0.70 * ge_cushion)
                        * if is_whoop { 0.78 } else { 0.50 }
                        / mass_ratio.powf(0.30);
                    let p = self.hover_drift_phase;
                    let sx = self.pos.x * 0.31 + self.pos.z * 0.19;
                    let sz = self.pos.z * 0.29 - self.pos.x * 0.23;
                    let dx = 0.34 * (p * 0.37 + sx).sin()
                        + 0.24 * (p * 1.19 + 1.1).cos()
                        + 0.15 * (p * 2.31 - sz).sin();
                    let dz = 0.34 * (p * 0.43 + 1.9 + sz).cos()
                        + 0.24 * (p * 1.37 - 0.7).sin()
                        + 0.15 * (p * 2.07 + sx).cos();
                    let vert_scale = if imu_simplified { 0.25 } else { 1.0 };
                    let dy = (0.11 * (p * 0.83 + 0.5).sin() + 0.08 * (p * 1.91 + sx).cos()) * vert_scale;
                    Vec3::new(dx * gain, dy * gain, dz * gain)
                } else {
                    Vec3::ZERO
                }
            } else {
                Vec3::ZERO
            };

            // Smooth sub-hover & zero-throttle drop weight authority (`cut_depth`) layered over planted 1.80g gravity
            let base_cut_bonus = 0.34 - 0.24 * light_whoop;
            let ln_w = (weight_g / 25.5).max(1.0).ln();
            let abs_mass_sink = if ln_w <= 1.42 {
                1.06 * ln_w
            } else {
                1.06 * 1.42 + 0.38 * (ln_w - 1.42)
            };
            let pack_480_plus = if is_whoop {
                ((pack_batt_g - 10.2) / 6.7).max(0.0)
            } else {
                0.0
            };
            let batt_mass_sink = 0.34 * pack_heavy_over
                + 0.56 * pack_480_plus * (0.60 + 0.40 * pack_480_plus)
                + 0.32 * batt_over
                + 0.20 * batt_overload;
            let cut_sink_bonus = (base_cut_bonus + abs_mass_sink + batt_mass_sink).min(2.85);
            // Shed upward float immediately on throttle cut while preserving a subtle apex ramp
            let fall_gate = (1.0 - (self.vel.y / 10.0).clamp(0.0, 1.0)).powi(2);
            let sink_mult = 1.0 + cut_sink_bonus * cut_depth * (0.90 + 0.10 * fall_gate);
            let gravity_accel = Vec3::new(0.0, -GRAVITY * sink_mult, 0.0);

            let total_accel = thrust_accel
                .add(drag_accel)
                .add(grip_accel)
                .add(hover_drift_accel)
                .add(gravity_accel);
            self.vel = self.vel.add(total_accel.scale(dt));
            if pinned_on_ground && (self.vel.x * self.vel.x + self.vel.z * self.vel.z) < 0.12 * 0.12 {
                self.vel.x = 0.0;
                self.vel.z = 0.0;
            }
            self.pos = self.pos.add(self.vel.scale(dt));
        }

        // 6. Ground collision (smooth zero-bounce touchdown + immediate Coulomb impulse + static stiction)
        let was_on_ground = self.on_ground;
        let mut hard_ground_crash = false;
        let mut prev_vy_before_ground = 0.0_f32;
        let mut had_object_hit = false;
        let mut max_impact_speed = 0.0_f32;
        let mut ground_impact_speed = 0.0_f32;
        let mut object_impact_speed = 0.0_f32;
        if self.pos.y <= r_y {
            self.pos.y = r_y;
            prev_vy_before_ground = self.vel.y;
            let impact_vy = -self.vel.y;
            if !was_on_ground && impact_vy > 0.15 {
                self.apply_touchdown_friction_impulse(impact_vy, is_whoop, false);
            }
            if self.vel.y < -5.5 {
                let drop_height = (self.fall_peak_y - r_y).max(0.0);
                if (drop_height >= MIN_GROUND_HIT_DROP_M && impact_vy >= 5.5)
                    || (self.armed && self.motor_thr > 0.25 && impact_vy >= 13.5)
                {
                    let strength = ((impact_vy - 5.5) / 11.0).clamp(0.18, 1.0);
                    self.record_directional_hit_indicator(Vec3::UP, strength, cfg.camera_tilt_deg);
                }
                self.vel.y = -self.vel.y * 0.08;
                hard_ground_crash = true;
                max_impact_speed = max_impact_speed.max(impact_vy);
                ground_impact_speed = ground_impact_speed.max(impact_vy);
            } else if self.vel.y < 0.0 {
                self.vel.y = 0.0;
            }
            if !was_on_ground && up.y < -0.35 {
                hard_ground_crash = true;
                max_impact_speed = max_impact_speed.max(impact_vy);
                ground_impact_speed = ground_impact_speed.max(impact_vy);
            }
            self.apply_surface_slide_friction(is_whoop, false, vertical_lift, dt);
            self.on_ground = true;
            self.support_y = r_y;
            self.wall_slide = false;
            self.wall_slide_time = 0.0;
            self.flip_accum = 0.0;
            self.roll_accum = 0.0;
            self.flip_saw_inverted = false;
            self.roll_saw_inverted = false;
            self.inverted_time = 0.0;
        } else {
            self.on_ground = false;
        }

        // 7. Structure AABB collisions (oblate quad envelope: r_xy horizontally, low-profile r_y vertically)
        let was_wall_sliding = self.wall_slide;
        let prev_object_proximity_age = self.object_proximity_age;
        let mut substep_wall_norm = Vec3::ZERO;
        let mut substep_wall_hits: u32 = 0;

        for s in track.structures {
            let ex_min = Vec3::new(s.min.x - r_xy, s.min.y - r_y, s.min.z - r_xy);
            let ex_max = Vec3::new(s.max.x + r_xy, s.max.y + r_y, s.max.z + r_xy);
            if self.pos.x > ex_min.x
                && self.pos.x < ex_max.x
                && self.pos.y > ex_min.y
                && self.pos.y < ex_max.y
                && self.pos.z > ex_min.z
                && self.pos.z < ex_max.z
            {
                let dx0 = self.pos.x - ex_min.x;
                let dx1 = ex_max.x - self.pos.x;
                let dy0 = self.pos.y - ex_min.y;
                let dy1 = ex_max.y - self.pos.y;
                let dz0 = self.pos.z - ex_min.z;
                let dz1 = ex_max.z - self.pos.z;
                let min_pen = dx0.min(dx1).min(dy0).min(dy1).min(dz0).min(dz1);
                let normal = if min_pen == dx0 {
                    self.pos.x = ex_min.x;
                    Vec3::new(-1.0, 0.0, 0.0)
                } else if min_pen == dx1 {
                    self.pos.x = ex_max.x;
                    Vec3::new(1.0, 0.0, 0.0)
                } else if min_pen == dy0 {
                    self.pos.y = ex_min.y;
                    Vec3::new(0.0, -1.0, 0.0)
                } else if min_pen == dy1 {
                    self.pos.y = ex_max.y;
                    Vec3::new(0.0, 1.0, 0.0)
                } else if min_pen == dz0 {
                    self.pos.z = ex_min.z;
                    Vec3::new(0.0, 0.0, -1.0)
                } else {
                    self.pos.z = ex_max.z;
                    Vec3::new(0.0, 0.0, 1.0)
                };
                self.resolve_object_contact(
                    normal,
                    r_y,
                    is_whoop,
                    was_on_ground,
                    flying_away,
                    was_wall_sliding,
                    &mut substep_wall_norm,
                    &mut substep_wall_hits,
                    &mut had_object_hit,
                    &mut max_impact_speed,
                    &mut object_impact_speed,
                    cfg.camera_tilt_deg,
                );
                // Tree canopy tops/upper sides snag like branches: heavy drag on contact so
                // skimming or punching into foliage feels sticky; full throttle still drags free.
                if s.color == StructureColor::Foliage && s.min.y > 0.5 {
                    let upper = self.pos.y > (s.min.y + s.max.y) * 0.5;
                    if normal.y >= 0.70 || (upper && normal.y.abs() < 0.5) {
                        let k = (1.0 - CANOPY_SNAG_DRAG * dt).max(0.0);
                        self.vel.x *= k;
                        self.vel.z *= k;
                        if self.vel.y > 0.0 {
                            self.vel.y *= (1.0 - CANOPY_SNAG_DRAG * 0.5 * dt).max(0.0);
                        }
                        self.omega = self.omega.scale(k);
                    }
                }
            }
        }

        // 7b. Solid 3D Gate Frame Collisions (1:1 matched to rendered box prisms: posts, top crossbar,
        //     solid bottom crossbar, active top banner, elevated stilts, and dive frame beams)
        for (idx, g) in track.gates.iter().enumerate() {
            match g.kind {
                GateKind::Box => {
                    let right_g = g.right();
                    let fwd_g = g.forward();
                    let hw = g.width * 0.5;
                    let outer_hw = hw + GATE_POST_HW;
                    let inner_hw = (hw - GATE_POST_HW).max(0.1);
                    let top_y = g.pos.y + g.height;
                    let (bot_y, bot_hw) = g.bottom_bar_y_hw();

                    // Solid bottom crossbar spanning cleanly between left & right posts (flush depth)
                    let bot_c = Vec3::new(g.pos.x, bot_y, g.pos.z);
                    self.collide_oriented_box(
                        bot_c,
                        right_g,
                        fwd_g,
                        inner_hw,
                        bot_hw,
                        GATE_POST_HW,
                        r_xy,
                        r_y,
                        is_whoop,
                        was_on_ground,
                        flying_away,
                        was_wall_sliding,
                        &mut substep_wall_norm,
                        &mut substep_wall_hits,
                        &mut had_object_hit,
                        &mut max_impact_speed,
                        &mut object_impact_speed,
                    cfg.camera_tilt_deg,
                    );

                    // Left & right vertical posts running continuously from gate base to top crossbar
                    let post_y0 = bot_y - bot_hw;
                    let post_y1 = top_y - GATE_TOP_HW;
                    if post_y1 > post_y0 {
                        let post_cy = (post_y0 + post_y1) * 0.5;
                        let post_hy = (post_y1 - post_y0) * 0.5;
                        let r_vec = right_g.scale(hw);
                        let p_l = Vec3::new(g.pos.x - r_vec.x, post_cy, g.pos.z - r_vec.z);
                        let p_r = Vec3::new(g.pos.x + r_vec.x, post_cy, g.pos.z + r_vec.z);
                        self.collide_oriented_box(
                            p_l,
                            right_g,
                            fwd_g,
                            GATE_POST_HW,
                            post_hy,
                            GATE_POST_HW,
                            r_xy,
                            r_y,
                            is_whoop,
                            was_on_ground,
                            flying_away,
                            was_wall_sliding,
                            &mut substep_wall_norm,
                            &mut substep_wall_hits,
                            &mut had_object_hit,
                            &mut max_impact_speed,
                            &mut object_impact_speed,
                    cfg.camera_tilt_deg,
                        );
                        self.collide_oriented_box(
                            p_r,
                            right_g,
                            fwd_g,
                            GATE_POST_HW,
                            post_hy,
                            GATE_POST_HW,
                            r_xy,
                            r_y,
                            is_whoop,
                            was_on_ground,
                            flying_away,
                            was_wall_sliding,
                            &mut substep_wall_norm,
                            &mut substep_wall_hits,
                            &mut had_object_hit,
                            &mut max_impact_speed,
                            &mut object_impact_speed,
                    cfg.camera_tilt_deg,
                        );
                    }

                    // Solid top crossbar (full outer width across both posts, flush front/back depth)
                    let top_c = Vec3::new(g.pos.x, top_y, g.pos.z);
                    self.collide_oriented_box(
                        top_c,
                        right_g,
                        fwd_g,
                        outer_hw,
                        GATE_TOP_HW,
                        GATE_POST_HW,
                        r_xy,
                        r_y,
                        is_whoop,
                        was_on_ground,
                        flying_away,
                        was_wall_sliding,
                        &mut substep_wall_norm,
                        &mut substep_wall_hits,
                        &mut had_object_hit,
                        &mut max_impact_speed,
                        &mut object_impact_speed,
                    cfg.camera_tilt_deg,
                    );

                    // Solid top banner whenever displayed (Freestyle or active Race gate) so drones
                    // cannot clip through the upper gate header
                    let has_banner = cfg.game_mode == GameMode::Freestyle || idx == self.next_gate;
                    if has_banner {
                        let banner_cy = top_y + GATE_TOP_HW + GATE_BANNER_H * 0.5;
                        let banner_c = Vec3::new(g.pos.x, banner_cy, g.pos.z);
                        self.collide_oriented_box(
                            banner_c,
                            right_g,
                            fwd_g,
                            outer_hw,
                            GATE_BANNER_H * 0.5,
                            GATE_BANNER_HD,
                            r_xy,
                            r_y,
                            is_whoop,
                            was_on_ground,
                            flying_away,
                            was_wall_sliding,
                            &mut substep_wall_norm,
                            &mut substep_wall_hits,
                            &mut had_object_hit,
                            &mut max_impact_speed,
                            &mut object_impact_speed,
                    cfg.camera_tilt_deg,
                        );
                    }

                    // Elevated gate stilts from ground up to the underside of the bottom crossbar
                    if g.pos.y > 0.2 {
                        let stilt_top = bot_y - bot_hw;
                        if stilt_top > 0.02 {
                            let stilt_cy = stilt_top * 0.5;
                            let stilt_hy = stilt_top * 0.5;
                            let r_vec = right_g.scale(hw);
                            let s_l = Vec3::new(g.pos.x - r_vec.x, stilt_cy, g.pos.z - r_vec.z);
                            let s_r = Vec3::new(g.pos.x + r_vec.x, stilt_cy, g.pos.z + r_vec.z);
                            self.collide_oriented_box(
                                s_l,
                                right_g,
                                fwd_g,
                                GATE_STILT_HW,
                                stilt_hy,
                                GATE_STILT_HW,
                                r_xy,
                                r_y,
                                is_whoop,
                                was_on_ground,
                                flying_away,
                                was_wall_sliding,
                                &mut substep_wall_norm,
                                &mut substep_wall_hits,
                                &mut had_object_hit,
                                &mut max_impact_speed,
                                &mut object_impact_speed,
                    cfg.camera_tilt_deg,
                            );
                            self.collide_oriented_box(
                                s_r,
                                right_g,
                                fwd_g,
                                GATE_STILT_HW,
                                stilt_hy,
                                GATE_STILT_HW,
                                r_xy,
                                r_y,
                                is_whoop,
                                was_on_ground,
                                flying_away,
                                was_wall_sliding,
                                &mut substep_wall_norm,
                                &mut substep_wall_hits,
                                &mut had_object_hit,
                                &mut max_impact_speed,
                                &mut object_impact_speed,
                    cfg.camera_tilt_deg,
                            );
                        }
                    }
                }
                GateKind::Dive => {
                    let hw = g.width * 0.5;
                    let outer_hw = hw + GATE_DIVE_HW;
                    let inner_hw = (hw - GATE_DIVE_HW).max(0.1);
                    // North & South full-width bars + East & West inner bars (matches rendered frame 1:1)
                    self.collide_oriented_box(
                        Vec3::new(g.pos.x, g.pos.y, g.pos.z - hw),
                        Vec3::RIGHT,
                        Vec3::FORWARD,
                        outer_hw,
                        GATE_DIVE_HW,
                        GATE_DIVE_HW,
                        r_xy,
                        r_y,
                        is_whoop,
                        was_on_ground,
                        flying_away,
                        was_wall_sliding,
                        &mut substep_wall_norm,
                        &mut substep_wall_hits,
                        &mut had_object_hit,
                        &mut max_impact_speed,
                        &mut object_impact_speed,
                    cfg.camera_tilt_deg,
                    );
                    self.collide_oriented_box(
                        Vec3::new(g.pos.x, g.pos.y, g.pos.z + hw),
                        Vec3::RIGHT,
                        Vec3::FORWARD,
                        outer_hw,
                        GATE_DIVE_HW,
                        GATE_DIVE_HW,
                        r_xy,
                        r_y,
                        is_whoop,
                        was_on_ground,
                        flying_away,
                        was_wall_sliding,
                        &mut substep_wall_norm,
                        &mut substep_wall_hits,
                        &mut had_object_hit,
                        &mut max_impact_speed,
                        &mut object_impact_speed,
                    cfg.camera_tilt_deg,
                    );
                    self.collide_oriented_box(
                        Vec3::new(g.pos.x + hw, g.pos.y, g.pos.z),
                        Vec3::RIGHT,
                        Vec3::FORWARD,
                        GATE_DIVE_HW,
                        GATE_DIVE_HW,
                        inner_hw,
                        r_xy,
                        r_y,
                        is_whoop,
                        was_on_ground,
                        flying_away,
                        was_wall_sliding,
                        &mut substep_wall_norm,
                        &mut substep_wall_hits,
                        &mut had_object_hit,
                        &mut max_impact_speed,
                        &mut object_impact_speed,
                    cfg.camera_tilt_deg,
                    );
                    self.collide_oriented_box(
                        Vec3::new(g.pos.x - hw, g.pos.y, g.pos.z),
                        Vec3::RIGHT,
                        Vec3::FORWARD,
                        GATE_DIVE_HW,
                        GATE_DIVE_HW,
                        inner_hw,
                        r_xy,
                        r_y,
                        is_whoop,
                        was_on_ground,
                        flying_away,
                        was_wall_sliding,
                        &mut substep_wall_norm,
                        &mut substep_wall_hits,
                        &mut had_object_hit,
                        &mut max_impact_speed,
                        &mut object_impact_speed,
                    cfg.camera_tilt_deg,
                    );
                }
            }
        }

        if substep_wall_hits > 0 {
            let avg_n = substep_wall_norm.normalized();
            if avg_n.len_sq() > 0.5 {
                self.wall_normal = avg_n;
            }
            if !self.wall_slide {
                self.wall_slide = true;
                self.wall_slide_time = 0.0;
            }
            self.wall_contact_age = 0.0;
        }

        // World boundary soft fence (180m radius)
        let r_sq = self.pos.x * self.pos.x + self.pos.z * self.pos.z;
        if r_sq > 180.0 * 180.0 {
            let r = r_sq.sqrt();
            let scale = 180.0 / r;
            self.pos.x *= scale;
            self.pos.z *= scale;
            self.vel.x *= -0.3;
            self.vel.z *= -0.3;
        }
        if self.pos.y > 175.0 {
            self.pos.y = 175.0;
            self.vel.y = self.vel.y.min(0.0);
        }

        // Track airborne peak height since leaving ground or powered hover/climb so ground/roof
        // red hit indicators only fire for drops >= 6.7 ft (2.042 m) or extreme powered slams.
        if self.on_ground
            || self.vel.y >= -0.25
            || (self.armed && !self.turtle_active && vertical_lift >= GRAVITY * 0.85 && self.vel.y > -1.8)
        {
            self.fall_peak_y = self.pos.y;
        } else {
            self.fall_peak_y = self.fall_peak_y.max(self.pos.y);
        }

        // Proximity-gated & cooldown-throttled hit sound recording (decoupled from visual hit_flash)
        if hard_ground_crash && ground_impact_speed > 0.0 {
            self.maybe_record_hit_sound(ground_impact_speed, r_y, true, was_on_ground, false);
        }
        if had_object_hit && object_impact_speed > 0.0 {
            let near_object_repeat = was_wall_sliding
                || prev_object_proximity_age < 0.45
                || self.wall_escape_cooldown > 0.0;
            self.maybe_record_hit_sound(
                object_impact_speed,
                r_y,
                false,
                was_on_ground,
                near_object_repeat,
            );
        }

        if hard_ground_crash || had_object_hit {
            self.crashed = true;
            crate::scoring::apply_freestyle_collision_penalty(
                &mut self.score,
                &mut self.crash_penalty_cooldown,
                &mut self.combo_text,
                &mut self.combo_timer,
                cfg.game_mode,
                crate::scoring::CollisionEvent {
                    hard_ground_crash,
                    object_hit: had_object_hit,
                    impact_speed_mps: if hard_ground_crash {
                        max_impact_speed.max((-prev_vy_before_ground).max(6.8))
                    } else {
                        max_impact_speed
                    },
                    armed: self.armed,
                    airborne_or_moving: self.has_flown || (!was_on_ground && self.vel.len() > 0.5),
                    turtle_active: self.turtle_active,
                },
            );
        }

        // 8. Gate / loop scoring & lap timing
        for cd in &mut self.gate_cooldowns {
            if *cd > 0.0 {
                *cd = (*cd - dt).max(0.0);
            }
        }
        if !self.lap_started && self.armed && self.motor_thr > 0.15 && self.pos.y > 0.45 {
            self.lap_started = true;
        }
        if self.lap_started && self.armed {
            self.lap_time += dt;
            if !self.race_finished {
                self.race_time += dt;
            }
        }
        if !track.gates.is_empty() && self.armed {
            match cfg.game_mode {
                GameMode::Race => {
                    let g = &track.gates[self.next_gate];
                    if g.check_pass(prev_pos, self.pos) {
                        self.next_gate += 1;
                        self.score += 100;
                        if self.next_gate >= track.gates.len() {
                            self.next_gate = 0;
                            self.score += 500;
                            let ms = (self.lap_time * 1000.0) as u32;
                            self.last_lap_ms = ms;
                            let ti = cfg.track_index.min(cfg.best_laps_ms.len() - 1);
                            let is_pb = ms > 1000 && (cfg.best_laps_ms[ti] == 0 || ms < cfg.best_laps_ms[ti]);
                            if is_pb {
                                cfg.best_laps_ms[ti] = ms;
                                cfg.save();
                            }
                            let finished_now = cfg.race_laps > 0
                                && self.lap >= cfg.race_laps as u32
                                && !self.race_finished;
                            if finished_now {
                                self.race_finished = true;
                                self.combo_text = if is_pb {
                                    "RACE FINISH! NEW PB!"
                                } else {
                                    "RACE FINISH! +500"
                                };
                                self.combo_timer = 2.6;
                            } else if is_pb {
                                self.combo_text = "NEW BEST LAP! +500";
                                self.combo_timer = 2.0;
                            } else {
                                self.combo_text = "LAP COMPLETE +500";
                                self.combo_timer = 1.6;
                            }
                            self.lap += 1;
                            self.lap_time = 0.0;
                        } else {
                            self.combo_text = "GATE +100";
                            self.combo_timer = 0.8;
                        }
                    }
                }
                GameMode::Freestyle => {
                    for (idx, g) in track.gates.iter().enumerate() {
                        if idx < self.gate_cooldowns.len()
                            && self.gate_cooldowns[idx] <= 0.0
                            && g.check_pass(prev_pos, self.pos)
                        {
                            self.gate_cooldowns[idx] = 1.2;
                            match g.kind {
                                GateKind::Dive => {
                                    self.score += 200;
                                    self.combo_text = "DIVE GATE +200";
                                }
                                _ => {
                                    self.score += 100;
                                    self.combo_text = "GATE +100";
                                }
                            }
                            self.combo_timer = 1.1;
                        }
                    }
                }
            }
        }

        // 9. Freestyle trick detection
        // A genuine Barrel Roll / Power Flip must actually pass inverted (`up.y < -0.50`) and
        // complete back upright (`up.y > 0.20`), while upright circling / banked turns decay
        // cleanly so flying in circles never awards fake barrel-roll points.
        if self.armed && !self.on_ground && self.pos.y > 1.5 {
            let (_, up_trick, _) = self.rot.basis();
            let yaw_abs = self.omega.y.abs();

            let flipping_active = self.omega.x.abs() > 1.8 && self.omega.x.abs() >= yaw_abs * 0.65;
            if flipping_active || up_trick.y < 0.25 {
                self.flip_accum += self.omega.x * dt;
            } else {
                self.flip_accum *= (1.0 - 5.0 * dt).max(0.0);
                if self.flip_accum.abs() < 0.35 {
                    self.flip_saw_inverted = false;
                }
            }
            if up_trick.y < -0.50 && self.flip_accum.abs() > 0.75 {
                self.flip_saw_inverted = true;
            }
            if up_trick.y > 0.30 && !self.flip_saw_inverted {
                self.flip_accum = clampf(self.flip_accum, -1.85, 1.85);
            }
            if self.flip_saw_inverted
                && up_trick.y > 0.20
                && self.flip_accum.abs() >= std::f32::consts::TAU * 0.90
            {
                self.flip_accum = 0.0;
                self.flip_saw_inverted = false;
                self.score += 250;
                self.combo_text = "POWER FLIP +250";
                self.combo_timer = 1.2;
            }

            let rolling_active = self.omega.z.abs() > 1.8 && self.omega.z.abs() >= yaw_abs * 0.65;
            if rolling_active || up_trick.y < 0.25 {
                self.roll_accum += self.omega.z * dt;
            } else {
                self.roll_accum *= (1.0 - 5.0 * dt).max(0.0);
                if self.roll_accum.abs() < 0.35 {
                    self.roll_saw_inverted = false;
                }
            }
            if up_trick.y < -0.50 && self.roll_accum.abs() > 0.75 {
                self.roll_saw_inverted = true;
            }
            if up_trick.y > 0.30 && !self.roll_saw_inverted {
                self.roll_accum = clampf(self.roll_accum, -1.85, 1.85);
            }
            if self.roll_saw_inverted
                && up_trick.y > 0.20
                && self.roll_accum.abs() >= std::f32::consts::TAU * 0.90
            {
                self.roll_accum = 0.0;
                self.roll_saw_inverted = false;
                self.score += 200;
                self.combo_text = "BARREL ROLL +200";
                self.combo_timer = 1.2;
            }

            if up_trick.y < -0.35 {
                self.inverted_time += dt;
                if self.inverted_time >= 1.2 {
                    self.inverted_time = 0.0;
                    self.score += 150;
                    self.combo_text = "INVERTED +150";
                    self.combo_timer = 1.0;
                }
            } else {
                self.inverted_time = 0.0;
            }
        } else {
            self.flip_accum = 0.0;
            self.roll_accum = 0.0;
            self.flip_saw_inverted = false;
            self.roll_saw_inverted = false;
            self.inverted_time = 0.0;
        }

        crate::scoring::record_and_persist_map_high_score(cfg, cfg.track_index, cfg.game_mode, self.score);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tracks::TRACKS;

    #[test]
    fn test_hover_and_climb() {
        let mut cfg = Config::default();
        let track = &TRACKS[0];
        let mut quad = QuadState::spawn(track, &cfg);
        let input = StickInput {
            throttle: 0.75,
            yaw: 0.0,
            pitch: 0.0,
            roll: 0.0,
        };
        for _ in 0..240 {
            quad.step(input, &mut cfg, track);
        }
        assert!(quad.pos.y > 3.0, "Quad should climb with 75% throttle, got y={}", quad.pos.y);
    }

    #[test]
    fn test_acro_flip() {
        let mut cfg = Config::default();
        let track = &TRACKS[0];
        let mut quad = QuadState::spawn(track, &cfg);
        quad.pos.y = 20.0;
        quad.on_ground = false;
        let input = StickInput {
            throttle: 0.4,
            yaw: 0.0,
            pitch: 1.0,
            roll: 0.0,
        };
        for _ in 0..240 {
            quad.step(input, &mut cfg, track);
        }
        assert!(quad.score >= 250, "Full pitch should register a flip trick");
    }

    #[test]
    fn test_horizon_levels_and_flips() {
        let mut cfg = Config::default();
        cfg.flight_mode = FlightMode::Horizon;
        let track = &TRACKS[0];
        let mut quad = QuadState::spawn(track, &cfg);
        quad.pos.y = 20.0;
        quad.on_ground = false;
        // Start tilted 35 deg, release sticks -> should self-level!
        quad.rot = Quat::from_axis_angle(Vec3::FORWARD, 35.0_f32.to_radians());
        let neutral = StickInput { throttle: 0.45, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..180 {
            quad.step(neutral, &mut cfg, track);
        }
        let (_, up, _) = quad.rot.basis();
        assert!(up.y > 0.96, "Horizon mode must self-level at center stick, up.y={}", up.y);

        // Now push full pitch -> should flip!
        let flip = StickInput { throttle: 0.45, yaw: 0.0, pitch: 1.0, roll: 0.0 };
        for _ in 0..240 {
            quad.step(flip, &mut cfg, track);
        }
        assert!(quad.score >= 250, "Horizon mode must allow full flips at max stick!");
    }

    #[test]
    fn test_freestyle_gate_scoring() {
        let mut cfg = Config::default();
        cfg.game_mode = GameMode::Freestyle;
        let track = &TRACKS[0];
        let mut quad = QuadState::spawn(track, &cfg);
        quad.pos = Vec3::new(0.0, 1.8, 21.7);
        quad.vel = Vec3::new(0.0, 0.0, 15.0);
        quad.on_ground = false;
        let input = StickInput { throttle: 0.3, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..30 {
            quad.step(input, &mut cfg, track);
        }
        assert!(quad.score >= 100, "Flying through a loop/gate in Freestyle should award points, got {}", quad.score);
    }

    #[test]
    fn test_gate_post_collision() {
        let mut cfg = Config::default();
        let track = &TRACKS[0];
        let mut quad = QuadState::spawn(track, &cfg);
        quad.pos = Vec3::new(-2.4, 1.8, 21.5);
        quad.vel = Vec3::new(0.0, 0.0, 12.0);
        quad.on_ground = false;
        let input = StickInput { throttle: 0.45, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..20 {
            quad.step(input, &mut cfg, track);
        }
        assert!(quad.vel.z < 5.0, "Hitting a gate post should bounce/slow the quad, got vz={}", quad.vel.z);
    }

    #[test]
    fn test_yaw_while_grounded_and_armed() {
        let mut cfg = Config::default();
        let track = &TRACKS[0];
        let mut quad = QuadState::spawn(track, &cfg);
        let (_, _, fwd_before) = quad.rot.basis();
        let input = StickInput { throttle: 0.0, yaw: 1.0, pitch: 0.8, roll: 0.8 };
        for _ in 0..60 {
            quad.step(input, &mut cfg, track);
        }
        let (_, up_after, fwd_after) = quad.rot.basis();
        assert!(quad.on_ground, "Quad should remain grounded at 0 throttle");
        assert!(up_after.y > 0.98, "Quad must stay flat on ground even if pitch/roll pushed, up.y={}", up_after.y);
        assert!(fwd_before.dot(fwd_after) < 0.95, "Quad should yaw to look around while grounded and armed");
    }

    #[test]
    fn test_sideways_low_flight_does_not_trigger_turtle() {
        let mut cfg = Config::default();
        let track = &TRACKS[0];
        let mut quad = QuadState::spawn(track, &cfg);
        quad.pos = Vec3::new(0.0, 0.45, 0.0);
        quad.on_ground = false;
        quad.rot = Quat::from_axis_angle(Vec3::FORWARD, 70.0_f32.to_radians());
        let input = StickInput { throttle: 0.85, yaw: 0.0, pitch: 0.0, roll: 0.8 };
        for _ in 0..10 {
            quad.step(input, &mut cfg, track);
        }
        assert!(quad.motor_thr > 0.3, "Sideways low flight must NOT cut throttle via turtle mode!");
    }

    #[test]
    fn test_angle_capped_while_horizon_flips() {
        let track = &TRACKS[0];

        // 1. ANGLE mode at 100% roll stick must stay capped upright (never flip!)
        let mut cfg_angle = Config::default();
        cfg_angle.flight_mode = FlightMode::Angle;
        let mut q_angle = QuadState::spawn(track, &cfg_angle);
        q_angle.pos = Vec3::new(0.0, 15.0, 0.0);
        q_angle.on_ground = false;
        let full_roll = StickInput { throttle: 0.5, yaw: 0.0, pitch: 0.0, roll: 1.0 };
        for _ in 0..160 {
            q_angle.step(full_roll, &mut cfg_angle, track);
        }
        let (_, up_angle, _) = q_angle.rot.basis();
        assert!(up_angle.y > 0.45, "ANGLE mode must stay capped near 55 deg, got up.y={}", up_angle.y);

        // 2. HORIZON mode at 75% roll stick must freely roll past 90 deg and flip inverted!
        let mut cfg_hor = Config::default();
        cfg_hor.flight_mode = FlightMode::Horizon;
        let mut q_hor = QuadState::spawn(track, &cfg_hor);
        q_hor.pos = Vec3::new(0.0, 15.0, 0.0);
        q_hor.on_ground = false;
        let roll_75 = StickInput { throttle: 0.5, yaw: 0.0, pitch: 0.0, roll: 0.75 };
        let mut went_inverted = false;
        for _ in 0..160 {
            q_hor.step(roll_75, &mut cfg_hor, track);
            if q_hor.rot.basis().1.y < -0.2 {
                went_inverted = true;
            }
        }
        assert!(went_inverted, "HORIZON mode at 75% stick should smoothly flip inverted!");

        // 3. Releasing stick in HORIZON must self-level back upright
        let center = StickInput { throttle: 0.45, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..240 {
            q_hor.step(center, &mut cfg_hor, track);
        }
        assert!(q_hor.rot.basis().1.y > 0.92, "HORIZON mode should self-level when stick centered!");
    }

    #[test]
    fn test_touching_outside_of_gate_scores_no_points() {
        let mut cfg = Config::default();
        cfg.game_mode = GameMode::Freestyle;
        let track = &TRACKS[0]; // Gate 0 at (0, 0, 22), width=4.8 (posts at x = +-2.4)
        let mut quad = QuadState::spawn(track, &cfg);
        quad.pos = Vec3::new(2.55, 1.8, 21.5); // Outside right post!
        quad.vel = Vec3::new(0.0, 0.0, 12.0);
        quad.on_ground = false;
        let input = StickInput { throttle: 0.40, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..30 {
            quad.step(input, &mut cfg, track);
        }
        assert_eq!(quad.score, 0, "Touching/flying outside a gate post must NOT score points!");
    }

    #[test]
    fn test_crash_flip_ignores_throttle_and_flips_upright() {
        let mut cfg = Config::default();
        cfg.aux_turtle = AuxBinding::Button { code: 304 };
        let track = &TRACKS[0];
        let mut quad = QuadState::spawn(track, &cfg);
        // Flip quad upside down on the ground and engage Crash Flip via connected AUX
        quad.rot = Quat::from_axis_angle(Vec3::FORWARD, std::f32::consts::PI);
        quad.on_ground = true;
        quad.turtle_aux_connected = true;
        quad.turtle_mode = true;

        // 1. Full throttle with centered roll/pitch must do NOTHING (zero motor_thr, stays on ground)
        let full_thr = StickInput { throttle: 1.0, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..60 {
            quad.step(full_thr, &mut cfg, track);
        }
        assert!(quad.turtle_active, "Crash Flip should be active on the ground");
        assert!(quad.motor_thr < 0.02, "Throttle must be silenced in Crash Flip, got motor_thr={}", quad.motor_thr);
        assert!(quad.on_ground, "Throttle must not lift quad in Crash Flip");

        // 2. Blip roll until passing vertical, then release stick so gravity settles upright!
        let push_roll = StickInput { throttle: 0.0, yaw: 0.0, pitch: 0.0, roll: 1.0 };
        let idle_stick = StickInput::default();
        for _ in 0..160 {
            let cmd = if quad.rot.basis().1.y < 0.25 { push_roll } else { idle_stick };
            quad.step(cmd, &mut cfg, track);
        }
        let (_, up, _) = quad.rot.basis();
        assert!(up.y > 0.75, "Crash Flip blip-and-release must flip inverted quad upright, got up.y={}", up.y);
    }

    #[test]
    fn test_auto_turtle_rolls_upright_without_connected_aux() {
        let mut cfg = Config::default();
        cfg.aux_turtle = AuxBinding::Button { code: 304 };
        let track = &TRACKS[0];
        let r_y = cfg.quad.collision_half_height();
        let mut quad = QuadState::spawn(track, &cfg);
        quad.rot = Quat::from_axis_angle(Vec3::FORWARD, std::f32::consts::PI);
        quad.on_ground = true;
        let idle = StickInput { throttle: 0.0, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        quad.apply_aux(AuxInputs::default(), idle, &mut cfg);
        assert!(!quad.turtle_aux_connected);
        assert!(quad.armed);

        // 1. Strict Betaflight Crash Flip: pushing roll while inverted & normally armed does NOT auto-turtle,
        //    and toggling turtle while still armed is blocked until disarmed!
        let push_roll = StickInput { throttle: 0.0, yaw: 0.0, pitch: 0.0, roll: 1.0 };
        for _ in 0..30 {
            quad.step(push_roll, &mut cfg, track);
        }
        assert!(!quad.turtle_active, "Must never auto-turtle while normally armed");
        quad.apply_aux(
            AuxInputs {
                turtle_toggle: true,
                ..AuxInputs::default()
            },
            idle,
            &mut cfg,
        );
        assert!(!quad.turtle_mode, "Crash Flip toggle must require disarming first");

        // 2. Disarm -> toggle Crash Flip ON -> re-arm into Crash Flip
        quad.apply_aux(
            AuxInputs {
                arm_toggle: true,
                ..AuxInputs::default()
            },
            idle,
            &mut cfg,
        );
        assert!(!quad.armed);
        quad.apply_aux(
            AuxInputs {
                turtle_toggle: true,
                ..AuxInputs::default()
            },
            idle,
            &mut cfg,
        );
        assert!(quad.turtle_mode);
        quad.apply_aux(
            AuxInputs {
                arm_toggle: true,
                ..AuxInputs::default()
            },
            idle,
            &mut cfg,
        );
        assert!(quad.armed && quad.turtle_active);

        // 3. Blip roll to flip upright cleanly, then release stick so gravity settles with gentle pivot clearance
        let mut max_y = quad.pos.y;
        for _ in 0..160 {
            let cmd = if quad.rot.basis().1.y < 0.25 { push_roll } else { idle };
            quad.step(cmd, &mut cfg, track);
            max_y = max_y.max(quad.pos.y);
        }
        let (_, up, _) = quad.rot.basis();
        assert!(up.y > 0.75, "Crash Flip must roll upright, got up.y={}", up.y);
        assert!(
            max_y < r_y + 0.25,
            "Crash Flip pivot must stay near ground (no rocket hop), got max_y={max_y:.3}"
        );
        assert!(
            quad.turtle_active,
            "Crash Flip must remain latched while armed until disarmed"
        );

        // 4. Disarm -> toggle Crash Flip OFF -> re-arm to resume normal flight
        quad.apply_aux(
            AuxInputs {
                arm_toggle: true,
                ..AuxInputs::default()
            },
            idle,
            &mut cfg,
        );
        assert!(!quad.armed && !quad.turtle_active);
        quad.apply_aux(
            AuxInputs {
                turtle_toggle: true,
                ..AuxInputs::default()
            },
            idle,
            &mut cfg,
        );
        assert!(!quad.turtle_mode);
        quad.apply_aux(
            AuxInputs {
                arm_toggle: true,
                ..AuxInputs::default()
            },
            idle,
            &mut cfg,
        );
        assert!(quad.armed && !quad.turtle_active);
    }

    #[test]
    fn test_auto_arm_ready_without_connected_aux() {
        let mut cfg = Config::default();
        cfg.aux_arm = AuxBinding::Axis { code: 2, invert: false };
        let track = &TRACKS[0];
        let mut quad = QuadState::spawn(track, &cfg);
        let idle = StickInput { throttle: 0.0, yaw: 0.0, pitch: 0.0, roll: 0.0 };

        // 1. No connected controller providing ARM AUX -> auto-armed & READY
        quad.apply_aux(AuxInputs::default(), idle, &mut cfg);
        assert!(!quad.arm_aux_connected);
        assert!(quad.armed, "Without a connected ARM AUX, quad should auto-arm immediately");

        // 2. Connected controller providing ARM AUX low -> disarms cleanly
        let mut connected_disarmed = AuxInputs::default();
        connected_disarmed.arm_aux_connected = true;
        connected_disarmed.arm_switch = Some(false);
        quad.apply_aux(connected_disarmed, idle, &mut cfg);
        assert!(quad.arm_aux_connected);
        assert!(!quad.armed, "Connected ARM AUX switch low should disarm quad");
    }

    #[test]
    fn test_horizon_holds_half_stick_bank_and_recovers_pitch_flip_cleanly() {
        let track = &TRACKS[0];
        let half_roll = StickInput { throttle: 0.65, yaw: 0.0, pitch: 0.0, roll: 0.45 };

        // 1. At 45% stick held for 3 seconds (720 steps), Horizon must hold a steady bank
        //    (steeper than Angle mode, yet NEVER accidentally flip inverted!)
        let mut cfg_ang = Config::default();
        cfg_ang.flight_mode = FlightMode::Angle;
        let mut q_ang = QuadState::spawn(track, &cfg_ang);
        q_ang.pos = Vec3::new(0.0, 25.0, 0.0);
        q_ang.on_ground = false;

        let mut cfg_hor = Config::default();
        cfg_hor.flight_mode = FlightMode::Horizon;
        let mut q_hor = QuadState::spawn(track, &cfg_hor);
        q_hor.pos = Vec3::new(0.0, 25.0, 0.0);
        q_hor.on_ground = false;

        for _ in 0..720 {
            q_ang.step(half_roll, &mut cfg_ang, track);
            q_hor.step(half_roll, &mut cfg_hor, track);
            assert!(
                q_hor.rot.basis().1.y > 0.25,
                "Horizon at 45% stick must NEVER flip inverted, got up.y={}",
                q_hor.rot.basis().1.y
            );
        }
        let tilt_ang = q_ang.rot.basis().1.y.acos().to_degrees();
        let tilt_hor = q_hor.rot.basis().1.y.acos().to_degrees();
        assert!(
            tilt_hor > tilt_ang + 8.0 && tilt_hor < 65.0,
            "Horizon 45% stick bank ({tilt_hor:.1} deg) should be livelier than Angle ({tilt_ang:.1} deg) without flipping"
        );

        // 2. Pure 145-deg pitch inverted recovery with centered sticks must recover purely along
        //    pitch without yanking sideways on the roll axis!
        let mut q_flip = QuadState::spawn(track, &cfg_hor);
        q_flip.pos = Vec3::new(0.0, 25.0, 0.0);
        q_flip.on_ground = false;
        q_flip.rot = Quat::from_axis_angle(Vec3::RIGHT, 145.0_f32.to_radians());
        q_flip.horizon_smooth = 0.0; // Just exited a full-stick frontflip
        let centered = StickInput { throttle: 0.50, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..240 {
            q_flip.step(centered, &mut cfg_hor, track);
            let (right, _, _) = q_flip.rot.basis();
            assert!(
                right.y.abs() < 0.02,
                "Pure pitch recovery in Horizon must not twist sideways onto roll, right.y={}",
                right.y
            );
        }
        assert!(
            q_flip.rot.basis().1.y > 0.96,
            "Horizon should smoothly recover upright from 145-deg pitch, got up.y={}",
            q_flip.rot.basis().1.y
        );
    }

    #[test]
    fn test_object_collision_slow_angled_fall_until_grounded() {
        // Dive Tower core AABB: x=-3..3, y=0..26, z=44..50 (front face at z = 44.0 - r_xy)
        let track = &TRACKS[2];

        for mode in [FlightMode::Acro, FlightMode::Horizon, FlightMode::Angle] {
            let mut cfg = Config::default();
            cfg.flight_mode = mode;
            let r_xy = cfg.quad.collision_radius_xy();
            let mut quad = QuadState::spawn(track, &cfg);
            quad.pos = Vec3::new(0.0, 5.0, 43.2);
            quad.vel = Vec3::new(0.0, 0.0, 12.0);
            quad.on_ground = false;

            // Keep neutral sticks & hover-like throttle (pilot does NOT fly away)
            let hold_hover = StickInput { throttle: 0.42, yaw: 0.0, pitch: 0.0, roll: 0.0 };

            // After 0.6s (144 steps), quad should be sliding slowly angled towards the ground against the wall
            for _ in 0..144 {
                quad.step(hold_hover, &mut cfg, track);
            }
            let (_, up, fwd) = quad.rot.basis();
            assert!(
                quad.wall_slide,
                "{:?}: should remain in wall_slide against wall while falling",
                mode
            );
            assert!(
                (quad.pos.z - (44.0 - r_xy)).abs() < 0.12,
                "{:?}: should stay against the object face (z≈{:.3}), got z={:.3}",
                mode,
                44.0 - r_xy,
                quad.pos.z
            );
            assert!(
                fwd.y < -0.55 && up.y > 0.35,
                "{:?}: should angle nose towards the ground against object, fwd.y={:.3}, up.y={:.3}",
                mode,
                fwd.y,
                up.y
            );
            assert!(
                quad.vel.y < -1.0 && quad.vel.y > -3.2,
                "{:?}: should fall slowly against object, got vy={:.3}",
                mode,
                quad.vel.y
            );
            assert!(
                !quad.on_ground && quad.pos.y < 4.5 && quad.pos.y > 2.0,
                "{:?}: fall from 5m should be gradual at 0.6s, got y={:.3}",
                mode,
                quad.pos.y
            );

            // Continue without flying away: should stay angled against the wall all the way until grounded
            let mut grounded = false;
            for _ in 0..960 {
                quad.step(hold_hover, &mut cfg, track);
                if quad.on_ground {
                    grounded = true;
                    break;
                }
            }
            assert!(
                grounded && quad.on_ground && !quad.wall_slide,
                "{:?}: should slowly fall all the way until grounded, y={:.3}, on_ground={}, wall_slide={}",
                mode,
                quad.pos.y,
                quad.on_ground,
                quad.wall_slide
            );
        }
    }

    #[test]
    fn test_object_collision_fly_away_regains_balance() {
        let track = &TRACKS[2]; // Dive Tower front face at z = 44.0

        for mode in [FlightMode::Acro, FlightMode::Horizon, FlightMode::Angle] {
            let mut cfg = Config::default();
            cfg.flight_mode = mode;
            let mut quad = QuadState::spawn(track, &cfg);
            quad.pos = Vec3::new(0.0, 8.0, 43.2);
            quad.vel = Vec3::new(0.0, 0.0, 12.0);
            quad.on_ground = false;

            let neutral = StickInput { throttle: 0.42, yaw: 0.0, pitch: 0.0, roll: 0.0 };
            for _ in 0..120 {
                quad.step(neutral, &mut cfg, track);
            }
            assert!(quad.wall_slide, "{:?}: expected wall_slide after impact", mode);

            // Pull pitch back + throttle to fly away from the wall
            let pull_away = StickInput { throttle: 0.58, yaw: 0.0, pitch: -0.60, roll: 0.0 };
            for _ in 0..160 {
                quad.step(pull_away, &mut cfg, track);
            }
            assert!(
                !quad.wall_slide,
                "{:?}: flying away should exit wall_slide",
                mode
            );
            let wall_z = 44.0 - cfg.quad.collision_radius_xy();
            assert!(
                quad.pos.z < wall_z - 1.25,
                "{:?}: should fly clearly away from wall (z={:.3}), got z={:.3}",
                mode,
                wall_z,
                quad.pos.z
            );
            assert!(
                !quad.on_ground && quad.pos.y > 4.0,
                "{:?}: should stay airborne after flying away, got y={:.3}",
                mode,
                quad.pos.y
            );

            // Center sticks to verify balance recovery
            let level_hover = StickInput { throttle: 0.48, yaw: 0.0, pitch: 0.0, roll: 0.0 };
            for _ in 0..180 {
                quad.step(level_hover, &mut cfg, track);
            }
            let (_, up_after, _) = quad.rot.basis();
            if mode != FlightMode::Acro {
                assert!(
                    up_after.y > 0.92,
                    "{:?}: should regain upright balance after flying away, up.y={:.3}",
                    mode,
                    up_after.y
                );
            }
        }
    }

    #[test]
    fn test_pushing_into_wall_with_throttle_still_slowly_falls() {
        let track = &TRACKS[2]; // Dive Tower front face at z = 44.0
        let mut cfg = Config::default();
        cfg.flight_mode = FlightMode::Angle;
        let mut quad = QuadState::spawn(track, &cfg);
        quad.pos = Vec3::new(0.0, 4.0, 43.2);
        quad.vel = Vec3::new(0.0, 1.5, 10.0);
        quad.on_ground = false;

        // Keep pushing forward into the wall with 65% throttle (NOT flying away)
        let push_into_wall = StickInput { throttle: 0.65, yaw: 0.0, pitch: 0.55, roll: 0.0 };
        for _ in 0..240 {
            quad.step(push_into_wall, &mut cfg, track);
        }
        assert!(
            quad.wall_slide && quad.pos.y < 3.0 && quad.vel.y < -0.5,
            "Pushing into wall with high throttle must still slowly fall (not climb!), y={:.3}, vy={:.3}, wall_slide={}",
            quad.pos.y,
            quad.vel.y,
            quad.wall_slide
        );
    }

    #[test]
    fn test_sideways_wall_slide_and_gate_post_slide() {
        // 1. Sideways hit into Bando right wall (x: 11.0..14.0, y: 0..12, z: 24..72)
        let bando = &TRACKS[3];
        let mut cfg = Config::default();
        cfg.flight_mode = FlightMode::Horizon;
        let mut q = QuadState::spawn(bando, &cfg);
        q.pos = Vec3::new(10.4, 6.0, 35.0);
        q.vel = Vec3::new(10.0, 0.0, 0.0);
        q.on_ground = false;

        let hover = StickInput { throttle: 0.42, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..120 {
            q.step(hover, &mut cfg, bando);
        }
        let (right, _, _) = q.rot.basis();
        assert!(q.wall_slide, "Sideways wall hit should engage wall_slide");
        assert!(
            right.y < -0.55,
            "Right side hitting wall should dip right side towards ground, right.y={:.3}",
            right.y
        );

        // Roll left away from right wall -> flies away cleanly
        let roll_away = StickInput { throttle: 0.58, yaw: 0.0, pitch: 0.0, roll: -0.60 };
        for _ in 0..160 {
            q.step(roll_away, &mut cfg, bando);
        }
        assert!(!q.wall_slide && q.pos.x < 9.3, "Rolling left should fly away from right wall, x={:.3}", q.pos.x);

        // 2. Gate post hit (Meadow Gate 0 left post at x=-2.4, z=22.0, height=3.6)
        let meadow = &TRACKS[0];
        let mut qg = QuadState::spawn(meadow, &cfg);
        qg.pos = Vec3::new(-2.4, 2.8, 21.3);
        qg.vel = Vec3::new(0.0, 0.0, 10.0);
        qg.on_ground = false;
        let mut reached_ground = false;
        let mut saw_angled_slide = false;
        for _ in 0..600 {
            qg.step(hover, &mut cfg, meadow);
            if qg.wall_slide && qg.rot.basis().2.y < -0.45 && qg.vel.y < -0.8 {
                saw_angled_slide = true;
            }
            if qg.on_ground {
                reached_ground = true;
                break;
            }
        }
        assert!(saw_angled_slide, "Hitting a gate post should trigger slow angled slide");
        assert!(reached_ground, "Sliding down gate post without escaping should ground the quad");
    }

    #[test]
    fn test_roof_landing_does_not_wall_slide() {
        let dive = &TRACKS[2]; // Tower crown top at y = 28.5, x: -4.5..4.5, z: 42.5..51.5
        let mut cfg = Config::default();
        let mut q = QuadState::spawn(dive, &cfg);
        q.pos = Vec3::new(0.0, 29.1, 47.0);
        q.vel = Vec3::new(0.0, -1.5, 0.0);
        q.on_ground = false;
        let idle = StickInput { throttle: 0.0, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..120 {
            q.step(idle, &mut cfg, dive);
        }
        assert!(!q.wall_slide, "Landing on top of a flat roof should NOT trigger wall_slide");
        assert!(q.on_ground, "Drone should settle grounded on top of the flat roof");
        let hh = cfg.quad.collision_half_height();
        assert!((q.pos.y - (28.5 + hh)).abs() < 0.05, "Should rest on roof surface, y={:.3}", q.pos.y);
    }

    #[test]
    fn test_imu_simplified_takeoff_hover_tilt_and_landing() {
        let track = &TRACKS[0];
        let mut cfg = Config::default();
        cfg.flight_mode = FlightMode::Acro; // IMU simplified mode must still self-level even when global mode is Acro!
        let mut q = QuadState::spawn(track, &cfg);
        q.control_source = FlightControlSource::ImuSimplified;
        let neutral = StickInput { throttle: 0.5, yaw: 0.0, pitch: 0.0, roll: 0.0 };

        // 1. Stays grounded until climb is pressed
        q.imu_climb_cmd = 0.0;
        for _ in 0..120 {
            q.step(neutral, &mut cfg, track);
        }
        assert!(q.on_ground && q.throttle_pct == 0, "Should stay idle on pad until climb is pressed");

        // 2. Press Climb -> lifts off cleanly
        q.imu_climb_cmd = 1.0;
        for _ in 0..240 {
            q.step(neutral, &mut cfg, track);
        }
        assert!(!q.on_ground && q.pos.y > 2.0, "Should take off and climb, y={:.2}", q.pos.y);

        // 3. Release Climb -> auto-hovers steadily with near-zero vertical drift
        q.imu_climb_cmd = 0.0;
        for _ in 0..240 {
            q.step(neutral, &mut cfg, track);
        }
        let hover_y = q.pos.y;
        for _ in 0..240 {
            q.step(neutral, &mut cfg, track);
        }
        assert!((q.pos.y - hover_y).abs() < 0.35, "Auto-hover should hold altitude steadily ({hover_y:.2} -> {:.2})", q.pos.y);

        // 4a. Straight forward tilt -> accelerates cleanly forward (+Z) while holding altitude
        let tilt_fwd = StickInput { throttle: 0.5, yaw: 0.0, pitch: 1.0, roll: 0.0 };
        let start_z = q.pos.z;
        for _ in 0..240 {
            q.step(tilt_fwd, &mut cfg, track);
            let (_, up, _) = q.rot.basis();
            assert!(up.y > 0.72, "Forward tilt must stay upright within 38 deg cap (up.y={:.2})", up.y);
        }
        assert!(q.pos.z > start_z + 2.0, "Forward tilt should fly forward, dz={:.2}", q.pos.z - start_z);

        // 4b. Diagonal full forward + right tilt + coordinated yaw -> stays upright & carves right
        let tilt_fwd_right = StickInput { throttle: 0.5, yaw: 0.6, pitch: 1.0, roll: 1.0 };
        for _ in 0..240 {
            q.step(tilt_fwd_right, &mut cfg, track);
            let (_, up, _) = q.rot.basis();
            assert!(up.y > 0.70, "Diagonal IMU tilt must stay upright within 38 deg cap (up.y={:.2})", up.y);
        }

        // 5. Hold Descend -> lands gently back on ground
        q.imu_climb_cmd = -1.0;
        for _ in 0..960 {
            q.step(neutral, &mut cfg, track);
            if q.on_ground {
                break;
            }
        }
        assert!(q.on_ground, "Holding descend should land cleanly on ground, y={:.2}", q.pos.y);
    }

    #[test]
    fn test_imu_mode_disables_flight_mode_switching() {
        let track = &TRACKS[0];
        let mut cfg = Config::default();
        cfg.flight_mode = FlightMode::Acro;
        let mut q = QuadState::spawn(track, &cfg);
        q.control_source = FlightControlSource::ImuSimplified;

        let sticks = StickInput { throttle: 0.5, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        let aux_toggle = AuxInputs { mode_toggle: true, ..AuxInputs::default() };
        q.apply_aux(aux_toggle, sticks, &mut cfg);
        assert_eq!(cfg.flight_mode, FlightMode::Acro, "mode_toggle must be ignored in IMU mode");

        let aux_switch = AuxInputs { mode_switch: Some(FlightMode::Angle), ..AuxInputs::default() };
        q.apply_aux(aux_switch, sticks, &mut cfg);
        assert_eq!(cfg.flight_mode, FlightMode::Acro, "mode_switch must be ignored in IMU mode");

        // Switching back to Controller re-enables mode changes
        q.control_source = FlightControlSource::Controller;
        q.apply_aux(aux_switch, sticks, &mut cfg);
        assert_eq!(cfg.flight_mode, FlightMode::Angle, "mode_switch should work in Controller mode");
    }

    #[test]
    fn test_zero_throttle_freefall_and_punchout_ballistic_momentum() {
        use crate::config::QuadClass;

        let track = &TRACKS[0];
        let zero = StickInput { throttle: 0.0, yaw: 0.0, pitch: 0.0, roll: 0.0 };

        // 1. Air75 II falling from rest at 0% throttle must accelerate near full gravity (~9.6+ m/s after 1s)
        let mut cfg_whoop = Config::default();
        cfg_whoop.set_quad(QuadClass::Air75II);
        let mut q_whoop = QuadState::spawn(track, &cfg_whoop);
        q_whoop.pos = Vec3::new(0.0, 200.0, 0.0);
        q_whoop.on_ground = false;
        for _ in 0..240 {
            q_whoop.step(zero, &mut cfg_whoop, track);
        }
        assert!(
            q_whoop.vel.y < -9.3,
            "Zero-throttle freefall after 1s should accelerate with real gravity, got vy={:.2}",
            q_whoop.vel.y
        );

        // Continue to near-terminal velocity (3s total): must not float down slowly
        for _ in 0..480 {
            q_whoop.step(zero, &mut cfg_whoop, track);
        }
        let whoop_dive_vy = q_whoop.vel.y;
        assert!(whoop_dive_vy < -20.0, "Whoop dive speed should exceed 20 m/s, got {:.2}", whoop_dive_vy);

        // 2. Heavier 5" Freestyle quad must fall faster and carry more momentum than a 35g whoop
        let mut cfg_5 = Config::default();
        cfg_5.set_quad(QuadClass::Freestyle5);
        let mut q_5 = QuadState::spawn(track, &cfg_5);
        q_5.pos = Vec3::new(0.0, 300.0, 0.0);
        q_5.on_ground = false;
        for _ in 0..720 {
            q_5.step(zero, &mut cfg_5, track);
        }
        assert!(
            q_5.vel.y < whoop_dive_vy - 4.0,
            "630g 5-inch quad ({:.2} m/s) must dive significantly faster than 35g whoop ({:.2} m/s)",
            q_5.vel.y,
            whoop_dive_vy
        );

        // 3. High-speed punchout -> cut throttle + yaw/roll turn must preserve forward momentum (no mid-air brake)
        let mut q_coast = QuadState::spawn(track, &cfg_5);
        q_coast.pos = Vec3::new(0.0, 80.0, 0.0);
        q_coast.vel = Vec3::new(0.0, 0.0, 20.0);
        q_coast.on_ground = false;
        let turn_zero = StickInput { throttle: 0.0, yaw: 0.7, pitch: 0.2, roll: 0.6 };
        for _ in 0..240 {
            q_coast.step(turn_zero, &mut cfg_5, track);
        }
        let horiz_speed = (q_coast.vel.x * q_coast.vel.x + q_coast.vel.z * q_coast.vel.z).sqrt();
        assert!(
            horiz_speed > 16.0,
            "5-inch quad coasting & turning at 0% throttle should retain momentum (>16 m/s from 20 m/s), got {:.2}",
            horiz_speed
        );

        // 4. Vertical power punch -> chop throttle carries substantial ballistic upward coast before falling
        let mut q_punch = QuadState::spawn(track, &cfg_whoop);
        let full_thr = StickInput { throttle: 1.0, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..144 {
            q_punch.step(full_thr, &mut cfg_whoop, track);
        }
        let y_at_cut = q_punch.pos.y;
        let mut peak_y = y_at_cut;
        for _ in 0..360 {
            q_punch.step(zero, &mut cfg_whoop, track);
            peak_y = peak_y.max(q_punch.pos.y);
        }
        assert!(
            peak_y - y_at_cut > 3.0 && peak_y - y_at_cut < 5.2,
            "Punchout -> 0% throttle should carry crisp non-floaty ballistic coast upward (3.0..5.2m), got +{:.2}m",
            peak_y - y_at_cut
        );
    }

    #[test]
    fn test_tinywhoop_580_680mah_throttle_cut_and_cornering_bite() {
        use crate::config::QuadClass;

        let track = &TRACKS[0];
        let zero = StickInput { throttle: 0.0, yaw: 0.0, pitch: 0.0, roll: 0.0 };

        // 1. Air75 II & Meteor75 Pro II on 580mAh and 680mAh must scrub horizontal glide
        //    decisively when throttle is cut (much tighter than a 5" open-prop quad).
        let mut cfg_5 = Config::default();
        cfg_5.set_quad(QuadClass::Freestyle5);
        let mut q5 = QuadState::spawn(track, &cfg_5);
        q5.pos = Vec3::new(0.0, 40.0, 0.0);
        q5.vel = Vec3::new(0.0, 0.0, 12.0);
        q5.on_ground = false;
        for _ in 0..240 {
            q5.step(zero, &mut cfg_5, track);
        }
        let coast_5 = q5.pos.z;

        for quad_cls in [QuadClass::Air75II, QuadClass::Meteor75ProII] {
            for pack in [BatteryPack::LavaII580, BatteryPack::LavaII680] {
                let mut cfg = Config::default();
                cfg.set_quad(quad_cls);
                cfg.set_battery_pack(pack);
                let min_twr = if quad_cls == QuadClass::Meteor75ProII && pack == BatteryPack::LavaII680 {
                    3.75
                } else {
                    4.0
                };
                assert!(
                    cfg.effective_twr() >= min_twr,
                    "{:?} {:?} should feel lively (TWR >= {:.2}:1), got {:.2}:1",
                    quad_cls,
                    pack,
                    min_twr,
                    cfg.effective_twr()
                );

                // Horizontal throttle-cut throw from 12 m/s over 1.0s: carries realistic ballistic
                // weight (vz > 7.0 m/s) while still shorter than an open-prop 630g 5" quad
                let mut q = QuadState::spawn(track, &cfg);
                q.pos = Vec3::new(0.0, 40.0, 0.0);
                q.vel = Vec3::new(0.0, 0.0, 12.0);
                q.on_ground = false;
                for _ in 0..240 {
                    q.step(zero, &mut cfg, track);
                }
                assert!(
                    q.pos.z < coast_5 - 0.8 && q.vel.z > 7.0 && q.vel.z < 9.5,
                    "{:?} {:?} should sling momentum cleanly on throttle cut while shorter than 5\" (z={:.2}m vs 5\":{:.2}m, vz={:.2} m/s)",
                    quad_cls,
                    pack,
                    q.pos.z,
                    coast_5,
                    q.vel.z
                );

                // Uncoordinated pure roll (+X thrust, zero -Z thrust): builds strong +X exit speed
                // while battery weight genuinely drifts/throws wide along +Z instead of rail-braking!
                let mut qc = QuadState::spawn(track, &cfg);
                qc.pos = Vec3::new(0.0, 15.0, 0.0);
                qc.vel = Vec3::new(0.0, 0.0, 10.0);
                qc.rot = Quat::from_axis_angle(Vec3::FORWARD, -48.0_f32.to_radians());
                qc.on_ground = false;
                let corner_thr = StickInput { throttle: 0.58, yaw: 0.0, pitch: 0.0, roll: 0.0 };
                for _ in 0..120 {
                    qc.step(corner_thr, &mut cfg, track);
                }
                assert!(
                    qc.vel.x > 6.5 && qc.vel.z > 3.5 && qc.vel.z < 6.8,
                    "{:?} {:?} should accelerate crisply into +X while carrying realistic (non-ice-skating) +Z throw (vx={:.2}, vz={:.2})",
                    quad_cls,
                    pack,
                    qc.vel.x,
                    qc.vel.z
                );

                // Coordinated banked apex (yawed 30 deg into +X + banked 52 deg so thrust both brakes +Z and drives +X):
                // redirects entry momentum crisply around the corner!
                let mut q_carve = QuadState::spawn(track, &cfg);
                q_carve.pos = Vec3::new(0.0, 15.0, 0.0);
                q_carve.vel = Vec3::new(0.0, 0.0, 10.0);
                let apex_rot = Quat::from_axis_angle(Vec3::UP, 30.0_f32.to_radians())
                    .mul(Quat::from_axis_angle(Vec3::FORWARD, -52.0_f32.to_radians()));
                q_carve.rot = apex_rot;
                q_carve.on_ground = false;
                let catch_thr = StickInput { throttle: 0.68, yaw: 0.0, pitch: 0.0, roll: 0.0 };
                for _ in 0..120 {
                    q_carve.rot = apex_rot;
                    q_carve.step(catch_thr, &mut cfg, track);
                }
                assert!(
                    q_carve.vel.x > 6.5 && q_carve.vel.z < 4.5,
                    "{:?} {:?} coordinated banked throttle-catch should carve corner cleanly (vx={:.2}, vz={:.2})",
                    quad_cls,
                    pack,
                    q_carve.vel.x,
                    q_carve.vel.z
                );
            }
        }
    }

    #[test]
    fn test_air75_680mah_falls_with_weight_and_carries_zero_throttle_throw() {
        use crate::config::QuadClass;

        let track = &TRACKS[0];
        let zero = StickInput { throttle: 0.0, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        let toss_sticks = StickInput { throttle: 0.0, yaw: 0.0, pitch: -0.5, roll: 0.8 };

        // (vy@1s, vy@3s) upright, vy@2s banked 75deg, toss (drop, forward carry)
        let run = |pack: BatteryPack| -> (f32, f32, f32, f32, f32) {
            let mut cfg = Config::default();
            cfg.set_quad(QuadClass::Air75II);
            cfg.set_battery_pack(pack);

            let mut q = QuadState::spawn(track, &cfg);
            q.pos = Vec3::new(0.0, 300.0, 0.0);
            q.on_ground = false;
            let mut v1 = 0.0;
            for i in 0..720 {
                q.step(zero, &mut cfg, track);
                if i == 239 {
                    v1 = q.vel.y;
                }
            }
            let v3 = q.vel.y;

            let mut qb = QuadState::spawn(track, &cfg);
            qb.pos = Vec3::new(0.0, 300.0, 0.0);
            qb.on_ground = false;
            qb.rot = Quat::from_axis_angle(Vec3::FORWARD, -75.0_f32.to_radians());
            for _ in 0..480 {
                qb.step(zero, &mut cfg, track);
            }

            let mut qt = QuadState::spawn(track, &cfg);
            qt.pos = Vec3::new(0.0, 100.0, 0.0);
            qt.vel = Vec3::new(0.0, 7.0, 11.0);
            qt.on_ground = false;
            for _ in 0..360 {
                qt.step(toss_sticks, &mut cfg, track);
            }
            (v1, v3, qb.vel.y, 100.0 - qt.pos.y, qt.pos.z)
        };

        let stock = run(BatteryPack::Stock);
        let heavy = run(BatteryPack::LavaII680);

        // 1. Zero-throttle freefall: no phantom idle lift, near-full gravity in the first second
        assert!(heavy.0 < -9.95, "680mAh 1s freefall should be near full gravity, got vy={:.2}", heavy.0);
        assert!(heavy.1 < -21.0, "680mAh 3s dive should exceed 21 m/s, got vy={:.2}", heavy.1);
        assert!(heavy.1 < stock.1, "680mAh ({:.2}) must dive faster than stock ({:.2})", heavy.1, stock.1);

        // 2. Banked/tumbling freefall must not hit a sideways duct airbrake
        assert!(heavy.2 < -14.5, "680mAh banked 75deg fall after 2s should exceed 14.5 m/s, got vy={:.2}", heavy.2);
        assert!(heavy.2 < stock.2, "680mAh banked fall ({:.2}) must outpace stock ({:.2})", heavy.2, stock.2);

        // 3. Zero-throttle toss: drops with real weight and the heavier pack carries further
        assert!(heavy.3 > 15.2, "680mAh toss should drop >15.2m in 1.5s, got {:.2}m", heavy.3);
        assert!(heavy.4 > stock.4, "680mAh toss carry ({:.2}m) must exceed stock ({:.2}m)", heavy.4, stock.4);
    }

    #[test]
    fn test_independent_roll_pitch_yaw_rates() {
        use crate::config::AxisRates;

        let track = &TRACKS[0];
        let mut cfg = Config::default();
        cfg.flight_mode = FlightMode::Acro;
        cfg.prop_wash = PropWashLevel::Off;
        cfg.roll_rates = AxisRates::new(200, 800, 0);
        cfg.pitch_rates = AxisRates::new(100, 400, 0);
        cfg.yaw_rates = AxisRates::new(80, 300, 0);

        // 1. Pure roll + yaw reaches full 800 d/s roll and 300 d/s yaw
        let mut qr = QuadState::spawn(track, &cfg);
        qr.pos = Vec3::new(0.0, 40.0, 0.0);
        qr.on_ground = false;
        let full_roll_yaw = StickInput { throttle: 0.45, yaw: 1.0, pitch: 0.0, roll: 1.0 };
        for _ in 0..120 {
            qr.step(full_roll_yaw, &mut cfg, track);
        }
        let roll_dps = (-qr.omega.z).to_degrees();
        let yaw_dps = qr.omega.y.to_degrees();
        assert!((roll_dps - 800.0).abs() < 15.0, "roll expected ~800 d/s, got {roll_dps:.1}");
        assert!((yaw_dps - 300.0).abs() < 15.0, "yaw expected ~300 d/s, got {yaw_dps:.1}");

        // 2. Pure pitch reaches full 400 d/s pitch
        let mut qp = QuadState::spawn(track, &cfg);
        qp.pos = Vec3::new(0.0, 40.0, 0.0);
        qp.on_ground = false;
        let full_pitch = StickInput { throttle: 0.45, yaw: 0.0, pitch: 1.0, roll: 0.0 };
        for _ in 0..120 {
            qp.step(full_pitch, &mut cfg, track);
        }
        let pitch_dps = qp.omega.x.to_degrees();
        assert!((pitch_dps - 400.0).abs() < 15.0, "pitch expected ~400 d/s, got {pitch_dps:.1}");

        // 3. Corner (1.0, 1.0) circularly clamps to unit disc while preserving 2:1 roll/pitch ratio
        let mut qc = QuadState::spawn(track, &cfg);
        qc.pos = Vec3::new(0.0, 40.0, 0.0);
        qc.on_ground = false;
        let full_corner = StickInput { throttle: 0.45, yaw: 1.0, pitch: 1.0, roll: 1.0 };
        for _ in 0..120 {
            qc.step(full_corner, &mut cfg, track);
        }
        let inv_sqrt2 = std::f32::consts::FRAC_1_SQRT_2;
        assert!(((-qc.omega.z).to_degrees() - 800.0 * inv_sqrt2).abs() < 15.0);
        assert!((qc.omega.x.to_degrees() - 400.0 * inv_sqrt2).abs() < 15.0);
    }

    #[test]
    fn test_tinywhoop_compact_low_profile_collision_envelope() {
        use crate::config::QuadClass;

        let track = &TRACKS[0]; // Meadow Loop: hay bale at x=5.5..8.2, y=0..1.4, z=34.0..36.2
        let mut cfg_whoop = Config::default();
        cfg_whoop.set_quad(QuadClass::Air75II);
        let mut cfg_5 = Config::default();
        cfg_5.set_quad(QuadClass::Freestyle5);

        let qw = QuadState::spawn(track, &cfg_whoop);
        let q5 = QuadState::spawn(track, &cfg_5);
        assert!(
            qw.pos.y <= 0.06 && qw.pos.y < q5.pos.y,
            "Air75 II should rest low like a tinywhoop (y={:.3}m) and shorter than 5\" (y={:.3}m)",
            qw.pos.y,
            q5.pos.y
        );

        // Skimming 9cm above a 1.4m hay bale (y=1.49): tinywhoop (half_h=0.05) clears cleanly!
        let mut q_skim = QuadState::spawn(track, &cfg_whoop);
        q_skim.pos = Vec3::new(6.8, 1.49, 33.5);
        q_skim.vel = Vec3::new(0.0, 0.0, 10.0);
        q_skim.on_ground = false;
        let hover = StickInput { throttle: 0.34, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..60 {
            q_skim.step(hover, &mut cfg_whoop, track);
        }
        assert!(
            !q_skim.wall_slide && q_skim.pos.z > 35.0,
            "Low-profile tinywhoop should skim cleanly 9cm over hay bale without snagging, z={:.2}, wall_slide={}",
            q_skim.pos.z,
            q_skim.wall_slide
        );
    }

    #[test]
    fn test_circling_never_scores_barrel_roll_but_real_roll_does() {
        let track = &TRACKS[0];

        // 1. Flying in continuous pitched/banked circles in Acro, Horizon, and Angle must NEVER
        //    award BARREL ROLL points (even after multiple full 360-deg orbits!)
        for mode in [FlightMode::Acro, FlightMode::Horizon, FlightMode::Angle] {
            let mut cfg = Config::default();
            cfg.flight_mode = mode;
            cfg.game_mode = GameMode::Freestyle;
            let mut q = QuadState::spawn(track, &cfg);
            q.pos = Vec3::new(0.0, 35.0, 0.0);
            q.on_ground = false;
            // Pitch forward 35 deg and circle steadily with yaw + small coordinated roll
            if mode == FlightMode::Acro {
                q.rot = Quat::from_axis_angle(Vec3::RIGHT, 32.0_f32.to_radians());
            }
            let circle = if mode == FlightMode::Acro {
                // Coordinated level-ish turn in Acro (yaw + matching roll, never going inverted)
                StickInput { throttle: 0.44, yaw: 0.55, pitch: 0.0, roll: 0.12 }
            } else {
                // Pitched forward + banked turn in Angle / Horizon
                StickInput { throttle: 0.48, yaw: 0.70, pitch: 0.45, roll: 0.35 }
            };
            for _ in 0..1200 {
                // Keep altitude above trick floor while circling for 5 full seconds
                if q.pos.y < 20.0 {
                    q.pos.y = 35.0;
                }
                q.step(circle, &mut cfg, track);
                // Guard against Acro drifting past 90 deg during synthetic open-loop circle
                if mode == FlightMode::Acro && q.rot.basis().1.y < 0.35 {
                    q.rot = Quat::from_axis_angle(Vec3::RIGHT, 32.0_f32.to_radians());
                }
            }
            assert_eq!(
                q.score, 0,
                "{:?}: flying in circles must NEVER award barrel roll points, got score={} ({})",
                mode, q.score, q.combo_text
            );
        }

        // 2. A genuine 360-deg barrel roll (passing inverted and completing upright) MUST score +200
        let mut cfg = Config::default();
        cfg.flight_mode = FlightMode::Acro;
        cfg.game_mode = GameMode::Freestyle;
        let mut qr = QuadState::spawn(track, &cfg);
        qr.pos = Vec3::new(0.0, 35.0, 0.0);
        qr.on_ground = false;
        let full_roll = StickInput { throttle: 0.40, yaw: 0.0, pitch: 0.0, roll: 1.0 };
        for _ in 0..240 {
            qr.step(full_roll, &mut cfg, track);
        }
        assert!(
            qr.score >= 200,
            "Genuine 360-deg barrel roll must award BARREL ROLL +200, got score={}",
            qr.score
        );
    }

    #[test]
    fn test_gate_bottom_and_top_banner_are_solid() {
        let track = &TRACKS[0]; // Meadow Loop: Gate 0 ground at (0,0,22), Gate 2 elevated at (52,2.0,66, yaw=90)
        let mut cfg = Config::default();
        cfg.game_mode = GameMode::Freestyle;

        // 1. Ground gate solid bottom bar (z=22, y=0.0..0.24): low drone hitting it must collide!
        let mut q_bot = QuadState::spawn(track, &cfg);
        q_bot.pos = Vec3::new(0.0, 0.14, 21.5);
        q_bot.vel = Vec3::new(0.0, 0.0, 10.0);
        q_bot.on_ground = false;
        let idle = StickInput { throttle: 0.25, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..24 {
            q_bot.step(idle, &mut cfg, track);
        }
        assert!(
            q_bot.pos.z < 22.0,
            "Ground gate bottom crossbar must be solid and block passing through at y=0.14, got z={:.2}",
            q_bot.pos.z
        );

        // 2. Elevated gate (Meadow Gate 2 at x=52, y=2.0, z=66, yaw=90 -> forward is +X):
        //    Flying horizontally into its bottom crossbar at y=2.0 must collide cleanly!
        let mut q_elev = QuadState::spawn(track, &cfg);
        q_elev.pos = Vec3::new(51.4, 2.0, 66.0);
        q_elev.vel = Vec3::new(10.0, 0.0, 0.0);
        q_elev.on_ground = false;
        for _ in 0..24 {
            q_elev.step(idle, &mut cfg, track);
        }
        assert!(
            q_elev.pos.x < 52.0 && q_elev.vel.x < 4.0,
            "Elevated gate bottom crossbar must be solid, got x={:.2}, vx={:.2}",
            q_elev.pos.x,
            q_elev.vel.x
        );

        // 3. Top banner above Gate 0 (top_y=3.6, crossbar 3.42..3.78, banner 3.78..4.14):
        //    Flying into the top banner at y=3.95 must collide instead of clipping through!
        let mut q_top = QuadState::spawn(track, &cfg);
        q_top.pos = Vec3::new(0.0, 3.95, 21.5);
        q_top.vel = Vec3::new(0.0, 0.0, 10.0);
        q_top.on_ground = false;
        for _ in 0..24 {
            q_top.step(idle, &mut cfg, track);
        }
        assert!(
            q_top.pos.z < 22.0 && q_top.vel.z < 4.0,
            "Gate top banner must be solid (no clipping through top of gate), got z={:.2}, vz={:.2}",
            q_top.pos.z,
            q_top.vel.z
        );
    }

    #[test]
    fn test_tinywhoop_hover_sweet_spot_and_realistic_top_speed() {
        use crate::config::QuadClass;

        let track = &TRACKS[0];
        let mut cfg = Config::default();
        cfg.set_quad(QuadClass::Air75II);
        cfg.set_battery_pack(BatteryPack::LavaII580);

        // 1. At 33% throttle (near thr_mid=32), Air75 II should hover calmly (not rocket upward!)
        let mut qh = QuadState::spawn(track, &cfg);
        qh.pos = Vec3::new(0.0, 15.0, 0.0);
        qh.on_ground = false;
        let hover_stick = StickInput { throttle: 0.33, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..240 {
            qh.step(hover_stick, &mut cfg, track);
        }
        assert!(
            qh.vel.y.abs() < 2.2,
            "Air75 II should hover calmly near 33% throttle, got vy={:.2} m/s",
            qh.vel.y
        );

        // 2. Full-throttle pitched-forward cruise on Air75 II should stay in realistic 75mm whoop speed band (~35-68 km/h)
        let mut qs = QuadState::spawn(track, &cfg);
        qs.pos = Vec3::new(0.0, 20.0, 0.0);
        qs.rot = Quat::from_axis_angle(Vec3::RIGHT, 35.0_f32.to_radians());
        qs.on_ground = false;
        let fast = StickInput { throttle: 0.90, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..480 {
            qs.rot = Quat::from_axis_angle(Vec3::RIGHT, 35.0_f32.to_radians());
            qs.step(fast, &mut cfg, track);
        }
        let spd = qs.speed_kmh();
        assert!(
            spd > 35.0 && spd < 72.0,
            "Air75 II full-send forward speed should sit in realistic 75mm whoop band (35-72 km/h), got {:.1} km/h",
            spd
        );
    }

    #[test]
    fn test_hover_drift_and_heavy_battery_cornering_weight_throw() {
        use crate::config::QuadClass;

        let track = &TRACKS[0];
        let hover_in = StickInput { throttle: 0.34, yaw: 0.0, pitch: 0.0, roll: 0.0 };

        // 1. Hands-off hover in both Acro and Angle drifts organically (never frozen like GPS hold),
        //    and low ground-effect hover near the floor slips wider than high-altitude hover.
        for mode in [FlightMode::Acro, FlightMode::Angle] {
            let mut cfg_hi = Config::default();
            cfg_hi.flight_mode = mode;
            let mut q_hi = QuadState::spawn(track, &cfg_hi);
            q_hi.pos = Vec3::new(-30.0, 12.0, -30.0);
            q_hi.on_ground = false;

            let mut cfg_lo = Config::default();
            cfg_lo.flight_mode = mode;
            let mut q_lo = QuadState::spawn(track, &cfg_lo);
            q_lo.pos = Vec3::new(-30.0, 0.32, -30.0);
            q_lo.on_ground = false;

            for _ in 0..480 {
                q_hi.step(hover_in, &mut cfg_hi, track);
                if q_lo.pos.y < 0.22 {
                    q_lo.pos.y = 0.28;
                    q_lo.vel.y = q_lo.vel.y.max(0.0);
                }
                q_lo.step(hover_in, &mut cfg_lo, track);
            }
            let drift_hi = ((q_hi.pos.x + 30.0).powi(2) + (q_hi.pos.z + 30.0).powi(2)).sqrt();
            let drift_lo = ((q_lo.pos.x + 30.0).powi(2) + (q_lo.pos.z + 30.0).powi(2)).sqrt();
            assert!(
                drift_hi > 0.35 && drift_hi < 6.5,
                "{:?}: 2s hands-off mid-air hover should drift organically (0.35..6.5m), got {:.2}m",
                mode,
                drift_hi
            );
            assert!(
                drift_lo > drift_hi,
                "{:?}: low ground-effect cushion hover ({:.2}m) should slip wider than high hover ({:.2}m)",
                mode,
                drift_lo,
                drift_hi
            );
        }

        // 2. Sharp-turn throttle-chop -> snap-bank entry: heavier batteries (Stock -> 580mAh -> 680mAh)
        //    and heavier tinywhoops (Whoop65 -> Air75II -> Meteor75ProII) throw more weight wide!
        let measure_turn_slide = |quad_cls: QuadClass, pack: BatteryPack| -> (f32, f32) {
            let mut cfg = Config::default();
            cfg.set_quad(quad_cls);
            cfg.set_battery_pack(pack);
            let mut q = QuadState::spawn(track, &cfg);
            q.pos = Vec3::new(0.0, 25.0, 0.0);
            q.vel = Vec3::new(0.0, 0.0, 11.5);
            q.on_ground = false;

            // Phase A (0.25s): chop throttle while whipping yaw + roll into a sharp 90-deg right turn
            let chop_turn = StickInput { throttle: 0.0, yaw: 0.85, pitch: 0.15, roll: 0.85 };
            for _ in 0..60 {
                q.step(chop_turn, &mut cfg, track);
            }
            // Phase B (0.45s): banked 52 deg into +X, catch on 62% throttle -> measure wide +Z slide & peak wash
            let catch_rot = Quat::from_axis_angle(Vec3::UP, 75.0_f32.to_radians())
                .mul(Quat::from_axis_angle(Vec3::RIGHT, 52.0_f32.to_radians()));
            q.rot = catch_rot;
            let catch = StickInput { throttle: 0.62, yaw: 0.0, pitch: 0.0, roll: 0.0 };
            let mut peak_wash = 0.0_f32;
            for _ in 0..108 {
                q.rot = catch_rot;
                q.step(catch, &mut cfg, track);
                peak_wash = peak_wash.max(q.prop_wash_level);
            }
            (q.pos.z, peak_wash)
        };

        let (z_stock, _) = measure_turn_slide(QuadClass::Air75II, BatteryPack::Stock);
        let (z_580, _) = measure_turn_slide(QuadClass::Air75II, BatteryPack::LavaII580);
        let (z_680, wash_680) = measure_turn_slide(QuadClass::Air75II, BatteryPack::LavaII680);
        assert!(
            z_580 > z_stock && z_680 > z_580,
            "Heavier packs on Air75 II must sling wider through sharp turns: Stock={z_stock:.2}m < 580={z_580:.2}m < 680={z_680:.2}m"
        );
        assert!(
            wash_680 > 0.02,
            "Catching a sharp high-speed turn on a heavy 680mAh pack should excite cornering propwash, got {wash_680:.3}"
        );

        let (z_w65, _) = measure_turn_slide(QuadClass::Whoop65, BatteryPack::Stock);
        let (z_m75, _) = measure_turn_slide(QuadClass::Meteor75ProII, BatteryPack::LavaII680);
        assert!(
            z_m75 > z_680 && z_680 > z_w65,
            "48g Meteor75 Pro II ({z_m75:.2}m) > 38g Air75 II ({z_680:.2}m) > 27g 65mm Whoop ({z_w65:.2}m) cornering throw"
        );
    }

    #[test]
    fn test_grazing_underside_and_throttle_escape_never_trap_drone() {
        // 1. Gently brushing a wall face must NOT latch wall_slide or pull the drone down
        let dive = &TRACKS[2]; // Dive Tower front face at z = 44.0
        let mut cfg = Config::default();
        cfg.flight_mode = FlightMode::Acro;
        let r_xy = cfg.quad.collision_radius_xy();
        let mut q = QuadState::spawn(dive, &cfg);
        q.pos = Vec3::new(0.0, 5.0, 44.0 - r_xy - 0.02);
        q.vel = Vec3::new(0.0, 0.0, 0.4); // gentle brush
        q.on_ground = false;
        let hover = StickInput { throttle: 0.45, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..60 {
            q.step(hover, &mut cfg, dive);
        }
        assert!(
            !q.wall_slide,
            "Gentle graze near an object must NOT trap drone in wall_slide"
        );

        // 2. Hitting an underside (bridge deck at y=9.5 on Figure 8) must NOT latch wall_slide
        let fig8 = &TRACKS[1];
        let mut qu = QuadState::spawn(fig8, &cfg);
        qu.pos = Vec3::new(0.0, 9.2, 27.5);
        qu.vel = Vec3::new(0.0, 4.0, 0.0);
        qu.on_ground = false;
        for _ in 0..24 {
            qu.step(hover, &mut cfg, fig8);
        }
        assert!(
            !qu.wall_slide,
            "Bumping an overhead underside must NOT engage downward wall_slide"
        );

        // 3. After slamming into a wall in Acro mode, punching throttle breaks free cleanly
        //    without snapping back into wall_slide
        let mut qa = QuadState::spawn(dive, &cfg);
        qa.pos = Vec3::new(0.0, 6.0, 43.2);
        qa.vel = Vec3::new(0.0, 0.0, 11.0);
        qa.on_ground = false;
        for _ in 0..48 {
            qa.step(hover, &mut cfg, dive);
        }
        assert!(qa.wall_slide);
        let punch = StickInput { throttle: 0.80, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..96 {
            qa.step(punch, &mut cfg, dive);
        }
        assert!(
            !qa.wall_slide && qa.pos.y > 6.5 && qa.pos.z < 44.0 - r_xy - 0.5,
            "Punching throttle must break free cleanly from wall_slide, y={:.2}, z={:.2}, wall_slide={}",
            qa.pos.y,
            qa.pos.z,
            qa.wall_slide
        );
    }

    #[test]
    fn test_crash_flip_requires_disarming_first_when_arm_aux_connected() {
        let mut cfg = Config::default();
        cfg.aux_arm = AuxBinding::Axis { code: 2, invert: false };
        cfg.aux_turtle = AuxBinding::Button { code: 304 };
        let track = &TRACKS[0];
        let mut quad = QuadState::spawn(track, &cfg);
        let idle = StickInput::default();

        // Arm the quad normally via ARM AUX
        let aux_armed = AuxInputs {
            arm_aux_connected: true,
            arm_switch: Some(true),
            turtle_switch: Some(false),
            ..AuxInputs::default()
        };
        quad.apply_aux(aux_armed, idle, &mut cfg);
        assert!(quad.armed);
        assert!(!quad.turtle_mode);

        // Flip quad upside down on ground, try to engage Crash Flip WHILE ARMED -> must be blocked!
        quad.rot = Quat::from_axis_angle(Vec3::FORWARD, std::f32::consts::PI);
        quad.on_ground = true;
        let aux_turtle_while_armed = AuxInputs {
            arm_aux_connected: true,
            arm_switch: Some(true),
            turtle_switch: Some(true),
            ..AuxInputs::default()
        };
        quad.apply_aux(aux_turtle_while_armed, idle, &mut cfg);
        assert!(!quad.turtle_mode, "Turtle mode must NOT engage while armed");

        // Disarm first with Crash Flip switch engaged -> turtle_mode arms cleanly
        let aux_disarm_turtle = AuxInputs {
            arm_aux_connected: true,
            arm_switch: Some(false),
            turtle_switch: Some(true),
            ..AuxInputs::default()
        };
        quad.apply_aux(aux_disarm_turtle, idle, &mut cfg);
        assert!(!quad.armed);
        assert!(quad.turtle_mode, "Turtle mode should engage once disarmed");
        assert!(quad.is_upside_down_or_crashed(), "Disarmed upside-down/turtle quad must suppress disarm stats");

        // Re-arm -> turtle_active engages and allows flipping upright
        quad.apply_aux(aux_turtle_while_armed, idle, &mut cfg);
        assert!(quad.armed);
        assert!(quad.turtle_mode);
        quad.step(idle, &mut cfg, track);
        assert!(quad.turtle_active, "Re-arming with turtle_mode enabled must activate Crash Flip");

        // Flip upright while armed in Crash Flip, then turn Crash Flip switch OFF while STILL ARMED:
        // Betaflight does NOT exit Crash Flip while armed — must require disarm + re-arm!
        quad.rot = Quat::IDENTITY;
        quad.on_ground = true;
        quad.apply_aux(aux_armed, idle, &mut cfg);
        assert!(quad.armed);
        assert!(quad.turtle_mode, "Disabling Crash Flip switch while armed must NOT exit turtle_mode");
        let throttle_up = StickInput { throttle: 0.6, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        quad.step(throttle_up, &mut cfg, track);
        assert!(quad.turtle_active, "Quad must stay in Crash Flip until disarmed");
        assert_eq!(quad.throttle_pct, 0, "Normal throttle must remain disabled until disarmed and re-armed");

        // Disarm while Crash Flip switch is STILL ON -> must keep Crash Flip enabled!
        quad.apply_aux(aux_disarm_turtle, idle, &mut cfg);
        assert!(!quad.armed);
        assert!(quad.turtle_mode, "Crash Flip must remain enabled while switch is still on");
        quad.step(idle, &mut cfg, track);
        assert!(!quad.turtle_active);

        // Re-arm with Crash Flip switch STILL ON -> stays in Crash Flip (no normal throttle)
        quad.apply_aux(aux_turtle_while_armed, idle, &mut cfg);
        assert!(quad.armed);
        assert!(quad.turtle_mode, "Re-arming with Crash Flip switch still on must stay in Crash Flip");
        quad.step(throttle_up, &mut cfg, track);
        assert!(quad.turtle_active);
        assert_eq!(quad.throttle_pct, 0, "Normal throttle must stay disabled while Crash Flip switch is still on");

        // Disarm with Crash Flip switch OFF -> exits Crash Flip cleanly
        let aux_disarm_off = AuxInputs {
            arm_aux_connected: true,
            arm_switch: Some(false),
            turtle_switch: Some(false),
            ..AuxInputs::default()
        };
        quad.apply_aux(aux_disarm_off, idle, &mut cfg);
        assert!(!quad.armed);
        assert!(!quad.turtle_mode, "Disarming with Crash Flip switch off should clear turtle_mode");
        quad.step(idle, &mut cfg, track);
        assert!(!quad.turtle_active);

        // Re-arm normally -> back to normal flight
        quad.apply_aux(aux_armed, idle, &mut cfg);
        assert!(quad.armed);
        assert!(!quad.turtle_mode);
        quad.step(throttle_up, &mut cfg, track);
        assert!(!quad.turtle_active);
        assert!(quad.throttle_pct > 0, "Normal throttle should resume after disarm and re-arm");
    }

    #[test]
    fn test_freestyle_hit_and_crash_lose_points_and_track_top_score() {
        let mut cfg = Config::default();
        cfg.game_mode = GameMode::Freestyle;
        cfg.track_index = 2; // Dive Tower
        let dive = &TRACKS[2];
        let mut quad = QuadState::spawn(dive, &cfg);
        quad.has_flown = true;
        quad.score = 500;

        // First step records 500 as the map's Freestyle top score
        let hover = StickInput { throttle: 0.35, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        quad.pos = Vec3::new(0.0, 6.0, 20.0);
        quad.on_ground = false;
        quad.step(hover, &mut cfg, dive);
        assert_eq!(cfg.top_score(2, GameMode::Freestyle), 500);

        // Slam into the Dive Tower front wall -> loses 100 pts (hard slam tier) and marks crashed
        quad.pos = Vec3::new(0.0, 6.0, 43.2);
        quad.vel = Vec3::new(0.0, 0.0, 10.0);
        for _ in 0..30 {
            quad.step(hover, &mut cfg, dive);
        }
        assert!(quad.crashed, "Wall hit should mark quad crashed");
        assert!(quad.is_upside_down_or_crashed(), "Crashed quad must suppress disarm stats");
        assert_eq!(quad.score, 400, "Hard obstacle slam in Freestyle should deduct 100 pts");
        assert_eq!(cfg.top_score(2, GameMode::Freestyle), 500, "Top score must remain 500 after losing points");

        // Hard ground crash after cooldown -> loses 100 pts
        quad.crash_penalty_cooldown = 0.0;
        quad.pos = Vec3::new(15.0, 0.08, 43.2);
        quad.vel = Vec3::new(0.0, -8.0, 0.0);
        quad.on_ground = false;
        for _ in 0..5 {
            quad.step(StickInput::default(), &mut cfg, dive);
        }
        assert_eq!(quad.score, 300, "Hard ground crash in Freestyle should deduct 100 pts");
    }

    #[test]
    fn test_mobula7_freestyle_hd_and_lava480_physics() {
        use crate::config::QuadClass;
        let track = &TRACKS[0];
        let mut cfg = Config::default();
        cfg.set_quad(QuadClass::Mobula7FreestyleHD);
        cfg.set_battery_pack(BatteryPack::LavaII480);

        let mut q = QuadState::spawn(track, &cfg);
        assert!(
            (q.cell_voltage - 4.35).abs() < 1e-4,
            "Lava II 480mAh LiHV pack must start at 4.35V, got {:.3}V",
            q.cell_voltage
        );
        q.armed = true;
        q.on_ground = false;
        q.pos = Vec3::new(0.0, 5.0, 0.0);
        q.vel = Vec3::ZERO;
        q.rot = Quat::IDENTITY;

        // Calm hover near 32% throttle
        let hover_stick = StickInput { throttle: 0.32, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..240 {
            q.step(hover_stick, &mut cfg, track);
        }
        assert!(
            q.vel.y.abs() < 3.5,
            "Mobula7 Freestyle HD on Lava480 should hover calmly near 32% throttle, got vy={:.2} m/s",
            q.vel.y
        );

        // Full-throttle climb accelerates faster on lighter Lava II 480mAh (37g) than heavier Lava II 680mAh (41g)
        let measure_climb = |pack: BatteryPack| -> f32 {
            let mut c = Config::default();
            c.set_quad(QuadClass::Mobula7FreestyleHD);
            c.set_battery_pack(pack);
            let mut st = QuadState::spawn(track, &c);
            st.armed = true;
            st.on_ground = false;
            st.pos = Vec3::new(0.0, 3.0, 0.0);
            st.rot = Quat::IDENTITY;
            let punch = StickInput { throttle: 0.90, yaw: 0.0, pitch: 0.0, roll: 0.0 };
            for _ in 0..120 {
                st.step(punch, &mut c, track);
            }
            st.pos.y
        };
        let y_480 = measure_climb(BatteryPack::LavaII480);
        let y_680 = measure_climb(BatteryPack::LavaII680);
        assert!(
            y_480 > y_680,
            "Lighter Lava II 480mAh (37g, y={y_480:.2}m) must out-climb heavier Lava II 680mAh (41g, y={y_680:.2}m)"
        );
    }

    #[test]
    fn test_mobula6_freestyle_hd_physics() {
        use crate::config::QuadClass;
        let track = &TRACKS[0];
        let mut cfg = Config::default();
        cfg.set_quad(QuadClass::Mobula6FreestyleHD);
        assert_eq!(cfg.weight_g, 28, "19.6g dry + 8.2g 300mAh = 28g AUW");

        let mut q = QuadState::spawn(track, &cfg);
        q.armed = true;
        q.on_ground = false;
        q.pos = Vec3::new(0.0, 5.0, 0.0);
        q.vel = Vec3::ZERO;
        q.rot = Quat::IDENTITY;

        // Calm hover near 32% throttle
        let hover_stick = StickInput { throttle: 0.32, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..240 {
            q.step(hover_stick, &mut cfg, track);
        }
        assert!(
            q.vel.y.abs() < 3.5,
            "Mobula6 Freestyle HD should hover calmly near 32% throttle, got vy={:.2} m/s",
            q.vel.y
        );

        // Crisp full-throttle climb
        let y_hover = q.pos.y;
        let punch = StickInput { throttle: 1.0, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..120 {
            q.step(punch, &mut cfg, track);
        }
        assert!(q.pos.y > y_hover + 3.0, "Mobula6 HD must climb crisply on full throttle");

        // Drops with weight on throttle cut
        let vy_before_cut = q.vel.y;
        let cut = StickInput { throttle: 0.0, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..360 {
            q.step(cut, &mut cfg, track);
        }
        assert!(
            q.vel.y < vy_before_cut && q.vel.y < -1.0,
            "Throttle cut must drop Mobula6 HD cleanly (vy_before={vy_before_cut:.2}, vy_after={:.2}, y={:.2})",
            q.vel.y,
            q.pos.y
        );

        // Cornering bite from 65mm shrouded ducts
        let mut c2 = Config::default();
        c2.set_quad(QuadClass::Mobula6FreestyleHD);
        let mut q2 = QuadState::spawn(track, &c2);
        q2.armed = true;
        q2.on_ground = false;
        q2.pos = Vec3::new(0.0, 5.0, 0.0);
        q2.vel = Vec3::new(8.0, 0.0, 0.0); // sideward slip
        q2.rot = Quat::IDENTITY;
        for _ in 0..60 {
            q2.step(hover_stick, &mut c2, track);
        }
        assert!(q2.vel.x < 5.5, "65mm duct grip/drag should damp lateral slip quickly, got vx={:.2}", q2.vel.x);
    }

    #[test]
    fn test_crash_flip_works_on_top_of_elevated_object() {
        use crate::tracks::{Structure, StructureColor};
        let mut cfg = Config::default();
        cfg.aux_arm = AuxBinding::Axis { code: 4, invert: false };
        cfg.aux_turtle = AuxBinding::Button { code: 304 };
        static ROOF: [Structure; 1] = [Structure::aabb(-4.0, 0.0, -4.0, 4.0, 2.5, 4.0, StructureColor::Concrete)];
        let track = Track {
            name: "Roof Test",
            subtitle: "Elevated roof surface",
            start_pos: Vec3::new(0.0, 0.0, 0.0),
            start_yaw: 0.0,
            gates: &[],
            structures: &ROOF,
        };
        let mut quad = QuadState::spawn(&track, &cfg);
        let r_y = cfg.quad.collision_half_height();
        let idle = StickInput::default();

        // Land / crash upside down on top of the 2.5m elevated concrete structure
        quad.pos = Vec3::new(0.0, 2.5 + r_y + 0.02, 0.0);
        quad.vel = Vec3::new(0.0, -1.0, 0.0);
        quad.rot = Quat::from_axis_angle(Vec3::FORWARD, std::f32::consts::PI);
        quad.on_ground = false;
        quad.armed = true;
        for _ in 0..40 {
            quad.step(idle, &mut cfg, &track);
        }
        assert!(quad.on_ground, "Quad should settle on top of the elevated object");
        assert!(quad.pos.y > 2.4, "Quad should remain on top of the 2.5m object, got y={:.2}", quad.pos.y);
        assert!(quad.inverted, "Quad should be upside down on top of the object");

        // Disarm -> engage Crash Flip -> re-arm -> push roll stick to flip upright
        let disarm_turtle = AuxInputs {
            arm_aux_connected: true,
            arm_switch: Some(false),
            turtle_switch: Some(true),
            ..AuxInputs::default()
        };
        quad.apply_aux(disarm_turtle, idle, &mut cfg);
        assert!(!quad.armed && quad.turtle_mode);

        let arm_turtle = AuxInputs {
            arm_aux_connected: true,
            arm_switch: Some(true),
            turtle_switch: Some(true),
            ..AuxInputs::default()
        };
        quad.apply_aux(arm_turtle, idle, &mut cfg);
        assert!(quad.armed && quad.turtle_active);

        let flip_stick = StickInput { throttle: 0.0, yaw: 0.0, pitch: 0.0, roll: 0.95 };
        for _ in 0..180 {
            let cmd = if quad.rot.basis().1.y < 0.25 { flip_stick } else { idle };
            quad.step(cmd, &mut cfg, &track);
        }
        assert!(
            quad.rot.basis().1.y > 0.75,
            "Crash Flip on top of an elevated object must flip the quad upright, got up.y={:.2}",
            quad.rot.basis().1.y
        );
        assert!(
            quad.pos.y >= 2.5,
            "Quad should still be on top of the elevated object after flipping, got y={:.2}",
            quad.pos.y
        );
    }

    #[test]
    fn test_midair_disarm_and_battery_only_end_of_flight_screen() {
        let mut cfg = Config::default();
        cfg.aux_arm = AuxBinding::None;
        let track = &TRACKS[0];
        let mut quad = QuadState::spawn(track, &cfg);
        let fly_stick = StickInput { throttle: 0.65, yaw: 0.0, pitch: 0.0, roll: 0.0 };

        // Fly up into mid-air
        for _ in 0..120 {
            quad.step(fly_stick, &mut cfg, track);
        }
        assert!(quad.armed && !quad.on_ground && quad.has_flown);
        assert!(!quad.show_post_flight_stats());

        // Disarm mid-air (even while holding throttle & roll stick)
        let disarm_aux = AuxInputs { arm_toggle: true, ..AuxInputs::default() };
        quad.apply_aux(disarm_aux, fly_stick, &mut cfg);
        assert!(!quad.armed, "Pilot must be able to disarm while flying in mid-air");
        assert!(
            !quad.show_post_flight_stats(),
            "Disarming while flying must NOT show the end-of-flight stats screen"
        );

        // Step while disarmed in mid-air with full roll stick -> motors off, no stick torque
        quad.omega = Vec3::ZERO;
        let roll_stick = StickInput { throttle: 0.80, yaw: 0.0, pitch: 0.0, roll: 1.0 };
        for _ in 0..30 {
            quad.step(roll_stick, &mut cfg, track);
        }
        assert!(
            quad.omega.len() < 0.05,
            "Disarmed quad in mid-air must not spin from stick inputs, got omega={:.3}",
            quad.omega.len()
        );

        // Even on low (non-empty) battery, disarming must NOT show end-of-flight stats screen
        quad.cell_voltage = 3.42;
        quad.disarmed_on_low_battery = true;
        assert!(
            !quad.show_post_flight_stats(),
            "Low (non-empty) battery disarm must NOT show the end-of-flight stats screen"
        );

        // Lower throttle and re-arm mid-air
        let low_thr = StickInput { throttle: 0.0, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        let rearm_aux = AuxInputs { arm_toggle: true, ..AuxInputs::default() };
        assert!(quad.apply_aux(rearm_aux, low_thr, &mut cfg), "Should re-arm cleanly in mid-air at low throttle");
        assert!(quad.armed);

        // Only when out of battery (`battery_empty == true`) should the end-of-flight stats screen appear
        quad.battery_empty = true;
        assert!(
            quad.show_post_flight_stats(),
            "End-of-flight stats screen must appear when out of battery"
        );
    }

    #[test]
    fn test_sideways_flight_smooth_vertical_lift_no_abrupt_drop() {
        let mut cfg = Config::default();
        cfg.flight_mode = FlightMode::Acro;
        cfg.prop_wash = PropWashLevel::Off;
        let track = &TRACKS[0];

        // Measure 1-substep vertical acceleration while banked 55 deg right and flying sideways
        // just above vs just below vel.y = 0 and across plane_speed = 2.2 m/s.
        let sample_ay = |vx: f32, vy: f32| -> f32 {
            let mut c = cfg.clone();
            let mut q = QuadState::spawn(track, &c);
            q.armed = true;
            q.on_ground = false;
            q.pos = Vec3::new(0.0, 20.0, 0.0);
            q.rot = Quat::from_axis_angle(Vec3::FORWARD, -55.0_f32.to_radians());
            q.vel = Vec3::new(vx, vy, 0.0);
            q.motor_thr = 0.55;
            let stick = StickInput { throttle: 0.55, yaw: 0.0, pitch: 0.0, roll: 0.0 };
            q.step(stick, &mut c, track);
            (q.vel.y - vy) / PHYSICS_DT
        };

        // 1. Continuity across vel.y = 0 during powered sideways flight (must not drop abruptly!)
        let ay_pos = sample_ay(8.0, 0.02);
        let ay_neg = sample_ay(8.0, -0.02);
        assert!(
            (ay_pos - ay_neg).abs() < 0.25,
            "Powered sideways vertical accel must be continuous across vel.y=0 (got +{ay_pos:.2} vs {ay_neg:.2} m/s²)"
        );

        // 2. Continuity across plane_speed = 2.2 m/s (at 55 deg bank, vx=4.0 -> plane_speed≈2.3)
        let ay_below = sample_ay(3.7, 0.0);
        let ay_above = sample_ay(4.0, 0.0);
        assert!(
            (ay_below - ay_above).abs() < 0.35,
            "Sideways vertical accel must be smooth across plane_speed=2.2 (got {ay_below:.2} vs {ay_above:.2} m/s²)"
        );

        // 3. Sustained powered sideways flight at 55 deg bank holds altitude instead of falling out of the sky
        let mut q = QuadState::spawn(track, &cfg);
        q.armed = true;
        q.on_ground = false;
        q.pos = Vec3::new(0.0, 20.0, 0.0);
        q.rot = Quat::from_axis_angle(Vec3::FORWARD, -55.0_f32.to_radians());
        q.vel = Vec3::new(6.0, 0.0, 0.0);
        q.motor_thr = 0.61;
        let stick = StickInput { throttle: 0.68, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..240 {
            q.step(stick, &mut cfg, track);
        }
        assert!(
            q.pos.y > 18.0 && q.vel.y > -2.0,
            "Powered banked sideways flight should sustain altitude, got y={:.2}m vy={:.2}m/s",
            q.pos.y,
            q.vel.y
        );
    }

    #[test]
    fn test_sideways_flight_with_and_without_momentum_and_opposite_flare() {
        use crate::config::QuadClass;
        let track = &TRACKS[0];

        // 1. Angle mode 55-deg sideways strafe:
        //    - At powered turn throttle (~58%), holds altitude cleanly while building sideways speed.
        //    - At hover/low throttle (35%), drops naturally under gravity (no fake banked anti-gravity!).
        let mut cfg_ang = Config::default();
        cfg_ang.flight_mode = FlightMode::Angle;
        let mut q_hover_roll = QuadState::spawn(track, &cfg_ang);
        q_hover_roll.armed = true;
        q_hover_roll.on_ground = false;
        q_hover_roll.pos = Vec3::new(0.0, 20.0, 0.0);
        q_hover_roll.motor_thr = 0.56;
        let strafe_powered = StickInput { throttle: 0.58, yaw: 0.0, pitch: 0.0, roll: 1.0 };
        for _ in 0..360 {
            q_hover_roll.step(strafe_powered, &mut cfg_ang, track);
        }
        assert!(
            q_hover_roll.pos.y > 18.5 && q_hover_roll.vel.x > 6.0,
            "Angle-mode sideways strafe at powered turn throttle (58%) should hold altitude and accelerate: y={:.2}m vx={:.2}m/s vy={:.2}m/s",
            q_hover_roll.pos.y,
            q_hover_roll.vel.x,
            q_hover_roll.vel.y
        );

        let mut q_hover_low = QuadState::spawn(track, &cfg_ang);
        q_hover_low.armed = true;
        q_hover_low.on_ground = false;
        q_hover_low.pos = Vec3::new(0.0, 20.0, 0.0);
        q_hover_low.motor_thr = 0.35;
        let strafe_low = StickInput { throttle: 0.35, yaw: 0.0, pitch: 0.0, roll: 1.0 };
        for _ in 0..360 {
            q_hover_low.step(strafe_low, &mut cfg_ang, track);
        }
        assert!(
            q_hover_low.pos.y < 18.0,
            "Angle-mode 55-deg strafe at hover throttle (35%) must drop naturally without fake lift: y={:.2}m",
            q_hover_low.pos.y
        );

        // 2. Pitched-forward camera-uptilt cruise (28 deg pitch + 13 m/s forward momentum)
        //    -> rolling 72 deg sideways at 45% cruise throttle drops naturally without artificial upward lift.
        let mut cfg_acro = Config::default();
        cfg_acro.flight_mode = FlightMode::Acro;
        let cam_pitch_plus_roll = Quat::from_axis_angle(Vec3::RIGHT, 28.0_f32.to_radians())
            .mul(Quat::from_axis_angle(Vec3::FORWARD, -72.0_f32.to_radians()));
        let mut q_cam_roll = QuadState::spawn(track, &cfg_acro);
        q_cam_roll.armed = true;
        q_cam_roll.on_ground = false;
        q_cam_roll.pos = Vec3::new(0.0, 20.0, 0.0);
        q_cam_roll.rot = cam_pitch_plus_roll;
        q_cam_roll.vel = Vec3::new(0.0, 0.0, 13.0);
        q_cam_roll.motor_thr = 0.43;
        let cruise_stick = StickInput { throttle: 0.45, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..240 {
            q_cam_roll.rot = cam_pitch_plus_roll;
            q_cam_roll.step(cruise_stick, &mut cfg_acro, track);
        }
        assert!(
            q_cam_roll.pos.y < 18.5,
            "Rolling 72 deg sideways out of 28-deg pitched cruise at 45% throttle must drop naturally: y={:.2}m vy={:.2}m/s",
            q_cam_roll.pos.y,
            q_cam_roll.vel.y
        );

        // 3. Opposite-bank sideways slide flare (`vel = (+13, 0, 0)` while banked LEFT 48 deg
        //    with Stock propwash): must cushion & brake cleanly without downward anti-wing suction!
        let mut cfg_flare = Config::default();
        cfg_flare.prop_wash = PropWashLevel::Stock;
        let left_bank = Quat::from_axis_angle(Vec3::FORWARD, 48.0_f32.to_radians());
        let mut q_flare = QuadState::spawn(track, &cfg_flare);
        q_flare.armed = true;
        q_flare.on_ground = false;
        q_flare.pos = Vec3::new(0.0, 20.0, 0.0);
        q_flare.rot = left_bank;
        q_flare.vel = Vec3::new(13.0, 0.0, 0.0);
        q_flare.motor_thr = 0.52;
        let flare_stick = StickInput { throttle: 0.54, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..144 {
            q_flare.rot = left_bank;
            q_flare.step(flare_stick, &mut cfg_flare, track);
        }
        assert!(
            q_flare.pos.y >= 19.6 && q_flare.vel.y > -0.8 && q_flare.vel.x < 9.0,
            "Opposite-bank sideways slide flare must brake +X without dropping out of the sky: y={:.2}m vy={:.2}m/s vx={:.2}m/s",
            q_flare.pos.y,
            q_flare.vel.y,
            q_flare.vel.x
        );

        // 4. 5-inch Freestyle (630g) banked 62 deg sideways:
        //    - Powered turn throttle (~64%, matching 1/cos(62°) + climb inflow) sustains altitude cleanly.
        //    - Low 27% hover throttle drops naturally into the turn.
        let mut cfg_5 = Config::default();
        cfg_5.set_quad(QuadClass::Freestyle5);
        let bank_62 = Quat::from_axis_angle(Vec3::FORWARD, -62.0_f32.to_radians());
        let mut q5_side = QuadState::spawn(track, &cfg_5);
        q5_side.armed = true;
        q5_side.on_ground = false;
        q5_side.pos = Vec3::new(0.0, 25.0, 0.0);
        q5_side.rot = bank_62;
        q5_side.vel = Vec3::new(16.0, 0.0, 0.0);
        q5_side.motor_thr = 0.57;
        let stick_5_pwr = StickInput { throttle: 0.64, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..240 {
            q5_side.rot = bank_62;
            q5_side.step(stick_5_pwr, &mut cfg_5, track);
        }
        assert!(
            q5_side.pos.y > 23.8 && q5_side.vel.y > -2.0,
            "5-inch Freestyle sideways flight at powered 64% turn throttle must hold altitude: y={:.2}m vy={:.2}m/s",
            q5_side.pos.y,
            q5_side.vel.y
        );

        let mut q5_low = QuadState::spawn(track, &cfg_5);
        q5_low.armed = true;
        q5_low.on_ground = false;
        q5_low.pos = Vec3::new(0.0, 25.0, 0.0);
        q5_low.rot = bank_62;
        q5_low.vel = Vec3::new(16.0, 0.0, 0.0);
        q5_low.motor_thr = 0.27;
        let stick_5_low = StickInput { throttle: 0.27, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..240 {
            q5_low.rot = bank_62;
            q5_low.step(stick_5_low, &mut cfg_5, track);
        }
        assert!(
            q5_low.pos.y < 23.0,
            "5-inch Freestyle banked 62 deg at 27% hover throttle must drop naturally into turn: y={:.2}m vy={:.2}m/s",
            q5_low.pos.y,
            q5_low.vel.y
        );
    }

    #[test]
    fn test_throttle_cut_after_flying_drops_fast_across_whoops_batteries_and_big_drones() {
        use crate::config::QuadClass;
        let track = &TRACKS[0];
        let zero = StickInput { throttle: 0.0, yaw: 0.0, pitch: 0.0, roll: 0.0 };

        // Measure 1.0s vertical drop (in meters) and instantaneous initial downward accel when
        // cutting throttle AFTER cruising forward pitched nose-down 32 deg (normal FPV camera uptilt!).
        let measure_post_flight_drop = |quad_cls: QuadClass, pack: Option<BatteryPack>, fwd_mps: f32| -> (f32, f32) {
            let mut cfg = Config::default();
            cfg.set_quad(quad_cls);
            if let Some(p) = pack {
                cfg.set_battery_pack(p);
            }
            let mut q = QuadState::spawn(track, &cfg);
            q.armed = true;
            q.on_ground = false;
            q.pos = Vec3::new(0.0, 50.0, 0.0);
            q.rot = Quat::from_axis_angle(Vec3::RIGHT, 32.0_f32.to_radians());
            q.vel = Vec3::new(0.0, 0.0, fwd_mps);
            q.motor_thr = 0.0; // Verify zero fake nose-down glider lift immediately on cut
            q.step(zero, &mut cfg, track);
            let ay0 = q.vel.y / PHYSICS_DT;

            let mut q_fly = QuadState::spawn(track, &cfg);
            q_fly.armed = true;
            q_fly.on_ground = false;
            q_fly.pos = Vec3::new(0.0, 50.0, 0.0);
            q_fly.rot = Quat::from_axis_angle(Vec3::RIGHT, 32.0_f32.to_radians());
            q_fly.vel = Vec3::new(0.0, 0.0, fwd_mps);
            q_fly.motor_thr = 0.42; // Spooling down from real powered flight!
            for _ in 0..240 {
                q_fly.step(zero, &mut cfg, track);
            }
            (50.0 - q_fly.pos.y, ay0)
        };

        let (drop_w65, ay_w65) = measure_post_flight_drop(QuadClass::Whoop65, Some(BatteryPack::Stock), 12.0);
        let (drop_mob6, _) = measure_post_flight_drop(QuadClass::Mobula6FreestyleHD, Some(BatteryPack::Stock), 12.0);
        let (drop_air_t300, _) = measure_post_flight_drop(QuadClass::Air75II, Some(BatteryPack::Tattu300), 13.0);
        let (drop_air_w300, _) = measure_post_flight_drop(QuadClass::Air75II, Some(BatteryPack::WeBleed300), 13.0);
        let (drop_air_g340, _) = measure_post_flight_drop(QuadClass::Air75II, Some(BatteryPack::Gnb340), 13.0);
        let (drop_air_stock, _) = measure_post_flight_drop(QuadClass::Air75II, Some(BatteryPack::Stock), 13.0);
        let (drop_air_t450, _) = measure_post_flight_drop(QuadClass::Air75II, Some(BatteryPack::Tattu450), 13.0);
        let (drop_air_w450, _) = measure_post_flight_drop(QuadClass::Air75II, Some(BatteryPack::WeBleed450), 13.0);
        let (drop_air_480, _) = measure_post_flight_drop(QuadClass::Air75II, Some(BatteryPack::LavaII480), 13.0);
        let (drop_air_g530, _) = measure_post_flight_drop(QuadClass::Air75II, Some(BatteryPack::Gnb530), 13.0);
        let (drop_air_580, _) = measure_post_flight_drop(QuadClass::Air75II, Some(BatteryPack::LavaII580), 13.0);
        let (drop_air_680, _) = measure_post_flight_drop(QuadClass::Air75II, Some(BatteryPack::LavaII680), 13.0);
        let (drop_mob7, _) = measure_post_flight_drop(QuadClass::Mobula7FreestyleHD, Some(BatteryPack::Stock), 13.0);
        let (drop_m75, _) = measure_post_flight_drop(QuadClass::Meteor75ProII, Some(BatteryPack::Stock), 13.0);
        let (drop_m75_680, _) = measure_post_flight_drop(QuadClass::Meteor75ProII, Some(BatteryPack::LavaII680), 13.0);
        let (drop_tp3, _) = measure_post_flight_drop(QuadClass::Toothpick3, None, 18.0);
        let (drop_r5, ay_r5) = measure_post_flight_drop(QuadClass::Racer5, None, 22.0);
        let (drop_f5, ay_f5) = measure_post_flight_drop(QuadClass::Freestyle5, None, 22.0);

        // 1. Zero nose-down upward glider float: even 26.5g Whoop65 accelerates downward >14.5 m/s² immediately
        assert!(
            ay_w65 < -14.5 && drop_w65 > 8.5,
            "Even 26.5g 65mm Whoop must drop fast without float on throttle cut after flying: ay0={ay_w65:.2} m/s², drop_1s={drop_w65:.2}m"
        );

        // 2. Added battery weight strictly increases post-flight throttle-cut drop speed across all 75mm packs
        let air_packs = [
            ("Tattu300", drop_air_t300),
            ("WeBleed300", drop_air_w300),
            ("Gnb340", drop_air_g340),
            ("Stock", drop_air_stock),
            ("Tattu450", drop_air_t450),
            ("WeBleed450", drop_air_w450),
            ("LavaII480", drop_air_480),
            ("Gnb530", drop_air_g530),
            ("LavaII580", drop_air_580),
            ("LavaII680", drop_air_680),
        ];
        for w in air_packs.windows(2) {
            assert!(
                w[0].1 < w[1].1,
                "Air75 II drop must strictly increase with pack weight: {}={:.2}m < {}={:.2}m",
                w[0].0,
                w[0].1,
                w[1].0,
                w[1].1
            );
        }
        assert!(
            drop_air_480 > 14.5
                && drop_air_580 > 16.8
                && drop_air_680 > 20.5
                && drop_air_680 > drop_air_stock + 5.0,
            "480-680mAh packs on Air75 II must fall decisively faster: Stock={drop_air_stock:.2}m 480={drop_air_480:.2}m 580={drop_air_580:.2}m 680={drop_air_680:.2}m"
        );

        // 3. Bigger / heavier drones fall substantially faster on throttle cut
        assert!(
            drop_w65 < drop_mob6
                && drop_mob6 < drop_air_stock
                && drop_air_stock < drop_mob7
                && drop_mob7 < drop_m75
                && drop_m75 < drop_m75_680
                && drop_air_680 < drop_m75_680
                && drop_m75_680 < drop_tp3
                && drop_tp3 < drop_r5
                && drop_r5 < drop_f5
                && drop_f5 > 24.0
                && ay_r5 < -40.0
                && ay_f5 < -40.0,
            "Bigger drones must fall progressively faster on throttle cut: w65={drop_w65:.2}m < mob6={drop_mob6:.2}m < air={drop_air_stock:.2}m < mob7={drop_mob7:.2}m < m75={drop_m75:.2}m < m75_680={drop_m75_680:.2}m < tp3={drop_tp3:.2}m < r5={drop_r5:.2}m < f5={drop_f5:.2}m (ay_f5={ay_f5:.2})"
        );

        // 4. Manual extra weight slider increases drop speed monotonically
        let measure_extra_weight_drop = |extra_g: u16| -> f32 {
            let mut cfg = Config::default();
            cfg.set_quad(QuadClass::Air75II);
            cfg.set_battery_pack(BatteryPack::LavaII580);
            cfg.weight_g += extra_g;
            let mut q = QuadState::spawn(track, &cfg);
            q.armed = true;
            q.on_ground = false;
            q.pos = Vec3::new(0.0, 50.0, 0.0);
            q.rot = Quat::from_axis_angle(Vec3::RIGHT, 32.0_f32.to_radians());
            q.vel = Vec3::new(0.0, 0.0, 13.0);
            q.motor_thr = 0.42;
            for _ in 0..240 {
                q.step(zero, &mut cfg, track);
            }
            50.0 - q.pos.y
        };
        let drop_ew0 = measure_extra_weight_drop(0);
        let drop_ew5 = measure_extra_weight_drop(5);
        let drop_ew15 = measure_extra_weight_drop(15);
        assert!(
            drop_ew0 < drop_ew5 && drop_ew5 < drop_ew15,
            "Manual extra weight must drop faster: +0g={drop_ew0:.2}m < +5g={drop_ew5:.2}m < +15g={drop_ew15:.2}m"
        );

        // 5. Post-punch upward climb (vy = +8.0 m/s) throttle cut sheds hang quickly without floating
        let measure_punch_cut = |pack: BatteryPack| -> (f32, f32) {
            let mut cfg = Config::default();
            cfg.set_quad(QuadClass::Air75II);
            cfg.set_battery_pack(pack);
            let mut q = QuadState::spawn(track, &cfg);
            q.armed = true;
            q.on_ground = false;
            q.pos = Vec3::new(0.0, 50.0, 0.0);
            q.rot = Quat::from_axis_angle(Vec3::RIGHT, 20.0_f32.to_radians());
            q.vel = Vec3::new(0.0, 8.0, 10.0);
            q.motor_thr = 0.42;
            let mut hang_t = 0.0_f32;
            for i in 0..240 {
                q.step(zero, &mut cfg, track);
                if q.vel.y > 0.0 {
                    hang_t = (i + 1) as f32 * PHYSICS_DT;
                }
            }
            (hang_t, 50.0 - q.pos.y)
        };
        let (hang_480, net_drop_480) = measure_punch_cut(BatteryPack::LavaII480);
        let (hang_680, net_drop_680) = measure_punch_cut(BatteryPack::LavaII680);
        assert!(
            hang_480 < 0.30 && hang_680 < 0.23 && hang_680 < hang_480 && net_drop_680 > net_drop_480,
            "Post-punch cut must shed hang fast: 480=(hang {hang_480:.2}s, net {net_drop_480:.2}m), 680=(hang {hang_680:.2}s, net {net_drop_680:.2}m)"
        );

        // 6. Physical gimbal resting near bottom stop (4% stick) on a high-TWR 5-inch Racer still drops hard
        let mut cfg_r5 = Config::default();
        cfg_r5.set_quad(QuadClass::Racer5);
        let mut qr5 = QuadState::spawn(track, &cfg_r5);
        qr5.armed = true;
        qr5.on_ground = false;
        qr5.pos = Vec3::new(0.0, 50.0, 0.0);
        qr5.rot = Quat::from_axis_angle(Vec3::RIGHT, 30.0_f32.to_radians());
        qr5.vel = Vec3::new(0.0, 0.0, 22.0);
        qr5.motor_thr = 0.30;
        let near_zero = StickInput { throttle: 0.04, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..240 {
            qr5.step(near_zero, &mut cfg_r5, track);
        }
        assert!(
            50.0 - qr5.pos.y > 18.0,
            "5-inch Racer at 4% bottom-gimbal cut must still drop fast (>18.0m in 1s), got {:.2}m",
            50.0 - qr5.pos.y
        );
    }

    #[test]
    fn test_tinywhoop_connected_duct_grip_no_ice_skating_or_turn_float() {
        use crate::config::QuadClass;
        let track = &TRACKS[0];
        let mut cfg = Config::default();
        cfg.set_quad(QuadClass::Air75II);
        cfg.set_battery_pack(BatteryPack::LavaII580);
        cfg.flight_mode = FlightMode::Acro;

        // 1. Low-speed stopping into a hover (3.2 m/s -> level at 33% hover throttle):
        //    Shrouded ducts + rotor H-force must scrub >62% of drift within 1.0s (no low-speed ice rink!).
        let hover_stick = StickInput { throttle: 0.33, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        let mut q_stop = QuadState::spawn(track, &cfg);
        q_stop.armed = true;
        q_stop.on_ground = false;
        q_stop.pos = Vec3::new(0.0, 15.0, 0.0);
        q_stop.vel = Vec3::new(3.2, 0.0, 0.0);
        q_stop.motor_thr = 0.31;
        for _ in 0..240 {
            q_stop.rot = Quat::IDENTITY;
            q_stop.step(hover_stick, &mut cfg, track);
        }
        assert!(
            q_stop.vel.x < 1.20,
            "Air75 II leveling out from 3.2 m/s must stop crisply instead of ice-skating, got vx={:.2} m/s",
            q_stop.vel.x
        );

        // 2. Near-isotropic circular duct bite: sideways slide vs forward slide at 8 m/s
        //    must scrub cleanly without losing half its grip laterally.
        let mut q_lat = QuadState::spawn(track, &cfg);
        q_lat.armed = true;
        q_lat.on_ground = false;
        q_lat.pos = Vec3::new(0.0, 15.0, 0.0);
        q_lat.vel = Vec3::new(8.0, 0.0, 0.0);
        q_lat.motor_thr = 0.33;

        let mut q_fwd = QuadState::spawn(track, &cfg);
        q_fwd.armed = true;
        q_fwd.on_ground = false;
        q_fwd.pos = Vec3::new(0.0, 15.0, 0.0);
        q_fwd.vel = Vec3::new(0.0, 0.0, 8.0);
        q_fwd.motor_thr = 0.33;

        for _ in 0..144 {
            q_lat.rot = Quat::IDENTITY;
            q_fwd.rot = Quat::IDENTITY;
            q_lat.step(hover_stick, &mut cfg, track);
            q_fwd.step(hover_stick, &mut cfg, track);
        }
        assert!(
            q_lat.vel.x < 4.4 && (q_lat.vel.x - q_fwd.vel.z).abs() < 0.75,
            "Circular whoop ducts must grip sideways ({:.2} m/s) nearly identically to forward ({:.2} m/s)",
            q_lat.vel.x,
            q_fwd.vel.z
        );

        // 3. Banking 52 deg into a 10 m/s turn at hover throttle (33%) must NEVER balloon/float upward,
        //    and dipping throttle to 18% in a turn drops decisively (>3.8m in 0.8s) without needing 0% stick!
        let bank_52 = Quat::from_axis_angle(Vec3::FORWARD, -52.0_f32.to_radians());
        let mut q_turn_hover = QuadState::spawn(track, &cfg);
        q_turn_hover.armed = true;
        q_turn_hover.on_ground = false;
        q_turn_hover.pos = Vec3::new(0.0, 20.0, 0.0);
        q_turn_hover.rot = bank_52;
        q_turn_hover.vel = Vec3::new(10.0, 0.0, 0.0);
        q_turn_hover.motor_thr = 0.31;
        for _ in 0..120 {
            q_turn_hover.rot = bank_52;
            q_turn_hover.step(hover_stick, &mut cfg, track);
        }
        assert!(
            q_turn_hover.pos.y <= 20.05 && q_turn_hover.vel.y <= 0.10,
            "Banked turn at hover throttle must never balloon/float upward: y={:.2}m vy={:.2}m/s",
            q_turn_hover.pos.y,
            q_turn_hover.vel.y
        );

        let dip_stick = StickInput { throttle: 0.18, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        let mut q_dip = QuadState::spawn(track, &cfg);
        q_dip.armed = true;
        q_dip.on_ground = false;
        q_dip.pos = Vec3::new(0.0, 20.0, 0.0);
        q_dip.rot = bank_52;
        q_dip.vel = Vec3::new(10.0, 0.0, 0.0);
        q_dip.motor_thr = 0.24;
        for _ in 0..192 {
            q_dip.rot = bank_52;
            q_dip.step(dip_stick, &mut cfg, track);
        }
        assert!(
            20.0 - q_dip.pos.y > 3.2,
            "Partial throttle dip (18% stick) in a whoop turn must drop crisply (>3.2m in 0.8s), got {:.2}m",
            20.0 - q_dip.pos.y
        );

        let zero_stick = StickInput { throttle: 0.0, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        let mut q_chop = QuadState::spawn(track, &cfg);
        q_chop.armed = true;
        q_chop.on_ground = false;
        q_chop.pos = Vec3::new(0.0, 20.0, 0.0);
        q_chop.rot = bank_52;
        q_chop.vel = Vec3::new(10.0, 0.0, 0.0);
        q_chop.motor_thr = 0.24;
        for _ in 0..192 {
            q_chop.rot = bank_52;
            q_chop.step(zero_stick, &mut cfg, track);
        }
        assert!(
            20.0 - q_chop.pos.y > 6.0,
            "Zero-throttle chop in a whoop turn must drop hard (>6.0m in 0.8s), got {:.2}m",
            20.0 - q_chop.pos.y
        );
    }

    #[test]
    fn test_ground_friction_stops_skating_across_whoops_and_5inch() {
        use crate::config::QuadClass;
        let track = &TRACKS[0];

        // 1. Touchdown from 8 m/s horizontal + -2 m/s sink stops crisply (< 0.05 m/s in 0.6s, < 1.8m slide)
        for quad_cls in [
            QuadClass::Whoop65,
            QuadClass::Air75II,
            QuadClass::Meteor75ProII,
            QuadClass::Freestyle5,
        ] {
            let mut cfg = Config::default();
            cfg.set_quad(quad_cls);
            let mut q = QuadState::spawn(track, &cfg);
            let r_y = cfg.quad.collision_half_height();
            q.armed = true;
            q.on_ground = false;
            q.pos = Vec3::new(0.0, r_y + 0.02, 0.0);
            q.vel = Vec3::new(0.0, -2.0, 8.0);
            q.motor_thr = 0.0;
            let zero = StickInput::default();
            for _ in 0..144 {
                q.step(zero, &mut cfg, track);
            }
            let horiz_spd = (q.vel.x * q.vel.x + q.vel.z * q.vel.z).sqrt();
            assert!(
                q.on_ground && horiz_spd < 0.05 && q.pos.z < 1.8,
                "{:?}: touchdown at 8 m/s must bite instead of skating (spd={:.3} m/s, slide={:.2}m)",
                quad_cls,
                horiz_spd,
                q.pos.z
            );
        }

        // 2. Partial-throttle (30%) tilted ground contact does not hovercraft-skate
        let mut cfg = Config::default();
        cfg.set_quad(QuadClass::Air75II);
        let mut qt = QuadState::spawn(track, &cfg);
        qt.armed = true;
        qt.on_ground = true;
        qt.rot = Quat::from_axis_angle(Vec3::RIGHT, 24.0_f32.to_radians());
        let partial_tilt = StickInput { throttle: 0.30, yaw: 0.0, pitch: 0.4, roll: 0.0 };
        for _ in 0..120 {
            qt.step(partial_tilt, &mut cfg, track);
        }
        assert!(
            qt.pos.z < 0.30,
            "Tilted partial-throttle whoop on ground must not hovercraft-skate, got z={:.2}m",
            qt.pos.z
        );

        // 3. Grounded pad stability at 0-25% throttle with sticks pushed (< 0.01m drift)
        let mut qp = QuadState::spawn(track, &cfg);
        qp.armed = true;
        qp.on_ground = true;
        let pad_push = StickInput { throttle: 0.25, yaw: 0.0, pitch: 1.0, roll: 1.0 };
        let start_x = qp.pos.x;
        let start_z = qp.pos.z;
        for _ in 0..120 {
            qp.step(pad_push, &mut cfg, track);
        }
        let drift = ((qp.pos.x - start_x).powi(2) + (qp.pos.z - start_z).powi(2)).sqrt();
        assert!(
            qp.on_ground && drift < 0.01,
            "Grounded drone at <=25% throttle must stay planted on pad, got drift={:.4}m",
            drift
        );
    }

    #[test]
    fn test_hit_sound_throttled_near_ground_and_objects() {
        let track = &TRACKS[2]; // Dive Tower front wall at z = 44.0
        let mut cfg = Config::default();
        let r_xy = cfg.quad.collision_radius_xy();
        let r_y = cfg.quad.collision_half_height();

        // 1. Soft ground landing (vy = -2.5 m/s) is silent
        let mut q_soft = QuadState::spawn(track, &cfg);
        q_soft.armed = true;
        q_soft.on_ground = false;
        q_soft.pos = Vec3::new(0.0, r_y + 0.01, 0.0);
        q_soft.vel = Vec3::new(0.0, -2.5, 0.0);
        for _ in 0..10 {
            q_soft.step(StickInput::default(), &mut cfg, track);
        }
        assert_eq!(q_soft.take_hit_sound(), 0.0, "Soft landing must not emit hit sound");

        // 2. Low-altitude minor bump near ground (y = 0.20m, vn = -1.8 m/s) is suppressed
        let mut q_low = QuadState::spawn(track, &cfg);
        q_low.armed = true;
        q_low.on_ground = false;
        q_low.pos = Vec3::new(0.0, 0.20, 44.0 - r_xy + 0.01);
        q_low.vel = Vec3::new(0.0, 0.0, 1.8);
        q_low.step(StickInput::default(), &mut cfg, track);
        assert_eq!(q_low.take_hit_sound(), 0.0, "Minor bump near ground must be suppressed");

        // 3. Sustained wall-slide / scrape over 1.0s triggers at most 1-2 times with attenuated intensity
        let mut q_wall = QuadState::spawn(track, &cfg);
        q_wall.armed = true;
        q_wall.on_ground = false;
        q_wall.pos = Vec3::new(0.0, 6.0, 44.0 - r_xy - 0.02);
        q_wall.vel = Vec3::new(0.0, 0.0, 5.0);
        let hover = StickInput { throttle: 0.36, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        let mut wall_triggers = 0u32;
        let mut wall_max_int = 0.0f32;
        for _ in 0..240 {
            q_wall.step(hover, &mut cfg, track);
            let s = q_wall.take_hit_sound();
            if s > 0.0 {
                wall_triggers += 1;
                wall_max_int = wall_max_int.max(s);
            }
        }
        assert!(
            wall_triggers <= 2 && wall_max_int <= 0.72,
            "Wall slide/scrape must stay rare & quiet (triggers={wall_triggers}, max_int={wall_max_int:.2})"
        );

        // 4. Crash Flip pivoting never triggers hit sound
        let mut q_turtle = QuadState::spawn(track, &cfg);
        q_turtle.armed = true;
        q_turtle.turtle_mode = true;
        q_turtle.turtle_active = true;
        q_turtle.rot = Quat::from_axis_angle(Vec3::FORWARD, std::f32::consts::PI);
        q_turtle.on_ground = true;
        let flip = StickInput { throttle: 0.0, yaw: 0.0, pitch: 0.0, roll: 1.0 };
        let mut turtle_sound = 0.0f32;
        for _ in 0..120 {
            q_turtle.step(flip, &mut cfg, track);
            turtle_sound = turtle_sound.max(q_turtle.take_hit_sound());
        }
        assert_eq!(turtle_sound, 0.0, "Crash Flip pivoting must never emit hit sound");

        // 5. Open-air hard slam (10 m/s) is strictly louder than moderate airborne bump (3.0 m/s)
        let mut q_mod = QuadState::spawn(track, &cfg);
        q_mod.armed = true;
        q_mod.on_ground = false;
        q_mod.pos = Vec3::new(0.0, 8.0, 44.0 - r_xy + 0.01);
        q_mod.vel = Vec3::new(0.0, 0.0, 3.0);
        q_mod.step(hover, &mut cfg, track);
        let mod_int = q_mod.take_hit_sound();

        let mut q_hard = QuadState::spawn(track, &cfg);
        q_hard.armed = true;
        q_hard.on_ground = false;
        q_hard.pos = Vec3::new(0.0, 8.0, 44.0 - r_xy + 0.01);
        q_hard.vel = Vec3::new(0.0, 0.0, 10.0);
        q_hard.step(hover, &mut cfg, track);
        let hard_int = q_hard.take_hit_sound();
        assert!(
            mod_int > 0.0 && hard_int > mod_int,
            "Hard slam ({hard_int:.2}) must exceed moderate airborne bump ({mod_int:.2})"
        );

        // Second immediate impact inside cooldown must be suppressed
        q_hard.pos = Vec3::new(0.0, 8.0, 44.0 - r_xy + 0.01);
        q_hard.vel = Vec3::new(0.0, 0.0, 10.0);
        q_hard.step(hover, &mut cfg, track);
        assert_eq!(q_hard.take_hit_sound(), 0.0, "Repeat hit inside cooldown must be throttled");
    }

    #[test]
    fn test_the_zone_whoop_non_floaty_banked_and_subhover_physics() {
        use crate::config::QuadClass;
        let track = &TRACKS[0];

        // 1. Authentic ~34-39% hover band across whoops (small net vertical drift at 36% stick)
        for quad_cls in [
            QuadClass::Whoop65,
            QuadClass::Air75II,
            QuadClass::Meteor75ProII,
            QuadClass::Mobula7FreestyleHD,
            QuadClass::Mobula6FreestyleHD,
        ] {
            let mut cfg = Config::default();
            cfg.set_quad(quad_cls);
            let mut q = QuadState::spawn(track, &cfg);
            q.armed = true;
            q.on_ground = false;
            q.pos = Vec3::new(0.0, 20.0, 0.0);
            let hover = StickInput { throttle: 0.36, yaw: 0.0, pitch: 0.0, roll: 0.0 };
            for _ in 0..240 {
                q.step(hover, &mut cfg, track);
            }
            assert!(
                q.vel.y.abs() < 2.5,
                "{:?}: should sit near hover band around 36% throttle, got vy={:.2} m/s",
                quad_cls,
                q.vel.y
            );
        }

        // 2. Decisive drop at 20% throttle (>2.5m in 0.75s)
        let mut cfg = Config::default();
        cfg.set_quad(QuadClass::Air75II);
        cfg.set_battery_pack(BatteryPack::LavaII580);
        let mut q_sub = QuadState::spawn(track, &cfg);
        q_sub.armed = true;
        q_sub.on_ground = false;
        q_sub.pos = Vec3::new(0.0, 25.0, 0.0);
        q_sub.motor_thr = 0.34;
        let sub_stick = StickInput { throttle: 0.20, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..180 {
            q_sub.step(sub_stick, &mut cfg, track);
        }
        assert!(
            25.0 - q_sub.pos.y > 2.5,
            "Air75 II at 20% sub-hover throttle must drop decisively (>2.5m in 0.75s), got {:.2}m",
            25.0 - q_sub.pos.y
        );

        // 3. Banking 60 deg at hover throttle (36%) drops decisively (zero fake anti-gravity)
        let bank_60 = Quat::from_axis_angle(Vec3::FORWARD, -60.0_f32.to_radians());
        let mut q_bank = QuadState::spawn(track, &cfg);
        q_bank.armed = true;
        q_bank.on_ground = false;
        q_bank.pos = Vec3::new(0.0, 25.0, 0.0);
        q_bank.rot = bank_60;
        q_bank.vel = Vec3::new(9.0, 0.0, 0.0);
        q_bank.motor_thr = 0.36;
        let hover_stick = StickInput { throttle: 0.36, yaw: 0.0, pitch: 0.0, roll: 0.0 };
        for _ in 0..180 {
            q_bank.rot = bank_60;
            q_bank.step(hover_stick, &mut cfg, track);
        }
        assert!(
            25.0 - q_bank.pos.y > 2.0,
            "Banking 60 deg at hover throttle must drop decisively without fake lift, got {:.2}m drop",
            25.0 - q_bank.pos.y
        );

        // 4. Zero H-force drag on 0% throttle cut (only passive frame drag acts)
        let mut q_cut = QuadState::spawn(track, &cfg);
        q_cut.armed = true;
        q_cut.on_ground = false;
        q_cut.pos = Vec3::new(0.0, 30.0, 0.0);
        q_cut.vel = Vec3::new(10.0, 0.0, 0.0);
        q_cut.motor_thr = 0.0;
        q_cut.step(StickInput::default(), &mut cfg, track);
        let ax_cut = (q_cut.vel.x - 10.0) / PHYSICS_DT;
        // Compare against powered hover (same speed, active H-force adds large deceleration)
        let mut q_pwr = QuadState::spawn(track, &cfg);
        q_pwr.armed = true;
        q_pwr.on_ground = false;
        q_pwr.pos = Vec3::new(0.0, 30.0, 0.0);
        q_pwr.vel = Vec3::new(10.0, 0.0, 0.0);
        q_pwr.motor_thr = 0.36;
        q_pwr.step(hover_stick, &mut cfg, track);
        let ax_pwr = (q_pwr.vel.x - 10.0) / PHYSICS_DT;
        assert!(
            ax_pwr < ax_cut - 6.0,
            "Powered Glauert H-force ({ax_pwr:.2} m/s²) must grip far harder than 0% throttle cut ({ax_cut:.2} m/s²)"
        );
    }

    #[test]
    fn test_turtle_mode_realistic_no_auto_flip_short_blip_falls_back_and_hold_overflips() {
        let mut cfg = Config::default();
        let track = &TRACKS[0];
        let idle = StickInput::default();
        let push_roll = StickInput { throttle: 0.0, yaw: 0.0, pitch: 0.0, roll: 1.0 };

        let make_inverted_turtle = |c: &Config| {
            let mut q = QuadState::spawn(track, c);
            q.rot = Quat::from_axis_angle(Vec3::FORWARD, std::f32::consts::PI);
            q.on_ground = true;
            q.armed = true;
            q.turtle_mode = true;
            q.turtle_active = true;
            q
        };

        // 1. Centered sticks while armed in turtle mode never auto-flip
        let mut q_idle = make_inverted_turtle(&cfg);
        for _ in 0..120 {
            q_idle.step(idle, &mut cfg, track);
        }
        assert!(
            q_idle.rot.basis().1.y < -0.9,
            "Centered stick in turtle mode must stay inverted, got up.y={:.3}",
            q_idle.rot.basis().1.y
        );

        // 2. Short blip (~25 steps) + release falls back upside down under gravity
        let mut q_short = make_inverted_turtle(&cfg);
        for _ in 0..25 {
            q_short.step(push_roll, &mut cfg, track);
        }
        for _ in 0..180 {
            q_short.step(idle, &mut cfg, track);
        }
        assert!(
            q_short.rot.basis().1.y < -0.8,
            "Short blip + release must fall back upside down, got up.y={:.3}",
            q_short.rot.basis().1.y
        );

        // 3. Well-timed blip + release carries upright and settles flat
        let mut q_good = make_inverted_turtle(&cfg);
        for _ in 0..70 {
            q_good.step(push_roll, &mut cfg, track);
        }
        for _ in 0..200 {
            q_good.step(idle, &mut cfg, track);
        }
        assert!(
            q_good.rot.basis().1.y > 0.85,
            "Well-timed blip + release must settle upright, got up.y={:.3}",
            q_good.rot.basis().1.y
        );

        // 4. Holding roll continuously over-flips right past upright back toward inverted
        let mut q_hold = make_inverted_turtle(&cfg);
        for _ in 0..155 {
            q_hold.step(push_roll, &mut cfg, track);
        }
        assert!(
            q_hold.rot.basis().1.y < 0.0,
            "Holding roll too long in turtle mode must over-flip past upright, got up.y={:.3}",
            q_hold.rot.basis().1.y
        );

        // 5. Releasing stick mid-air in turtle mode must NOT snap/auto-level orientation
        let mut q_air = make_inverted_turtle(&cfg);
        q_air.on_ground = false;
        q_air.pos.y = 4.0;
        let tilt_angle = 1.0_f32;
        q_air.rot = Quat::from_axis_angle(Vec3::FORWARD, tilt_angle);
        q_air.omega = Vec3::ZERO;
        let up_before = q_air.rot.basis().1.y;
        for _ in 0..24 {
            q_air.step(idle, &mut cfg, track);
        }
        let up_after = q_air.rot.basis().1.y;
        assert!(
            (up_after - up_before).abs() < 0.05,
            "Mid-air stick release in turtle mode must coast without auto-leveling ({up_before:.3} -> {up_after:.3})"
        );
    }

    #[test]
    fn test_directional_hit_indicator_drop_threshold_light_brush_and_intensity() {
        use crate::tracks::{Structure, StructureColor};
        let mut cfg = Config::default();
        cfg.camera_tilt_deg = 0;
        let open_track = &TRACKS[0];
        let r_y = cfg.quad.collision_half_height();
        let r_xy = cfg.quad.collision_radius_xy();
        let idle = StickInput::default();

        // Helper: freefall drop from exact height `h_m` above ground with zero throttle
        let mut drop_from = |height_m: f32| -> (f32, f32, f32, f32, f32) {
            let mut q = QuadState::spawn(open_track, &cfg);
            q.armed = true;
            q.on_ground = false;
            q.pos = Vec3::new(0.0, r_y + height_m, 0.0);
            q.fall_peak_y = q.pos.y;
            q.vel = Vec3::ZERO;
            for _ in 0..300 {
                q.step(idle, &mut cfg, open_track);
                if q.on_ground {
                    break;
                }
            }
            (q.hit_edge_left, q.hit_edge_right, q.hit_edge_top, q.hit_edge_bottom, q.hit_flash)
        };

        // 1. Drops below 6.7 ft (2.042 m) must NEVER trigger red hit indicator
        for h_ft in [6.0_f32, 6.6_f32] {
            let (l, r, t, b, f) = drop_from(h_ft * 0.3048);
            assert!(
                l == 0.0 && r == 0.0 && t == 0.0 && b == 0.0 && f == 0.0,
                "Drop from {h_ft} ft must NOT trigger hit indicator, got ({l}, {r}, {t}, {b}, flash={f})"
            );
        }

        // 2. Drops >= 6.7 ft trigger bottom edge ONLY, and higher drop hits harder
        let (l7, r7, t7, b7, _) = drop_from(7.5 * 0.3048);
        assert!(b7 > 0.0, "7.5 ft drop must activate bottom edge indicator");
        assert_eq!((l7, r7, t7), (0.0, 0.0, 0.0), "Upright drop must light bottom edge only");
        let (_, _, _, b15, _) = drop_from(15.0 * 0.3048);
        assert!(
            b15 > b7,
            "15 ft drop ({b15:.3}) must produce stronger bottom indicator than 7.5 ft drop ({b7:.3})"
        );

        // 3. Descending gently to hover at 2 ft after being high up (10 m) then cutting throttle suppresses indicator
        let mut q_hover_cut = QuadState::spawn(open_track, &cfg);
        q_hover_cut.armed = true;
        q_hover_cut.on_ground = false;
        q_hover_cut.pos = Vec3::new(0.0, 0.61, 0.0); // 2 ft
        q_hover_cut.fall_peak_y = 10.0; // was high earlier
        q_hover_cut.vel = Vec3::new(0.0, -0.5, 0.0);
        q_hover_cut.motor_thr = 0.45; // powered hover resets fall_peak_y
        q_hover_cut.step(StickInput { throttle: 0.45, ..idle }, &mut cfg, open_track);
        assert!(q_hover_cut.fall_peak_y < 1.0, "Powered hover must reset fall_peak_y");
        for _ in 0..200 {
            q_hover_cut.step(idle, &mut cfg, open_track);
            if q_hover_cut.on_ground {
                break;
            }
        }
        assert_eq!(q_hover_cut.hit_edge_bottom, 0.0, "Cutting throttle at 2 ft after hovering must not flash");

        // 4. Side walls & ceiling isolated tests
        static LEFT_WALL: [Structure; 1] = [Structure::aabb(-2.0, 0.0, -5.0, -1.0, 8.0, 5.0, StructureColor::Concrete)];
        let left_track = Track {
            name: "Left Wall",
            subtitle: "",
            start_pos: Vec3::ZERO,
            start_yaw: 0.0,
            gates: &[],
            structures: &LEFT_WALL,
        };
        let mut hit_left_wall = |speed: f32| {
            let mut q = QuadState::spawn(&left_track, &cfg);
            q.armed = true;
            q.on_ground = false;
            q.pos = Vec3::new(-1.0 + r_xy + 0.005, 3.0, 0.0);
            q.vel = Vec3::new(-speed, 0.0, 0.0);
            q.step(idle, &mut cfg, &left_track);
            (q.hit_edge_left, q.hit_edge_right, q.hit_edge_top, q.hit_edge_bottom)
        };
        for light_v in [1.5_f32, 2.5_f32] {
            assert_eq!(
                hit_left_wall(light_v),
                (0.0, 0.0, 0.0, 0.0),
                "Light brush at {light_v} m/s must NOT trigger hit indicator"
            );
        }
        let (ll_med, lr_med, lt_med, lb_med) = hit_left_wall(5.5);
        assert!(ll_med > 0.0 && lr_med == 0.0 && lt_med == 0.0 && lb_med == 0.0, "Solid left hit lights left edge only");
        let (ll_hard, _, _, _) = hit_left_wall(11.0);
        assert!(ll_hard > ll_med, "Harder left hit ({ll_hard:.3}) must exceed medium hit ({ll_med:.3})");

        static RIGHT_WALL: [Structure; 1] = [Structure::aabb(1.0, 0.0, -5.0, 2.0, 8.0, 5.0, StructureColor::Concrete)];
        let right_track = Track {
            name: "Right Wall",
            subtitle: "",
            start_pos: Vec3::ZERO,
            start_yaw: 0.0,
            gates: &[],
            structures: &RIGHT_WALL,
        };
        let mut q_right = QuadState::spawn(&right_track, &cfg);
        q_right.armed = true;
        q_right.on_ground = false;
        q_right.pos = Vec3::new(1.0 - r_xy - 0.005, 3.0, 0.0);
        q_right.vel = Vec3::new(6.0, 0.0, 0.0);
        q_right.step(idle, &mut cfg, &right_track);
        assert!(
            q_right.hit_edge_right > 0.0
                && q_right.hit_edge_left == 0.0
                && q_right.hit_edge_top == 0.0
                && q_right.hit_edge_bottom == 0.0,
            "Solid right hit must light right edge only"
        );

        static CEILING: [Structure; 1] = [Structure::aabb(-5.0, 4.0, -5.0, 5.0, 5.0, 5.0, StructureColor::Concrete)];
        let ceil_track = Track {
            name: "Ceiling",
            subtitle: "",
            start_pos: Vec3::ZERO,
            start_yaw: 0.0,
            gates: &[],
            structures: &CEILING,
        };
        let mut q_ceil = QuadState::spawn(&ceil_track, &cfg);
        q_ceil.armed = true;
        q_ceil.on_ground = false;
        q_ceil.pos = Vec3::new(0.0, 4.0 - r_y - 0.005, 0.0);
        q_ceil.vel = Vec3::new(0.0, 6.0, 0.0);
        q_ceil.step(idle, &mut cfg, &ceil_track);
        assert!(
            q_ceil.hit_edge_top > 0.0
                && q_ceil.hit_edge_left == 0.0
                && q_ceil.hit_edge_right == 0.0
                && q_ceil.hit_edge_bottom == 0.0,
            "Solid ceiling hit must light top edge only"
        );
    }

    #[test]
    fn test_air75_680mah_heavy_drift_harder_control_and_lighter_65mm_contrast() {
        use crate::config::QuadClass;
        let track = &TRACKS[0];
        let zero = StickInput::default();

        // 1. All new LiHV packs spawn at 4.35V; Stock spawns at 4.20V
        for pack in [
            BatteryPack::WeBleed300,
            BatteryPack::Tattu300,
            BatteryPack::Gnb340,
            BatteryPack::WeBleed450,
            BatteryPack::Tattu450,
            BatteryPack::Gnb530,
        ] {
            let mut cfg = Config::default();
            cfg.set_quad(QuadClass::Air75II);
            cfg.set_battery_pack(pack);
            let q = QuadState::spawn(track, &cfg);
            assert!(
                (q.cell_voltage - 4.35).abs() < 1e-4,
                "{pack:?} should spawn at 4.35V LiHV, got {:.2}V",
                q.cell_voltage
            );
        }
        let mut cfg_stock = Config::default();
        cfg_stock.set_quad(QuadClass::Air75II);
        cfg_stock.set_battery_pack(BatteryPack::Stock);
        assert!(
            (QuadState::spawn(track, &cfg_stock).cell_voltage - 4.20).abs() < 1e-4,
            "Stock pack should spawn at 4.20V"
        );

        // Helper: 1.0s post-flight throttle-cut drop
        let measure_drop = |quad_cls: QuadClass, pack: BatteryPack, fwd_mps: f32| -> f32 {
            let mut cfg = Config::default();
            cfg.set_quad(quad_cls);
            cfg.set_battery_pack(pack);
            let mut q = QuadState::spawn(track, &cfg);
            q.armed = true;
            q.on_ground = false;
            q.pos = Vec3::new(0.0, 50.0, 0.0);
            q.rot = Quat::from_axis_angle(Vec3::RIGHT, 32.0_f32.to_radians());
            q.vel = Vec3::new(0.0, 0.0, fwd_mps);
            q.motor_thr = 0.42;
            for _ in 0..240 {
                q.step(zero, &mut cfg, track);
            }
            50.0 - q.pos.y
        };

        // Helper: sharp uncoordinated banked turn + catch slide & peak propwash
        let measure_drift_and_wash = |quad_cls: QuadClass, pack: BatteryPack| -> (f32, f32) {
            let mut cfg = Config::default();
            cfg.set_quad(quad_cls);
            cfg.set_battery_pack(pack);
            cfg.flight_mode = FlightMode::Acro;
            cfg.prop_wash = PropWashLevel::Stock;
            let mut q = QuadState::spawn(track, &cfg);
            q.armed = true;
            q.on_ground = false;
            q.pos = Vec3::new(0.0, 20.0, 0.0);
            q.vel = Vec3::new(0.0, 0.0, 12.0);
            q.motor_thr = 0.35;
            let chop_turn = StickInput { throttle: 0.0, yaw: 0.85, pitch: 0.15, roll: 0.85 };
            for _ in 0..60 {
                q.step(chop_turn, &mut cfg, track);
            }
            let catch_rot = Quat::from_axis_angle(Vec3::UP, 75.0_f32.to_radians())
                .mul(Quat::from_axis_angle(Vec3::RIGHT, 52.0_f32.to_radians()));
            q.rot = catch_rot;
            let catch = StickInput { throttle: 0.62, yaw: 0.0, pitch: 0.0, roll: 0.0 };
            let mut peak_wash = 0.0_f32;
            for _ in 0..108 {
                q.rot = catch_rot;
                q.step(catch, &mut cfg, track);
                peak_wash = peak_wash.max(q.prop_wash_level);
            }
            (q.pos.z, peak_wash)
        };

        // Helper: residual roll rate 80ms (19 steps @ 240Hz) after releasing full roll snap
        let measure_stop_carry = |quad_cls: QuadClass, pack: BatteryPack| -> f32 {
            let mut cfg = Config::default();
            cfg.set_quad(quad_cls);
            cfg.set_battery_pack(pack);
            cfg.flight_mode = FlightMode::Acro;
            let mut q = QuadState::spawn(track, &cfg);
            q.armed = true;
            q.on_ground = false;
            q.pos = Vec3::new(0.0, 25.0, 0.0);
            q.motor_thr = 0.40;
            let snap = StickInput { throttle: 0.40, yaw: 0.0, pitch: 0.0, roll: 1.0 };
            for _ in 0..36 {
                q.step(snap, &mut cfg, track);
            }
            let rel = StickInput { throttle: 0.40, yaw: 0.0, pitch: 0.0, roll: 0.0 };
            for _ in 0..19 {
                q.step(rel, &mut cfg, track);
            }
            q.omega.z.abs()
        };

        let drop_w65 = measure_drop(QuadClass::Whoop65, BatteryPack::WeBleed300, 12.0);
        let drop_air_stock = measure_drop(QuadClass::Air75II, BatteryPack::Stock, 13.0);
        let drop_air_680 = measure_drop(QuadClass::Air75II, BatteryPack::LavaII680, 13.0);

        let (z_w65, _) = measure_drift_and_wash(QuadClass::Whoop65, BatteryPack::WeBleed300);
        let (z_air_stock, wash_stock) = measure_drift_and_wash(QuadClass::Air75II, BatteryPack::Stock);
        let (z_air_680, wash_680) = measure_drift_and_wash(QuadClass::Air75II, BatteryPack::LavaII680);

        let carry_w65 = measure_stop_carry(QuadClass::Whoop65, BatteryPack::WeBleed300);
        let carry_air_stock = measure_stop_carry(QuadClass::Air75II, BatteryPack::Stock);
        let carry_air_680 = measure_stop_carry(QuadClass::Air75II, BatteryPack::LavaII680);

        // 2. Air75 II + 680mAh feels decisively heavier, driftier, and harder to control than Stock
        assert!(
            drop_air_680 >= drop_air_stock + 1.8,
            "Air75 II 680mAh ({drop_air_680:.2}m) must drop >=1.8m faster than Stock ({drop_air_stock:.2}m)"
        );
        assert!(
            z_air_680 > z_air_stock + 0.6,
            "Air75 II 680mAh ({z_air_680:.2}m) must drift >0.6m wider than Stock ({z_air_stock:.2}m)"
        );
        assert!(
            carry_air_680 > carry_air_stock,
            "Air75 II 680mAh ({carry_air_680:.3} rad/s) must carry more roll overshoot than Stock ({carry_air_stock:.3} rad/s)"
        );
        assert!(
            wash_680 > wash_stock,
            "Air75 II 680mAh ({wash_680:.3}) must trigger stronger cornering propwash than Stock ({wash_stock:.3})"
        );

        // 3. 65mm feels markedly lighter and crisper in contrast
        assert!(
            drop_w65 + 1.2 < drop_air_stock,
            "65mm WeBleed300 ({drop_w65:.2}m) must drop >1.2m lighter than Air75 II Stock ({drop_air_stock:.2}m)"
        );
        assert!(
            z_w65 < z_air_stock,
            "65mm WeBleed300 ({z_w65:.2}m) must carve tighter than Air75 II Stock ({z_air_stock:.2}m)"
        );
        assert!(
            carry_w65 < carry_air_680,
            "65mm WeBleed300 ({carry_w65:.3} rad/s) must stop crisper than Air75 II 680mAh ({carry_air_680:.3} rad/s)"
        );
    }
}
