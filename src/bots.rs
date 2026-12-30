//! Zero-allocation AI competition bots (2 drones, 2 difficulty modes).
//!
//! - In **Time Trial / Race** mode: both bots fly the track's gate loop using smooth
//!   entry-to-center-to-exit look-ahead lines with per-bot lateral spacing, obstacle
//!   avoidance, realistic FPV pitch/bank attitude, and lap/finish tracking.
//! - In **Freestyle** mode: both bots roam the map performing organic FPV freestyle
//!   lines, powerloops, barrel rolls, flips, and banked orbits around track landmarks.
//! - Bot flight speed and 3D model match the player's selected `QuadClass`, rendered
//!   in two distinct high-contrast colors (Cyan/Blue and Orange/Gold).

use crate::config::{BotDifficulty, Config, GameMode, QuadClass};
use crate::math::{Quat, Vec3};
use crate::physics::QuadState;
use crate::tracks::{GateKind, Structure, Track};

pub const NUM_BOTS: usize = 2;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FreestyleTrick {
    Cruise,
    BarrelRoll,
    BackFlip,
    FrontFlip,
    PowerLoop,
    Orbit,
}

const BOT_GRAVITY: f32 = 9.81;
/// Quadratic drag coefficient (1/m): ~0.012 gives ~7 m/s² drag at 24 m/s.
const BOT_DRAG: f32 = 0.012;

#[derive(Copy, Clone, Debug)]
pub struct BotDrone {
    pub active: bool,
    pub pos: Vec3,
    pub vel: Vec3,
    pub rot: Quat,
    pub prop_phase: f32,
    /// Visual palette index: 0 = Cyan/Blue, 1 = Orange/Gold.
    pub color_idx: u8,
    // Race state
    pub next_gate: usize,
    pub lap: u32,
    pub finished: bool,
    pub finish_time: f32,
    pub race_time: f32,
    gate_stage: u8, // 0 = approach entry point, 1 = fly through center
    // Freestyle state
    fs_target: Vec3,
    fs_trick: FreestyleTrick,
    fs_trick_t: f32,
    fs_trick_dur: f32,
    fs_trick_cooldown: f32,
    fs_orbit_dir: f32,
    fs_rng: u32,
    wobble_phase: f32,
    /// Unit thrust axis (body up) — slews at a finite attitude rate, giving bots real momentum.
    thrust_dir: Vec3,
    /// Collective thrust acceleration (m/s²) with first-order motor lag.
    thrust_mag: f32,
}

impl BotDrone {
    fn spawn_one(idx: usize, track: &Track, cfg: &Config) -> Self {
        let half_h = cfg.quad.collision_half_height();
        let fwd = Vec3::new(track.start_yaw.sin(), 0.0, track.start_yaw.cos());
        let right = Vec3::new(track.start_yaw.cos(), 0.0, -track.start_yaw.sin());
        // Spawn left & right slightly ahead/beside the player on the starting grid
        let side = if idx == 0 { -1.35 } else { 1.35 };
        let stagger = if idx == 0 { 0.35 } else { 0.55 };
        let pos = Vec3::new(
            track.start_pos.x + right.x * side + fwd.x * stagger,
            half_h.max(0.08),
            track.start_pos.z + right.z * side + fwd.z * stagger,
        );
        let seed = 0x9E37_79B9u32
            .wrapping_mul((idx as u32) + 1)
            .wrapping_add((cfg.track_index as u32 + 1).wrapping_mul(0x85EB_CA6B));
        let mut bot = Self {
            active: cfg.bot_difficulty.is_enabled(),
            pos,
            vel: Vec3::ZERO,
            rot: Quat::from_axis_angle(Vec3::UP, track.start_yaw),
            prop_phase: idx as f32 * 1.7,
            color_idx: idx as u8,
            next_gate: 0,
            lap: 1,
            finished: false,
            finish_time: 0.0,
            race_time: 0.0,
            gate_stage: 0,
            fs_target: Vec3::new(pos.x, 4.5, pos.z + 14.0),
            fs_trick: FreestyleTrick::Cruise,
            fs_trick_t: 0.0,
            fs_trick_dur: 1.0,
            fs_trick_cooldown: 1.8 + idx as f32 * 1.1,
            fs_orbit_dir: if idx == 0 { 1.0 } else { -1.0 },
            fs_rng: seed.max(1),
            wobble_phase: idx as f32 * 2.4,
            thrust_dir: Vec3::UP,
            thrust_mag: BOT_GRAVITY,
        };
        bot.pick_freestyle_target(track);
        bot
    }

    #[inline]
    fn rand_u32(&mut self) -> u32 {
        let mut x = self.fs_rng;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.fs_rng = x.max(1);
        x
    }

    #[inline]
    fn rand_f32(&mut self) -> f32 {
        (self.rand_u32() & 0x00FF_FFFF) as f32 / 16_777_216.0
    }

    #[inline]
    fn rand_range(&mut self, lo: f32, hi: f32) -> f32 {
        lo + (hi - lo) * self.rand_f32()
    }

    fn pick_freestyle_target(&mut self, track: &Track) {
        // Blend between track gate vicinities and open scenic spots so bots stay in the action!
        if !track.gates.is_empty() && (self.rand_u32() & 3) != 0 {
            let gi = (self.rand_u32() as usize) % track.gates.len();
            let c = track.gates[gi].center();
            let ox = self.rand_range(-10.0, 10.0);
            let oz = self.rand_range(-10.0, 10.0);
            let oy = self.rand_range(2.2, 13.5);
            self.fs_target = Vec3::new(
                (c.x + ox).clamp(-58.0, 58.0),
                oy.max(2.0),
                (c.z + oz).clamp(-58.0, 88.0),
            );
        } else {
            self.fs_target = Vec3::new(
                self.rand_range(-42.0, 42.0),
                self.rand_range(2.8, 15.0),
                self.rand_range(-28.0, 72.0),
            );
        }
    }

    /// Base cruising speed (m/s) scaled to the player's selected `QuadClass` and difficulty.
    fn target_speed(quad: QuadClass, diff: BotDifficulty, color_idx: u8, freestyle: bool) -> f32 {
        let class_spd = match quad {
            QuadClass::Whoop65 => 10.5,
            QuadClass::Mobula6FreestyleHD => 11.5,
            QuadClass::Air75II => 12.5,
            QuadClass::Mobula7FreestyleHD => 13.5,
            QuadClass::Meteor75ProII => 14.0,
            QuadClass::Toothpick3 => 19.0,
            QuadClass::Freestyle5 => 24.5,
            QuadClass::Racer5 => 29.0,
        };
        let diff_mul = match diff {
            BotDifficulty::Off => 0.0,
            BotDifficulty::Easy => if color_idx == 0 { 0.68 } else { 0.61 },
            BotDifficulty::Hard => if color_idx == 0 { 0.98 } else { 0.92 },
        };
        let mode_mul = if freestyle { 0.84 } else { 1.0 };
        class_spd * diff_mul * mode_mul
    }

    /// Update one bot over `dt` seconds.
    fn step(&mut self, dt: f32, track: &Track, cfg: &Config, launched: bool) {
        if !self.active || !cfg.bot_difficulty.is_enabled() {
            return;
        }
        let dt = dt.clamp(0.0, 0.05);
        self.prop_phase = (self.prop_phase + dt * 42.0) % (std::f32::consts::TAU * 4.0);
        self.wobble_phase += dt * (2.2 + self.color_idx as f32 * 0.45);

        if !launched {
            // Idling on the start pad with spinning props, waiting for launch!
            let half_h = cfg.quad.collision_half_height().max(0.08);
            self.pos.y = half_h;
            self.vel = Vec3::ZERO;
            return;
        }

        let prev_pos = self.pos;
        match cfg.game_mode {
            GameMode::Race => self.step_race(dt, track, cfg, prev_pos),
            GameMode::Freestyle => self.step_freestyle(dt, track, cfg),
        }
    }


    /// Thrust-vector flight model shared by Race and Freestyle bots.
    ///
    /// Instead of steering velocity directly ("on rails"), the autopilot only chooses a
    /// desired acceleration. The quad must tilt its thrust axis toward it at a limited
    /// attitude rate, collective thrust is capped by thrust-to-weight and lags like real
    /// motors, and gravity + quadratic drag act on the airframe. Bots therefore carry
    /// momentum, swing wide in fast corners, and bank before they can change direction.
    /// Returns the real resulting acceleration (used for banked attitude).
    fn fly_physics(&mut self, desired_vel: Vec3, gain: f32, is_hard: bool, dt: f32) -> Vec3 {
        let g = Vec3::new(0.0, BOT_GRAVITY, 0.0);
        let spd = self.vel.len();
        let drag = self.vel.scale(-BOT_DRAG * spd);
        let want_acc = desired_vel.sub(self.vel).scale(gain);
        // Thrust needed = desired accel + gravity compensation - drag
        let mut t_req = want_acc.add(g).sub(drag);
        let max_t = BOT_GRAVITY * if is_hard { 4.6 } else { 3.6 };
        let min_up = BOT_GRAVITY * 0.20;
        if t_req.y < min_up {
            t_req.y = min_up;
        }
        let req_mag = t_req.len().max(1e-4);
        let req_dir = t_req.scale(1.0 / req_mag);
        // Finite attitude slew rate (rad/s)
        let max_rate = if is_hard { 9.5 } else { 6.5 };
        let cos_a = self.thrust_dir.dot(req_dir).clamp(-1.0, 1.0);
        let ang = cos_a.acos();
        let max_step = max_rate * dt;
        if ang <= max_step || ang < 1e-4 {
            self.thrust_dir = req_dir;
        } else {
            let t = max_step / ang;
            self.thrust_dir = self.thrust_dir.scale(1.0 - t).add(req_dir.scale(t)).normalized();
        }
        // Motor lag (~45 ms) toward the magnitude, projected on the current axis
        let target_mag = (t_req.dot(self.thrust_dir)).clamp(0.0, max_t);
        let k = dt / (0.045 + dt);
        self.thrust_mag += (target_mag - self.thrust_mag) * k;
        let accel = self.thrust_dir.scale(self.thrust_mag).sub(g).add(drag);
        self.vel = self.vel.add(accel.scale(dt));
        accel
    }

    fn step_race(&mut self, dt: f32, track: &Track, cfg: &Config, prev_pos: Vec3) {
        if track.gates.is_empty() {
            self.step_freestyle(dt, track, cfg);
            return;
        }
        if !self.finished {
            self.race_time += dt;
        }

        let g_idx = self.next_gate % track.gates.len();
        let gate = &track.gates[g_idx];
        let g_center = gate.center();
        let g_fwd = gate.forward();
        let g_right = gate.right();

        // Small per-bot lateral lane offset so the two bots race side-by-side cleanly
        let lane = if self.color_idx == 0 { -0.36 } else { 0.36 } * (gate.width * 0.25).min(1.0);
        let lat_offset = g_right.scale(lane);

        // Two-stage approach: line up cleanly in front of the gate, then punch through its center
        let target = if gate.kind == GateKind::Dive {
            let above = Vec3::new(g_center.x + lat_offset.x, g_center.y + 5.5, g_center.z + lat_offset.z);
            let d_above = above.sub(self.pos).len();
            if self.gate_stage == 0 && d_above > 3.2 && self.pos.y < g_center.y + 3.0 {
                above
            } else {
                self.gate_stage = 1;
                Vec3::new(g_center.x + lat_offset.x, (g_center.y - 2.2).max(1.0), g_center.z + lat_offset.z)
            }
        } else {
            // Pick whichever side of the gate we're approaching from for smooth entry
            let to_center = g_center.sub(self.pos);
            let side_dot = to_center.dot(g_fwd);
            let entry_dir = if side_dot >= 0.0 { g_fwd.scale(-1.0) } else { g_fwd };
            let entry_pt = g_center.add(entry_dir.scale(3.4)).add(lat_offset);
            let dist_center = to_center.len();
            if self.gate_stage == 0 && dist_center > 5.0 {
                let d_entry = entry_pt.sub(self.pos).len();
                if d_entry < 2.8 {
                    self.gate_stage = 1;
                    g_center.add(lat_offset)
                } else {
                    entry_pt
                }
            } else {
                self.gate_stage = 1;
                // Aim slightly past the gate center along travel direction so we pass cleanly through
                let pass_dir = if side_dot >= 0.0 { g_fwd } else { g_fwd.scale(-1.0) };
                // Racing-line lookahead: start carving toward the following gate on exit
                let nxt = track.gates[(g_idx + 1) % track.gates.len()].center();
                let to_nxt = nxt.sub(g_center);
                let nl = to_nxt.len().max(1e-3);
                let bias = to_nxt.scale(0.6 / nl);
                g_center.add(pass_dir.scale(1.2)).add(bias).add(lat_offset)
            }
        };

        let max_spd = Self::target_speed(cfg.quad, cfg.bot_difficulty, self.color_idx, false);
        let is_hard = cfg.bot_difficulty == BotDifficulty::Hard;
        let to_target = target.sub(self.pos);
        let dist = to_target.len().max(1e-4);
        let dir = to_target.scale(1.0 / dist);

        // Slow slightly for sharp turns so bots carve realistic racing arcs
        let cur_spd = self.vel.len();
        let align = if cur_spd > 0.5 {
            self.vel.scale(1.0 / cur_spd).dot(dir).clamp(-1.0, 1.0)
        } else {
            1.0
        };
        let corner_factor = 0.52 + 0.48 * align.max(0.0);
        let desired_spd = max_spd * corner_factor;
        let mut desired_vel = dir.scale(desired_spd);

        // Organic human-like flight micro-wobble (stronger on Easy, tighter on Hard)
        let wob_amp = if is_hard { 0.25 } else { 0.75 };
        desired_vel.x += self.wobble_phase.sin() * wob_amp;
        desired_vel.y += (self.wobble_phase * 1.3).cos() * (wob_amp * 0.5);

        // Obstacle avoidance
        let avoid = obstacle_avoidance(self.pos, desired_vel, track.structures);
        desired_vel = desired_vel.add(avoid);

        let accel_gain = if is_hard { 5.2 } else { 3.2 };
        let accel = self.fly_physics(desired_vel, accel_gain, is_hard, dt);

        // Soft safety cap only (momentum is otherwise preserved by the thrust model)
        let spd = self.vel.len();
        if spd > max_spd * 1.3 {
            self.vel = self.vel.scale((max_spd * 1.3) / spd);
        }

        self.pos = self.pos.add(self.vel.scale(dt));
        if self.pos.y < 0.45 {
            self.pos.y = 0.45;
            if self.vel.y < 0.0 {
                self.vel.y = 0.0;
            }
        }

        // Compute realistic banked FPV attitude from velocity + lateral acceleration
        self.rot = compute_fpv_attitude(self.vel, accel, self.rot, dt);

        // Check gate pass (either real plane crossing or close proximity to center)
        let passed = gate.check_pass(prev_pos, self.pos)
            || self.pos.sub(g_center).len() < (gate.width * 0.42).max(1.25);
        if passed {
            self.next_gate += 1;
            self.gate_stage = 0;
            if self.next_gate >= track.gates.len() {
                self.next_gate = 0;
                if cfg.race_laps > 0 && self.lap >= cfg.race_laps as u32 && !self.finished {
                    self.finished = true;
                    self.finish_time = self.race_time;
                }
                self.lap += 1;
            }
        }
    }

    fn step_freestyle(&mut self, dt: f32, track: &Track, cfg: &Config) {
        let is_hard = cfg.bot_difficulty == BotDifficulty::Hard;
        let max_spd = Self::target_speed(cfg.quad, cfg.bot_difficulty, self.color_idx, true);

        // Manage trick timer & transitions
        if self.fs_trick != FreestyleTrick::Cruise {
            self.fs_trick_t += dt;
            if self.fs_trick_t >= self.fs_trick_dur {
                self.fs_trick = FreestyleTrick::Cruise;
                self.fs_trick_t = 0.0;
                self.fs_trick_cooldown = if is_hard {
                    self.rand_range(1.2, 2.8)
                } else {
                    self.rand_range(2.6, 5.2)
                };
            }
        } else {
            self.fs_trick_cooldown -= dt;
            if self.fs_trick_cooldown <= 0.0 && self.pos.y > 3.2 {
                let roll = self.rand_u32() % 5;
                self.fs_trick = match roll {
                    0 => FreestyleTrick::BarrelRoll,
                    1 => FreestyleTrick::BackFlip,
                    2 => FreestyleTrick::FrontFlip,
                    3 => FreestyleTrick::PowerLoop,
                    _ => FreestyleTrick::Orbit,
                };
                self.fs_trick_t = 0.0;
                self.fs_orbit_dir = if (self.rand_u32() & 1) == 0 { 1.0 } else { -1.0 };
                self.fs_trick_dur = match self.fs_trick {
                    FreestyleTrick::BarrelRoll | FreestyleTrick::BackFlip | FreestyleTrick::FrontFlip => {
                        if is_hard { 0.65 } else { 0.95 }
                    }
                    FreestyleTrick::PowerLoop => if is_hard { 1.5 } else { 2.0 },
                    FreestyleTrick::Orbit => if is_hard { 2.2 } else { 3.0 },
                    FreestyleTrick::Cruise => 1.0,
                };
            }
        }

        // Waypoint steering
        let to_t = self.fs_target.sub(self.pos);
        let dist = to_t.len();
        if dist < 4.5 {
            self.pick_freestyle_target(track);
        }
        let dir = if dist > 1e-4 { to_t.scale(1.0 / dist) } else { Vec3::FORWARD };

        let mut desired_vel = match self.fs_trick {
            FreestyleTrick::PowerLoop => {
                // Vertical loop velocity profile
                let frac = (self.fs_trick_t / self.fs_trick_dur.max(0.1)).clamp(0.0, 1.0);
                let ang = frac * std::f32::consts::TAU;
                let horiz = Vec3::new(dir.x, 0.0, dir.z).normalized();
                let fwd = if horiz.len_sq() > 0.01 { horiz } else { Vec3::FORWARD };
                let loop_spd = max_spd * 0.85;
                fwd.scale(ang.cos() * loop_spd)
                    .add(Vec3::UP.scale(ang.sin() * loop_spd))
            }
            FreestyleTrick::Orbit => {
                // Banked circular orbit around current target
                let horiz = Vec3::new(to_t.x, 0.0, to_t.z);
                let r = horiz.len().max(1.0);
                let radial = horiz.scale(1.0 / r);
                let tangent = Vec3::new(-radial.z * self.fs_orbit_dir, 0.0, radial.x * self.fs_orbit_dir);
                let pull = radial.scale((r - 8.5).clamp(-3.0, 3.0) * 0.45);
                let vy = (self.fs_target.y - self.pos.y).clamp(-3.0, 3.0);
                tangent.scale(max_spd * 0.82).add(pull).add(Vec3::new(0.0, vy, 0.0))
            }
            _ => {
                let swoop_y = (self.wobble_phase * 0.85).sin() * 1.4;
                dir.scale(max_spd).add(Vec3::new(0.0, swoop_y, 0.0))
            }
        };

        let avoid = obstacle_avoidance(self.pos, desired_vel, track.structures);
        desired_vel = desired_vel.add(avoid);

        let accel_gain = if is_hard { 4.4 } else { 2.8 };
        let accel = self.fly_physics(desired_vel, accel_gain, is_hard, dt);

        let spd = self.vel.len();
        if spd > max_spd * 1.3 {
            self.vel = self.vel.scale((max_spd * 1.3) / spd);
        }

        self.pos = self.pos.add(self.vel.scale(dt));
        if self.pos.y < 1.0 {
            self.pos.y = 1.0;
            if self.vel.y < 0.0 {
                self.vel.y = 0.0;
            }
        } else if self.pos.y > 38.0 {
            self.pos.y = 38.0;
            if self.vel.y > 0.0 {
                self.vel.y = 0.0;
            }
        }

        // Base FPV attitude + acro trick spin overlay!
        let base_rot = compute_fpv_attitude(self.vel, accel, self.rot, dt);
        let frac = (self.fs_trick_t / self.fs_trick_dur.max(0.1)).clamp(0.0, 1.0);
        self.rot = match self.fs_trick {
            FreestyleTrick::BarrelRoll => {
                base_rot.mul(Quat::from_axis_angle(Vec3::FORWARD, frac * std::f32::consts::TAU * self.fs_orbit_dir)).normalized()
            }
            FreestyleTrick::BackFlip => {
                base_rot.mul(Quat::from_axis_angle(Vec3::RIGHT, -frac * std::f32::consts::TAU)).normalized()
            }
            FreestyleTrick::FrontFlip => {
                base_rot.mul(Quat::from_axis_angle(Vec3::RIGHT, frac * std::f32::consts::TAU)).normalized()
            }
            FreestyleTrick::PowerLoop => {
                base_rot.mul(Quat::from_axis_angle(Vec3::RIGHT, -frac * std::f32::consts::TAU)).normalized()
            }
            FreestyleTrick::Orbit | FreestyleTrick::Cruise => base_rot,
        };
    }

    /// Progress metric in Race mode for ranking (higher = further ahead).
    pub fn race_progress(&self, track: &Track) -> (u8, u32, usize, f32) {
        let fin_flag = if self.finished { 1 } else { 0 };
        let neg_dist = if !track.gates.is_empty() {
            -self.pos.sub(track.gates[self.next_gate % track.gates.len()].center()).len()
        } else {
            0.0
        };
        (fin_flag, self.lap, self.next_gate, neg_dist)
    }
}

/// Container holding the 2 competition AI bots (zero heap allocations).
#[derive(Copy, Clone, Debug)]
pub struct BotSwarm {
    pub bots: [BotDrone; NUM_BOTS],
}

impl BotSwarm {
    pub fn spawn(track: &Track, cfg: &Config) -> Self {
        Self {
            bots: [
                BotDrone::spawn_one(0, track, cfg),
                BotDrone::spawn_one(1, track, cfg),
            ],
        }
    }

    pub fn reset(&mut self, track: &Track, cfg: &Config) {
        *self = Self::spawn(track, cfg);
    }

    pub fn is_active(&self, cfg: &Config) -> bool {
        cfg.bot_difficulty.is_enabled() && (self.bots[0].active || self.bots[1].active)
    }

    /// Advance both bots by `dt` seconds.
    pub fn step(&mut self, dt: f32, track: &Track, cfg: &Config, quad: &QuadState) {
        let enabled = cfg.bot_difficulty.is_enabled();
        for b in &mut self.bots {
            b.active = enabled;
        }
        if !enabled {
            return;
        }
        // In Race mode, launch off the line as soon as the player lifts off (lap_started);
        // in Freestyle mode, fly immediately once armed!
        let launched = match cfg.game_mode {
            GameMode::Race => quad.lap_started,
            GameMode::Freestyle => quad.armed || quad.has_flown,
        };
        for b in &mut self.bots {
            b.step(dt, track, cfg, launched);
        }
    }

    /// Compute the player's live race position (1, 2, or 3) against the 2 bots.
    pub fn player_rank(&self, quad: &QuadState, track: &Track) -> u8 {
        let p_fin = if quad.race_finished { 1u8 } else { 0u8 };
        let p_neg_dist = if !track.gates.is_empty() {
            -quad.pos.sub(track.gates[quad.next_gate % track.gates.len()].center()).len()
        } else {
            0.0
        };
        let mut rank = 1u8;
        for b in &self.bots {
            if !b.active {
                continue;
            }
            let (bf, bl, bg, bd) = b.race_progress(track);
            let bot_ahead = if bf != p_fin {
                bf > p_fin
            } else if bf == 1 {
                b.finish_time < quad.race_time
            } else if bl != quad.lap {
                bl > quad.lap
            } else if bg != quad.next_gate {
                bg > quad.next_gate
            } else {
                bd > p_neg_dist
            };
            if bot_ahead {
                rank += 1;
            }
        }
        rank
    }
}

/// Lightweight AABB obstacle avoidance steer vector so bots weave cleanly around buildings/trees.
fn obstacle_avoidance(pos: Vec3, vel: Vec3, structures: &[Structure]) -> Vec3 {
    let mut steer = Vec3::ZERO;
    let look_ahead = pos.add(vel.normalized().scale(3.0));
    let pad = 1.65;
    for s in structures {
        // Quick broad-phase rejection around look-ahead point
        if look_ahead.x < s.min.x - pad
            || look_ahead.x > s.max.x + pad
            || look_ahead.y < s.min.y - pad
            || look_ahead.y > s.max.y + pad
            || look_ahead.z < s.min.z - pad
            || look_ahead.z > s.max.z + pad
        {
            continue;
        }
        let cx = 0.5 * (s.min.x + s.max.x);
        let cz = 0.5 * (s.min.z + s.max.z);
        let dx = pos.x - cx;
        let dz = pos.z - cz;
        let h_len = (dx * dx + dz * dz).sqrt().max(0.1);
        steer.x += (dx / h_len) * 8.5;
        steer.z += (dz / h_len) * 8.5;
        if pos.y < s.max.y + 1.5 {
            steer.y += 6.5;
        }
    }
    steer
}

/// Compute a smooth FPV quad orientation (heading + forward pitch + cornering bank).
fn compute_fpv_attitude(vel: Vec3, accel: Vec3, prev_rot: Quat, _dt: f32) -> Quat {
    let h_spd = (vel.x * vel.x + vel.z * vel.z).sqrt();
    let yaw = if h_spd > 0.35 {
        vel.x.atan2(vel.z)
    } else {
        let (_, _, fwd) = prev_rot.basis();
        fwd.x.atan2(fwd.z)
    };
    let pitch = (h_spd * 0.032).clamp(0.05, 0.72);
    let right = Vec3::new(yaw.cos(), 0.0, -yaw.sin());
    let lat_acc = accel.dot(right);
    let roll = (-lat_acc * 0.045).clamp(-0.78, 0.78);

    let q_yaw = Quat::from_axis_angle(Vec3::UP, yaw);
    let q_pitch = Quat::from_axis_angle(Vec3::RIGHT, pitch);
    let q_roll = Quat::from_axis_angle(Vec3::FORWARD, roll);
    q_yaw.mul(q_pitch).mul(q_roll).normalized()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tracks::TRACKS;

    #[test]
    fn test_bots_race_complete_gates_and_hard_is_faster_than_easy() {
        let track = &TRACKS[0];

        let mut cfg_easy = Config::default();
        cfg_easy.game_mode = GameMode::Race;
        cfg_easy.bot_difficulty = BotDifficulty::Easy;
        cfg_easy.race_laps = 3;
        let mut quad = QuadState::spawn(track, &cfg_easy);
        quad.armed = true;
        quad.lap_started = true;

        let mut easy_swarm = BotSwarm::spawn(track, &cfg_easy);
        let mut cfg_hard = cfg_easy.clone();
        cfg_hard.bot_difficulty = BotDifficulty::Hard;
        let mut hard_swarm = BotSwarm::spawn(track, &cfg_hard);

        for _ in 0..(60 * 12) {
            easy_swarm.step(1.0 / 60.0, track, &cfg_easy, &quad);
            hard_swarm.step(1.0 / 60.0, track, &cfg_hard, &quad);
        }

        let easy_gates = (easy_swarm.bots[0].lap - 1) as usize * track.gates.len() + easy_swarm.bots[0].next_gate;
        let hard_gates = (hard_swarm.bots[0].lap - 1) as usize * track.gates.len() + hard_swarm.bots[0].next_gate;
        assert!(easy_gates >= 2, "Easy bot should fly through track gates, got {easy_gates}");
        assert!(
            hard_gates > easy_gates,
            "Hard bot ({hard_gates} gates) should be faster than Easy bot ({easy_gates} gates)"
        );
        // Two bots must have distinct colors
        assert_ne!(easy_swarm.bots[0].color_idx, easy_swarm.bots[1].color_idx);
    }

    #[test]
    fn test_bots_freestyle_roam_and_stay_airborne() {
        let track = &TRACKS[3]; // Bando
        let mut cfg = Config::default();
        cfg.game_mode = GameMode::Freestyle;
        cfg.bot_difficulty = BotDifficulty::Hard;
        let mut quad = QuadState::spawn(track, &cfg);
        quad.armed = true;

        let mut swarm = BotSwarm::spawn(track, &cfg);
        let start0 = swarm.bots[0].pos;
        let start1 = swarm.bots[1].pos;
        for _ in 0..(60 * 8) {
            swarm.step(1.0 / 60.0, track, &cfg, &quad);
        }
        assert!(swarm.bots[0].pos.sub(start0).len() > 5.0, "Bot 0 should fly around in freestyle");
        assert!(swarm.bots[1].pos.sub(start1).len() > 5.0, "Bot 1 should fly around in freestyle");
        assert!(swarm.bots[0].pos.y >= 1.0 && swarm.bots[1].pos.y >= 1.0);
    }

    #[test]
    fn test_bot_thrust_model_carries_momentum_through_reversal() {
        let track = &TRACKS[0];
        let mut cfg = Config::default();
        cfg.game_mode = GameMode::Freestyle;
        cfg.bot_difficulty = BotDifficulty::Hard;
        let mut swarm = BotSwarm::spawn(track, &cfg);
        let b = &mut swarm.bots[0];
        b.pos = Vec3::new(0.0, 10.0, 0.0);
        b.vel = Vec3::new(0.0, 0.0, 20.0);
        b.thrust_dir = Vec3::UP;
        b.thrust_mag = BOT_GRAVITY;
        // Command an instant full reversal: physics must not snap velocity
        let target = Vec3::new(0.0, 0.0, -20.0);
        b.fly_physics(target, 5.0, true, 1.0 / 60.0);
        assert!(b.vel.z > 19.0, "Bot must keep momentum on the first frame, vz={}", b.vel.z);
        for _ in 0..15 {
            b.fly_physics(target, 5.0, true, 1.0 / 60.0);
        }
        assert!(b.vel.z > 0.0, "0.25s is not enough to fully reverse 20 m/s, vz={}", b.vel.z);
        assert!(b.thrust_dir.z < -0.3, "Bot must bank its thrust axis into the reversal");
        for _ in 0..240 {
            b.fly_physics(target, 5.0, true, 1.0 / 60.0);
        }
        assert!(b.vel.z < -10.0, "Bot should eventually complete the reversal, vz={}", b.vel.z);
    }

    #[test]
    fn test_bots_off_stays_inactive() {
        let track = &TRACKS[0];
        let mut cfg = Config::default();
        cfg.bot_difficulty = BotDifficulty::Off;
        let quad = QuadState::spawn(track, &cfg);
        let mut swarm = BotSwarm::spawn(track, &cfg);
        assert!(!swarm.is_active(&cfg));
        let p0 = swarm.bots[0].pos;
        swarm.step(1.0 / 60.0, track, &cfg, &quad);
        assert_eq!(swarm.bots[0].pos.x, p0.x);
        assert_eq!(swarm.bots[0].pos.z, p0.z);
    }

    #[test]
    fn test_bots_race_on_whoop_pvc_and_playground() {
        for ti in [4usize, 5usize] {
            let track = &TRACKS[ti];
            let mut cfg = Config::default();
            cfg.track_index = ti;
            cfg.game_mode = GameMode::Race;
            cfg.bot_difficulty = BotDifficulty::Hard;
            cfg.race_laps = 3;
            let mut quad = QuadState::spawn(track, &cfg);
            quad.armed = true;
            quad.lap_started = true;

            let mut swarm = BotSwarm::spawn(track, &cfg);
            for _ in 0..(60 * 20) {
                swarm.step(1.0 / 60.0, track, &cfg, &quad);
            }
            let b0_gates = (swarm.bots[0].lap - 1) as usize * track.gates.len() + swarm.bots[0].next_gate;
            let b1_gates = (swarm.bots[1].lap - 1) as usize * track.gates.len() + swarm.bots[1].next_gate;
            assert!(
                b0_gates >= 6 && b1_gates >= 6,
                "Bots should smoothly race track '{}', got b0={b0_gates} b1={b1_gates}",
                track.name
            );
        }
    }
}
