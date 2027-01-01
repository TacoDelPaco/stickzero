//! Zero-allocation background Blackbox Flight Replay DVR (`.szr`).
//!
//! During flight, [`DvrRecorder`] writes one 64-byte [`ReplayFrame`] per rendered 60 Hz frame
//! into a pre-allocated ring buffer (~1.15 MB for 5 full minutes) with zero heap allocations
//! and zero microSD I/O. When the pilot disarms, restarts, or returns to the menu after at
//! least 2 seconds of flight, the clip is saved to `~/.config/stickzero/replays/` (and old
//! clips beyond 24 are pruned automatically) so flights can be re-watched at 60 FPS inside
//! StickZero or exported to `.mp4` / `.avi` via [`crate::dvr_export`].

use crate::config::{
    BatteryPack, Config, FlightMode, GameMode, QuadClass, RenderStyle, StickOverlay, VisualTheme,
};
use crate::input::FlightControlSource;
use crate::math::{Quat, Vec3};
use crate::physics::{QuadState, StickInput};
use crate::tracks::TRACKS;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

pub const DVR_FPS: u8 = 60;
/// 5 minutes @ 60 FPS = 18,000 frames (~1.15 MB pre-allocated once at startup).
pub const MAX_REPLAY_FRAMES: usize = 60 * 300;
/// Minimum recorded flight length to auto-save (2.0 s @ 60 FPS).
pub const MIN_AUTOSAVE_FRAMES: usize = 120;
/// Keep the newest 24 `.szr` replays (~4–6 MB max on microSD).
pub const MAX_SAVED_REPLAYS: usize = 24;

const MAGIC: &[u8; 4] = b"SZR1";
const HEADER_BYTES: usize = 36;
const FRAME_BYTES: usize = 64;

const FLAG_ARMED: u8 = 1 << 0;
const FLAG_ON_GROUND: u8 = 1 << 1;
const FLAG_INVERTED: u8 = 1 << 2;
const FLAG_TURTLE_ACTIVE: u8 = 1 << 3;
const FLAG_TURTLE_MODE: u8 = 1 << 4;
const FLAG_HIT_FLASH: u8 = 1 << 5;
const FLAG_HAS_FLOWN: u8 = 1 << 6;
const FLAG_BATTERY_EMPTY: u8 = 1 << 7;

const HDR_FLAG_ANALOG: u8 = 1 << 0;
const HDR_FLAG_IMU: u8 = 1 << 1;
const HDR_FLAG_STICK_SHIFT: u8 = 2; // 2 bits: 0=Off, 1=Dot, 2=Trails

/// Fixed 64-byte flight snapshot captured once per rendered 60 Hz frame.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct ReplayFrame {
    pub pos: [f32; 3],
    pub vel: [f32; 3],
    pub rot: [f32; 4], // x, y, z, w
    /// Quantized sticks: throttle in [0..10000], yaw/pitch/roll in [-10000..10000].
    pub sticks: [i16; 4],
    pub flight_time_cs: u16,
    pub lap_time_cs: u16,
    pub cell_mv: u16,
    pub mah_used: u16,
    pub score: u32,
    pub throttle_pct: u8,
    pub next_gate: u8,
    pub combo_id: u8,
    pub flags: u8,
}

impl ReplayFrame {
    pub fn from_state(quad: &QuadState, sticks: StickInput) -> Self {
        let mut flags = 0u8;
        if quad.armed { flags |= FLAG_ARMED; }
        if quad.on_ground { flags |= FLAG_ON_GROUND; }
        if quad.inverted { flags |= FLAG_INVERTED; }
        if quad.turtle_active { flags |= FLAG_TURTLE_ACTIVE; }
        if quad.turtle_mode { flags |= FLAG_TURTLE_MODE; }
        if quad.hit_flash > 0.0 { flags |= FLAG_HIT_FLASH; }
        if quad.has_flown { flags |= FLAG_HAS_FLOWN; }
        if quad.battery_empty { flags |= FLAG_BATTERY_EMPTY; }

        let q = |v: f32| (v.clamp(-1.0, 1.0) * 10_000.0).round() as i16;
        let qt = (sticks.throttle.clamp(0.0, 1.0) * 10_000.0).round() as i16;

        Self {
            pos: [quad.pos.x, quad.pos.y, quad.pos.z],
            vel: [quad.vel.x, quad.vel.y, quad.vel.z],
            rot: [quad.rot.x, quad.rot.y, quad.rot.z, quad.rot.w],
            sticks: [qt, q(sticks.yaw), q(sticks.pitch), q(sticks.roll)],
            flight_time_cs: (quad.flight_time.max(0.0) * 100.0).min(u16::MAX as f32) as u16,
            lap_time_cs: (quad.lap_time.max(0.0) * 100.0).min(u16::MAX as f32) as u16,
            cell_mv: (quad.cell_voltage.max(0.0) * 1000.0).min(u16::MAX as f32) as u16,
            mah_used: quad.mah_used.max(0.0).min(u16::MAX as f32) as u16,
            score: quad.score,
            throttle_pct: quad.throttle_pct,
            next_gate: quad.next_gate.min(255) as u8,
            combo_id: if quad.combo_timer > 0.0 { encode_combo(quad.combo_text) } else { 0 },
            flags,
        }
    }

    pub fn sticks_input(&self) -> StickInput {
        StickInput {
            throttle: (self.sticks[0] as f32 / 10_000.0).clamp(0.0, 1.0),
            yaw: (self.sticks[1] as f32 / 10_000.0).clamp(-1.0, 1.0),
            pitch: (self.sticks[2] as f32 / 10_000.0).clamp(-1.0, 1.0),
            roll: (self.sticks[3] as f32 / 10_000.0).clamp(-1.0, 1.0),
        }
    }

    fn write_to(&self, out: &mut [u8; FRAME_BYTES]) {
        let mut o = 0;
        for &f in &self.pos {
            out[o..o + 4].copy_from_slice(&f.to_le_bytes());
            o += 4;
        }
        for &f in &self.vel {
            out[o..o + 4].copy_from_slice(&f.to_le_bytes());
            o += 4;
        }
        for &f in &self.rot {
            out[o..o + 4].copy_from_slice(&f.to_le_bytes());
            o += 4;
        }
        for &s in &self.sticks {
            out[o..o + 2].copy_from_slice(&s.to_le_bytes());
            o += 2;
        }
        out[o..o + 2].copy_from_slice(&self.flight_time_cs.to_le_bytes()); o += 2;
        out[o..o + 2].copy_from_slice(&self.lap_time_cs.to_le_bytes()); o += 2;
        out[o..o + 2].copy_from_slice(&self.cell_mv.to_le_bytes()); o += 2;
        out[o..o + 2].copy_from_slice(&self.mah_used.to_le_bytes()); o += 2;
        out[o..o + 4].copy_from_slice(&self.score.to_le_bytes()); o += 4;
        out[o] = self.throttle_pct;
        out[o + 1] = self.next_gate;
        out[o + 2] = self.combo_id;
        out[o + 3] = self.flags;
    }

    fn read_from(b: &[u8]) -> Option<Self> {
        if b.len() < FRAME_BYTES {
            return None;
        }
        let f32_at = |i: usize| f32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
        let i16_at = |i: usize| i16::from_le_bytes([b[i], b[i + 1]]);
        let u16_at = |i: usize| u16::from_le_bytes([b[i], b[i + 1]]);
        let u32_at = |i: usize| u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
        Some(Self {
            pos: [f32_at(0), f32_at(4), f32_at(8)],
            vel: [f32_at(12), f32_at(16), f32_at(20)],
            rot: [f32_at(24), f32_at(28), f32_at(32), f32_at(36)],
            sticks: [i16_at(40), i16_at(42), i16_at(44), i16_at(46)],
            flight_time_cs: u16_at(48),
            lap_time_cs: u16_at(50),
            cell_mv: u16_at(52),
            mah_used: u16_at(54),
            score: u32_at(56),
            throttle_pct: b[60],
            next_gate: b[61],
            combo_id: b[62],
            flags: b[63],
        })
    }
}

/// Compact 36-byte metadata header stored at the front of every `.szr` replay file.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ReplayHeader {
    pub version: u8,
    pub fps: u8,
    pub track_index: u8,
    pub quad_index: u8,
    pub battery_index: u8,
    pub game_mode: u8,
    pub flight_mode: u8,
    pub theme: u8,
    pub render_style: u8,
    pub camera_tilt_deg: u8,
    pub fov_deg: u8,
    pub flags: u8,
    pub timestamp_secs: u64,
    pub frame_count: u32,
    pub max_speed_kph: u16,
    pub final_score: u32,
    pub min_cell_mv: u16,
    pub total_mah: u16,
}

impl ReplayHeader {
    pub fn from_flight(cfg: &Config, quad: &QuadState, frame_count: u32, timestamp_secs: u64) -> Self {
        let mut flags = 0u8;
        if cfg.analog_filter { flags |= HDR_FLAG_ANALOG; }
        if quad.control_source == FlightControlSource::ImuSimplified { flags |= HDR_FLAG_IMU; }
        let so_bits = match cfg.stick_overlay {
            StickOverlay::Off => 0u8,
            StickOverlay::Dot => 1u8,
            StickOverlay::Trails => 2u8,
        };
        flags |= so_bits << HDR_FLAG_STICK_SHIFT;

        Self {
            version: 1,
            fps: DVR_FPS,
            track_index: cfg.track_index.min(TRACKS.len().saturating_sub(1)) as u8,
            quad_index: quad_to_u8(cfg.quad),
            battery_index: battery_to_u8(cfg.battery_pack),
            game_mode: if cfg.game_mode == GameMode::Race { 0 } else { 1 },
            flight_mode: flight_mode_to_u8(cfg.flight_mode),
            theme: theme_to_u8(cfg.theme),
            render_style: style_to_u8(cfg.render_style),
            camera_tilt_deg: cfg.camera_tilt_deg,
            fov_deg: cfg.fov_deg,
            flags,
            timestamp_secs,
            frame_count,
            max_speed_kph: quad.max_speed_kmh.max(0.0).min(u16::MAX as f32) as u16,
            final_score: quad.score,
            min_cell_mv: (quad.min_cell_voltage.max(0.0) * 1000.0).min(u16::MAX as f32) as u16,
            total_mah: quad.mah_used.max(0.0).min(u16::MAX as f32) as u16,
        }
    }

    pub fn track_idx(&self) -> usize {
        (self.track_index as usize).min(TRACKS.len().saturating_sub(1))
    }

    pub fn quad_class(&self) -> QuadClass {
        quad_from_u8(self.quad_index)
    }

    pub fn battery_pack(&self) -> BatteryPack {
        battery_from_u8(self.battery_index)
    }

    pub fn game_mode(&self) -> GameMode {
        if self.game_mode == 0 { GameMode::Race } else { GameMode::Freestyle }
    }

    pub fn flight_mode(&self) -> FlightMode {
        flight_mode_from_u8(self.flight_mode)
    }

    pub fn theme(&self) -> VisualTheme {
        theme_from_u8(self.theme)
    }

    pub fn render_style(&self) -> RenderStyle {
        style_from_u8(self.render_style)
    }

    pub fn stick_overlay(&self) -> StickOverlay {
        match (self.flags >> HDR_FLAG_STICK_SHIFT) & 0x3 {
            0 => StickOverlay::Off,
            1 => StickOverlay::Dot,
            _ => StickOverlay::Trails,
        }
    }

    pub fn analog_filter(&self) -> bool {
        (self.flags & HDR_FLAG_ANALOG) != 0
    }

    pub fn imu_mode(&self) -> bool {
        (self.flags & HDR_FLAG_IMU) != 0
    }

    pub fn duration_secs(&self) -> f32 {
        let fps = (self.fps.max(1)) as f32;
        self.frame_count as f32 / fps
    }

    pub fn duration_label(&self) -> String {
        let secs = self.duration_secs().round() as u32;
        format!("{:02}:{:02}", secs / 60, secs % 60)
    }

    fn write_to(&self, out: &mut [u8; HEADER_BYTES]) {
        out[0..4].copy_from_slice(MAGIC);
        out[4] = self.version;
        out[5] = self.fps;
        out[6] = self.track_index;
        out[7] = self.quad_index;
        out[8] = self.battery_index;
        out[9] = self.game_mode;
        out[10] = self.flight_mode;
        out[11] = self.theme;
        out[12] = self.render_style;
        out[13] = self.camera_tilt_deg;
        out[14] = self.fov_deg;
        out[15] = self.flags;
        out[16..24].copy_from_slice(&self.timestamp_secs.to_le_bytes());
        out[24..28].copy_from_slice(&self.frame_count.to_le_bytes());
        out[28..30].copy_from_slice(&self.max_speed_kph.to_le_bytes());
        out[30..34].copy_from_slice(&self.final_score.to_le_bytes());
        out[34..36].copy_from_slice(&self.min_cell_mv.to_le_bytes());
    }

    fn read_from(b: &[u8]) -> Option<Self> {
        if b.len() < HEADER_BYTES || &b[0..4] != MAGIC || b[4] != 1 {
            return None;
        }
        let ts = u64::from_le_bytes([b[16], b[17], b[18], b[19], b[20], b[21], b[22], b[23]]);
        let fc = u32::from_le_bytes([b[24], b[25], b[26], b[27]]);
        let spd = u16::from_le_bytes([b[28], b[29]]);
        let score = u32::from_le_bytes([b[30], b[31], b[32], b[33]]);
        let min_mv = u16::from_le_bytes([b[34], b[35]]);
        Some(Self {
            version: b[4],
            fps: b[5].max(1),
            track_index: b[6],
            quad_index: b[7],
            battery_index: b[8],
            game_mode: b[9],
            flight_mode: b[10],
            theme: b[11],
            render_style: b[12],
            camera_tilt_deg: b[13],
            fov_deg: b[14].clamp(70, 175),
            flags: b[15],
            timestamp_secs: ts,
            frame_count: fc,
            max_speed_kph: spd,
            final_score: score,
            min_cell_mv: min_mv,
            total_mah: 0,
        })
    }
}

/// Summary entry shown in the DVR Library list (fast header-only scan).
#[derive(Clone, Debug)]
pub struct ReplayEntry {
    pub path: Option<PathBuf>,
    pub is_live_buffer: bool,
    pub header: ReplayHeader,
}

impl ReplayEntry {
    pub fn list_label(&self) -> String {
        if self.is_live_buffer {
            format!("CURRENT {}", self.header.duration_label())
        } else {
            let t = TRACKS[self.header.track_idx()].name;
            let short_t: String = t.chars().take(8).collect();
            format!("{} {}", short_t, self.header.duration_label())
        }
    }
}

/// Fully loaded replay clip ready for 60 FPS playback or `.mp4` / `.avi` export.
#[derive(Clone, Debug)]
pub struct ReplayClip {
    pub header: ReplayHeader,
    pub frames: Vec<ReplayFrame>,
}

impl ReplayClip {
    /// Builds a `Config` clone configured for rendering this replay faithfully while respecting
    /// the pilot's current detail/theme overrides if desired.
    pub fn render_config(&self, base: &Config) -> Config {
        let mut c = base.clone();
        c.track_index = self.header.track_idx();
        c.quad = self.header.quad_class();
        c.battery_pack = self.header.battery_pack();
        c.game_mode = self.header.game_mode();
        c.flight_mode = self.header.flight_mode();
        c.theme = self.header.theme();
        c.render_style = self.header.render_style();
        c.camera_tilt_deg = self.header.camera_tilt_deg;
        c.fov_deg = self.header.fov_deg;
        c.analog_filter = self.header.analog_filter();
        c.stick_overlay = self.header.stick_overlay();
        c.debug_osd = false;
        c
    }

    /// Reconstructs exact `QuadState` + `StickInput` at frame `idx` for `Renderer::render_flight`.
    pub fn apply_frame(&self, idx: usize, quad: &mut QuadState) -> StickInput {
        let f = self.frames[idx.min(self.frames.len().saturating_sub(1))];
        quad.pos = Vec3::new(f.pos[0], f.pos[1], f.pos[2]);
        quad.vel = Vec3::new(f.vel[0], f.vel[1], f.vel[2]);
        quad.rot = Quat { x: f.rot[0], y: f.rot[1], z: f.rot[2], w: f.rot[3] }.normalized();
        quad.flight_time = f.flight_time_cs as f32 / 100.0;
        quad.lap_time = f.lap_time_cs as f32 / 100.0;
        quad.cell_voltage = f.cell_mv as f32 / 1000.0;
        quad.min_cell_voltage = (self.header.min_cell_mv as f32 / 1000.0).min(quad.cell_voltage);
        quad.max_speed_kmh = self.header.max_speed_kph as f32;
        quad.mah_used = f.mah_used as f32;
        quad.score = f.score;
        quad.throttle_pct = f.throttle_pct;
        let max_g = TRACKS[self.header.track_idx()].gates.len().saturating_sub(1);
        quad.next_gate = (f.next_gate as usize).min(max_g);
        quad.combo_text = decode_combo(f.combo_id);
        quad.combo_timer = if f.combo_id != 0 { 0.5 } else { 0.0 };
        quad.armed = (f.flags & FLAG_ARMED) != 0;
        quad.on_ground = (f.flags & FLAG_ON_GROUND) != 0;
        quad.inverted = (f.flags & FLAG_INVERTED) != 0;
        quad.turtle_active = (f.flags & FLAG_TURTLE_ACTIVE) != 0;
        quad.turtle_mode = (f.flags & FLAG_TURTLE_MODE) != 0;
        quad.hit_flash = if (f.flags & FLAG_HIT_FLASH) != 0 { 0.2 } else { 0.0 };
        quad.hit_edge_left = 0.0;
        quad.hit_edge_right = 0.0;
        quad.hit_edge_top = 0.0;
        quad.hit_edge_bottom = 0.0;
        quad.fall_peak_y = quad.pos.y;
        quad.has_flown = (f.flags & FLAG_HAS_FLOWN) != 0;
        quad.battery_empty = (f.flags & FLAG_BATTERY_EMPTY) != 0;
        quad.arm_blocked_throttle = false;
        quad.arm_aux_connected = false;
        quad.turtle_aux_connected = false;
        quad.control_source = if self.header.imu_mode() {
            FlightControlSource::ImuSimplified
        } else {
            FlightControlSource::Controller
        };
        f.sticks_input()
    }

    pub fn save_to_file(&self, path: &Path) -> Result<(), String> {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent).map_err(|e| format!("mkdir {}: {e}", parent.display()))?;
        }
        let mut hdr = self.header;
        hdr.frame_count = self.frames.len() as u32;
        let tmp = path.with_extension("szr.tmp");
        let mut buf = Vec::with_capacity(HEADER_BYTES + self.frames.len() * FRAME_BYTES);
        let mut hbytes = [0u8; HEADER_BYTES];
        hdr.write_to(&mut hbytes);
        buf.extend_from_slice(&hbytes);
        let mut fbytes = [0u8; FRAME_BYTES];
        for f in &self.frames {
            f.write_to(&mut fbytes);
            buf.extend_from_slice(&fbytes);
        }
        let mut file = fs::File::create(&tmp).map_err(|e| format!("create {}: {e}", tmp.display()))?;
        file.write_all(&buf).map_err(|e| format!("write {}: {e}", tmp.display()))?;
        drop(file);
        fs::rename(&tmp, path).map_err(|e| format!("rename {}: {e}", path.display()))?;
        Ok(())
    }

    pub fn load_from_file(path: &Path) -> Result<Self, String> {
        let data = fs::read(path).map_err(|e| format!("read {}: {e}", path.display()))?;
        let mut header = ReplayHeader::read_from(&data)
            .ok_or_else(|| format!("invalid .szr header in {}", path.display()))?;
        let avail = (data.len().saturating_sub(HEADER_BYTES)) / FRAME_BYTES;
        let count = (header.frame_count as usize).min(avail);
        if count == 0 {
            return Err("empty replay clip".into());
        }
        let mut frames = Vec::with_capacity(count);
        for i in 0..count {
            let off = HEADER_BYTES + i * FRAME_BYTES;
            if let Some(f) = ReplayFrame::read_from(&data[off..off + FRAME_BYTES]) {
                frames.push(f);
            }
        }
        header.frame_count = frames.len() as u32;
        if let Some(last) = frames.last() {
            header.total_mah = last.mah_used;
        }
        Ok(Self { header, frames })
    }
}

/// Zero-allocation background ring-buffer flight recorder.
pub struct DvrRecorder {
    ring: Vec<ReplayFrame>,
    write_pos: usize,
    len: usize,
    active: bool,
    saved_this_flight: bool,
    was_armed: bool,
    header_snapshot: Option<ReplayHeader>,
    replay_dir: PathBuf,
}

impl DvrRecorder {
    pub fn new() -> Self {
        Self::with_dir(default_replay_dir())
    }

    pub fn with_dir(replay_dir: PathBuf) -> Self {
        Self {
            ring: vec![ReplayFrame::default(); MAX_REPLAY_FRAMES],
            write_pos: 0,
            len: 0,
            active: false,
            saved_this_flight: false,
            was_armed: false,
            header_snapshot: None,
            replay_dir,
        }
    }

    /// True when the background recorder is actively capturing frames in this flight.
    pub fn is_recording(&self) -> bool {
        self.active && self.len > 0
    }

    #[cfg(test)]
    pub fn recorded_frames(&self) -> usize {
        self.len
    }

    /// Clears the live buffer when starting a fresh flight/run (zero allocations).
    pub fn reset_flight(&mut self) {
        self.write_pos = 0;
        self.len = 0;
        self.active = false;
        self.saved_this_flight = false;
        self.was_armed = false;
        self.header_snapshot = None;
    }

    /// Captures one 60 Hz snapshot with zero heap allocations and zero disk I/O.
    /// Returns `true` if a flight just ended (disarmed/battery empty after flying) and was auto-saved.
    pub fn record_frame(&mut self, quad: &QuadState, cfg: &Config, sticks: StickInput) -> bool {
        if !cfg.auto_dvr {
            self.active = false;
            return false;
        }

        // Start recording as soon as the quad is armed and moving/lifting off
        let flying_now = quad.armed && (quad.has_flown || !quad.on_ground || quad.motor_thr > 0.05);
        if flying_now {
            if !self.active {
                // Starting a brand-new armed flight after a previous saved flight -> reset ring
                if self.saved_this_flight {
                    self.write_pos = 0;
                    self.len = 0;
                    self.saved_this_flight = false;
                }
                self.active = true;
            }
            self.ring[self.write_pos] = ReplayFrame::from_state(quad, sticks);
            self.write_pos = (self.write_pos + 1) % MAX_REPLAY_FRAMES;
            if self.len < MAX_REPLAY_FRAMES {
                self.len += 1;
            }
            self.header_snapshot = Some(ReplayHeader::from_flight(
                cfg,
                quad,
                self.len as u32,
                unix_now(),
            ));
            self.was_armed = true;
            false
        } else if self.active && (self.was_armed && (!quad.armed || quad.battery_empty)) {
            // Capture final touchdown / disarm frame and auto-save on a detached thread
            self.ring[self.write_pos] = ReplayFrame::from_state(quad, sticks);
            self.write_pos = (self.write_pos + 1) % MAX_REPLAY_FRAMES;
            if self.len < MAX_REPLAY_FRAMES {
                self.len += 1;
            }
            self.header_snapshot = Some(ReplayHeader::from_flight(
                cfg,
                quad,
                self.len as u32,
                unix_now(),
            ));
            self.active = false;
            self.was_armed = false;
            self.autosave_async()
        } else {
            self.was_armed = quad.armed;
            false
        }
    }

    /// Materializes the current in-memory ring buffer into an ordered `ReplayClip`.
    pub fn snapshot_live_clip(&self) -> Option<ReplayClip> {
        if self.len == 0 {
            return None;
        }
        let mut header = self.header_snapshot?;
        header.frame_count = self.len as u32;
        let mut frames = Vec::with_capacity(self.len);
        let start = if self.len == MAX_REPLAY_FRAMES {
            self.write_pos
        } else {
            0
        };
        for i in 0..self.len {
            frames.push(self.ring[(start + i) % MAX_REPLAY_FRAMES]);
        }
        if let Some(last) = frames.last() {
            header.total_mah = last.mah_used;
        }
        Some(ReplayClip { header, frames })
    }

    /// Saves the current flight in the background if it meets `MIN_AUTOSAVE_FRAMES` and hasn't been saved yet.
    pub fn autosave_async(&mut self) -> bool {
        if self.saved_this_flight || self.len < MIN_AUTOSAVE_FRAMES {
            return false;
        }
        let Some(clip) = self.snapshot_live_clip() else {
            return false;
        };
        self.saved_this_flight = true;
        let dir = self.replay_dir.clone();
        let _ = std::thread::Builder::new()
            .name("sz-dvr-save".into())
            .spawn(move || {
                let _ = save_and_prune(&clip, &dir);
            });
        true
    }

    /// Synchronous auto-save used on clean exit / restart / Main Menu return so files are immediately visible.
    pub fn flush_if_needed(&mut self) -> Option<PathBuf> {
        if self.saved_this_flight || self.len < MIN_AUTOSAVE_FRAMES {
            return None;
        }
        let clip = self.snapshot_live_clip()?;
        self.saved_this_flight = true;
        save_and_prune(&clip, &self.replay_dir).ok()
    }

    /// Lists saved `.szr` replays (newest first), optionally prepending the active unsaved flight.
    pub fn list_entries(&self, include_live_if_unsaved: bool) -> Vec<ReplayEntry> {
        let mut out = Vec::new();
        if include_live_if_unsaved && !self.saved_this_flight && self.len >= 30 {
            if let Some(mut hdr) = self.header_snapshot {
                hdr.frame_count = self.len as u32;
                out.push(ReplayEntry {
                    path: None,
                    is_live_buffer: true,
                    header: hdr,
                });
            }
        }
        let mut saved = scan_replay_dir(&self.replay_dir);
        saved.sort_by_key(|a| std::cmp::Reverse(a.header.timestamp_secs));
        out.extend(saved);
        out
    }

    pub fn load_entry(&self, entry: &ReplayEntry) -> Result<ReplayClip, String> {
        if entry.is_live_buffer {
            self.snapshot_live_clip().ok_or_else(|| "no live replay frames".into())
        } else if let Some(ref p) = entry.path {
            ReplayClip::load_from_file(p)
        } else {
            Err("missing replay path".into())
        }
    }

    pub fn delete_entry(&mut self, entry: &ReplayEntry) -> bool {
        if entry.is_live_buffer {
            self.reset_flight();
            true
        } else if let Some(ref p) = entry.path {
            fs::remove_file(p).is_ok()
        } else {
            false
        }
    }
}

pub fn default_replay_dir() -> PathBuf {
    let home = std::env::var("HOME").unwrap_or_else(|_| "/tmp".to_string());
    PathBuf::from(home).join(".config").join("stickzero").join("replays")
}

pub fn default_export_dir() -> PathBuf {
    let home = std::env::var("HOME").unwrap_or_else(|_| "/tmp".to_string());
    PathBuf::from(home).join("StickZero-DVR")
}

fn save_and_prune(clip: &ReplayClip, dir: &Path) -> Result<PathBuf, String> {
    let slug = track_slug(clip.header.track_idx());
    let name = format!("flight_{}_{}.szr", clip.header.timestamp_secs, slug);
    let path = dir.join(name);
    clip.save_to_file(&path)?;
    prune_old_replays(dir, MAX_SAVED_REPLAYS);
    Ok(path)
}

fn scan_replay_dir(dir: &Path) -> Vec<ReplayEntry> {
    let mut entries = Vec::new();
    let Ok(rd) = fs::read_dir(dir) else {
        return entries;
    };
    for e in rd.flatten() {
        let p = e.path();
        if p.extension().and_then(|s| s.to_str()) != Some("szr") {
            continue;
        }
        // Header-only read (36 bytes) keeps library scan instant on microSD
        let Ok(mut f) = fs::File::open(&p) else { continue };
        let mut buf = [0u8; HEADER_BYTES];
        use std::io::Read;
        if f.read_exact(&mut buf).is_ok() {
            if let Some(hdr) = ReplayHeader::read_from(&buf) {
                if hdr.frame_count > 0 {
                    entries.push(ReplayEntry {
                        path: Some(p),
                        is_live_buffer: false,
                        header: hdr,
                    });
                }
            }
        }
    }
    entries
}

fn prune_old_replays(dir: &Path, max_keep: usize) {
    let mut entries = scan_replay_dir(dir);
    if entries.len() <= max_keep {
        return;
    }
    entries.sort_by_key(|a| std::cmp::Reverse(a.header.timestamp_secs));
    for old in entries.into_iter().skip(max_keep) {
        if let Some(p) = old.path {
            let _ = fs::remove_file(p);
        }
    }
}

pub fn track_slug(track_idx: usize) -> &'static str {
    match track_idx {
        0 => "meadow",
        1 => "figure8",
        2 => "divetower",
        3 => "bando",
        4 => "whooppvc",
        5 => "playground",
        6 => "trippyspin",
        _ => "track",
    }
}

fn unix_now() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0)
}

fn encode_combo(s: &str) -> u8 {
    match s {
        "ACRO" => 1,
        "HORIZON" => 2,
        "ANGLE" => 3,
        "TURTLE ARMED" => 4,
        "TURTLE OFF" => 5,
        "CRASH FLIP" => 6,
        "NEW BEST LAP! +500" => 7,
        "LAP COMPLETE +500" => 8,
        "GATE +100" => 9,
        "DIVE GATE +200" => 10,
        "POWER FLIP +250" => 11,
        "BARREL ROLL +200" => 12,
        "INVERTED +150" => 13,
        "IMU ZEROED" => 14,
        _ => 0,
    }
}

fn decode_combo(id: u8) -> &'static str {
    match id {
        1 => "ACRO",
        2 => "HORIZON",
        3 => "ANGLE",
        4 => "TURTLE ARMED",
        5 => "TURTLE OFF",
        6 => "CRASH FLIP",
        7 => "NEW BEST LAP! +500",
        8 => "LAP COMPLETE +500",
        9 => "GATE +100",
        10 => "DIVE GATE +200",
        11 => "POWER FLIP +250",
        12 => "BARREL ROLL +200",
        13 => "INVERTED +150",
        14 => "IMU ZEROED",
        _ => "",
    }
}

fn quad_to_u8(q: QuadClass) -> u8 {
    match q {
        QuadClass::Air75II => 0,
        QuadClass::Meteor75ProII => 1,
        QuadClass::Whoop65 => 2,
        QuadClass::Toothpick3 => 3,
        QuadClass::Freestyle5 => 4,
        QuadClass::Racer5 => 5,
        QuadClass::Mobula7FreestyleHD => 6,
        QuadClass::Mobula6FreestyleHD => 7,
    }
}

fn quad_from_u8(v: u8) -> QuadClass {
    match v {
        0 => QuadClass::Air75II,
        1 => QuadClass::Meteor75ProII,
        2 => QuadClass::Whoop65,
        3 => QuadClass::Toothpick3,
        4 => QuadClass::Freestyle5,
        5 => QuadClass::Racer5,
        6 => QuadClass::Mobula7FreestyleHD,
        7 => QuadClass::Mobula6FreestyleHD,
        _ => QuadClass::Air75II,
    }
}

fn battery_to_u8(b: BatteryPack) -> u8 {
    match b {
        BatteryPack::LavaII580 => 0,
        BatteryPack::LavaII680 => 1,
        BatteryPack::Stock => 2,
        BatteryPack::Off => 3,
        BatteryPack::LavaII480 => 4,
        BatteryPack::WeBleed300 => 5,
        BatteryPack::WeBleed450 => 6,
        BatteryPack::Tattu300 => 7,
        BatteryPack::Tattu450 => 8,
        BatteryPack::Gnb340 => 9,
        BatteryPack::Gnb530 => 10,
    }
}

fn battery_from_u8(v: u8) -> BatteryPack {
    match v {
        0 => BatteryPack::LavaII580,
        1 => BatteryPack::LavaII680,
        2 => BatteryPack::Stock,
        4 => BatteryPack::LavaII480,
        5 => BatteryPack::WeBleed300,
        6 => BatteryPack::WeBleed450,
        7 => BatteryPack::Tattu300,
        8 => BatteryPack::Tattu450,
        9 => BatteryPack::Gnb340,
        10 => BatteryPack::Gnb530,
        _ => BatteryPack::Off,
    }
}

fn flight_mode_to_u8(m: FlightMode) -> u8 {
    match m {
        FlightMode::Acro => 0,
        FlightMode::Horizon => 1,
        FlightMode::Angle => 2,
    }
}

fn flight_mode_from_u8(v: u8) -> FlightMode {
    match v {
        1 => FlightMode::Horizon,
        2 => FlightMode::Angle,
        _ => FlightMode::Acro,
    }
}

fn theme_to_u8(t: VisualTheme) -> u8 {
    match t {
        VisualTheme::Summer => 0,
        VisualTheme::Evening => 1,
        VisualTheme::Night => 2,
        VisualTheme::Wireframe => 3,
    }
}

fn theme_from_u8(v: u8) -> VisualTheme {
    match v {
        1 => VisualTheme::Evening,
        2 => VisualTheme::Night,
        3 => VisualTheme::Wireframe,
        _ => VisualTheme::Summer,
    }
}

fn style_to_u8(s: RenderStyle) -> u8 {
    match s {
        RenderStyle::Classic => 0,
        RenderStyle::CelShaded => 1,
        RenderStyle::ComicInk => 2,
    }
}

fn style_from_u8(v: u8) -> RenderStyle {
    match v {
        0 => RenderStyle::Classic,
        2 => RenderStyle::ComicInk,
        _ => RenderStyle::CelShaded,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmp_dir(tag: &str) -> PathBuf {
        let p = std::env::temp_dir().join(format!(
            "sz_dvr_{}_{}_{:?}",
            tag,
            std::process::id(),
            std::thread::current().id()
        ));
        let _ = fs::remove_dir_all(&p);
        fs::create_dir_all(&p).unwrap();
        p
    }

    #[test]
    fn test_replay_record_save_load_and_reconstruct() {
        let dir = tmp_dir("roundtrip");
        let mut rec = DvrRecorder::with_dir(dir.clone());
        let mut cfg = Config::default();
        cfg.track_index = 2;
        cfg.quad = QuadClass::Air75II;
        cfg.battery_pack = BatteryPack::LavaII680;
        cfg.theme = VisualTheme::Evening;
        cfg.render_style = RenderStyle::ComicInk;
        cfg.fov_deg = 160;
        cfg.analog_filter = true;

        let mut quad = QuadState::spawn(&TRACKS[2], &cfg);
        quad.armed = true;
        quad.has_flown = true;
        quad.on_ground = false;

        for i in 0..150 {
            quad.pos = Vec3::new(i as f32 * 0.1, 3.0 + (i as f32 * 0.05).sin(), i as f32 * 0.25);
            quad.vel = Vec3::new(1.5, 0.2, 8.5);
            quad.rot = Quat::from_axis_angle(Vec3::UP, i as f32 * 0.02);
            quad.flight_time = i as f32 / 60.0;
            quad.cell_voltage = 4.10 - (i as f32) * 0.001;
            quad.mah_used = i as f32 * 0.5;
            quad.throttle_pct = 55;
            quad.score = if i >= 80 { 250 } else { 0 };
            quad.combo_text = if i == 80 { "POWER FLIP +250" } else { "" };
            quad.combo_timer = if i == 80 { 1.0 } else { 0.0 };
            let st = StickInput { throttle: 0.55, yaw: -0.2, pitch: 0.4, roll: 0.15 };
            rec.record_frame(&quad, &cfg, st);
        }

        assert_eq!(rec.recorded_frames(), 150);
        let saved_path = rec.flush_if_needed().expect("flight >= 2s should save");
        assert!(saved_path.exists());

        let loaded = ReplayClip::load_from_file(&saved_path).expect("reload .szr");
        assert_eq!(loaded.frames.len(), 150);
        assert_eq!(loaded.header.track_idx(), 2);
        assert_eq!(loaded.header.quad_class(), QuadClass::Air75II);
        assert_eq!(loaded.header.battery_pack(), BatteryPack::LavaII680);
        assert_eq!(loaded.header.theme(), VisualTheme::Evening);
        assert_eq!(loaded.header.render_style(), RenderStyle::ComicInk);
        assert_eq!(loaded.header.fov_deg, 160);
        assert!(loaded.header.analog_filter());

        let mut restored = QuadState::spawn(&TRACKS[2], &cfg);
        let st80 = loaded.apply_frame(80, &mut restored);
        assert!((restored.pos.x - 8.0).abs() < 1e-3);
        assert_eq!(restored.score, 250);
        assert_eq!(restored.combo_text, "POWER FLIP +250");
        assert!((st80.throttle - 0.55).abs() < 0.002);
        assert!((st80.pitch - 0.40).abs() < 0.002);

        let entries = rec.list_entries(false);
        assert_eq!(entries.len(), 1);
        assert_eq!(entries[0].header.frame_count, 150);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_prune_keeps_newest_replays() {
        let dir = tmp_dir("prune");
        let cfg = Config::default();
        let quad = QuadState::spawn(&TRACKS[0], &cfg);
        for ts in 1000u64..1006u64 {
            let hdr = ReplayHeader::from_flight(&cfg, &quad, 10, ts);
            let clip = ReplayClip {
                header: hdr,
                frames: vec![ReplayFrame::default(); 10],
            };
            let p = dir.join(format!("flight_{ts}_meadow.szr"));
            clip.save_to_file(&p).unwrap();
        }
        prune_old_replays(&dir, 3);
        let entries = scan_replay_dir(&dir);
        assert_eq!(entries.len(), 3);
        let mut ts_list: Vec<u64> = entries.iter().map(|e| e.header.timestamp_secs).collect();
        ts_list.sort();
        assert_eq!(ts_list, vec![1003, 1004, 1005]);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_dvr_header_mobula7_and_lava480_roundtrip() {
        let mut cfg = Config::default();
        cfg.set_quad(QuadClass::Mobula7FreestyleHD);
        cfg.set_battery_pack(BatteryPack::LavaII480);
        let quad = QuadState::spawn(&TRACKS[0], &cfg);
        let hdr = ReplayHeader::from_flight(&cfg, &quad, 120, 4242);
        let mut bytes = [0u8; HEADER_BYTES];
        hdr.write_to(&mut bytes);
        let parsed = ReplayHeader::read_from(&bytes).expect("parse header");
        assert_eq!(parsed.quad_class(), QuadClass::Mobula7FreestyleHD);
        assert_eq!(parsed.battery_pack(), BatteryPack::LavaII480);
        let rcfg = ReplayClip { header: parsed, frames: Vec::new() }.render_config(&Config::default());
        assert!(rcfg.quad.is_hdzero());
        assert_eq!(rcfg.battery_pack, BatteryPack::LavaII480);
    }

    #[test]
    fn test_dvr_header_mobula6_hd_roundtrip() {
        let mut cfg = Config::default();
        cfg.set_quad(QuadClass::Mobula6FreestyleHD);
        let quad = QuadState::spawn(&TRACKS[0], &cfg);
        let hdr = ReplayHeader::from_flight(&cfg, &quad, 90, 5252);
        let mut bytes = [0u8; HEADER_BYTES];
        hdr.write_to(&mut bytes);
        let parsed = ReplayHeader::read_from(&bytes).expect("parse header");
        assert_eq!(parsed.quad_class(), QuadClass::Mobula6FreestyleHD);
        assert_eq!(parsed.battery_pack(), BatteryPack::Stock);
        let rcfg = ReplayClip { header: parsed, frames: Vec::new() }.render_config(&Config::default());
        assert!(rcfg.quad.is_hdzero());
        assert!(rcfg.quad.is_ducted());
    }

    #[test]
    fn test_dvr_header_all_battery_packs_roundtrip_and_legacy_ids() {
        let legacy = [
            (0u8, BatteryPack::LavaII580),
            (1u8, BatteryPack::LavaII680),
            (2u8, BatteryPack::Stock),
            (3u8, BatteryPack::Off),
            (4u8, BatteryPack::LavaII480),
        ];
        for (id, pack) in legacy {
            assert_eq!(battery_from_u8(id), pack);
            assert_eq!(battery_to_u8(pack), id);
        }

        let mut cfg = Config::default();
        cfg.set_quad(QuadClass::Air75II);
        let quad = QuadState::spawn(&TRACKS[0], &cfg);
        for &pack in &BatteryPack::ALL {
            cfg.set_battery_pack(pack);
            let hdr = ReplayHeader::from_flight(&cfg, &quad, 60, 7777);
            let mut bytes = [0u8; HEADER_BYTES];
            hdr.write_to(&mut bytes);
            let parsed = ReplayHeader::read_from(&bytes).expect("parse header");
            assert_eq!(parsed.battery_pack(), pack, "DVR header roundtrip for {pack:?}");
        }
    }
}
