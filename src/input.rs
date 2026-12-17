//! Zero-dependency Linux evdev input manager for:
//! - USB-C Host RC radios (EdgeTX/OpenTX, RadioMaster Pocket, ELRS USB Joystick)
//! - Bluetooth controllers (Xbox, PlayStation, Switch Pro, 8BitDo, ELRS BLE Joystick)
//! - CardputerZero built-in TCA8418 keyboard (`/dev/input/by-path/platform-3f804000.i2c-event`)
//!
//! Features:
//! - Scored evdev controller discovery (skips touchpads, IMUs, and non-gamepad nodes)
//! - Interactive 4-step "Detect Sticks" calibration wizard (`C`)
//! - Interactive 3-step "Bind AUX Switches/Buttons" wizard (`B`) for Arm/Disarm, Flight Mode, and Turtle Mode
//!   supporting BOTH EV_ABS switch channels (EdgeTX CH5-CH8) AND EV_KEY buttons!
//! - Fn-free menu navigation (F/X/Z/C, Arrows, Right-Stick)
//! - CardputerZero short-Esc / long-Esc exit semantics

use crate::config::{AuxBinding, Config, FlightMode, StickMode, ThrottleMode};
use crate::hidraw::{probe_hidraw_sidecar, HidrawSidecar};
use crate::imu::ImuSensor;
use crate::linux_sys::*;
use crate::math::clampf;
use crate::physics::StickInput;
use std::ffi::CString;
use std::fs;
use std::path::Path;
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

#[derive(Copy, Clone, Debug, Default)]
pub struct AxisCal {
    pub present: bool,
    pub min: i32,
    pub max: i32,
    pub value: i32,
}

impl AxisCal {
    /// Returns normalized value in -1.0 ..= +1.0 with smooth linear rescaling outside `deadzone`.
    /// Eliminates the hard jump and sluggish center lag caused by unscaled deadbands.
    #[inline]
    pub fn norm_with_deadzone(&self, deadzone: f32) -> f32 {
        if !self.present || self.max <= self.min {
            return 0.0;
        }
        let span = (self.max - self.min) as f32;
        let v = clampf(((self.value - self.min) as f32 / span) * 2.0 - 1.0, -1.0, 1.0);
        let dz = clampf(deadzone, 0.0, 0.25);
        if dz <= 0.0 {
            return v;
        }
        let av = v.abs();
        if av <= dz {
            0.0
        } else {
            ((av - dz) / (1.0 - dz)).copysign(v)
        }
    }

    /// Raw normalized value without deadzone (used for calibration, throttle, & switch detection).
    #[inline]
    pub fn raw_norm(&self) -> f32 {
        if !self.present || self.max <= self.min {
            return 0.0;
        }
        let span = (self.max - self.min) as f32;
        clampf(((self.value - self.min) as f32 / span) * 2.0 - 1.0, -1.0, 1.0)
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ControllerKind {
    #[allow(dead_code)]
    None,
    RcRadio, // EdgeTX / OpenTX / ExpressLRS
    Gamepad, // Xbox / PS / Switch / 8BitDo / Generic
}

/// Active flight control source driving the quadcopter and OSD stick layout.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FlightControlSource {
    /// Physical USB-C or Bluetooth RC radio / gamepad.
    Controller,
    /// CardputerZero onboard BMI270 IMU simplified flight (no controller connected).
    ImuSimplified,
    /// Neither controller nor IMU detected (e.g. CardputerZero Lite without controller).
    None,
}

const MAX_KEY_CODE: usize = 768; // Covers keyboard, BTN_JOYSTICK (0x120..), BTN_GAMEPAD (0x130..), BTN_TRIGGER_HAPPY (0x2c0..)
const KEY_Q: u16 = 16;

#[inline]
fn set_key_bit(keys_down: &mut [u64; MAX_KEY_CODE / 64], code: u16, down: bool) {
    let idx = code as usize;
    if idx < MAX_KEY_CODE {
        if down {
            keys_down[idx / 64] |= 1u64 << (idx % 64);
        } else {
            keys_down[idx / 64] &= !(1u64 << (idx % 64));
        }
    }
}

#[inline]
fn unpack_key_bitmap(key_bits: &[u8; MAX_KEY_CODE / 8], keys_down: &mut [u64; MAX_KEY_CODE / 64]) {
    for word in 0..(MAX_KEY_CODE / 64) {
        let base = word * 8;
        keys_down[word] = u64::from_le_bytes([
            key_bits[base],
            key_bits[base + 1],
            key_bits[base + 2],
            key_bits[base + 3],
            key_bits[base + 4],
            key_bits[base + 5],
            key_bits[base + 6],
            key_bits[base + 7],
        ]);
    }
}

/// Resynchronize all evdev axis values and button states directly from the kernel via
/// `EVIOCGABS` and `EVIOCGKEY` (called on initial open and after any `SYN_DROPPED`).
/// Skips axes sourced from a `/dev/hidraw*` sidecar (`hidraw_axis_mask`) so recovered
/// channels like ELRS BLE CH8 (`ABS_RUDDER` / `A7+`) are never overwritten with zeros.
fn resync_device_state(
    fd: i32,
    axes: &mut [AxisCal; ABS_MAX + 1],
    keys_down: &mut [u64; MAX_KEY_CODE / 64],
    hidraw_axis_mask: u64,
) {
    for code in 0..=ABS_MAX {
        if (hidraw_axis_mask & (1u64 << code)) != 0 {
            continue;
        }
        if axes[code].present {
            let mut info = InputAbsInfo::default();
            if unsafe { ioctl(fd, eviocgabs(code as u32), &mut info) } >= 0
                && info.maximum > info.minimum
            {
                axes[code].value = info.value;
                axes[code].min = info.minimum;
                axes[code].max = info.maximum;
            }
        }
    }
    let mut key_bits = [0u8; MAX_KEY_CODE / 8];
    if unsafe { ioctl(fd, eviocgkey(key_bits.len()), key_bits.as_mut_ptr()) } >= 0 {
        unpack_key_bitmap(&key_bits, keys_down);
    }
}

/// Zero out Linux `evdev` per-axis `fuzz` and `flat` hysteresis filters via `EVIOCSABS`.
/// Linux `hid-input` defaults `fuzz = (max - min) >> 8`, which applies an exponential moving
/// average (`input_defuzz_abs_event`) that adds perceptible stick sluggishness whenever raw
/// `/dev/hidraw*` direct decoding isn't active. Requires `O_RDWR` access on `/dev/input/event*`.
fn clear_evdev_fuzz(fd: i32, axes: &[AxisCal; ABS_MAX + 1]) -> bool {
    let mut touched = 0usize;
    let mut all_ok = true;
    for code in 0..=ABS_MAX {
        if !axes[code].present || is_hat_axis(code) {
            continue;
        }
        let mut info = InputAbsInfo::default();
        if unsafe { ioctl(fd, eviocgabs(code as u32), &mut info) } < 0 {
            continue;
        }
        touched += 1;
        if info.fuzz != 0 || info.flat != 0 {
            info.fuzz = 0;
            info.flat = 0;
            if unsafe { ioctl(fd, eviocsabs(code as u32), &info) } < 0 {
                all_ok = false;
            }
        }
    }
    touched > 0 && all_ok
}

/// Returns true when the HID device backing `/dev/input/eventN` uses the standard `hid-generic`
/// driver (meaning its HID Report Descriptor usages map 1-to-1 with Linux `evdev` axes, unlike
/// custom console drivers such as `hid-playstation` or `hid-nintendo`).
fn is_hid_generic_event(event_path: &str) -> bool {
    let Some(event_name) = Path::new(event_path).file_name().and_then(|s| s.to_str()) else {
        return false;
    };
    let drv_link = format!("/sys/class/input/{event_name}/device/device/driver");
    fs::read_link(&drv_link)
        .ok()
        .and_then(|p| p.file_name().and_then(|n| n.to_str()).map(|s| s == "hid-generic"))
        .unwrap_or(false)
}

/// Best-effort one-shot Bluetooth low-latency tuner run off the flight thread when a BT controller
/// connects:
/// 1. Stops lingering BlueZ discovery scans (`bluetoothctl scan off`) that stall CYW4343x 2.4 GHz.
/// 2. Best-effort tightens kernel `hci0` debugfs default LE interval to 7.50 ms (`min=6`, `max=6`,
///    `latency=0`) when writable.
/// 3. Best-effort issues `hcitool lecup --handle <H> --min 6 --max 6 --latency 0 --timeout 600` on
///    any active LE connection handle reported by `hcitool con` so an already-connected BLE radio
///    drops to 7.50 ms immediately without needing a Bluetooth restart.
fn tune_bt_link_async() {
    let _ = thread::Builder::new()
        .name("bt-link-tune".to_string())
        .spawn(|| {
            let _ = Command::new("bluetoothctl")
                .args(["scan", "off"])
                .stdin(Stdio::null())
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .status();

            // Write min before max so kernel hci_debugfs range validation (min <= max) succeeds
            let _ = fs::write("/sys/kernel/debug/bluetooth/hci0/conn_min_interval", "6\n");
            let _ = fs::write("/sys/kernel/debug/bluetooth/hci0/conn_max_interval", "6\n");
            let _ = fs::write("/sys/kernel/debug/bluetooth/hci0/conn_latency", "0\n");

            if let Ok(out) = Command::new("hcitool")
                .arg("con")
                .stdin(Stdio::null())
                .stderr(Stdio::null())
                .output()
            {
                let text = String::from_utf8_lossy(&out.stdout);
                for line in text.lines() {
                    if !line.contains("LE") {
                        continue;
                    }
                    let mut parts = line.split_whitespace();
                    while let Some(tok) = parts.next() {
                        if tok == "handle" {
                            if let Some(h) = parts.next() {
                                if h.chars().all(|c| c.is_ascii_digit()) {
                                    let _ = Command::new("hcitool")
                                        .args([
                                            "lecup", "--handle", h, "--min", "6", "--max", "6",
                                            "--latency", "0", "--timeout", "600",
                                        ])
                                        .stdin(Stdio::null())
                                        .stdout(Stdio::null())
                                        .stderr(Stdio::null())
                                        .status();
                                }
                            }
                            break;
                        }
                    }
                }
            }
        });
}

/// Live Bluetooth/HID link health telemetry computed lock-free on the background reader thread.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct BtLinkStats {
    /// Measured incoming HID report rate (Hz) over the last 1-second window.
    pub pkt_hz: u16,
    /// Peak active inter-packet gap (ms) during the last window (idle gaps >= 500ms ignored).
    pub max_gap_ms: u16,
    /// Peak number of reports drained in a single poll() wakeup (1-2 normal; >=3 indicates BLE bursts).
    pub max_burst: u8,
    /// True when primary stick axes decode directly from zero-fuzz `/dev/hidraw*`.
    pub hidraw_direct: bool,
    /// True when Linux `evdev` per-axis `fuzz`/`flat` filters are verified zero (`EVIOCSABS`).
    pub evdev_fuzz_cleared: bool,
    /// True when running via `/dev/input/js*` joydev fallback.
    pub is_joydev: bool,
}

impl BtLinkStats {
    /// Short active input backend tag for Controller Raw Diagnostics (`RAW` / `EV0` / `EVD` / `JS`).
    #[inline]
    pub fn backend_tag(&self) -> &'static str {
        if self.hidraw_direct {
            "RAW"
        } else if self.is_joydev {
            "JS"
        } else if self.evdev_fuzz_cleared {
            "EV0"
        } else {
            "EVD"
        }
    }

    /// True when the transmitter is sending faster than a 7.5-8.75ms BLE link can sustainably drain
    /// (e.g. ExpressLRS left at 150/250/333/500Hz instead of 50Hz or 100Hz Full).
    #[inline]
    pub fn is_rate_too_high(&self) -> bool {
        self.pkt_hz > 130
    }

    /// True when BLE packets are stalling and arriving in queued catch-up bursts.
    #[inline]
    pub fn is_bursty_lag(&self) -> bool {
        self.max_gap_ms >= 35 && self.max_burst >= 3
    }
}

struct BtLinkTracker {
    window_start: Instant,
    last_pkt: Option<Instant>,
    win_pkts: u32,
    win_max_gap_ms: u16,
    win_max_burst: u8,
    pub published: BtLinkStats,
}

impl BtLinkTracker {
    fn new(hidraw_direct: bool, evdev_fuzz_cleared: bool, is_joydev: bool) -> Self {
        Self {
            window_start: Instant::now(),
            last_pkt: None,
            win_pkts: 0,
            win_max_gap_ms: 0,
            win_max_burst: 0,
            published: BtLinkStats {
                hidraw_direct,
                evdev_fuzz_cleared,
                is_joydev,
                ..BtLinkStats::default()
            },
        }
    }

    fn record(&mut self, now: Instant, wakeup_pkts: u32) -> bool {
        if wakeup_pkts > 0 {
            if let Some(prev) = self.last_pkt {
                let gap_ms = now.saturating_duration_since(prev).as_millis();
                if gap_ms < 500 {
                    self.win_max_gap_ms = self.win_max_gap_ms.max(gap_ms as u16);
                }
            }
            self.last_pkt = Some(now);
            self.win_pkts = self.win_pkts.saturating_add(wakeup_pkts);
            self.win_max_burst = self.win_max_burst.max(wakeup_pkts.min(255) as u8);
        }

        let elapsed = now.saturating_duration_since(self.window_start);
        if elapsed >= Duration::from_secs(1) {
            let ms = elapsed.as_millis().max(1) as u64;
            self.published.pkt_hz = ((self.win_pkts as u64) * 1000 / ms).min(u16::MAX as u64) as u16;
            self.published.max_gap_ms = self.win_max_gap_ms;
            self.published.max_burst = self.win_max_burst;
            self.window_start = now;
            self.win_pkts = 0;
            self.win_max_gap_ms = 0;
            self.win_max_burst = 0;
            return true;
        }

        if self.published.pkt_hz == 0 && self.win_pkts >= 10 && elapsed >= Duration::from_millis(250) {
            let ms = elapsed.as_millis().max(1) as u64;
            self.published.pkt_hz = ((self.win_pkts as u64) * 1000 / ms).min(u16::MAX as u64) as u16;
            self.published.max_gap_ms = self.win_max_gap_ms;
            self.published.max_burst = self.win_max_burst;
            return true;
        }

        false
    }
}

struct GamepadLiveState {
    axes: [AxisCal; ABS_MAX + 1],
    keys_down: [u64; MAX_KEY_CODE / 64],
    pressed_buttons: Vec<u16>,
    hat_up: bool,
    hat_down: bool,
    hat_left: bool,
    hat_right: bool,
    bt_stats: BtLinkStats,
    disconnected: bool,
}

/// Dedicated zero-contention background evdev + optional hidraw drain loop.
///
/// Sits on `poll(2)` (0% CPU when idle, <0.1 ms wakeup when a Bluetooth/USB HID packet
/// arrives) and drains ALL queued evdev events strictly to `EAGAIN` plus all queued
/// `/dev/hidraw*` packets into thread-local state BEFORE acquiring the shared mutex
/// once per wakeup. This guarantees:
/// - The 60 Hz render thread never blocks waiting on `read(2)` or `ioctl(2)` syscalls.
/// - Bursty BLE catch-up packets always collapse straight to the newest stick/switch sample.
/// - Bluetooth RC radios decode all 8 channels atomically from raw `/dev/hidraw*` packets,
///   bypassing Linux `hid-input`'s default `fuzz` EMA lag filter.
/// - `SYN_DROPPED` discards partial frames until `SYN_REPORT` and resyncs lock-free.
/// - ExpressLRS BLE CH8 (duplicate `Slider` 0x36) stays live on `ABS_RUDDER` (`A7+`).
fn gamepad_reader_thread(
    fd: i32,
    mut hidraw: Option<HidrawSidecar>,
    evdev_fuzz_cleared: bool,
    mut local_axes: [AxisCal; ABS_MAX + 1],
    mut local_keys_down: [u64; MAX_KEY_CODE / 64],
    shared: Arc<Mutex<GamepadLiveState>>,
    stop: Arc<AtomicBool>,
) {
    let mut ev_buf = [InputEvent::default(); 256];
    let ev_size = std::mem::size_of::<InputEvent>();
    let buf_bytes = ev_buf.len() * ev_size;
    let mut raw_buf = [0u8; 64];

    let mut local_pressed: Vec<u16> = Vec::with_capacity(16);
    let mut dropping = false;
    let mut tracker = BtLinkTracker::new(
        hidraw.as_ref().map(|h| h.direct_sticks).unwrap_or(false),
        evdev_fuzz_cleared,
        false,
    );

    while !stop.load(Ordering::Relaxed) {
        let mut pfds = [
            PollFd {
                fd,
                events: POLLIN,
                revents: 0,
            },
            PollFd {
                fd: hidraw.as_ref().map(|h| h.fd).unwrap_or(-1),
                events: POLLIN,
                revents: 0,
            },
        ];
        let nfds = if hidraw.is_some() { 2 } else { 1 };
        let pr = unsafe { poll(pfds.as_mut_ptr(), nfds, 15) };
        if pr < 0 {
            let err = std::io::Error::last_os_error().raw_os_error().unwrap_or(0);
            if err == 4 {
                // EINTR
                continue;
            }
            if let Ok(mut st) = shared.lock() {
                st.disconnected = true;
            }
            break;
        }
        if pr == 0 {
            if tracker.record(Instant::now(), 0) {
                if let Ok(mut st) = shared.lock() {
                    st.bt_stats = tracker.published;
                }
            }
            continue;
        }

        if (pfds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) != 0
            && (pfds[0].revents & POLLIN) == 0
        {
            if let Ok(mut st) = shared.lock() {
                st.disconnected = true;
            }
            break;
        }

        let hidraw_mask = hidraw.as_ref().map(|h| h.axis_mask).unwrap_or(0);
        let mut disconnected = false;
        let mut dirty = false;
        let mut hat_up = false;
        let mut hat_down = false;
        let mut hat_left = false;
        let mut hat_right = false;
        let mut evdev_pkts = 0u32;
        let mut hidraw_pkts = 0u32;
        local_pressed.clear();

        // 1. Drain ALL queued evdev events strictly to EAGAIN into thread-local state (zero mutex contention!)
        if (pfds[0].revents & POLLIN) != 0 {
            loop {
                let n =
                    unsafe { read(fd, ev_buf.as_mut_ptr() as *mut std::ffi::c_void, buf_bytes) };
                if n > 0 {
                    let count = (n as usize) / ev_size;
                    for ev in &ev_buf[..count] {
                        if ev.type_ == EV_SYN && ev.code == SYN_DROPPED {
                            dropping = true;
                            continue;
                        }
                        if dropping {
                            if ev.type_ == EV_SYN && ev.code == SYN_REPORT {
                                dropping = false;
                                resync_device_state(
                                    fd,
                                    &mut local_axes,
                                    &mut local_keys_down,
                                    hidraw_mask,
                                );
                                dirty = true;
                            }
                            continue;
                        }
                        match ev.type_ {
                            EV_SYN if ev.code == SYN_REPORT => {
                                evdev_pkts = evdev_pkts.saturating_add(1);
                            }
                            EV_ABS => {
                                let c = ev.code as usize;
                                if c <= ABS_MAX && (hidraw_mask & (1u64 << c)) == 0 {
                                    local_axes[c].value = ev.value;
                                    if !local_axes[c].present {
                                        local_axes[c].present = true;
                                        local_axes[c].min = -32768;
                                        local_axes[c].max = 32767;
                                    }
                                    dirty = true;
                                }
                                if ev.code == ABS_HAT0Y {
                                    if ev.value < 0 {
                                        hat_up = true;
                                        dirty = true;
                                    }
                                    if ev.value > 0 {
                                        hat_down = true;
                                        dirty = true;
                                    }
                                } else if ev.code == ABS_HAT0X {
                                    if ev.value < 0 {
                                        hat_left = true;
                                        dirty = true;
                                    }
                                    if ev.value > 0 {
                                        hat_right = true;
                                        dirty = true;
                                    }
                                }
                            }
                            EV_KEY => {
                                let pressed = ev.value == 1;
                                let held = ev.value != 0;
                                set_key_bit(&mut local_keys_down, ev.code, held);
                                if pressed && local_pressed.len() < 32 {
                                    local_pressed.push(ev.code);
                                }
                                dirty = true;
                            }
                            _ => {}
                        }
                    }
                } else if n == 0 {
                    disconnected = true;
                    break;
                } else {
                    let err = std::io::Error::last_os_error().raw_os_error().unwrap_or(0);
                    if err == 11 || err == 4 {
                        // EAGAIN / EINTR -> fully drained
                        break;
                    }
                    // ENODEV (19), EIO (5), EBADF (9) -> device disconnected
                    disconnected = true;
                    break;
                }
            }

            if dropping && !disconnected {
                dropping = false;
                resync_device_state(fd, &mut local_axes, &mut local_keys_down, hidraw_mask);
                dirty = true;
            }
        }

        // 2. Drain ALL queued sibling /dev/hidraw* packets strictly to EAGAIN, keeping the very latest sample
        if let Some(ref sidecar) = hidraw {
            let mut drop_hidraw = false;
            if (pfds[1].revents & (POLLERR | POLLHUP | POLLNVAL)) != 0
                && (pfds[1].revents & POLLIN) == 0
            {
                drop_hidraw = true;
            } else if (pfds[1].revents & POLLIN) != 0 {
                loop {
                    let n = unsafe {
                        read(
                            sidecar.fd,
                            raw_buf.as_mut_ptr() as *mut std::ffi::c_void,
                            raw_buf.len(),
                        )
                    };
                    if n > 0 {
                        let len = (n as usize).min(raw_buf.len());
                        if sidecar.apply_report(&raw_buf[..len], &mut local_axes) {
                            dirty = true;
                            hidraw_pkts = hidraw_pkts.saturating_add(1);
                        }
                    } else if n == 0 {
                        drop_hidraw = true;
                        break;
                    } else {
                        let err = std::io::Error::last_os_error().raw_os_error().unwrap_or(0);
                        if err == 11 || err == 4 {
                            // EAGAIN / EINTR -> fully drained
                            break;
                        }
                        drop_hidraw = true;
                        break;
                    }
                }
            }
            if drop_hidraw {
                if let Some(old) = hidraw.take() {
                    unsafe { close(old.fd) };
                }
                tracker.published.hidraw_direct = false;
                if !disconnected {
                    resync_device_state(fd, &mut local_axes, &mut local_keys_down, 0);
                    dirty = true;
                }
            }
        }

        let wakeup_pkts = if hidraw_pkts > 0 { hidraw_pkts } else { evdev_pkts };
        let stats_updated = tracker.record(Instant::now(), wakeup_pkts);

        // 3. Publish latest drained snapshot in a single sub-microsecond critical section
        if dirty || stats_updated || disconnected {
            if let Ok(mut st) = shared.lock() {
                if dirty {
                    st.axes = local_axes;
                    st.keys_down = local_keys_down;
                    for &code in &local_pressed {
                        if st.pressed_buttons.len() < 32 {
                            st.pressed_buttons.push(code);
                        }
                    }
                    st.hat_up |= hat_up;
                    st.hat_down |= hat_down;
                    st.hat_left |= hat_left;
                    st.hat_right |= hat_right;
                }
                if stats_updated || dirty {
                    st.bt_stats = tracker.published;
                }
                if disconnected {
                    st.disconnected = true;
                }
            }
        }

        if disconnected {
            break;
        }
    }

    if let Some(sidecar) = hidraw {
        unsafe { close(sidecar.fd) };
    }
    unsafe { close(fd) };
}

/// Apply one Linux `joydev` (`/dev/input/js*`) event into local axis/button state.
/// Maps `js` axis indices through `axmap` so evdev `ABS_*` codes match 1-to-1.
fn apply_joydev_event(
    ev: JsEvent,
    axmap: &[u8; 64],
    local_axes: &mut [AxisCal; ABS_MAX + 1],
    local_keys_down: &mut [u64; MAX_KEY_CODE / 64],
    local_pressed: &mut Vec<u16>,
    hat_up: &mut bool,
    hat_down: &mut bool,
    hat_left: &mut bool,
    hat_right: &mut bool,
) -> bool {
    let is_init = (ev.type_ & JS_EVENT_INIT) != 0;
    let kind = ev.type_ & !JS_EVENT_INIT;
    match kind {
        JS_EVENT_AXIS => {
            let idx = ev.number as usize;
            let code = if idx < axmap.len() {
                axmap[idx] as usize
            } else {
                idx
            };
            if code <= ABS_MAX {
                local_axes[code] = AxisCal {
                    present: true,
                    min: -32767,
                    max: 32767,
                    value: ev.value as i32,
                };
            }
            if !is_init {
                if code == ABS_HAT0Y as usize {
                    if ev.value < -16000 {
                        *hat_up = true;
                    } else if ev.value > 16000 {
                        *hat_down = true;
                    }
                } else if code == ABS_HAT0X as usize {
                    if ev.value < -16000 {
                        *hat_left = true;
                    } else if ev.value > 16000 {
                        *hat_right = true;
                    }
                }
            }
            true
        }
        JS_EVENT_BUTTON => {
            let code = BTN_TRIGGER.saturating_add(ev.number as u16);
            let held = ev.value != 0;
            set_key_bit(local_keys_down, code, held);
            if held && !is_init && local_pressed.len() < 32 {
                local_pressed.push(code);
            }
            true
        }
        _ => false,
    }
}

/// Dedicated zero-contention background reader for Linux `/dev/input/js*` fallback.
/// Used whenever a USB/BT controller's `/dev/input/event*` node is unavailable or
/// unreadable due to permissions while `/dev/input/js*` (`MODE="0664"`) is accessible.
fn joydev_reader_thread(
    fd: i32,
    axmap: [u8; 64],
    mut local_axes: [AxisCal; ABS_MAX + 1],
    mut local_keys_down: [u64; MAX_KEY_CODE / 64],
    shared: Arc<Mutex<GamepadLiveState>>,
    stop: Arc<AtomicBool>,
) {
    let mut ev_buf = [JsEvent::default(); 256];
    let ev_size = std::mem::size_of::<JsEvent>();
    let buf_bytes = ev_buf.len() * ev_size;
    let mut local_pressed: Vec<u16> = Vec::with_capacity(16);
    let mut tracker = BtLinkTracker::new(false, false, true);

    while !stop.load(Ordering::Relaxed) {
        let mut pfd = PollFd {
            fd,
            events: POLLIN,
            revents: 0,
        };
        let pr = unsafe { poll(&mut pfd as *mut PollFd, 1, 15) };
        if pr < 0 {
            let err = std::io::Error::last_os_error().raw_os_error().unwrap_or(0);
            if err == 4 {
                continue;
            }
            if let Ok(mut st) = shared.lock() {
                st.disconnected = true;
            }
            break;
        }
        if pr == 0 {
            if tracker.record(Instant::now(), 0) {
                if let Ok(mut st) = shared.lock() {
                    st.bt_stats = tracker.published;
                }
            }
            continue;
        }
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0 && (pfd.revents & POLLIN) == 0 {
            if let Ok(mut st) = shared.lock() {
                st.disconnected = true;
            }
            break;
        }

        let mut disconnected = false;
        let mut dirty = false;
        let mut hat_up = false;
        let mut hat_down = false;
        let mut hat_left = false;
        let mut hat_right = false;
        let mut wakeup_events = 0u32;
        local_pressed.clear();

        if (pfd.revents & POLLIN) != 0 {
            loop {
                let n = unsafe { read(fd, ev_buf.as_mut_ptr() as *mut std::ffi::c_void, buf_bytes) };
                if n > 0 {
                    let count = (n as usize) / ev_size;
                    for &ev in &ev_buf[..count] {
                        if apply_joydev_event(
                            ev,
                            &axmap,
                            &mut local_axes,
                            &mut local_keys_down,
                            &mut local_pressed,
                            &mut hat_up,
                            &mut hat_down,
                            &mut hat_left,
                            &mut hat_right,
                        ) {
                            dirty = true;
                            wakeup_events = wakeup_events.saturating_add(1);
                        }
                    }
                } else if n == 0 {
                    disconnected = true;
                    break;
                } else {
                    let err = std::io::Error::last_os_error().raw_os_error().unwrap_or(0);
                    if err == 11 || err == 4 {
                        break;
                    }
                    disconnected = true;
                    break;
                }
            }
        }

        let stats_updated = tracker.record(Instant::now(), u32::from(wakeup_events > 0));

        if dirty || stats_updated || disconnected {
            if let Ok(mut st) = shared.lock() {
                if dirty {
                    st.axes = local_axes;
                    st.keys_down = local_keys_down;
                    for &code in &local_pressed {
                        if st.pressed_buttons.len() < 32 {
                            st.pressed_buttons.push(code);
                        }
                    }
                    st.hat_up |= hat_up;
                    st.hat_down |= hat_down;
                    st.hat_left |= hat_left;
                    st.hat_right |= hat_right;
                }
                if stats_updated || dirty {
                    st.bt_stats = tracker.published;
                }
                if disconnected {
                    st.disconnected = true;
                }
            }
        }

        if disconnected {
            break;
        }
    }

    unsafe { close(fd) };
}

pub struct GamepadDevice {
    shared: Arc<Mutex<GamepadLiveState>>,
    stop: Arc<AtomicBool>,
    reader: Option<JoinHandle<()>>,
    pub path: String,
    pub name: String,
    pub kind: ControllerKind,
    pub bustype: u16,
    pub axes: [AxisCal; ABS_MAX + 1],
    /// Bitset of currently held EV_KEY button codes (0..768)
    pub keys_down: [u64; MAX_KEY_CODE / 64],
    /// All EV_KEY button codes pressed during the current frame (edge-triggered)
    pub frame_btns_pressed: Vec<u16>,
    /// Most recent EV_KEY button pressed this frame (edge-triggered, used by AUX wizard)
    pub frame_btn_pressed: Option<u16>,
    /// Last button code ever pressed (for live diagnostics on Controller screen)
    pub last_btn_seen: Option<u16>,
    /// Live Bluetooth / HID link rate & burst telemetry
    pub bt_stats: BtLinkStats,
}

impl GamepadDevice {
    fn spawn(
        fd: i32,
        path: String,
        name: String,
        kind: ControllerKind,
        bustype: u16,
        mut axes: [AxisCal; ABS_MAX + 1],
    ) -> Self {
        // Request monotonic timestamps on evdev (best-effort; ignored on older kernels)
        let clk = CLOCK_MONOTONIC;
        let _ = unsafe { ioctl(fd, eviocsclockid(), &clk) };

        // Clear kernel evdev per-axis fuzz/flat hysteresis filters whenever writable (O_RDWR)
        // so even controllers without direct hidraw decoding get zero-EMA stick response.
        let evdev_fuzz_cleared = clear_evdev_fuzz(fd, &axes);

        // Probe sibling /dev/hidraw* to:
        // 1. Recover duplicate/dropped HID axes (e.g. ELRS BLE CH8 -> A7+), AND
        // 2. On Bluetooth RC radios and standard `hid-generic` Bluetooth gamepads, decode all
        //    primary axes directly from raw BLE packets to bypass Linux `hid-input`'s default
        //    `(max-min)>>8` fuzz EMA filter and measure exact raw packet Hz.
        let direct_bt_hid = bustype == BUS_BLUETOOTH
            && (kind == ControllerKind::RcRadio || is_hid_generic_event(&path));
        let hidraw = probe_hidraw_sidecar(&path, &axes, direct_bt_hid);
        let (recovered_mask, direct_sticks) = if let Some(ref sidecar) = hidraw {
            for ax in &sidecar.axes {
                if !axes[ax.evdev_code].present {
                    axes[ax.evdev_code] = AxisCal {
                        present: true,
                        min: ax.logical_min,
                        max: ax.logical_max,
                        value: ax.logical_min + (ax.logical_max - ax.logical_min) / 2,
                    };
                }
            }
            (sidecar.recovered_mask, sidecar.direct_sticks)
        } else {
            (0, false)
        };

        let mut keys_down = [0u64; MAX_KEY_CODE / 64];
        resync_device_state(fd, &mut axes, &mut keys_down, recovered_mask);

        if bustype == BUS_BLUETOOTH {
            tune_bt_link_async();
        }

        let bt_stats = BtLinkStats {
            hidraw_direct: direct_sticks,
            evdev_fuzz_cleared,
            is_joydev: false,
            ..BtLinkStats::default()
        };

        let shared = Arc::new(Mutex::new(GamepadLiveState {
            axes,
            keys_down,
            pressed_buttons: Vec::with_capacity(8),
            hat_up: false,
            hat_down: false,
            hat_left: false,
            hat_right: false,
            bt_stats,
            disconnected: false,
        }));
        let stop = Arc::new(AtomicBool::new(false));
        let bg_shared = Arc::clone(&shared);
        let bg_stop = Arc::clone(&stop);
        let reader = thread::spawn(move || {
            gamepad_reader_thread(
                fd,
                hidraw,
                evdev_fuzz_cleared,
                axes,
                keys_down,
                bg_shared,
                bg_stop,
            )
        });

        Self {
            shared,
            stop,
            reader: Some(reader),
            path,
            name,
            kind,
            bustype,
            axes,
            keys_down,
            frame_btns_pressed: Vec::with_capacity(8),
            frame_btn_pressed: None,
            last_btn_seen: None,
            bt_stats,
        }
    }

    fn spawn_joydev(
        fd: i32,
        path: String,
        name: String,
        kind: ControllerKind,
        bustype: u16,
        axes: [AxisCal; ABS_MAX + 1],
        axmap: [u8; 64],
    ) -> Self {
        let keys_down = [0u64; MAX_KEY_CODE / 64];
        if bustype == BUS_BLUETOOTH {
            tune_bt_link_async();
        }

        let bt_stats = BtLinkStats {
            is_joydev: true,
            ..BtLinkStats::default()
        };
        let shared = Arc::new(Mutex::new(GamepadLiveState {
            axes,
            keys_down,
            pressed_buttons: Vec::with_capacity(8),
            hat_up: false,
            hat_down: false,
            hat_left: false,
            hat_right: false,
            bt_stats,
            disconnected: false,
        }));
        let stop = Arc::new(AtomicBool::new(false));
        let bg_shared = Arc::clone(&shared);
        let bg_stop = Arc::clone(&stop);
        let reader = thread::spawn(move || {
            joydev_reader_thread(fd, axmap, axes, keys_down, bg_shared, bg_stop)
        });

        Self {
            shared,
            stop,
            reader: Some(reader),
            path,
            name,
            kind,
            bustype,
            axes,
            keys_down,
            frame_btns_pressed: Vec::with_capacity(8),
            frame_btn_pressed: None,
            last_btn_seen: None,
            bt_stats,
        }
    }

    #[inline]
    pub fn is_key_down(&self, code: u16) -> bool {
        let idx = code as usize;
        if idx < MAX_KEY_CODE {
            (self.keys_down[idx / 64] & (1u64 << (idx % 64))) != 0
        } else {
            false
        }
    }

    #[inline]
    pub fn was_btn_pressed(&self, code: u16) -> bool {
        self.frame_btns_pressed.contains(&code)
    }
}

impl Drop for GamepadDevice {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        if let Some(handle) = self.reader.take() {
            let _ = handle.join();
        }
    }
}

#[derive(Copy, Clone, Debug, Default)]
pub struct MenuActions {
    pub up: bool,
    pub down: bool,
    pub left: bool,
    pub right: bool,
    pub select: bool,
    pub back: bool,
    pub backspace: bool,
    pub typed_char: Option<char>,
    pub tab_prev: bool,
    pub tab_next: bool,
    pub open_workbench: bool,
    pub respawn: bool,
    pub calibrate: bool,
    pub recenter_imu: bool,
    pub toggle_imu: bool,
    pub bind_aux: bool,
    pub next_device: bool,
    pub export: bool,
    pub delete: bool,
    pub exit_app: bool,
}

/// Live radio AUX switch and button inputs evaluated every frame during flight.
#[derive(Copy, Clone, Debug, Default)]
pub struct AuxInputs {
    /// True only when `cfg.aux_arm` is bound to an active axis/button on a connected controller.
    pub arm_aux_connected: bool,
    /// Latched ARM switch state (Some(true)=ARM, Some(false)=DISARM) if bound to an EV_ABS switch.
    pub arm_switch: Option<bool>,
    /// Edge-triggered toggle for ARM (bound EV_KEY button or keyboard Q).
    pub arm_toggle: bool,
    /// Latched FLIGHT MODE switch state (supports 2-pos Acro/Angle and 3-pos Acro/Horizon/Angle).
    pub mode_switch: Option<FlightMode>,
    /// Edge-triggered toggle for Flight Mode (bound EV_KEY button or keyboard E).
    pub mode_toggle: bool,
    /// Latched TURTLE switch state (Some(true)=TURTLE ON) if bound to an EV_ABS switch.
    pub turtle_switch: Option<bool>,
    /// Edge-triggered toggle for Turtle Mode (bound EV_KEY button or keyboard T).
    pub turtle_toggle: bool,
    /// Latched QUICK RESPAWN switch state if bound to an EV_ABS radio switch (rising edge respawns).
    pub respawn_switch: Option<bool>,
    /// Edge-triggered QUICK RESPAWN press if bound to an EV_KEY controller button.
    pub respawn_trigger: bool,
}

/// Interactive 4-step stick calibration wizard.
#[derive(Clone, Debug)]
pub struct CalibWizard {
    /// 0 = Throttle UP, 1 = Yaw RIGHT, 2 = Pitch FORWARD, 3 = Roll RIGHT
    pub step: usize,
    pub baseline: [f32; ABS_MAX + 1],
    pub used_axes: [Option<u16>; 4],
    pub step_started: Instant,
    pub message: String,
}

impl CalibWizard {
    pub fn step_prompt(&self) -> &'static str {
        match self.step {
            0 => "1/4: MOVE THROTTLE UP",
            1 => "2/4: MOVE YAW RIGHT",
            2 => "3/4: MOVE PITCH FORWARD",
            _ => "4/4: MOVE ROLL RIGHT",
        }
    }
}

/// Interactive 4-step AUX switch/button binding wizard (Arm, Mode, Turtle, Optional Respawn).
#[derive(Clone, Debug)]
pub struct AuxWizard {
    /// 0 = ARM/DISARM, 1 = FLIGHT MODE (Acro/Angle), 2 = TURTLE MODE, 3 = QUICK RESPAWN (optional)
    pub step: usize,
    pub baseline: [f32; ABS_MAX + 1],
    pub stick_axes: [usize; 4],
    pub step_started: Instant,
    pub message: String,
}

impl AuxWizard {
    pub fn step_prompt(&self) -> &'static str {
        match self.step {
            0 => "1/4: FLIP ARM SWITCH OR BTN",
            1 => "2/4: FLIP MODE SWITCH OR BTN",
            2 => "3/4: FLIP TURTLE SWITCH/BTN",
            _ => "4/4: RESPAWN BTN (OPTIONAL)",
        }
    }
}

fn is_hat_axis(code: usize) -> bool {
    code == ABS_HAT0X as usize || code == ABS_HAT0Y as usize
}

/// Returns true if `word` appears as a whole alphanumeric token in lowercase `haystack`.
/// Prevents substring false positives like `"imu"` matching `"simulator"`.
fn contains_word(haystack: &str, word: &str) -> bool {
    haystack
        .split(|c: char| !c.is_ascii_alphanumeric())
        .any(|tok| tok == word)
}

fn is_ignored_input_name(lower: &str) -> bool {
    contains_word(lower, "imu")
        || lower.contains("accel")
        || lower.contains("gyro")
        || lower.contains("bmi270")
        || lower.contains("touchpad")
        || lower.contains("motion")
        || lower.contains("sensor")
        || lower.contains("mouse")
        || lower.contains("tca8418")
}

fn is_rc_controller_name(lower: &str) -> bool {
    lower.contains("edgetx")
        || lower.contains("opentx")
        || lower.contains("radiomaster")
        || lower.contains("elrs")
        || lower.contains("expresslrs")
        || lower.contains("frsky")
        || lower.contains("jumper")
        || lower.contains("tbs")
        || lower.contains("betaflight")
        || lower.contains("betafpv")
        || lower.contains("literadio")
        || lower.contains("flysky")
        || lower.contains("spektrum")
        || lower.contains("iflight")
        || lower.contains("commando")
        || lower.contains("dji")
}

fn is_gamepad_name(lower: &str) -> bool {
    lower.contains("xbox")
        || lower.contains("wireless controller")
        || lower.contains("dualsense")
        || lower.contains("dualshock")
        || lower.contains("8bitdo")
        || lower.contains("pro controller")
        || lower.contains("gamepad")
        || lower.contains("joystick")
        || lower.contains("simulator")
}

fn score_controller(
    stick_axes: i32,
    is_rc: bool,
    is_pad: bool,
    has_key: bool,
    bustype: u16,
    is_joydev: bool,
) -> i32 {
    let mut score = stick_axes * 10;
    if stick_axes >= 4 {
        score += 50;
    }
    if is_rc || is_pad {
        score += 40;
    }
    if has_key {
        score += 15;
    }
    if bustype == BUS_USB {
        score += 30;
    }
    if is_joydev {
        score -= 5;
    }
    score
}

/// Canonical sysfs input device path for `/dev/input/eventN` or `/dev/input/jsN`,
/// used to deduplicate `js*` fallback nodes against already-discovered `event*` nodes.
fn sysfs_input_device_key(dev_path: &str) -> Option<String> {
    let node = Path::new(dev_path).file_name()?.to_str()?;
    let link = format!("/sys/class/input/{node}/device");
    fs::canonicalize(&link)
        .ok()
        .map(|p| p.to_string_lossy().into_owned())
}

/// Read hex `id/bustype` (e.g. `0003` for USB, `0005` for Bluetooth) from sysfs.
fn read_sysfs_bustype(dev_path: &str) -> u16 {
    let Some(node) = Path::new(dev_path).file_name().and_then(|s| s.to_str()) else {
        return 0;
    };
    let path = format!("/sys/class/input/{node}/device/id/bustype");
    let Ok(raw) = fs::read_to_string(&path) else {
        return 0;
    };
    u16::from_str_radix(raw.trim().trim_start_matches("0x"), 16).unwrap_or(0)
}

#[inline]
fn set_dir_bit(mask: &mut u8, bit: u8, held: bool) {
    if held {
        *mask |= 1u8 << bit;
    } else {
        *mask &= !(1u8 << bit);
    }
}

pub struct InputManager {
    pub gamepad: Option<GamepadDevice>,
    pub imu: ImuSensor,
    keyboards: Vec<(i32, String)>,
    known_controller_paths: Vec<String>,
    last_scan: Instant,
    device_skip_idx: usize,
    pub candidate_count: usize,
    pub calib: Option<CalibWizard>,
    pub aux_wiz: Option<AuxWizard>,

    // Keyboard flight state:
    // Left gimbal = CardputerZero arrow keys (F/X/Z/C, Arrows, ;/./,//, WASD) -> Throttle / Yaw
    kb_l_up: u8,
    kb_l_down: u8,
    kb_l_left: u8,
    kb_l_right: u8,
    // Right gimbal = K (pitch fwd), N (pitch back), B (roll left), M (roll right)
    kb_r_up: bool,
    kb_r_down: bool,
    kb_r_left: bool,
    kb_r_right: bool,
    kb_throttle: f32,

    // Keyboard edge-triggered AUX toggles & modifiers
    kb_arm_toggle: bool,
    kb_mode_toggle: bool,
    kb_turtle_toggle: bool,
    kb_shift: bool,
    /// When true, disables onboard IMU flight so [I] toggles pure keyboard-only flight mode.
    imu_disabled: bool,

    // CardputerZero Esc short/long press tracking
    esc_down_at: Option<Instant>,
    esc_long_fired: bool,

    // Edge-triggered menu actions (keyboard only)
    pending: MenuActions,
}

impl InputManager {
    pub fn new() -> Self {
        let imu = ImuSensor::probe_default();
        let mut mgr = Self {
            gamepad: None,
            imu,
            keyboards: Vec::new(),
            known_controller_paths: Vec::new(),
            last_scan: Instant::now() - Duration::from_secs(10),
            device_skip_idx: 0,
            candidate_count: 0,
            calib: None,
            aux_wiz: None,
            kb_l_up: 0,
            kb_l_down: 0,
            kb_l_left: 0,
            kb_l_right: 0,
            kb_r_up: false,
            kb_r_down: false,
            kb_r_left: false,
            kb_r_right: false,
            kb_throttle: 0.0,
            kb_arm_toggle: false,
            kb_mode_toggle: false,
            kb_turtle_toggle: false,
            kb_shift: false,
            imu_disabled: false,
            esc_down_at: None,
            esc_long_fired: false,
            pending: MenuActions::default(),
        };
        mgr.scan_devices();
        mgr.imu.set_active(mgr.gamepad.is_none() && !mgr.imu_disabled);
        mgr
    }

    /// Construct a deterministic mock ELRS radio for `--screenshot` / `--preview` UI renders.
    pub fn demo_radio_for_preview() -> Self {
        let mut mgr = Self::new();
        let mut axes = [AxisCal::default(); ABS_MAX + 1];
        for &(code, val) in &[
            (ABS_X as usize, 1180),      // Roll slightly right
            (ABS_Y as usize, 1260),      // Pitch slightly forward
            (ABS_Z as usize, 980),       // Throttle ~48%
            (ABS_RX as usize, 1024),     // Yaw centered
            (ABS_RY as usize, 2047),     // CH5 ARM switch
            (ABS_RZ as usize, 1024),     // CH6 MODE switch
            (ABS_RUDDER as usize, 0),    // CH8 TURTLE switch
        ] {
            axes[code] = AxisCal {
                present: true,
                min: 0,
                max: 2047,
                value: val,
            };
        }
        let demo_bt_stats = BtLinkStats {
            pkt_hz: 50,
            max_gap_ms: 20,
            max_burst: 1,
            hidraw_direct: true,
            evdev_fuzz_cleared: true,
            is_joydev: false,
        };
        mgr.gamepad = Some(GamepadDevice {
            shared: Arc::new(Mutex::new(GamepadLiveState {
                axes,
                keys_down: [0u64; MAX_KEY_CODE / 64],
                pressed_buttons: Vec::new(),
                hat_up: false,
                hat_down: false,
                hat_left: false,
                hat_right: false,
                bt_stats: demo_bt_stats,
                disconnected: false,
            })),
            stop: Arc::new(AtomicBool::new(true)),
            reader: None,
            path: "/dev/input/event0".to_string(),
            name: "RadioMaster Pocket ELRS".to_string(),
            kind: ControllerKind::RcRadio,
            bustype: BUS_BLUETOOTH,
            axes,
            keys_down: [0u64; MAX_KEY_CODE / 64],
            frame_btns_pressed: Vec::new(),
            frame_btn_pressed: None,
            last_btn_seen: None,
            bt_stats: demo_bt_stats,
        });
        mgr.candidate_count = 1;
        mgr
    }

    #[inline]
    pub fn has_controller(&self) -> bool {
        self.gamepad.is_some()
    }

    /// True when the active controller is connected over Bluetooth (BLE or Classic).
    #[inline]
    pub fn is_bluetooth_controller(&self) -> bool {
        matches!(self.gamepad, Some(ref g) if g.bustype == BUS_BLUETOOTH)
    }

    /// Live Bluetooth link health metrics when a Bluetooth controller is connected.
    #[inline]
    pub fn bt_link_stats(&self) -> Option<BtLinkStats> {
        match &self.gamepad {
            Some(g) if g.bustype == BUS_BLUETOOTH => Some(g.bt_stats),
            _ => None,
        }
    }

    #[inline]
    #[allow(dead_code)]
    pub fn has_imu(&self) -> bool {
        self.imu.is_available()
    }

    #[inline]
    pub fn is_cardputer_lite(&self) -> bool {
        self.imu.is_lite
    }

    #[inline]
    pub fn control_source(&self) -> FlightControlSource {
        if self.gamepad.is_some() {
            FlightControlSource::Controller
        } else if self.imu.is_available() && !self.imu_disabled {
            FlightControlSource::ImuSimplified
        } else {
            FlightControlSource::None
        }
    }

    #[inline]
    pub fn is_imu_disabled(&self) -> bool {
        self.imu_disabled
    }

    /// Toggle onboard IMU flight on/off so the pilot can switch between IMU Mode and
    /// full keyboard-only flight (`[I]` while flying). Returns `true` when IMU is now enabled.
    pub fn toggle_imu_flight(&mut self, airborne: bool) -> bool {
        self.imu_disabled = !self.imu_disabled;
        let use_imu = self.gamepad.is_none() && !self.imu_disabled;
        self.imu.set_active(use_imu);
        if self.imu_disabled {
            self.kb_throttle = if airborne { 0.42 } else { 0.0 };
        } else {
            self.imu.recenter();
        }
        !self.imu_disabled
    }

    /// True on launch when no controller is connected and no usable IMU is available
    /// (or the device explicitly identifies as CardputerZero Lite).
    #[inline]
    pub fn needs_controller_warning(&self) -> bool {
        self.gamepad.is_none() && (!self.imu.is_available() || self.imu.is_lite)
    }

    /// Capture current handheld pose as neutral level for IMU simplified flight.
    pub fn recenter_imu(&mut self) {
        self.imu.recenter();
    }

    /// Vertical climb/descend command in IMU simplified mode: `-1.0` descend, `0.0` auto-hover, `+1.0` climb.
    /// Driven by Left Gimbal Up/Down (CardputerZero F/X, Arrows Up/Down, W/S, ;/.).
    #[inline]
    pub fn imu_climb_cmd(&self) -> f32 {
        let up = self.kb_l_up != 0;
        let down = self.kb_l_down != 0;
        (up as i32 - down as i32) as f32
    }

    /// Reset software keyboard throttle to 0 (e.g. on respawn).
    pub fn reset_kb_throttle(&mut self) {
        self.kb_throttle = 0.0;
    }

    pub fn controller_name(&self) -> String {
        match &self.gamepad {
            Some(g) => Self::friendly_name(&g.name),
            None if self.imu.is_available() && !self.imu_disabled => "CardputerZero IMU".to_string(),
            None if self.imu.is_available() && self.imu_disabled => "Keyboard Only (IMU Off)".to_string(),
            None if self.imu.is_lite => "Controller Required!".to_string(),
            None => "No BT/USB Controller".to_string(),
        }
    }

    /// Shorten verbose USB/BT HID descriptor names so they fit cleanly on the 1.9" screen.
    fn friendly_name(raw: &str) -> String {
        let lower = raw.to_ascii_lowercase();
        let is_edgetx_family = lower.contains("opentx") || lower.contains("edgetx") || lower.contains("radiomaster");

        let mut s = raw.trim().to_string();
        for prefix in ["OpenTX ", "EdgeTX ", "Microsoft ", "Sony Interactive Entertainment "] {
            if let Some(rest) = s.strip_prefix(prefix) {
                s = rest.to_string();
            }
        }
        s = s.replace("RadioMaster", "RM");
        s = s.replace("Radiomaster", "RM");
        for suffix in [" Joystick", " Gamepad", " Controller"] {
            if s.len() > 16 {
                if let Some(trimmed) = s.strip_suffix(suffix) {
                    s = trimmed.to_string();
                }
            }
        }
        if is_edgetx_family && !s.to_ascii_lowercase().contains("edgetx") {
            format!("{} (EdgeTX)", s.trim())
        } else {
            s.trim().to_string()
        }
    }

    #[allow(dead_code)]
    pub fn controller_kind(&self) -> ControllerKind {
        match &self.gamepad {
            Some(g) => g.kind,
            None => ControllerKind::None,
        }
    }

    /// Compact transport badge (`USB-C`, `BLUETOOTH`, or `CTRL OK`) for the Controller screen header.
    pub fn controller_bus_tag(&self) -> &'static str {
        match &self.gamepad {
            Some(g) if g.bustype == BUS_USB => "USB-C",
            Some(g) if g.bustype == BUS_BLUETOOTH => "BLUETOOTH",
            Some(_) => "CTRL OK",
            None => "NO INPUT",
        }
    }

    /// Cycle to the next detected evdev/joydev controller.
    pub fn cycle_device(&mut self) {
        self.device_skip_idx = self.device_skip_idx.wrapping_add(1);
        self.gamepad = None;
        self.scan_devices();
    }

    /// Start the interactive 4-step stick calibration wizard.
    pub fn start_calibration(&mut self) {
        let Some(ref gp) = self.gamepad else { return };
        self.aux_wiz = None;
        let mut baseline = [0.0f32; ABS_MAX + 1];
        for i in 0..=ABS_MAX {
            baseline[i] = gp.axes[i].raw_norm();
        }
        self.calib = Some(CalibWizard {
            step: 0,
            baseline,
            used_axes: [None; 4],
            step_started: Instant::now(),
            message: "Hold sticks still, then push target axis!".to_string(),
        });
    }

    /// Start the interactive 3-step AUX switch/button binding wizard (Arm, Mode, Turtle).
    pub fn start_aux_wizard(&mut self, cfg: &Config) {
        let Some(ref gp) = self.gamepad else { return };
        self.calib = None;
        let (auto_codes, _) = Self::resolve_auto_axes(gp);
        let stick_axes = [
            cfg.axis_thr.map(|c| c as usize).unwrap_or(auto_codes[0]),
            cfg.axis_yaw.map(|c| c as usize).unwrap_or(auto_codes[1]),
            cfg.axis_pit.map(|c| c as usize).unwrap_or(auto_codes[2]),
            cfg.axis_rol.map(|c| c as usize).unwrap_or(auto_codes[3]),
        ];
        let mut baseline = [0.0f32; ABS_MAX + 1];
        for i in 0..=ABS_MAX {
            baseline[i] = gp.axes[i].raw_norm();
        }
        self.aux_wiz = Some(AuxWizard {
            step: 0,
            baseline,
            stick_axes,
            step_started: Instant::now(),
            message: "Flip switch ON, press btn, or [Ent] Skip".to_string(),
        });
    }

    /// Update 4-step stick calibration wizard.
    pub fn update_calibration(&mut self, cfg: &mut Config) -> bool {
        let Some(ref mut wiz) = self.calib else { return false };
        let Some(ref gp) = self.gamepad else {
            self.calib = None;
            return false;
        };

        if wiz.step_started.elapsed() < Duration::from_millis(450) {
            for i in 0..=ABS_MAX {
                wiz.baseline[i] = gp.axes[i].raw_norm();
            }
            return false;
        }

        let mut best_code: Option<usize> = None;
        let mut best_delta = 0.0f32;
        for code in 0..=ABS_MAX {
            if !gp.axes[code].present || is_hat_axis(code) {
                continue;
            }
            if wiz.used_axes.iter().any(|&u| u == Some(code as u16)) {
                continue;
            }
            let delta = gp.axes[code].raw_norm() - wiz.baseline[code];
            if delta.abs() > best_delta.abs() {
                best_delta = delta;
                best_code = Some(code);
            }
        }

        if let Some(code) = best_code {
            if best_delta.abs() >= 0.45 {
                let inverted = best_delta < 0.0;
                wiz.used_axes[wiz.step] = Some(code as u16);
                match wiz.step {
                    0 => {
                        cfg.axis_thr = Some(code as u16);
                        cfg.invert_throttle = inverted;
                        wiz.message = format!("THR -> ABS_{code} (inv:{})", inverted as u8);
                    }
                    1 => {
                        cfg.axis_yaw = Some(code as u16);
                        cfg.invert_yaw = inverted;
                        wiz.message = format!("YAW -> ABS_{code} (inv:{})", inverted as u8);
                    }
                    2 => {
                        cfg.axis_pit = Some(code as u16);
                        cfg.invert_pitch = inverted;
                        wiz.message = format!("PIT -> ABS_{code} (inv:{})", inverted as u8);
                    }
                    _ => {
                        cfg.axis_rol = Some(code as u16);
                        cfg.invert_roll = inverted;
                        cfg.save();
                        self.calib = None;
                        return true;
                    }
                }
                wiz.step += 1;
                wiz.step_started = Instant::now();
                for i in 0..=ABS_MAX {
                    wiz.baseline[i] = gp.axes[i].raw_norm();
                }
            }
        }
        false
    }

    /// Update 3-step AUX switch/button binding wizard. Pass `skip=true` when user presses Enter to skip a step.
    pub fn update_aux_wizard(&mut self, cfg: &mut Config, skip: bool) -> bool {
        let Some(ref mut wiz) = self.aux_wiz else { return false };
        let Some(ref gp) = self.gamepad else {
            self.aux_wiz = None;
            return false;
        };

        if skip {
            match wiz.step {
                0 => {
                    cfg.aux_arm = AuxBinding::None;
                    wiz.message = "ARM skipped (Auto-Arm)".to_string();
                }
                1 => {
                    cfg.aux_mode = AuxBinding::None;
                    wiz.message = "MODE switch skipped".to_string();
                }
                2 => {
                    cfg.aux_turtle = AuxBinding::None;
                    wiz.message = "TURTLE switch skipped".to_string();
                }
                _ => {
                    cfg.aux_respawn = AuxBinding::None;
                    cfg.save();
                    self.aux_wiz = None;
                    return true;
                }
            }
            wiz.step += 1;
            wiz.step_started = Instant::now();
            for i in 0..=ABS_MAX {
                wiz.baseline[i] = gp.axes[i].raw_norm();
            }
            return false;
        }

        if wiz.step_started.elapsed() < Duration::from_millis(400) {
            for i in 0..=ABS_MAX {
                wiz.baseline[i] = gp.axes[i].raw_norm();
            }
            return false;
        }

        let mut detected: Option<AuxBinding> = None;

        // 1. Check any EV_KEY button pressed on the controller
        if let Some(btn) = gp.frame_btn_pressed {
            detected = Some(AuxBinding::Button { code: btn });
        }

        // 2. Check any non-stick EV_ABS switch axis deflected by >= 0.45
        if detected.is_none() {
            let mut best_code: Option<usize> = None;
            let mut best_delta = 0.0f32;
            for code in 0..=ABS_MAX {
                if !gp.axes[code].present || is_hat_axis(code) || wiz.stick_axes.contains(&code) {
                    continue;
                }
                let delta = gp.axes[code].raw_norm() - wiz.baseline[code];
                if delta.abs() > best_delta.abs() {
                    best_delta = delta;
                    best_code = Some(code);
                }
            }
            if let Some(code) = best_code {
                if best_delta.abs() >= 0.45 {
                    let invert = best_delta < 0.0;
                    detected = Some(AuxBinding::Axis {
                        code: code as u16,
                        invert,
                    });
                }
            }
        }

        if let Some(binding) = detected {
            match wiz.step {
                0 => {
                    cfg.aux_arm = binding;
                    wiz.message = format!("ARM -> {}", binding.short_label());
                }
                1 => {
                    cfg.aux_mode = binding;
                    wiz.message = format!("MODE -> {}", binding.short_label());
                }
                2 => {
                    cfg.aux_turtle = binding;
                    wiz.message = format!("TURTLE -> {}", binding.short_label());
                }
                _ => {
                    cfg.aux_respawn = binding;
                    cfg.save();
                    self.aux_wiz = None;
                    return true;
                }
            }
            wiz.step += 1;
            wiz.step_started = Instant::now();
            for i in 0..=ABS_MAX {
                wiz.baseline[i] = gp.axes[i].raw_norm();
            }
        }
        false
    }

    /// Compact live string of active non-hat EV_ABS axes + last pressed button for Controller diagnostics.
    pub fn raw_axes_summary(&self) -> String {
        let Some(ref gp) = self.gamepad else {
            return "No evdev ABS axes".to_string();
        };
        let mut active: Vec<(usize, f32)> = Vec::new();
        for code in 0..=ABS_MAX {
            if gp.axes[code].present && !is_hat_axis(code) {
                active.push((code, gp.axes[code].raw_norm()));
                if active.len() >= 8 {
                    break;
                }
            }
        }
        let compact = active.len() > 6;
        let mut parts: Vec<String> = active
            .into_iter()
            .map(|(code, v)| {
                if compact {
                    // Compact 1-digit format so all 8 RC axes (0..7) fit on the 320px display
                    let rounded = v.round() as i32;
                    format!("{code}:{rounded:+}")
                } else {
                    format!("{code}:{v:+.1}")
                }
            })
            .collect();
        if let Some(b) = gp.last_btn_seen {
            parts.push(format!("B{b}"));
        }
        if parts.is_empty() {
            "No ABS axes".to_string()
        } else {
            parts.join(" ")
        }
    }

    /// Scan `/dev/input/event*` (and `/dev/input/js*` fallback) for USB/BT controllers and CardputerZero keyboard.
    pub fn scan_devices(&mut self) {
        self.last_scan = Instant::now();

        // Drop active gamepad immediately if its device node disappeared from /dev/input.
        if let Some(ref gp) = self.gamepad {
            if !Path::new(&gp.path).exists() {
                self.gamepad = None;
                self.calib = None;
                self.aux_wiz = None;
            }
        }

        if self.keyboards.is_empty() {
            let cardputer_kb = "/dev/input/by-path/platform-3f804000.i2c-event";
            if Path::new(cardputer_kb).exists() {
                if let Some(fd) = Self::open_nonblock(cardputer_kb) {
                    self.keyboards.push((fd, cardputer_kb.to_string()));
                }
            }
        }

        let Ok(entries) = fs::read_dir("/dev/input") else { return };
        let mut event_paths: Vec<String> = Vec::new();
        let mut js_paths: Vec<String> = Vec::new();
        for e in entries.flatten() {
            let name = e.file_name().to_string_lossy().to_string();
            if name.starts_with("event") {
                event_paths.push(format!("/dev/input/{name}"));
            } else if name.starts_with("js") {
                js_paths.push(format!("/dev/input/{name}"));
            }
        }
        event_paths.sort();
        js_paths.sort();

        struct Candidate {
            score: i32,
            fd: i32,
            path: String,
            name: String,
            kind: ControllerKind,
            bustype: u16,
            axes: [AxisCal; ABS_MAX + 1],
            joydev_axmap: Option<[u8; 64]>,
        }

        let mut candidates: Vec<Candidate> = Vec::new();
        let mut evdev_sysfs_keys: Vec<String> = Vec::new();
        if let Some(ref gp) = self.gamepad {
            if let Some(key) = sysfs_input_device_key(&gp.path) {
                evdev_sysfs_keys.push(key);
            }
        }

        // 1. Primary scan: Linux evdev (`/dev/input/event*`)
        for path in event_paths {
            if let Some(ref gp) = self.gamepad {
                if gp.path == path {
                    continue;
                }
            }

            let Some(fd) = Self::open_controller_nonblock(&path) else { continue };

            let mut name_buf = [0u8; 128];
            let r = unsafe { ioctl(fd, eviocgname(name_buf.len()), name_buf.as_mut_ptr()) };
            let name = if r > 0 {
                let end = name_buf.iter().position(|&b| b == 0).unwrap_or(name_buf.len());
                String::from_utf8_lossy(&name_buf[..end]).trim().to_string()
            } else {
                path.clone()
            };

            let mut ev_bits = [0u8; 4];
            let _ = unsafe { ioctl(fd, eviocgbit(0, ev_bits.len()), ev_bits.as_mut_ptr()) };
            let has_abs = (ev_bits[0] & (1 << EV_ABS)) != 0;
            let has_key = (ev_bits[0] & (1 << EV_KEY)) != 0;

            let lower = name.to_ascii_lowercase();
            let is_ignored = is_ignored_input_name(&lower);

            if has_abs && !is_ignored {
                let is_rc = is_rc_controller_name(&lower);
                let is_pad = is_gamepad_name(&lower);

                let mut abs_bits = [0u8; 8];
                let _ = unsafe { ioctl(fd, eviocgbit(EV_ABS as u32, abs_bits.len()), abs_bits.as_mut_ptr()) };
                let mut axes = [AxisCal::default(); ABS_MAX + 1];
                let mut stick_axes = 0i32;
                for code in 0..=ABS_MAX {
                    if (abs_bits[code / 8] & (1 << (code % 8))) != 0 {
                        let mut info = InputAbsInfo::default();
                        if unsafe { ioctl(fd, eviocgabs(code as u32), &mut info) } >= 0 {
                            let (min, max) = if info.maximum > info.minimum {
                                (info.minimum, info.maximum)
                            } else if info.maximum < info.minimum {
                                (info.maximum, info.minimum)
                            } else if is_rc || is_pad {
                                (-32768, 32767)
                            } else {
                                continue;
                            };
                            axes[code] = AxisCal {
                                present: true,
                                min,
                                max,
                                value: info.value,
                            };
                            if !is_hat_axis(code) {
                                stick_axes += 1;
                            }
                        }
                    }
                }

                if stick_axes >= 2 {
                    let mut id = InputId::default();
                    let _ = unsafe { ioctl(fd, eviocgid(), &mut id) };
                    let bustype = if id.bustype != 0 {
                        id.bustype
                    } else {
                        read_sysfs_bustype(&path)
                    };

                    if let Some(key) = sysfs_input_device_key(&path) {
                        evdev_sysfs_keys.push(key);
                    }

                    let score = score_controller(stick_axes, is_rc, is_pad, has_key, bustype, false);
                    candidates.push(Candidate {
                        score,
                        fd,
                        path,
                        name,
                        kind: if is_rc { ControllerKind::RcRadio } else { ControllerKind::Gamepad },
                        bustype,
                        axes,
                        joydev_axmap: None,
                    });
                    continue;
                }
            }

            if has_key && self.keyboards.is_empty() {
                if lower.contains("keyboard") || lower.contains("keypad") || lower.contains("tca8418") {
                    self.keyboards.push((fd, path));
                    continue;
                }
            }

            unsafe { close(fd) };
        }

        // 2. Fallback scan: Linux joydev (`/dev/input/js*`, world-readable MODE=0664 by default).
        //    Only used for controllers whose `/dev/input/event*` node could not be opened
        //    (e.g. missing uaccess ACL on USB RC radios) and deduplicated via sysfs.
        for path in js_paths {
            if let Some(ref gp) = self.gamepad {
                if gp.path == path {
                    continue;
                }
            }
            if let Some(key) = sysfs_input_device_key(&path) {
                if evdev_sysfs_keys.iter().any(|k| k == &key) {
                    continue;
                }
            }

            let Some(fd) = Self::open_nonblock(&path) else { continue };

            let mut name_buf = [0u8; 128];
            let r = unsafe { ioctl(fd, jsiocgname(name_buf.len()), name_buf.as_mut_ptr()) };
            let name = if r > 0 {
                let end = name_buf.iter().position(|&b| b == 0).unwrap_or(name_buf.len());
                String::from_utf8_lossy(&name_buf[..end]).trim().to_string()
            } else {
                path.clone()
            };

            let lower = name.to_ascii_lowercase();
            if is_ignored_input_name(&lower) {
                unsafe { close(fd) };
                continue;
            }

            let mut num_axes: u8 = 0;
            let mut num_btns: u8 = 0;
            let _ = unsafe { ioctl(fd, jsiocgaxes(), &mut num_axes) };
            let _ = unsafe { ioctl(fd, jsiocgbuttons(), &mut num_btns) };

            let mut axmap = [0u8; 64];
            for (i, slot) in axmap.iter_mut().enumerate() {
                *slot = i as u8;
            }
            let _ = unsafe { ioctl(fd, jsiocgaxmap(), axmap.as_mut_ptr()) };

            let mut axes = [AxisCal::default(); ABS_MAX + 1];
            let mut stick_axes = 0i32;
            for idx in 0..(num_axes as usize).min(axmap.len()) {
                let code = axmap[idx] as usize;
                if code <= ABS_MAX {
                    axes[code] = AxisCal {
                        present: true,
                        min: -32767,
                        max: 32767,
                        value: 0,
                    };
                    if !is_hat_axis(code) {
                        stick_axes += 1;
                    }
                }
            }

            if stick_axes >= 2 {
                let bustype = read_sysfs_bustype(&path);
                let is_rc = is_rc_controller_name(&lower);
                let is_pad = is_gamepad_name(&lower);
                let score = score_controller(stick_axes, is_rc, is_pad, num_btns > 0, bustype, true);
                candidates.push(Candidate {
                    score,
                    fd,
                    path,
                    name,
                    kind: if is_rc { ControllerKind::RcRadio } else { ControllerKind::Gamepad },
                    bustype,
                    axes,
                    joydev_axmap: Some(axmap),
                });
                continue;
            }

            unsafe { close(fd) };
        }

        // Track total live controller count (including currently active gamepad)
        // and remember discovered paths to detect newly hotplugged USB controllers.
        let active_count = usize::from(self.gamepad.is_some());
        self.candidate_count = candidates.len() + active_count;

        let mut current_paths: Vec<String> = Vec::with_capacity(self.candidate_count);
        if let Some(ref gp) = self.gamepad {
            current_paths.push(gp.path.clone());
        }
        for c in &candidates {
            current_paths.push(c.path.clone());
        }

        let spawn_candidate = |chosen: Candidate| -> GamepadDevice {
            if let Some(axmap) = chosen.joydev_axmap {
                GamepadDevice::spawn_joydev(
                    chosen.fd,
                    chosen.path,
                    chosen.name,
                    chosen.kind,
                    chosen.bustype,
                    chosen.axes,
                    axmap,
                )
            } else {
                GamepadDevice::spawn(
                    chosen.fd,
                    chosen.path,
                    chosen.name,
                    chosen.kind,
                    chosen.bustype,
                    chosen.axes,
                )
            }
        };

        if self.gamepad.is_none() && !candidates.is_empty() {
            candidates.sort_by(|a, b| b.score.cmp(&a.score).then_with(|| a.path.cmp(&b.path)));
            let pick = self.device_skip_idx % candidates.len();
            let chosen = candidates.swap_remove(pick);
            for c in candidates {
                unsafe { close(c.fd) };
            }
            self.gamepad = Some(spawn_candidate(chosen));
        } else if let Some(ref gp) = self.gamepad {
            // If currently on wireless/non-USB (e.g. Bluetooth) and a brand-new wired USB
            // controller was just plugged in, automatically switch to the wired USB device.
            let mut hotplug_usb_idx: Option<usize> = None;
            if gp.bustype != BUS_USB {
                candidates.sort_by(|a, b| b.score.cmp(&a.score).then_with(|| a.path.cmp(&b.path)));
                hotplug_usb_idx = candidates.iter().position(|c| {
                    c.bustype == BUS_USB && !self.known_controller_paths.iter().any(|p| p == &c.path)
                });
            }
            if let Some(idx) = hotplug_usb_idx {
                let chosen = candidates.swap_remove(idx);
                for c in candidates {
                    unsafe { close(c.fd) };
                }
                self.gamepad = Some(spawn_candidate(chosen));
            } else {
                for c in candidates {
                    unsafe { close(c.fd) };
                }
            }
        } else {
            for c in candidates {
                unsafe { close(c.fd) };
            }
            if !self.imu.is_available() && !self.imu.is_lite {
                let probed = ImuSensor::probe_default();
                if probed.is_available() {
                    self.imu = probed;
                }
            }
        }

        self.known_controller_paths = current_paths;
    }

    fn open_nonblock(path: &str) -> Option<i32> {
        let cpath = CString::new(path).ok()?;
        let fd = unsafe { open(cpath.as_ptr(), O_RDONLY | O_NONBLOCK) };
        if fd >= 0 { Some(fd) } else { None }
    }

    fn open_controller_nonblock(path: &str) -> Option<i32> {
        let cpath = CString::new(path).ok()?;
        let fd = unsafe { open(cpath.as_ptr(), O_RDWR | O_NONBLOCK) };
        if fd >= 0 {
            return Some(fd);
        }
        let fd = unsafe { open(cpath.as_ptr(), O_RDONLY | O_NONBLOCK) };
        if fd >= 0 { Some(fd) } else { None }
    }

    fn is_bound_button(cfg: &Config, code: u16) -> bool {
        matches!(cfg.aux_arm, AuxBinding::Button { code: c } if c == code)
            || matches!(cfg.aux_mode, AuxBinding::Button { code: c } if c == code)
            || matches!(cfg.aux_turtle, AuxBinding::Button { code: c } if c == code)
            || matches!(cfg.aux_respawn, AuxBinding::Button { code: c } if c == code)
    }

    /// Poll all input devices; call once per frame.
    pub fn poll(&mut self, dt: f32, in_menu: bool, cfg: &Config) {
        self.pending = MenuActions::default();
        self.kb_arm_toggle = false;
        self.kb_mode_toggle = false;
        self.kb_turtle_toggle = false;

        if (self.gamepad.is_none() || in_menu) && self.last_scan.elapsed() > Duration::from_millis(1500) {
            self.scan_devices();
        }

        let wizard_active = self.calib.is_some() || self.aux_wiz.is_some();

        // 1. Snapshot latest state from the dedicated background gamepad reader thread
        //    (zero syscalls on the 60 Hz render thread — evdev is drained continuously).
        let mut disconnect = false;
        if let Some(ref mut gp) = self.gamepad {
            gp.frame_btns_pressed.clear();
            gp.frame_btn_pressed = None;

            if let Ok(mut st) = gp.shared.lock() {
                gp.axes = st.axes;
                gp.keys_down = st.keys_down;
                gp.bt_stats = st.bt_stats;
                gp.frame_btns_pressed.extend(st.pressed_buttons.drain(..));
                disconnect = st.disconnected;
                // Drain hat edges without driving menu navigation (menus are keyboard-only).
                st.hat_up = false;
                st.hat_down = false;
                st.hat_left = false;
                st.hat_right = false;
            }

            if let Some(&last_btn) = gp.frame_btns_pressed.last() {
                gp.frame_btn_pressed = Some(last_btn);
                gp.last_btn_seen = Some(last_btn);
            }

            // Radio controller never drives menu navigation; only apply unbound flight shortcuts.
            if !in_menu && !wizard_active {
                for &code in &gp.frame_btns_pressed {
                    if !Self::is_bound_button(cfg, code) {
                        match code {
                            BTN_EAST | BTN_THUMB | BTN_START | BTN_MODE => self.pending.back = true,
                            BTN_SELECT | BTN_NORTH | BTN_TL => self.pending.respawn = true,
                            _ => {}
                        }
                    }
                }
            }
        }
        if disconnect {
            self.gamepad = None;
            self.calib = None;
            self.aux_wiz = None;
        }

        // 1b. Keep IMU background thread active only when no physical controller is connected and IMU is enabled.
        let use_imu = self.gamepad.is_none() && !self.imu_disabled;
        self.imu.set_active(use_imu);
        if use_imu {
            self.imu.poll();
        }

        // 2. Poll keyboards (batched reads)
        let mut kb_events: Vec<(u16, i32)> = Vec::new();
        let mut kb_buf = [InputEvent::default(); 32];
        let ev_size = std::mem::size_of::<InputEvent>();
        let kb_bytes = kb_buf.len() * ev_size;
        for (fd, _) in &self.keyboards {
            loop {
                let n = unsafe { read(*fd, kb_buf.as_mut_ptr() as *mut std::ffi::c_void, kb_bytes) };
                if n > 0 {
                    let count = (n as usize) / ev_size;
                    for ev in &kb_buf[..count] {
                        if ev.type_ == EV_KEY {
                            kb_events.push((ev.code, ev.value));
                        }
                    }
                    if count < kb_buf.len() {
                        break;
                    }
                } else {
                    break;
                }
            }
        }
        for (code, val) in kb_events {
            self.process_key_event(code, val, in_menu);
        }

        // CardputerZero long-Esc (>= 700ms) for clean exit to APPLaunch
        if let Some(t0) = self.esc_down_at {
            if !self.esc_long_fired && t0.elapsed() >= Duration::from_millis(700) {
                self.esc_long_fired = true;
                self.pending.exit_app = true;
            }
        }

        // Keyboard left-gimbal throttle (CardputerZero F/X, Arrows Up/Down, W/S, ;/.)
        if self.kb_l_up != 0 {
            self.kb_throttle = (self.kb_throttle + 1.1 * dt).min(1.0);
        } else if self.kb_l_down != 0 {
            self.kb_throttle = (self.kb_throttle - 1.75 * dt).max(0.0);
        }
    }

    /// Process a single Linux evdev keyboard event.
    ///
    /// Flight keyboard mapping (Mode 2):
    /// - Left Gimbal (Throttle / Yaw): CardputerZero arrow keys (`F`/`X`/`Z`/`C`, `Up`/`Down`/`Left`/`Right`)
    /// - Right Gimbal (Pitch / Roll): `K` (pitch forward), `N` (pitch back), `B` (roll left), `M` (roll right)
    /// - Flight shortcuts: `Space` = zero IMU, `I` = toggle IMU / keyboard-only, `E` = cycle flight mode,
    ///   `T` = turtle, `R` = respawn, `Q` = arm/disarm, `Tab` = drone workbench
    fn process_key_event(&mut self, code: u16, val: i32, in_menu: bool) {
        let pressed = val == 1;
        let repeat = val == 1 || val == 2;
        let held = val != 0;
        match code {
            KEY_LEFTSHIFT | KEY_RIGHTSHIFT => {
                self.kb_shift = held;
            }
            KEY_ESC => {
                if val == 1 {
                    self.esc_down_at = Some(Instant::now());
                    self.esc_long_fired = false;
                } else if val == 0 {
                    if !self.esc_long_fired && self.esc_down_at.is_some() {
                        self.pending.back = true;
                    }
                    self.esc_down_at = None;
                    self.esc_long_fired = false;
                }
            }
            // Left Gimbal Up (Throttle+ / IMU Climb) + Menu Up
            KEY_F => {
                set_dir_bit(&mut self.kb_l_up, 0, held);
                if repeat && in_menu { self.pending.up = true; }
            }
            KEY_UP => {
                set_dir_bit(&mut self.kb_l_up, 1, held);
                if repeat && in_menu { self.pending.up = true; }
            }
            // Left Gimbal Down (Throttle- / IMU Descend) + Menu Down
            KEY_X => {
                set_dir_bit(&mut self.kb_l_down, 0, held);
                if repeat && in_menu { self.pending.down = true; }
            }
            KEY_DOWN => {
                set_dir_bit(&mut self.kb_l_down, 1, held);
                if repeat && in_menu { self.pending.down = true; }
            }
            // Left Gimbal Left (Yaw Left) + Menu Left
            KEY_Z => {
                set_dir_bit(&mut self.kb_l_left, 0, held);
                if repeat && in_menu { self.pending.left = true; }
            }
            KEY_LEFT => {
                set_dir_bit(&mut self.kb_l_left, 1, held);
                if repeat && in_menu { self.pending.left = true; }
            }
            // Left Gimbal Right (Yaw Right) + Menu Right / Controller Calibrate
            KEY_C => {
                set_dir_bit(&mut self.kb_l_right, 0, held);
                if repeat && in_menu {
                    if pressed {
                        self.pending.calibrate = true;
                    }
                    self.pending.right = true;
                }
            }
            KEY_RIGHT => {
                set_dir_bit(&mut self.kb_l_right, 1, held);
                if repeat && in_menu { self.pending.right = true; }
            }
            // Right Gimbal: K (Pitch Forward), N (Pitch Back), B (Roll Left), M (Roll Right)
            KEY_K => {
                self.kb_r_up = held;
            }
            KEY_N => {
                self.kb_r_down = held;
                if pressed && in_menu { self.pending.next_device = true; }
            }
            KEY_B => {
                self.kb_r_left = held;
                if pressed && in_menu { self.pending.bind_aux = true; }
            }
            KEY_M => {
                self.kb_r_right = held;
            }
            // Menu / Flight utility keys
            KEY_ENTER | KEY_KPENTER => {
                if pressed { self.pending.select = true; }
            }
            KEY_SPACE => {
                if pressed {
                    if in_menu {
                        self.pending.select = true;
                    } else {
                        self.pending.recenter_imu = true;
                    }
                }
            }
            KEY_BACKSPACE => {
                if repeat && in_menu {
                    self.pending.backspace = true;
                    if pressed {
                        self.pending.back = true;
                    }
                } else if pressed {
                    self.pending.backspace = true;
                    self.pending.back = true;
                }
            }
            // Numeric typing in menus (manual rate entry on CardputerZero / USB keyboard)
            KEY_0 | KEY_KP0 if pressed && in_menu => self.pending.typed_char = Some('0'),
            KEY_1 | KEY_KP1 if pressed && in_menu => self.pending.typed_char = Some('1'),
            KEY_2 | KEY_KP2 if pressed && in_menu => self.pending.typed_char = Some('2'),
            KEY_3 | KEY_KP3 if pressed && in_menu => self.pending.typed_char = Some('3'),
            KEY_4 | KEY_KP4 if pressed && in_menu => self.pending.typed_char = Some('4'),
            KEY_5 | KEY_KP5 if pressed && in_menu => self.pending.typed_char = Some('5'),
            KEY_6 | KEY_KP6 if pressed && in_menu => self.pending.typed_char = Some('6'),
            KEY_7 | KEY_KP7 if pressed && in_menu => self.pending.typed_char = Some('7'),
            KEY_8 | KEY_KP8 if pressed && in_menu => self.pending.typed_char = Some('8'),
            KEY_9 | KEY_KP9 if pressed && in_menu => self.pending.typed_char = Some('9'),
            KEY_DOT | KEY_KPDOT if pressed && in_menu => self.pending.typed_char = Some('.'),
            KEY_R => {
                if pressed { self.pending.respawn = true; }
            }
            KEY_I => {
                if pressed && !in_menu {
                    self.pending.toggle_imu = true;
                }
            }
            KEY_Q => {
                if pressed && !in_menu {
                    self.kb_arm_toggle = true;
                }
            }
            KEY_TAB => {
                if in_menu {
                    if repeat {
                        if self.kb_shift {
                            self.pending.tab_prev = true;
                        } else {
                            self.pending.tab_next = true;
                        }
                    }
                } else if pressed {
                    self.pending.open_workbench = true;
                }
            }
            KEY_E => {
                if pressed {
                    if in_menu {
                        self.pending.export = true;
                    } else {
                        self.kb_mode_toggle = true;
                    }
                }
            }
            KEY_D => {
                if pressed && in_menu {
                    self.pending.delete = true;
                }
            }
            KEY_T => {
                if pressed && !in_menu { self.kb_turtle_toggle = true; }
            }
            _ => {}
        }
    }

    pub fn take_menu_actions(&mut self) -> MenuActions {
        let a = self.pending;
        self.pending = MenuActions::default();
        a
    }

    /// Evaluate bound radio AUX switches/buttons + keyboard flight shortcuts.
    pub fn aux_inputs(&self, cfg: &Config) -> AuxInputs {
        let mut out = AuxInputs {
            arm_toggle: self.kb_arm_toggle,
            mode_toggle: self.kb_mode_toggle,
            turtle_toggle: self.kb_turtle_toggle,
            ..AuxInputs::default()
        };

        let Some(ref gp) = self.gamepad else {
            return out;
        };

        let eval_axis = |code: u16, invert: bool| -> bool {
            let c = (code as usize).min(ABS_MAX);
            if !gp.axes[c].present {
                return false;
            }
            let v = gp.axes[c].raw_norm();
            if invert { v < -0.25 } else { v > 0.25 }
        };

        match cfg.aux_arm {
            AuxBinding::Axis { code, invert } => {
                let c = (code as usize).min(ABS_MAX);
                if gp.axes[c].present {
                    out.arm_aux_connected = true;
                    out.arm_switch = Some(eval_axis(code, invert));
                }
            }
            AuxBinding::Button { code } => {
                out.arm_aux_connected = true;
                if gp.was_btn_pressed(code) {
                    out.arm_toggle = true;
                }
            }
            AuxBinding::None => {}
        }

        match cfg.aux_mode {
            AuxBinding::Axis { code, invert } => {
                let c = (code as usize).min(ABS_MAX);
                if gp.axes[c].present {
                    let mut v = gp.axes[c].raw_norm();
                    if invert {
                        v = -v;
                    }
                    let fm = if v > 0.35 {
                        FlightMode::Angle
                    } else if v < -0.35 {
                        FlightMode::Acro
                    } else {
                        FlightMode::Horizon
                    };
                    out.mode_switch = Some(fm);
                }
            }
            AuxBinding::Button { code } => {
                if gp.was_btn_pressed(code) {
                    out.mode_toggle = true;
                }
            }
            AuxBinding::None => {}
        }

        match cfg.aux_turtle {
            AuxBinding::Axis { code, invert } => {
                let c = (code as usize).min(ABS_MAX);
                if gp.axes[c].present {
                    out.turtle_switch = Some(eval_axis(code, invert));
                }
            }
            AuxBinding::Button { code } => {
                // Works identically for both momentary (SD/SH) and latching (SA) radio buttons!
                out.turtle_switch = Some(gp.is_key_down(code));
            }
            AuxBinding::None => {}
        }

        match cfg.aux_respawn {
            AuxBinding::Axis { code, invert } => {
                let c = (code as usize).min(ABS_MAX);
                if gp.axes[c].present {
                    out.respawn_switch = Some(eval_axis(code, invert));
                }
            }
            AuxBinding::Button { code } => {
                if gp.was_btn_pressed(code) {
                    out.respawn_trigger = true;
                }
            }
            AuxBinding::None => {}
        }

        out
    }

    /// Auto-resolve (thr, yaw, pit, rol) axis codes and default Y-inversions for a controller.
    fn resolve_auto_axes(gp: &GamepadDevice) -> ([usize; 4], [bool; 4]) {
        let has = |c: u16| gp.axes[c as usize].present;

        if gp.kind == ControllerKind::RcRadio {
            let rol = ABS_X as usize;
            let pit = ABS_Y as usize;
            // EdgeTX USB & ExpressLRS BLE expose CH1-CH4 on X/Y/Z/RX (or RZ) and use
            // ABS_THROTTLE (6) / ABS_RUDDER (7) for CH7 (SC) and CH8 (SD / Crash Flip).
            // Prefer Z & RX so CH7/CH8 AUX switches are never shadowed by stick_axes;
            // fall back to ABS_THROTTLE / ABS_RUDDER only on legacy sim dongles lacking Z/RX.
            let thr = if has(ABS_Z) {
                ABS_Z as usize
            } else if has(ABS_THROTTLE) {
                ABS_THROTTLE as usize
            } else {
                ABS_Z as usize
            };
            let yaw = if has(ABS_RX) {
                ABS_RX as usize
            } else if has(ABS_RZ) {
                ABS_RZ as usize
            } else if has(ABS_RUDDER) {
                ABS_RUDDER as usize
            } else {
                ABS_RX as usize
            };
            return ([thr, yaw, pit, rol], [false, false, false, false]);
        }

        if has(ABS_X) && has(ABS_Y) && has(ABS_RX) && has(ABS_RY) {
            return (
                [ABS_Y as usize, ABS_X as usize, ABS_RY as usize, ABS_RX as usize],
                [true, false, true, false],
            );
        }

        if has(ABS_X) && has(ABS_Y) && has(ABS_Z) && has(ABS_RZ) {
            return (
                [ABS_Y as usize, ABS_X as usize, ABS_RZ as usize, ABS_Z as usize],
                [true, false, true, false],
            );
        }

        let mut found = [0usize; 4];
        let mut count = 0usize;
        for c in 0..=ABS_MAX {
            if gp.axes[c].present && !is_hat_axis(c) {
                found[count] = c;
                count += 1;
                if count == 4 {
                    break;
                }
            }
        }
        ([found[1], found[0], found[3], found[2]], [true, false, true, false])
    }

    /// Compute normalized FPV flight stick input from controller or keyboard fallback.
    pub fn flight_sticks(&self, cfg: &Config) -> StickInput {
        if let Some(ref gp) = self.gamepad {
            let (auto_codes, auto_inv) = Self::resolve_auto_axes(gp);
            let manual = cfg.axis_thr.is_some()
                || cfg.axis_yaw.is_some()
                || cfg.axis_pit.is_some()
                || cfg.axis_rol.is_some();

            let stick_dz = if gp.kind == ControllerKind::RcRadio { 0.005 } else { 0.03 };
            let thr_dz = match cfg.throttle_mode {
                ThrottleMode::RcFull => 0.0,
                ThrottleMode::GamepadCenter => stick_dz,
            };
            let swap_mode1 = !manual && cfg.stick_mode == StickMode::Mode1;
            let (thr_code, thr_dinv, pit_code, pit_dinv) = if swap_mode1 {
                (auto_codes[2], auto_inv[2], auto_codes[0], auto_inv[0])
            } else {
                (auto_codes[0], auto_inv[0], auto_codes[2], auto_inv[2])
            };

            let read_axis = |opt: Option<u16>, fallback: usize, default_inv: bool, user_inv: bool, dz: f32| -> f32 {
                let code = opt.map(|c| c as usize).unwrap_or(fallback).min(ABS_MAX);
                let mut v = gp.axes[code].norm_with_deadzone(dz);
                let inv = if manual { user_inv } else { default_inv ^ user_inv };
                if inv {
                    v = -v;
                }
                v
            };

            let raw_thr = read_axis(cfg.axis_thr, thr_code, thr_dinv, cfg.invert_throttle, thr_dz);
            let yaw = read_axis(cfg.axis_yaw, auto_codes[1], auto_inv[1], cfg.invert_yaw, stick_dz);
            let pitch = read_axis(cfg.axis_pit, pit_code, pit_dinv, cfg.invert_pitch, stick_dz);
            let roll = read_axis(cfg.axis_rol, auto_codes[3], auto_inv[3], cfg.invert_roll, stick_dz);

            let throttle = match cfg.throttle_mode {
                ThrottleMode::RcFull => clampf((raw_thr + 1.0) * 0.5, 0.0, 1.0),
                ThrottleMode::GamepadCenter => {
                    if raw_thr >= 0.0 {
                        0.34 + raw_thr * 0.66
                    } else {
                        (0.34 * (1.0 + raw_thr)).max(0.0)
                    }
                }
            };
            StickInput { throttle, yaw, pitch, roll }
        } else if self.imu.is_available() && !self.imu_disabled {
            // Simplified CardputerZero IMU flight:
            // - Left Gimbal (CardputerZero F/X/Z/C, Arrows, W/S/A/D): Climb/Descend + Yaw
            // - Right Gimbal: CardputerZero IMU Tilt (+ optional K/N/B/M keyboard override)
            let (imu_roll, imu_pitch) = self.imu.tilt_sticks();
            let kb_yaw = ((self.kb_l_right != 0) as i32 - (self.kb_l_left != 0) as i32) as f32 * 0.80;
            let kb_pitch = (self.kb_r_up as i32 - self.kb_r_down as i32) as f32 * 0.80;
            let kb_roll = (self.kb_r_right as i32 - self.kb_r_left as i32) as f32 * 0.80;
            let pitch = clampf(imu_pitch + kb_pitch, -1.0, 1.0);
            let roll = clampf(imu_roll + kb_roll, -1.0, 1.0);
            let yaw = clampf(kb_yaw + imu_roll * 0.60, -1.0, 1.0);
            let throttle = clampf(0.5 + 0.5 * self.imu_climb_cmd(), 0.0, 1.0);
            StickInput {
                throttle,
                yaw,
                pitch,
                roll,
            }
        } else {
            // Keyboard flight:
            // - Left Gimbal: CardputerZero arrow keys (F/X/Z/C, Arrows, ;/./,//, WASD) -> Throttle / Yaw
            // - Right Gimbal: K (pitch fwd), N (pitch back), B (roll left), M (roll right)
            let yaw = ((self.kb_l_right != 0) as i32 - (self.kb_l_left != 0) as i32) as f32 * 0.75;
            let pitch = (self.kb_r_up as i32 - self.kb_r_down as i32) as f32 * 0.75;
            let roll = (self.kb_r_right as i32 - self.kb_r_left as i32) as f32 * 0.75;
            StickInput {
                throttle: self.kb_throttle,
                yaw,
                pitch,
                roll,
            }
        }
    }
}

impl Drop for InputManager {
    fn drop(&mut self) {
        for (fd, _) in &self.keyboards {
            unsafe { close(*fd) };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_eviocgkey_bitmap_unpack_matches_set_key_bit() {
        let codes = [KEY_ESC, BTN_TRIGGER, BTN_SOUTH, BTN_NORTH, 0x2c0];
        let mut raw_bits = [0u8; MAX_KEY_CODE / 8];
        for &c in &codes {
            let idx = c as usize;
            raw_bits[idx / 8] |= 1u8 << (idx % 8);
        }
        let mut unpacked = [0u64; MAX_KEY_CODE / 64];
        unpack_key_bitmap(&raw_bits, &mut unpacked);

        let mut expected = [0u64; MAX_KEY_CODE / 64];
        for &c in &codes {
            set_key_bit(&mut expected, c, true);
        }
        assert_eq!(unpacked, expected);

        // Clearing one bit works cleanly
        set_key_bit(&mut unpacked, BTN_SOUTH, false);
        assert_eq!(
            (unpacked[BTN_SOUTH as usize / 64] & (1u64 << (BTN_SOUTH as usize % 64))),
            0
        );
        assert_ne!(
            (unpacked[BTN_TRIGGER as usize / 64] & (1u64 << (BTN_TRIGGER as usize % 64))),
            0
        );
    }

    #[test]
    fn test_control_source_and_launch_warning_logic() {
        use std::time::{SystemTime, UNIX_EPOCH};

        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let root = std::env::temp_dir().join(format!("stickzero_input_imu_{nanos}"));
        let dev = root.join("iio:device0");
        fs::create_dir_all(&dev).unwrap();
        fs::write(dev.join("name"), "bmi270\n").unwrap();
        fs::write(dev.join("in_accel_scale"), "0.001\n").unwrap();
        fs::write(dev.join("in_accel_x_raw"), "0\n").unwrap();
        fs::write(dev.join("in_accel_y_raw"), "0\n").unwrap();
        fs::write(dev.join("in_accel_z_raw"), "9810\n").unwrap();

        let cfg = Config::default();

        // 1. No controller + BMI270 IMU present -> ImuSimplified, no launch warning
        let mut mgr = InputManager::new();
        mgr.gamepad = None;
        mgr.imu = ImuSensor::probe_from_root(&root, false);
        assert_eq!(mgr.control_source(), FlightControlSource::ImuSimplified);
        assert!(!mgr.needs_controller_warning());
        assert_eq!(mgr.controller_name(), "CardputerZero IMU");

        // Simulate banking right + CardputerZero Up arrow (F) pressed
        mgr.imu.latest.roll_rad = 20.0_f32.to_radians();
        mgr.process_key_event(KEY_F, 1, false);
        let sticks = mgr.flight_sticks(&cfg);
        assert!(sticks.roll > 0.45, "roll={}", sticks.roll);
        assert!(sticks.yaw > 0.25, "coordinated bank-to-turn yaw={}", sticks.yaw);
        assert_eq!(mgr.imu_climb_cmd(), 1.0);
        assert_eq!(sticks.throttle, 1.0);

        // Space in flight triggers IMU recenter, not select
        mgr.process_key_event(KEY_SPACE, 1, false);
        let act = mgr.take_menu_actions();
        assert!(act.recenter_imu && !act.select);

        // 2. No controller + CardputerZero Lite -> None, launch warning required
        mgr.imu = ImuSensor::probe_from_root(&root, true);
        assert_eq!(mgr.control_source(), FlightControlSource::None);
        assert!(mgr.needs_controller_warning());
        assert!(mgr.is_cardputer_lite());

        // 3. No controller + no IMU -> None, launch warning required
        let empty = root.join("empty_iio");
        fs::create_dir_all(&empty).unwrap();
        mgr.imu = ImuSensor::probe_from_root(&empty, false);
        assert_eq!(mgr.control_source(), FlightControlSource::None);
        assert!(mgr.needs_controller_warning());
        assert!(!mgr.is_cardputer_lite());

        drop(mgr);
        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn test_cardputer_keyboard_gimbals_arrows_left_kbnm_right() {
        let cfg = Config::default();
        let mut mgr = InputManager::new();
        mgr.gamepad = None;
        mgr.imu = ImuSensor::probe_from_root(Path::new("/nonexistent_iio_dir"), false);

        // Left Gimbal: CardputerZero arrow keys F/X/Z/C and hardware Up/Down/Left/Right
        mgr.process_key_event(KEY_F, 1, false);
        mgr.kb_throttle = (mgr.kb_throttle + 0.5).min(1.0);
        mgr.process_key_event(KEY_C, 1, false); // Yaw right (must NOT trigger calibrate in flight!)
        assert!(!mgr.take_menu_actions().calibrate);
        let s1 = mgr.flight_sticks(&cfg);
        assert!(s1.throttle > 0.45);
        assert!(s1.yaw > 0.5, "C should yaw right, got {}", s1.yaw);

        mgr.process_key_event(KEY_C, 0, false);
        mgr.process_key_event(KEY_Z, 1, false); // Yaw left
        assert!(mgr.flight_sticks(&cfg).yaw < -0.5);
        mgr.process_key_event(KEY_Z, 0, false);
        mgr.process_key_event(KEY_F, 0, false);

        // Hardware arrow keys also drive Left Gimbal
        mgr.process_key_event(KEY_LEFT, 1, false);
        assert!(mgr.flight_sticks(&cfg).yaw < -0.5);
        mgr.process_key_event(KEY_LEFT, 0, false);
        mgr.process_key_event(KEY_RIGHT, 1, false);
        assert!(mgr.flight_sticks(&cfg).yaw > 0.5);
        mgr.process_key_event(KEY_RIGHT, 0, false);

        // Right Gimbal: K (pitch fwd), N (pitch back), B (roll left), M (roll right)
        mgr.process_key_event(KEY_K, 1, false);
        assert!(mgr.flight_sticks(&cfg).pitch > 0.5, "K should pitch forward");
        mgr.process_key_event(KEY_K, 0, false);

        mgr.process_key_event(KEY_N, 1, false);
        assert!(mgr.flight_sticks(&cfg).pitch < -0.5, "N should pitch back");
        assert!(!mgr.take_menu_actions().next_device);
        mgr.process_key_event(KEY_N, 0, false);

        mgr.process_key_event(KEY_B, 1, false);
        assert!(mgr.flight_sticks(&cfg).roll < -0.5, "B should roll left");
        assert!(!mgr.take_menu_actions().bind_aux);
        mgr.process_key_event(KEY_B, 0, false);

        mgr.process_key_event(KEY_M, 1, false);
        assert!(mgr.flight_sticks(&cfg).roll > 0.5, "M should roll right");
        assert!(!mgr.kb_mode_toggle, "M must roll right, not toggle flight mode");
        mgr.process_key_event(KEY_M, 0, false);
    }

    #[test]
    fn test_rc_radio_aux_wizard_binds_a4_a5_and_recovered_a7_sd() {
        let mut axes = [AxisCal::default(); ABS_MAX + 1];
        for c in 0..=7 {
            axes[c] = AxisCal {
                present: true,
                min: 0,
                max: 32767,
                value: if c >= 4 { 0 } else { 16384 }, // AUX switches resting LOW (-1.0)
            };
        }

        let gp = GamepadDevice {
            shared: Arc::new(Mutex::new(GamepadLiveState {
                axes,
                keys_down: [0u64; MAX_KEY_CODE / 64],
                pressed_buttons: Vec::new(),
                hat_up: false,
                hat_down: false,
                hat_left: false,
                hat_right: false,
                bt_stats: BtLinkStats::default(),
                disconnected: false,
            })),
            stop: Arc::new(AtomicBool::new(true)),
            reader: None,
            path: "/dev/input/event99".to_string(),
            name: "ExpressLRS Joystick".to_string(),
            kind: ControllerKind::RcRadio,
            bustype: BUS_BLUETOOTH,
            axes,
            keys_down: [0u64; MAX_KEY_CODE / 64],
            frame_btns_pressed: Vec::new(),
            frame_btn_pressed: None,
            last_btn_seen: None,
            bt_stats: BtLinkStats::default(),
        };

        // 1. Auto-axes on 8-ch ELRS/EdgeTX radio must pick CH1-4 (0..=3) and NEVER shadow CH7(6)/CH8(7)!
        let (auto_codes, _) = InputManager::resolve_auto_axes(&gp);
        assert_eq!(auto_codes, [ABS_Z as usize, ABS_RX as usize, ABS_Y as usize, ABS_X as usize]);
        assert!(!auto_codes.contains(&(ABS_THROTTLE as usize)));
        assert!(!auto_codes.contains(&(ABS_RUDDER as usize)));

        let mut cfg = Config::default();
        let mut mgr = InputManager::new();
        mgr.gamepad = Some(gp);
        assert!(mgr.is_bluetooth_controller());
        assert!(mgr.bt_link_stats().is_some());

        // 2. Live diagnostics string must include axis 7 (SD) even with 8 active axes
        let summary = mgr.raw_axes_summary();
        assert!(summary.contains("7:-1"), "expected axis 7 in summary, got: {summary}");

        // 3. AUX wizard binds SA (A4+), SB (A5+), and SD (A7+) cleanly!
        mgr.start_aux_wizard(&cfg);
        let past = Instant::now() - Duration::from_secs(1);

        // Step 0: ARM -> flip axis 4 HIGH
        mgr.aux_wiz.as_mut().unwrap().step_started = past;
        mgr.gamepad.as_mut().unwrap().axes[4].value = 32767;
        assert!(!mgr.update_aux_wizard(&mut cfg, false));
        assert_eq!(cfg.aux_arm.short_label(), "A4+");

        // Step 1: MODE -> flip axis 5 HIGH
        mgr.aux_wiz.as_mut().unwrap().step_started = past;
        mgr.gamepad.as_mut().unwrap().axes[5].value = 32767;
        assert!(!mgr.update_aux_wizard(&mut cfg, false));
        assert_eq!(cfg.aux_mode.short_label(), "A5+");

        // Step 2: CRASH FLIP (SD / AUX 4) -> flip recovered axis 7 HIGH
        mgr.aux_wiz.as_mut().unwrap().step_started = past;
        mgr.gamepad.as_mut().unwrap().axes[7].value = 32767;
        assert!(!mgr.update_aux_wizard(&mut cfg, false));
        assert_eq!(cfg.aux_turtle.short_label(), "A7+");

        // Step 3: Optional QUICK RESPAWN (SC / AUX 3) -> flip axis 6 HIGH
        mgr.aux_wiz.as_mut().unwrap().step_started = past;
        mgr.gamepad.as_mut().unwrap().axes[6].value = 32767;
        assert!(mgr.update_aux_wizard(&mut cfg, false));
        assert_eq!(cfg.aux_respawn.short_label(), "A6+");

        // 4. Live evaluation matches USB behavior identically (including respawn switch)
        let aux = mgr.aux_inputs(&cfg);
        assert!(aux.arm_aux_connected);
        assert_eq!(aux.arm_switch, Some(true));
        assert_eq!(aux.mode_switch, Some(FlightMode::Angle));
        assert_eq!(aux.turtle_switch, Some(true));
        assert_eq!(aux.respawn_switch, Some(true));
        assert!(!aux.respawn_trigger);

        mgr.gamepad.as_mut().unwrap().axes[7].value = 0;
        mgr.gamepad.as_mut().unwrap().axes[6].value = 0;
        let aux_low = mgr.aux_inputs(&cfg);
        assert_eq!(aux_low.turtle_switch, Some(false));
        assert_eq!(aux_low.respawn_switch, Some(false));

        // 5. EV_KEY button binding for Quick Respawn triggers edge press & counts as bound
        cfg.aux_respawn = AuxBinding::Button { code: BTN_SOUTH };
        assert!(InputManager::is_bound_button(&cfg, BTN_SOUTH));
        mgr.gamepad.as_mut().unwrap().frame_btns_pressed.push(BTN_SOUTH);
        assert!(mgr.aux_inputs(&cfg).respawn_trigger);
        mgr.gamepad.as_mut().unwrap().frame_btns_pressed.clear();
        assert!(!mgr.aux_inputs(&cfg).respawn_trigger);

        // 6. Skipping step 3 leaves optional Quick Respawn unbound (AuxBinding::None)
        mgr.start_aux_wizard(&cfg);
        for _ in 0..3 {
            assert!(!mgr.update_aux_wizard(&mut cfg, true));
        }
        assert!(mgr.update_aux_wizard(&mut cfg, true));
        assert_eq!(cfg.aux_respawn, AuxBinding::None);
    }

    #[test]
    fn test_bt_link_tracker_detects_flooding_and_burst_lag() {
        let t0 = Instant::now();
        let mut tr = BtLinkTracker::new(true, true, false);
        tr.window_start = t0;

        // 1. Clean 100 Hz BLE link (1 packet every 10 ms) -> healthy!
        for i in 1..=100 {
            tr.record(t0 + Duration::from_millis(i * 10), 1);
        }
        assert_eq!(tr.published.pkt_hz, 100);
        assert_eq!(tr.published.max_gap_ms, 10);
        assert_eq!(tr.published.max_burst, 1);
        assert!(tr.published.hidraw_direct);
        assert_eq!(tr.published.backend_tag(), "RAW");
        assert!(!tr.published.is_rate_too_high());
        assert!(!tr.published.is_bursty_lag());

        // Backend tags reflect active driver mode accurately
        assert_eq!(BtLinkStats { evdev_fuzz_cleared: true, ..Default::default() }.backend_tag(), "EV0");
        assert_eq!(BtLinkStats::default().backend_tag(), "EVD");
        assert_eq!(BtLinkStats { is_joydev: true, ..Default::default() }.backend_tag(), "JS");

        // 2. ExpressLRS left at 250 Hz -> rate_too_high warning fires!
        let t1 = t0 + Duration::from_millis(1000);
        for i in 1..=250 {
            tr.record(t1 + Duration::from_millis(i * 4), 1);
        }
        assert!(tr.published.pkt_hz >= 240, "got {}", tr.published.pkt_hz);
        assert!(tr.published.is_rate_too_high());

        // 3. Stalled BLE link catching up in 6-packet bursts after 80ms stall -> bursty_lag fires!
        let t2 = t1 + Duration::from_millis(1000);
        tr.record(t2 + Duration::from_millis(10), 1);
        tr.record(t2 + Duration::from_millis(90), 6); // 80ms stall + 6-pkt catch-up burst
        tr.record(t2 + Duration::from_millis(1010), 1);
        assert!(tr.published.max_gap_ms >= 80);
        assert!(tr.published.max_burst >= 6);
        assert!(tr.published.is_bursty_lag());
    }

    #[test]
    fn test_numeric_rate_typing_and_smooth_rc_deadzone() {
        // 1. Digit, numpad, decimal dot, keypad enter, and backspace decoding in menus
        let mut mgr = InputManager::new();
        mgr.gamepad = None;
        mgr.process_key_event(KEY_6, 1, true);
        assert_eq!(mgr.take_menu_actions().typed_char, Some('6'));
        mgr.process_key_event(KEY_KP5, 1, true);
        assert_eq!(mgr.take_menu_actions().typed_char, Some('5'));
        mgr.process_key_event(KEY_DOT, 1, true);
        assert_eq!(mgr.take_menu_actions().typed_char, Some('.'));
        mgr.process_key_event(KEY_KPENTER, 1, true);
        assert!(mgr.take_menu_actions().select);
        mgr.process_key_event(KEY_BACKSPACE, 1, true);
        let bk = mgr.take_menu_actions();
        assert!(bk.backspace && bk.back);

        // Digit presses outside menus do not emit typed_char
        mgr.process_key_event(KEY_5, 1, false);
        assert_eq!(mgr.take_menu_actions().typed_char, None);

        // 2. Smooth RC gimbal deadzone (0.5%) preserves fine 2% stick micro-movements
        //    that the old hard 4% deadband used to swallow completely.
        let ax = AxisCal {
            present: true,
            min: 0,
            max: 2048,
            value: 1044, // ~+1.95% off center
        };
        let rc_val = ax.norm_with_deadzone(0.005);
        assert!(rc_val > 0.01 && rc_val < 0.02, "expected smooth small deflection, got {rc_val}");
        assert_eq!(ax.norm_with_deadzone(0.03), 0.0); // Gamepad 3% deadzone still filters drift

        // Full-range RC throttle uses 0.0 deadzone so bottom/mid/top stay strictly linear
        let thr_mid = AxisCal {
            present: true,
            min: 0,
            max: 2048,
            value: 1044,
        };
        assert!((thr_mid.norm_with_deadzone(0.0) - thr_mid.raw_norm()).abs() < 1e-6);
    }

    #[test]
    fn test_usb_filtering_scoring_and_joydev_event_mapping() {
        // Word-boundary IMU filter must ignore BMI270/IMU sensors without blocking "Simulator" USB radios.
        assert!(is_ignored_input_name("bmi270 imu"));
        assert!(is_ignored_input_name("imu-sensor"));
        assert!(is_ignored_input_name("sony wireless controller motion sensors"));
        assert!(!is_ignored_input_name("edgetx radiomaster pocket joystick"));
        assert!(!is_ignored_input_name("fpv usb simulator"));
        assert!(!is_ignored_input_name("frsky simulator"));
        assert!(is_rc_controller_name("betafpv literadio 3"));

        // Wired USB controller must outrank an otherwise identical Bluetooth controller.
        let usb_score = score_controller(8, true, false, true, BUS_USB, false);
        let bt_score = score_controller(8, true, false, true, BUS_BLUETOOTH, false);
        assert!(usb_score > bt_score, "usb={usb_score} should beat bt={bt_score}");

        // Evdev outranks joydev for the same bus so evdev stays primary when readable.
        let usb_js_score = score_controller(8, true, false, true, BUS_USB, true);
        assert!(usb_score > usb_js_score);
        assert!(usb_js_score > bt_score);

        // Joydev fallback maps axis indices through axmap into evdev ABS_* slots.
        let mut axmap = [0u8; 64];
        for (i, slot) in axmap.iter_mut().enumerate() {
            *slot = i as u8;
        }
        axmap[6] = ABS_THROTTLE as u8;
        axmap[7] = ABS_RUDDER as u8;

        let mut axes = [AxisCal::default(); ABS_MAX + 1];
        let mut keys = [0u64; MAX_KEY_CODE / 64];
        let mut pressed = Vec::new();
        let (mut hu, mut hd, mut hl, mut hr) = (false, false, false, false);

        // Axis 7 (SD switch) full high via joydev -> ABS_RUDDER (7)
        assert!(apply_joydev_event(
            JsEvent { time: 0, value: 32767, type_: JS_EVENT_AXIS, number: 7 },
            &axmap,
            &mut axes,
            &mut keys,
            &mut pressed,
            &mut hu,
            &mut hd,
            &mut hl,
            &mut hr,
        ));
        assert!(axes[ABS_RUDDER as usize].present);
        assert!(axes[ABS_RUDDER as usize].raw_norm() > 0.99);

        // JS_EVENT_INIT button updates held bitset without firing a spurious edge press.
        assert!(apply_joydev_event(
            JsEvent { time: 0, value: 1, type_: JS_EVENT_BUTTON | JS_EVENT_INIT, number: 0 },
            &axmap,
            &mut axes,
            &mut keys,
            &mut pressed,
            &mut hu,
            &mut hd,
            &mut hl,
            &mut hr,
        ));
        assert!(pressed.is_empty());
        assert_ne!(keys[BTN_TRIGGER as usize / 64] & (1u64 << (BTN_TRIGGER as usize % 64)), 0);

        // Live button press records edge press for AUX wizard & menu select.
        assert!(apply_joydev_event(
            JsEvent { time: 10, value: 1, type_: JS_EVENT_BUTTON, number: 1 },
            &axmap,
            &mut axes,
            &mut keys,
            &mut pressed,
            &mut hu,
            &mut hd,
            &mut hl,
            &mut hr,
        ));
        assert_eq!(pressed, vec![BTN_THUMB]);
    }

    #[test]
    fn test_radio_controller_does_not_control_menus() {
        let cfg = Config::default();
        let mut mgr = InputManager::demo_radio_for_preview();
        // Prevent poll() from rescanning real host devices
        mgr.last_scan = Instant::now();

        if let Some(ref gp) = mgr.gamepad {
            let mut st = gp.shared.lock().unwrap();
            // Push pitch/roll sticks to extremes
            st.axes[0].value = 1000;
            st.axes[1].value = 1000;
            // Fire all hat edges and menu buttons
            st.hat_up = true;
            st.hat_down = true;
            st.hat_left = true;
            st.hat_right = true;
            st.pressed_buttons.extend_from_slice(&[
                BTN_SOUTH,
                BTN_TRIGGER,
                BTN_EAST,
                BTN_THUMB,
                BTN_START,
                BTN_MODE,
                BTN_TL,
                BTN_TR,
                BTN_SELECT,
                BTN_NORTH,
            ]);
        }

        mgr.poll(0.016, true, &cfg);
        let act = mgr.take_menu_actions();
        assert!(!act.up && !act.down && !act.left && !act.right, "radio must not navigate menus");
        assert!(!act.select && !act.back && !act.respawn, "radio must not confirm/back/respawn in menus");
        assert!(!act.tab_prev && !act.tab_next, "radio must not switch menu tabs");

        // Live button press telemetry must still be captured for AUX binder / diagnostics
        assert!(mgr.gamepad.as_ref().unwrap().frame_btn_pressed.is_some());

        // Keyboard menu navigation must still work normally
        mgr.process_key_event(KEY_ENTER, 1, true);
        let kb_act = mgr.take_menu_actions();
        assert!(kb_act.select);
    }

    #[test]
    fn test_imu_toggle_key_and_shift_tab_menu_actions() {
        let cfg = Config::default();
        let root = std::env::temp_dir().join(format!("sz_imu_toggle_{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        let dev = root.join("iio:device0");
        fs::create_dir_all(&dev).unwrap();
        fs::write(dev.join("name"), "bmi270\n").unwrap();
        fs::write(dev.join("in_accel_x_raw"), "0\n").unwrap();
        fs::write(dev.join("in_accel_y_raw"), "0\n").unwrap();
        fs::write(dev.join("in_accel_z_raw"), "16384\n").unwrap();
        fs::write(dev.join("in_accel_scale"), "0.00059855\n").unwrap();

        let mut mgr = InputManager::new();
        mgr.gamepad = None;
        mgr.imu = ImuSensor::probe_from_root(&root, false);
        assert_eq!(mgr.control_source(), FlightControlSource::ImuSimplified);

        // Pressing [I] while flying emits toggle_imu (not in menus)
        mgr.process_key_event(KEY_I, 1, true);
        assert!(!mgr.take_menu_actions().toggle_imu);
        mgr.process_key_event(KEY_I, 1, false);
        assert!(mgr.take_menu_actions().toggle_imu);

        // Toggling IMU off mid-air switches to Keyboard-only with hover throttle
        assert!(!mgr.toggle_imu_flight(true));
        assert!(mgr.is_imu_disabled());
        assert_eq!(mgr.control_source(), FlightControlSource::None);
        let st = mgr.flight_sticks(&cfg);
        assert!((st.throttle - 0.42).abs() < 0.02);

        // Toggling IMU back on restores ImuSimplified
        assert!(mgr.toggle_imu_flight(true));
        assert!(!mgr.is_imu_disabled());
        assert_eq!(mgr.control_source(), FlightControlSource::ImuSimplified);

        // Tab and Shift+Tab emit tab_next and tab_prev in menus
        mgr.process_key_event(KEY_TAB, 1, true);
        let a1 = mgr.take_menu_actions();
        assert!(a1.tab_next && !a1.tab_prev && !a1.open_workbench);
        mgr.process_key_event(KEY_LEFTSHIFT, 1, true);
        mgr.process_key_event(KEY_TAB, 1, true);
        mgr.process_key_event(KEY_LEFTSHIFT, 0, true);
        let a2 = mgr.take_menu_actions();
        assert!(a2.tab_prev && !a2.tab_next && !a2.open_workbench);

        // Outside menus (in flight): Tab opens Drone Workbench (does not toggle arm),
        // while [Q] toggles keyboard arm/disarm.
        mgr.kb_arm_toggle = false;
        mgr.process_key_event(KEY_TAB, 1, false);
        let a_wb = mgr.take_menu_actions();
        assert!(a_wb.open_workbench && !a_wb.tab_next && !a_wb.tab_prev);
        assert!(!mgr.aux_inputs(&cfg).arm_toggle);

        mgr.process_key_event(KEY_Q, 1, true);
        assert!(!mgr.aux_inputs(&cfg).arm_toggle, "[Q] in menus must not toggle arm");
        mgr.process_key_event(KEY_Q, 1, false);
        assert!(mgr.aux_inputs(&cfg).arm_toggle, "[Q] in flight must toggle arm/disarm");

        let _ = fs::remove_dir_all(&root);
    }
}
