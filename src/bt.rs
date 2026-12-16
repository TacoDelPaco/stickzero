//! Zero-dependency non-blocking BlueZ (`bluetoothctl`) scanner & connector for StickZero menus.
//!
//! Only ever runs while the user is actively scanning from the Controller screen (never during
//! the 60 Hz flight loop). Uses a background thread with `bluetoothctl` so:
//! - paired and newly-advertising Bluetooth controllers appear live on screen during the scan,
//! - the 60 FPS UI stays responsive with a smooth progress bar and countdown,
//! - users can pick a discovered/paired device and trigger trust/pair/connect directly, and
//! - `bluetoothctl scan off` is always issued when stopping or once a controller connects so
//!   BlueZ discovery never stalls the shared CYW4343x 2.4 GHz radio during flight.

use std::collections::HashSet;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Duration of an active BlueZ discovery window.
pub const BT_SCAN_DURATION_SECS: u64 = 8;
const POLL_STEP_MS: u64 = 450;
const CMD_TIMEOUT: Duration = Duration::from_secs(3);
const CONNECT_TIMEOUT: Duration = Duration::from_secs(12);

/// Current lifecycle state of a Bluetooth device shown in the Controller scan panel.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum BtDeviceState {
    /// Discovered during scan, not paired yet.
    Discovered,
    /// Already paired in BlueZ, currently disconnected.
    Paired,
    /// Actively trusting / pairing / connecting via `bluetoothctl`.
    Connecting,
    /// Connected in BlueZ, waiting for Linux `/dev/input` HID node to appear.
    ConnectedWaitingHid,
}

impl BtDeviceState {
    /// Compact 4-5 char status badge for the 320x170 Controller scan list.
    pub fn badge(self) -> &'static str {
        match self {
            Self::ConnectedWaitingHid => "HID..",
            Self::Connecting => "LINK.",
            Self::Paired => "PAIR",
            Self::Discovered => "NEW",
        }
    }

    fn sort_rank(self) -> u8 {
        match self {
            Self::ConnectedWaitingHid => 0,
            Self::Connecting => 1,
            Self::Paired => 2,
            Self::Discovered => 3,
        }
    }
}

/// One Bluetooth device entry in the Controller scan list.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BtDevice {
    pub mac: String,
    pub name: String,
    pub state: BtDeviceState,
    pub is_controller: bool,
}

/// Immutable UI snapshot read by the renderer on each menu frame.
#[derive(Clone, Debug, Default)]
pub struct BtScanUi {
    /// True while the BT/USB scan panel should be shown in the Controller right pane.
    pub active: bool,
    /// True while BlueZ active discovery is still running.
    pub scanning: bool,
    /// True while a background pair/connect attempt is running.
    pub connecting: bool,
    /// Whole seconds remaining in the current scan window (`0` when finished).
    pub remaining_secs: u8,
    /// Normalized scan progress `0.0..=1.0`.
    pub progress: f32,
    /// Discovered & paired Bluetooth devices sorted by relevance.
    pub devices: Vec<BtDevice>,
    /// Currently highlighted row index in `devices`.
    pub selected: usize,
    /// Short live status message shown under the device list.
    pub status: String,
    /// False if `bluetoothctl` is missing or cannot be executed.
    pub bt_available: bool,
}

#[derive(Default)]
struct SharedScan {
    scanning: bool,
    connecting: bool,
    scan_started: Option<Instant>,
    devices: Vec<BtDevice>,
    connecting_mac: Option<String>,
    status: String,
    bt_available: bool,
}

/// Manages background Bluetooth discovery and pairing/connection for the Controller screen.
pub struct BtScanner {
    active: bool,
    selected: usize,
    gen: Arc<AtomicU64>,
    cancel: Arc<AtomicBool>,
    shared: Arc<Mutex<SharedScan>>,
}

impl Default for BtScanner {
    fn default() -> Self {
        Self::new()
    }
}

impl BtScanner {
    pub fn new() -> Self {
        Self {
            active: false,
            selected: 0,
            gen: Arc::new(AtomicU64::new(0)),
            cancel: Arc::new(AtomicBool::new(false)),
            shared: Arc::new(Mutex::new(SharedScan {
                bt_available: true,
                ..SharedScan::default()
            })),
        }
    }

    #[inline]
    pub fn is_active(&self) -> bool {
        self.active
    }

    /// Start (or restart) an 8-second live Bluetooth discovery scan on a background thread.
    pub fn start_scan(&mut self) {
        self.active = true;
        self.selected = 0;

        // Cancel any previous worker and advance generation.
        self.cancel.store(true, Ordering::SeqCst);
        let my_gen = self.gen.fetch_add(1, Ordering::SeqCst) + 1;
        let my_cancel = Arc::new(AtomicBool::new(false));
        self.cancel = Arc::clone(&my_cancel);

        if let Ok(mut st) = self.shared.lock() {
            st.scanning = true;
            st.connecting = false;
            st.connecting_mac = None;
            st.scan_started = Some(Instant::now());
            st.status = "Scanning BT & USB...".to_string();
            st.bt_available = true;
        }

        let shared = Arc::clone(&self.shared);
        let gen_ref = Arc::clone(&self.gen);
        std::thread::spawn(move || {
            run_scan_worker(my_gen, gen_ref, my_cancel, shared);
        });
    }

    /// Trigger trust + pair (if needed) + connect for the currently selected Bluetooth device.
    pub fn connect_selected(&mut self) -> bool {
        let target = {
            let Ok(st) = self.shared.lock() else { return false };
            if st.connecting || st.devices.is_empty() {
                return false;
            }
            let idx = self.selected.min(st.devices.len() - 1);
            st.devices[idx].clone()
        };

        // Stop discovery first so pairing/connecting doesn't fight 2.4 GHz scan windows.
        self.cancel.store(true, Ordering::SeqCst);
        let my_gen = self.gen.fetch_add(1, Ordering::SeqCst) + 1;
        let my_cancel = Arc::new(AtomicBool::new(false));
        self.cancel = Arc::clone(&my_cancel);

        if let Ok(mut st) = self.shared.lock() {
            st.scanning = false;
            st.connecting = true;
            st.connecting_mac = Some(target.mac.clone());
            for d in &mut st.devices {
                if d.mac == target.mac {
                    d.state = BtDeviceState::Connecting;
                }
            }
            let short: String = target.name.chars().take(16).collect();
            st.status = format!("Linking {short}...");
        }

        let shared = Arc::clone(&self.shared);
        let gen_ref = Arc::clone(&self.gen);
        std::thread::spawn(move || {
            run_connect_worker(my_gen, gen_ref, my_cancel, shared, target);
        });
        true
    }

    /// Move selection cursor up/down in the discovered device list.
    pub fn move_selection(&mut self, delta: i32) {
        let len = self.shared.lock().map(|s| s.devices.len()).unwrap_or(0);
        if len == 0 {
            self.selected = 0;
            return;
        }
        let cur = self.selected.min(len - 1) as i32;
        self.selected = (cur + delta).rem_euclid(len as i32) as usize;
    }

    /// Stop any active scan, issue `bluetoothctl scan off` off-thread, and close the scan panel.
    pub fn stop_and_close(&mut self) {
        let was_active = self.active;
        self.active = false;
        self.selected = 0;
        self.cancel.store(true, Ordering::SeqCst);
        self.gen.fetch_add(1, Ordering::SeqCst);

        if let Ok(mut st) = self.shared.lock() {
            st.scanning = false;
            st.connecting = false;
            st.connecting_mac = None;
        }

        if was_active {
            std::thread::spawn(|| {
                let _ = run_cmd_timeout("bluetoothctl", &["scan", "off"], Duration::from_secs(2));
            });
        }
    }

    /// Snapshot current UI state for rendering on the Controller screen.
    pub fn ui(&mut self) -> BtScanUi {
        if !self.active {
            return BtScanUi::default();
        }
        let Ok(st) = self.shared.lock() else {
            return BtScanUi {
                active: true,
                status: "Scanning...".to_string(),
                bt_available: true,
                ..BtScanUi::default()
            };
        };

        if !st.devices.is_empty() && self.selected >= st.devices.len() {
            self.selected = st.devices.len() - 1;
        }

        let (progress, remaining_secs) = if st.scanning {
            if let Some(started) = st.scan_started {
                let elapsed = started.elapsed().as_secs_f32();
                let total = BT_SCAN_DURATION_SECS as f32;
                let frac = (elapsed / total).clamp(0.0, 1.0);
                let rem = (total - elapsed).ceil().clamp(0.0, total) as u8;
                (frac, rem)
            } else {
                (0.0, BT_SCAN_DURATION_SECS as u8)
            }
        } else {
            (1.0, 0)
        };

        BtScanUi {
            active: true,
            scanning: st.scanning,
            connecting: st.connecting,
            remaining_secs,
            progress,
            devices: st.devices.clone(),
            selected: self.selected,
            status: st.status.clone(),
            bt_available: st.bt_available,
        }
    }
}

fn is_stale(my_gen: u64, gen_ref: &AtomicU64, cancel: &AtomicBool) -> bool {
    cancel.load(Ordering::Relaxed) || gen_ref.load(Ordering::Relaxed) != my_gen
}

fn run_scan_worker(
    my_gen: u64,
    gen_ref: Arc<AtomicU64>,
    cancel: Arc<AtomicBool>,
    shared: Arc<Mutex<SharedScan>>,
) {
    // 1. Verify bluetoothctl is available and power on adapter (best-effort).
    if run_cmd_timeout("bluetoothctl", &["--version"], CMD_TIMEOUT).is_none() {
        if !is_stale(my_gen, &gen_ref, &cancel) {
            if let Ok(mut st) = shared.lock() {
                st.scanning = false;
                st.bt_available = false;
                st.status = "No bluetoothctl (USB scan only)".to_string();
            }
        }
        return;
    }

    let _ = run_cmd_timeout("bluetoothctl", &["power", "on"], Duration::from_secs(2));

    // 2. Immediately publish already-paired / known BlueZ devices so the user sees them right away.
    publish_bt_devices(my_gen, &gen_ref, &cancel, &shared, true);
    if is_stale(my_gen, &gen_ref, &cancel) {
        return;
    }

    // 3. Start timed active discovery in a child process (`bluetoothctl --timeout 8 scan on`).
    let timeout_arg = BT_SCAN_DURATION_SECS.to_string();
    let mut scan_child: Option<Child> = Command::new("bluetoothctl")
        .args(["--timeout", &timeout_arg, "scan", "on"])
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .ok();

    let deadline = Instant::now() + Duration::from_secs(BT_SCAN_DURATION_SECS);
    while Instant::now() < deadline && !is_stale(my_gen, &gen_ref, &cancel) {
        // Sleep in short slices so Esc cancellation is snappy.
        let slice_end = Instant::now() + Duration::from_millis(POLL_STEP_MS);
        while Instant::now() < slice_end && !is_stale(my_gen, &gen_ref, &cancel) {
            std::thread::sleep(Duration::from_millis(80));
        }
        if is_stale(my_gen, &gen_ref, &cancel) {
            break;
        }
        publish_bt_devices(my_gen, &gen_ref, &cancel, &shared, true);

        if let Some(ref mut child) = scan_child {
            if let Ok(Some(_)) = child.try_wait() {
                scan_child = None;
            }
        }
    }

    // Clean up discovery child and ensure scan is turned off on CYW4343x.
    if let Some(mut child) = scan_child {
        let _ = child.kill();
        let _ = child.wait();
    }
    let _ = run_cmd_timeout("bluetoothctl", &["scan", "off"], Duration::from_secs(2));

    if !is_stale(my_gen, &gen_ref, &cancel) {
        publish_bt_devices(my_gen, &gen_ref, &cancel, &shared, false);
    }
}

fn publish_bt_devices(
    my_gen: u64,
    gen_ref: &AtomicU64,
    cancel: &AtomicBool,
    shared: &Arc<Mutex<SharedScan>>,
    still_scanning: bool,
) {
    let all_out = run_cmd_timeout("bluetoothctl", &["devices"], CMD_TIMEOUT).unwrap_or_default();
    let paired_out = run_cmd_timeout("bluetoothctl", &["devices", "Paired"], CMD_TIMEOUT)
        .filter(|s| !s.contains("Invalid argument"))
        .or_else(|| run_cmd_timeout("bluetoothctl", &["paired-devices"], CMD_TIMEOUT))
        .unwrap_or_default();
    let conn_out = run_cmd_timeout("bluetoothctl", &["devices", "Connected"], CMD_TIMEOUT)
        .filter(|s| !s.contains("Invalid argument"))
        .unwrap_or_default();

    if is_stale(my_gen, gen_ref, cancel) {
        return;
    }

    let connecting_mac = shared.lock().ok().and_then(|s| s.connecting_mac.clone());
    let devices = build_device_list(&all_out, &paired_out, &conn_out, connecting_mac.as_deref());

    if let Ok(mut st) = shared.lock() {
        if is_stale(my_gen, gen_ref, cancel) {
            return;
        }
        st.scanning = still_scanning;
        let has_waiting = devices.iter().any(|d| d.state == BtDeviceState::ConnectedWaitingHid);
        st.status = if has_waiting {
            "BT linked! Waiting for HID...".to_string()
        } else if still_scanning {
            if devices.is_empty() {
                "Scanning BT & USB...".to_string()
            } else {
                format!("Found {} - [Ent] Connect", devices.len())
            }
        } else if devices.is_empty() {
            "No BT devices - [Ent] Rescan".to_string()
        } else {
            format!("{} BT device(s) - [Ent] Link", devices.len())
        };
        st.devices = devices;
    }
}

fn run_connect_worker(
    my_gen: u64,
    gen_ref: Arc<AtomicU64>,
    cancel: Arc<AtomicBool>,
    shared: Arc<Mutex<SharedScan>>,
    target: BtDevice,
) {
    let _ = run_cmd_timeout("bluetoothctl", &["scan", "off"], Duration::from_secs(2));
    if is_stale(my_gen, &gen_ref, &cancel) {
        return;
    }

    let _ = run_cmd_timeout("bluetoothctl", &["trust", &target.mac], Duration::from_secs(4));
    if is_stale(my_gen, &gen_ref, &cancel) {
        return;
    }

    if target.state == BtDeviceState::Discovered {
        if let Ok(mut st) = shared.lock() {
            let short: String = target.name.chars().take(16).collect();
            st.status = format!("Pairing {short}...");
        }
        let _ = run_cmd_timeout("bluetoothctl", &["pair", &target.mac], CONNECT_TIMEOUT);
    }

    if is_stale(my_gen, &gen_ref, &cancel) {
        return;
    }

    if let Ok(mut st) = shared.lock() {
        let short: String = target.name.chars().take(16).collect();
        st.status = format!("Connecting {short}...");
    }

    let out = run_cmd_timeout("bluetoothctl", &["connect", &target.mac], CONNECT_TIMEOUT);
    let ok = out
        .as_deref()
        .map(|s| {
            let lower = strip_ansi(s).to_ascii_lowercase();
            lower.contains("connection successful") || lower.contains("already connected")
        })
        .unwrap_or(false);

    if is_stale(my_gen, &gen_ref, &cancel) {
        return;
    }

    if let Ok(mut st) = shared.lock() {
        st.connecting = false;
        st.connecting_mac = None;
        for d in &mut st.devices {
            if d.mac == target.mac {
                d.state = if ok {
                    BtDeviceState::ConnectedWaitingHid
                } else {
                    target.state
                };
            }
        }
        st.status = if ok {
            "Linked! Waiting for HID...".to_string()
        } else {
            "Link failed - retry [Ent]".to_string()
        };
    }
}

/// Run a command with a hard wall-clock timeout and return combined stdout+stderr if spawned.
fn run_cmd_timeout(bin: &str, args: &[&str], timeout: Duration) -> Option<String> {
    let mut child = Command::new(bin)
        .args(args)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .ok()?;

    let deadline = Instant::now() + timeout;
    loop {
        match child.try_wait() {
            Ok(Some(_)) => {
                let out = child.wait_with_output().ok()?;
                let mut combined = String::from_utf8_lossy(&out.stdout).into_owned();
                if !out.stderr.is_empty() {
                    if !combined.is_empty() && !combined.ends_with('\n') {
                        combined.push('\n');
                    }
                    combined.push_str(&String::from_utf8_lossy(&out.stderr));
                }
                return Some(combined);
            }
            Ok(None) => {
                if Instant::now() >= deadline {
                    let _ = child.kill();
                    let _ = child.wait();
                    return None;
                }
                std::thread::sleep(Duration::from_millis(30));
            }
            Err(_) => {
                let _ = child.kill();
                let _ = child.wait();
                return None;
            }
        }
    }
}

/// Strip ANSI CSI escape sequences (e.g. `\x1b[0;92m`, `\x1b[K`) emitted by `bluetoothctl`.
pub fn strip_ansi(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    let mut chars = input.chars().peekable();
    while let Some(c) = chars.next() {
        if c == '\x1b' {
            if matches!(chars.peek(), Some('[')) {
                let _ = chars.next();
                for ch in chars.by_ref() {
                    if ('@'..='~').contains(&ch) {
                        break;
                    }
                }
            }
        } else if c != '\r' {
            out.push(c);
        }
    }
    out
}

/// Parse `bluetoothctl devices` output into `(MAC, Name)` pairs.
pub fn parse_bluetoothctl_devices(output: &str) -> Vec<(String, String)> {
    let clean = strip_ansi(output);
    let mut result = Vec::new();
    for line in clean.lines() {
        let trimmed = line.trim();
        let Some(idx) = trimmed.find("Device ") else { continue };
        let rest = &trimmed[idx + "Device ".len()..];
        let mut parts = rest.splitn(2, ' ');
        let Some(mac_raw) = parts.next() else { continue };
        if !is_mac_address(mac_raw) {
            continue;
        }
        let mac = mac_raw.to_ascii_uppercase();
        let name = parts.next().unwrap_or("").trim().to_string();
        if !result.iter().any(|(m, _)| m == &mac) {
            result.push((mac, name));
        }
    }
    result
}

/// True when `s` looks like a standard 6-byte colon-separated Bluetooth MAC (`AA:BB:CC:DD:EE:FF`).
pub fn is_mac_address(s: &str) -> bool {
    let bytes = s.as_bytes();
    if bytes.len() != 17 {
        return false;
    }
    for (i, &b) in bytes.iter().enumerate() {
        if i % 3 == 2 {
            if b != b':' {
                return false;
            }
        } else if !b.is_ascii_hexdigit() {
            return false;
        }
    }
    true
}

/// True when a Bluetooth device name is just its raw MAC address (`AA-BB-CC-DD-EE-FF` or empty).
pub fn is_unnamed_mac_alias(mac: &str, name: &str) -> bool {
    let t = name.trim();
    if t.is_empty() {
        return true;
    }
    let norm_name: String = t
        .chars()
        .filter(|c| c.is_ascii_hexdigit())
        .map(|c| c.to_ascii_uppercase())
        .collect();
    let norm_mac: String = mac
        .chars()
        .filter(|c| c.is_ascii_hexdigit())
        .map(|c| c.to_ascii_uppercase())
        .collect();
    !norm_mac.is_empty() && norm_name == norm_mac
}

/// True when a Bluetooth device name matches an FPV RC radio or gamepad controller.
pub fn is_likely_bt_controller(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    lower.contains("elrs")
        || lower.contains("expresslrs")
        || lower.contains("radiomaster")
        || lower.contains("edgetx")
        || lower.contains("opentx")
        || lower.contains("tx16")
        || lower.contains("pocket")
        || lower.contains("boxer")
        || lower.contains("zorro")
        || lower.contains("jumper")
        || lower.contains("tbs")
        || lower.contains("frsky")
        || lower.contains("betafpv")
        || lower.contains("literadio")
        || lower.contains("flysky")
        || lower.contains("xbox")
        || lower.contains("playstation")
        || lower.contains("dualsense")
        || lower.contains("dualshock")
        || lower.contains("wireless controller")
        || lower.contains("pro controller")
        || lower.contains("joy-con")
        || lower.contains("8bitdo")
        || lower.contains("gamepad")
        || lower.contains("joystick")
        || lower.contains("controller")
}

/// Merge `devices`, `devices Paired`, and `devices Connected` outputs into a sorted UI list.
pub fn build_device_list(
    all_out: &str,
    paired_out: &str,
    conn_out: &str,
    connecting_mac: Option<&str>,
) -> Vec<BtDevice> {
    let paired_macs: HashSet<String> = parse_bluetoothctl_devices(paired_out)
        .into_iter()
        .map(|(m, _)| m)
        .collect();
    let conn_macs: HashSet<String> = parse_bluetoothctl_devices(conn_out)
        .into_iter()
        .map(|(m, _)| m)
        .collect();

    // Combine all known sources (some BlueZ versions omit paired devices until refreshed).
    let mut raw = parse_bluetoothctl_devices(all_out);
    for (mac, name) in parse_bluetoothctl_devices(paired_out)
        .into_iter()
        .chain(parse_bluetoothctl_devices(conn_out))
    {
        if !raw.iter().any(|(m, _)| m == &mac) {
            raw.push((mac, name));
        }
    }

    let mut devices: Vec<BtDevice> = raw
        .into_iter()
        .filter_map(|(mac, name)| {
            let is_paired = paired_macs.contains(&mac);
            let is_conn = conn_macs.contains(&mac);
            let is_linking = connecting_mac.map(|m| m.eq_ignore_ascii_case(&mac)).unwrap_or(false);

            // Drop unnamed random BLE MAC-only spam unless already paired/connected/linking.
            if !is_paired && !is_conn && !is_linking && is_unnamed_mac_alias(&mac, &name) {
                return None;
            }

            let display_name = if is_unnamed_mac_alias(&mac, &name) {
                mac.clone()
            } else {
                name
            };
            let is_controller = is_likely_bt_controller(&display_name);
            let state = if is_linking {
                BtDeviceState::Connecting
            } else if is_conn {
                BtDeviceState::ConnectedWaitingHid
            } else if is_paired {
                BtDeviceState::Paired
            } else {
                BtDeviceState::Discovered
            };
            Some(BtDevice {
                mac,
                name: display_name,
                state,
                is_controller,
            })
        })
        .collect();

    devices.sort_by(|a, b| {
        a.state
            .sort_rank()
            .cmp(&b.state.sort_rank())
            .then_with(|| b.is_controller.cmp(&a.is_controller))
            .then_with(|| a.name.to_ascii_lowercase().cmp(&b.name.to_ascii_lowercase()))
    });
    devices
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn strip_ansi_removes_color_and_clear_codes() {
        let raw = "\x1b[0;92m[NEW]\x1b[0m Device AA:BB:CC:DD:EE:FF ELRS Joystick\r\n";
        assert_eq!(strip_ansi(raw), "[NEW] Device AA:BB:CC:DD:EE:FF ELRS Joystick\n");
    }

    #[test]
    fn parse_and_sort_bt_devices_filters_mac_spam_and_prioritizes_controllers() {
        let all = "\
Device 11:22:33:44:55:66 11-22-33-44-55-66
Device AA:BB:CC:DD:EE:01 Kitchen Speaker
Device AA:BB:CC:DD:EE:02 ExpressLRS Joystick
Device AA:BB:CC:DD:EE:03 Xbox Wireless Controller
Device AA:BB:CC:DD:EE:04 ELRS Joystick
";
        let paired = "\
Device AA:BB:CC:DD:EE:02 ExpressLRS Joystick
Device AA:BB:CC:DD:EE:01 Kitchen Speaker
";
        let conn = "Device AA:BB:CC:DD:EE:04 ELRS Joystick\n";

        let list = build_device_list(all, paired, conn, None);
        assert_eq!(list.len(), 4, "unnamed MAC-only BLE spam should be filtered out");
        assert_eq!(list[0].name, "ELRS Joystick");
        assert_eq!(list[0].state, BtDeviceState::ConnectedWaitingHid);
        assert_eq!(list[1].name, "ExpressLRS Joystick");
        assert_eq!(list[1].state, BtDeviceState::Paired);
        assert_eq!(list[2].name, "Kitchen Speaker");
        assert_eq!(list[2].state, BtDeviceState::Paired);
        assert_eq!(list[3].name, "Xbox Wireless Controller");
        assert_eq!(list[3].state, BtDeviceState::Discovered);
        assert!(list[3].is_controller);
    }

    #[test]
    fn connecting_device_preserves_connecting_state() {
        let all = "Device AA:BB:CC:DD:EE:02 ExpressLRS Joystick\n";
        let list = build_device_list(all, all, "", Some("aa:bb:cc:dd:ee:02"));
        assert_eq!(list.len(), 1);
        assert_eq!(list[0].state, BtDeviceState::Connecting);
        assert_eq!(list[0].state.badge(), "LINK.");
    }
}
