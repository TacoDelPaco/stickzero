//! Zero-dependency CardputerZero Wi-Fi radio control.
//!
//! The CardputerZero (Raspberry Pi CM0) shares one 2.4 GHz CYW4343x radio between Wi-Fi and
//! Bluetooth. While Wi-Fi is associated/scanning, the chip time-slices the antenna and BLE HID
//! reports from an ExpressLRS radio arrive in delayed bursts (e.g. `BT:67Hz GAP:285ms`).
//! Turning Wi-Fi off removes that coexistence penalty completely.
//!
//! This module:
//! - reads the Wi-Fi state straight from sysfs (`/sys/class/rfkill`, `/sys/class/net`) with zero
//!   process spawns (microseconds; only polled from menus, never from the 60 Hz flight loop),
//! - toggles Wi-Fi on a detached background thread (sysfs `soft` write → `rfkill` → `nmcli` →
//!   `sudo -n rfkill`) so menus & flight never stall,
//! - implements "BT Auto-WiFi": pause Wi-Fi for the duration of a Bluetooth flight session and
//!   restore it afterwards — but only if StickZero was the one that paused it. A marker file
//!   guarantees Wi-Fi is restored on the next launch even after a hard kill / power loss.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const RFKILL_ROOT: &str = "/sys/class/rfkill";
const NET_ROOT: &str = "/sys/class/net";
const IFF_UP: u32 = 0x1;
const PROBE_INTERVAL: Duration = Duration::from_millis(1500);
/// How long the UI trusts an optimistic (pending) target before falling back to sysfs.
const PENDING_TIMEOUT: Duration = Duration::from_secs(6);
const CMD_TIMEOUT: Duration = Duration::from_millis(2500);

const DESIRED_NONE: u8 = 0;
const DESIRED_OFF: u8 = 1;
const DESIRED_ON: u8 = 2;

/// Snapshot of the Wi-Fi radio for menus (Controller screen & Settings -> System).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct WifiUi {
    /// `Some(true)` = Wi-Fi on, `Some(false)` = off, `None` = no Wi-Fi radio found.
    pub state: Option<bool>,
    /// True while StickZero has auto-paused Wi-Fi for a Bluetooth flight session.
    pub auto_paused: bool,
    /// True while a background toggle is still being applied.
    pub busy: bool,
}

/// Reads the Wi-Fi radio state from sysfs roots (parameterised for unit tests).
///
/// - Any `rfkill*` entry of `type == wlan` that is neither soft- nor hard-blocked => `Some(true)`.
/// - Only blocked `wlan` rfkill entries => `Some(false)`.
/// - No rfkill `wlan` entry: falls back to `wlan*` interface `IFF_UP` flag.
/// - No wireless hardware at all => `None`.
pub fn probe_wifi_enabled_from(rfkill_root: &Path, net_root: &Path) -> Option<bool> {
    let mut found_rfkill = false;
    if let Ok(entries) = fs::read_dir(rfkill_root) {
        for e in entries.flatten() {
            let dir = e.path();
            if read_trim(&dir.join("type")).as_deref() != Some("wlan") {
                continue;
            }
            found_rfkill = true;
            let soft = read_trim(&dir.join("soft")).unwrap_or_else(|| "0".into());
            let hard = read_trim(&dir.join("hard")).unwrap_or_else(|| "0".into());
            if soft == "0" && hard == "0" {
                return Some(true);
            }
        }
    }
    if found_rfkill {
        return Some(false);
    }
    let iface = find_wlan_iface(net_root)?;
    let flags = read_trim(&net_root.join(&iface).join("flags"))?;
    let flags = u32::from_str_radix(flags.trim_start_matches("0x"), 16).ok()?;
    Some(flags & IFF_UP != 0)
}

fn read_trim(p: &Path) -> Option<String> {
    fs::read_to_string(p).ok().map(|s| s.trim().to_string())
}

fn find_wlan_iface(net_root: &Path) -> Option<String> {
    let entries = fs::read_dir(net_root).ok()?;
    let mut names: Vec<String> = entries
        .flatten()
        .filter_map(|e| {
            let name = e.file_name().to_string_lossy().into_owned();
            let p = e.path();
            if name.starts_with("wlan") || p.join("wireless").exists() || p.join("phy80211").exists() {
                Some(name)
            } else {
                None
            }
        })
        .collect();
    names.sort();
    names.into_iter().next()
}

/// Writes the rfkill `soft` flag on every `wlan` entry. Returns true if any write succeeded.
fn write_rfkill_soft(rfkill_root: &Path, enable: bool) -> bool {
    let mut ok = false;
    if let Ok(entries) = fs::read_dir(rfkill_root) {
        for e in entries.flatten() {
            let dir = e.path();
            if read_trim(&dir.join("type")).as_deref() == Some("wlan")
                && fs::write(dir.join("soft"), if enable { "0\n" } else { "1\n" }).is_ok()
            {
                ok = true;
            }
        }
    }
    ok
}

/// Runs a command with all stdio nulled and a hard timeout so a stuck helper never hangs StickZero.
fn run_quiet(prog: &str, args: &[&str]) -> bool {
    let child = Command::new(prog)
        .args(args)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn();
    let mut child = match child {
        Ok(c) => c,
        Err(_) => return false,
    };
    let t0 = Instant::now();
    loop {
        match child.try_wait() {
            Ok(Some(status)) => return status.success(),
            Ok(None) if t0.elapsed() < CMD_TIMEOUT => std::thread::sleep(Duration::from_millis(15)),
            _ => {
                let _ = child.kill();
                let _ = child.wait();
                return false;
            }
        }
    }
}

/// Blocking Wi-Fi enable/disable using every sanctioned path available on Raspberry Pi OS,
/// stopping as soon as sysfs confirms the requested state.
fn apply_wifi_blocking(rfkill_root: &Path, net_root: &Path, enable: bool) -> bool {
    let confirmed = || {
        std::thread::sleep(Duration::from_millis(60));
        probe_wifi_enabled_from(rfkill_root, net_root) == Some(enable)
    };
    let word = if enable { "unblock" } else { "block" };
    let nm = if enable { "on" } else { "off" };

    if write_rfkill_soft(rfkill_root, enable) && confirmed() {
        if enable {
            // Let NetworkManager know the radio is wanted again so it re-associates promptly.
            run_quiet("nmcli", &["radio", "wifi", "on"]);
        }
        return true;
    }
    if run_quiet("rfkill", &[word, "wifi"]) && confirmed() {
        if enable {
            run_quiet("nmcli", &["radio", "wifi", "on"]);
        }
        return true;
    }
    if run_quiet("nmcli", &["radio", "wifi", nm]) && confirmed() {
        return true;
    }
    if run_quiet("sudo", &["-n", "rfkill", word, "wifi"]) && confirmed() {
        if enable {
            run_quiet("sudo", &["-n", "nmcli", "radio", "wifi", "on"]);
        }
        return true;
    }
    // Last resort for images without rfkill/NetworkManager: bring the interface link up/down.
    if let Some(iface) = find_wlan_iface(net_root) {
        let state = if enable { "up" } else { "down" };
        if run_quiet("sudo", &["-n", "ip", "link", "set", &iface, state]) && confirmed() {
            return true;
        }
    }
    false
}

struct Worker {
    lock: Mutex<()>,
    desired: AtomicU8,
    busy: AtomicBool,
}

pub struct WifiManager {
    rfkill_root: PathBuf,
    net_root: PathBuf,
    marker: Option<PathBuf>,
    cached: Option<bool>,
    last_probe: Option<Instant>,
    pending: Option<(bool, Instant)>,
    auto_paused: bool,
    /// Latched once per flight session so a pre-disabled radio or manual choice isn't re-evaluated.
    session_checked: bool,
    worker: Arc<Worker>,
    /// Unit tests: never spawn helpers or touch the system.
    simulate: bool,
}

impl WifiManager {
    pub fn new() -> Self {
        let home = std::env::var("HOME").unwrap_or_else(|_| "/tmp".to_string());
        let marker = PathBuf::from(home).join(".config").join("stickzero").join("wifi_autopaused");
        let mut wm = Self::with_roots(Path::new(RFKILL_ROOT), Path::new(NET_ROOT), Some(marker), false);
        // A previous session was killed while Wi-Fi was auto-paused: give the pilot their Wi-Fi back.
        if wm.marker.as_ref().is_some_and(|m| m.exists()) {
            wm.clear_marker();
            wm.set_async(true);
        }
        wm
    }

    fn with_roots(rfkill_root: &Path, net_root: &Path, marker: Option<PathBuf>, simulate: bool) -> Self {
        let mut wm = Self {
            rfkill_root: rfkill_root.to_path_buf(),
            net_root: net_root.to_path_buf(),
            marker,
            cached: None,
            last_probe: None,
            pending: None,
            auto_paused: false,
            session_checked: false,
            worker: Arc::new(Worker {
                lock: Mutex::new(()),
                desired: AtomicU8::new(DESIRED_NONE),
                busy: AtomicBool::new(false),
            }),
            simulate,
        };
        wm.probe_now();
        wm
    }

    fn probe_now(&mut self) {
        self.cached = probe_wifi_enabled_from(&self.rfkill_root, &self.net_root);
        self.last_probe = Some(Instant::now());
        if let Some((target, ts)) = self.pending {
            let busy = self.worker.busy.load(Ordering::Relaxed);
            if (self.cached == Some(target) && !busy) || ts.elapsed() > PENDING_TIMEOUT {
                self.pending = None;
            }
        }
    }

    /// Cheap sysfs refresh, rate-limited to once per 1.5 s. Call from menus only.
    pub fn refresh_cached(&mut self) {
        let due = self.last_probe.is_none_or(|t| t.elapsed() >= PROBE_INTERVAL);
        if due || (self.pending.is_some() && !self.worker.busy.load(Ordering::Relaxed)) {
            self.probe_now();
        }
    }

    /// Current Wi-Fi state as the UI should show it (optimistic while a toggle is in flight).
    pub fn state(&self) -> Option<bool> {
        self.cached?;
        match self.pending {
            Some((target, _)) => Some(target),
            None => self.cached,
        }
    }

    pub fn ui(&self) -> WifiUi {
        WifiUi {
            state: self.state(),
            auto_paused: self.auto_paused,
            busy: self.worker.busy.load(Ordering::Relaxed),
        }
    }

    /// Requests a Wi-Fi state on a detached background thread (never blocks the caller).
    fn set_async(&mut self, enable: bool) {
        self.pending = Some((enable, Instant::now()));
        if self.simulate {
            return;
        }
        self.worker
            .desired
            .store(if enable { DESIRED_ON } else { DESIRED_OFF }, Ordering::SeqCst);
        let worker = Arc::clone(&self.worker);
        let rfkill_root = self.rfkill_root.clone();
        let net_root = self.net_root.clone();
        let _ = std::thread::Builder::new()
            .name("sz-wifi".into())
            .spawn(move || {
                let _guard = worker.lock.lock().unwrap_or_else(|e| e.into_inner());
                // Latest request wins; earlier queued workers find DESIRED_NONE and exit.
                let want = worker.desired.swap(DESIRED_NONE, Ordering::SeqCst);
                if want == DESIRED_NONE {
                    return;
                }
                worker.busy.store(true, Ordering::SeqCst);
                apply_wifi_blocking(&rfkill_root, &net_root, want == DESIRED_ON);
                worker.busy.store(false, Ordering::SeqCst);
            });
    }

    fn write_marker(&self) {
        if let Some(m) = &self.marker {
            if let Some(dir) = m.parent() {
                let _ = fs::create_dir_all(dir);
            }
            let _ = fs::write(m, "1\n");
        }
    }

    fn clear_marker(&self) {
        if let Some(m) = &self.marker {
            let _ = fs::remove_file(m);
        }
    }

    /// Drives BT Auto-WiFi. Call once per frame; only acts on state transitions (no syscalls
    /// in steady state, one sysfs read when a Bluetooth flight session starts).
    pub fn on_flight_state(&mut self, in_flight_session: bool, bt_active: bool, auto_cfg: bool) {
        // Once paused, keep Wi-Fi off for the rest of the session even if BT blips/reconnects.
        let want_pause = in_flight_session && auto_cfg && (bt_active || self.auto_paused);
        if want_pause {
            if !self.auto_paused && !self.session_checked {
                self.session_checked = true;
                self.probe_now();
                if self.state() == Some(true) {
                    self.auto_paused = true;
                    self.write_marker();
                    self.set_async(false);
                }
            }
        } else {
            if !in_flight_session || !auto_cfg {
                self.session_checked = false;
            }
            if self.auto_paused {
                self.auto_paused = false;
                self.clear_marker();
                self.set_async(true);
            }
        }
    }

    /// Manual Wi-Fi toggle from the StickZero menus. Returns the new target state, or `None`
    /// when no Wi-Fi radio exists. A manual choice always overrides Auto-WiFi for this session.
    pub fn toggle_manual(&mut self) -> Option<bool> {
        let cur = self.state()?;
        let target = !cur;
        self.auto_paused = false;
        self.session_checked = true;
        self.clear_marker();
        self.set_async(target);
        Some(target)
    }

    /// Synchronously restores Wi-Fi if StickZero auto-paused it (normal exit, Hold-Esc,
    /// SIGINT/SIGTERM all flow through here or through `Drop`).
    pub fn restore_sync_on_exit(&mut self) {
        if !self.auto_paused {
            return;
        }
        self.auto_paused = false;
        self.pending = Some((true, Instant::now()));
        if self.simulate {
            self.clear_marker();
            return;
        }
        let _guard = self.worker.lock.lock().unwrap_or_else(|e| e.into_inner());
        self.worker.desired.store(DESIRED_NONE, Ordering::SeqCst);
        if apply_wifi_blocking(&self.rfkill_root, &self.net_root, true) {
            self.clear_marker();
        }
    }
}

impl Drop for WifiManager {
    fn drop(&mut self) {
        self.restore_sync_on_exit();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmp_root(tag: &str) -> PathBuf {
        let p = std::env::temp_dir().join(format!(
            "sz_wifi_{}_{}_{:?}",
            tag,
            std::process::id(),
            std::thread::current().id()
        ));
        let _ = fs::remove_dir_all(&p);
        fs::create_dir_all(&p).unwrap();
        p
    }

    fn mk_rfkill(root: &Path, name: &str, ty: &str, soft: &str, hard: &str) {
        let d = root.join(name);
        fs::create_dir_all(&d).unwrap();
        fs::write(d.join("type"), format!("{ty}\n")).unwrap();
        fs::write(d.join("soft"), format!("{soft}\n")).unwrap();
        fs::write(d.join("hard"), format!("{hard}\n")).unwrap();
    }

    fn set_soft(root: &Path, name: &str, soft: &str) {
        fs::write(root.join(name).join("soft"), format!("{soft}\n")).unwrap();
    }

    #[test]
    fn test_probe_rfkill_and_net_fallback() {
        let base = tmp_root("probe");
        let rf = base.join("rfkill");
        let net = base.join("net");
        fs::create_dir_all(&rf).unwrap();
        fs::create_dir_all(&net).unwrap();

        // No wireless hardware at all
        assert_eq!(probe_wifi_enabled_from(&rf, &net), None);

        // Bluetooth rfkill only is ignored; wlan0 flags fallback (IFF_UP set / cleared)
        mk_rfkill(&rf, "rfkill0", "bluetooth", "0", "0");
        fs::create_dir_all(net.join("wlan0")).unwrap();
        fs::write(net.join("wlan0").join("flags"), "0x1003\n").unwrap();
        assert_eq!(probe_wifi_enabled_from(&rf, &net), Some(true));
        fs::write(net.join("wlan0").join("flags"), "0x1002\n").unwrap();
        assert_eq!(probe_wifi_enabled_from(&rf, &net), Some(false));

        // rfkill wlan entry takes priority: soft/hard blocked => off
        mk_rfkill(&rf, "rfkill1", "wlan", "0", "0");
        assert_eq!(probe_wifi_enabled_from(&rf, &net), Some(true));
        set_soft(&rf, "rfkill1", "1");
        assert_eq!(probe_wifi_enabled_from(&rf, &net), Some(false));
        set_soft(&rf, "rfkill1", "0");
        fs::write(rf.join("rfkill1").join("hard"), "1\n").unwrap();
        assert_eq!(probe_wifi_enabled_from(&rf, &net), Some(false));

        // Direct sysfs soft write helper flips only wlan entries
        fs::write(rf.join("rfkill1").join("hard"), "0\n").unwrap();
        assert!(write_rfkill_soft(&rf, false));
        assert_eq!(probe_wifi_enabled_from(&rf, &net), Some(false));
        assert_eq!(read_trim(&rf.join("rfkill0").join("soft")).as_deref(), Some("0"));
        assert!(write_rfkill_soft(&rf, true));
        assert_eq!(probe_wifi_enabled_from(&rf, &net), Some(true));
        let _ = fs::remove_dir_all(&base);
    }

    #[test]
    fn test_bt_auto_pause_restores_only_what_it_paused() {
        let base = tmp_root("auto");
        let rf = base.join("rfkill");
        let net = base.join("net");
        fs::create_dir_all(&net).unwrap();
        mk_rfkill(&rf, "rfkill0", "wlan", "0", "0");
        let marker = base.join("wifi_autopaused");
        let mut wm = WifiManager::with_roots(&rf, &net, Some(marker.clone()), true);
        assert_eq!(wm.state(), Some(true));

        // Menus / USB controller: nothing happens
        wm.on_flight_state(false, true, true);
        wm.on_flight_state(true, false, true);
        assert!(!wm.ui().auto_paused);
        assert_eq!(wm.state(), Some(true));

        // BT flight session with Auto-WiFi ON => paused + crash-safe marker written
        wm.on_flight_state(true, true, true);
        assert!(wm.ui().auto_paused);
        assert_eq!(wm.state(), Some(false));
        assert!(marker.exists());
        // BT blip mid-flight keeps Wi-Fi paused
        wm.on_flight_state(true, false, true);
        assert!(wm.ui().auto_paused);

        // Back to the main menu => restored, marker cleared
        wm.on_flight_state(false, true, true);
        assert!(!wm.ui().auto_paused);
        assert_eq!(wm.state(), Some(true));
        assert!(!marker.exists());

        // Turning Auto-WiFi off mid-session restores immediately
        wm.on_flight_state(true, true, true);
        assert!(wm.ui().auto_paused);
        wm.on_flight_state(true, true, false);
        assert!(!wm.ui().auto_paused);
        assert_eq!(wm.state(), Some(true));
        wm.on_flight_state(false, true, true);

        // Wi-Fi already OFF before flying (pilot's choice) => never turned back on afterwards
        set_soft(&rf, "rfkill0", "1");
        wm.pending = None;
        wm.probe_now();
        wm.on_flight_state(true, true, true);
        assert!(!wm.ui().auto_paused);
        wm.on_flight_state(false, true, true);
        assert_eq!(wm.state(), Some(false));
        assert!(wm.pending.is_none(), "must not request Wi-Fi ON when it was already off");

        // Manual toggle overrides auto-pause for the session and is never auto-reverted
        set_soft(&rf, "rfkill0", "0");
        wm.probe_now();
        wm.on_flight_state(true, true, true);
        assert!(wm.ui().auto_paused);
        assert_eq!(wm.toggle_manual(), Some(true));
        assert!(!wm.ui().auto_paused);
        wm.on_flight_state(true, true, true);
        assert!(!wm.ui().auto_paused, "manual choice must not be re-paused in the same session");

        // Exit while auto-paused restores synchronously
        wm.on_flight_state(false, true, true);
        wm.on_flight_state(true, true, true);
        assert!(wm.ui().auto_paused);
        wm.restore_sync_on_exit();
        assert!(!wm.ui().auto_paused);
        assert_eq!(wm.state(), Some(true));
        assert!(!marker.exists());
        let _ = fs::remove_dir_all(&base);
    }

    #[test]
    fn test_no_wifi_hardware_is_inert() {
        let base = tmp_root("none");
        let mut wm = WifiManager::with_roots(&base.join("rf"), &base.join("net"), None, true);
        assert_eq!(wm.state(), None);
        assert_eq!(wm.toggle_manual(), None);
        wm.on_flight_state(true, true, true);
        assert!(!wm.ui().auto_paused);
        let _ = fs::remove_dir_all(&base);
    }
}
