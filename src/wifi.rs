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
const DEV_RFKILL: &str = "/dev/rfkill";
const NET_ROOT: &str = "/sys/class/net";
const IFF_UP: u32 = 0x1;
const PROBE_INTERVAL: Duration = Duration::from_millis(1500);
/// Safety cap while a background worker thread is still running.
const PENDING_TIMEOUT: Duration = Duration::from_secs(6);
const CMD_TIMEOUT: Duration = Duration::from_millis(2500);

// Linux <linux/rfkill.h> event constants (8-byte struct rfkill_event)
const RFKILL_TYPE_WLAN: u8 = 1;
const RFKILL_OP_CHANGE_ALL: u8 = 3;

const DESIRED_NONE: u8 = 0;
const DESIRED_OFF: u8 = 1;
const DESIRED_ON: u8 = 2;

const SBIN_DIRS: [&str; 4] = ["/usr/sbin", "/sbin", "/usr/bin", "/bin"];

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
/// - Any `rfkill*` entry of `type == wlan` that is soft- or hard-blocked => `Some(false)`
///   unless another `wlan` rfkill entry is unblocked.
/// - When a `wlan*` netdev is present with readable `flags`, `IFF_UP` must also be set
///   (if `rfkill` was unblocked without bringing `wlan0` UP, Wi-Fi is still off).
/// - No rfkill `wlan` entry: falls back to `wlan*` interface `IFF_UP` flag.
/// - No wireless hardware at all => `None`.
pub fn probe_wifi_enabled_from(rfkill_root: &Path, net_root: &Path) -> Option<bool> {
    let mut found_rfkill = false;
    let mut rfkill_unblocked = false;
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
                rfkill_unblocked = true;
            }
        }
    }
    let iface_up = find_wlan_iface(net_root).and_then(|iface| {
        let flags = read_trim(&net_root.join(iface).join("flags"))?;
        let bits = u32::from_str_radix(flags.trim_start_matches("0x"), 16).ok()?;
        Some(bits & IFF_UP != 0)
    });

    if found_rfkill {
        if !rfkill_unblocked {
            return Some(false);
        }
        // If a wlan interface exists and its flags are readable, require IFF_UP too so we never
        // report "ON" while wlan0 is still administratively DOWN.
        return Some(iface_up.unwrap_or(true));
    }
    iface_up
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

/// True when any `wlan` rfkill entry in `rfkill_root` is still soft-blocked (when `enable`)
/// or unblocked (when `!enable`).
fn rfkill_needs_change(rfkill_root: &Path, enable: bool) -> bool {
    let Ok(entries) = fs::read_dir(rfkill_root) else {
        return false;
    };
    let mut saw_wlan = false;
    let mut any_unblocked = false;
    for e in entries.flatten() {
        let dir = e.path();
        if read_trim(&dir.join("type")).as_deref() != Some("wlan") {
            continue;
        }
        saw_wlan = true;
        let soft = read_trim(&dir.join("soft")).unwrap_or_else(|| "0".into());
        let hard = read_trim(&dir.join("hard")).unwrap_or_else(|| "0".into());
        if soft == "0" && hard == "0" {
            any_unblocked = true;
        }
    }
    saw_wlan && (any_unblocked != enable)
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

/// Writes an 8-byte `rfkill_event` (`RFKILL_OP_CHANGE_ALL` on `RFKILL_TYPE_WLAN`) straight to
/// `/dev/rfkill`. Works without root when udev `uaccess` or group permissions grant access.
fn write_dev_rfkill(dev_path: &Path, enable: bool) -> bool {
    use std::io::Write;
    use std::os::unix::fs::OpenOptionsExt;

    let Ok(mut f) = fs::OpenOptions::new()
        .write(true)
        .custom_flags(crate::linux_sys::O_NONBLOCK | crate::linux_sys::O_CLOEXEC)
        .open(dev_path)
    else {
        return false;
    };
    let mut pkt = [0u8; 8];
    // idx: u32 = 0 (bytes 0..4), type: u8, op: u8, soft: u8, hard: u8
    pkt[4] = RFKILL_TYPE_WLAN;
    pkt[5] = RFKILL_OP_CHANGE_ALL;
    pkt[6] = u8::from(!enable);
    pkt[7] = 0;
    f.write_all(&pkt).is_ok()
}

/// Resolves system networking utilities even when launched from `APPLaunch.service` where
/// `/usr/sbin` and `/sbin` are omitted from `PATH`.
fn resolve_bin(prog: &str) -> Option<String> {
    if prog.contains('/') {
        return Path::new(prog).exists().then(|| prog.to_string());
    }
    for dir in SBIN_DIRS {
        let candidate = format!("{dir}/{prog}");
        if Path::new(&candidate).exists() {
            return Some(candidate);
        }
    }
    if let Ok(path_var) = std::env::var("PATH") {
        for dir in path_var.split(':') {
            if dir.is_empty() {
                continue;
            }
            let candidate = format!("{dir}/{prog}");
            if Path::new(&candidate).exists() {
                return Some(candidate);
            }
        }
    }
    None
}

/// Runs a command with all stdio nulled and a hard timeout so a stuck helper never hangs StickZero.
fn run_quiet(prog: &str, args: &[&str]) -> bool {
    let child = Command::new(prog)
        .args(args)
        .env("PATH", "/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin")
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

/// Runs a system tool directly first, falling back to non-interactive `sudo -n` if unprivileged
/// execution fails (e.g. polkit rejection when launched under `APPLaunch.service`).
fn run_priv(prog: &str, args: &[&str]) -> bool {
    let Some(bin) = resolve_bin(prog) else {
        return false;
    };
    if run_quiet(&bin, args) {
        return true;
    }
    let Some(sudo) = resolve_bin("sudo") else {
        return false;
    };
    let mut sudo_args = Vec::with_capacity(args.len() + 2);
    sudo_args.push("-n");
    sudo_args.push(bin.as_str());
    sudo_args.extend_from_slice(args);
    run_quiet(&sudo, &sudo_args)
}

fn set_rfkill_wlan(rfkill_root: &Path, enable: bool) {
    let _ = write_rfkill_soft(rfkill_root, enable);
    let _ = write_dev_rfkill(Path::new(DEV_RFKILL), enable);
    if rfkill_needs_change(rfkill_root, enable) {
        let word = if enable { "unblock" } else { "block" };
        if !run_priv("rfkill", &[word, "wlan"]) {
            let _ = run_priv("rfkill", &[word, "wifi"]);
        }
    }
}

fn wait_wifi_state(rfkill_root: &Path, net_root: &Path, enable: bool, max_wait: Duration) -> bool {
    let t0 = Instant::now();
    loop {
        if probe_wifi_enabled_from(rfkill_root, net_root) == Some(enable) {
            return true;
        }
        if t0.elapsed() >= max_wait {
            return false;
        }
        std::thread::sleep(Duration::from_millis(45));
    }
}

/// Blocking Wi-Fi enable/disable using every sanctioned path available on Raspberry Pi OS /
/// CardputerZero, handling the NetworkManager <-> rfkill <-> netdev `IFF_UP` lifecycle cleanly.
fn apply_wifi_blocking(rfkill_root: &Path, net_root: &Path, enable: bool) -> bool {
    if enable {
        // 1. Clear kernel rfkill soft-block first.
        set_rfkill_wlan(rfkill_root, true);

        // 2. Enable Wi-Fi in NetworkManager / ConnMan (with sudo fallback when APPLaunch runs
        //    outside a desktop polkit seat). If NetworkManager previously had WirelessEnabled=false,
        //    unblocking rfkill alone gets immediately re-blocked by NM unless `radio wifi on` runs.
        let used_nm = run_priv("nmcli", &["radio", "wifi", "on"]);
        let _ = run_priv("connmanctl", &["enable", "wifi"]);

        // 3. Clear kernel rfkill again in case NM briefly re-asserted soft-block before processing `on`
        //    or an external rfkill block remained.
        set_rfkill_wlan(rfkill_root, true);

        if wait_wifi_state(rfkill_root, net_root, true, Duration::from_millis(350)) {
            if used_nm {
                if let Some(iface) = find_wlan_iface(net_root) {
                    let _ = run_priv("nmcli", &["device", "set", &iface, "autoconnect", "yes"]);
                }
            }
            return true;
        }

        // 4. Explicit netdev UP + wpa_supplicant / NM kick for images where unblocking rfkill left
        //    `wlan0` administratively DOWN (`IFF_UP == 0`).
        set_rfkill_wlan(rfkill_root, true);
        if let Some(iface) = find_wlan_iface(net_root) {
            if !run_priv("ip", &["link", "set", &iface, "up"]) {
                let _ = run_priv("ifconfig", &[&iface, "up"]);
            }
            if used_nm {
                let _ = run_priv("nmcli", &["device", "set", &iface, "autoconnect", "yes"]);
            } else {
                let _ = run_priv("wpa_cli", &["-i", &iface, "reconnect"]);
            }
        }
        wait_wifi_state(rfkill_root, net_root, true, Duration::from_millis(900))
    } else {
        // 1. Tell NetworkManager / ConnMan first so they stop scanning & don't fight rfkill.
        let _ = run_priv("nmcli", &["radio", "wifi", "off"]);
        let _ = run_priv("connmanctl", &["disable", "wifi"]);

        // 2. Soft-block kernel wlan rfkill so the shared CYW4343x 2.4 GHz radio frees antenna time for BT.
        set_rfkill_wlan(rfkill_root, false);

        if wait_wifi_state(rfkill_root, net_root, false, Duration::from_millis(250)) {
            return true;
        }

        // 3. Fallback for images without rfkill: bring the wlan interface link down directly.
        if let Some(iface) = find_wlan_iface(net_root) {
            if !run_priv("ip", &["link", "set", &iface, "down"]) {
                let _ = run_priv("ifconfig", &[&iface, "down"]);
            }
        }
        wait_wifi_state(rfkill_root, net_root, false, Duration::from_millis(500))
    }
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
    /// True when Wi-Fi was enabled when StickZero launched (or a prior crash marker was found),
    /// so closing the app always restores Wi-Fi if it was turned off during the session.
    initially_enabled: bool,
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
        // A previous session was killed while Wi-Fi was paused/disabled by StickZero: give the pilot their Wi-Fi back.
        if wm.marker.as_ref().is_some_and(|m| m.exists()) {
            wm.initially_enabled = true;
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
            initially_enabled: false,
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
        wm.initially_enabled = wm.cached == Some(true);
        wm
    }

    fn probe_now(&mut self) {
        self.cached = probe_wifi_enabled_from(&self.rfkill_root, &self.net_root);
        self.last_probe = Some(Instant::now());
        if !self.simulate {
            if let Some((_, ts)) = self.pending {
                let busy = self.worker.busy.load(Ordering::SeqCst);
                if !busy || ts.elapsed() > PENDING_TIMEOUT {
                    self.pending = None;
                }
            }
        }
    }

    /// Cheap sysfs refresh, rate-limited to once per 1.5 s (or immediately when a toggle finishes).
    /// Call from menus only.
    pub fn refresh_cached(&mut self) {
        let due = self.last_probe.is_none_or(|t| t.elapsed() >= PROBE_INTERVAL);
        if due || (!self.simulate && self.pending.is_some() && !self.worker.busy.load(Ordering::SeqCst)) {
            self.probe_now();
        }
    }

    /// Current Wi-Fi state as the UI should show it (optimistic while a toggle is actively running).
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
            busy: self.worker.busy.load(Ordering::SeqCst),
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
        self.worker.busy.store(true, Ordering::SeqCst);
        let worker = Arc::clone(&self.worker);
        let rfkill_root = self.rfkill_root.clone();
        let net_root = self.net_root.clone();
        if std::thread::Builder::new()
            .name("sz-wifi".into())
            .spawn(move || {
                let _guard = worker.lock.lock().unwrap_or_else(|e| e.into_inner());
                // Drain until no newer request is queued so `busy` stays true across rapid toggles.
                loop {
                    let want = worker.desired.swap(DESIRED_NONE, Ordering::SeqCst);
                    if want == DESIRED_NONE {
                        worker.busy.store(false, Ordering::SeqCst);
                        break;
                    }
                    worker.busy.store(true, Ordering::SeqCst);
                    apply_wifi_blocking(&rfkill_root, &net_root, want == DESIRED_ON);
                }
            })
            .is_err()
        {
            self.worker.busy.store(false, Ordering::SeqCst);
            self.pending = None;
        }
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
        if !self.simulate && !self.worker.busy.load(Ordering::SeqCst) {
            self.probe_now();
        }
        let cur = self.state()?;
        let target = !cur;
        self.auto_paused = false;
        self.session_checked = true;
        if !target && self.initially_enabled {
            self.write_marker();
        } else {
            self.clear_marker();
        }
        self.set_async(target);
        Some(target)
    }

    /// Synchronously restores Wi-Fi on app exit if Wi-Fi was enabled when StickZero launched
    /// (or if StickZero auto-paused it). Normal exit, Hold-Esc, SIGINT/SIGTERM and `Drop` all
    /// flow through here.
    pub fn restore_sync_on_exit(&mut self) {
        if !self.auto_paused && !self.initially_enabled {
            return;
        }
        let was_auto_paused = self.auto_paused;
        self.auto_paused = false;
        if self.simulate {
            if was_auto_paused || self.state() != Some(true) {
                self.pending = Some((true, Instant::now()));
            }
            self.clear_marker();
            return;
        }
        // Fast path: if Wi-Fi was never toggled/paused and is still ON, exit immediately.
        if !was_auto_paused
            && self.pending.is_none()
            && !self.worker.busy.load(Ordering::SeqCst)
            && probe_wifi_enabled_from(&self.rfkill_root, &self.net_root) == Some(true)
        {
            self.clear_marker();
            return;
        }
        let _guard = self.worker.lock.lock().unwrap_or_else(|e| e.into_inner());
        self.worker.desired.store(DESIRED_NONE, Ordering::SeqCst);
        let already_on = probe_wifi_enabled_from(&self.rfkill_root, &self.net_root) == Some(true);
        if already_on {
            self.clear_marker();
        } else {
            self.pending = Some((true, Instant::now()));
            if apply_wifi_blocking(&self.rfkill_root, &self.net_root, true) {
                self.clear_marker();
            }
        }
        self.worker.busy.store(false, Ordering::SeqCst);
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

        // rfkill wlan entry + wlan0 IFF_UP: both unblocked AND interface UP required for ON
        mk_rfkill(&rf, "rfkill1", "wlan", "0", "0");
        assert_eq!(
            probe_wifi_enabled_from(&rf, &net),
            Some(false),
            "unblocked rfkill with administratively DOWN wlan0 must report OFF"
        );
        fs::write(net.join("wlan0").join("flags"), "0x1003\n").unwrap();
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

        // Direct /dev/rfkill 8-byte struct rfkill_event writer
        let mock_dev = base.join("dev_rfkill");
        fs::write(&mock_dev, "").unwrap();
        assert!(write_dev_rfkill(&mock_dev, true));
        assert_eq!(
            fs::read(&mock_dev).unwrap(),
            vec![0, 0, 0, 0, RFKILL_TYPE_WLAN, RFKILL_OP_CHANGE_ALL, 0, 0]
        );
        assert!(write_dev_rfkill(&mock_dev, false));
        assert_eq!(
            fs::read(&mock_dev).unwrap(),
            vec![0, 0, 0, 0, RFKILL_TYPE_WLAN, RFKILL_OP_CHANGE_ALL, 1, 0]
        );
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
    fn test_finished_worker_clears_optimistic_pending_immediately() {
        let base = tmp_root("pending_sync");
        let rf = base.join("rfkill");
        let net = base.join("net");
        fs::create_dir_all(&net).unwrap();
        mk_rfkill(&rf, "rfkill0", "wlan", "1", "0");

        let mut wm = WifiManager::with_roots(&rf, &net, None, false);
        assert_eq!(wm.state(), Some(false));
        // Simulate an in-flight toggle to ON while worker is busy, then worker finishes without sysfs changing
        wm.pending = Some((true, Instant::now()));
        wm.worker.busy.store(true, Ordering::SeqCst);
        assert_eq!(wm.state(), Some(true));
        wm.worker.busy.store(false, Ordering::SeqCst);
        wm.refresh_cached();
        assert_eq!(
            wm.state(),
            Some(false),
            "Once worker finishes, UI must sync to real sysfs state instead of sticking on fake ON"
        );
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

    #[test]
    fn test_restore_on_exit_respects_initial_wifi_state() {
        // Case 1: Wi-Fi was ON at launch, manually disabled inside StickZero -> re-enabled on close
        let base1 = tmp_root("exit_on");
        let rf1 = base1.join("rfkill");
        let net1 = base1.join("net");
        fs::create_dir_all(&net1).unwrap();
        mk_rfkill(&rf1, "rfkill0", "wlan", "0", "0");
        let marker1 = base1.join("wifi_autopaused");
        let mut wm1 = WifiManager::with_roots(&rf1, &net1, Some(marker1.clone()), true);
        assert_eq!(wm1.state(), Some(true));
        assert_eq!(wm1.toggle_manual(), Some(false));
        assert_eq!(wm1.state(), Some(false));
        assert!(marker1.exists(), "marker must persist while Wi-Fi is disabled during session");
        wm1.restore_sync_on_exit();
        assert_eq!(wm1.state(), Some(true), "Wi-Fi started ON must be re-enabled on app close");
        assert!(!marker1.exists(), "marker must be cleared after exit restore");
        let _ = fs::remove_dir_all(&base1);

        // Case 2: Wi-Fi was OFF at launch -> must stay OFF on close
        let base2 = tmp_root("exit_off");
        let rf2 = base2.join("rfkill");
        let net2 = base2.join("net");
        fs::create_dir_all(&net2).unwrap();
        mk_rfkill(&rf2, "rfkill0", "wlan", "1", "0");
        let marker2 = base2.join("wifi_autopaused");
        let mut wm2 = WifiManager::with_roots(&rf2, &net2, Some(marker2.clone()), true);
        assert_eq!(wm2.state(), Some(false));
        wm2.restore_sync_on_exit();
        assert_eq!(wm2.state(), Some(false), "Wi-Fi started OFF must stay OFF on app close");
        assert!(wm2.pending.is_none());
        let _ = fs::remove_dir_all(&base2);
    }
}
