//! Zero-dependency Linux DRM/KMS dumb-buffer HDMI backend.
//!
//! Used automatically when HDMI is connected and no Wayland compositor owns DRM master
//! (e.g., CardputerZero with `lightdm` disabled, Raspberry Pi OS Lite, or console mode).
//! Defaults to progressive 1920x1080@60Hz (`HdmiOutputMode::Fhd1080p`) with a selectable
//! 1280x720@60Hz (`HdmiOutputMode::Hd720p`) performance option, automatically falls back
//! across progressive modes, compatible CRTCs, and `RGB565` -> `XRGB8888` if `SETCRTC`
//! rejects a combination, explicitly forces `DPMS=ON`, and cleanly restores the previous
//! CRTC state on exit, mode switch, or unplug.

use crate::config::HdmiOutputMode;
use crate::display::{Blitter, PixelLayout};
use crate::linux_sys::{
    close, ioctl, mmap, munmap, open, poll, read, DrmModeCardRes, DrmModeConnectorSetProperty,
    DrmModeCreateDumb, DrmModeCrtc, DrmModeCrtcPageFlip, DrmModeDestroyDumb, DrmModeFbCmd,
    DrmModeFbCmd2, DrmModeFbDirtyCmd, DrmModeGetConnector, DrmModeGetEncoder, DrmModeGetProperty,
    DrmModeMapDumb, DrmModeModeInfo, PollFd, DRM_FORMAT_RGB565, DRM_IOCTL_MODE_ADDFB,
    DRM_IOCTL_MODE_ADDFB2, DRM_IOCTL_MODE_CREATE_DUMB, DRM_IOCTL_MODE_DESTROY_DUMB,
    DRM_IOCTL_MODE_DIRTYFB, DRM_IOCTL_MODE_GETCONNECTOR, DRM_IOCTL_MODE_GETCRTC,
    DRM_IOCTL_MODE_GETENCODER, DRM_IOCTL_MODE_GETPROPERTY, DRM_IOCTL_MODE_GETRESOURCES,
    DRM_IOCTL_MODE_MAP_DUMB, DRM_IOCTL_MODE_PAGE_FLIP, DRM_IOCTL_MODE_RMFB, DRM_IOCTL_MODE_SETCRTC,
    DRM_IOCTL_MODE_SETPROPERTY, DRM_IOCTL_SET_MASTER, DRM_MODE_CONNECTED,
    DRM_MODE_CONNECTOR_HDMIA, DRM_MODE_CONNECTOR_HDMIB, DRM_MODE_DPMS_ON,
    DRM_MODE_FLAG_DBLSCAN, DRM_MODE_FLAG_INTERLACE, DRM_MODE_PAGE_FLIP_EVENT,
    DRM_MODE_TYPE_PREFERRED, DRM_MODE_UNKNOWNCONNECTION, MAP_SHARED, O_CLOEXEC, O_RDWR, POLLIN,
    PROT_READ, PROT_WRITE,
};
use std::ffi::CString;
use std::io::ErrorKind;
use std::ptr;

const MAX_DRM_CARDS: usize = 8;

fn ioctl_retry_eintr<T>(fd: i32, req: u64, arg: &mut T) -> Result<(), std::io::Error> {
    let ptr = arg as *mut T;
    loop {
        if unsafe { ioctl(fd, req, ptr) } == 0 {
            return Ok(());
        }
        let err = std::io::Error::last_os_error();
        if err.kind() == ErrorKind::Interrupted {
            continue;
        }
        return Err(err);
    }
}

fn is_master_denied(err: &std::io::Error) -> bool {
    matches!(err.raw_os_error(), Some(1 | 13)) // EPERM (1) / EACCES (13)
}

fn is_transient_flip_err(err: &std::io::Error) -> bool {
    matches!(err.raw_os_error(), Some(11 | 16)) // EAGAIN (11) / EBUSY (16)
}

struct DrmDumbBuf {
    handle: u32,
    fb_id: u32,
    pitch: u32,
    size: usize,
    ptr: *mut u8,
}

impl DrmDumbBuf {
    fn create(fd: i32, width: u32, height: u32, use_rgb565: bool) -> Result<Self, String> {
        let mut create = DrmModeCreateDumb {
            height,
            width,
            bpp: if use_rgb565 { 16 } else { 32 },
            ..Default::default()
        };
        if let Err(e) = ioctl_retry_eintr(fd, DRM_IOCTL_MODE_CREATE_DUMB, &mut create) {
            return Err(format!("DRM_IOCTL_MODE_CREATE_DUMB failed: {e}"));
        }

        let fb_id = if use_rgb565 {
            let mut cmd2 = DrmModeFbCmd2 {
                width,
                height,
                pixel_format: DRM_FORMAT_RGB565,
                handles: [create.handle, 0, 0, 0],
                pitches: [create.pitch, 0, 0, 0],
                ..Default::default()
            };
            if let Err(e) = ioctl_retry_eintr(fd, DRM_IOCTL_MODE_ADDFB2, &mut cmd2) {
                let mut destroy = DrmModeDestroyDumb {
                    handle: create.handle,
                };
                unsafe { ioctl(fd, DRM_IOCTL_MODE_DESTROY_DUMB, &mut destroy) };
                return Err(format!("DRM_IOCTL_MODE_ADDFB2(RGB565) failed: {e}"));
            }
            cmd2.fb_id
        } else {
            let mut cmd = DrmModeFbCmd {
                width,
                height,
                pitch: create.pitch,
                bpp: 32,
                depth: 24,
                handle: create.handle,
                fb_id: 0,
            };
            if let Err(e) = ioctl_retry_eintr(fd, DRM_IOCTL_MODE_ADDFB, &mut cmd) {
                let mut destroy = DrmModeDestroyDumb {
                    handle: create.handle,
                };
                unsafe { ioctl(fd, DRM_IOCTL_MODE_DESTROY_DUMB, &mut destroy) };
                return Err(format!("DRM_IOCTL_MODE_ADDFB(XRGB8888) failed: {e}"));
            }
            cmd.fb_id
        };

        let mut map = DrmModeMapDumb {
            handle: create.handle,
            ..Default::default()
        };
        if let Err(e) = ioctl_retry_eintr(fd, DRM_IOCTL_MODE_MAP_DUMB, &mut map) {
            let mut fb = fb_id;
            let mut destroy = DrmModeDestroyDumb {
                handle: create.handle,
            };
            unsafe {
                ioctl(fd, DRM_IOCTL_MODE_RMFB, &mut fb);
                ioctl(fd, DRM_IOCTL_MODE_DESTROY_DUMB, &mut destroy);
            }
            return Err(format!("DRM_IOCTL_MODE_MAP_DUMB failed: {e}"));
        }

        let size = create.size as usize;
        let mapped = unsafe {
            mmap(
                ptr::null_mut(),
                size,
                PROT_READ | PROT_WRITE,
                MAP_SHARED,
                fd,
                map.offset as i64,
            )
        };
        if mapped == (!0usize as *mut std::ffi::c_void) || mapped.is_null() {
            let mut fb = fb_id;
            let mut destroy = DrmModeDestroyDumb {
                handle: create.handle,
            };
            unsafe {
                ioctl(fd, DRM_IOCTL_MODE_RMFB, &mut fb);
                ioctl(fd, DRM_IOCTL_MODE_DESTROY_DUMB, &mut destroy);
            }
            return Err(format!("DRM mmap failed: {}", std::io::Error::last_os_error()));
        }

        unsafe {
            ptr::write_bytes(mapped as *mut u8, 0, size);
        }

        Ok(Self {
            handle: create.handle,
            fb_id,
            pitch: create.pitch,
            size,
            ptr: mapped as *mut u8,
        })
    }

    fn destroy(&mut self, fd: i32) {
        if !self.ptr.is_null() && self.size > 0 {
            unsafe {
                munmap(self.ptr as *mut std::ffi::c_void, self.size);
            }
            self.ptr = ptr::null_mut();
        }
        if self.fb_id != 0 {
            let mut fb = self.fb_id;
            unsafe { ioctl(fd, DRM_IOCTL_MODE_RMFB, &mut fb) };
            self.fb_id = 0;
        }
        if self.handle != 0 {
            let mut destroy = DrmModeDestroyDumb {
                handle: self.handle,
            };
            unsafe { ioctl(fd, DRM_IOCTL_MODE_DESTROY_DUMB, &mut destroy) };
            self.handle = 0;
        }
    }
}

pub struct DrmDisplay {
    fd: i32,
    connector_id: u32,
    crtc_id: u32,
    mode: DrmModeModeInfo,
    saved_crtc: Option<DrmModeCrtc>,
    bufs: [DrmDumbBuf; 2],
    front: usize,
    page_flip_supported: bool,
    flip_pending: bool,
    blitter: Blitter,
    pub width: usize,
    pub height: usize,
    pub alive: bool,
}

impl DrmDisplay {
    /// Probe `/dev/dri/card0..7` for a connected HDMI-A / HDMI-B connector and initialize
    /// double-buffered dumb scanout. Fails cleanly if another compositor holds DRM master.
    pub fn open_hdmi(hdmi_mode: HdmiOutputMode) -> Result<Self, String> {
        let mut last_err = "no connected HDMI DRM connector found".to_string();
        for idx in 0..MAX_DRM_CARDS {
            let path = format!("/dev/dri/card{idx}");
            match Self::try_open_card(&path, hdmi_mode) {
                Ok(disp) => return Ok(disp),
                Err(e) => {
                    if !e.starts_with("cannot open ") {
                        last_err = format!("{path}: {e}");
                    }
                }
            }
        }
        Err(last_err)
    }

    /// Trigger a live kernel DRM connector probe (`DRM_IOCTL_MODE_GETCONNECTOR`) across
    /// `/dev/dri/card0..7` to detect HDMI displays even when cached sysfs `status` is stale.
    pub fn probe_hdmi_connected() -> bool {
        for idx in 0..MAX_DRM_CARDS {
            let path = format!("/dev/dri/card{idx}");
            let Ok(cpath) = CString::new(path.as_str()) else {
                continue;
            };
            let fd = unsafe { open(cpath.as_ptr(), O_RDWR | O_CLOEXEC) };
            if fd < 0 {
                continue;
            }
            let found = probe_card_has_hdmi(fd);
            unsafe { close(fd) };
            if found {
                return true;
            }
        }
        false
    }

    /// Produce a human-readable diagnostic summary of all `/dev/dri/card*` devices and HDMI connectors.
    pub fn diagnose() -> String {
        let mut out = String::new();
        for idx in 0..MAX_DRM_CARDS {
            let path = format!("/dev/dri/card{idx}");
            let Ok(cpath) = CString::new(path.as_str()) else {
                continue;
            };
            let fd = unsafe { open(cpath.as_ptr(), O_RDWR | O_CLOEXEC) };
            if fd < 0 {
                let err = std::io::Error::last_os_error();
                if err.kind() != ErrorKind::NotFound {
                    out.push_str(&format!("  {path}: open failed ({err})\n"));
                }
                continue;
            }
            let mut res = DrmModeCardRes::default();
            if let Err(e) = ioctl_retry_eintr(fd, DRM_IOCTL_MODE_GETRESOURCES, &mut res) {
                out.push_str(&format!("  {path}: GETRESOURCES failed ({e})\n"));
                unsafe { close(fd) };
                continue;
            }
            out.push_str(&format!(
                "  {path}: connectors={} crtcs={} encoders={}\n",
                res.count_connectors, res.count_crtcs, res.count_encoders
            ));
            if res.count_connectors > 0 {
                let mut fbs = vec![0u32; res.count_fbs as usize];
                let mut crtcs = vec![0u32; res.count_crtcs as usize];
                let mut connectors = vec![0u32; res.count_connectors as usize];
                let mut encoders = vec![0u32; res.count_encoders as usize];
                res.fb_id_ptr = if fbs.is_empty() { 0 } else { fbs.as_mut_ptr() as u64 };
                res.crtc_id_ptr = if crtcs.is_empty() { 0 } else { crtcs.as_mut_ptr() as u64 };
                res.connector_id_ptr = connectors.as_mut_ptr() as u64;
                res.encoder_id_ptr = if encoders.is_empty() {
                    0
                } else {
                    encoders.as_mut_ptr() as u64
                };
                if ioctl_retry_eintr(fd, DRM_IOCTL_MODE_GETRESOURCES, &mut res).is_ok() {
                    for &conn_id in &connectors {
                        let mut conn = DrmModeGetConnector {
                            connector_id: conn_id,
                            ..Default::default()
                        };
                        if ioctl_retry_eintr(fd, DRM_IOCTL_MODE_GETCONNECTOR, &mut conn).is_err() {
                            continue;
                        }
                        let state = match conn.connection {
                            1 => "connected",
                            2 => "disconnected",
                            3 => "unknown",
                            _ => "other",
                        };
                        out.push_str(&format!(
                            "    conn#{conn_id}: type={} state={} modes={} enc={}\n",
                            conn.connector_type, state, conn.count_modes, conn.encoder_id
                        ));
                    }
                }
            }
            unsafe { close(fd) };
        }
        if out.is_empty() {
            out.push_str("  (no /dev/dri/card* devices accessible)\n");
        }
        out
    }

    fn try_open_card(path: &str, hdmi_mode: HdmiOutputMode) -> Result<Self, String> {
        let cpath = CString::new(path).map_err(|_| "invalid drm path".to_string())?;
        let fd = unsafe { open(cpath.as_ptr(), O_RDWR | O_CLOEXEC) };
        if fd < 0 {
            return Err(format!(
                "cannot open {path}: {}",
                std::io::Error::last_os_error()
            ));
        }

        // Best-effort DRM master acquisition (harmless if already master or refused).
        unsafe { ioctl(fd, DRM_IOCTL_SET_MASTER, 0usize) };

        let init = Self::init_on_fd(fd, hdmi_mode);
        if init.is_err() {
            unsafe { close(fd) };
        }
        init
    }

    fn init_on_fd(fd: i32, hdmi_mode: HdmiOutputMode) -> Result<Self, String> {
        let mut res = DrmModeCardRes::default();
        if let Err(e) = ioctl_retry_eintr(fd, DRM_IOCTL_MODE_GETRESOURCES, &mut res) {
            return Err(format!("DRM_IOCTL_MODE_GETRESOURCES failed: {e}"));
        }
        if res.count_connectors == 0 || res.count_crtcs == 0 {
            return Err("DRM card has no connectors or CRTCs".to_string());
        }

        let mut fbs = vec![0u32; res.count_fbs as usize];
        let mut crtcs = vec![0u32; res.count_crtcs as usize];
        let mut connectors = vec![0u32; res.count_connectors as usize];
        let mut encoders = vec![0u32; res.count_encoders as usize];
        res.fb_id_ptr = if fbs.is_empty() { 0 } else { fbs.as_mut_ptr() as u64 };
        res.crtc_id_ptr = crtcs.as_mut_ptr() as u64;
        res.connector_id_ptr = connectors.as_mut_ptr() as u64;
        res.encoder_id_ptr = if encoders.is_empty() {
            0
        } else {
            encoders.as_mut_ptr() as u64
        };
        if let Err(e) = ioctl_retry_eintr(fd, DRM_IOCTL_MODE_GETRESOURCES, &mut res) {
            return Err(format!("DRM_IOCTL_MODE_GETRESOURCES(2) failed: {e}"));
        }
        crtcs.truncate(res.count_crtcs as usize);
        connectors.truncate(res.count_connectors as usize);

        let mut last_err = "no connected HDMI connector on DRM card".to_string();

        for &conn_id in &connectors {
            let mut conn = DrmModeGetConnector {
                connector_id: conn_id,
                ..Default::default()
            };
            if ioctl_retry_eintr(fd, DRM_IOCTL_MODE_GETCONNECTOR, &mut conn).is_err() {
                continue;
            }
            if !is_hdmi_connector(conn.connector_type) || conn.count_modes == 0 {
                continue;
            }
            if conn.connection != DRM_MODE_CONNECTED && conn.connection != DRM_MODE_UNKNOWNCONNECTION
            {
                continue;
            }

            let mut modes = vec![DrmModeModeInfo::default(); conn.count_modes as usize];
            let mut conn_encoders = vec![0u32; conn.count_encoders as usize];
            let mut props = vec![0u32; conn.count_props as usize];
            let mut prop_vals = vec![0u64; conn.count_props as usize];
            conn.modes_ptr = modes.as_mut_ptr() as u64;
            conn.encoders_ptr = if conn_encoders.is_empty() {
                0
            } else {
                conn_encoders.as_mut_ptr() as u64
            };
            conn.props_ptr = if props.is_empty() {
                0
            } else {
                props.as_mut_ptr() as u64
            };
            conn.prop_values_ptr = if prop_vals.is_empty() {
                0
            } else {
                prop_vals.as_mut_ptr() as u64
            };
            if ioctl_retry_eintr(fd, DRM_IOCTL_MODE_GETCONNECTOR, &mut conn).is_err() {
                continue;
            }
            modes.truncate(conn.count_modes as usize);
            conn_encoders.truncate(conn.count_encoders as usize);
            props.truncate(conn.count_props as usize);
            if modes.is_empty() {
                continue;
            }

            let candidate_crtcs =
                find_crtcs_for_connector(fd, conn.encoder_id, &conn_encoders, &crtcs);
            if candidate_crtcs.is_empty() {
                last_err = format!("HDMI conn#{conn_id} has no compatible CRTC");
                continue;
            }

            let candidate_modes = select_candidate_modes(&modes, hdmi_mode);
            let mut master_denied = false;

            for &mode in candidate_modes.iter().take(6) {
                let width = mode.hdisplay as u32;
                let height = mode.vdisplay as u32;
                if width == 0 || height == 0 {
                    continue;
                }

                // Try native 16-bit RGB565 first (half the LPDDR2 bandwidth on Pi CM0),
                // and if buffer creation OR SETCRTC rejects RGB565, retry with 32-bit XRGB8888.
                for use_rgb565 in [true, false] {
                    let layout = if use_rgb565 {
                        PixelLayout::Rgb565
                    } else {
                        PixelLayout::xrgb8888()
                    };
                    let mut bufs = match create_double_bufs(fd, width, height, use_rgb565) {
                        Ok(b) => b,
                        Err(e) => {
                            last_err = e;
                            continue;
                        }
                    };

                    for &crtc_id in &candidate_crtcs {
                        let mut saved = DrmModeCrtc {
                            crtc_id,
                            ..Default::default()
                        };
                        let saved_crtc =
                            if ioctl_retry_eintr(fd, DRM_IOCTL_MODE_GETCRTC, &mut saved).is_ok() {
                                Some(saved)
                            } else {
                                None
                            };

                        let mut set_conn = conn_id;
                        let mut set_crtc = DrmModeCrtc {
                            set_connectors_ptr: (&mut set_conn as *mut u32) as u64,
                            count_connectors: 1,
                            crtc_id,
                            fb_id: bufs[0].fb_id,
                            x: 0,
                            y: 0,
                            gamma_size: 0,
                            mode_valid: 1,
                            mode,
                        };
                        match ioctl_retry_eintr(fd, DRM_IOCTL_MODE_SETCRTC, &mut set_crtc) {
                            Ok(()) => {
                                // Ensure the HDMI TMDS transmitter is powered ON even if fbcon blanked it.
                                set_connector_dpms_on(fd, conn_id, &props);
                                let blitter = Blitter::new(
                                    width as usize,
                                    height as usize,
                                    bufs[0].pitch as usize,
                                    layout,
                                );
                                return Ok(Self {
                                    fd,
                                    connector_id: conn_id,
                                    crtc_id,
                                    mode,
                                    saved_crtc,
                                    bufs,
                                    front: 0,
                                    page_flip_supported: true,
                                    flip_pending: false,
                                    blitter,
                                    width: width as usize,
                                    height: height as usize,
                                    alive: true,
                                });
                            }
                            Err(e) => {
                                let denied = is_master_denied(&e);
                                last_err = format!(
                                    "DRM_IOCTL_MODE_SETCRTC({width}x{height}@{}Hz {}) failed: {e}",
                                    mode.vrefresh,
                                    if use_rgb565 { "RGB565" } else { "XRGB8888" }
                                );
                                if denied {
                                    master_denied = true;
                                    break;
                                }
                            }
                        }
                    }

                    bufs[0].destroy(fd);
                    bufs[1].destroy(fd);
                    if master_denied {
                        break;
                    }
                }
                if master_denied {
                    break;
                }
            }
        }

        Err(last_err)
    }

    fn wait_pending_flip(&mut self) {
        if !self.flip_pending {
            return;
        }
        let mut pfd = PollFd {
            fd: self.fd,
            events: POLLIN,
            revents: 0,
        };
        let pr = unsafe { poll(&mut pfd, 1, 25) };
        if pr > 0 && (pfd.revents & POLLIN) != 0 {
            let mut ev_buf = [0u8; 64];
            let _ = unsafe { read(self.fd, ev_buf.as_mut_ptr() as *mut std::ffi::c_void, ev_buf.len()) };
        }
        self.flip_pending = false;
    }

    pub fn present(&mut self, rgb565: &[u16], src_w: usize, src_h: usize) -> bool {
        if !self.alive {
            return false;
        }
        self.wait_pending_flip();
        if self.blitter.ensure_source(src_w, src_h) {
            for b in &self.bufs {
                if !b.ptr.is_null() && b.size > 0 {
                    unsafe {
                        ptr::write_bytes(b.ptr, 0, b.size);
                    }
                }
            }
        }
        let back = self.front ^ 1;
        let buf = &self.bufs[back];
        self.blitter
            .blit_rgb565(rgb565, src_w, src_h, buf.ptr, buf.size);

        if self.page_flip_supported {
            let mut flip = DrmModeCrtcPageFlip {
                crtc_id: self.crtc_id,
                fb_id: buf.fb_id,
                flags: DRM_MODE_PAGE_FLIP_EVENT,
                reserved: 0,
                user_data: back as u64,
            };
            match ioctl_retry_eintr(self.fd, DRM_IOCTL_MODE_PAGE_FLIP, &mut flip) {
                Ok(()) => {
                    self.flip_pending = true;
                    let mut dirty = DrmModeFbDirtyCmd {
                        fb_id: buf.fb_id,
                        ..Default::default()
                    };
                    unsafe { ioctl(self.fd, DRM_IOCTL_MODE_DIRTYFB, &mut dirty) };
                    self.front = back;
                    return true;
                }
                Err(e) if is_transient_flip_err(&e) => {
                    return true;
                }
                Err(e) if matches!(e.raw_os_error(), Some(22 | 95 | 38)) => {
                    // EINVAL / EOPNOTSUPP / ENOSYS: fall back to legacy SETCRTC.
                    self.page_flip_supported = false;
                }
                Err(_) => {
                    self.alive = false;
                    return false;
                }
            }
        }

        let mut conn = self.connector_id;
        let mut crtc = DrmModeCrtc {
            set_connectors_ptr: (&mut conn as *mut u32) as u64,
            count_connectors: 1,
            crtc_id: self.crtc_id,
            fb_id: buf.fb_id,
            x: 0,
            y: 0,
            gamma_size: 0,
            mode_valid: 1,
            mode: self.mode,
        };
        if let Err(e) = ioctl_retry_eintr(self.fd, DRM_IOCTL_MODE_SETCRTC, &mut crtc) {
            if is_transient_flip_err(&e) {
                return true;
            }
            self.alive = false;
            return false;
        }
        let mut dirty = DrmModeFbDirtyCmd {
            fb_id: buf.fb_id,
            ..Default::default()
        };
        unsafe { ioctl(self.fd, DRM_IOCTL_MODE_DIRTYFB, &mut dirty) };

        self.front = back;
        true
    }
}

impl Drop for DrmDisplay {
    fn drop(&mut self) {
        self.wait_pending_flip();
        if let Some(mut saved) = self.saved_crtc {
            if saved.fb_id != 0 && saved.mode_valid != 0 {
                let mut conn = self.connector_id;
                saved.set_connectors_ptr = (&mut conn as *mut u32) as u64;
                saved.count_connectors = 1;
                unsafe { ioctl(self.fd, DRM_IOCTL_MODE_SETCRTC, &mut saved) };
            }
        }
        self.bufs[0].destroy(self.fd);
        self.bufs[1].destroy(self.fd);
        unsafe { close(self.fd) };
    }
}

fn create_double_bufs(
    fd: i32,
    width: u32,
    height: u32,
    use_rgb565: bool,
) -> Result<[DrmDumbBuf; 2], String> {
    let b0 = DrmDumbBuf::create(fd, width, height, use_rgb565)?;
    let b1 = match DrmDumbBuf::create(fd, width, height, use_rgb565) {
        Ok(b) => b,
        Err(e) => {
            let mut b0 = b0;
            b0.destroy(fd);
            return Err(e);
        }
    };
    Ok([b0, b1])
}

fn set_connector_dpms_on(fd: i32, connector_id: u32, props: &[u32]) {
    for &prop_id in props {
        let mut prop = DrmModeGetProperty {
            prop_id,
            ..Default::default()
        };
        if ioctl_retry_eintr(fd, DRM_IOCTL_MODE_GETPROPERTY, &mut prop).is_err() {
            continue;
        }
        let name_len = prop
            .name
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(prop.name.len());
        if &prop.name[..name_len] == b"DPMS" {
            let mut set = DrmModeConnectorSetProperty {
                value: DRM_MODE_DPMS_ON,
                prop_id,
                connector_id,
            };
            let _ = ioctl_retry_eintr(fd, DRM_IOCTL_MODE_SETPROPERTY, &mut set);
            return;
        }
    }
}

fn probe_card_has_hdmi(fd: i32) -> bool {
    let mut res = DrmModeCardRes::default();
    if ioctl_retry_eintr(fd, DRM_IOCTL_MODE_GETRESOURCES, &mut res).is_err()
        || res.count_connectors == 0
    {
        return false;
    }
    let mut fbs = vec![0u32; res.count_fbs as usize];
    let mut crtcs = vec![0u32; res.count_crtcs as usize];
    let mut connectors = vec![0u32; res.count_connectors as usize];
    let mut encoders = vec![0u32; res.count_encoders as usize];
    res.fb_id_ptr = if fbs.is_empty() { 0 } else { fbs.as_mut_ptr() as u64 };
    res.crtc_id_ptr = if crtcs.is_empty() { 0 } else { crtcs.as_mut_ptr() as u64 };
    res.connector_id_ptr = connectors.as_mut_ptr() as u64;
    res.encoder_id_ptr = if encoders.is_empty() {
        0
    } else {
        encoders.as_mut_ptr() as u64
    };
    if ioctl_retry_eintr(fd, DRM_IOCTL_MODE_GETRESOURCES, &mut res).is_err() {
        return false;
    }
    connectors.truncate(res.count_connectors as usize);
    for &conn_id in &connectors {
        let mut conn = DrmModeGetConnector {
            connector_id: conn_id,
            ..Default::default()
        };
        if ioctl_retry_eintr(fd, DRM_IOCTL_MODE_GETCONNECTOR, &mut conn).is_err() {
            continue;
        }
        if is_hdmi_connector(conn.connector_type)
            && conn.count_modes > 0
            && (conn.connection == DRM_MODE_CONNECTED
                || conn.connection == DRM_MODE_UNKNOWNCONNECTION)
        {
            return true;
        }
    }
    false
}

pub fn is_hdmi_connector(connector_type: u32) -> bool {
    connector_type == DRM_MODE_CONNECTOR_HDMIA || connector_type == DRM_MODE_CONNECTOR_HDMIB
}

fn find_crtcs_for_connector(
    fd: i32,
    current_encoder: u32,
    conn_encoders: &[u32],
    crtcs: &[u32],
) -> Vec<u32> {
    let mut out = Vec::new();
    let mut push_unique = |id: u32| {
        if id != 0 && !out.contains(&id) {
            out.push(id);
        }
    };

    if current_encoder != 0 {
        let mut enc = DrmModeGetEncoder {
            encoder_id: current_encoder,
            ..Default::default()
        };
        if ioctl_retry_eintr(fd, DRM_IOCTL_MODE_GETENCODER, &mut enc).is_ok() {
            push_unique(enc.crtc_id);
        }
    }
    for &enc_id in conn_encoders {
        let mut enc = DrmModeGetEncoder {
            encoder_id: enc_id,
            ..Default::default()
        };
        if ioctl_retry_eintr(fd, DRM_IOCTL_MODE_GETENCODER, &mut enc).is_ok() {
            push_unique(enc.crtc_id);
            for (bit, &crtc_id) in crtcs.iter().enumerate() {
                if bit < 32 && (enc.possible_crtcs & (1 << bit)) != 0 {
                    push_unique(crtc_id);
                }
            }
        }
    }
    for &crtc_id in crtcs {
        push_unique(crtc_id);
    }
    out
}

#[inline]
fn is_progressive_mode(m: &DrmModeModeInfo) -> bool {
    (m.flags & (DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_DBLSCAN)) == 0
}

/// Build a prioritized list of DRM modes to try during `SETCRTC` initialization.
///
/// Always prefers progressive modes over interlaced/double-scan modes so TVs, monitors,
/// and FPV goggles reliably lock onto the HDMI signal, and includes lower-bandwidth
/// fallbacks (e.g. 720p60 / EDID preferred) if the primary mode fails `SETCRTC`.
pub fn select_candidate_modes(
    modes: &[DrmModeModeInfo],
    hdmi_mode: HdmiOutputMode,
) -> Vec<DrmModeModeInfo> {
    let mut out = Vec::with_capacity(modes.len().min(8));
    let mut push_if_new = |m: DrmModeModeInfo| {
        if !out.iter().any(|e: &DrmModeModeInfo| {
            e.hdisplay == m.hdisplay
                && e.vdisplay == m.vdisplay
                && e.vrefresh == m.vrefresh
                && e.flags == m.flags
                && e.clock == m.clock
        }) {
            out.push(m);
        }
    };

    let best_match = |pred: &dyn Fn(&DrmModeModeInfo) -> bool| -> Option<DrmModeModeInfo> {
        modes
            .iter()
            .filter(|m| pred(m))
            .max_by_key(|m| {
                (
                    is_progressive_mode(m),
                    (m.type_ & DRM_MODE_TYPE_PREFERRED) != 0,
                    m.vrefresh == 60,
                    m.vrefresh,
                    m.hdisplay as u32 * m.vdisplay as u32,
                )
            })
            .copied()
    };

    match hdmi_mode {
        HdmiOutputMode::Fhd1080p => {
            if let Some(m) = best_match(&|m| {
                is_progressive_mode(m)
                    && m.hdisplay == 1920
                    && m.vdisplay == 1080
                    && m.vrefresh >= 50
            }) {
                push_if_new(m);
            }
            if let Some(m) = best_match(&|m| {
                is_progressive_mode(m)
                    && (m.type_ & DRM_MODE_TYPE_PREFERRED) != 0
                    && m.vrefresh >= 50
            }) {
                push_if_new(m);
            }
            if let Some(m) = best_match(&|m| {
                is_progressive_mode(m)
                    && m.hdisplay == 1280
                    && m.vdisplay == 720
                    && m.vrefresh >= 50
            }) {
                push_if_new(m);
            }
        }
        HdmiOutputMode::Hd720p => {
            if let Some(m) = best_match(&|m| {
                is_progressive_mode(m)
                    && m.hdisplay == 1280
                    && m.vdisplay == 720
                    && m.vrefresh >= 50
            }) {
                push_if_new(m);
            }
            if let Some(m) = best_match(&|m| {
                is_progressive_mode(m)
                    && (m.type_ & DRM_MODE_TYPE_PREFERRED) != 0
                    && m.vrefresh >= 50
            }) {
                push_if_new(m);
            }
            if let Some(m) = best_match(&|m| {
                is_progressive_mode(m)
                    && m.hdisplay == 1920
                    && m.vdisplay == 1080
                    && m.vrefresh >= 50
            }) {
                push_if_new(m);
            }
        }
    }

    if let Some(m) = best_match(&|m| {
        is_progressive_mode(m) && (m.type_ & DRM_MODE_TYPE_PREFERRED) != 0
    }) {
        push_if_new(m);
    }
    if let Some(m) = best_match(&|m| {
        is_progressive_mode(m) && m.hdisplay <= 1920 && m.vdisplay <= 1080
    }) {
        push_if_new(m);
    }
    if let Some(m) = best_match(&|m| (m.type_ & DRM_MODE_TYPE_PREFERRED) != 0) {
        push_if_new(m);
    }
    for &m in modes {
        if is_progressive_mode(&m) && m.hdisplay <= 1920 && m.vdisplay <= 1080 {
            push_if_new(m);
        }
    }
    for &m in modes {
        push_if_new(m);
    }
    out
}

/// Select the ideal HDMI display mode for 60 FPS FPV flight on CardputerZero (Pi CM0).
///
/// - `HdmiOutputMode::Fhd1080p` (Default): prefers progressive `1920x1080@>=50Hz`, then
///   progressive `PREFERRED@>=50Hz`, then progressive `1280x720@>=50Hz`, then `PREFERRED`,
///   then highest-refresh progressive `<=1920x1080`.
/// - `HdmiOutputMode::Hd720p` (Performance): prefers progressive `1280x720@>=50Hz` (2.25x lower
///   scanout memory bandwidth), then progressive `PREFERRED@>=50Hz`, then progressive
///   `1920x1080@>=50Hz`, then `PREFERRED`, then highest-refresh progressive `<=1920x1080`.
#[cfg(test)]
pub fn select_best_mode(modes: &[DrmModeModeInfo], hdmi_mode: HdmiOutputMode) -> DrmModeModeInfo {
    select_candidate_modes(modes, hdmi_mode)
        .into_iter()
        .next()
        .unwrap_or(modes[0])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_mode(w: u16, h: u16, hz: u32, preferred: bool) -> DrmModeModeInfo {
        DrmModeModeInfo {
            hdisplay: w,
            vdisplay: h,
            vrefresh: hz,
            type_: if preferred { DRM_MODE_TYPE_PREFERRED } else { 0 },
            ..Default::default()
        }
    }

    #[test]
    fn test_drm_mode_selection_default_1080p_and_perf_720p() {
        let modes = [
            make_mode(3840, 2160, 30, false),
            make_mode(1920, 1080, 60, true),
            make_mode(1280, 720, 60, false),
            make_mode(640, 480, 60, false),
        ];
        // Default 1080p selects 1920x1080@60
        let fhd = select_best_mode(&modes, HdmiOutputMode::Fhd1080p);
        assert_eq!((fhd.hdisplay, fhd.vdisplay, fhd.vrefresh), (1920, 1080, 60));

        // Performance 720p selects 1280x720@60 even when 1080p@60 is EDID preferred
        let hd = select_best_mode(&modes, HdmiOutputMode::Hd720p);
        assert_eq!((hd.hdisplay, hd.vdisplay, hd.vrefresh), (1280, 720, 60));
    }

    #[test]
    fn test_drm_mode_selection_prefers_720p60_over_1080p30() {
        let modes = [
            make_mode(1920, 1080, 30, true),
            make_mode(1280, 720, 60, false),
            make_mode(640, 480, 60, false),
        ];
        for pref in [HdmiOutputMode::Fhd1080p, HdmiOutputMode::Hd720p] {
            let chosen = select_best_mode(&modes, pref);
            assert_eq!((chosen.hdisplay, chosen.vdisplay, chosen.vrefresh), (1280, 720, 60));
        }
    }

    #[test]
    fn test_drm_mode_selection_falls_back_to_preferred_when_no_720p60() {
        let modes = [
            make_mode(1920, 1080, 60, true),
            make_mode(800, 600, 60, false),
        ];
        let chosen = select_best_mode(&modes, HdmiOutputMode::Hd720p);
        assert_eq!((chosen.hdisplay, chosen.vdisplay, chosen.vrefresh), (1920, 1080, 60));
    }

    #[test]
    fn test_drm_mode_selection_skips_interlaced_1080i_for_progressive() {
        let mut mode_1080i = make_mode(1920, 1080, 60, false);
        mode_1080i.flags = DRM_MODE_FLAG_INTERLACE;
        let mode_1080p = make_mode(1920, 1080, 60, false);
        let mode_720p = make_mode(1280, 720, 60, false);

        // Even when 1080i appears first in EDID, progressive 1080p must be chosen.
        let modes = [mode_1080i, mode_1080p, mode_720p];
        let chosen = select_best_mode(&modes, HdmiOutputMode::Fhd1080p);
        assert_eq!(chosen.flags & DRM_MODE_FLAG_INTERLACE, 0);
        assert_eq!((chosen.hdisplay, chosen.vdisplay, chosen.vrefresh), (1920, 1080, 60));

        // When only 1080i and 720p exist, prefer progressive 720p60 over 1080i60.
        let modes_no_1080p = [mode_1080i, mode_720p];
        let chosen2 = select_best_mode(&modes_no_1080p, HdmiOutputMode::Fhd1080p);
        assert_eq!((chosen2.hdisplay, chosen2.vdisplay, chosen2.vrefresh), (1280, 720, 60));

        // Candidate list keeps 720p60 as immediate fallback after 1080p60.
        let cands = select_candidate_modes(&modes, HdmiOutputMode::Fhd1080p);
        assert_eq!((cands[0].hdisplay, cands[0].vdisplay), (1920, 1080));
        assert_eq!((cands[1].hdisplay, cands[1].vdisplay), (1280, 720));
    }

    #[test]
    fn test_hdmi_connector_type_filter() {
        assert!(is_hdmi_connector(DRM_MODE_CONNECTOR_HDMIA));
        assert!(is_hdmi_connector(DRM_MODE_CONNECTOR_HDMIB));
        assert!(!is_hdmi_connector(1)); // VGA
        assert!(!is_hdmi_connector(16)); // DSI
    }
}
