//! Ultra-fast zero-allocation 320x170 RGB565 3D software rasterizer with a
//! per-pixel 16-bit perspective-correct Z-buffer, solid 3D racing gates,
//! authentic Betaflight OSD + post-flight statistics, and CardputerZero 1.9" menus.

use crate::bots::{BotDrone, BotSwarm};
use crate::bt::{BtDeviceState, BtScanUi};
use crate::config::{CameraProfile, VtxAntenna, VtxChannel, VtxPower};
use crate::config::{
    race_laps_label, AuxBinding, AxisRates, BatteryPack, Config, DisplayOutput, FovPreset,
    GameMode, HdmiLcdBacklight, QuadClass, RateAxisTab, RateField, StickOverlay, UiTheme,
    VisualTheme,
};
use crate::display::{SCREEN_H, SCREEN_W};
use crate::font::{glyph, GLYPH_H, GLYPH_W};
use crate::input::{FlightControlSource, InputManager};
use crate::math::{clampf, Quat, Vec3};
use crate::physics::{QuadState, StickInput};
use crate::dvr::{ReplayClip, ReplayEntry};
use crate::dvr_export::{export_button_label, export_format_badge};
use crate::tracks::{
    GateKind, StructureColor, Track, GATE_BANNER_H, GATE_BANNER_HD, GATE_DIVE_HW, GATE_POST_HW,
    GATE_STILT_HW, GATE_TOP_HW, TRACKS,
};
use crate::wifi::WifiUi;

const UI_W: i32 = SCREEN_W as i32;
const UI_H: i32 = SCREEN_H as i32;
const NEAR_Z: f32 = 0.025;
/// Scale factor mapping 1/z (0 ..= 40.0) into u16 Z-buffer (0 ..= 65000). Larger = closer.
const IZ_SCALE: f32 = 1625.0;
const STICK_TRAIL_LEN: usize = 18;

#[inline(always)]
pub const fn rgb565(r: u8, g: u8, b: u8) -> u16 {
    (((r as u16) & 0xF8) << 8) | (((g as u16) & 0xFC) << 3) | ((b as u16) >> 3)
}

/// Fixed-capacity stack string buffer implementing `core::fmt::Write` so the
/// 60 FPS OSD formats telemetry without heap allocations. Truncates safely on
/// UTF-8 character boundaries when full.
struct StackBuf<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> StackBuf<N> {
    #[inline]
    const fn new() -> Self {
        Self { buf: [0; N], len: 0 }
    }

    #[inline]
    fn as_str(&self) -> &str {
        std::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }
}

impl<const N: usize> std::fmt::Write for StackBuf<N> {
    #[inline]
    fn write_str(&mut self, s: &str) -> std::fmt::Result {
        let avail = N.saturating_sub(self.len);
        if avail == 0 {
            return Ok(());
        }
        let mut take = s.len().min(avail);
        while take > 0 && !s.is_char_boundary(take) {
            take -= 1;
        }
        if take > 0 {
            self.buf[self.len..self.len + take].copy_from_slice(&s.as_bytes()[..take]);
            self.len += take;
        }
        Ok(())
    }
}

#[inline(always)]
fn lerp_rgb565(a: u16, b: u16, t: f32) -> u16 {
    let t = clampf(t, 0.0, 1.0);
    let ar = ((a >> 11) & 0x1F) as f32;
    let ag = ((a >> 5) & 0x3F) as f32;
    let ab = (a & 0x1F) as f32;
    let br = ((b >> 11) & 0x1F) as f32;
    let bg = ((b >> 5) & 0x3F) as f32;
    let bb = (b & 0x1F) as f32;
    let r = (ar + (br - ar) * t) as u16;
    let g = (ag + (bg - ag) * t) as u16;
    let bl = (ab + (bb - ab) * t) as u16;
    ((r & 0x1F) << 11) | ((g & 0x3F) << 5) | (bl & 0x1F)
}

/// Fast zero-float RGB565 alpha blend (`alpha_8` in `0..=8`, where 8 = 100% `src`).
#[inline(always)]
fn blend_rgb565(dst: u16, src: u16, alpha_8: u16) -> u16 {
    if alpha_8 >= 8 {
        return src;
    }
    if alpha_8 == 0 {
        return dst;
    }
    let inv = 8 - alpha_8;
    let r = ((((dst >> 11) & 0x1F) * inv + ((src >> 11) & 0x1F) * alpha_8) >> 3) & 0x1F;
    let g = ((((dst >> 5) & 0x3F) * inv + ((src >> 5) & 0x3F) * alpha_8) >> 3) & 0x3F;
    let b = (((dst & 0x1F) * inv + (src & 0x1F) * alpha_8) >> 3) & 0x1F;
    (r << 11) | (g << 5) | b
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SettingsTab {
    Flight,
    Rates,
    Camera,
    Osd,
    System,
}

impl SettingsTab {
    pub const ALL: [SettingsTab; 5] = [
        SettingsTab::Flight,
        SettingsTab::Rates,
        SettingsTab::Camera,
        SettingsTab::Osd,
        SettingsTab::System,
    ];

    pub fn index(self) -> usize {
        match self {
            Self::Flight => 0,
            Self::Rates => 1,
            Self::Camera => 2,
            Self::Osd => 3,
            Self::System => 4,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Flight => "FLIGHT",
            Self::Rates => "RATES",
            Self::Camera => "CAMERA",
            Self::Osd => "OSD",
            Self::System => "SYSTEM",
        }
    }

    pub fn next(self) -> Self {
        Self::ALL[(self.index() + 1) % Self::ALL.len()]
    }

    pub fn prev(self) -> Self {
        Self::ALL[(self.index() + Self::ALL.len() - 1) % Self::ALL.len()]
    }

    pub fn row_count(self) -> usize {
        match self {
            Self::Flight => 6,
            Self::Rates => 5,
            Self::Camera => 6,
            Self::Osd => 13,
            Self::System => 13,
        }
    }
}

/// Complete 5.8 GHz VTX link parameters for zero-allocation RF interference computation.
#[derive(Copy, Clone, Debug)]
pub struct VtxRfParams {
    pub power: VtxPower,
    pub antenna: VtxAntenna,
    pub channel: VtxChannel,
    /// When true, applies realistic per-channel 5.8 GHz RF behavior (5 GHz Wi-Fi overlap,
    /// wavelength penetration, antenna band-edge VSWR, multipath, and multi-pilot splatter).
    /// Disabled by default so VTX channel selection does not penalize casual flight unless enabled.
    pub channel_sim: bool,
    /// Instantaneous multi-pilot adjacent/co-channel splatter (`0.0..=0.45`) from active AI bots.
    pub bot_splatter: f32,
    /// Flight clock (seconds) for realistic periodic 5 GHz Wi-Fi traffic bursts.
    pub sim_time: f32,
}

impl VtxRfParams {
    #[cfg(test)]
    pub const fn from_power(power: VtxPower) -> Self {
        Self {
            power,
            antenna: VtxAntenna::LinearDipole,
            channel: VtxChannel::R1,
            channel_sim: false,
            bot_splatter: 0.0,
            sim_time: 0.0,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ControllerAction {
    CalibrateSticks,
    BindAux,
    ToggleThrottleMode,
    BtBriefing,
    ToggleWifi,
    ToggleRawDebug,
    NextDevice,
    ResetMapping,
    ZeroImu,
    ScanDevices,
    Back,
}

impl ControllerAction {
    pub fn label(self) -> &'static str {
        match self {
            Self::CalibrateSticks => "CALIBRATE",
            Self::BindAux => "BIND AUX",
            Self::ToggleThrottleMode => "THROTTLE",
            Self::BtBriefing => "ELRS BT",
            Self::ToggleWifi => "WI-FI",
            Self::ToggleRawDebug => "DEBUG",
            Self::NextDevice => "NEXT DEV",
            Self::ResetMapping => "RESET MAP",
            Self::ZeroImu => "ZERO IMU",
            Self::ScanDevices => "SCAN DEV",
            Self::Back => "BACK",
        }
    }
}

/// Returns the contextual action list shown on the Controller Setup screen
/// so only options relevant to the connected hardware (USB/BT, IMU, or None) appear.
pub fn controller_actions(
    ctrl_src: FlightControlSource,
    multi_dev: bool,
    is_bt: bool,
) -> &'static [ControllerAction] {
    match ctrl_src {
        FlightControlSource::Controller if is_bt && multi_dev => &[
            ControllerAction::CalibrateSticks,
            ControllerAction::BindAux,
            ControllerAction::ToggleThrottleMode,
            ControllerAction::BtBriefing,
            ControllerAction::ToggleWifi,
            ControllerAction::ToggleRawDebug,
            ControllerAction::NextDevice,
            ControllerAction::ResetMapping,
        ],
        FlightControlSource::Controller if is_bt => &[
            ControllerAction::CalibrateSticks,
            ControllerAction::BindAux,
            ControllerAction::ToggleThrottleMode,
            ControllerAction::BtBriefing,
            ControllerAction::ToggleWifi,
            ControllerAction::ToggleRawDebug,
            ControllerAction::ResetMapping,
        ],
        FlightControlSource::Controller if multi_dev => &[
            ControllerAction::CalibrateSticks,
            ControllerAction::BindAux,
            ControllerAction::ToggleThrottleMode,
            ControllerAction::ToggleRawDebug,
            ControllerAction::NextDevice,
            ControllerAction::ResetMapping,
        ],
        FlightControlSource::Controller => &[
            ControllerAction::CalibrateSticks,
            ControllerAction::BindAux,
            ControllerAction::ToggleThrottleMode,
            ControllerAction::ToggleRawDebug,
            ControllerAction::ResetMapping,
        ],
        FlightControlSource::ImuSimplified => &[
            ControllerAction::ZeroImu,
            ControllerAction::ScanDevices,
            ControllerAction::BtBriefing,
            ControllerAction::ToggleRawDebug,
            ControllerAction::Back,
        ],
        FlightControlSource::None => &[
            ControllerAction::ScanDevices,
            ControllerAction::BtBriefing,
            ControllerAction::ToggleWifi,
            ControllerAction::ResetMapping,
            ControllerAction::Back,
        ],
    }
}

/// Max action rows shown at once on the Controller left rail (scrolls with a 2px thumb beyond this).
pub const CONTROLLER_VISIBLE_ROWS: usize = 7;

/// Compact Wi-Fi radio badge text/colour for menus.
fn wifi_badge(w: WifiUi, ui: UiColors) -> (&'static str, u16) {
    match w.state {
        None => ("N/A", ui.muted),
        _ if w.busy => ("...", ui.tag),
        Some(false) if w.auto_paused => ("AUTO", ui.tag),
        Some(false) => ("OFF", ui.tag),
        Some(true) => ("ON", ui.warn),
    }
}

#[derive(Copy, Clone)]
struct UiColors {
    bg: u16,
    header_bg: u16,
    header_line: u16,
    title: u16,
    brand_zero: u16,
    tag: u16,
    sel_bg: u16,
    sel_border: u16,
    sel_label: u16,
    sel_val: u16,
    label: u16,
    val: u16,
    muted: u16,
    ok: u16,
    warn: u16,
    accent: u16,
}

fn ui_colors(theme: UiTheme) -> UiColors {
    match theme {
        // Authentic Monokai palette tuned for crisp 1.9" 320x170 RGB565 readability (Default)
        UiTheme::Monokai => UiColors {
            bg: rgb565(39, 40, 34),           // #272822 Monokai background
            header_bg: rgb565(29, 30, 26),    // #1D1E1A deeper header bar
            header_line: rgb565(249, 38, 114),// #F92672 Monokai magenta/pink
            title: rgb565(248, 248, 242),     // #F8F8F2 off-white
            brand_zero: rgb565(249, 38, 114), // #F92672 Monokai pink for "ZERO"
            tag: rgb565(102, 217, 239),       // #66D9EF Monokai cyan
            sel_bg: rgb565(62, 61, 50),       // #3E3D32 Monokai selection
            sel_border: rgb565(230, 219, 116),// #E6DB74 Monokai yellow border
            sel_label: rgb565(166, 226, 46),  // #A6E22E Monokai lime green
            sel_val: rgb565(248, 248, 242),   // #F8F8F2 crisp white value
            label: rgb565(230, 219, 116),     // #E6DB74 Monokai soft yellow
            val: rgb565(253, 151, 31),        // #FD971F Monokai orange
            muted: rgb565(152, 148, 128),     // Monokai comment (lifted for 1.9" LCD)
            ok: rgb565(166, 226, 46),         // #A6E22E green
            warn: rgb565(253, 151, 31),       // #FD971F orange
            accent: rgb565(174, 129, 255),    // #AE81FF Monokai purple
        },
        // Classic StickTime blue-slate palette
        UiTheme::StickTime => UiColors {
            bg: rgb565(12, 16, 26),
            header_bg: rgb565(22, 32, 52),
            header_line: rgb565(65, 140, 240),
            title: rgb565(255, 255, 255),
            brand_zero: rgb565(120, 220, 255),
            tag: rgb565(120, 220, 255),
            sel_bg: rgb565(36, 66, 118),
            sel_border: rgb565(90, 190, 255),
            sel_label: rgb565(255, 230, 80),
            sel_val: rgb565(255, 255, 255),
            label: rgb565(180, 195, 215),
            val: rgb565(135, 200, 235),
            muted: rgb565(145, 160, 180),
            ok: rgb565(70, 240, 110),
            warn: rgb565(240, 160, 50),
            accent: rgb565(90, 220, 255),
        },
        // True #000000 OLED Black palette: turns OLED background pixels completely OFF
        // and uses calm, slightly toned-down accents to minimize static burn-in & power draw.
        UiTheme::OledBlack => UiColors {
            bg: rgb565(0, 0, 0),
            header_bg: rgb565(0, 0, 0),
            header_line: rgb565(72, 188, 224),
            title: rgb565(204, 210, 218),
            brand_zero: rgb565(72, 188, 224),
            tag: rgb565(82, 192, 228),
            sel_bg: rgb565(18, 22, 28),
            sel_border: rgb565(90, 200, 235),
            sel_label: rgb565(120, 220, 125),
            sel_val: rgb565(225, 230, 236),
            label: rgb565(170, 178, 190),
            val: rgb565(220, 168, 68),
            muted: rgb565(96, 104, 116),
            ok: rgb565(105, 215, 110),
            warn: rgb565(225, 145, 58),
            accent: rgb565(155, 130, 225),
        },
    }
}

/// Scale an RGB565 color to ~72% luminance for OLED Full Care OSD dimming (zero-alloc integer math).
#[inline(always)]
const fn dim_rgb565_72(c: u16) -> u16 {
    let r = (((c >> 11) & 0x1F) * 23) >> 5;
    let g = (((c >> 5) & 0x3F) * 23) >> 5;
    let b = ((c & 0x1F) * 23) >> 5;
    (r << 11) | (g << 5) | b
}

#[derive(Copy, Clone)]
struct ThemePalette {
    sky_top: u16,
    sky_horizon: u16,
    ground_near: u16,
    ground_far: u16,
    horizon_line: Option<u16>,
    grid_line: u16,
    active_gate: u16,
    wireframe: bool,
}

fn palette(theme: VisualTheme) -> ThemePalette {
    match theme {
        VisualTheme::Summer => ThemePalette {
            sky_top: rgb565(30, 108, 212),
            sky_horizon: rgb565(155, 206, 240),
            ground_near: rgb565(46, 108, 46),
            ground_far: rgb565(100, 146, 104),
            horizon_line: None,
            grid_line: rgb565(118, 200, 108),
            active_gate: rgb565(255, 110, 20),
            wireframe: false,
        },
        VisualTheme::Evening => ThemePalette {
            sky_top: rgb565(40, 32, 92),
            sky_horizon: rgb565(238, 132, 72),
            ground_near: rgb565(46, 54, 38),
            ground_far: rgb565(104, 82, 64),
            horizon_line: Some(rgb565(245, 155, 88)),
            grid_line: rgb565(140, 150, 96),
            active_gate: rgb565(255, 210, 40),
            wireframe: false,
        },
        VisualTheme::Night => ThemePalette {
            sky_top: rgb565(8, 16, 48),
            sky_horizon: rgb565(30, 46, 104),
            ground_near: rgb565(18, 30, 24),
            ground_far: rgb565(24, 40, 34),
            horizon_line: Some(rgb565(80, 128, 225)),
            grid_line: rgb565(52, 168, 140),
            active_gate: rgb565(0, 255, 180),
            wireframe: false,
        },
        // Redesigned Vector Wireframe:
        // Black sky | Emerald green grid ground | Dark-occluded Neon Cyan/Magenta walls | Hot Orange/Yellow gates!
        VisualTheme::Wireframe => ThemePalette {
            sky_top: rgb565(0, 0, 0),
            sky_horizon: rgb565(4, 12, 24),
            ground_near: rgb565(8, 34, 18),
            ground_far: rgb565(12, 48, 24),
            horizon_line: Some(rgb565(95, 255, 185)),
            grid_line: rgb565(48, 215, 105),
            active_gate: rgb565(255, 115, 20),
            wireframe: true,
        },
    }
}

/// Comic / Cel-Shaded world palette (Borderlands / WebFPVSimulator inspired):
/// posterized sky & ground bands, crisp near-black ink, directional light vector,
/// flat cast ground shadows, hard-edged cumulus clouds, and vibrant gates.
#[derive(Copy, Clone)]
struct CelPalette {
    sun_dir: Vec3,
    sky_bands: [u16; 4],    // [horizon, lower, mid, zenith]
    ground_bands: [u16; 3], // [far, mid, near]
    horizon_line: u16,
    grid_line: u16,
    ground_shadow: u16,
    ink: u16,
    rim_light: u16,
    cloud_lit: u16,
    cloud_shade: u16,
    cloud_ink: u16,
}

fn cel_palette(theme: VisualTheme) -> CelPalette {
    match theme {
        VisualTheme::Summer | VisualTheme::Wireframe => CelPalette {
            sun_dir: Vec3::new(0.46, 0.56, 0.69),
            sky_bands: [
                rgb565(202, 236, 255), // Bright sunny horizon band
                rgb565(112, 194, 248), // Crisp azure lower sky
                rgb565(56, 148, 234),  // Vibrant comic cerulean
                rgb565(28, 96, 204),   // Deep cobalt zenith
            ],
            ground_bands: [
                rgb565(104, 168, 92),  // Sunlit warm distant meadow
                rgb565(64, 140, 58),   // Vivid comic grass mid
                rgb565(46, 116, 48),   // Rich deep foreground turf
            ],
            horizon_line: rgb565(232, 248, 255),
            grid_line: rgb565(82, 156, 72),
            ground_shadow: rgb565(26, 68, 40),
            ink: rgb565(14, 16, 24),
            rim_light: rgb565(255, 248, 212),
            cloud_lit: rgb565(252, 252, 246),
            cloud_shade: rgb565(172, 204, 232),
            cloud_ink: rgb565(34, 52, 82),
        },
        VisualTheme::Evening => CelPalette {
            sun_dir: Vec3::new(0.40, 0.34, 0.85),
            sky_bands: [
                rgb565(255, 188, 86),  // Golden amber horizon
                rgb565(242, 116, 72),  // Comic coral sunset
                rgb565(142, 64, 118),  // Twilight magenta-violet
                rgb565(44, 34, 96),    // Deep indigo zenith
            ],
            ground_bands: [
                rgb565(128, 86, 62),
                rgb565(80, 64, 48),
                rgb565(52, 52, 40),
            ],
            horizon_line: rgb565(255, 226, 128),
            grid_line: rgb565(118, 98, 72),
            ground_shadow: rgb565(28, 26, 42),
            ink: rgb565(18, 12, 24),
            rim_light: rgb565(255, 214, 120),
            cloud_lit: rgb565(255, 206, 128),
            cloud_shade: rgb565(162, 82, 108),
            cloud_ink: rgb565(42, 24, 52),
        },
        VisualTheme::Night => CelPalette {
            sun_dir: Vec3::new(-0.44, 0.58, 0.68),
            sky_bands: [
                rgb565(44, 72, 144),
                rgb565(24, 44, 104),
                rgb565(14, 26, 70),
                rgb565(6, 12, 38),
            ],
            ground_bands: [
                rgb565(30, 52, 56),
                rgb565(20, 38, 38),
                rgb565(14, 28, 26),
            ],
            horizon_line: rgb565(96, 170, 255),
            grid_line: rgb565(44, 132, 122),
            ground_shadow: rgb565(8, 14, 22),
            ink: rgb565(4, 6, 14),
            rim_light: rgb565(168, 224, 255),
            cloud_lit: rgb565(74, 106, 166),
            cloud_shade: rgb565(30, 46, 90),
            cloud_ink: rgb565(10, 16, 36),
        },
    }
}

/// 3-band toon material ramp `(top_lit, side_lit, mid_shade, deep_shadow)` tuned per theme,
/// using warm/cool hue shifts so faces read immediately under comic ink outlines.
fn cel_struct_ramp(color: StructureColor, theme: VisualTheme) -> (u16, u16, u16, u16) {
    match theme {
        VisualTheme::Evening => match color {
            StructureColor::Concrete => (
                rgb565(228, 192, 158),
                rgb565(214, 174, 142),
                rgb565(138, 110, 122),
                rgb565(70, 56, 86),
            ),
            StructureColor::Steel => (
                rgb565(174, 148, 160),
                rgb565(150, 126, 146),
                rgb565(92, 84, 118),
                rgb565(46, 42, 74),
            ),
            StructureColor::RedWhite => (
                rgb565(255, 226, 182),
                rgb565(245, 74, 46),
                rgb565(174, 38, 54),
                rgb565(94, 20, 44),
            ),
            StructureColor::Wood => (
                rgb565(234, 152, 74),
                rgb565(216, 134, 62),
                rgb565(148, 84, 48),
                rgb565(82, 42, 38),
            ),
            StructureColor::DarkWood => (
                rgb565(168, 98, 54),
                rgb565(150, 84, 46),
                rgb565(100, 54, 38),
                rgb565(56, 28, 32),
            ),
            StructureColor::Foliage => (
                rgb565(146, 178, 60),
                rgb565(118, 154, 52),
                rgb565(64, 112, 48),
                rgb565(30, 60, 46),
            ),
            StructureColor::Hay => (
                rgb565(255, 198, 70),
                rgb565(242, 176, 56),
                rgb565(196, 124, 42),
                rgb565(120, 70, 36),
            ),
            StructureColor::PvcWhite => (
                rgb565(255, 248, 238),
                rgb565(250, 236, 222),
                rgb565(216, 202, 212),
                rgb565(174, 160, 184),
            ),
            StructureColor::PlasticBlue => (
                rgb565(106, 206, 255),
                rgb565(68, 168, 240),
                rgb565(46, 122, 198),
                rgb565(32, 86, 156),
            ),
            StructureColor::PlasticYellow => (
                rgb565(255, 236, 86),
                rgb565(255, 214, 52),
                rgb565(234, 174, 34),
                rgb565(196, 132, 32),
            ),
        },
        VisualTheme::Night => match color {
            StructureColor::Concrete => (
                rgb565(126, 148, 178),
                rgb565(108, 130, 160),
                rgb565(70, 88, 116),
                rgb565(36, 46, 70),
            ),
            StructureColor::Steel => (
                rgb565(90, 130, 174),
                rgb565(76, 112, 154),
                rgb565(48, 72, 110),
                rgb565(24, 36, 64),
            ),
            StructureColor::RedWhite => (
                rgb565(184, 202, 224),
                rgb565(196, 54, 70),
                rgb565(126, 32, 54),
                rgb565(66, 18, 38),
            ),
            StructureColor::Wood => (
                rgb565(140, 108, 82),
                rgb565(122, 92, 70),
                rgb565(84, 62, 52),
                rgb565(46, 34, 36),
            ),
            StructureColor::DarkWood => (
                rgb565(98, 74, 58),
                rgb565(84, 62, 48),
                rgb565(58, 42, 38),
                rgb565(32, 22, 28),
            ),
            StructureColor::Foliage => (
                rgb565(56, 140, 86),
                rgb565(44, 118, 74),
                rgb565(26, 82, 60),
                rgb565(14, 46, 42),
            ),
            StructureColor::Hay => (
                rgb565(174, 158, 90),
                rgb565(152, 136, 76),
                rgb565(112, 98, 56),
                rgb565(64, 54, 36),
            ),
            StructureColor::PvcWhite => (
                rgb565(228, 236, 248),
                rgb565(204, 218, 236),
                rgb565(158, 176, 204),
                rgb565(118, 136, 168),
            ),
            StructureColor::PlasticBlue => (
                rgb565(78, 182, 248),
                rgb565(52, 148, 224),
                rgb565(34, 104, 180),
                rgb565(22, 72, 136),
            ),
            StructureColor::PlasticYellow => (
                rgb565(244, 222, 82),
                rgb565(224, 198, 58),
                rgb565(184, 156, 40),
                rgb565(142, 116, 30),
            ),
        },
        _ => match color {
            StructureColor::Concrete => (
                rgb565(218, 214, 202),
                rgb565(198, 196, 190),
                rgb565(138, 148, 164),
                rgb565(82, 92, 114),
            ),
            StructureColor::Steel => (
                rgb565(136, 172, 208),
                rgb565(112, 146, 184),
                rgb565(72, 100, 138),
                rgb565(40, 58, 90),
            ),
            StructureColor::RedWhite => (
                rgb565(248, 244, 232),
                rgb565(238, 62, 52),
                rgb565(184, 38, 44),
                rgb565(112, 24, 42),
            ),
            StructureColor::Wood => (
                rgb565(222, 162, 88),
                rgb565(202, 142, 74),
                rgb565(154, 98, 50),
                rgb565(94, 56, 36),
            ),
            StructureColor::DarkWood => (
                rgb565(158, 106, 62),
                rgb565(140, 90, 52),
                rgb565(102, 64, 38),
                rgb565(62, 36, 26),
            ),
            StructureColor::Foliage => (
                rgb565(104, 206, 74),
                rgb565(82, 182, 64),
                rgb565(44, 138, 52),
                rgb565(22, 84, 46),
            ),
            StructureColor::Hay => (
                rgb565(252, 218, 78),
                rgb565(236, 194, 62),
                rgb565(198, 148, 42),
                rgb565(132, 90, 32),
            ),
            StructureColor::PvcWhite => (
                rgb565(255, 255, 255),
                rgb565(246, 248, 252),
                rgb565(222, 228, 238),
                rgb565(192, 202, 218),
            ),
            StructureColor::PlasticBlue => (
                rgb565(86, 204, 255),
                rgb565(52, 168, 252),
                rgb565(34, 130, 224),
                rgb565(24, 96, 184),
            ),
            StructureColor::PlasticYellow => (
                rgb565(255, 246, 84),
                rgb565(255, 230, 52),
                rgb565(244, 204, 34),
                rgb565(216, 168, 24),
            ),
        },
    }
}

#[derive(Copy, Clone, Debug)]
struct ScreenVert {
    x: f32,
    y: f32,
    iz: f32, // Scaled 1/z (larger = closer)
}

pub struct Renderer {
    pub width: usize,
    pub height: usize,
    pub fb: Vec<u16>,
    zbuf: Vec<u16>,
    focal: f32,
    rng_state: u32,
    /// Zero-allocation ring buffer storing recent (lx, ly, rx, ry) stick positions for OSD trails.
    stick_trail: [(f32, f32, f32, f32); STICK_TRAIL_LEN],
    trail_head: usize,
    trail_len: usize,
    /// Latest Wi-Fi radio snapshot for Controller / Settings -> System menus.
    wifi_ui: WifiUi,
    /// Latest Bluetooth scan panel snapshot for the Controller screen.
    bt_scan_ui: BtScanUi,
    /// True while background Blackbox DVR is recording the active flight (for OSD REC dot).
    dvr_rec_active: bool,
    /// Number of saved `.szr` replay clips shown on the Main Menu DVR briefing card.
    dvr_clip_count: usize,
    /// Smoothed 5.8 GHz analog RF interference level (0.0 = crystal clear, 1.0 = total snow).
    analog_noise: f32,
    /// Accumulated dwell factor (0.0..=1.0) while airborne inside a bad-signal area.
    analog_bad_dwell: f32,
    /// Slowly drifting random RF shimmer level used when resting on the ground.
    analog_ground_jitter: f32,
    /// Frames remaining before refreshing the on-ground random shimmer target.
    analog_ground_hold: u8,
    /// Last observed `quad.flight_time` for pause-safe, frame-rate-independent dwell updates.
    analog_last_flight_time: Option<f32>,
    /// Last observed quad position (prevents dwell advancement while paused).
    analog_last_pos: Option<Vec3>,
    /// Monotonic frame counter driving rolling analog hum bars & H-sync jitter.
    analog_frame: u32,
    /// Simulated HDZero AIO5 VTX temperature in degrees Celsius (rises with RF power/throttle, cools with airflow).
    hdzero_vtx_temp_c: f32,
    /// Reusable 1-row scratch buffer for zero-allocation analog H-sync tearing.
    row_scratch: Vec<u16>,
    /// Reusable per-row scratch buffers for zero-allocation parallel analog/HDZero RF passes.
    analog_tear_scratch: Vec<i32>,
    hdz_slice_scratch: Vec<(u8, u16)>,
    /// Frozen flight framebuffer cached when ESC / Pause is entered so all animations halt cleanly.
    pause_bg: Vec<u16>,
    pause_bg_valid: bool,
    /// Current OLED burn-in protection pixel shift offset in virtual UI pixels (`-2..=2`).
    oled_menu_ox: i32,
    oled_menu_oy: i32,
}

impl Renderer {
    pub fn new() -> Self {
        Self::with_size(SCREEN_W, SCREEN_H)
    }

    pub fn with_size(width: usize, height: usize) -> Self {
        let w = width.max(SCREEN_W);
        let h = height.max(SCREEN_H);
        Self {
            width: w,
            height: h,
            fb: vec![0u16; w * h],
            zbuf: vec![0u16; w * h],
            focal: (w as f32) * 0.5,
            rng_state: 0x51A7_1C09,
            stick_trail: [(0.0, 0.0, 0.0, 0.0); STICK_TRAIL_LEN],
            trail_head: 0,
            trail_len: 0,
            wifi_ui: WifiUi::default(),
            bt_scan_ui: BtScanUi::default(),
            dvr_rec_active: false,
            dvr_clip_count: 0,
            analog_noise: 0.0,
            analog_bad_dwell: 0.0,
            analog_ground_jitter: 0.0,
            analog_ground_hold: 0,
            analog_last_flight_time: None,
            analog_last_pos: None,
            analog_frame: 0,
            hdzero_vtx_temp_c: 42.0,
            row_scratch: vec![0u16; w],
            analog_tear_scratch: vec![0i32; h],
            hdz_slice_scratch: vec![(0u8, 0u16); h],
            pause_bg: Vec::new(),
            pause_bg_valid: false,
            oled_menu_ox: 0,
            oled_menu_oy: 0,
        }
    }

    /// Snapshot the current framebuffer so the Pause menu renders over a completely frozen scene.
    pub fn capture_pause_backdrop(&mut self) {
        if self.pause_bg.len() != self.fb.len() {
            self.pause_bg.resize(self.fb.len(), 0);
        }
        self.pause_bg.copy_from_slice(&self.fb);
        self.pause_bg_valid = true;
    }

    /// Restore the cached frozen pause backdrop into `self.fb`. Returns `false` if cache is invalid.
    pub fn restore_pause_backdrop(&mut self) -> bool {
        if self.pause_bg_valid && self.pause_bg.len() == self.fb.len() {
            self.fb.copy_from_slice(&self.pause_bg);
            true
        } else {
            false
        }
    }

    /// Invalidate the cached pause backdrop (e.g., when resuming flight or changing visual settings).
    pub fn clear_pause_backdrop(&mut self) {
        self.pause_bg_valid = false;
    }

    /// Deterministic 16-step +/-2 UI pixel orbit (1 step every 15 s) for OLED burn-in protection.
    #[inline]
    pub fn oled_orbit_offset(time_secs: f32) -> (i32, i32) {
        const ORBIT: [(i32, i32); 16] = [
            (0, 0),
            (1, 0),
            (2, 0),
            (2, 1),
            (2, 2),
            (1, 2),
            (0, 2),
            (-1, 2),
            (-2, 2),
            (-2, 1),
            (-2, 0),
            (-2, -1),
            (-2, -2),
            (-1, -2),
            (0, -2),
            (1, -2),
        ];
        let step = ((time_secs.max(0.0) / 15.0) as usize) % ORBIT.len();
        ORBIT[step]
    }

    /// Updates the Wi-Fi radio snapshot shown in menus (cheap copy, no allocation).
    pub fn set_wifi_ui(&mut self, wifi: WifiUi) {
        self.wifi_ui = wifi;
    }

    /// Updates the live Bluetooth scanner snapshot shown on the Controller screen.
    pub fn set_bt_scan_ui(&mut self, bt: BtScanUi) {
        self.bt_scan_ui = bt;
    }

    /// Updates background DVR indicator & saved clip count (zero allocation).
    pub fn set_dvr_status(&mut self, rec_active: bool, clip_count: usize) {
        self.dvr_rec_active = rec_active;
        self.dvr_clip_count = clip_count;
    }

    /// Dynamically switch internal render resolution (e.g. 320x170 <-> 640x360 <-> 960x540).
    /// Zero allocations when `(width, height)` is unchanged.
    pub fn set_size(&mut self, width: usize, height: usize) {
        let w = width.max(SCREEN_W);
        let h = height.max(SCREEN_H);
        if self.width == w && self.height == h {
            return;
        }
        self.width = w;
        self.height = h;
        let len = w * h;
        self.fb.resize(len, 0);
        self.zbuf.resize(len, 0);
        self.row_scratch.resize(w, 0);
        self.analog_tear_scratch.resize(h, 0);
        self.hdz_slice_scratch.resize(h, (0u8, 0u16));
        self.pause_bg_valid = false;
        self.focal = (w as f32) * 0.5;
    }

    #[inline(always)]
    fn w(&self) -> i32 {
        self.width as i32
    }

    #[inline(always)]
    fn h(&self) -> i32 {
        self.height as i32
    }

    #[inline(always)]
    fn half_w(&self) -> f32 {
        (self.width as f32) * 0.5
    }

    #[inline(always)]
    fn half_h(&self) -> f32 {
        (self.height as f32) * 0.5
    }

    #[inline(always)]
    fn ui_scale(&self) -> i32 {
        (self.width / SCREEN_W).min(self.height / SCREEN_H).max(1) as i32
    }

    #[inline(always)]
    fn ui_origin(&self) -> (i32, i32) {
        let s = self.ui_scale();
        (
            (self.w() - UI_W * s) / 2 + self.oled_menu_ox * s,
            (self.h() - UI_H * s) / 2 + self.oled_menu_oy * s,
        )
    }

    fn ui_fill_rect(&mut self, vx: i32, vy: i32, vw: i32, vh: i32, color: u16) {
        let s = self.ui_scale();
        let (ox, oy) = self.ui_origin();
        self.fill_rect(ox + vx * s, oy + vy * s, vw * s, vh * s, color);
    }

    fn ui_draw_rect(&mut self, vx: i32, vy: i32, vw: i32, vh: i32, color: u16) {
        let s = self.ui_scale();
        let (ox, oy) = self.ui_origin();
        self.draw_rect_thick(ox + vx * s, oy + vy * s, vw * s, vh * s, s, color);
    }

    fn ui_draw_hline(&mut self, vx0: i32, vx1: i32, vy: i32, color: u16) {
        let s = self.ui_scale();
        let (ox, oy) = self.ui_origin();
        let x0 = vx0.min(vx1);
        let len = (vx1 - vx0).abs() + 1;
        self.fill_rect(ox + x0 * s, oy + vy * s, len * s, s, color);
    }

    fn ui_draw_vline(&mut self, vx: i32, vy0: i32, vy1: i32, color: u16) {
        let s = self.ui_scale();
        let (ox, oy) = self.ui_origin();
        let y0 = vy0.min(vy1);
        let len = (vy1 - vy0).abs() + 1;
        self.fill_rect(ox + vx * s, oy + y0 * s, s, len * s, color);
    }

    fn ui_draw_text(&mut self, vx: i32, vy: i32, text: &str, color: u16, scale: i32, outline: bool) {
        let s = self.ui_scale();
        let (ox, oy) = self.ui_origin();
        self.draw_text(ox + vx * s, oy + vy * s, text, color, scale * s, outline);
    }

    /// Translucent rectangle fill blended over the existing framebuffer (`alpha_8` in `0..=8`).
    pub fn fill_rect_alpha(&mut self, x: i32, y: i32, w: i32, h: i32, color: u16, alpha_8: u16) {
        if alpha_8 >= 8 {
            self.fill_rect(x, y, w, h, color);
            return;
        }
        if alpha_8 == 0 {
            return;
        }
        let x0 = x.max(0);
        let y0 = y.max(0);
        let x1 = (x + w).min(self.w());
        let y1 = (y + h).min(self.h());
        if x0 >= x1 || y0 >= y1 {
            return;
        }
        let stride = self.width;
        for py in y0..y1 {
            let row = (py as usize) * stride;
            let slice = &mut self.fb[row + (x0 as usize)..row + (x1 as usize)];
            for px in slice.iter_mut() {
                *px = blend_rgb565(*px, color, alpha_8);
            }
        }
    }

    fn ui_fill_rect_alpha(&mut self, vx: i32, vy: i32, vw: i32, vh: i32, color: u16, alpha_8: u16) {
        let s = self.ui_scale();
        let (ox, oy) = self.ui_origin();
        self.fill_rect_alpha(ox + vx * s, oy + vy * s, vw * s, vh * s, color, alpha_8);
    }

    #[allow(clippy::too_many_arguments)]
    fn ui_draw_panel(&mut self, vx: i32, vy: i32, vw: i32, vh: i32, bg: u16, border: u16, alpha_8: u16) {
        self.ui_fill_rect_alpha(vx, vy, vw, vh, bg, alpha_8);
        self.ui_draw_rect(vx, vy, vw, vh, border);
    }

    fn ui_draw_line(&mut self, vx0: i32, vy0: i32, vx1: i32, vy1: i32, color: u16) {
        let s = self.ui_scale();
        let (ox, oy) = self.ui_origin();
        let x0 = ox + vx0 * s + s / 2;
        let y0 = oy + vy0 * s + s / 2;
        let x1 = ox + vx1 * s + s / 2;
        let y1 = oy + vy1 * s + s / 2;
        self.draw_line(x0, y0, x1, y1, color);
        if s >= 2 {
            self.draw_line(x0, y0 + 1, x1, y1 + 1, color);
        }
    }

    pub fn reset_stick_trail(&mut self) {
        self.trail_head = 0;
        self.trail_len = 0;
        self.analog_noise = 0.0;
        self.analog_bad_dwell = 0.0;
        self.analog_ground_jitter = 0.0;
        self.analog_ground_hold = 0;
        self.analog_last_flight_time = None;
        self.analog_last_pos = None;
        self.hdzero_vtx_temp_c = 42.0;
    }

    pub fn push_stick_trail(&mut self, lx: f32, ly: f32, rx: f32, ry: f32) {
        self.stick_trail[self.trail_head] = (lx, ly, rx, ry);
        self.trail_head = (self.trail_head + 1) % STICK_TRAIL_LEN;
        if self.trail_len < STICK_TRAIL_LEN {
            self.trail_len += 1;
        }
    }

    #[inline(always)]
    pub fn put_pixel(&mut self, x: i32, y: i32, color: u16) {
        if x >= 0 && x < self.w() && y >= 0 && y < self.h() {
            self.fb[(y as usize) * self.width + (x as usize)] = color;
        }
    }

    pub fn clear(&mut self, color: u16) {
        self.fb.fill(color);
    }

    pub fn fill_rect(&mut self, x: i32, y: i32, w: i32, h: i32, color: u16) {
        let x0 = x.max(0);
        let y0 = y.max(0);
        let x1 = (x + w).min(self.w());
        let y1 = (y + h).min(self.h());
        if x0 >= x1 || y0 >= y1 {
            return;
        }
        let stride = self.width;
        for py in y0..y1 {
            let row = (py as usize) * stride;
            self.fb[row + (x0 as usize)..row + (x1 as usize)].fill(color);
        }
    }

    pub fn draw_rect(&mut self, x: i32, y: i32, w: i32, h: i32, color: u16) {
        if w <= 0 || h <= 0 {
            return;
        }
        self.draw_hline(x, x + w - 1, y, color);
        self.draw_hline(x, x + w - 1, y + h - 1, color);
        self.draw_vline(x, y, y + h - 1, color);
        self.draw_vline(x + w - 1, y, y + h - 1, color);
    }

    fn draw_rect_thick(&mut self, x: i32, y: i32, w: i32, h: i32, thick: i32, color: u16) {
        if w <= 0 || h <= 0 || thick <= 0 {
            return;
        }
        if thick == 1 {
            self.draw_rect(x, y, w, h, color);
            return;
        }
        self.fill_rect(x, y, w, thick, color);
        self.fill_rect(x, y + h - thick, w, thick, color);
        self.fill_rect(x, y, thick, h, color);
        self.fill_rect(x + w - thick, y, thick, h, color);
    }

    #[inline]
    fn draw_hline(&mut self, x0: i32, x1: i32, y: i32, color: u16) {
        if y < 0 || y >= self.h() {
            return;
        }
        let lx = x0.min(x1).max(0);
        let rx = x0.max(x1).min(self.w() - 1);
        if lx <= rx {
            let row = (y as usize) * self.width;
            self.fb[row + (lx as usize)..=row + (rx as usize)].fill(color);
        }
    }

    #[inline]
    fn draw_vline(&mut self, x: i32, y0: i32, y1: i32, color: u16) {
        if x < 0 || x >= self.w() {
            return;
        }
        let ty = y0.min(y1).max(0);
        let by = y0.max(y1).min(self.h() - 1);
        let stride = self.width;
        for y in ty..=by {
            self.fb[(y as usize) * stride + (x as usize)] = color;
        }
    }

    pub fn draw_line(&mut self, mut x0: i32, mut y0: i32, x1: i32, y1: i32, color: u16) {
        let dx = (x1 - x0).abs();
        let sx = if x0 < x1 { 1 } else { -1 };
        let dy = -(y1 - y0).abs();
        let sy = if y0 < y1 { 1 } else { -1 };
        let mut err = dx + dy;
        loop {
            self.put_pixel(x0, y0, color);
            if x0 == x1 && y0 == y1 {
                break;
            }
            let e2 = 2 * err;
            if e2 >= dy {
                err += dy;
                x0 += sx;
            }
            if e2 <= dx {
                err += dx;
                y0 += sy;
            }
        }
    }

    /// Z-buffered Bresenham line with linear `1/z` interpolation and proportional Z-bias
    /// so foreground outlines never Z-fight their own face and distant back edges NEVER bleed through nearer walls.
    #[allow(clippy::too_many_arguments)]
    fn draw_line_z(
        &mut self,
        mut x0: i32,
        mut y0: i32,
        iz0: f32,
        x1: i32,
        y1: i32,
        iz1: f32,
        color: u16,
        write_z: bool,
    ) {
        let w = self.w();
        let h = self.h();
        let stride = self.width;
        let dx = (x1 - x0).abs();
        let dy_abs = (y1 - y0).abs();
        let steps = dx.max(dy_abs);
        let sx = if x0 < x1 { 1 } else { -1 };
        let dy = -dy_abs;
        let sy = if y0 < y1 { 1 } else { -1 };
        let mut err = dx + dy;
        let diz = if steps > 0 { (iz1 - iz0) / (steps as f32) } else { 0.0 };
        let mut iz = iz0;

        for _ in 0..=steps {
            if x0 >= 0 && x0 < w && y0 >= 0 && y0 < h {
                let idx = (y0 as usize) * stride + (x0 as usize);
                // Proportional ~1.5% depth tolerance (at least 2 u16 units, max 96) beats own-face quantization
                // while rejecting any back wall behind the foreground surface!
                let bias = (iz * 0.015).clamp(2.0, 96.0);
                let z_test = ((iz + bias) as i32).clamp(1, 65535) as u16;
                if z_test >= self.zbuf[idx] {
                    if write_z {
                        let z_store = (iz as i32).clamp(1, 65535) as u16;
                        if z_store > self.zbuf[idx] {
                            self.zbuf[idx] = z_store;
                        }
                    }
                    self.fb[idx] = color;
                }
            }
            if x0 == x1 && y0 == y1 {
                break;
            }
            let e2 = 2 * err;
            if e2 >= dy {
                err += dy;
                x0 += sx;
            }
            if e2 <= dx {
                err += dx;
                y0 += sy;
            }
            iz += diz;
        }
    }

    /// Per-pixel perspective-correct Z-buffered triangle rasterizer!
    fn fill_tri_z(&mut self, v0: ScreenVert, v1: ScreenVert, v2: ScreenVert, color: u16) {
        let mut v = [v0, v1, v2];
        if v[0].y > v[1].y { v.swap(0, 1); }
        if v[1].y > v[2].y { v.swap(1, 2); }
        if v[0].y > v[1].y { v.swap(0, 1); }

        let total_h = v[2].y - v[0].y;
        if total_h < 0.25 {
            return;
        }

        let w = self.w();
        let h = self.h();
        let stride = self.width;
        let y_start = (v[0].y.ceil() as i32).max(0);
        let y_end = (v[2].y.floor() as i32).min(h - 1);
        if y_start > y_end {
            return;
        }

        let inv_total_h = 1.0 / total_h;
        let dxa_dy = (v[2].x - v[0].x) * inv_total_h;
        let diza_dy = (v[2].iz - v[0].iz) * inv_total_h;
        let dy0 = y_start as f32 - v[0].y;
        let mut xa_l = v[0].x + dxa_dy * dy0;
        let mut iza_l = v[0].iz + diza_dy * dy0;

        let h_top = v[1].y - v[0].y;
        let h_bot = v[2].y - v[1].y;
        // Split scanlines so `fy < v[1].y` is evaluated once per triangle instead of per row.
        let y_mid = ((v[1].y.ceil() as i32) - 1).min(y_end);

        let drew_top = h_top > 1e-4 && y_start <= y_mid;
        if drew_top {
            let inv_h_top = 1.0 / h_top;
            let dxb_dy = (v[1].x - v[0].x) * inv_h_top;
            let dizb_dy = (v[1].iz - v[0].iz) * inv_h_top;
            let mut xb_l = v[0].x + dxb_dy * dy0;
            let mut izb_l = v[0].iz + dizb_dy * dy0;

            for y in y_start..=y_mid {
                let (xa, xb, iza, izb) = if xa_l <= xb_l {
                    (xa_l, xb_l, iza_l, izb_l)
                } else {
                    (xb_l, xa_l, izb_l, iza_l)
                };
                let x_start = (xa.ceil() as i32).max(0);
                let x_end = (xb.floor() as i32).min(w - 1);
                if x_start <= x_end {
                    let dx = xb - xa;
                    let diz_dx = if dx > 1e-4 { (izb - iza) / dx } else { 0.0 };
                    let span = (x_end - x_start) as usize;
                    let iz0 = (iza + diz_dx * (x_start as f32 - xa)).clamp(1.0, 65000.0);
                    let iz1 = (iz0 + diz_dx * span as f32).clamp(1.0, 65000.0);
                    let mut iz_fp = (iz0 * 16384.0) as i32;
                    let diz_fp = if span > 0 {
                        (((iz1 - iz0) * 16384.0) / span as f32) as i32
                    } else {
                        0
                    };

                    let row = (y as usize) * stride;
                    let xs = row + (x_start as usize);
                    let xe = row + (x_end as usize);
                    let z_slice = &mut self.zbuf[xs..=xe];
                    let f_slice = &mut self.fb[xs..=xe];
                    for (zb, fb) in z_slice.iter_mut().zip(f_slice.iter_mut()) {
                        let zu = (iz_fp >> 14) as u16;
                        if zu > *zb {
                            *zb = zu;
                            *fb = color;
                        }
                        iz_fp += diz_fp;
                    }
                }
                xa_l += dxa_dy;
                iza_l += diza_dy;
                xb_l += dxb_dy;
                izb_l += dizb_dy;
            }
        }

        let y_bot_start = if drew_top { (y_mid + 1).max(y_start) } else { y_start };
        if h_bot > 1e-4 && y_bot_start <= y_end {
            let dy_a = y_bot_start as f32 - v[0].y;
            xa_l = v[0].x + dxa_dy * dy_a;
            iza_l = v[0].iz + diza_dy * dy_a;
            let inv_h_bot = 1.0 / h_bot;
            let dxb_dy = (v[2].x - v[1].x) * inv_h_bot;
            let dizb_dy = (v[2].iz - v[1].iz) * inv_h_bot;
            let dy_b = y_bot_start as f32 - v[1].y;
            let mut xb_l = v[1].x + dxb_dy * dy_b;
            let mut izb_l = v[1].iz + dizb_dy * dy_b;

            for y in y_bot_start..=y_end {
                let (xa, xb, iza, izb) = if xa_l <= xb_l {
                    (xa_l, xb_l, iza_l, izb_l)
                } else {
                    (xb_l, xa_l, izb_l, iza_l)
                };
                let x_start = (xa.ceil() as i32).max(0);
                let x_end = (xb.floor() as i32).min(w - 1);
                if x_start <= x_end {
                    let dx = xb - xa;
                    let diz_dx = if dx > 1e-4 { (izb - iza) / dx } else { 0.0 };
                    let span = (x_end - x_start) as usize;
                    let iz0 = (iza + diz_dx * (x_start as f32 - xa)).clamp(1.0, 65000.0);
                    let iz1 = (iz0 + diz_dx * span as f32).clamp(1.0, 65000.0);
                    let mut iz_fp = (iz0 * 16384.0) as i32;
                    let diz_fp = if span > 0 {
                        (((iz1 - iz0) * 16384.0) / span as f32) as i32
                    } else {
                        0
                    };

                    let row = (y as usize) * stride;
                    let xs = row + (x_start as usize);
                    let xe = row + (x_end as usize);
                    let z_slice = &mut self.zbuf[xs..=xe];
                    let f_slice = &mut self.fb[xs..=xe];
                    for (zb, fb) in z_slice.iter_mut().zip(f_slice.iter_mut()) {
                        let zu = (iz_fp >> 14) as u16;
                        if zu > *zb {
                            *zb = zu;
                            *fb = color;
                        }
                        iz_fp += diz_fp;
                    }
                }
                xa_l += dxa_dy;
                iza_l += diza_dy;
                xb_l += dxb_dy;
                izb_l += dizb_dy;
            }
        }
    }

    /// Ultra-fast flat-filled triangle without Z-test/Z-write (used for unified cel ground shadows & sky clouds).
    fn fill_tri_flat(&mut self, v0: ScreenVert, v1: ScreenVert, v2: ScreenVert, color: u16) {
        let mut v = [v0, v1, v2];
        if v[0].y > v[1].y { v.swap(0, 1); }
        if v[1].y > v[2].y { v.swap(1, 2); }
        if v[0].y > v[1].y { v.swap(0, 1); }

        let total_h = v[2].y - v[0].y;
        if total_h < 0.25 {
            return;
        }

        let w = self.w();
        let h = self.h();
        let stride = self.width;
        let y_start = (v[0].y.ceil() as i32).max(0);
        let y_end = (v[2].y.floor() as i32).min(h - 1);
        if y_start > y_end {
            return;
        }

        let inv_total_h = 1.0 / total_h;
        let dxa_dy = (v[2].x - v[0].x) * inv_total_h;
        let dy0 = y_start as f32 - v[0].y;
        let mut xa_l = v[0].x + dxa_dy * dy0;

        let h_top = v[1].y - v[0].y;
        let h_bot = v[2].y - v[1].y;
        let y_mid = ((v[1].y.ceil() as i32) - 1).min(y_end);

        let drew_top = h_top > 1e-4 && y_start <= y_mid;
        if drew_top {
            let dxb_dy = (v[1].x - v[0].x) / h_top;
            let mut xb_l = v[0].x + dxb_dy * dy0;
            for y in y_start..=y_mid {
                let (xa, xb) = if xa_l <= xb_l { (xa_l, xb_l) } else { (xb_l, xa_l) };
                let x_start = (xa.ceil() as i32).max(0);
                let x_end = (xb.floor() as i32).min(w - 1);
                if x_start <= x_end {
                    let row = (y as usize) * stride;
                    self.fb[row + (x_start as usize)..=row + (x_end as usize)].fill(color);
                }
                xa_l += dxa_dy;
                xb_l += dxb_dy;
            }
        }

        let y_bot_start = if drew_top { (y_mid + 1).max(y_start) } else { y_start };
        if h_bot > 1e-4 && y_bot_start <= y_end {
            let dy_a = y_bot_start as f32 - v[0].y;
            xa_l = v[0].x + dxa_dy * dy_a;
            let dxb_dy = (v[2].x - v[1].x) / h_bot;
            let mut xb_l = v[1].x + dxb_dy * (y_bot_start as f32 - v[1].y);
            for y in y_bot_start..=y_end {
                let (xa, xb) = if xa_l <= xb_l { (xa_l, xb_l) } else { (xb_l, xa_l) };
                let x_start = (xa.ceil() as i32).max(0);
                let x_end = (xb.floor() as i32).min(w - 1);
                if x_start <= x_end {
                    let row = (y as usize) * stride;
                    self.fb[row + (x_start as usize)..=row + (x_end as usize)].fill(color);
                }
                xa_l += dxa_dy;
                xb_l += dxb_dy;
            }
        }
    }

    /// Z-buffered triangle rasterizer with comic pen hatching (`hatch_mode`: 1 = single `/`, 2 = cross `/` + `\`).
    /// Strokes automatically drop out past ~41m so distant geometry stays clean and shimmer-free.
    fn fill_tri_z_hatched(
        &mut self,
        v0: ScreenVert,
        v1: ScreenVert,
        v2: ScreenVert,
        color: u16,
        hatch_color: u16,
        hatch_mode: u8,
    ) {
        const HATCH_MIN_Z: u16 = (IZ_SCALE / 41.0) as u16;
        if hatch_mode == 0 {
            self.fill_tri_z(v0, v1, v2, color);
            return;
        }
        let mut v = [v0, v1, v2];
        if v[0].y > v[1].y { v.swap(0, 1); }
        if v[1].y > v[2].y { v.swap(1, 2); }
        if v[0].y > v[1].y { v.swap(0, 1); }

        let total_h = v[2].y - v[0].y;
        if total_h < 0.25 {
            return;
        }

        let w = self.w();
        let h = self.h();
        let stride = self.width;
        let y_start = (v[0].y.ceil() as i32).max(0);
        let y_end = (v[2].y.floor() as i32).min(h - 1);
        if y_start > y_end {
            return;
        }

        let inv_total_h = 1.0 / total_h;
        let dxa_dy = (v[2].x - v[0].x) * inv_total_h;
        let diza_dy = (v[2].iz - v[0].iz) * inv_total_h;
        let dy0 = y_start as f32 - v[0].y;
        let mut xa_l = v[0].x + dxa_dy * dy0;
        let mut iza_l = v[0].iz + diza_dy * dy0;

        let h_top = v[1].y - v[0].y;
        let h_bot = v[2].y - v[1].y;
        let y_mid = ((v[1].y.ceil() as i32) - 1).min(y_end);
        let cross = hatch_mode >= 2;

        #[inline(always)]
        #[allow(clippy::too_many_arguments)]
        fn raster_hatch_span(
            zbuf: &mut [u16],
            fb: &mut [u16],
            stride: usize,
            w: i32,
            y: i32,
            xa: f32,
            xb: f32,
            iza: f32,
            izb: f32,
            color: u16,
            hatch_color: u16,
            cross: bool,
        ) {
            let x_start = (xa.ceil() as i32).max(0);
            let x_end = (xb.floor() as i32).min(w - 1);
            if x_start > x_end {
                return;
            }
            let dx = xb - xa;
            let diz_dx = if dx > 1e-4 { (izb - iza) / dx } else { 0.0 };
            let span = (x_end - x_start) as usize;
            let iz0 = (iza + diz_dx * (x_start as f32 - xa)).clamp(1.0, 65000.0);
            let iz1 = (iz0 + diz_dx * span as f32).clamp(1.0, 65000.0);
            let mut iz_fp = (iz0 * 16384.0) as i32;
            let diz_fp = if span > 0 {
                (((iz1 - iz0) * 16384.0) / span as f32) as i32
            } else {
                0
            };

            let row = (y as usize) * stride;
            let xs = row + (x_start as usize);
            let xe = row + (x_end as usize);
            let z_slice = &mut zbuf[xs..=xe];
            let f_slice = &mut fb[xs..=xe];

            if iz0 < HATCH_MIN_Z as f32 && iz1 < HATCH_MIN_Z as f32 {
                for (zb, fb_px) in z_slice.iter_mut().zip(f_slice.iter_mut()) {
                    let zu = (iz_fp >> 14) as u16;
                    if zu > *zb {
                        *zb = zu;
                        *fb_px = color;
                    }
                    iz_fp += diz_fp;
                }
            } else if cross {
                for (x, (zb, fb_px)) in (x_start..).zip(z_slice.iter_mut().zip(f_slice.iter_mut())) {
                    let zu = (iz_fp >> 14) as u16;
                    if zu > *zb {
                        *zb = zu;
                        let is_stroke = zu >= HATCH_MIN_Z && (((x + y) & 3) == 0 || ((x - y) & 3) == 0);
                        *fb_px = if is_stroke { hatch_color } else { color };
                    }
                    iz_fp += diz_fp;
                }
            } else {
                for (x, (zb, fb_px)) in (x_start..).zip(z_slice.iter_mut().zip(f_slice.iter_mut())) {
                    let zu = (iz_fp >> 14) as u16;
                    if zu > *zb {
                        *zb = zu;
                        let is_stroke = zu >= HATCH_MIN_Z && ((x + y) & 3) == 0;
                        *fb_px = if is_stroke { hatch_color } else { color };
                    }
                    iz_fp += diz_fp;
                }
            }
        }

        let drew_top = h_top > 1e-4 && y_start <= y_mid;
        if drew_top {
            let inv_h_top = 1.0 / h_top;
            let dxb_dy = (v[1].x - v[0].x) * inv_h_top;
            let dizb_dy = (v[1].iz - v[0].iz) * inv_h_top;
            let mut xb_l = v[0].x + dxb_dy * dy0;
            let mut izb_l = v[0].iz + dizb_dy * dy0;
            for y in y_start..=y_mid {
                let (xa, xb, iza, izb) = if xa_l <= xb_l {
                    (xa_l, xb_l, iza_l, izb_l)
                } else {
                    (xb_l, xa_l, izb_l, iza_l)
                };
                raster_hatch_span(&mut self.zbuf, &mut self.fb, stride, w, y, xa, xb, iza, izb, color, hatch_color, cross);
                xa_l += dxa_dy;
                iza_l += diza_dy;
                xb_l += dxb_dy;
                izb_l += dizb_dy;
            }
        }

        let y_bot_start = if drew_top { (y_mid + 1).max(y_start) } else { y_start };
        if h_bot > 1e-4 && y_bot_start <= y_end {
            let dy_a = y_bot_start as f32 - v[0].y;
            xa_l = v[0].x + dxa_dy * dy_a;
            iza_l = v[0].iz + diza_dy * dy_a;
            let inv_h_bot = 1.0 / h_bot;
            let dxb_dy = (v[2].x - v[1].x) * inv_h_bot;
            let dizb_dy = (v[2].iz - v[1].iz) * inv_h_bot;
            let dy_b = y_bot_start as f32 - v[1].y;
            let mut xb_l = v[1].x + dxb_dy * dy_b;
            let mut izb_l = v[1].iz + dizb_dy * dy_b;
            for y in y_bot_start..=y_end {
                let (xa, xb, iza, izb) = if xa_l <= xb_l {
                    (xa_l, xb_l, iza_l, izb_l)
                } else {
                    (xb_l, xa_l, izb_l, iza_l)
                };
                raster_hatch_span(&mut self.zbuf, &mut self.fb, stride, w, y, xa, xb, iza, izb, color, hatch_color, cross);
                xa_l += dxa_dy;
                iza_l += diza_dy;
                xb_l += dxb_dy;
                izb_l += dizb_dy;
            }
        }
    }

    pub fn draw_text(&mut self, x: i32, y: i32, text: &str, color: u16, scale: i32, outline: bool) {
        let mut cx = x;
        let adv = (GLYPH_W + 1) * scale;
        let black = rgb565(0, 0, 0);
        let ol = (scale / 2).max(1);
        for &b in text.as_bytes() {
            let g = glyph(b);
            if outline {
                for (col_idx, &col) in g.iter().enumerate() {
                    for row in 0..GLYPH_H {
                        if (col & (1 << row)) != 0 {
                            let px = cx + (col_idx as i32) * scale;
                            let py = y + row * scale;
                            self.fill_rect(px - ol, py, scale + ol * 2, scale, black);
                            self.fill_rect(px, py - ol, scale, scale + ol * 2, black);
                        }
                    }
                }
            }
            for (col_idx, &col) in g.iter().enumerate() {
                for row in 0..GLYPH_H {
                    if (col & (1 << row)) != 0 {
                        let px = cx + (col_idx as i32) * scale;
                        let py = y + row * scale;
                        if scale == 1 {
                            self.put_pixel(px, py, color);
                        } else {
                            self.fill_rect(px, py, scale, scale, color);
                        }
                    }
                }
            }
            cx += adv;
        }
    }

    #[inline(always)]
    fn world_to_cam(p: Vec3, cam_pos: Vec3, cam_rot_inv: Quat) -> Vec3 {
        cam_rot_inv.rotate(p.sub(cam_pos))
    }

    #[inline(always)]
    fn project_sv(&self, c: Vec3) -> ScreenVert {
        let inv_z = 1.0 / c.z;
        ScreenVert {
            x: self.half_w() + c.x * self.focal * inv_z,
            y: self.half_h() - c.y * self.focal * inv_z,
            iz: (inv_z * IZ_SCALE).clamp(1.0, 65000.0),
        }
    }

    /// Exact zero-safe Cohen-Sutherland 2D line clipper that also linearly clips `iz`.
    fn clip_line_2d_z(
        &self,
        mut x0: f32,
        mut y0: f32,
        mut iz0: f32,
        mut x1: f32,
        mut y1: f32,
        mut iz1: f32,
    ) -> Option<(i32, i32, f32, i32, i32, f32)> {
        const XMIN: f32 = 0.0;
        const YMIN: f32 = 0.0;
        let xmax: f32 = (self.w() - 1) as f32;
        let ymax: f32 = (self.h() - 1) as f32;

        let outcode = |x: f32, y: f32| -> u8 {
            let mut c = 0u8;
            if x < XMIN { c |= 1; } else if x > xmax { c |= 2; }
            if y < YMIN { c |= 4; } else if y > ymax { c |= 8; }
            c
        };

        let mut c0 = outcode(x0, y0);
        let mut c1 = outcode(x1, y1);
        for _ in 0..8 {
            if (c0 | c1) == 0 {
                return Some((x0.round() as i32, y0.round() as i32, iz0, x1.round() as i32, y1.round() as i32, iz1));
            }
            if (c0 & c1) != 0 {
                return None;
            }
            let out = if c0 != 0 { c0 } else { c1 };
            let (nx, ny, t) = if (out & 8) != 0 {
                let dy = y1 - y0;
                if dy.abs() < 1e-6 { return None; }
                let t = (ymax - y0) / dy;
                (x0 + (x1 - x0) * t, ymax, t)
            } else if (out & 4) != 0 {
                let dy = y1 - y0;
                if dy.abs() < 1e-6 { return None; }
                let t = (YMIN - y0) / dy;
                (x0 + (x1 - x0) * t, YMIN, t)
            } else if (out & 2) != 0 {
                let dx = x1 - x0;
                if dx.abs() < 1e-6 { return None; }
                let t = (xmax - x0) / dx;
                (xmax, y0 + (y1 - y0) * t, t)
            } else {
                let dx = x1 - x0;
                if dx.abs() < 1e-6 { return None; }
                let t = (XMIN - x0) / dx;
                (XMIN, y0 + (y1 - y0) * t, t)
            };
            let niz = iz0 + (iz1 - iz0) * t;
            if out == c0 {
                x0 = nx;
                y0 = ny;
                iz0 = niz;
                c0 = outcode(x0, y0);
            } else {
                x1 = nx;
                y1 = ny;
                iz1 = niz;
                c1 = outcode(x1, y1);
            }
        }
        None
    }

    /// Draw a 3D ground grid line immediately (no Z-write so 3D geometry always renders cleanly on top).
    fn draw_ground_line(&mut self, a: Vec3, b: Vec3, cam_pos: Vec3, cam_inv: Quat, color: u16) {
        let mut ca = Self::world_to_cam(a, cam_pos, cam_inv);
        let mut cb = Self::world_to_cam(b, cam_pos, cam_inv);
        if ca.z < NEAR_Z && cb.z < NEAR_Z {
            return;
        }
        if ca.z < NEAR_Z {
            let t = (NEAR_Z - ca.z) / (cb.z - ca.z);
            ca = ca.add(cb.sub(ca).scale(t));
        } else if cb.z < NEAR_Z {
            let t = (NEAR_Z - cb.z) / (ca.z - cb.z);
            cb = cb.add(ca.sub(cb).scale(t));
        }
        let sa = self.project_sv(ca);
        let sb = self.project_sv(cb);
        if let Some((x0, y0, _, x1, y1, _)) = self.clip_line_2d_z(sa.x, sa.y, sa.iz, sb.x, sb.y, sb.iz) {
            self.draw_line(x0, y0, x1, y1, color);
        }
    }

    /// Sutherland-Hodgman clip a 3D quad against all 5 camera-space frustum planes
    /// (near + 4 side planes with a small 1.005 guard margin) and project to screen vertices.
    /// Returns `(screen_verts, edge_real, count)` where `edge_real[k]` is `true` iff edge
    /// `k -> (k + 1) % count` originates from one of the quad's 4 real edges (not a clip plane).
    fn clip_project_quad(
        &self,
        verts: [Vec3; 4],
        cam_pos: Vec3,
        cam_inv: Quat,
    ) -> Option<([ScreenVert; 10], [bool; 10], usize)> {
        let mut buf_a_p = [Vec3::ZERO; 10];
        let mut buf_a_r = [false; 10];
        let mut buf_b_p = [Vec3::ZERO; 10];
        let mut buf_b_r = [false; 10];
        for i in 0..4 {
            buf_a_p[i] = Self::world_to_cam(verts[i], cam_pos, cam_inv);
            buf_a_r[i] = true;
        }

        let clip_plane = |src_p: &[Vec3; 10],
                          src_r: &[bool; 10],
                          src_n: usize,
                          dst_p: &mut [Vec3; 10],
                          dst_r: &mut [bool; 10],
                          dist_fn: &dyn Fn(Vec3) -> f32|
         -> usize {
            if src_n < 3 {
                return 0;
            }
            let mut out_n = 0usize;
            for i in 0..src_n {
                let cur = src_p[i];
                let cur_real = src_r[i];
                let nxt = src_p[(i + 1) % src_n];
                let d_cur = dist_fn(cur);
                let d_nxt = dist_fn(nxt);
                let cur_in = d_cur >= 0.0;
                let nxt_in = d_nxt >= 0.0;
                if cur_in && nxt_in {
                    if out_n < 10 {
                        dst_p[out_n] = cur;
                        dst_r[out_n] = cur_real;
                        out_n += 1;
                    }
                } else if cur_in && !nxt_in {
                    if out_n < 10 {
                        dst_p[out_n] = cur;
                        dst_r[out_n] = cur_real;
                        out_n += 1;
                    }
                    if out_n < 10 {
                        let denom = d_cur - d_nxt;
                        let t = if denom.abs() > 1e-8 {
                            (d_cur / denom).clamp(0.0, 1.0)
                        } else {
                            0.0
                        };
                        dst_p[out_n] = cur.add(nxt.sub(cur).scale(t));
                        dst_r[out_n] = false;
                        out_n += 1;
                    }
                } else if !cur_in && nxt_in && out_n < 10 {
                    let denom = d_cur - d_nxt;
                    let t = if denom.abs() > 1e-8 {
                        (d_cur / denom).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    dst_p[out_n] = cur.add(nxt.sub(cur).scale(t));
                    dst_r[out_n] = cur_real;
                    out_n += 1;
                }
            }
            out_n
        };

        let gx = (self.half_w() / self.focal) * 1.005;
        let gy = (self.half_h() / self.focal) * 1.005;

        let n1 = clip_plane(&buf_a_p, &buf_a_r, 4, &mut buf_b_p, &mut buf_b_r, &|p| p.z - NEAR_Z);
        if n1 < 3 { return None; }
        let n2 = clip_plane(&buf_b_p, &buf_b_r, n1, &mut buf_a_p, &mut buf_a_r, &|p| p.x + p.z * gx);
        if n2 < 3 { return None; }
        let n3 = clip_plane(&buf_a_p, &buf_a_r, n2, &mut buf_b_p, &mut buf_b_r, &|p| p.z * gx - p.x);
        if n3 < 3 { return None; }
        let n4 = clip_plane(&buf_b_p, &buf_b_r, n3, &mut buf_a_p, &mut buf_a_r, &|p| p.y + p.z * gy);
        if n4 < 3 { return None; }
        let count = clip_plane(&buf_a_p, &buf_a_r, n4, &mut buf_b_p, &mut buf_b_r, &|p| p.z * gy - p.y);
        if count < 3 {
            return None;
        }

        let mut sv = [ScreenVert { x: 0.0, y: 0.0, iz: 0.0 }; 10];
        let mut min_x = f32::MAX;
        let mut max_x = f32::MIN;
        let mut min_y = f32::MAX;
        let mut max_y = f32::MIN;
        for i in 0..count {
            let mut cam_v = buf_b_p[i];
            if cam_v.z < NEAR_Z {
                cam_v.z = NEAR_Z;
            }
            let p = self.project_sv(cam_v);
            sv[i] = p;
            min_x = min_x.min(p.x);
            max_x = max_x.max(p.x);
            min_y = min_y.min(p.y);
            max_y = max_y.max(p.y);
        }
        if max_x < 0.0 || min_x >= self.w() as f32 || max_y < 0.0 || min_y >= self.h() as f32 {
            return None;
        }
        Some((sv, buf_b_r, count))
    }

    /// Pass 1: Fill a 3D quad into framebuffer + 16-bit Z-buffer.
    fn draw_3d_quad_fill_z(&mut self, verts: [Vec3; 4], cam_pos: Vec3, cam_inv: Quat, fill: u16) {
        if let Some((sv, _, count)) = self.clip_project_quad(verts, cam_pos, cam_inv) {
            for k in 1..(count - 1) {
                self.fill_tri_z(sv[0], sv[k], sv[k + 1], fill);
            }
        }
    }

    /// Fill a 3D quad without Z-test/Z-write (used for unified cel ground shadows & sky clouds).
    fn draw_3d_quad_flat(&mut self, verts: [Vec3; 4], cam_pos: Vec3, cam_inv: Quat, fill: u16) {
        if let Some((sv, _, count)) = self.clip_project_quad(verts, cam_pos, cam_inv) {
            for k in 1..(count - 1) {
                self.fill_tri_flat(sv[0], sv[k], sv[k + 1], fill);
            }
        }
    }

    /// Cel-shaded Pass 1: Fill a 3D quad into framebuffer + Z-buffer with optional comic pen hatching.
    fn draw_3d_quad_fill_z_cel(
        &mut self,
        verts: [Vec3; 4],
        cam_pos: Vec3,
        cam_inv: Quat,
        fill: u16,
        hatch_col: u16,
        hatch_mode: u8,
    ) {
        if let Some((sv, _, count)) = self.clip_project_quad(verts, cam_pos, cam_inv) {
            for k in 1..(count - 1) {
                self.fill_tri_z_hatched(sv[0], sv[k], sv[k + 1], fill, hatch_col, hatch_mode);
            }
        }
    }

    /// Pass 2: Draw strictly hidden-line occluded 3D quad edges against the completed Z-buffer.
    fn draw_3d_quad_edges_z(&mut self, verts: [Vec3; 4], cam_pos: Vec3, cam_inv: Quat, edge: u16) {
        if let Some((sv, edge_real, count)) = self.clip_project_quad(verts, cam_pos, cam_inv) {
            for k in 0..count {
                if !edge_real[k] {
                    continue;
                }
                let n = (k + 1) % count;
                if let Some((x0, y0, iz0, x1, y1, iz1)) =
                    self.clip_line_2d_z(sv[k].x, sv[k].y, sv[k].iz, sv[n].x, sv[n].y, sv[n].iz)
                {
                    self.draw_line_z(x0, y0, iz0, x1, y1, iz1, edge, false);
                }
            }
        }
    }

    /// Clip and rasterize both fill + outline of a 3D quad (used for gate beams & banners).
    fn draw_3d_quad_z(&mut self, verts: [Vec3; 4], cam_pos: Vec3, cam_inv: Quat, fill: u16, edge: u16, _wireframe: bool) {
        if let Some((sv, edge_real, count)) = self.clip_project_quad(verts, cam_pos, cam_inv) {
            for k in 1..(count - 1) {
                self.fill_tri_z(sv[0], sv[k], sv[k + 1], fill);
            }
            for k in 0..count {
                if !edge_real[k] {
                    continue;
                }
                let n = (k + 1) % count;
                if let Some((x0, y0, iz0, x1, y1, iz1)) =
                    self.clip_line_2d_z(sv[k].x, sv[k].y, sv[k].iz, sv[n].x, sv[n].y, sv[n].iz)
                {
                    self.draw_line_z(x0, y0, iz0, x1, y1, iz1, edge, true);
                }
            }
        }
    }

    /// Draw a solid, backface-culled 3D oriented box prism (gate posts, crossbars, bottom rail,
    /// top banner, stilts) so gates have true solid volume with ZERO self-intersection or Z-fighting.
    #[allow(clippy::too_many_arguments)]
    fn draw_gate_box(
        &mut self,
        center: Vec3,
        ax_x: Vec3,
        ax_z: Vec3,
        hx: f32,
        hy: f32,
        hz: f32,
        cam_pos: Vec3,
        cam_inv: Quat,
        col_front: u16,
        col_top: u16,
        col_side: u16,
        edge: u16,
    ) {
        let rel = cam_pos.sub(center);
        let dx = rel.dot(ax_x);
        let dy = rel.y;
        let dz = rel.dot(ax_z);
        let ux = ax_x.scale(hx);
        let uy = Vec3::new(0.0, hy, 0.0);
        let uz = ax_z.scale(hz);

        if dz > hz {
            let fc = center.add(uz);
            self.draw_3d_quad_z(
                [fc.sub(ux).sub(uy), fc.add(ux).sub(uy), fc.add(ux).add(uy), fc.sub(ux).add(uy)],
                cam_pos, cam_inv, col_front, edge, false,
            );
        } else if dz < -hz {
            let fc = center.sub(uz);
            self.draw_3d_quad_z(
                [fc.sub(ux).sub(uy), fc.add(ux).sub(uy), fc.add(ux).add(uy), fc.sub(ux).add(uy)],
                cam_pos, cam_inv, col_front, edge, false,
            );
        }
        if dy > hy {
            let fc = center.add(uy);
            self.draw_3d_quad_z(
                [fc.sub(ux).sub(uz), fc.add(ux).sub(uz), fc.add(ux).add(uz), fc.sub(ux).add(uz)],
                cam_pos, cam_inv, col_top, edge, false,
            );
        } else if dy < -hy {
            let fc = center.sub(uy);
            self.draw_3d_quad_z(
                [fc.sub(ux).sub(uz), fc.add(ux).sub(uz), fc.add(ux).add(uz), fc.sub(ux).add(uz)],
                cam_pos, cam_inv, col_side, edge, false,
            );
        }
        if dx > hx {
            let fc = center.add(ux);
            self.draw_3d_quad_z(
                [fc.sub(uz).sub(uy), fc.add(uz).sub(uy), fc.add(uz).add(uy), fc.sub(uz).add(uy)],
                cam_pos, cam_inv, col_side, edge, false,
            );
        } else if dx < -hx {
            let fc = center.sub(ux);
            self.draw_3d_quad_z(
                [fc.sub(uz).sub(uy), fc.add(uz).sub(uy), fc.add(uz).add(uy), fc.sub(uz).add(uy)],
                cam_pos, cam_inv, col_side, edge, false,
            );
        }
    }

    /// Ultra-fast zero-per-pixel-float smooth sky & ground gradient renderer at EVERY roll angle (0-360 deg),
    /// using a 128-entry precomputed RGB565 LUT + 16.16 fixed-point scanlines, plus an unbroken horizon line!
    fn draw_sky_and_ground(&mut self, cam_rot: Quat, pal: ThemePalette, detail_high: bool) {
        let sw = self.width;
        let sh = self.height;
        let w = self.w();
        let half_w = self.half_w();
        let half_h = self.half_h();
        let (cam_right, cam_up, cam_fwd) = cam_rot.basis();
        let ux = cam_right.y;
        let uy = cam_up.y;
        let uz = cam_fwd.y * self.focal;
        let inv_f = 1.0 / self.focal;

        if !detail_high {
            // Fast 2-tone flat mode when Gfx Detail = Low
            if ux.abs() < 0.002 {
                let mut prev_sky: Option<bool> = None;
                for y in 0..sh {
                    let ry = half_h - (y as f32);
                    let is_sky = (uy * ry + uz) >= 0.0;
                    let row = y * sw;
                    self.fb[row..row + sw].fill(if is_sky { pal.sky_top } else { pal.ground_near });
                    if let (Some(was_sky), Some(hcol)) = (prev_sky, pal.horizon_line) {
                        if was_sky != is_sky {
                            self.fb[row..row + sw].fill(hcol);
                        }
                    }
                    prev_sky = Some(is_sky);
                }
            } else {
                let inv_ux = 1.0 / ux;
                let sky_on_right = ux > 0.0;
                for y in 0..sh {
                    let ry = half_h - (y as f32);
                    let x_hor = half_w - (uy * ry + uz) * inv_ux;
                    let x_split = (x_hor.round() as i32).clamp(0, w) as usize;
                    let row = y * sw;
                    let (left_col, right_col) = if sky_on_right {
                        (pal.ground_near, pal.sky_top)
                    } else {
                        (pal.sky_top, pal.ground_near)
                    };
                    if x_split > 0 {
                        self.fb[row..row + x_split].fill(left_col);
                    }
                    if x_split < sw {
                        self.fb[row + x_split..row + sw].fill(right_col);
                    }
                    if let Some(hcol) = pal.horizon_line {
                        let x_hor_next = half_w - (uy * (ry - 1.0) + uz) * inv_ux;
                        let lx = x_hor.min(x_hor_next).round() as i32;
                        let rx = x_hor.max(x_hor_next).round() as i32;
                        if rx >= 0 && lx < w {
                            self.draw_hline(lx.max(0), rx.min(w - 1), y as i32, hcol);
                        }
                    }
                }
            }
            return;
        }

        // Build 128-entry elevation -> RGB565 LUT once per frame (256 bytes on stack).
        // Index 64 corresponds to elev == 0.0 (horizon): [0..64) = ground gradient, [64..128) = sky gradient.
        const LUT_SCALE: f32 = 112.0;
        let mut lut = [0u16; 128];
        for (i, slot) in lut.iter_mut().enumerate().take(64) {
            let elev = (i as f32 - 64.0) / LUT_SCALE; // negative (below horizon)
            let t = (-elev * 2.2).min(1.0);
            *slot = lerp_rgb565(pal.ground_far, pal.ground_near, t);
        }
        for (i, slot) in lut.iter_mut().enumerate().skip(64) {
            let elev = (i as f32 - 64.0) / LUT_SCALE; // >= 0 (above horizon)
            let t = (elev * 1.8).min(1.0);
            *slot = lerp_rgb565(pal.sky_horizon, pal.sky_top, t);
        }

        // 16.16 fixed-point horizontal elevation step across each scanline
        let step_fp: i32 = (ux * inv_f * LUT_SCALE * 65536.0).round() as i32;
        let step_total = step_fp * ((sw - 1) as i32);
        let rolled = ux.abs() >= 0.002;
        let inv_ux = if rolled { 1.0 / ux } else { 0.0 };
        let fb_p = crate::workers::SendMutPtr(self.fb.as_mut_ptr());
        let min_par = if sw * sh >= 100_000 { 240 } else { usize::MAX };
        let hline = pal.horizon_line;
        crate::workers::par_stripes(sh, min_par, |y0, y1| {
            for y in y0..y1 {
                let ry = half_h - (y as f32);
                let base = uy * ry + uz;
                let row_fb = unsafe { std::slice::from_raw_parts_mut(fb_p.as_ptr().add(y * sw), sw) };
                let e_left = (ux * (-half_w) + base) * inv_f;
                let mut acc: i32 = ((64.0 + e_left * LUT_SCALE) * 65536.0) as i32;
                let acc_right = acc + step_total;

                if step_fp == 0 {
                    let idx = (acc >> 16).clamp(0, 127) as usize;
                    row_fb.fill(lut[idx]);
                } else if acc <= 0 && acc_right <= 0 {
                    row_fb.fill(lut[0]);
                } else if acc >= (127 << 16) && acc_right >= (127 << 16) {
                    row_fb.fill(lut[127]);
                } else {
                    for px in row_fb.iter_mut() {
                        let idx = (acc >> 16).clamp(0, 127) as usize;
                        *px = lut[idx];
                        acc += step_fp;
                    }
                }

                if let Some(hcol) = hline {
                    if !rolled {
                        let is_sky = base >= 0.0;
                        if y > 0 {
                            let prev_base = uy * (ry + 1.0) + uz;
                            if (prev_base >= 0.0) != is_sky {
                                row_fb.fill(hcol);
                            }
                        }
                    } else {
                        let x0 = half_w - base * inv_ux;
                        let x1 = half_w - (uy * (ry - 1.0) + uz) * inv_ux;
                        let lx = x0.min(x1).round() as i32;
                        let rx = x0.max(x1).round() as i32;
                        if rx >= 0 && lx < w {
                            let sx = lx.max(0) as usize;
                            let ex = (rx.min(w - 1) as usize).min(sw - 1);
                            if sx <= ex {
                                row_fb[sx..=ex].fill(hcol);
                            }
                        }
                    }
                }
            }
        });
    }

    fn draw_sky_detail(&mut self, cam_inv: Quat, theme: VisualTheme) {
        let s = self.ui_scale();
        // Sun / Moon disc
        let sun_spec = match theme {
            VisualTheme::Summer => Some((
                Vec3::new(0.45, 0.48, 0.75),
                rgb565(255, 252, 200),
                rgb565(255, 235, 140),
            )),
            VisualTheme::Evening => Some((
                Vec3::new(0.35, 0.16, 0.92),
                rgb565(255, 210, 95),
                rgb565(245, 130, 60),
            )),
            VisualTheme::Night => Some((
                Vec3::new(-0.40, 0.52, 0.75),
                rgb565(240, 246, 255),
                rgb565(130, 155, 215),
            )),
            VisualTheme::Wireframe => None,
        };
        if let Some((sun_dir, sun_col, halo_col)) = sun_spec {
            let sc = cam_inv.rotate(sun_dir);
            if sc.z > 0.15 {
                let p = self.project_sv(sc);
                let sx = p.x as i32;
                let sy = p.y as i32;
                self.fill_rect(sx - 5 * s, sy - 5 * s, 11 * s, 11 * s, halo_col);
                self.fill_rect(sx - 3 * s, sy - 3 * s, 7 * s, 7 * s, sun_col);
            }
        }
        // Rich sky starfield in Night & Wireframe modes so sky is unmistakably distinct from ground
        if theme == VisualTheme::Night || theme == VisualTheme::Wireframe {
            const STARS: [Vec3; 20] = [
                Vec3::new(0.60, 0.50, 0.60),
                Vec3::new(-0.70, 0.40, 0.55),
                Vec3::new(0.20, 0.75, 0.62),
                Vec3::new(-0.25, 0.65, -0.70),
                Vec3::new(0.75, 0.35, -0.55),
                Vec3::new(-0.65, 0.55, -0.50),
                Vec3::new(0.10, 0.45, -0.88),
                Vec3::new(-0.85, 0.30, 0.42),
                Vec3::new(0.42, 0.68, -0.60),
                Vec3::new(-0.15, 0.32, 0.93),
                Vec3::new(0.05, 0.95, 0.15),
                Vec3::new(-0.45, 0.80, 0.35),
                Vec3::new(0.50, 0.78, -0.30),
                Vec3::new(-0.88, 0.25, -0.38),
                Vec3::new(0.88, 0.28, 0.32),
                Vec3::new(0.28, 0.25, 0.92),
                Vec3::new(-0.32, 0.22, -0.90),
                Vec3::new(0.62, 0.22, -0.74),
                Vec3::new(-0.55, 0.62, 0.55),
                Vec3::new(0.35, 0.58, 0.73),
            ];
            let star_col = if theme == VisualTheme::Night {
                rgb565(225, 238, 255)
            } else {
                rgb565(75, 195, 230)
            };
            for (idx, &st) in STARS.iter().enumerate() {
                let c = cam_inv.rotate(st);
                if c.z > 0.2 {
                    let p = self.project_sv(c);
                    let px = p.x as i32;
                    let py = p.y as i32;
                    if s == 1 {
                        self.put_pixel(px, py, star_col);
                        if idx % 3 == 0 {
                            self.put_pixel(px + 1, py, star_col);
                        }
                    } else {
                        let w_star = if idx % 3 == 0 { s + 1 } else { s };
                        self.fill_rect(px, py, w_star, s, star_col);
                    }
                }
            }
        }
    }

    /// Posterized cel-shaded sky (4 stepped comic bands) & ground (3 stepped turf bands)
    /// using the exact same zero-float 16.16 fixed-point scanline LUT at every roll angle (0-360 deg).
    fn draw_cel_sky_and_ground(&mut self, cam_rot: Quat, cp: CelPalette, detail_high: bool) {
        let sw = self.width;
        let sh = self.height;
        let w = self.w();
        let half_w = self.half_w();
        let half_h = self.half_h();
        let (cam_right, cam_up, cam_fwd) = cam_rot.basis();
        let ux = cam_right.y;
        let uy = cam_up.y;
        let uz = cam_fwd.y * self.focal;
        let inv_f = 1.0 / self.focal;

        if !detail_high {
            if ux.abs() < 0.002 {
                let mut prev_sky: Option<bool> = None;
                for y in 0..sh {
                    let ry = half_h - (y as f32);
                    let is_sky = (uy * ry + uz) >= 0.0;
                    let row = y * sw;
                    self.fb[row..row + sw].fill(if is_sky { cp.sky_bands[2] } else { cp.ground_bands[1] });
                    if let Some(was_sky) = prev_sky {
                        if was_sky != is_sky {
                            self.fb[row..row + sw].fill(cp.horizon_line);
                        }
                    }
                    prev_sky = Some(is_sky);
                }
            } else {
                let inv_ux = 1.0 / ux;
                let sky_on_right = ux > 0.0;
                for y in 0..sh {
                    let ry = half_h - (y as f32);
                    let x_hor = half_w - (uy * ry + uz) * inv_ux;
                    let x_split = (x_hor.round() as i32).clamp(0, w) as usize;
                    let row = y * sw;
                    let (left_col, right_col) = if sky_on_right {
                        (cp.ground_bands[1], cp.sky_bands[2])
                    } else {
                        (cp.sky_bands[2], cp.ground_bands[1])
                    };
                    if x_split > 0 {
                        self.fb[row..row + x_split].fill(left_col);
                    }
                    if x_split < sw {
                        self.fb[row + x_split..row + sw].fill(right_col);
                    }
                    let x_hor_next = half_w - (uy * (ry - 1.0) + uz) * inv_ux;
                    let lx = x_hor.min(x_hor_next).round() as i32;
                    let rx = x_hor.max(x_hor_next).round() as i32;
                    if rx >= 0 && lx < w {
                        self.draw_hline(lx.max(0), rx.min(w - 1), y as i32, cp.horizon_line);
                    }
                }
            }
            return;
        }

        // Exact elevation thresholds for the 7 flat cel-shaded sky/ground bands.
        // Solving the 6 band edges per scanline replaces per-pixel LUT lookups with contiguous slice fills.
        const BAND_E: [f32; 6] = [
            -0.58 / 2.2,
            -0.24 / 2.2,
            0.0,
            0.16 / 1.8,
            0.42 / 1.8,
            0.72 / 1.8,
        ];
        let bands: [u16; 7] = [
            cp.ground_bands[2],
            cp.ground_bands[1],
            cp.ground_bands[0],
            cp.sky_bands[0],
            cp.sky_bands[1],
            cp.sky_bands[2],
            cp.sky_bands[3],
        ];

        let focal = self.focal;
        let rolled = ux.abs() >= 0.002;
        let inv_ux = if rolled { 1.0 / ux } else { 0.0 };
        let fb_p = crate::workers::SendMutPtr(self.fb.as_mut_ptr());
        let min_par = if sw * sh >= 100_000 { 240 } else { usize::MAX };

        crate::workers::par_stripes(sh, min_par, |y0, y1| {
            for y in y0..y1 {
                let ry = half_h - (y as f32);
                let base = uy * ry + uz;
                let row_fb = unsafe { std::slice::from_raw_parts_mut(fb_p.as_ptr().add(y * sw), sw) };

                if !rolled {
                    let elev = base * inv_f;
                    let col = if elev < BAND_E[0] {
                        bands[0]
                    } else if elev < BAND_E[1] {
                        bands[1]
                    } else if elev < BAND_E[2] {
                        bands[2]
                    } else if elev < BAND_E[3] {
                        bands[3]
                    } else if elev < BAND_E[4] {
                        bands[4]
                    } else if elev < BAND_E[5] {
                        bands[5]
                    } else {
                        bands[6]
                    };
                    if y > 0 && ((uy * (ry + 1.0) + uz) >= 0.0) != (base >= 0.0) {
                        row_fb.fill(cp.horizon_line);
                    } else {
                        row_fb.fill(col);
                    }
                } else {
                    let mut x_prev = 0usize;
                    if ux > 0.0 {
                        // Elevation increases left -> right: bands 0..=6
                        for (b, &be) in BAND_E.iter().enumerate() {
                            let x_edge = half_w + (be * focal - base) * inv_ux;
                            let x_end = (x_edge.ceil() as i32).clamp(0, w) as usize;
                            if x_end > x_prev {
                                row_fb[x_prev..x_end].fill(bands[b]);
                                x_prev = x_end;
                            }
                        }
                        if x_prev < sw {
                            row_fb[x_prev..sw].fill(bands[6]);
                        }
                    } else {
                        // Elevation decreases left -> right: bands 6..=0
                        for (b, &be) in BAND_E.iter().enumerate().rev() {
                            let x_edge = half_w + (be * focal - base) * inv_ux;
                            let x_end = (x_edge.ceil() as i32).clamp(0, w) as usize;
                            if x_end > x_prev {
                                row_fb[x_prev..x_end].fill(bands[b + 1]);
                                x_prev = x_end;
                            }
                        }
                        if x_prev < sw {
                            row_fb[x_prev..sw].fill(bands[0]);
                        }
                    }

                    let x0 = half_w - base * inv_ux;
                    let x1 = half_w - (uy * (ry - 1.0) + uz) * inv_ux;
                    let lx = x0.min(x1).round() as i32;
                    let rx = x0.max(x1).round() as i32;
                    if rx >= 0 && lx < w {
                        let sx = lx.max(0) as usize;
                        let ex = (rx.min(w - 1) as usize).min(sw - 1);
                        if sx <= ex {
                            row_fb[sx..=ex].fill(cp.horizon_line);
                        }
                    }
                }
            }
        });
    }

    /// Hard-edged cel/comic cumulus clouds (true 3D sky-dome orientation that banks/inverts with camera),
    /// stylized stepped sun/moon disc, and Night stars.
    fn draw_cel_sky_detail(&mut self, cam_inv: Quat, theme: VisualTheme, cp: CelPalette, comic_ink: bool) {
        let s = self.ui_scale();

        // 1. Comic Sun / Moon disc (stepped octagon + crisp rim)
        let sun_spec = match theme {
            VisualTheme::Summer => Some((
                Vec3::new(0.45, 0.48, 0.75),
                rgb565(255, 254, 224),
                rgb565(255, 226, 92),
                rgb565(255, 198, 72),
            )),
            VisualTheme::Evening => Some((
                Vec3::new(0.35, 0.18, 0.92),
                rgb565(255, 240, 148),
                rgb565(255, 168, 56),
                rgb565(235, 102, 52),
            )),
            VisualTheme::Night => Some((
                Vec3::new(-0.40, 0.52, 0.75),
                rgb565(242, 248, 255),
                rgb565(146, 182, 242),
                cp.ink,
            )),
            VisualTheme::Wireframe => None,
        };
        if let Some((sun_dir, core_col, mid_col, outer_col)) = sun_spec {
            let sc = cam_inv.rotate(sun_dir);
            if sc.z > 0.15 {
                let p = self.project_sv(sc);
                let sx = p.x as i32;
                let sy = p.y as i32;
                // Stepped comic octagon halo
                self.fill_rect(sx - 7 * s, sy - 4 * s, 15 * s, 9 * s, outer_col);
                self.fill_rect(sx - 4 * s, sy - 7 * s, 9 * s, 15 * s, outer_col);
                self.fill_rect(sx - 5 * s, sy - 3 * s, 11 * s, 7 * s, mid_col);
                self.fill_rect(sx - 3 * s, sy - 5 * s, 7 * s, 11 * s, mid_col);
                self.fill_rect(sx - 3 * s, sy - 2 * s, 7 * s, 5 * s, core_col);
                self.fill_rect(sx - 2 * s, sy - 3 * s, 5 * s, 7 * s, core_col);
            }
        }

        // 2. Night starfield (drawn before clouds so clouds cleanly occlude stars)
        if theme == VisualTheme::Night {
            const STARS: [Vec3; 20] = [
                Vec3::new(0.60, 0.50, 0.60),
                Vec3::new(-0.70, 0.40, 0.55),
                Vec3::new(0.20, 0.75, 0.62),
                Vec3::new(-0.25, 0.65, -0.70),
                Vec3::new(0.75, 0.35, -0.55),
                Vec3::new(-0.65, 0.55, -0.50),
                Vec3::new(0.10, 0.45, -0.88),
                Vec3::new(-0.85, 0.30, 0.42),
                Vec3::new(0.42, 0.68, -0.60),
                Vec3::new(-0.15, 0.32, 0.93),
                Vec3::new(0.05, 0.95, 0.15),
                Vec3::new(-0.45, 0.80, 0.35),
                Vec3::new(0.50, 0.78, -0.30),
                Vec3::new(-0.88, 0.25, -0.38),
                Vec3::new(0.88, 0.28, 0.32),
                Vec3::new(0.28, 0.25, 0.92),
                Vec3::new(-0.32, 0.22, -0.90),
                Vec3::new(0.62, 0.22, -0.74),
                Vec3::new(-0.55, 0.62, 0.55),
                Vec3::new(0.35, 0.58, 0.73),
            ];
            let star_col = rgb565(225, 240, 255);
            for (idx, &st) in STARS.iter().enumerate() {
                let c = cam_inv.rotate(st);
                if c.z > 0.2 {
                    let p = self.project_sv(c);
                    let px = p.x as i32;
                    let py = p.y as i32;
                    if s == 1 {
                        self.put_pixel(px, py, star_col);
                        if idx % 3 == 0 {
                            self.put_pixel(px + 1, py, star_col);
                        }
                    } else {
                        let w_star = if idx % 3 == 0 { s + 1 } else { s };
                        self.fill_rect(px, py, w_star, s, star_col);
                    }
                }
            }
        }

        // 3. Hard-edged cumulus clouds fixed on the 3D sky dome (inked outline in Comic Ink only)
        //    Each entry: (direction, width, height) at dome radius R = 100.
        const CLOUDS: [(Vec3, f32, f32); 8] = [
            (Vec3::new(-0.36, 0.23, 0.90), 25.0, 7.8),
            (Vec3::new(0.14, 0.18, 0.97), 18.0, 5.8),
            (Vec3::new(0.76, 0.26, 0.60), 22.0, 7.2),
            (Vec3::new(-0.84, 0.26, 0.48), 24.0, 7.6),
            (Vec3::new(0.94, 0.21, -0.28), 21.0, 6.6),
            (Vec3::new(-0.92, 0.22, -0.34), 23.0, 7.2),
            (Vec3::new(0.42, 0.25, -0.87), 24.0, 7.5),
            (Vec3::new(-0.48, 0.20, -0.85), 20.0, 6.2),
        ];

        for &(raw_dir, cw, ch) in &CLOUDS {
            let dir = raw_dir.normalized();
            // Generous hemisphere cull so wide-FOV clouds never pop out near screen edges
            let c_cam = cam_inv.rotate(dir);
            if c_cam.z < -0.35 {
                continue;
            }
            let center = dir.scale(100.0);
            let right = Vec3::new(dir.z, 0.0, -dir.x).normalized();
            let up = dir.cross(right).normalized();
            let make_quad = |u0: f32, u1: f32, v0: f32, v1: f32| -> [Vec3; 4] {
                let p00 = center.add(right.scale(u0 * cw)).add(up.scale(v0 * ch));
                let p10 = center.add(right.scale(u1 * cw)).add(up.scale(v0 * ch));
                let p11 = center.add(right.scale(u1 * cw)).add(up.scale(v1 * ch));
                let p01 = center.add(right.scale(u0 * cw)).add(up.scale(v1 * ch));
                [p00, p10, p11, p01]
            };

            if comic_ink {
                let pad_u = 0.032;
                let pad_v = 0.095;
                // Layer A: Bold unified comic ink outline (drawn first so interior seams are overwritten)
                self.draw_3d_quad_flat(make_quad(-0.50 - pad_u, 0.50 + pad_u, 0.0 - pad_v, 0.40 + pad_v), Vec3::ZERO, cam_inv, cp.cloud_ink);
                self.draw_3d_quad_flat(make_quad(-0.36 - pad_u, 0.06 + pad_u, 0.22 - pad_v, 0.80 + pad_v), Vec3::ZERO, cam_inv, cp.cloud_ink);
                self.draw_3d_quad_flat(make_quad(-0.08 - pad_u, 0.38 + pad_u, 0.24 - pad_v, 1.00 + pad_v), Vec3::ZERO, cam_inv, cp.cloud_ink);
            }

            // Layer B: Flat shaded cumulus underside
            self.draw_3d_quad_flat(make_quad(-0.50, 0.50, 0.0, 0.30), Vec3::ZERO, cam_inv, cp.cloud_shade);

            // Layer C: Crisp sunlit cumulus puff heads
            self.draw_3d_quad_flat(make_quad(-0.50, 0.50, 0.22, 0.40), Vec3::ZERO, cam_inv, cp.cloud_lit);
            self.draw_3d_quad_flat(make_quad(-0.36, 0.06, 0.24, 0.80), Vec3::ZERO, cam_inv, cp.cloud_lit);
            self.draw_3d_quad_flat(make_quad(-0.08, 0.38, 0.26, 1.00), Vec3::ZERO, cam_inv, cp.cloud_lit);
        }
    }

    /// Project flat unified hard-edged cel-shaded shadows onto the `y = 0` ground plane along the sun vector.
    fn draw_cel_ground_shadows(&mut self, cam_pos: Vec3, cam_inv: Quat, track: &Track, cp: CelPalette) {
        let sy = cp.sun_dir.y.max(0.25);
        let sx = -cp.sun_dir.x / sy;
        let sz = -cp.sun_dir.z / sy;
        let tan_x = self.half_w() / self.focal;
        let tan_y = self.half_h() / self.focal;
        let sec_x = (1.0 + tan_x * tan_x).sqrt();
        let sec_y = (1.0 + tan_y * tan_y).sqrt();

        for s in track.structures {
            let c = s.center();
            let hx = (s.max.x - s.min.x) * 0.5;
            let hy = (s.max.y - s.min.y) * 0.5;
            let hz = (s.max.z - s.min.z) * 0.5;
            let rad = (hx * hx + hy * hy + hz * hz).sqrt() + 9.5;
            let rel = cam_inv.rotate(c.sub(cam_pos));
            if rel.z + rad < NEAR_Z || rel.z - rad > 160.0 {
                continue;
            }
            if rel.x.abs() - rel.z * tan_x > rad * sec_x {
                continue;
            }
            if rel.y.abs() - rel.z * tan_y > rad * sec_y {
                continue;
            }

            let (x0, y0, z0) = (s.min.x, s.min.y, s.min.z);
            let (x1, y1, z1) = (s.max.x, s.max.y, s.max.z);
            let h_eff = y1.min(9.5);
            let mut dx = sx * h_eff;
            let mut dz = sz * h_eff;
            let len = (dx * dx + dz * dz).sqrt();
            if len > 9.5 {
                let scale = 9.5 / len;
                dx *= scale;
                dz *= scale;
            }

            if y0 > 0.25 {
                // Elevated structure (tree canopy, catwalk, bridge): cast clean footprint shadow
                let h_mid = ((y0 + y1) * 0.5).min(9.5);
                let mut mdx = sx * h_mid;
                let mut mdz = sz * h_mid;
                let mlen = (mdx * mdx + mdz * mdz).sqrt();
                if mlen > 9.5 {
                    let scale = 9.5 / mlen;
                    mdx *= scale;
                    mdz *= scale;
                }
                self.draw_3d_quad_flat(
                    [
                        Vec3::new(x0 + mdx, 0.0, z0 + mdz),
                        Vec3::new(x1 + mdx, 0.0, z0 + mdz),
                        Vec3::new(x1 + mdx, 0.0, z1 + mdz),
                        Vec3::new(x0 + mdx, 0.0, z1 + mdz),
                    ],
                    cam_pos,
                    cam_inv,
                    cp.ground_shadow,
                );
            } else {
                // Grounded structure: extrude the two shadow-side base edges along (dx, dz)
                if dx < -0.02 {
                    self.draw_3d_quad_flat(
                        [
                            Vec3::new(x0, 0.0, z0),
                            Vec3::new(x0, 0.0, z1),
                            Vec3::new(x0 + dx, 0.0, z1 + dz),
                            Vec3::new(x0 + dx, 0.0, z0 + dz),
                        ],
                        cam_pos,
                        cam_inv,
                        cp.ground_shadow,
                    );
                } else if dx > 0.02 {
                    self.draw_3d_quad_flat(
                        [
                            Vec3::new(x1, 0.0, z0),
                            Vec3::new(x1, 0.0, z1),
                            Vec3::new(x1 + dx, 0.0, z1 + dz),
                            Vec3::new(x1 + dx, 0.0, z0 + dz),
                        ],
                        cam_pos,
                        cam_inv,
                        cp.ground_shadow,
                    );
                }
                if dz < -0.02 {
                    self.draw_3d_quad_flat(
                        [
                            Vec3::new(x0, 0.0, z0),
                            Vec3::new(x1, 0.0, z0),
                            Vec3::new(x1 + dx, 0.0, z0 + dz),
                            Vec3::new(x0 + dx, 0.0, z0 + dz),
                        ],
                        cam_pos,
                        cam_inv,
                        cp.ground_shadow,
                    );
                } else if dz > 0.02 {
                    self.draw_3d_quad_flat(
                        [
                            Vec3::new(x0, 0.0, z1),
                            Vec3::new(x1, 0.0, z1),
                            Vec3::new(x1 + dx, 0.0, z1 + dz),
                            Vec3::new(x0 + dx, 0.0, z1 + dz),
                        ],
                        cam_pos,
                        cam_inv,
                        cp.ground_shadow,
                    );
                }
            }
        }
    }

    /// Single-pass integer-only Z-buffer outer silhouette ink pass (zero allocations).
    /// Paints near-black comic ink onto the farther/background pixel across every depth jump
    /// so thin foreground features (gate posts, trunks, distant pillars) stay 100% vibrant
    /// while gaining crisp distance-weighted Borderlands/WebFPV-style outer silhouettes.
    /// Process interior silhouette-ink rows `y_start..y_end` (all in `0..h-1`) into `fb_ptr`.
    /// Safety: caller guarantees no two concurrent invocations have overlapping vertical write ranges.
    #[allow(clippy::too_many_arguments)]
    unsafe fn ink_interior_rows(
        zbuf: &[u16],
        fb_ptr: *mut u16,
        w: usize,
        h: usize,
        y_start: usize,
        y_end: usize,
        ink_col: u16,
        near_z: u16,
        min_thr: u16,
        extra_px: usize,
    ) {
        let fb = std::slice::from_raw_parts_mut(fb_ptr, w * h);
        for y in y_start..y_end {
            let row = y * w;
            let next_row = row + w;
            let z_cur = &zbuf[row..row + w];
            let z_next = &zbuf[next_row..next_row + w];
            let mut x = 0usize;
            while x + 4 < w {
                let any = z_cur[x]
                    | z_cur[x + 1]
                    | z_cur[x + 2]
                    | z_cur[x + 3]
                    | z_cur[x + 4]
                    | z_next[x]
                    | z_next[x + 1]
                    | z_next[x + 2]
                    | z_next[x + 3];
                if any == 0 {
                    x += 4;
                    continue;
                }
                let x_lim = x + 4;
                while x < x_lim {
                    let z0 = z_cur[x];
                    let z_r = z_cur[x + 1];
                    let z_d = z_next[x];
                    if (z0 | z_r | z_d) != 0 {
                        let i = row + x;
                        if z0 > z_r {
                            let diff = z0 - z_r;
                            let thr = (z0 >> 2).max(min_thr);
                            let planar = z_r > 0
                                && x > 0
                                && z_cur[x - 1] > z0
                                && (z_cur[x - 1] - z0).abs_diff(diff) <= (diff >> 2).max(6);
                            if z_r == 0 || (diff > thr && !planar) {
                                fb[i + 1] = ink_col;
                                if extra_px > 0 && z0 >= near_z {
                                    for k in 1..=extra_px {
                                        let nx = x + 1 + k;
                                        if nx < w && z_cur[nx] <= z_r {
                                            fb[row + nx] = ink_col;
                                        } else {
                                            break;
                                        }
                                    }
                                }
                            }
                        } else if z_r > z0 {
                            let diff = z_r - z0;
                            let thr = (z_r >> 2).max(min_thr);
                            let planar = z0 > 0
                                && x + 2 < w
                                && z_cur[x + 2] > z_r
                                && (z_cur[x + 2] - z_r).abs_diff(diff) <= (diff >> 2).max(6);
                            if z0 == 0 || (diff > thr && !planar) {
                                fb[i] = ink_col;
                                if extra_px > 0 && z_r >= near_z {
                                    for k in 1..=extra_px {
                                        if x >= k && z_cur[x - k] <= z0 {
                                            fb[i - k] = ink_col;
                                        } else {
                                            break;
                                        }
                                    }
                                }
                            }
                        }

                        if z0 > z_d {
                            let diff = z0 - z_d;
                            let thr = (z0 >> 2).max(min_thr);
                            let planar = z_d > 0
                                && y > 0
                                && zbuf[(y - 1) * w + x] > z0
                                && (zbuf[(y - 1) * w + x] - z0).abs_diff(diff) <= (diff >> 2).max(6);
                            if z_d == 0 || (diff > thr && !planar) {
                                fb[next_row + x] = ink_col;
                                if extra_px > 0 && z0 >= near_z {
                                    for k in 1..=extra_px {
                                        let ny = y + 1 + k;
                                        if ny < h && zbuf[ny * w + x] <= z_d {
                                            fb[ny * w + x] = ink_col;
                                        } else {
                                            break;
                                        }
                                    }
                                }
                            }
                        } else if z_d > z0 {
                            let diff = z_d - z0;
                            let thr = (z_d >> 2).max(min_thr);
                            let planar = z0 > 0
                                && y + 2 < h
                                && zbuf[(y + 2) * w + x] > z_d
                                && (zbuf[(y + 2) * w + x] - z_d).abs_diff(diff) <= (diff >> 2).max(6);
                            if z0 == 0 || (diff > thr && !planar) {
                                fb[i] = ink_col;
                                if extra_px > 0 && z_d >= near_z {
                                    for k in 1..=extra_px {
                                        if y >= k && zbuf[(y - k) * w + x] <= z0 {
                                            fb[(y - k) * w + x] = ink_col;
                                        } else {
                                            break;
                                        }
                                    }
                                }
                            }
                        }
                    }
                    x += 1;
                }
            }
            while x < w - 1 {
                let z0 = z_cur[x];
                let z_r = z_cur[x + 1];
                let z_d = z_next[x];
                if (z0 | z_r | z_d) != 0 {
                    let i = row + x;
                    if z0 > z_r {
                        let diff = z0 - z_r;
                        let thr = (z0 >> 2).max(min_thr);
                        let planar = z_r > 0
                            && x > 0
                            && z_cur[x - 1] > z0
                            && (z_cur[x - 1] - z0).abs_diff(diff) <= (diff >> 2).max(6);
                        if z_r == 0 || (diff > thr && !planar) {
                            fb[i + 1] = ink_col;
                            if extra_px > 0 && z0 >= near_z {
                                for k in 1..=extra_px {
                                    let nx = x + 1 + k;
                                    if nx < w && z_cur[nx] <= z_r {
                                        fb[row + nx] = ink_col;
                                    } else {
                                        break;
                                    }
                                }
                            }
                        }
                    } else if z_r > z0 {
                        let diff = z_r - z0;
                        let thr = (z_r >> 2).max(min_thr);
                        let planar = z0 > 0
                            && x + 2 < w
                            && z_cur[x + 2] > z_r
                            && (z_cur[x + 2] - z_r).abs_diff(diff) <= (diff >> 2).max(6);
                        if z0 == 0 || (diff > thr && !planar) {
                            fb[i] = ink_col;
                            if extra_px > 0 && z_r >= near_z {
                                for k in 1..=extra_px {
                                    if x >= k && z_cur[x - k] <= z0 {
                                        fb[i - k] = ink_col;
                                    } else {
                                        break;
                                    }
                                }
                            }
                        }
                    }

                    if z0 > z_d {
                        let diff = z0 - z_d;
                        let thr = (z0 >> 2).max(min_thr);
                        let planar = z_d > 0
                            && y > 0
                            && zbuf[(y - 1) * w + x] > z0
                            && (zbuf[(y - 1) * w + x] - z0).abs_diff(diff) <= (diff >> 2).max(6);
                        if z_d == 0 || (diff > thr && !planar) {
                            fb[next_row + x] = ink_col;
                            if extra_px > 0 && z0 >= near_z {
                                for k in 1..=extra_px {
                                    let ny = y + 1 + k;
                                    if ny < h && zbuf[ny * w + x] <= z_d {
                                        fb[ny * w + x] = ink_col;
                                    } else {
                                        break;
                                    }
                                }
                            }
                        }
                    } else if z_d > z0 {
                        let diff = z_d - z0;
                        let thr = (z_d >> 2).max(min_thr);
                        let planar = z0 > 0
                            && y + 2 < h
                            && zbuf[(y + 2) * w + x] > z_d
                            && (zbuf[(y + 2) * w + x] - z_d).abs_diff(diff) <= (diff >> 2).max(6);
                        if z0 == 0 || (diff > thr && !planar) {
                            fb[i] = ink_col;
                            if extra_px > 0 && z_d >= near_z {
                                for k in 1..=extra_px {
                                    if y >= k && zbuf[(y - k) * w + x] <= z0 {
                                        fb[(y - k) * w + x] = ink_col;
                                    } else {
                                        break;
                                    }
                                }
                            }
                        }
                    }
                }
                x += 1;
            }

            // Right border column (x = w - 1): vertical neighbor only
            let rx = w - 1;
            let z0 = z_cur[rx];
            let z_d = z_next[rx];
            if (z0 | z_d) != 0 {
                let i = row + rx;
                if z0 > z_d {
                    let diff = z0 - z_d;
                    let thr = (z0 >> 2).max(min_thr);
                    let planar = z_d > 0
                        && y > 0
                        && zbuf[(y - 1) * w + rx] > z0
                        && (zbuf[(y - 1) * w + rx] - z0).abs_diff(diff) <= (diff >> 2).max(6);
                    if z_d == 0 || (diff > thr && !planar) {
                        fb[next_row + rx] = ink_col;
                        if extra_px > 0 && z0 >= near_z {
                            for k in 1..=extra_px {
                                let ny = y + 1 + k;
                                if ny < h && zbuf[ny * w + rx] <= z_d {
                                    fb[ny * w + rx] = ink_col;
                                } else {
                                    break;
                                }
                            }
                        }
                    }
                } else if z_d > z0 {
                    let diff = z_d - z0;
                    let thr = (z_d >> 2).max(min_thr);
                    let planar = z0 > 0
                        && y + 2 < h
                        && zbuf[(y + 2) * w + rx] > z_d
                        && (zbuf[(y + 2) * w + rx] - z_d).abs_diff(diff) <= (diff >> 2).max(6);
                    if z0 == 0 || (diff > thr && !planar) {
                        fb[i] = ink_col;
                        if extra_px > 0 && z_d >= near_z {
                            for k in 1..=extra_px {
                                if y >= k && zbuf[(y - k) * w + rx] <= z0 {
                                    fb[(y - k) * w + rx] = ink_col;
                                } else {
                                    break;
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    fn apply_cel_silhouette_ink(&mut self, ink_col: u16, detail_high: bool) {
        let w = self.width;
        let h = self.height;
        if w < 3 || h < 3 {
            return;
        }
        let s = self.ui_scale().max(1) as usize;
        let near_z: u16 = (IZ_SCALE / 14.0) as u16;
        let min_thr: u16 = ((IZ_SCALE / 470.0) as u16).max(8);
        let extra_px: usize = if detail_high { s.min(2) } else { 0 };
        let interior_h = h - 1;

        if w * h >= 100_000 {
            let guard = extra_px + 1;
            let bands: usize = 4;
            let z_p = crate::workers::SendPtr(self.zbuf.as_ptr());
            let fb_p = crate::workers::SendMutPtr(self.fb.as_mut_ptr());
            // Parallel pass skips `guard` rows on each side of internal band seams so writes are strictly disjoint.
            crate::workers::par_stripes(bands, 1, |b0, b1| {
                for b in b0..b1 {
                    let raw_s = (b * interior_h) / bands;
                    let raw_e = ((b + 1) * interior_h) / bands;
                    let ys = if b == 0 { raw_s } else { raw_s + guard };
                    let ye = if b + 1 == bands { raw_e } else { raw_e.saturating_sub(guard) };
                    if ys < ye {
                        unsafe {
                            let zbuf = std::slice::from_raw_parts(z_p.as_ptr(), w * h);
                            Self::ink_interior_rows(zbuf, fb_p.as_ptr(), w, h, ys, ye, ink_col, near_z, min_thr, extra_px);
                        }
                    }
                }
            });
            // Serial cleanup of the tiny seam strips (~15 rows total out of 540).
            for b in 1..bands {
                let seam = (b * interior_h) / bands;
                let ys = seam.saturating_sub(guard);
                let ye = (seam + guard).min(interior_h);
                if ys < ye {
                    unsafe {
                        Self::ink_interior_rows(&self.zbuf, self.fb.as_mut_ptr(), w, h, ys, ye, ink_col, near_z, min_thr, extra_px);
                    }
                }
            }
        } else {
            unsafe {
                Self::ink_interior_rows(&self.zbuf, self.fb.as_mut_ptr(), w, h, 0, interior_h, ink_col, near_z, min_thr, extra_px);
            }
        }

        // Bottom border row (y = h - 1): horizontal neighbor only
        let row = (h - 1) * w;
        let z_cur = &self.zbuf[row..row + w];
        let fb = &mut self.fb;
        for x in 0..(w - 1) {
            let z0 = z_cur[x];
            let z_r = z_cur[x + 1];
            if (z0 | z_r) == 0 {
                continue;
            }
            let i = row + x;
            if z0 > z_r {
                let diff = z0 - z_r;
                let thr = (z0 >> 2).max(min_thr);
                let planar = z_r > 0
                    && x > 0
                    && z_cur[x - 1] > z0
                    && (z_cur[x - 1] - z0).abs_diff(diff) <= (diff >> 2).max(6);
                if z_r == 0 || (diff > thr && !planar) {
                    fb[i + 1] = ink_col;
                    if extra_px > 0 && z0 >= near_z {
                        for k in 1..=extra_px {
                            let nx = x + 1 + k;
                            if nx < w && z_cur[nx] <= z_r {
                                fb[row + nx] = ink_col;
                            } else {
                                break;
                            }
                        }
                    }
                }
            } else if z_r > z0 {
                let diff = z_r - z0;
                let thr = (z_r >> 2).max(min_thr);
                let planar = z0 > 0
                    && x + 2 < w
                    && z_cur[x + 2] > z_r
                    && (z_cur[x + 2] - z_r).abs_diff(diff) <= (diff >> 2).max(6);
                if z0 == 0 || (diff > thr && !planar) {
                    fb[i] = ink_col;
                    if extra_px > 0 && z_r >= near_z {
                        for k in 1..=extra_px {
                            if x >= k && z_cur[x - k] <= z0 {
                                fb[i - k] = ink_col;
                            } else {
                                break;
                            }
                        }
                    }
                }
            }
        }
    }

    /// Render the 3D world (sky, ground grid, Z-buffered structures & gates) from an arbitrary camera.
    fn render_world_scene(
        &mut self,
        cam_pos: Vec3,
        cam_rot: Quat,
        cfg: &Config,
        track: &Track,
        active_gate: Option<usize>,
    ) {
        let pal = palette(cfg.theme);
        let cel_on = cfg.render_style.is_cel() && !pal.wireframe;
        let comic_ink = cfg.render_style.has_comic_ink() && cel_on;
        let cel_hatch = cfg.render_style.has_hatching() && cel_on;
        let cp = cel_palette(cfg.theme);

        let eff_hfov = FovPreset::effective_hfov_deg(cfg.fov_deg);
        let half_fov_rad = (eff_hfov * 0.5).to_radians();
        self.focal = self.half_w() / half_fov_rad.tan();

        // Clear 16-bit per-pixel Z-buffer (0 = farthest)
        if self.width * self.height >= 100_000 {
            let sw = self.width;
            let z_p = crate::workers::SendMutPtr(self.zbuf.as_mut_ptr());
            crate::workers::par_stripes(self.height, 240, |y0, y1| {
                let start = y0 * sw;
                let len = (y1 - y0) * sw;
                unsafe {
                    std::ptr::write_bytes(z_p.as_ptr().add(start), 0, len);
                }
            });
        } else {
            self.zbuf.fill(0);
        }

        let cam_inv = cam_rot.conjugate();

        // 1. Sky & Ground + Horizon Line + Sun/Moon/Clouds/Stars
        if cel_on {
            self.draw_cel_sky_and_ground(cam_rot, cp, cfg.detail_high);
            if cfg.sky_detail || cfg.theme == VisualTheme::Night {
                self.draw_cel_sky_detail(cam_inv, cfg.theme, cp, comic_ink);
            }
        } else {
            self.draw_sky_and_ground(cam_rot, pal, cfg.detail_high);
            if cfg.sky_detail || cfg.theme == VisualTheme::Night || cfg.theme == VisualTheme::Wireframe {
                self.draw_sky_detail(cam_inv, cfg.theme);
            }
        }

        // 2. Crisp 8m ground orientation grid (drawn before 3D geometry with Z=0)
        let grid_col = if cel_on { cp.grid_line } else { pal.grid_line };
        let step = if cfg.detail_high { 8 } else { 16 };
        let half_cnt = if cfg.detail_high { 5 } else { 3 };
        let span = (half_cnt * step) as f32;
        let gx0 = (cam_pos.x / step as f32).floor() as i32 * step;
        let gz0 = (cam_pos.z / step as f32).floor() as i32 * step;
        for i in -half_cnt..=half_cnt {
            let x = (gx0 + i * step) as f32;
            self.draw_ground_line(
                Vec3::new(x, 0.0, gz0 as f32 - span),
                Vec3::new(x, 0.0, gz0 as f32 + span),
                cam_pos,
                cam_inv,
                grid_col,
            );
            let z = (gz0 + i * step) as f32;
            self.draw_ground_line(
                Vec3::new(gx0 as f32 - span, 0.0, z),
                Vec3::new(gx0 as f32 + span, 0.0, z),
                cam_pos,
                cam_inv,
                grid_col,
            );
        }

        // 2B. Hard-edged cel-shaded ground drop shadows (flat unified shadow color, zero Z-write)
        if cel_on && cfg.detail_high {
            self.draw_cel_ground_shadows(cam_pos, cam_inv, track, cp);
        }

        // 3. Structures — Two-pass Z-buffered hidden-line rendering:
        //    Pass 3A fills all solid faces into the Z-buffer first;
        //    Pass 3B draws all visible outlines against the completed Z-buffer so NO back edges ever overlap!
        let struct_colors = |color: StructureColor, wf: bool| -> (u16, u16, u16, u16) {
            if wf {
                match color {
                    StructureColor::Concrete => (
                        rgb565(18, 46, 70),
                        rgb565(12, 32, 52),
                        rgb565(8, 22, 38),
                        rgb565(65, 235, 255), // Electric Cyan walls
                    ),
                    StructureColor::Steel => (
                        rgb565(30, 24, 66),
                        rgb565(20, 16, 48),
                        rgb565(14, 11, 34),
                        rgb565(160, 148, 255), // Electric Indigo/Violet pillars
                    ),
                    StructureColor::RedWhite => (
                        rgb565(52, 14, 38),
                        rgb565(36, 10, 28),
                        rgb565(24, 7, 18),
                        rgb565(255, 82, 188), // Neon Magenta towers
                    ),
                    StructureColor::Wood => (
                        rgb565(48, 30, 10),
                        rgb565(34, 22, 8),
                        rgb565(24, 14, 6),
                        rgb565(255, 188, 68), // Neon Amber barns/crates
                    ),
                    StructureColor::DarkWood => (
                        rgb565(38, 22, 12),
                        rgb565(28, 16, 8),
                        rgb565(20, 11, 6),
                        rgb565(225, 138, 72), // Warm copper trunks/fences
                    ),
                    StructureColor::Foliage => (
                        rgb565(14, 52, 26),
                        rgb565(10, 38, 18),
                        rgb565(6, 26, 12),
                        rgb565(90, 255, 130), // Neon Emerald tree canopies
                    ),
                    StructureColor::Hay => (
                        rgb565(56, 44, 12),
                        rgb565(42, 32, 8),
                        rgb565(30, 22, 6),
                        rgb565(255, 228, 88), // Neon Gold hay bales
                    ),
                    StructureColor::PvcWhite => (
                        rgb565(24, 48, 62),
                        rgb565(16, 36, 48),
                        rgb565(10, 24, 34),
                        rgb565(235, 250, 255), // Bright Ice-White PVC pipes
                    ),
                    StructureColor::PlasticBlue => (
                        rgb565(12, 34, 72),
                        rgb565(8, 24, 54),
                        rgb565(6, 16, 38),
                        rgb565(72, 200, 255), // Electric Sky-Blue plastic
                    ),
                    StructureColor::PlasticYellow => (
                        rgb565(58, 52, 10),
                        rgb565(44, 38, 8),
                        rgb565(30, 26, 6),
                        rgb565(255, 244, 78), // High-Vis Neon Yellow plastic
                    ),
                }
            } else {
                match color {
                    StructureColor::Concrete => (
                        rgb565(175, 178, 182),
                        rgb565(138, 142, 148),
                        rgb565(106, 110, 118),
                        rgb565(72, 76, 82),
                    ),
                    StructureColor::Steel => (
                        rgb565(115, 132, 152),
                        rgb565(82, 98, 118),
                        rgb565(58, 72, 92),
                        rgb565(40, 52, 68),
                    ),
                    StructureColor::RedWhite => (
                        rgb565(235, 235, 235),
                        rgb565(215, 58, 52),
                        rgb565(170, 42, 40),
                        rgb565(90, 22, 22),
                    ),
                    StructureColor::Wood => (
                        rgb565(175, 134, 86),
                        rgb565(145, 106, 62),
                        rgb565(112, 80, 46),
                        rgb565(72, 50, 28),
                    ),
                    StructureColor::DarkWood => (
                        rgb565(126, 88, 54),
                        rgb565(98, 66, 38),
                        rgb565(76, 50, 28),
                        rgb565(48, 32, 18),
                    ),
                    StructureColor::Foliage => (
                        rgb565(72, 156, 68),
                        rgb565(48, 122, 46),
                        rgb565(34, 92, 34),
                        rgb565(22, 60, 22),
                    ),
                    StructureColor::Hay => (
                        rgb565(228, 196, 86),
                        rgb565(202, 166, 62),
                        rgb565(168, 134, 46),
                        rgb565(112, 86, 26),
                    ),
                    StructureColor::PvcWhite => (
                        rgb565(242, 244, 248),
                        rgb565(216, 222, 232),
                        rgb565(178, 186, 200),
                        rgb565(122, 132, 148),
                    ),
                    StructureColor::PlasticBlue => (
                        rgb565(56, 174, 245),
                        rgb565(36, 136, 218),
                        rgb565(24, 102, 178),
                        rgb565(16, 64, 120),
                    ),
                    StructureColor::PlasticYellow => (
                        rgb565(250, 226, 58),
                        rgb565(234, 194, 38),
                        rgb565(198, 154, 24),
                        rgb565(136, 98, 18),
                    ),
                }
            }
        };

        let tan_x = self.half_w() / self.focal;
        let tan_y = self.half_h() / self.focal;
        let sec_x = (1.0 + tan_x * tan_x).sqrt();
        let sec_y = (1.0 + tan_y * tan_y).sqrt();
        let struct_in_frustum = |s: &crate::tracks::Structure| -> bool {
            let c = s.center();
            let hx = (s.max.x - s.min.x) * 0.5;
            let hy = (s.max.y - s.min.y) * 0.5;
            let hz = (s.max.z - s.min.z) * 0.5;
            let rad = (hx * hx + hy * hy + hz * hz).sqrt();
            let rel = cam_inv.rotate(c.sub(cam_pos));
            if rel.z + rad < NEAR_Z || rel.z - rad > 220.0 {
                return false;
            }
            if rel.x.abs() - rel.z * tan_x > rad * sec_x {
                return false;
            }
            if rel.y.abs() - rel.z * tan_y > rad * sec_y {
                return false;
            }
            true
        };

        // Collect frustum-visible structures once into a zero-alloc stack buffer and sort
        // front-to-back by nearest AABB distance so close objects write high Z values first,
        // rejecting background overdraw when flying right next to walls/crates/buildings.
        let mut vis_structs = [(0.0f32, 0usize); 256];
        let mut vis_count = 0usize;
        for (idx, s) in track.structures.iter().enumerate() {
            if !struct_in_frustum(s) {
                continue;
            }
            let dx = if cam_pos.x < s.min.x {
                s.min.x - cam_pos.x
            } else if cam_pos.x > s.max.x {
                cam_pos.x - s.max.x
            } else {
                0.0
            };
            let dy = if cam_pos.y < s.min.y {
                s.min.y - cam_pos.y
            } else if cam_pos.y > s.max.y {
                cam_pos.y - s.max.y
            } else {
                0.0
            };
            let dz = if cam_pos.z < s.min.z {
                s.min.z - cam_pos.z
            } else if cam_pos.z > s.max.z {
                cam_pos.z - s.max.z
            } else {
                0.0
            };
            let dist_sq = dx * dx + dy * dy + dz * dz;
            if vis_count < vis_structs.len() {
                vis_structs[vis_count] = (dist_sq, idx);
                vis_count += 1;
            }
        }
        vis_structs[..vis_count].sort_unstable_by(|a, b| a.0.total_cmp(&b.0));

        // Pass 3A: Rasterize all visible structure faces front-to-back into framebuffer + Z-buffer
        if cel_on {
            // Directional 3-band toon shading using the theme's sun/moon light vector:
            //   band 2 = sunlit (clean), band 1 = mid-shade (single hatch), band 0 = deep shadow (cross hatch)
            let sun = cp.sun_dir;
            let side_band = |ndotl: f32| -> u8 {
                if ndotl > 0.25 {
                    2
                } else if ndotl > -0.18 {
                    1
                } else {
                    0
                }
            };
            let b_neg_z = side_band(-sun.z);
            let b_pos_z = side_band(sun.z);
            let b_neg_x = side_band(-sun.x);
            let b_pos_x = side_band(sun.x);

            for &(_, idx) in &vis_structs[..vis_count] {
                let s = &track.structures[idx];
                let (c_top, c_lit, c_mid, c_shd) = cel_struct_ramp(s.color, cfg.theme);
                let pick = |band: u8| -> (u16, u16, u8) {
                    let col = match band {
                        2 => c_lit,
                        1 => c_mid,
                        _ => c_shd,
                    };
                    let hm = if !cel_hatch {
                        0
                    } else if band == 1 {
                        1
                    } else if band == 0 {
                        2
                    } else {
                        0
                    };
                    let hcol = if hm > 0 { blend_rgb565(col, cp.ink, 5) } else { col };
                    (col, hcol, hm)
                };
                let (x0, y0, z0) = (s.min.x, s.min.y, s.min.z);
                let (x1, y1, z1) = (s.max.x, s.max.y, s.max.z);
                if cam_pos.y > y1 {
                    self.draw_3d_quad_fill_z(
                        [Vec3::new(x0, y1, z0), Vec3::new(x1, y1, z0), Vec3::new(x1, y1, z1), Vec3::new(x0, y1, z1)],
                        cam_pos, cam_inv, c_top,
                    );
                }
                if cam_pos.y < y0 {
                    let (col, hcol, hm) = pick(0);
                    self.draw_3d_quad_fill_z_cel(
                        [Vec3::new(x0, y0, z0), Vec3::new(x1, y0, z0), Vec3::new(x1, y0, z1), Vec3::new(x0, y0, z1)],
                        cam_pos, cam_inv, col, hcol, hm,
                    );
                }
                if cam_pos.z < z0 {
                    let (col, hcol, hm) = pick(b_neg_z);
                    self.draw_3d_quad_fill_z_cel(
                        [Vec3::new(x0, y0, z0), Vec3::new(x1, y0, z0), Vec3::new(x1, y1, z0), Vec3::new(x0, y1, z0)],
                        cam_pos, cam_inv, col, hcol, hm,
                    );
                }
                if cam_pos.z > z1 {
                    let (col, hcol, hm) = pick(b_pos_z);
                    self.draw_3d_quad_fill_z_cel(
                        [Vec3::new(x0, y0, z1), Vec3::new(x1, y0, z1), Vec3::new(x1, y1, z1), Vec3::new(x0, y1, z1)],
                        cam_pos, cam_inv, col, hcol, hm,
                    );
                }
                if cam_pos.x < x0 {
                    let (col, hcol, hm) = pick(b_neg_x);
                    self.draw_3d_quad_fill_z_cel(
                        [Vec3::new(x0, y0, z0), Vec3::new(x0, y0, z1), Vec3::new(x0, y1, z1), Vec3::new(x0, y1, z0)],
                        cam_pos, cam_inv, col, hcol, hm,
                    );
                }
                if cam_pos.x > x1 {
                    let (col, hcol, hm) = pick(b_pos_x);
                    self.draw_3d_quad_fill_z_cel(
                        [Vec3::new(x1, y0, z0), Vec3::new(x1, y0, z1), Vec3::new(x1, y1, z1), Vec3::new(x1, y1, z0)],
                        cam_pos, cam_inv, col, hcol, hm,
                    );
                }
            }
        } else {
            for &(_, idx) in &vis_structs[..vis_count] {
                let s = &track.structures[idx];
                let (c_top, c_side_a, c_side_b, _) = struct_colors(s.color, pal.wireframe);
                let (x0, y0, z0) = (s.min.x, s.min.y, s.min.z);
                let (x1, y1, z1) = (s.max.x, s.max.y, s.max.z);
                if cam_pos.y > y1 {
                    self.draw_3d_quad_fill_z(
                        [Vec3::new(x0, y1, z0), Vec3::new(x1, y1, z0), Vec3::new(x1, y1, z1), Vec3::new(x0, y1, z1)],
                        cam_pos, cam_inv, c_top,
                    );
                }
                if cam_pos.y < y0 {
                    self.draw_3d_quad_fill_z(
                        [Vec3::new(x0, y0, z0), Vec3::new(x1, y0, z0), Vec3::new(x1, y0, z1), Vec3::new(x0, y0, z1)],
                        cam_pos, cam_inv, c_side_b,
                    );
                }
                if cam_pos.z < z0 {
                    self.draw_3d_quad_fill_z(
                        [Vec3::new(x0, y0, z0), Vec3::new(x1, y0, z0), Vec3::new(x1, y1, z0), Vec3::new(x0, y1, z0)],
                        cam_pos, cam_inv, c_side_a,
                    );
                }
                if cam_pos.z > z1 {
                    self.draw_3d_quad_fill_z(
                        [Vec3::new(x0, y0, z1), Vec3::new(x1, y0, z1), Vec3::new(x1, y1, z1), Vec3::new(x0, y1, z1)],
                        cam_pos, cam_inv, c_side_a,
                    );
                }
                if cam_pos.x < x0 {
                    self.draw_3d_quad_fill_z(
                        [Vec3::new(x0, y0, z0), Vec3::new(x0, y0, z1), Vec3::new(x0, y1, z1), Vec3::new(x0, y1, z0)],
                        cam_pos, cam_inv, c_side_b,
                    );
                }
                if cam_pos.x > x1 {
                    self.draw_3d_quad_fill_z(
                        [Vec3::new(x1, y0, z0), Vec3::new(x1, y0, z1), Vec3::new(x1, y1, z1), Vec3::new(x1, y1, z0)],
                        cam_pos, cam_inv, c_side_b,
                    );
                }
            }
        }

        // Pass 3B: Draw all visible structure edges strictly occluded against the completed Z-buffer
        for &(_, idx) in &vis_structs[..vis_count] {
            let s = &track.structures[idx];
            let c_edge = if comic_ink {
                cp.ink
            } else if cel_on {
                let (_, _, _, c_shd) = cel_struct_ramp(s.color, cfg.theme);
                blend_rgb565(c_shd, cp.ink, 2)
            } else {
                struct_colors(s.color, pal.wireframe).3
            };
            let (x0, y0, z0) = (s.min.x, s.min.y, s.min.z);
            let (x1, y1, z1) = (s.max.x, s.max.y, s.max.z);
            if cam_pos.y > y1 {
                // Subtle comic sunlit bevel highlight inset inside top face perimeter (WebFPV edge-lip style)
                if cel_on && cfg.detail_high && (x1 - x0) > 0.7 && (z1 - z0) > 0.7 {
                    let (c_top, _, _, _) = cel_struct_ramp(s.color, cfg.theme);
                    let rim_col = blend_rgb565(c_top, cp.rim_light, 4);
                    let inset = 0.08_f32.min((x1 - x0) * 0.12).min((z1 - z0) * 0.12);
                    self.draw_3d_quad_edges_z(
                        [
                            Vec3::new(x0 + inset, y1, z0 + inset),
                            Vec3::new(x1 - inset, y1, z0 + inset),
                            Vec3::new(x1 - inset, y1, z1 - inset),
                            Vec3::new(x0 + inset, y1, z1 - inset),
                        ],
                        cam_pos,
                        cam_inv,
                        rim_col,
                    );
                }
                self.draw_3d_quad_edges_z(
                    [Vec3::new(x0, y1, z0), Vec3::new(x1, y1, z0), Vec3::new(x1, y1, z1), Vec3::new(x0, y1, z1)],
                    cam_pos, cam_inv, c_edge,
                );
            }
            if cam_pos.y < y0 {
                self.draw_3d_quad_edges_z(
                    [Vec3::new(x0, y0, z0), Vec3::new(x1, y0, z0), Vec3::new(x1, y0, z1), Vec3::new(x0, y0, z1)],
                    cam_pos, cam_inv, c_edge,
                );
            }
            if cam_pos.z < z0 {
                self.draw_3d_quad_edges_z(
                    [Vec3::new(x0, y0, z0), Vec3::new(x1, y0, z0), Vec3::new(x1, y1, z0), Vec3::new(x0, y1, z0)],
                    cam_pos, cam_inv, c_edge,
                );
            }
            if cam_pos.z > z1 {
                self.draw_3d_quad_edges_z(
                    [Vec3::new(x0, y0, z1), Vec3::new(x1, y0, z1), Vec3::new(x1, y1, z1), Vec3::new(x0, y1, z1)],
                    cam_pos, cam_inv, c_edge,
                );
            }
            if cam_pos.x < x0 {
                self.draw_3d_quad_edges_z(
                    [Vec3::new(x0, y0, z0), Vec3::new(x0, y0, z1), Vec3::new(x0, y1, z1), Vec3::new(x0, y1, z0)],
                    cam_pos, cam_inv, c_edge,
                );
            }
            if cam_pos.x > x1 {
                self.draw_3d_quad_edges_z(
                    [Vec3::new(x1, y0, z0), Vec3::new(x1, y0, z1), Vec3::new(x1, y1, z1), Vec3::new(x1, y1, z0)],
                    cam_pos, cam_inv, c_edge,
                );
            }
        }

        // 4. Solid 3D Racing Gates (Z-buffered volume posts & beams so they never disappear!)
        for (idx, g) in track.gates.iter().enumerate() {
            // Role-aware palette: Active gate pops (neon lime + banner in Wireframe),
            // the UpNext gate glows subtly, and remaining gates recede.
            let gs = crate::gate_style::resolve_gate_style(
                idx,
                track.gates.len(),
                active_gate,
                cfg.theme,
                cfg.render_style,
            );
            let is_next = gs.show_banner;
            let main_col = gs.main_col;
            let hi_col = gs.hi_col;
            let main_side = gs.main_side;
            let hi_side = gs.hi_side;
            let beam_edge = gs.beam_edge;
            let top_edge = gs.top_edge;
            let banner_edge = if comic_ink { cp.ink } else { gs.banner_edge };
            let _ = cel_on;

            match g.kind {
                GateKind::Box => {
                    let right = g.right();
                    let fwd = g.forward();
                    let hw = g.width * 0.5;
                    let outer_hw = hw + GATE_POST_HW;
                    let inner_hw = (hw - GATE_POST_HW).max(0.1);
                    let top_y = g.pos.y + g.height;
                    let (bot_y, bot_hw) = g.bottom_bar_y_hw();

                    // Solid bottom 3D crossbar spanning strictly between left & right posts (100% symmetrical & flush)
                    let bot_c = Vec3::new(g.pos.x, bot_y, g.pos.z);
                    self.draw_gate_box(
                        bot_c,
                        right,
                        fwd,
                        inner_hw,
                        bot_hw,
                        GATE_POST_HW,
                        cam_pos,
                        cam_inv,
                        main_col,
                        main_col,
                        main_side,
                        beam_edge,
                    );

                    // Left & Right vertical 3D posts running continuously from gate base to top crossbar
                    let post_y0 = bot_y - bot_hw;
                    let post_y1 = top_y - GATE_TOP_HW;
                    if post_y1 > post_y0 {
                        let post_cy = (post_y0 + post_y1) * 0.5;
                        let post_hy = (post_y1 - post_y0) * 0.5;
                        let r_vec = right.scale(hw);
                        let p_l = Vec3::new(g.pos.x - r_vec.x, post_cy, g.pos.z - r_vec.z);
                        let p_r = Vec3::new(g.pos.x + r_vec.x, post_cy, g.pos.z + r_vec.z);
                        self.draw_gate_box(
                            p_l,
                            right,
                            fwd,
                            GATE_POST_HW,
                            post_hy,
                            GATE_POST_HW,
                            cam_pos,
                            cam_inv,
                            main_col,
                            hi_col,
                            main_side,
                            beam_edge,
                        );
                        self.draw_gate_box(
                            p_r,
                            right,
                            fwd,
                            GATE_POST_HW,
                            post_hy,
                            GATE_POST_HW,
                            cam_pos,
                            cam_inv,
                            main_col,
                            hi_col,
                            main_side,
                            beam_edge,
                        );
                    }

                    // Solid top horizontal 3D crossbar (full outer width across posts, flush front/back depth)
                    let top_c = Vec3::new(g.pos.x, top_y, g.pos.z);
                    self.draw_gate_box(
                        top_c,
                        right,
                        fwd,
                        outer_hw,
                        GATE_TOP_HW,
                        GATE_POST_HW,
                        cam_pos,
                        cam_inv,
                        hi_col,
                        hi_col,
                        hi_side,
                        top_edge,
                    );

                    // Solid top banner stacked cleanly ABOVE the top crossbar (zero coplanar Z-fighting!)
                    if is_next {
                        let banner_cy = top_y + GATE_TOP_HW + GATE_BANNER_H * 0.5;
                        let banner_c = Vec3::new(g.pos.x, banner_cy, g.pos.z);
                        self.draw_gate_box(
                            banner_c,
                            right,
                            fwd,
                            outer_hw,
                            GATE_BANNER_H * 0.5,
                            GATE_BANNER_HD,
                            cam_pos,
                            cam_inv,
                            main_col,
                            hi_col,
                            main_side,
                            banner_edge,
                        );
                    }

                    // Elevated gate stilts from ground cleanly up to underside of bottom crossbar
                    if g.pos.y > 0.2 {
                        let stilt_top = bot_y - bot_hw;
                        if stilt_top > 0.02 {
                            let stilt_cy = stilt_top * 0.5;
                            let stilt_hy = stilt_top * 0.5;
                            let r_vec = right.scale(hw);
                            let stilt_col = if cel_on { rgb565(92, 102, 118) } else { rgb565(100, 108, 120) };
                            let stilt_side = blend_rgb565(stilt_col, rgb565(25, 30, 40), 3);
                            let stilt_edge = if cel_on { stilt_col } else { rgb565(145, 155, 170) };
                            let s_l = Vec3::new(g.pos.x - r_vec.x, stilt_cy, g.pos.z - r_vec.z);
                            let s_r = Vec3::new(g.pos.x + r_vec.x, stilt_cy, g.pos.z + r_vec.z);
                            self.draw_gate_box(
                                s_l,
                                right,
                                fwd,
                                GATE_STILT_HW,
                                stilt_hy,
                                GATE_STILT_HW,
                                cam_pos,
                                cam_inv,
                                stilt_col,
                                stilt_col,
                                stilt_side,
                                stilt_edge,
                            );
                            self.draw_gate_box(
                                s_r,
                                right,
                                fwd,
                                GATE_STILT_HW,
                                stilt_hy,
                                GATE_STILT_HW,
                                cam_pos,
                                cam_inv,
                                stilt_col,
                                stilt_col,
                                stilt_side,
                                stilt_edge,
                            );
                        }
                    }
                }
                GateKind::Dive => {
                    let hw = g.width * 0.5;
                    let outer_hw = hw + GATE_DIVE_HW;
                    let inner_hw = (hw - GATE_DIVE_HW).max(0.1);
                    self.draw_gate_box(
                        Vec3::new(g.pos.x, g.pos.y, g.pos.z - hw),
                        Vec3::RIGHT,
                        Vec3::FORWARD,
                        outer_hw,
                        GATE_DIVE_HW,
                        GATE_DIVE_HW,
                        cam_pos,
                        cam_inv,
                        hi_col,
                        hi_col,
                        hi_side,
                        top_edge,
                    );
                    self.draw_gate_box(
                        Vec3::new(g.pos.x, g.pos.y, g.pos.z + hw),
                        Vec3::RIGHT,
                        Vec3::FORWARD,
                        outer_hw,
                        GATE_DIVE_HW,
                        GATE_DIVE_HW,
                        cam_pos,
                        cam_inv,
                        hi_col,
                        hi_col,
                        hi_side,
                        top_edge,
                    );
                    self.draw_gate_box(
                        Vec3::new(g.pos.x + hw, g.pos.y, g.pos.z),
                        Vec3::RIGHT,
                        Vec3::FORWARD,
                        GATE_DIVE_HW,
                        GATE_DIVE_HW,
                        inner_hw,
                        cam_pos,
                        cam_inv,
                        main_col,
                        hi_col,
                        main_side,
                        beam_edge,
                    );
                    self.draw_gate_box(
                        Vec3::new(g.pos.x - hw, g.pos.y, g.pos.z),
                        Vec3::RIGHT,
                        Vec3::FORWARD,
                        GATE_DIVE_HW,
                        GATE_DIVE_HW,
                        inner_hw,
                        cam_pos,
                        cam_inv,
                        main_col,
                        hi_col,
                        main_side,
                        beam_edge,
                    );
                }
            }
        }

        // 4B. Distance-weighted Z-buffer outer silhouette ink pass (Comic Ink only)
        if comic_ink {
            self.apply_cel_silhouette_ink(cp.ink, cfg.detail_high);
        }
    }

    /// Draw a solid 6-DOF oriented 3D box into the Z-buffer (used for AI bot drones).
    #[allow(clippy::too_many_arguments)]
    fn draw_oriented_box(
        &mut self,
        center: Vec3,
        ax_x: Vec3,
        ax_y: Vec3,
        ax_z: Vec3,
        hx: f32,
        hy: f32,
        hz: f32,
        cam_pos: Vec3,
        cam_inv: Quat,
        col_top: u16,
        col_side: u16,
        col_front: u16,
        edge: u16,
    ) {
        let rel = cam_pos.sub(center);
        let dx = rel.dot(ax_x);
        let dy = rel.dot(ax_y);
        let dz = rel.dot(ax_z);
        let ux = ax_x.scale(hx);
        let uy = ax_y.scale(hy);
        let uz = ax_z.scale(hz);

        if dz > hz {
            let fc = center.add(uz);
            self.draw_3d_quad_z(
                [fc.sub(ux).sub(uy), fc.add(ux).sub(uy), fc.add(ux).add(uy), fc.sub(ux).add(uy)],
                cam_pos, cam_inv, col_front, edge, false,
            );
        } else if dz < -hz {
            let fc = center.sub(uz);
            self.draw_3d_quad_z(
                [fc.sub(ux).sub(uy), fc.add(ux).sub(uy), fc.add(ux).add(uy), fc.sub(ux).add(uy)],
                cam_pos, cam_inv, col_front, edge, false,
            );
        }
        if dy > hy {
            let fc = center.add(uy);
            self.draw_3d_quad_z(
                [fc.sub(ux).sub(uz), fc.add(ux).sub(uz), fc.add(ux).add(uz), fc.sub(ux).add(uz)],
                cam_pos, cam_inv, col_top, edge, false,
            );
        } else if dy < -hy {
            let fc = center.sub(uy);
            self.draw_3d_quad_z(
                [fc.sub(ux).sub(uz), fc.add(ux).sub(uz), fc.add(ux).add(uz), fc.sub(ux).add(uz)],
                cam_pos, cam_inv, col_side, edge, false,
            );
        }
        if dx > hx {
            let fc = center.add(ux);
            self.draw_3d_quad_z(
                [fc.sub(uz).sub(uy), fc.add(uz).sub(uy), fc.add(uz).add(uy), fc.sub(uz).add(uy)],
                cam_pos, cam_inv, col_side, edge, false,
            );
        } else if dx < -hx {
            let fc = center.sub(ux);
            self.draw_3d_quad_z(
                [fc.sub(uz).sub(uy), fc.add(uz).sub(uy), fc.add(uz).add(uy), fc.sub(uz).add(uy)],
                cam_pos, cam_inv, col_side, edge, false,
            );
        }
    }

    /// Render a single AI bot drone cloned from the player's selected `QuadClass` in its distinct color.
    fn draw_bot_drone(&mut self, bot: &BotDrone, quad_class: QuadClass, cam_pos: Vec3, cam_inv: Quat) {
        if !bot.active {
            return;
        }
        let tc = Self::world_to_cam(bot.pos, cam_pos, cam_inv);
        if tc.z < 0.25 || tc.z > 135.0 {
            return;
        }

        // Distinct high-contrast color palettes for Bot 1 (Cyan/Blue) vs Bot 2 (Orange/Gold)
        let (col_body, col_arm, col_canopy, col_prop, col_led, col_edge) = if bot.color_idx == 0 {
            (
                rgb565(30, 225, 255),  // Cyan primary
                rgb565(25, 115, 215),  // Electric blue arms/underside
                rgb565(200, 248, 255), // Bright cyan canopy
                rgb565(255, 85, 225),  // Magenta spinning props
                rgb565(255, 60, 210),  // Rear LED
                rgb565(12, 36, 56),    // Crisp outline
            )
        } else {
            (
                rgb565(255, 145, 25),  // Hot orange primary
                rgb565(205, 70, 20),   // Deep amber arms/underside
                rgb565(255, 232, 130), // Gold canopy
                rgb565(120, 255, 70),  // Lime spinning props
                rgb565(140, 255, 60),  // Rear LED
                rgb565(56, 24, 10),    // Crisp outline
            )
        };

        // Visual scale: slightly boosted for crisp visibility at 320x170 while preserving QuadClass proportions
        let (arm_r, body_w, body_h, body_l, prop_r, ducted, tall_pack) = match quad_class {
            QuadClass::Whoop65 => (0.20, 0.08, 0.055, 0.09, 0.10, true, false),
            QuadClass::Mobula6FreestyleHD => (0.20, 0.08, 0.058, 0.092, 0.10, true, false),
            QuadClass::Air75II => (0.24, 0.09, 0.06, 0.10, 0.12, true, false),
            QuadClass::Mobula7FreestyleHD => (0.24, 0.09, 0.063, 0.105, 0.12, true, false),
            QuadClass::Meteor75ProII => (0.26, 0.10, 0.065, 0.11, 0.13, true, false),
            QuadClass::Toothpick3 => (0.31, 0.08, 0.055, 0.11, 0.14, false, false),
            QuadClass::Freestyle5 => (0.42, 0.13, 0.075, 0.21, 0.19, false, true),
            QuadClass::Racer5 => (0.40, 0.11, 0.06, 0.18, 0.18, false, false),
        };

        let (ax_x, ax_y, ax_z) = bot.rot.basis();

        // 1. Center chassis + canopy (matches selected QuadClass silhouette)
        self.draw_oriented_box(
            bot.pos,
            ax_x,
            ax_y,
            ax_z,
            body_w,
            body_h,
            body_l,
            cam_pos,
            cam_inv,
            col_canopy,
            col_body,
            col_arm,
            col_edge,
        );
        if tall_pack {
            // 5" Freestyle top-mounted LiPo pack & front action cam pod
            let pack_c = bot.pos.add(ax_y.scale(body_h + 0.045));
            self.draw_oriented_box(
                pack_c,
                ax_x,
                ax_y,
                ax_z,
                body_w * 0.72,
                0.045,
                body_l * 0.72,
                cam_pos,
                cam_inv,
                col_body,
                col_arm,
                col_canopy,
                col_edge,
            );
        }

        // 2. Bright rear LED beacon so bots pop cleanly when chasing them
        let led_c = bot.pos.sub(ax_z.scale(body_l + 0.025));
        self.draw_oriented_box(
            led_c,
            ax_x,
            ax_y,
            ax_z,
            body_w * 0.65,
            body_h * 0.45,
            0.025,
            cam_pos,
            cam_inv,
            col_led,
            col_led,
            col_led,
            col_led,
        );

        // 3. Four X-frame motor arms + spinning prop blades (and colored ducts for tinywhoops!)
        let corners: [(f32, f32); 4] = [(-1.0, 1.0), (1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)];
        let (ps, pc) = bot.prop_phase.sin_cos();
        let prop_ax1 = ax_x.scale(pc).add(ax_z.scale(ps));
        let prop_ax2 = ax_x.scale(-ps).add(ax_z.scale(pc));

        for &(sx, sz) in &corners {
            let motor_off = ax_x.scale(sx * arm_r).add(ax_z.scale(sz * arm_r));
            let motor_pos = bot.pos.add(motor_off);
            let arm_mid = bot.pos.add(motor_off.scale(0.5));
            let arm_dir = motor_off.normalized();
            let arm_side = ax_y.cross(arm_dir).normalized();

            // Thin carbon/colored X-arm strut
            let arm_len = arm_r * 0.72;
            let arm_w = if ducted { 0.025 } else { 0.032 };
            let a0 = arm_mid.sub(arm_dir.scale(arm_len)).sub(arm_side.scale(arm_w));
            let a1 = arm_mid.add(arm_dir.scale(arm_len)).sub(arm_side.scale(arm_w));
            let a2 = arm_mid.add(arm_dir.scale(arm_len)).add(arm_side.scale(arm_w));
            let a3 = arm_mid.sub(arm_dir.scale(arm_len)).add(arm_side.scale(arm_w));
            self.draw_3d_quad_z([a0, a1, a2, a3], cam_pos, cam_inv, col_arm, col_edge, false);

            // Ducted whoop prop guard ring
            if ducted {
                let dr = prop_r * 1.15;
                let dh = 0.042;
                let ring_top = motor_pos.add(ax_y.scale(dh));
                let rx = ax_x.scale(dr);
                let rz = ax_z.scale(dr);
                self.draw_3d_quad_z(
                    [
                        ring_top.sub(rx).sub(rz),
                        ring_top.add(rx).sub(rz),
                        ring_top.add(rx).add(rz),
                        ring_top.sub(rx).add(rz),
                    ],
                    cam_pos,
                    cam_inv,
                    col_body,
                    col_edge,
                    false,
                );
            }

            // Spinning prop disc (rotating diamond quad)
            let prop_c = motor_pos.add(ax_y.scale(if ducted { 0.048 } else { 0.038 }));
            let p1 = prop_ax1.scale(prop_r);
            let p2 = prop_ax2.scale(prop_r);
            self.draw_3d_quad_z(
                [prop_c.sub(p1), prop_c.add(p2), prop_c.add(p1), prop_c.sub(p2)],
                cam_pos,
                cam_inv,
                col_prop,
                col_canopy,
                false,
            );
        }
    }

    /// Render all active AI bots in 3D + compact screen-space rival pips so they stay readable at distance.
    fn render_bot_drones(&mut self, bots: &BotSwarm, cfg: &Config, cam_pos: Vec3, cam_inv: Quat) {
        for b in &bots.bots {
            self.draw_bot_drone(b, cfg.quad, cam_pos, cam_inv);
        }
        // Subtle screen-space rival tags (B1 / B2) so distant bots remain trackable on the 320x170 LCD
        if cfg.osd_enabled && cfg.osd_bot_names {
            let s = self.ui_scale();
            let w = self.w();
            let h = self.h();
            for b in &bots.bots {
                if !b.active {
                    continue;
                }
                let tc = Self::world_to_cam(b.pos.add(Vec3::new(0.0, 0.55, 0.0)), cam_pos, cam_inv);
                if tc.z > 0.6 && tc.z < 95.0 {
                    let p = self.project_sv(tc);
                    let sx = p.x as i32;
                    let sy = p.y as i32;
                    if sx >= 8 * s && sx < w - 16 * s && sy >= 12 * s && sy < h - 12 * s {
                        let (tag, col) = if b.color_idx == 0 {
                            ("B1", rgb565(60, 235, 255))
                        } else {
                            ("B2", rgb565(255, 165, 45))
                        };
                        self.draw_text(sx - 6 * s, sy - 9 * s, tag, col, s, true);
                    }
                }
            }
        }
    }

    /// Render foreshortened front-left and front-right propellers, motor bell nubs, and whoop ducts
    /// creeping into the bottom corners of the camera view at low/stock camera tilt (`< 35°`, zero heap allocs).
    fn draw_low_angle_props(&mut self, quad: &QuadState, cfg: &Config) {
        if cfg.camera_tilt_deg >= 35 {
            return;
        }
        let fov_boost = (FovPreset::effective_hfov_deg(cfg.fov_deg) / 100.0).clamp(0.9, 1.32);
        let base_vis = ((35.0 - cfg.camera_tilt_deg as f32) / 35.0).clamp(0.0, 1.0);
        let vis = (base_vis * fov_boost).clamp(0.0, 1.25);
        if vis <= 0.01 {
            return;
        }

        let sw = self.width as i32;
        let sh = self.height as i32;
        let wf = sw as f32;
        let hf = sh as f32;
        let spinning = quad.armed || quad.motor_thr >= 0.02;
        let ducted = cfg.quad.is_ducted();

        let disc_col = rgb565(175, 198, 222);
        let tip_col = rgb565(220, 238, 255);
        let streak_col = rgb565(42, 50, 64);
        let blade_body = rgb565(34, 40, 52);
        let blade_hi = rgb565(138, 156, 180);
        let duct_top = rgb565(112, 126, 148);
        let duct_shade = rgb565(44, 52, 66);
        let bell_hi = rgb565(175, 190, 212);
        let bell_dark = rgb565(46, 54, 68);

        for side_idx in 0..2 {
            let side = if side_idx == 0 { -1.0_f32 } else { 1.0_f32 };
            let cx = if side_idx == 0 { wf * 0.16 } else { wf * 0.84 };
            let v_clamped = vis.min(1.0);
            let rx = (wf * (0.142 + 0.026 * v_clamped)).max(8.0);
            let ry = (hf * (0.052 + 0.036 * v_clamped)).max(4.0);
            let cy = hf + ry * 0.50 - (hf * 0.175) * vis;

            let max_rx = if ducted { rx * 1.18 } else { rx * 1.02 };
            let max_ry = if ducted { ry * 1.30 } else { ry * 1.06 };
            let x0 = ((cx - max_rx).floor() as i32).max(0);
            let x1 = ((cx + max_rx).ceil() as i32).min(sw - 1);
            let y0 = ((cy - max_ry).floor() as i32).max(0);
            let y1 = ((cy + max_ry).ceil() as i32).min(sh - 1);
            if x0 > x1 || y0 > y1 {
                continue;
            }

            let inv_rx = 1.0 / rx;
            let inv_ry = 1.0 / ry;
            let base_phase = if spinning {
                quad.flight_time * (42.0 + 96.0 * quad.motor_thr) + (side_idx as f32) * 1.15
            } else if side_idx == 0 {
                0.38
            } else {
                1.26
            };

            let mut static_blades = [(0.0_f32, 0.0_f32); 3];
            if !spinning {
                for (k, slot) in static_blades.iter_mut().enumerate() {
                    let a = base_phase + (k as f32) * 2.094_395;
                    *slot = (a.cos(), a.sin());
                }
            }

            for y in y0..=y1 {
                let row = (y as usize) * self.width;
                let ny = (y as f32 - cy) * inv_ry;
                let ny2 = ny * ny;

                // Per-scanline CMOS rolling-shutter phase bend when spinning
                let blades = if spinning {
                    let rs_phase = base_phase + ((y - y0) as f32) * 0.048 * side;
                    let a0 = rs_phase;
                    let a1 = rs_phase + 2.094_395;
                    let a2 = rs_phase + 4.188_79;
                    [(a0.cos(), a0.sin()), (a1.cos(), a1.sin()), (a2.cos(), a2.sin())]
                } else {
                    static_blades
                };

                for x in x0..=x1 {
                    let nx = (x as f32 - cx) * inv_rx;
                    let r2 = nx * nx + ny2;
                    let idx = row + (x as usize);
                    let c = self.fb[idx];

                    if ducted && r2 > 1.02 && r2 <= 1.36 {
                        let dcol = if ny < -0.22 { duct_top } else { duct_shade };
                        self.fb[idx] = blend_rgb565(c, dcol, 6);
                    } else if r2 <= 0.042 {
                        let bcol = if ny < -0.07 { bell_hi } else { bell_dark };
                        self.fb[idx] = bcol;
                    } else if r2 <= 1.0 {
                        if spinning {
                            let mut out = if r2 > 0.86 {
                                blend_rgb565(c, tip_col, 3)
                            } else {
                                blend_rgb565(c, disc_col, 1)
                            };
                            for &(bx, by) in &blades {
                                let along = nx * bx + ny * by;
                                if along > 0.0 {
                                    let perp = (nx * by - ny * bx).abs();
                                    if perp < 0.12 * (0.45 + 0.55 * r2) {
                                        out = blend_rgb565(out, streak_col, 3);
                                        break;
                                    }
                                }
                            }
                            self.fb[idx] = out;
                        } else {
                            for &(bx, by) in &blades {
                                let along = nx * bx + ny * by;
                                if along > 0.0 && along <= 0.98 {
                                    let signed_perp = nx * by - ny * bx;
                                    let half_chord = 0.095 * (1.0 - 0.35 * along);
                                    if signed_perp.abs() <= half_chord {
                                        let bcol = if signed_perp > half_chord * 0.32 {
                                            blade_hi
                                        } else {
                                            blade_body
                                        };
                                        self.fb[idx] = blend_rgb565(c, bcol, 6);
                                        break;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    fn c03_lut() -> &'static [u16; 65536] {
        static LUT: std::sync::OnceLock<Box<[u16; 65536]>> = std::sync::OnceLock::new();
        LUT.get_or_init(|| {
            let mut b = vec![0u16; 65536].into_boxed_slice();
            for (c, slot) in b.iter_mut().enumerate() {
                let c = c as u16;
                let mut r = (c >> 11) & 31;
                let mut g = (c >> 5) & 63;
                let mut bl = c & 31;
                if r >= 7 {
                    r = (r + 2).min(31);
                } else if r >= 2 {
                    r += 1;
                }
                if g >= 14 {
                    g = (g + 1).min(63);
                }
                if bl > 0 && (r + bl) < 14 {
                    bl -= 1;
                }
                *slot = (r << 11) | (g << 5) | bl;
            }
            b.try_into().unwrap()
        })
    }

    fn pinchy_lut() -> &'static [u16; 65536] {
        static LUT: std::sync::OnceLock<Box<[u16; 65536]>> = std::sync::OnceLock::new();
        LUT.get_or_init(|| {
            let mut b = vec![0u16; 65536].into_boxed_slice();
            for (c, slot) in b.iter_mut().enumerate() {
                let c = c as u16;
                let r = (c >> 11) & 31;
                let g = (c >> 5) & 63;
                let bl = c & 31;
                let r_pop = if r > 4 { ((r * 35) >> 5).min(31) } else { r.saturating_sub(1) };
                let g_pop = if g > 9 { ((g * 34) >> 5).min(63) } else { g.saturating_sub(1) };
                let b_pop = if bl > 4 { ((bl * 35) >> 5).min(31) } else { bl.saturating_sub(1) };
                *slot = (r_pop << 11) | (g_pop << 5) | b_pop;
            }
            b.try_into().unwrap()
        })
    }

    fn aircam_lut() -> &'static [u16; 65536] {
        static LUT: std::sync::OnceLock<Box<[u16; 65536]>> = std::sync::OnceLock::new();
        LUT.get_or_init(|| {
            let mut b = vec![0u16; 65536].into_boxed_slice();
            for (c, slot) in b.iter_mut().enumerate() {
                let c = c as u16;
                let mut r = (c >> 11) & 31;
                let mut g = (c >> 5) & 63;
                let mut bl = c & 31;
                if r < 12 {
                    r += (13 - r) >> 2;
                }
                if g < 24 {
                    g += (26 - g) >> 2;
                }
                if bl < 12 {
                    bl += (13 - bl) >> 2;
                }
                if (6..31).contains(&bl) {
                    bl += 1;
                }
                *slot = (r << 11) | (g << 5) | bl;
            }
            b.try_into().unwrap()
        })
    }

    fn hdzero_lut() -> &'static [u16; 65536] {
        static LUT: std::sync::OnceLock<Box<[u16; 65536]>> = std::sync::OnceLock::new();
        LUT.get_or_init(|| {
            let mut b = vec![0u16; 65536].into_boxed_slice();
            for (c, slot) in b.iter_mut().enumerate() {
                let c = c as u16;
                let mut r = (c >> 11) & 31;
                let mut g = (c >> 5) & 63;
                let mut bl = c & 31;
                if (18..31).contains(&r) {
                    r += 1;
                } else if r <= 2 && r > 0 {
                    r -= 1;
                }
                if (34..63).contains(&g) {
                    g += 1;
                } else if g <= 4 && g > 0 {
                    g -= 1;
                }
                if (14..31).contains(&bl) {
                    bl += 1;
                }
                *slot = (r << 11) | (g << 5) | bl;
            }
            b.try_into().unwrap()
        })
    }

    /// Integer radius half-width for `nx^2 + ny2 <= r2_max`, mapped back to pixel column distance from center.
    #[inline]
    fn vig_margin(ny2: i32, r2_max: i32, half_w: i32, sw: usize) -> usize {
        if ny2 >= r2_max {
            return sw;
        }
        let max_nx = ((r2_max - ny2) as f32).sqrt() as i32;
        let inner_dx = (max_nx * half_w) / 256;
        (half_w - inner_dx).max(0) as usize
    }

    /// Apply zero-allocation per-camera-sensor color science & lens optics directly to `self.fb`.
    fn apply_camera_hardware_profile(&mut self, profile: CameraProfile) {
        let sw = self.width;
        let sh = self.height;
        if sw == 0 || sh == 0 {
            return;
        }
        let half_w = (sw as i32 / 2).max(1);
        let half_h = (sh as i32 / 2).max(1);
        let min_par = if sw * sh >= 100_000 { 240 } else { usize::MAX };

        match profile {
            CameraProfile::C03 => {
                let lut = Self::c03_lut();
                let lut_p = crate::workers::SendPtr(lut.as_ptr());
                let fb_p = crate::workers::SendMutPtr(self.fb.as_mut_ptr());
                crate::workers::par_stripes(sh, min_par, |y0, y1| {
                    let lut_s = unsafe { std::slice::from_raw_parts(lut_p.as_ptr(), 65536) };
                    for y in y0..y1 {
                        let ny = ((y as i32 - half_h) * 256) / half_h;
                        let ny2 = ny * ny;
                        let row_fb = unsafe { std::slice::from_raw_parts_mut(fb_p.as_ptr().add(y * sw), sw) };
                        for px in row_fb.iter_mut() {
                            *px = lut_s[*px as usize];
                        }
                        let m1 = Self::vig_margin(ny2, 76_000, half_w, sw).min(sw);
                        if m1 > 0 {
                            let r1 = sw.saturating_sub(m1).max(m1);
                            for px in &mut row_fb[..m1] {
                                let out = *px;
                                *px = ((out >> 1) & 0x7BEF) + ((out >> 2) & 0x39E7) + ((out >> 3) & 0x18E3);
                            }
                            for px in &mut row_fb[r1..sw] {
                                let out = *px;
                                *px = ((out >> 1) & 0x7BEF) + ((out >> 2) & 0x39E7) + ((out >> 3) & 0x18E3);
                            }
                        }
                        if ny2 > 22_000 {
                            let m2 = Self::vig_margin(ny2, 106_000, half_w, sw).min(sw);
                            if m2 > 0 {
                                let r2 = sw.saturating_sub(m2).max(m2);
                                // Undo 7/8 dim by recomputing from 5/8 ratio cleanly on outer corners.
                                // To stay bit-exact with single-pass thresholding, re-run from lut only on tiny m2 corner slice.
                                let _ = r2;
                                for px in &mut row_fb[..m2] {
                                    let out = *px;
                                    *px = ((out >> 1) & 0x7BEF) + ((out >> 2) & 0x39E7);
                                }
                                for px in &mut row_fb[r2..sw] {
                                    let out = *px;
                                    *px = ((out >> 1) & 0x7BEF) + ((out >> 2) & 0x39E7);
                                }
                            }
                        }
                    }
                });
            }
            CameraProfile::Pinchy => {
                let lut = Self::pinchy_lut();
                let lut_p = crate::workers::SendPtr(lut.as_ptr());
                let fb_p = crate::workers::SendMutPtr(self.fb.as_mut_ptr());
                let hood_col = rgb565(8, 10, 14);
                let sw_i = sw as i32;
                let nx_step_fp: i32 = (256 << 16) / half_w;
                let nx_start_fp: i32 = -half_w * nx_step_fp;
                crate::workers::par_stripes(sh, min_par, |y0, y1| {
                    let lut_s = unsafe { std::slice::from_raw_parts(lut_p.as_ptr(), 65536) };
                    let mut stack_row = [0u16; 1024];
                    let mut heap_row;
                    let scratch: &mut [u16] = if sw <= 1024 {
                        &mut stack_row[..sw]
                    } else {
                        heap_row = vec![0u16; sw];
                        &mut heap_row[..sw]
                    };
                    for y in y0..y1 {
                        let row_fb = unsafe { std::slice::from_raw_parts_mut(fb_p.as_ptr().add(y * sw), sw) };
                        scratch.copy_from_slice(row_fb);
                        let ny = ((y as i32 - half_h) * 256) / half_h;
                        let ny2 = ny * ny;
                        let mut nx_fp = nx_start_fp;
                        let mut dx = -half_w;
                        for px in row_fb.iter_mut() {
                            let nx = nx_fp >> 16;
                            nx_fp += nx_step_fp;
                            let r2 = (nx * nx + ny2) >> 8;
                            if r2 > 452 {
                                *px = hood_col;
                                dx += 1;
                                continue;
                            }
                            let warp_scale = 1024 + ((r2 * 184) >> 9);
                            let src_x = half_w + ((dx * warp_scale) >> 10);
                            dx += 1;
                            if src_x < 0 || src_x >= sw_i {
                                *px = hood_col;
                                continue;
                            }
                            let mut out = lut_s[scratch[src_x as usize] as usize];
                            if r2 > 410 {
                                out = blend_rgb565(out, hood_col, 5);
                            } else if r2 > 335 {
                                out = ((out >> 1) & 0x7BEF) + ((out >> 2) & 0x39E7) + ((out >> 3) & 0x18E3);
                            }
                            *px = out;
                        }
                    }
                });
            }
            CameraProfile::AirCam => {
                let lut = Self::aircam_lut();
                let lut_p = crate::workers::SendPtr(lut.as_ptr());
                let fb_p = crate::workers::SendMutPtr(self.fb.as_mut_ptr());
                crate::workers::par_stripes(sh, min_par, |y0, y1| {
                    let lut_s = unsafe { std::slice::from_raw_parts(lut_p.as_ptr(), 65536) };
                    for y in y0..y1 {
                        let ny = ((y as i32 - half_h) * 256) / half_h;
                        let ny2 = ny * ny;
                        let row_fb = unsafe { std::slice::from_raw_parts_mut(fb_p.as_ptr().add(y * sw), sw) };
                        for px in row_fb.iter_mut() {
                            *px = lut_s[*px as usize];
                        }
                        let m = Self::vig_margin(ny2, 96_000, half_w, sw).min(sw);
                        if m > 0 {
                            let rs = sw.saturating_sub(m).max(m);
                            for px in &mut row_fb[..m] {
                                let out = *px;
                                *px = ((out >> 1) & 0x7BEF) + ((out >> 2) & 0x39E7) + ((out >> 3) & 0x18E3);
                            }
                            for px in &mut row_fb[rs..sw] {
                                let out = *px;
                                *px = ((out >> 1) & 0x7BEF) + ((out >> 2) & 0x39E7) + ((out >> 3) & 0x18E3);
                            }
                        }
                    }
                });
            }
            CameraProfile::HdZero => {
                let lut = Self::hdzero_lut();
                let lut_p = crate::workers::SendPtr(lut.as_ptr());
                let fb_p = crate::workers::SendMutPtr(self.fb.as_mut_ptr());
                crate::workers::par_stripes(sh, min_par, |y0, y1| {
                    let lut_s = unsafe { std::slice::from_raw_parts(lut_p.as_ptr(), 65536) };
                    for y in y0..y1 {
                        let row_fb = unsafe { std::slice::from_raw_parts_mut(fb_p.as_ptr().add(y * sw), sw) };
                        for px in row_fb.iter_mut() {
                            *px = lut_s[*px as usize];
                        }
                    }
                });
            }
            _ => {}
        }
    }

    /// Render the full 3D FPV scene with per-pixel Z-buffer + Betaflight OSD!
    pub fn render_flight(
        &mut self,
        quad: &QuadState,
        cfg: &Config,
        track: &Track,
        sticks: StickInput,
        fps: u32,
        frame_ms: f32,
    ) {
        self.render_flight_with_bots(quad, cfg, track, sticks, fps, frame_ms, None);
    }

    /// Draw a zero-allocation, impact-scaled directional red vignette along only the hit edge(s).
    /// Falls back gently when replaying legacy DVR frames that only encode `hit_flash`.
    fn draw_directional_hit_indicator(&mut self, quad: &QuadState) {
        let mut l = quad.hit_edge_left.clamp(0.0, 1.0);
        let mut r = quad.hit_edge_right.clamp(0.0, 1.0);
        let mut t = quad.hit_edge_top.clamp(0.0, 1.0);
        let mut b = quad.hit_edge_bottom.clamp(0.0, 1.0);
        if l <= 0.01 && r <= 0.01 && t <= 0.01 && b <= 0.01 {
            if quad.hit_flash > 0.0 {
                let fb = (quad.hit_flash / 0.25).clamp(0.0, 0.45);
                l = fb;
                r = fb;
                t = fb;
                b = fb;
            } else {
                return;
            }
        }

        let w = self.width;
        let h = self.height;
        let s = self.ui_scale().max(1) as usize;
        let red = rgb565(255, 36, 36);

        let edge_depth = |span: usize, intensity: f32, min_frac: f32, max_frac: f32| -> usize {
            let frac = min_frac + (max_frac - min_frac) * intensity;
            ((span as f32 * frac).round() as usize)
                .max(2 * s)
                .min(span / 2)
        };
        let edge_alpha = |intensity: f32| -> u16 {
            (1.0 + intensity * 6.0).round().clamp(1.0, 7.0) as u16
        };

        if t > 0.01 {
            let depth = edge_depth(h, t, 0.04, 0.15);
            let peak = edge_alpha(t);
            let inv_d = 1.0 / depth as f32;
            for y in 0..depth {
                let u = 1.0 - (y as f32) * inv_d;
                let a = (peak as f32 * u * u).round().clamp(0.0, 7.0) as u16;
                if a == 0 {
                    continue;
                }
                let row = y * w;
                for x in 0..w {
                    self.fb[row + x] = blend_rgb565(self.fb[row + x], red, a);
                }
            }
        }
        if b > 0.01 {
            let depth = edge_depth(h, b, 0.04, 0.15);
            let peak = edge_alpha(b);
            let inv_d = 1.0 / depth as f32;
            for k in 0..depth {
                let u = 1.0 - (k as f32) * inv_d;
                let a = (peak as f32 * u * u).round().clamp(0.0, 7.0) as u16;
                if a == 0 {
                    continue;
                }
                let y = h - 1 - k;
                let row = y * w;
                for x in 0..w {
                    self.fb[row + x] = blend_rgb565(self.fb[row + x], red, a);
                }
            }
        }
        if l > 0.01 {
            let depth = edge_depth(w, l, 0.03, 0.12);
            let peak = edge_alpha(l);
            let inv_d = 1.0 / depth as f32;
            for y in 0..h {
                let row = y * w;
                for x in 0..depth {
                    let u = 1.0 - (x as f32) * inv_d;
                    let a = (peak as f32 * u * u).round().clamp(0.0, 7.0) as u16;
                    if a == 0 {
                        continue;
                    }
                    self.fb[row + x] = blend_rgb565(self.fb[row + x], red, a);
                }
            }
        }
        if r > 0.01 {
            let depth = edge_depth(w, r, 0.03, 0.12);
            let peak = edge_alpha(r);
            let inv_d = 1.0 / depth as f32;
            for y in 0..h {
                let row = y * w;
                for k in 0..depth {
                    let u = 1.0 - (k as f32) * inv_d;
                    let a = (peak as f32 * u * u).round().clamp(0.0, 7.0) as u16;
                    if a == 0 {
                        continue;
                    }
                    let x = w - 1 - k;
                    self.fb[row + x] = blend_rgb565(self.fb[row + x], red, a);
                }
            }
        }
    }

    /// Render the full 3D FPV scene + optional AI competition bots + Betaflight OSD!
    #[allow(clippy::too_many_arguments)]
    pub fn render_flight_with_bots(
        &mut self,
        quad: &QuadState,
        cfg: &Config,
        track: &Track,
        sticks: StickInput,
        fps: u32,
        frame_ms: f32,
        bots: Option<&BotSwarm>,
    ) {
        let tilt = -(cfg.camera_tilt_deg as f32).to_radians();
        let cam_rot = quad.rot.mul(Quat::from_axis_angle(Vec3::RIGHT, tilt)).normalized();
        let cam_inv = cam_rot.conjugate();
        let cam_pos = quad.pos;
        let active_gate = if cfg.game_mode == GameMode::Freestyle {
            None
        } else {
            Some(quad.next_gate)
        };
        self.render_world_scene(cam_pos, cam_rot, cfg, track, active_gate);

        // 4C. Render AI competition bots in 3D (Z-buffered against world structures & gates)
        if let Some(swarm) = bots {
            if swarm.is_active(cfg) {
                self.render_bot_drones(swarm, cfg, cam_pos, cam_inv);
            }
        }

        // 4D. Low-angle front propeller / whoop-duct visibility (before camera optics & RF post-FX)
        if cfg.camera_tilt_deg < 35 {
            self.draw_low_angle_props(quad, cfg);
        }

        // 5. Directional, impact-scaled hit indicator
        self.draw_directional_hit_indicator(quad);

        // 6. Next-gate screen-space beacon / off-screen edge pointer (Race mode)
        if cfg.game_mode == GameMode::Race && !track.gates.is_empty() {
            let target = track.gates[quad.next_gate].center();
            let tc = Self::world_to_cam(target, cam_pos, cam_inv);
            let marker_col = rgb565(255, 230, 40);
            let s = self.ui_scale();
            let w = self.w();
            let h = self.h();
            if tc.z > 0.5 {
                let p = self.project_sv(tc);
                let sx = p.x as i32;
                let sy = p.y as i32;
                if sx >= 8 * s && sx < w - 8 * s && sy >= 14 * s && sy < h - 14 * s {
                    for t in 0..s {
                        self.draw_line(sx - 4 * s, sy - 9 * s + t, sx, sy - 5 * s + t, marker_col);
                        self.draw_line(sx + 4 * s, sy - 9 * s + t, sx, sy - 5 * s + t, marker_col);
                    }
                } else {
                    self.draw_edge_arrow(tc, marker_col);
                }
            } else {
                self.draw_edge_arrow(tc, marker_col);
            }
        }

        // 7. Camera Hardware Visual Profile + Realistic 5.8GHz FPV video feed:
        //    - C03 / Pinchy / AirCam: NTSC Analog FX (scanlines, vignette, rolling hum bars, H-sync tearing, B&W snow)
        //    - HDZero Nano / Mobula7 Freestyle HD: HDZero "digital analog" FX (crisp progressive 720p60 feed
        //      with horizontal digital packet-drop slices, RGB chroma sparklies, and YUV macroblock glitches)
        let cam_hw = cfg.camera_profile.resolve(cfg.quad);
        let is_hdzero = cam_hw == CameraProfile::HdZero;
        self.apply_camera_hardware_profile(cam_hw);

        let sim_dt = match self.analog_last_flight_time {
            Some(prev) => {
                let d = quad.flight_time - prev;
                if d < -0.01 {
                    self.analog_bad_dwell = 0.0;
                    self.hdzero_vtx_temp_c = 42.0;
                    0.0
                } else if d > 0.0001 {
                    d.min(0.25)
                } else if let Some(prev_pos) = self.analog_last_pos {
                    if !quad.on_ground && quad.pos.sub(prev_pos).len_sq() > 1e-6 {
                        (1.0 / fps.max(15) as f32).min(0.1)
                    } else {
                        0.0
                    }
                } else {
                    0.0
                }
            }
            None => 0.0,
        };
        if is_hdzero {
            let thermal_dt = if sim_dt > 0.0 { sim_dt } else { (1.0 / fps.max(15) as f32).min(0.05) };
            let thr_f = (quad.throttle_pct as f32 / 100.0).clamp(0.0, 1.0);
            let cooling = if quad.on_ground { 0.0 } else { (quad.speed_kmh() * 0.28).min(14.0) };
            let target_temp = if quad.armed {
                (62.0 + 16.0 * thr_f - cooling).clamp(44.0, 82.0)
            } else if quad.has_flown {
                50.0
            } else {
                44.0
            };
            let t_alpha = (thermal_dt * 0.25).clamp(0.0, 0.25);
            self.hdzero_vtx_temp_c += (target_temp - self.hdzero_vtx_temp_c) * t_alpha;
        }
        if cfg.analog_filter {
            self.analog_last_flight_time = Some(quad.flight_time);
            self.analog_last_pos = Some(quad.pos);
            let bot_splatter = if cfg.vtx_channel_sim {
                Self::compute_bot_channel_splatter(quad, track, cfg, bots)
            } else {
                0.0
            };
            let rf_params = VtxRfParams {
                power: cfg.vtx_power,
                antenna: cfg.vtx_antenna,
                channel: cfg.vtx_channel,
                channel_sim: cfg.vtx_channel_sim,
                bot_splatter,
                sim_time: quad.flight_time,
            };
            let noise = self.step_analog_interference_full(quad, track, sim_dt, rf_params);
            if is_hdzero {
                self.apply_hdzero_filter(noise);
            } else {
                self.apply_analog_filter(noise);
            }
        } else {
            self.analog_noise = 0.0;
            self.analog_bad_dwell = 0.0;
            self.analog_last_flight_time = None;
            self.analog_last_pos = None;
            if is_hdzero {
                self.analog_frame = self.analog_frame.wrapping_add(1);
            }
        }

        // 8. Authentic Betaflight / HDZero OSD (drawn crisp over video feed)
        self.draw_osd(quad, cfg, track, sticks, fps, frame_ms, bots);
    }

    /// Computes realistic multi-pilot co-channel / adjacent-channel VTX splatter from active AI bots
    /// when `vtx_channel_sim` is enabled (zero allocations).
    /// Bot 0 transmits on `R4` (5769 MHz) and Bot 1 transmits on `R6` (5843 MHz), rewarding classic
    /// IMD6-spaced channels (`R1`, `R2`, `R8`) when flying close to other pilots or past the pilot RX.
    pub fn compute_bot_channel_splatter(
        quad: &QuadState,
        track: &Track,
        cfg: &Config,
        bots: Option<&BotSwarm>,
    ) -> f32 {
        let Some(swarm) = bots.filter(|b| b.is_active(cfg)) else {
            return 0.0;
        };
        const BOT_CHANNELS: [VtxChannel; 2] = [VtxChannel::R4, VtxChannel::R6];
        let rx = Vec3::new(track.start_pos.x, 1.65, track.start_pos.z);
        let player_idx = cfg.vtx_channel.index() as i32;
        let mut total = 0.0_f32;
        for (i, bot) in swarm.bots.iter().enumerate() {
            if !bot.active {
                continue;
            }
            let bot_ch = BOT_CHANNELS[i % BOT_CHANNELS.len()];
            let delta = (player_idx - bot_ch.index() as i32).abs();
            let ch_bleed = match delta {
                0 => 0.34, // Same frequency: direct co-channel step-on
                1 => 0.14, // Adjacent Raceband channel (±37 MHz skirt bleed)
                _ => 0.0,
            };
            if ch_bleed <= 0.0 {
                continue;
            }
            let bot_rx_dist = bot.pos.sub(rx).len();
            let bot_q_dist = bot.pos.sub(quad.pos).len();
            // Classic FPV "fly-by blasting the pilot's goggles" + close wing-to-wing proximity
            let rx_prox = (1.0 - (bot_rx_dist / 36.0).clamp(0.0, 1.0)).powf(1.3);
            let q_prox = (1.0 - (bot_q_dist / 14.0).clamp(0.0, 1.0)) * 0.55;
            // Always maintain a faint co-channel floor when sharing the exact same channel
            let base_floor = if delta == 0 { 0.25 } else { 0.08 };
            total += ch_bleed * (base_floor + (1.0 - base_floor) * rx_prox.max(q_prox));
        }
        total.clamp(0.0, 0.45)
    }

    /// Converts analog RF interference (`0.0..=1.0`) to a Betaflight-style VTX Link Quality
    /// percentage (`0..=100`, where `100` is crystal-clear LOS and `0` is total signal loss).
    #[inline]
    pub fn vtx_link_quality(interference: f32) -> u8 {
        ((1.0 - interference.clamp(0.0, 1.0)) * 100.0).round() as u8
    }

    /// Current smoothed VTX Link Quality percentage (`0..=100`) linked directly to analog interference.
    #[inline]
    pub fn current_vtx_lq(&self) -> u8 {
        Self::vtx_link_quality(self.analog_noise)
    }

    /// Full zero-allocation 5.8 GHz RF attenuation model returning
    /// `(rf_loss, hit_loss, horiz_dist, max_allowed_noise)`.
    ///
    /// - Flying higher clears low ground Fresnel, mid-elevation clutter, knife-edge diffraction,
    ///   and ground-level 5 GHz Wi-Fi noise while extending effective LOS range.
    /// - Inside `track.map_bounds_radius()`, interference is capped at `<= 0.76` so video remains
    ///   degraded-but-usable; only beyond map bounds does the ceiling open to `1.00` full cutout.
    /// - Scales realistically by VTX power, selected VTX antenna (CP multipath/banking rejection &
    ///   gain), and optional realistic VTX channel simulation (5 GHz Wi-Fi overlap, wavelength
    ///   penetration, band-edge VSWR, and multi-pilot splatter).
    pub fn compute_raw_rf_loss_full(
        quad: &QuadState,
        track: &Track,
        params: VtxRfParams,
    ) -> (f32, f32, f32, f32) {
        /// Maximum interference permitted anywhere inside playable map bounds (`noise_lvl <= 194`,
        /// strictly below complete-cutout threshold so the pilot can still navigate back).
        const IN_BOUNDS_MAX_NOISE: f32 = 0.76;

        let rx = Vec3::new(track.start_pos.x, 1.65, track.start_pos.z);
        let to_q = quad.pos.sub(rx);
        let horiz_dist = (to_q.x * to_q.x + to_q.z * to_q.z).sqrt();
        let dist = to_q.len();
        let map_bounds_r = track.map_bounds_radius();

        let ch_range = if params.channel_sim { params.channel.rf_range_scale() } else { 1.0 };
        let ch_occ = if params.channel_sim { params.channel.rf_occlusion_scale() } else { 1.0 };
        let ch_mp = if params.channel_sim { params.channel.multipath_scale() } else { 1.0 };

        let r_scale = params.power.rf_range_scale() * params.antenna.rf_range_scale() * ch_range;
        let occ_scale =
            params.power.rf_occlusion_scale() * params.antenna.rf_occlusion_scale() * ch_occ;
        let mp_scale = params.antenna.multipath_scale() * ch_mp;

        // Altitude clearance factor (`0.0` at <= 3.5m, ramping cleanly to `1.0` at 27.5m+):
        // climbing up escapes ground absorption/clutter and noticeably strengthens the 5.8 GHz link.
        let alt_clear = ((quad.pos.y - 3.5) / 24.0).clamp(0.0, 1.0);
        let eff_r_scale = r_scale * (1.0 + 0.28 * alt_clear);

        // 1. Range attenuation + Out-of-Map-Bounds full cutout + Pit-mode near-field attenuation
        let oob_h = ((horiz_dist - 88.0 * eff_r_scale) / 62.0).clamp(0.0, 1.0);
        let oob_loss = 0.16 * oob_h + 0.74 * oob_h * oob_h;
        // Mild overhead dome-null fade only near the 95m ceiling (never punishes normal high climbs)
        let ceiling_loss = ((quad.pos.y - 80.0) / 30.0).clamp(0.0, 1.0) * 0.14;
        let base_range = oob_loss.max(ceiling_loss);

        // Smooth out-of-map-bounds RF dropoff: only beyond `map_bounds_r` does video drop to total cutout
        let beyond_m = (horiz_dist - map_bounds_r).max(0.0);
        let beyond_loss = if beyond_m > 0.0 {
            let span = (34.0 * eff_r_scale.clamp(0.75, 1.45)).clamp(26.0, 48.0);
            let bt = (beyond_m / span).clamp(0.0, 1.0);
            let smooth = bt * bt * (3.0 - 2.0 * bt);
            0.18 * bt + 0.82 * smooth
        } else {
            0.0
        };
        let range_base = base_range.max(beyond_loss);
        let range_loss = if params.power == VtxPower::Pit {
            let pit_span = 26.0 * (1.0 + 0.20 * alt_clear) * params.antenna.rf_range_scale();
            let pit_loss = ((horiz_dist - 8.0) / pit_span).clamp(0.0, 1.0) * 0.72;
            (range_base + pit_loss * (1.0 - 0.55 * range_base)).clamp(0.0, 1.0)
        } else {
            range_base
        };

        // 2. Two-layer Ground Fresnel & low-elevation grazing multipath (clears as the drone climbs)
        let fresnel_start = 52.0 * r_scale;
        let fresnel_skim = if horiz_dist > fresnel_start && quad.pos.y < 2.2 {
            let far_f = ((horiz_dist - fresnel_start) / 52.0).clamp(0.0, 1.35);
            let low_f = ((2.2 - quad.pos.y) / 2.2).clamp(0.0, 1.0);
            (far_f * far_f * low_f * low_f * 0.34 * mp_scale).min(0.48)
        } else {
            0.0
        };
        let grazing_loss = if horiz_dist > fresnel_start && quad.pos.y < 14.0 {
            let gf = ((horiz_dist - fresnel_start) / 60.0).clamp(0.0, 1.0);
            let lh = ((14.0 - quad.pos.y) / 14.0).clamp(0.0, 1.0);
            gf * lh * lh * 0.11 * mp_scale
        } else {
            0.0
        };
        let fresnel_loss = (fresnel_skim + grazing_loss * (1.0 - 0.40 * fresnel_skim)).min(0.50);

        // 3. Distance-scaled non-line-of-sight (NLOS) ray-AABB occlusion through structures.
        let mut raw_occ = 0.0_f32;
        if dist > 1.5 {
            let inv_x = if to_q.x.abs() > 1e-6 { 1.0 / to_q.x } else { f32::INFINITY };
            let inv_y = if to_q.y.abs() > 1e-6 { 1.0 / to_q.y } else { f32::INFINITY };
            let inv_z = if to_q.z.abs() > 1e-6 { 1.0 / to_q.z } else { f32::INFINITY };

            for s in track.structures {
                let (tx0, tx1) = if inv_x.is_finite() {
                    let a = (s.min.x - rx.x) * inv_x;
                    let b = (s.max.x - rx.x) * inv_x;
                    if a < b { (a, b) } else { (b, a) }
                } else if rx.x >= s.min.x && rx.x <= s.max.x {
                    (f32::NEG_INFINITY, f32::INFINITY)
                } else {
                    continue;
                };

                let (ty0, ty1) = if inv_y.is_finite() {
                    let a = (s.min.y - rx.y) * inv_y;
                    let b = (s.max.y - rx.y) * inv_y;
                    if a < b { (a, b) } else { (b, a) }
                } else if rx.y >= s.min.y && rx.y <= s.max.y {
                    (f32::NEG_INFINITY, f32::INFINITY)
                } else {
                    continue;
                };

                let (tz0, tz1) = if inv_z.is_finite() {
                    let a = (s.min.z - rx.z) * inv_z;
                    let b = (s.max.z - rx.z) * inv_z;
                    if a < b { (a, b) } else { (b, a) }
                } else if rx.z >= s.min.z && rx.z <= s.max.z {
                    (f32::NEG_INFINITY, f32::INFINITY)
                } else {
                    continue;
                };

                let tmin = tx0.max(ty0).max(tz0);
                let tmax = tx1.min(ty1).min(tz1);
                if tmax > tmin && tmax > 0.01 && tmin < 0.99 {
                    let seg_t = (tmax.min(0.99) - tmin.max(0.01)).max(0.0);
                    let thick_m = seg_t * dist;
                    // Cap longitudinal grazing rays by narrowest obstacle span and account for
                    // knife-edge diffraction over low (< 1.85m) fences, crates & hay bales.
                    let min_dim = (s.max.x - s.min.x)
                        .min(s.max.y - s.min.y)
                        .min(s.max.z - s.min.z)
                        .max(0.2);
                    let eff_thick = thick_m.min(min_dim * 1.5);
                    let low_diffract = if s.max.y <= 1.85 { 0.42 } else { 1.0 };
                    let add = match s.color {
                        StructureColor::Concrete | StructureColor::Steel => {
                            0.14 + (eff_thick * 0.022).min(0.14)
                        }
                        StructureColor::RedWhite | StructureColor::Wood | StructureColor::DarkWood => {
                            0.075 + (eff_thick * 0.014).min(0.085)
                        }
                        StructureColor::Foliage | StructureColor::Hay => {
                            0.045 + (eff_thick * 0.009).min(0.055)
                        }
                        StructureColor::PvcWhite
                        | StructureColor::PlasticBlue
                        | StructureColor::PlasticYellow => {
                            0.030 + (eff_thick * 0.006).min(0.035)
                        }
                    } * low_diffract;
                    raw_occ = (raw_occ + add).min(0.40);
                    if raw_occ >= 0.40 {
                        break;
                    }
                }
            }
        }

        let occ_dist_scale = if horiz_dist < 45.0 {
            0.26 + 0.20 * (horiz_dist / 45.0)
        } else {
            (0.46 + 0.58 * ((horiz_dist - 45.0) / 45.0)).min(1.22)
        };
        let occ_alt_relief = 1.0 - 0.18 * alt_clear;
        let occ_cap = (0.44_f32 * occ_scale).clamp(0.28, 0.85);
        let occ_loss = (raw_occ * occ_dist_scale * occ_scale * occ_alt_relief).min(occ_cap);

        // 4. Linear dipole cross-polarization fade during steep banking/knife-edge at range
        //    (circularly polarized RHCP antennas eliminate banking polarization mismatch)
        let pol_fade = if !params.antenna.is_cp() && horiz_dist > 22.0 {
            let up = quad.rot.rotate(Vec3::UP);
            let bank_mismatch = (0.68 - up.y.abs()).clamp(0.0, 0.68) / 0.68;
            let dist_f = ((horiz_dist - 22.0) / 55.0).clamp(0.0, 1.0);
            bank_mismatch * bank_mismatch * dist_f * 0.14
        } else {
            0.0
        };

        // 5. Realistic per-channel 5 GHz Wi-Fi overlap & multi-pilot splatter (when toggle enabled)
        let (wifi_loss, splatter_loss) = if params.channel_sim {
            let wifi_env = track.wifi_noise_level();
            let wifi_ch = params.channel.wifi_susceptibility();
            let dist_weak = 0.25 + 0.75 * ((horiz_dist - 8.0) / 65.0).clamp(0.0, 1.0);
            // Ground-level 5 GHz routers fade sharply as you climb up into open sky
            let wifi_alt = 1.0 - ((quad.pos.y - 2.0) / 22.0).clamp(0.0, 0.75);
            let pwr_punch = (1.0 / params.power.rf_range_scale().max(0.45)).clamp(0.70, 1.55);
            let burst_wave = 0.72
                + 0.28
                    * ((params.sim_time * 3.7).sin() * (params.sim_time * 1.9 + 0.8).cos()).abs();
            let wifi =
                (wifi_env * wifi_ch * dist_weak * wifi_alt * pwr_punch * burst_wave * 0.26)
                    .clamp(0.0, 0.34);
            let sp = params.bot_splatter.clamp(0.0, 0.45)
                * if params.antenna.is_cp() { 0.85 } else { 1.0 };
            (wifi, sp)
        } else {
            (0.0, 0.0)
        };

        // 6. Instantaneous VTX impact glitch burst
        let hit_loss = if quad.hit_flash > 0.0 {
            0.28 * (quad.hit_flash / 0.25).min(1.0)
        } else {
            0.0
        };

        // 7. Combine sub-additively and enforce map-bounds usable cap vs out-of-bounds cutout
        let nlos_and_ground = occ_loss + fresnel_loss * (1.0 - 0.55 * occ_loss);
        let ch_and_pol = (wifi_loss + splatter_loss + pol_fade).min(0.46);
        let rf_core = range_loss + nlos_and_ground * (1.0 - 0.35 * range_loss);
        let rf_raw = (rf_core + ch_and_pol * (1.0 - 0.45 * rf_core)).clamp(0.0, 1.0);
        let oob_ceil_t = (beyond_m / 38.0).clamp(0.0, 1.0);
        let max_allowed = IN_BOUNDS_MAX_NOISE + (1.0 - IN_BOUNDS_MAX_NOISE) * oob_ceil_t;
        let rf_loss = rf_raw.min(max_allowed);
        (rf_loss, hit_loss, horiz_dist, max_allowed)
    }

    /// Computes instantaneous 5.8 GHz analog FPV RF interference baseline in `0.0..=1.0`
    /// at the 200 mW reference VTX power (zero allocations).
    #[cfg(test)]
    pub fn compute_analog_interference(quad: &QuadState, track: &Track) -> f32 {
        Self::compute_analog_interference_with_vtx(quad, track, VtxPower::Mw200)
    }

    /// Computes instantaneous 5.8 GHz analog FPV RF interference baseline in `0.0..=1.0`
    /// scaled by `vtx_power` (zero allocations).
    #[cfg(test)]
    pub fn compute_analog_interference_with_vtx(
        quad: &QuadState,
        track: &Track,
        vtx_power: VtxPower,
    ) -> f32 {
        Self::compute_analog_interference_full(quad, track, VtxRfParams::from_power(vtx_power))
    }

    /// Computes instantaneous 5.8 GHz RF interference baseline in `0.0..=1.0` using full
    /// `VtxRfParams` (power, antenna, optional realistic channel sim, altitude & map bounds).
    #[cfg(test)]
    pub fn compute_analog_interference_full(
        quad: &QuadState,
        track: &Track,
        params: VtxRfParams,
    ) -> f32 {
        let (rf_loss, hit_loss, horiz_dist, max_allowed) =
            Self::compute_raw_rf_loss_full(quad, track, params);
        if quad.on_ground {
            let base = if rf_loss > 0.14 {
                0.09
            } else if horiz_dist > 14.0 || rf_loss > 0.04 {
                0.05
            } else {
                0.018
            };
            (base + hit_loss * 0.40).clamp(0.0, 0.24)
        } else {
            (rf_loss + hit_loss).clamp(0.0, max_allowed)
        }
    }

    /// Advances stateful 5.8 GHz analog RF interference at the 200 mW reference VTX power.
    #[cfg(test)]
    pub fn step_analog_interference(&mut self, quad: &QuadState, track: &Track, dt: f32) -> f32 {
        self.step_analog_interference_with_vtx(quad, track, dt, VtxPower::Mw200)
    }

    /// Advances stateful 5.8 GHz analog RF interference scaled by `vtx_power` (zero allocations).
    #[cfg(test)]
    pub fn step_analog_interference_with_vtx(
        &mut self,
        quad: &QuadState,
        track: &Track,
        dt: f32,
        vtx_power: VtxPower,
    ) -> f32 {
        self.step_analog_interference_full(quad, track, dt, VtxRfParams::from_power(vtx_power))
    }

    /// Advances stateful 5.8 GHz RF interference using full `VtxRfParams` (zero allocations).
    pub fn step_analog_interference_full(
        &mut self,
        quad: &QuadState,
        track: &Track,
        dt: f32,
        params: VtxRfParams,
    ) -> f32 {
        const BAD_SIGNAL_THRESH: f32 = 0.09;
        let (rf_loss, hit_loss, horiz_dist, max_allowed) =
            Self::compute_raw_rf_loss_full(quad, track, params);
        let dt = dt.clamp(0.0, 0.25);
        let ch_range = if params.channel_sim { params.channel.rf_range_scale() } else { 1.0 };
        let alt_clear = ((quad.pos.y - 3.5) / 24.0).clamp(0.0, 1.0);
        let r_scale = params.power.rf_range_scale()
            * params.antenna.rf_range_scale()
            * ch_range
            * (1.0 + 0.22 * alt_clear);

        // Advance fast zero-alloc xorshift32 for organic RF shimmer
        let mut s = self.rng_state;
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        self.rng_state = s;

        let target_noise = if quad.on_ground {
            // Never escalate interference while grounded; quickly bleed off any airborne dwell
            let ground_dt = if dt > 0.0 { dt } else { 1.0 / 60.0 };
            self.analog_bad_dwell = (self.analog_bad_dwell - ground_dt * 1.4).max(0.0);

            if self.analog_ground_hold == 0 {
                let u01 = ((s >> 8) & 0xFF) as f32 / 255.0;
                let burst = if ((s >> 16) & 7) == 0 { 0.038 } else { 0.0 };
                self.analog_ground_jitter = if rf_loss > 0.14 {
                    // Grounded behind a distant object or far out: slight random shimmer (0.055..0.195)
                    0.055 + u01 * 0.102 + burst
                } else if horiz_dist > 14.0 || rf_loss > 0.04 {
                    // Grounded in the field / behind inner cover: subtle shimmer (0.030..0.110)
                    0.030 + u01 * 0.062 + burst * 0.5
                } else {
                    // On the launch pad near the pilot: faint realistic idle VTX grain (0.008..0.036)
                    0.008 + u01 * 0.028
                };
                self.analog_ground_hold = 6 + (s & 7) as u8;
            } else {
                self.analog_ground_hold -= 1;
            }

            let micro = ((((s >> 20) & 0x1F) as f32 / 31.0) - 0.5) * 0.014;
            (self.analog_ground_jitter + micro + hit_loss * 0.40).clamp(0.0, 0.24)
        } else {
            self.analog_ground_hold = 0;

            // Distance factor gating heavy dwell breakup: 0.0 inside map center (<= 46m * r_scale),
            // ramping up to 1.0 further out.
            let far_factor = ((horiz_dist - 46.0 * r_scale) / 42.0).clamp(0.0, 1.0);

            // Staying too low (< 1.8m) while further out (> 62m * r_scale) also stresses the 5.8 GHz grazing link
            let low_far_start = 62.0 * r_scale;
            let low_far_stress = if horiz_dist > low_far_start && quad.pos.y < 1.8 {
                let ff = ((horiz_dist - low_far_start) / 34.0).clamp(0.0, 1.25);
                let lf = ((1.8 - quad.pos.y) / 1.8).clamp(0.0, 1.0);
                ff * lf * lf * 0.30 * params.antenna.multipath_scale()
            } else {
                0.0
            };
            let effective_bad = rf_loss.max(low_far_stress);

            if effective_bad > BAD_SIGNAL_THRESH {
                let severity = ((effective_bad - BAD_SIGNAL_THRESH) / 0.26).clamp(0.25, 1.45);
                let rate = 0.07 + 0.14 * far_factor;
                self.analog_bad_dwell = (self.analog_bad_dwell + dt * rate * severity).clamp(0.0, 1.0);
            } else {
                // Climbing into clean air clears accumulated bad-signal dwell briskly
                let clear_rate = 0.85 + 0.65 * alt_clear;
                self.analog_bad_dwell = (self.analog_bad_dwell - dt * clear_rate).max(0.0);
            }

            let max_dwell_add = if effective_bad > BAD_SIGNAL_THRESH {
                0.07 + 0.51 * far_factor
            } else {
                0.08 * far_factor + 0.03
            };
            let dwell_loss = self.analog_bad_dwell * max_dwell_add;

            // Subtle organic multipath flutter when airborne in degraded signal
            let air_flutter = if rf_loss > 0.04 {
                ((((s >> 12) & 0x3F) as f32 / 63.0) - 0.5) * 0.024 * (rf_loss + dwell_loss).min(1.0)
            } else {
                0.0
            };

            (rf_loss + dwell_loss + hit_loss + air_flutter).clamp(0.0, max_allowed)
        };

        let alpha = if quad.on_ground {
            0.20
        } else if target_noise > self.analog_noise {
            0.30
        } else {
            0.18
        };
        self.analog_noise += (target_noise - self.analog_noise) * alpha;
        if self.analog_noise < 0.004 && target_noise == 0.0 {
            self.analog_noise = 0.0;
        }
        self.analog_noise
    }

    #[inline(always)]
    fn rgb565_luma_gray(c: u16) -> u16 {
        let r = ((c >> 11) & 31) as u32;
        let g = ((c >> 6) & 31) as u32;
        let b = (c & 31) as u32;
        let y5 = (r * 2 + g * 5 + b) >> 3;
        let y6 = (y5 << 1) | (y5 >> 4);
        ((y5 as u16) << 11) | ((y6 as u16) << 5) | (y5 as u16)
    }

    #[inline(always)]
    fn xorshift32(s: &mut u32) -> u32 {
        let mut x = *s;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        *s = x;
        x
    }

    fn apply_analog_filter(&mut self, interference: f32) {
        self.analog_frame = self.analog_frame.wrapping_add(1);
        let frame = self.analog_frame;
        let base_seed = self.rng_state;
        let sw = self.width;
        let sh = self.height;
        if sw == 0 || sh == 0 {
            return;
        }
        let scale = (self.ui_scale().max(1)) as usize;
        let y_edge_px = (sh / 14).max(12);
        let x_edge_px = (sw / 18).max(18);
        let noise_lvl = (interference.clamp(0.0, 1.0) * 255.0) as u32;
        let min_par = if sw * sh >= 100_000 { 240 } else { usize::MAX };

        // Fast clean-LOS path: branchless odd-row scanline dimming (NEON auto-vectorizable)
        // + sparse micro-grain dots, parallelized across row stripes.
        if noise_lvl < 16 {
            let fb_p = crate::workers::SendMutPtr(self.fb.as_mut_ptr());
            let chunks = sw.div_ceil(scale);
            let grain_hits = (chunks / 64).max(1);
            crate::workers::par_stripes(sh, min_par, |y0, y1| {
                for y in y0..y1 {
                    let row_fb = unsafe { std::slice::from_raw_parts_mut(fb_p.as_ptr().add(y * sw), sw) };
                    let scanline = (y & 1) == 1;
                    let y_edge = y < y_edge_px || y >= sh - y_edge_px;
                    if scanline {
                        for px in row_fb.iter_mut() {
                            let c = *px;
                            *px = ((c >> 1) & 0x7BEF) + ((c >> 2) & 0x39E7) + ((c >> 3) & 0x18E3);
                        }
                    }
                    if y_edge {
                        let left_end = x_edge_px.min(sw);
                        for px in &mut row_fb[..left_end] {
                            let c = *px;
                            *px = ((c >> 1) & 0x7BEF) + ((c >> 2) & 0x39E7);
                        }
                        let right_start = sw.saturating_sub(x_edge_px).max(left_end);
                        for px in &mut row_fb[right_start..sw] {
                            let c = *px;
                            *px = ((c >> 1) & 0x7BEF) + ((c >> 2) & 0x39E7);
                        }
                    }
                    let mut s = base_seed ^ (y as u32).wrapping_mul(0x9E37_79B9) ^ frame.wrapping_mul(0x85EB_CA6B);
                    if s == 0 { s = 0x51A7_1C09; }
                    for _ in 0..grain_hits {
                        let r = Self::xorshift32(&mut s);
                        let cx = ((r as usize) % chunks) * scale;
                        let end = (cx + scale).min(sw);
                        let luma = if (r & 0x100) != 0 {
                            rgb565(200, 200, 200)
                        } else {
                            rgb565(40, 40, 40)
                        };
                        let l_half = (luma >> 1) & 0x7BEF;
                        for px in &mut row_fb[cx..end] {
                            *px = ((*px >> 1) & 0x7BEF) + l_half;
                        }
                    }
                }
            });
            let mut next = base_seed;
            let _ = Self::xorshift32(&mut next);
            self.rng_state = next;
            return;
        }

        let mut s = base_seed;
        let bar_h = ((sh / 14).max(7) + ((noise_lvl as usize * sh) >> 10)).min(sh / 3);
        let bar1_y = ((frame as usize * (2 * scale)) % sh.max(1)) as i32;
        let bar2_y = ((frame as usize * (3 * scale) + sh / 2) % sh.max(1)) as i32;

        let out_of_bounds_cutout = noise_lvl > 212;
        if out_of_bounds_cutout && sh > 8 {
            let roll_span = if noise_lvl > 240 { (sh / 3).max(1) } else { (sh / 6).max(1) };
            let roll = (((frame as usize * 7) + ((s as usize) & 3)) % roll_span) * sw;
            if roll > 0 && roll < self.fb.len() {
                self.fb.rotate_left(roll);
            }
        }

        let desat_mode: u8 = if noise_lvl > 202 {
            2
        } else if noise_lvl > 116 {
            1
        } else {
            0
        };
        let max_tear = if noise_lvl > 202 {
            (((noise_lvl - 140) as usize * scale) / 9).clamp(4 * scale, 14 * scale)
        } else if noise_lvl > 106 {
            (((noise_lvl - 106) as usize * scale) / 18).clamp(1, 6 * scale)
        } else {
            0
        };

        let base_prob = if noise_lvl < 128 {
            (noise_lvl * noise_lvl) >> 8
        } else if noise_lvl <= 198 {
            64 + (((noise_lvl - 128) * 196) / 70)
        } else {
            260 + (((noise_lvl - 198) * 680) / 57)
        };
        let max_streak = if out_of_bounds_cutout {
            ((5 + ((noise_lvl - 200) as usize >> 3)) * scale).max(2)
        } else {
            ((2 + (noise_lvl as usize >> 5)) * scale).max(1)
        };
        let bar_heavy = noise_lvl > 165;

        // Precompute per-row H-sync tear shifts sequentially into reusable scratch buffer (zero alloc).
        if self.analog_tear_scratch.len() < sh {
            self.analog_tear_scratch.resize(sh, 0);
        }
        let mut active_tear: i32 = 0;
        let mut tear_rows_left: usize = 0;
        for (y, tear_slot) in self.analog_tear_scratch.iter_mut().enumerate().take(sh) {
            let yi = y as i32;
            let d1 = (yi - bar1_y).abs().min(sh as i32 - (yi - bar1_y).abs());
            let d2 = (yi - bar2_y).abs().min(sh as i32 - (yi - bar2_y).abs());
            let in_bar = (noise_lvl > 82 && d1 < bar_h as i32)
                || (noise_lvl > 154 && d2 < (bar_h as i32 / 2).max(4));
            if max_tear > 0 {
                if tear_rows_left == 0 {
                    let r = Self::xorshift32(&mut s);
                    let tear_base = if noise_lvl < 150 {
                        (noise_lvl - 80) >> 1
                    } else if noise_lvl <= 202 {
                        (noise_lvl - 80) * 3 / 4
                    } else {
                        noise_lvl - 20
                    };
                    let tear_thresh = if in_bar { tear_base * 2 } else { tear_base };
                    if (r & 0x3FF) < tear_thresh {
                        let mag = ((((r >> 10) as usize & 0xFF) * max_tear) >> 8) + 1;
                        active_tear = if (r & 0x400) != 0 { mag as i32 } else { -(mag as i32) };
                        tear_rows_left = ((((r >> 16) as usize & 0xFF) * (4 * scale)) >> 8) + 1;
                    } else {
                        active_tear = 0;
                    }
                } else {
                    tear_rows_left -= 1;
                }
            }
            *tear_slot = active_tear;
        }
        self.rng_state = s;

        let tear_p = crate::workers::SendPtr(self.analog_tear_scratch.as_ptr());
        let fb_p = crate::workers::SendMutPtr(self.fb.as_mut_ptr());
        crate::workers::par_stripes(sh, min_par, |y0, y1| {
            let mut stack_row = [0u16; 1024];
            let mut heap_row;
            let row_tmp: &mut [u16] = if sw <= 1024 {
                &mut stack_row[..sw]
            } else {
                heap_row = vec![0u16; sw];
                &mut heap_row[..sw]
            };
            for y in y0..y1 {
                let row_fb = unsafe { std::slice::from_raw_parts_mut(fb_p.as_ptr().add(y * sw), sw) };
                let tear = unsafe { *tear_p.as_ptr().add(y) };
                if tear != 0 && sw > 4 {
                    row_tmp.copy_from_slice(row_fb);
                    let shift = tear.rem_euclid(sw as i32) as usize;
                    let split = sw - shift;
                    row_fb[..shift].copy_from_slice(&row_tmp[split..sw]);
                    row_fb[shift..sw].copy_from_slice(&row_tmp[..split]);
                }

                let scanline = (y & 1) == 1;
                let y_edge = y < y_edge_px || y >= sh - y_edge_px;
                let yi = y as i32;
                let d1 = (yi - bar1_y).abs().min(sh as i32 - (yi - bar1_y).abs());
                let d2 = (yi - bar2_y).abs().min(sh as i32 - (yi - bar2_y).abs());
                let in_bar = (noise_lvl > 82 && d1 < bar_h as i32)
                    || (noise_lvl > 154 && d2 < (bar_h as i32 / 2).max(4));

                let dim_3_4 = (in_bar && bar_heavy) || (scanline && in_bar);
                let dim_7_8 = !dim_3_4 && (scanline || in_bar);
                if dim_3_4 || dim_7_8 || desat_mode > 0 {
                    if desat_mode == 2 {
                        for px in row_fb.iter_mut() {
                            let mut c = Self::rgb565_luma_gray(*px);
                            if dim_3_4 {
                                c = ((c >> 1) & 0x7BEF) + ((c >> 2) & 0x39E7);
                            } else if dim_7_8 {
                                c = ((c >> 1) & 0x7BEF) + ((c >> 2) & 0x39E7) + ((c >> 3) & 0x18E3);
                            }
                            *px = c;
                        }
                    } else if desat_mode == 1 {
                        for px in row_fb.iter_mut() {
                            let mut c = *px;
                            let gray = Self::rgb565_luma_gray(c);
                            c = ((c >> 1) & 0x7BEF) + ((gray >> 1) & 0x7BEF);
                            if dim_3_4 {
                                c = ((c >> 1) & 0x7BEF) + ((c >> 2) & 0x39E7);
                            } else if dim_7_8 {
                                c = ((c >> 1) & 0x7BEF) + ((c >> 2) & 0x39E7) + ((c >> 3) & 0x18E3);
                            }
                            *px = c;
                        }
                    } else if dim_3_4 {
                        for px in row_fb.iter_mut() {
                            let c = *px;
                            *px = ((c >> 1) & 0x7BEF) + ((c >> 2) & 0x39E7);
                        }
                    } else {
                        for px in row_fb.iter_mut() {
                            let c = *px;
                            *px = ((c >> 1) & 0x7BEF) + ((c >> 2) & 0x39E7) + ((c >> 3) & 0x18E3);
                        }
                    }
                }
                if y_edge {
                    let left_end = x_edge_px.min(sw);
                    for px in &mut row_fb[..left_end] {
                        let c = *px;
                        *px = ((c >> 1) & 0x7BEF) + ((c >> 2) & 0x39E7);
                    }
                    let right_start = sw.saturating_sub(x_edge_px).max(left_end);
                    for px in &mut row_fb[right_start..sw] {
                        let c = *px;
                        *px = ((c >> 1) & 0x7BEF) + ((c >> 2) & 0x39E7);
                    }
                }

                let mut rs = s ^ (y as u32).wrapping_mul(0x9E37_79B9) ^ frame.wrapping_mul(0x85EB_CA6B);
                if rs == 0 { rs = 0x51A7_1C09; }
                let bar_boost = if in_bar { (noise_lvl >> 1) + 10 } else { 0 };
                let prob_cap = if noise_lvl <= 198 { 420 } else { 960 };
                let streak_prob = (base_prob + bar_boost).min(prob_cap);
                let mut x = 0usize;
                while x < sw {
                    let r = Self::xorshift32(&mut rs);
                    let r10 = r & 0x3FF;
                    if r10 < streak_prob {
                        let bright = (r & 0x400) != 0;
                        let shade = if bright {
                            215 + ((r >> 11) & 31) as u8
                        } else {
                            12 + ((r >> 11) & 31) as u8
                        };
                        let streak_col = rgb565(shade, shade, shade);
                        let len = ((((r >> 16) as usize & 0xFF) * max_streak) >> 8) + scale;
                        let end = (x + len).min(sw);
                        let solid = noise_lvl > 206
                            || (noise_lvl > 142 && in_bar && (r & 0xC00) == 0);
                        if solid {
                            row_fb[x..end].fill(streak_col);
                        } else {
                            let s_half = (streak_col >> 1) & 0x7BEF;
                            for px in &mut row_fb[x..end] {
                                *px = ((*px >> 1) & 0x7BEF) + s_half;
                            }
                        }
                        x = end;
                    } else {
                        let end = (x + scale).min(sw);
                        if (r & 0x3F) == 0 {
                            let luma = if (r & 0x100) != 0 {
                                rgb565(200, 200, 200)
                            } else {
                                rgb565(40, 40, 40)
                            };
                            let l_half = (luma >> 1) & 0x7BEF;
                            for px in &mut row_fb[x..end] {
                                *px = ((*px >> 1) & 0x7BEF) + l_half;
                            }
                        }
                        x = end;
                    }
                }
            }
        });
    }

    /// Zero-allocation HDZero 5.8 GHz "digital analog" visual filter (720p60 progressive feed):
    /// - Clean LOS: crisp progressive HD without dark NTSC scanlines, light optical corner vignette,
    ///   and faint sensor micro-dither.
    /// - Degraded RF: authentic fixed-latency HDZero digital interference — preserves vivid scene
    ///   color (never desaturates to B&W or V-sync rolls) while introducing horizontal packet-drop
    ///   slice bands, crisp white/black/RGB chroma-error sparklies (magenta/green/cyan), and
    ///   YUV chroma-corrupted / pixel-hold digital macro-chunks in heavier breakup.
    fn apply_hdzero_filter(&mut self, interference: f32) {
        self.analog_frame = self.analog_frame.wrapping_add(1);
        let frame = self.analog_frame;
        let base_seed = self.rng_state;
        let sw = self.width;
        let sh = self.height;
        if sw == 0 || sh == 0 {
            return;
        }
        let scale = (self.ui_scale().max(1)) as usize;
        let corner_y = (sh / 12).max(12);
        let corner_x = (sw / 14).max(20);
        let noise_lvl = (interference.clamp(0.0, 1.0) * 255.0) as u32;
        let min_par = if sw * sh >= 100_000 { 240 } else { usize::MAX };

        // Fast clean-LOS path: sparse sensor micro-dither picked directly without per-pixel RNG.
        if noise_lvl < 14 {
            let chunks = (sw / scale).max(1);
            let dither_hits = (chunks / 256).max(1);
            let fb_p = crate::workers::SendMutPtr(self.fb.as_mut_ptr());
            crate::workers::par_stripes(sh, min_par, |y0, y1| {
                for y in y0..y1 {
                    let row_fb = unsafe { std::slice::from_raw_parts_mut(fb_p.as_ptr().add(y * sw), sw) };
                    let yd = y.min(sh - 1 - y);
                    if yd < corner_y {
                        let lim = ((corner_y - yd) * corner_x) / corner_y;
                        let left_end = lim.min(sw);
                        for px in &mut row_fb[..left_end] {
                            let c = *px;
                            *px = ((c >> 1) & 0x7BEF) + ((c >> 2) & 0x39E7) + ((c >> 3) & 0x18E3);
                        }
                        let right_start = sw.saturating_sub(lim).max(left_end);
                        for px in &mut row_fb[right_start..sw] {
                            let c = *px;
                            *px = ((c >> 1) & 0x7BEF) + ((c >> 2) & 0x39E7) + ((c >> 3) & 0x18E3);
                        }
                    }
                    let mut rs = base_seed ^ (y as u32).wrapping_mul(0x9E37_79B9) ^ frame.wrapping_mul(0x85EB_CA6B);
                    if rs == 0 { rs = 0x51A7_1C09; }
                    for _ in 0..dither_hits {
                        let r = Self::xorshift32(&mut rs);
                        if (r & 0x3) == 0 {
                            let cx = ((r as usize) % chunks) * scale;
                            let end = (cx + scale).min(sw);
                            let dither = if (r & 0x100) != 0 {
                                rgb565(225, 235, 245)
                            } else {
                                rgb565(24, 30, 38)
                            };
                            for px in &mut row_fb[cx..end] {
                                *px = blend_rgb565(*px, dither, 2);
                            }
                        }
                    }
                }
            });
            let mut next = base_seed;
            let _ = Self::xorshift32(&mut next);
            self.rng_state = next;
            return;
        }

        let hdz_magenta = rgb565(250, 48, 224);
        let hdz_green = rgb565(42, 250, 96);
        let hdz_cyan = rgb565(56, 236, 255);
        let hdz_dark_mag = rgb565(58, 12, 68);
        let hdz_dark_grn = rgb565(12, 56, 28);

        let slice_trig = if noise_lvl < 110 {
            16 + ((noise_lvl * noise_lvl) >> 6)
        } else if noise_lvl <= 198 {
            190 + (((noise_lvl - 110) * 240) / 88)
        } else {
            430 + (((noise_lvl - 198) * 550) / 57)
        }
        .min(980);

        let bg_sparkle_prob = (noise_lvl >> 3).min(40);
        let slice_sparkle_prob = if noise_lvl <= 198 {
            (42 + (noise_lvl * 3) / 2).min(360)
        } else {
            (360 + ((noise_lvl - 198) * 440) / 57).min(800)
        };
        let block_trig = if noise_lvl > 52 {
            let cap = if noise_lvl <= 198 { 95 } else { 180 };
            ((noise_lvl - 52) >> 1).min(cap)
        } else {
            0
        };
        let max_block_w = ((4 + (noise_lvl as usize >> 5)) * scale).max(2);

        // Precompute per-row (slice_mode, slice_tint) sequentially into reusable scratch buffer (zero alloc).
        if self.hdz_slice_scratch.len() < sh {
            self.hdz_slice_scratch.resize(sh, (0, hdz_magenta));
        }
        let mut s = base_seed;
        let mut slice_rows_left: usize = 0;
        let mut slice_mode: u8 = 0;
        let mut slice_tint: u16 = hdz_magenta;
        for slice_slot in self.hdz_slice_scratch.iter_mut().take(sh) {
            if slice_rows_left == 0 {
                let r = Self::xorshift32(&mut s);
                if (r & 0x3FF) < slice_trig {
                    let h_blocks = ((r >> 10) as usize & 3).min(2) + 1;
                    slice_rows_left = (h_blocks * 2 * scale).max(1);
                    let kind = (r >> 14) & 7;
                    slice_mode = if noise_lvl > 244
                        || (noise_lvl > 228 && kind <= 3)
                        || (noise_lvl > 212 && kind <= 1)
                    {
                        3
                    } else if noise_lvl > 58 && kind <= 2 {
                        2
                    } else {
                        1
                    };
                    slice_tint = match (r >> 17) & 3 {
                        0 => hdz_magenta,
                        1 => hdz_green,
                        2 => hdz_cyan,
                        _ => hdz_green,
                    };
                } else {
                    slice_mode = 0;
                    slice_rows_left = ((((r >> 12) as usize & 3) * scale) >> 1) + scale;
                }
            }
            slice_rows_left = slice_rows_left.saturating_sub(1);
            *slice_slot = (slice_mode, slice_tint);
        }
        self.rng_state = s;

        let slice_p = crate::workers::SendPtr(self.hdz_slice_scratch.as_ptr());
        let fb_p = crate::workers::SendMutPtr(self.fb.as_mut_ptr());
        crate::workers::par_stripes(sh, min_par, |y0, y1| {
            for y in y0..y1 {
                let row_fb = unsafe { std::slice::from_raw_parts_mut(fb_p.as_ptr().add(y * sw), sw) };
                let (sm, st) = unsafe { *slice_p.as_ptr().add(y) };
                let yd = y.min(sh - 1 - y);
                if yd < corner_y {
                    let lim = ((corner_y - yd) * corner_x) / corner_y;
                    let left_end = lim.min(sw);
                    for px in &mut row_fb[..left_end] {
                        let c = *px;
                        *px = ((c >> 1) & 0x7BEF) + ((c >> 2) & 0x39E7) + ((c >> 3) & 0x18E3);
                    }
                    let right_start = sw.saturating_sub(lim).max(left_end);
                    for px in &mut row_fb[right_start..sw] {
                        let c = *px;
                        *px = ((c >> 1) & 0x7BEF) + ((c >> 2) & 0x39E7) + ((c >> 3) & 0x18E3);
                    }
                }
                let mut rs = s ^ (y as u32).wrapping_mul(0x9E37_79B9) ^ frame.wrapping_mul(0x85EB_CA6B);
                if rs == 0 { rs = 0x51A7_1C09; }
                let mut x = 0usize;
                if sm == 0 {
                    while x < sw {
                        let end = (x + scale).min(sw);
                        let r = Self::xorshift32(&mut rs);
                        if (r & 0x3FF) < bg_sparkle_prob {
                            let sp_col = match (r >> 10) & 7 {
                                0..=3 => rgb565(242, 248, 255),
                                4..=5 => rgb565(14, 16, 22),
                                6 => hdz_magenta,
                                _ => hdz_green,
                            };
                            if noise_lvl > 135 {
                                row_fb[x..end].fill(sp_col);
                            } else {
                                let sp_half = (sp_col >> 1) & 0x7BEF;
                                for px in &mut row_fb[x..end] {
                                    *px = ((*px >> 1) & 0x7BEF) + sp_half;
                                }
                            }
                        }
                        x = end;
                    }
                } else if sm == 3 {
                    let drop_fill = if noise_lvl > 240 { 880 } else { 580 };
                    let tint_half = (st >> 1) & 0x7BEF;
                    while x < sw {
                        let end = (x + scale).min(sw);
                        let r = Self::xorshift32(&mut rs);
                        if (r & 0x3FF) < drop_fill {
                            let col = match (r >> 10) & 7 {
                                0 => hdz_magenta,
                                1 => hdz_green,
                                2 => rgb565(240, 245, 255),
                                3 | 4 => hdz_dark_mag,
                                5 => hdz_dark_grn,
                                _ => rgb565(10, 12, 16),
                            };
                            row_fb[x..end].fill(col);
                        } else {
                            for px in &mut row_fb[x..end] {
                                *px = ((*px >> 1) & 0x7BEF) + tint_half;
                            }
                        }
                        x = end;
                    }
                } else {
                    let allow_blocks = sm == 2 && block_trig > 0;
                    let tint_half = (st >> 1) & 0x7BEF;
                    while x < sw {
                        let r = Self::xorshift32(&mut rs);
                        let r10 = r & 0x3FF;
                        if allow_blocks && r10 < block_trig {
                            let len = ((((r >> 10) as usize & 0xFF) * max_block_w) >> 8) + (2 * scale);
                            let end = (x + len).min(sw);
                            if (r & 0x8000) != 0 && noise_lvl > 115 {
                                let hold_col = blend_rgb565(row_fb[x], st, 3);
                                row_fb[x..end].fill(hold_col);
                            } else {
                                for px in &mut row_fb[x..end] {
                                    *px = ((*px >> 1) & 0x7BEF) + tint_half;
                                }
                            }
                            x = end;
                        } else if r10 < slice_sparkle_prob {
                            let sp_col = match (r >> 10) & 15 {
                                0..=4 => rgb565(245, 250, 255),
                                5..=8 => rgb565(10, 12, 18),
                                9..=11 => hdz_magenta,
                                12..=13 => hdz_green,
                                _ => hdz_cyan,
                            };
                            let len = if noise_lvl > 120 || (r & 0x1000) != 0 {
                                if scale > 1 || (r & 0x2000) != 0 { scale * 2 } else { scale }
                            } else {
                                scale
                            };
                            let end = (x + len).min(sw);
                            if noise_lvl > 120 || (r & 0x1000) != 0 {
                                row_fb[x..end].fill(sp_col);
                            } else {
                                let sp_half = (sp_col >> 1) & 0x7BEF;
                                for px in &mut row_fb[x..end] {
                                    *px = ((*px >> 1) & 0x7BEF) + sp_half;
                                }
                            }
                            x = end;
                        } else {
                            x = (x + scale).min(sw);
                        }
                    }
                }
            }
        });
    }

    fn draw_edge_arrow(&mut self, tc: Vec3, color: u16) {
        let s = self.ui_scale();
        let sf = s as f32;
        let half_w = self.half_w();
        let half_h = self.half_h();
        let dir_x = tc.x;
        let dir_y = -tc.y;
        let len = (dir_x * dir_x + dir_y * dir_y).sqrt().max(0.001);
        let nx = dir_x / len;
        let ny = dir_y / len;
        let ax = clampf(half_w + nx * (half_w - 14.0 * sf), 10.0 * sf, (self.w() - 10 * s) as f32) as i32;
        let ay = clampf(half_h + ny * (half_h - 16.0 * sf), 16.0 * sf, (self.h() - 16 * s) as f32) as i32;
        self.fill_rect(ax - 2 * s, ay - 2 * s, 5 * s, 5 * s, rgb565(0, 0, 0));
        self.fill_rect(ax - s, ay - s, 3 * s, 3 * s, color);
    }

    #[inline]
    fn osd_rec_y(h: i32, s: i32, stick_visible: bool, imu_mode: bool) -> i32 {
        if stick_visible {
            if imu_mode {
                h - 50 * s
            } else {
                h - 41 * s
            }
        } else {
            h - 11 * s
        }
    }

    #[inline]
    fn osd_vtx_y(h: i32, s: i32, stick_visible: bool, batt_on: bool) -> i32 {
        let batt_y = if stick_visible { h - 41 * s } else { h - 11 * s };
        if batt_on {
            batt_y - 10 * s
        } else {
            batt_y
        }
    }

    /// Draws Betaflight-style VTX Link Quality signal bars + percentage (`VTX 100%`)
    /// directly linked to the live 5.8 GHz analog interference level (zero heap allocations).
    fn draw_vtx_signal_osd(&mut self, x: i32, y: i32, vtx_lq: u8, s: i32) {
        let green = rgb565(85, 255, 120);
        let yellow = rgb565(255, 225, 65);
        let orange = rgb565(255, 150, 45);
        let red = rgb565(255, 70, 70);
        let dim = rgb565(62, 72, 86);
        let black = rgb565(0, 0, 0);

        let lit_bars: usize = if vtx_lq >= 75 {
            4
        } else if vtx_lq >= 50 {
            3
        } else if vtx_lq >= 28 {
            2
        } else if vtx_lq >= 10 {
            1
        } else {
            0
        };
        let col = if vtx_lq >= 75 {
            green
        } else if vtx_lq >= 50 {
            yellow
        } else if vtx_lq >= 28 {
            orange
        } else {
            red
        };
        let critical_blink_off = vtx_lq < 20 && ((self.analog_frame / 10) & 1) == 1;

        // 4 ascending signal-strength bars (11*s wide, 7*s tall) with crisp 1*s outline
        const BAR_H: [i32; 4] = [2, 4, 5, 7];
        for (i, &bh) in BAR_H.iter().enumerate() {
            let bx = x + (i as i32) * 3 * s;
            let by = y + (7 - bh) * s;
            self.fill_rect(bx - s, by - s, 4 * s, (bh + 2) * s, black);
        }
        for (i, &bh) in BAR_H.iter().enumerate() {
            let bx = x + (i as i32) * 3 * s;
            let by = y + (7 - bh) * s;
            let bcol = if i < lit_bars && !critical_blink_off { col } else { dim };
            self.fill_rect(bx, by, 2 * s, bh * s, bcol);
        }

        // Stack-formatted "VTX 100%" / "VTX  84%" readout (zero heap allocation per frame)
        let mut buf = *b"VTX 100%";
        if vtx_lq < 100 {
            buf[4] = b' ';
            buf[5] = if vtx_lq >= 10 { b'0' + (vtx_lq / 10) } else { b' ' };
            buf[6] = b'0' + (vtx_lq % 10);
        }
        let txt = std::str::from_utf8(&buf).unwrap_or("VTX ---%");
        let tcol = if critical_blink_off { rgb565(175, 45, 45) } else { col };
        self.draw_text(x + 15 * s, y, txt, tcol, s, true);
    }

    /// Formats elapsed seconds into `prefix` + `M:SS.CC` (or `MM:SS.CC`) on a stack buffer (zero heap allocations).
    #[inline]
    fn fmt_osd_time<'a>(buf: &'a mut [u8; 16], prefix: &[u8], secs: f32) -> &'a str {
        let total_cs = (secs.max(0.0) * 100.0).round() as u32;
        let cs = (total_cs % 100) as u8;
        let tot_s = total_cs / 100;
        let sec = (tot_s % 60) as u8;
        let min = (tot_s / 60).min(99) as u8;
        let mut n = 0usize;
        for &b in prefix {
            if n < 8 {
                buf[n] = b;
                n += 1;
            }
        }
        if min >= 10 {
            buf[n] = b'0' + (min / 10);
            n += 1;
        }
        buf[n] = b'0' + (min % 10);
        buf[n + 1] = b':';
        buf[n + 2] = b'0' + (sec / 10);
        buf[n + 3] = b'0' + (sec % 10);
        buf[n + 4] = b'.';
        buf[n + 5] = b'0' + (cs / 10);
        buf[n + 6] = b'0' + (cs % 10);
        n += 7;
        std::str::from_utf8(&buf[..n]).unwrap_or("0:00.00")
    }

    /// Universal top-bar VTX & temperature OSD telemetry for ALL drones (zero heap allocations):
    /// - Left of timer (`cx - 96*s, top + 3*s`):
    ///   - HDZero feeds: selectable Raceband channel (`R1`..`R8`, hidden when `!show_vtx_channel`) + `720P60`
    ///   - Analog feeds: Raceband channel + MHz (`R1 5658`..`R8 5917`) when `show_vtx_channel` is enabled
    /// - Right of timer (`cx + 42*s, top + 3*s`, ALL drones): VTX RF power (`200MW`, `400MW`, `100MW`, ` 25MW`, `  PIT`)
    ///   + optional live Core/VTX temperature (`XXC` / `1XXC`) at `rx + 36*s, top + 3*s`
    #[allow(clippy::too_many_arguments)]
    fn draw_topbar_vtx_temp_osd(
        &mut self,
        cx: i32,
        top: i32,
        s: i32,
        is_hdzero: bool,
        armed: bool,
        vtx_power: VtxPower,
        vtx_channel: VtxChannel,
        show_vtx_channel: bool,
        show_temp: bool,
        temp_c: u32,
    ) {
        let hdz_cyan = rgb565(85, 235, 255);
        let hdz_white = rgb565(235, 245, 255);
        let hdz_dim = rgb565(150, 195, 225);
        let analog_amber = rgb565(255, 215, 95);
        let analog_dim = rgb565(160, 172, 188);
        let green = rgb565(85, 255, 120);
        let yellow = rgb565(255, 225, 65);
        let red = rgb565(255, 70, 70);
        let ty = top + 3 * s;

        let lx = cx - 96 * s;
        if is_hdzero {
            if show_vtx_channel {
                self.draw_text(lx, ty, vtx_channel.short_tag(), hdz_cyan, s, true);
            }
            self.draw_text(lx + 18 * s, ty, "720P60", hdz_white, s, true);
        } else if show_vtx_channel {
            let ch_col = if armed { analog_amber } else { analog_dim };
            self.draw_text(lx, ty, vtx_channel.osd_tag(), ch_col, s, true);
        }

        let rx = cx + 42 * s;
        let pwr_str = vtx_power.osd_tag();
        let pwr_col = if vtx_power == VtxPower::Pit {
            if armed { yellow } else { rgb565(175, 155, 95) }
        } else if armed {
            if is_hdzero { hdz_cyan } else { analog_amber }
        } else if is_hdzero {
            hdz_dim
        } else {
            analog_dim
        };
        self.draw_text(rx, ty, pwr_str, pwr_col, s, true);

        if show_temp {
            let tc = temp_c.min(199);
            let mut tbuf = [0u8; 4];
            let tlen = if tc >= 100 {
                tbuf[0] = b'1';
                tbuf[1] = b'0' + (((tc / 10) % 10) as u8);
                tbuf[2] = b'0' + ((tc % 10) as u8);
                tbuf[3] = b'C';
                4
            } else {
                tbuf[0] = if tc >= 10 { b'0' + ((tc / 10) as u8) } else { b' ' };
                tbuf[1] = b'0' + ((tc % 10) as u8);
                tbuf[2] = b'C';
                3
            };
            let tstr = std::str::from_utf8(&tbuf[..tlen]).unwrap_or("45C");
            let tcol = if tc >= 85 {
                red
            } else if tc >= 68 {
                yellow
            } else {
                green
            };
            self.draw_text(rx + 36 * s, ty, tstr, tcol, s, true);
        }
    }

    /// Draws iconic HDZero 4-Antenna Diversity Receiver RSSI meters + `HDZ 100%` readout
    /// (zero heap allocations). The 4 independent vertical meters subtly track yaw/multipath
    /// diversity with the strongest active antenna highlighted in HDZero cyan.
    fn draw_hdzero_vtx_osd(&mut self, x: i32, y: i32, vtx_lq: u8, quad_rot: Quat, s: i32) {
        let hdz_cyan = rgb565(80, 235, 255);
        let green = rgb565(85, 255, 120);
        let yellow = rgb565(255, 225, 65);
        let orange = rgb565(255, 150, 45);
        let red = rgb565(255, 70, 70);
        let dim = rgb565(42, 54, 68);
        let black = rgb565(0, 0, 0);

        let critical_blink_off = vtx_lq < 20 && ((self.analog_frame / 10) & 1) == 1;
        let base_col = if vtx_lq >= 75 {
            green
        } else if vtx_lq >= 50 {
            yellow
        } else if vtx_lq >= 28 {
            orange
        } else {
            red
        };

        // Compute 4 independent patch/omni antenna RSSI levels from live link quality + heading
        let yaw_phase = quad_rot.y * std::f32::consts::TAU + (self.analog_frame as f32) * 0.04;
        let spread = if vtx_lq >= 98 { 4.0 } else { 14.0 };
        let mut ant_lq = [0u8; 4];
        let mut best_idx = 0usize;
        let mut best_val = 0u8;
        for (i, slot) in ant_lq.iter_mut().enumerate() {
            let ang = yaw_phase + (i as f32) * std::f32::consts::FRAC_PI_2;
            let delta = ang.sin() * spread;
            let v = ((vtx_lq as f32 + delta).round() as i32).clamp(0, 100) as u8;
            *slot = v;
            if v > best_val {
                best_val = v;
                best_idx = i;
            }
        }

        // 4 vertical diversity bars (2*s wide, 7*s tall each, exact same 11*s x 7*s footprint)
        for (i, &lq) in ant_lq.iter().enumerate() {
            let bx = x + (i as i32) * 3 * s;
            self.fill_rect(bx - s, y - s, 4 * s, 9 * s, black);
            self.fill_rect(bx, y, 2 * s, 7 * s, dim);
            let fill_h = if critical_blink_off {
                0
            } else {
                (((lq as i32) * 7 + 50) / 100).clamp(0, 7)
            };
            if fill_h > 0 {
                let bcol = if i == best_idx && vtx_lq >= 50 { hdz_cyan } else { base_col };
                self.fill_rect(bx, y + (7 - fill_h) * s, 2 * s, fill_h * s, bcol);
            }
        }

        // Stack-formatted "HDZ 100%" / "HDZ  84%" readout (zero heap allocation per frame)
        let mut buf = *b"HDZ 100%";
        if vtx_lq < 100 {
            buf[4] = b' ';
            buf[5] = if vtx_lq >= 10 { b'0' + (vtx_lq / 10) } else { b' ' };
            buf[6] = b'0' + (vtx_lq % 10);
        }
        let txt = std::str::from_utf8(&buf).unwrap_or("HDZ ---%");
        let tcol = if critical_blink_off {
            rgb565(175, 45, 45)
        } else if vtx_lq >= 75 {
            hdz_cyan
        } else {
            base_col
        };
        self.draw_text(x + 15 * s, y, txt, tcol, s, true);
    }

    /// Draws crisp black-outlined HDZero MSP DisplayPort precision crosshair.
    fn draw_hdzero_crosshair(&mut self, cx: i32, cy: i32, s: i32) {
        let black = rgb565(0, 0, 0);
        let white = rgb565(245, 250, 255);
        let cyan = rgb565(85, 235, 255);
        // 1px black outline behind wings + top chevron
        self.fill_rect(cx - 7 * s, cy - s, 6 * s, 3 * s, black);
        self.fill_rect(cx + 2 * s, cy - s, 6 * s, 3 * s, black);
        self.fill_rect(cx - s, cy - 4 * s, 3 * s, 4 * s, black);
        // Crisp white wings + cyan inner ticks
        self.fill_rect(cx - 6 * s, cy, 3 * s, s, white);
        self.fill_rect(cx - 3 * s, cy, s, s, cyan);
        self.fill_rect(cx + 3 * s, cy, s, s, cyan);
        self.fill_rect(cx + 4 * s, cy, 3 * s, s, white);
        self.fill_rect(cx, cy - 3 * s, s, 2 * s, white);
    }

    #[allow(clippy::too_many_arguments)]
    fn draw_osd(
        &mut self,
        quad: &QuadState,
        cfg: &Config,
        track: &Track,
        sticks: StickInput,
        fps: u32,
        frame_ms: f32,
        bots: Option<&BotSwarm>,
    ) {
        let dim = cfg.oled_care.dim_osd();
        let col = |c: u16| if dim { dim_rgb565_72(c) } else { c };
        let white = col(rgb565(255, 255, 255));
        let cyan = col(rgb565(120, 240, 255));
        let yellow = col(rgb565(255, 225, 65));
        let green = col(rgb565(85, 255, 120));
        let red = col(rgb565(255, 70, 70));
        let batt_on = cfg.battery_pack != BatteryPack::Off;
        let is_hdzero = cfg.camera_profile.resolve(cfg.quad) == CameraProfile::HdZero;
        let vtx_lq = if cfg.analog_filter { self.current_vtx_lq() } else { 100 };

        let w = self.w();
        let h = self.h();
        let s = self.ui_scale();
        let (ox, oy) = if cfg.oled_care.pixel_shift() {
            let (dx, dy) = Self::oled_orbit_offset(quad.flight_time);
            (dx * s, dy * s)
        } else {
            (0, 0)
        };
        let cx = w / 2 + ox;
        let cy = h / 2 + oy;
        let lx = 4 * s + ox;
        let rx = w + ox;
        let top = oy;
        let bot = h + oy;

        // Post-Flight Betaflight Stats Card when Disarmed after flying or when Battery is Empty!
        // Disabled while upside down or crashed so crash-flip / turtle recovery isn't obstructed.
        if quad.show_post_flight_stats() {
            self.draw_post_flight_stats(quad, cfg);
            return;
        }

        if !cfg.osd_enabled {
            return;
        }

        // Crosshair (crisp outlined HDZero MSP reticle on HDZero camera profile, classic Betaflight ticks on analog)
        if cfg.osd_crosshair {
            if is_hdzero {
                self.draw_hdzero_crosshair(cx, cy, s);
            } else {
                self.fill_rect(cx - 5 * s, cy, 4 * s, s, white);
                self.fill_rect(cx + 2 * s, cy, 4 * s, s, white);
                self.fill_rect(cx, cy - 3 * s, s, 2 * s, white);
            }
        }

        // Universal Top-Bar VTX Channel, Power & Temperature OSD
        let disp_temp = quad.display_temp_c() as u32;
        self.draw_topbar_vtx_temp_osd(
            cx,
            top,
            s,
            is_hdzero,
            quad.armed,
            cfg.vtx_power,
            cfg.vtx_channel,
            cfg.osd_vtx_channel,
            cfg.osd_temp,
            disp_temp,
        );

        // Top-left: Mode (IMU MODE / ACRO / HORIZON / ANGLE / TURTLE) + Gate / Points
        let imu_mode = quad.control_source == FlightControlSource::ImuSimplified;
        if cfg.osd_mode_score {
            use std::fmt::Write as _;
            let (mode_str, mode_col) = if quad.turtle_mode {
                ("TURTLE", yellow)
            } else if imu_mode {
                ("IMU MODE", cyan)
            } else {
                (cfg.flight_mode.name(), white)
            };
            self.draw_text(lx, top + 3 * s, mode_str, mode_col, s, true);
            if cfg.game_mode == GameMode::Race {
                let mut g_buf = StackBuf::<32>::new();
                if cfg.race_laps > 0 {
                    let cur_lap = quad.lap.min(cfg.race_laps as u32);
                    let _ = write!(g_buf, "G {}/{} L{}/{}", quad.next_gate + 1, track.gates.len(), cur_lap, cfg.race_laps);
                } else {
                    let _ = write!(g_buf, "G {}/{} L{}", quad.next_gate + 1, track.gates.len(), quad.lap);
                }
                self.draw_text(lx, top + 13 * s, g_buf.as_str(), yellow, s, true);
                let mut s_buf = StackBuf::<32>::new();
                if let Some(swarm) = bots.filter(|b| b.is_active(cfg)) {
                    let rank = swarm.player_rank(quad, track);
                    let _ = write!(s_buf, "PTS {} P{}/3", quad.score, rank);
                } else {
                    let _ = write!(s_buf, "PTS {}", quad.score);
                }
                self.draw_text(lx, top + 23 * s, s_buf.as_str(), green, s, true);
            } else {
                let mut s_buf = StackBuf::<24>::new();
                let _ = write!(s_buf, "PTS {}", quad.score);
                self.draw_text(lx, top + 13 * s, s_buf.as_str(), yellow, s, true);
            }
        }

        // Top-center: Betaflight Flight Timer (Freestyle) or Lap + Total + PB Timer (Time Trial, zero-alloc)
        if cfg.osd_timer {
            if cfg.game_mode == GameMode::Race {
                let mut tbuf = [0u8; 16];
                let t_str = Self::fmt_osd_time(&mut tbuf, b"", quad.lap_time);
                self.draw_text(cx - (t_str.len() as i32) * 3 * s, top + 3 * s, t_str, white, s, true);

                let mut tot_buf = [0u8; 16];
                let tot_str = Self::fmt_osd_time(&mut tot_buf, b"TOT ", quad.race_time);
                self.draw_text(cx - (tot_str.len() as i32) * 3 * s, top + 13 * s, tot_str, cyan, s, true);

                let best = cfg.best_laps_ms[cfg.track_index.min(cfg.best_laps_ms.len() - 1)];
                if best > 0 {
                    let mut pb_buf = [0u8; 16];
                    let b_str = Self::fmt_osd_time(&mut pb_buf, b"PB ", best as f32 / 1000.0);
                    self.draw_text(cx - (b_str.len() as i32) * 3 * s, top + 23 * s, b_str, green, s, true);
                }
            } else {
                use std::fmt::Write as _;
                let ft = quad.flight_time.max(0.0) as u32;
                let mins = (ft / 60).min(99) as u8;
                let secs = (ft % 60) as u8;
                let fbuf = [
                    b'0' + (mins / 10),
                    b'0' + (mins % 10),
                    b':',
                    b'0' + (secs / 10),
                    b'0' + (secs % 10),
                ];
                let t_str = std::str::from_utf8(&fbuf).unwrap_or("00:00");
                self.draw_text(cx - 15 * s, top + 3 * s, t_str, white, s, true);
                let top_sc = cfg.top_score(cfg.track_index, GameMode::Freestyle);
                if top_sc > 0 {
                    let mut b_buf = StackBuf::<24>::new();
                    let _ = write!(b_buf, "TOP {top_sc}");
                    let b_str = b_buf.as_str();
                    self.draw_text(cx - (b_str.len() as i32) * 3 * s, top + 13 * s, b_str, green, s, true);
                }
            }
        }

        // Top-right: Betaflight Throttle % + mAh used (+ optional Debug FPS/ms)
        let batt_osd = batt_on && cfg.osd_battery;
        if cfg.osd_throttle {
            use std::fmt::Write as _;
            let mut thr_buf = StackBuf::<16>::new();
            let _ = write!(thr_buf, "THR {:3}%", quad.throttle_pct);
            self.draw_text(rx - 52 * s, top + 3 * s, thr_buf.as_str(), white, s, true);
        }
        if batt_osd {
            use std::fmt::Write as _;
            let mut mah_buf = StackBuf::<16>::new();
            let _ = write!(mah_buf, "{:3.0}mAh", quad.mah_used);
            self.draw_text(rx - 40 * s, top + 13 * s, mah_buf.as_str(), cyan, s, true);
        }
        if cfg.debug_osd {
            use std::fmt::Write as _;
            let mut perf_buf = StackBuf::<32>::new();
            let (cfg_w, _) = cfg.hdmi_resolution.dimensions();
            if self.width != cfg_w && self.width > SCREEN_W {
                let _ = write!(perf_buf, "{}F {:.1}ms {}p", fps, frame_ms, self.height);
            } else {
                let _ = write!(perf_buf, "{}F {:.1}ms", fps, frame_ms);
            }
            let perf_str = perf_buf.as_str();
            let pw = (perf_str.len() as i32) * 6 * s;
            self.draw_text(rx - pw - 4 * s, top + 23 * s, perf_str, col(rgb565(180, 195, 210)), s, true);
        }

        // Bottom-left: HDZero 4-Antenna Diversity / Analog VTX Link Quality + Betaflight Cell Voltage
        let batt_y = if cfg.stick_overlay.is_visible() { bot - 41 * s } else { bot - 11 * s };
        if is_hdzero {
            let vtx_y = Self::osd_vtx_y(h, s, cfg.stick_overlay.is_visible(), batt_osd) + oy;
            self.draw_hdzero_vtx_osd(lx, vtx_y, vtx_lq, quad.rot, s);
        } else if cfg.analog_filter {
            let vtx_y = Self::osd_vtx_y(h, s, cfg.stick_overlay.is_visible(), batt_osd) + oy;
            self.draw_vtx_signal_osd(lx, vtx_y, vtx_lq, s);
        }
        if batt_osd {
            use std::fmt::Write as _;
            let v_col = if quad.cell_voltage < 3.38 {
                red
            } else if quad.cell_voltage < 3.55 {
                yellow
            } else {
                green
            };
            let mut v_buf = StackBuf::<16>::new();
            let _ = write!(v_buf, "{:.2}V", quad.cell_voltage);
            self.draw_text(lx, batt_y, v_buf.as_str(), v_col, s, true);
        }

        // Bottom-right: subtle blinking red REC dot while Auto DVR records.
        // Raised above the "IMU" tilt-pad label in IMU Mode so it is never covered.
        if self.dvr_rec_active {
            let rec_y = Self::osd_rec_y(h, s, cfg.stick_overlay.is_visible(), imu_mode) + oy;
            let blink = ((quad.flight_time * 2.0) as u32) & 1 == 0;
            let dot_col = if blink { red } else { col(rgb565(135, 35, 35)) };
            self.fill_rect(rx - 28 * s, rec_y + 2 * s, 4 * s, 4 * s, dot_col);
            self.draw_text(rx - 22 * s, rec_y, "REC", col(rgb565(255, 180, 180)), s, true);
        }

        // Bottom-center: Betaflight Craft Name + Speed / Altitude
        if cfg.osd_craft_speed {
            use std::fmt::Write as _;
            let craft = cfg.quad.craft_name();
            let craft_col = col(if is_hdzero { rgb565(180, 240, 255) } else { rgb565(215, 225, 235) });
            self.draw_text(cx - (craft.len() as i32) * 3 * s, bot - 20 * s, craft, craft_col, s, true);
            let mut spd_buf = StackBuf::<24>::new();
            let _ = write!(spd_buf, "{:3.0}KPH {:2.0}M", quad.speed_kmh(), (quad.pos.y - cfg.quad.collision_half_height()).max(0.0));
            let spd = spd_buf.as_str();
            self.draw_text(cx - (spd.len() as i32) * 3 * s, bot - 10 * s, spd, white, s, true);
        }

        // Center Betaflight Warnings & Score Popups
        if cfg.osd_warnings {
            if quad.arm_blocked_throttle {
                self.draw_text(cx - 42 * s, cy - 22 * s, "THROTTLE HIGH", red, s, true);
            } else if !quad.armed && (quad.arm_aux_connected || !quad.battery_empty) {
                if quad.turtle_mode {
                    if quad.inverted {
                        self.draw_text(cx - 36 * s, cy - 22 * s, "TURTLE READY", yellow, s, true);
                        let hint = if quad.arm_aux_connected {
                            "ARM TO CRASH FLIP"
                        } else {
                            "PRESS [Q] TO ARM"
                        };
                        self.draw_text(cx - (hint.len() as i32) * 3 * s, cy - 11 * s, hint, white, s, true);
                    } else {
                        self.draw_text(cx - 39 * s, cy - 22 * s, "CRASH FLIP ON", yellow, s, true);
                        let hint = if quad.arm_aux_connected {
                            "DISENGAGE CRASH FLIP + REARM"
                        } else {
                            "PRESS [T] EXIT + [Q] TO ARM"
                        };
                        self.draw_text(cx - (hint.len() as i32) * 3 * s, cy - 11 * s, hint, green, s, true);
                    }
                } else {
                    self.draw_text(cx - 24 * s, cy - 22 * s, "DISARMED", yellow, s, true);
                    let hint = if quad.arm_aux_connected {
                        if quad.on_ground && quad.inverted && quad.turtle_aux_connected {
                            "ENGAGE CRASH FLIP + ARM"
                        } else {
                            match cfg.aux_arm {
                                AuxBinding::Button { .. } => "PRESS ARM BUTTON",
                                _ => "FLIP ARM SWITCH",
                            }
                        }
                    } else if quad.on_ground && quad.inverted {
                        "PRESS [T] TURTLE + [Q] TO ARM"
                    } else {
                        "PRESS [Q] TO ARM"
                    };
                    self.draw_text(cx - (hint.len() as i32) * 3 * s, cy - 11 * s, hint, white, s, true);
                }
            } else if !quad.arm_aux_connected
                && quad.on_ground
                && !quad.has_flown
                && !quad.inverted
                && !quad.battery_empty
            {
                match quad.control_source {
                    FlightControlSource::ImuSimplified => {
                        self.draw_text(cx - 15 * s, cy - 22 * s, "READY", green, s, true);
                        let hint = "TILT STEER | [SPC] ZERO | [I] KB";
                        self.draw_text(cx - (hint.len() as i32) * 3 * s, cy - 11 * s, hint, white, s, true);
                    }
                    FlightControlSource::None => {
                        let title = "CONTROLLER REQUIRED";
                        self.draw_text(cx - (title.len() as i32) * 3 * s, cy - 22 * s, title, red, s, true);
                        let hint = "CONNECT USB/BT CONTROLLER";
                        self.draw_text(cx - (hint.len() as i32) * 3 * s, cy - 11 * s, hint, white, s, true);
                    }
                    FlightControlSource::Controller => {
                        self.draw_text(cx - 15 * s, cy - 22 * s, "READY", green, s, true);
                    }
                }
            } else if quad.turtle_active && quad.turtle_mode {
                self.draw_text(cx - 30 * s, cy - 22 * s, "CRASH FLIP", yellow, s, true);
                let sub = if quad.inverted {
                    "BLIP ROLL/PITCH TO FLIP"
                } else if quad.arm_aux_connected {
                    "DISARM + TURTLE OFF + REARM"
                } else if quad.turtle_aux_connected {
                    "DISARM + RELEASE CRASH FLIP"
                } else {
                    "PRESS [Q] DISARM + [T] EXIT"
                };
                self.draw_text(cx - (sub.len() as i32) * 3 * s, cy - 11 * s, sub, if quad.inverted { white } else { green }, s, true);
            } else if quad.is_overheated() {
                let blink = ((quad.flight_time * 5.0) as u32 + (self.analog_frame / 8)) & 1 == 0;
                if blink {
                    let warn = "CORE OVERHEAT";
                    self.draw_text(cx - (warn.len() as i32) * 3 * s, top + 32 * s, warn, red, s, true);
                }
            } else if quad.combo_timer > 0.0 && !quad.combo_text.is_empty() {
                let tw = (quad.combo_text.len() as i32) * 6 * s;
                self.draw_text(cx - tw / 2, top + 32 * s, quad.combo_text, yellow, s, true);
            } else if quad.on_ground && quad.inverted {
                let prompt = if quad.arm_aux_connected {
                    "DISARM FOR CRASH FLIP"
                } else {
                    "PRESS [Q] DISARM FOR TURTLE"
                };
                self.draw_text(cx - (prompt.len() as i32) * 3 * s, top + 32 * s, prompt, red, s, true);
            } else if cfg.analog_filter && vtx_lq <= 40 {
                let warn = if is_hdzero {
                    if vtx_lq <= 18 { "HDZ SIGNAL LOSS" } else { "HDZ LOW LINK" }
                } else if vtx_lq <= 18 {
                    "SIGNAL LOSS"
                } else {
                    "VTX LOW"
                };
                let wcol = if vtx_lq <= 18 { red } else { yellow };
                if (self.analog_frame / 12) & 1 == 0 {
                    self.draw_text(cx - (warn.len() as i32) * 3 * s, top + 32 * s, warn, wcol, s, true);
                }
            } else if batt_on && quad.cell_voltage < 3.35 {
                self.draw_text(cx - 24 * s, top + 32 * s, "LAND NOW", red, s, true);
            } else if batt_on && quad.cell_voltage < 3.48 {
                self.draw_text(cx - 33 * s, top + 32 * s, "LOW BATTERY", yellow, s, true);
            }
        }

        // Compact live stick / IMU control overlay in bottom corners (Off / Dot / Trails)
        if cfg.stick_overlay.is_visible() {
            if imu_mode {
                let show_trails = cfg.stick_overlay == StickOverlay::Trails;
                if show_trails {
                    self.push_stick_trail(0.0, quad.throttle_pct as f32 / 50.0 - 1.0, sticks.roll, sticks.pitch);
                }
                self.draw_imu_throttle_bar(lx, bot - 30 * s, 14 * s, 26 * s, quad.throttle_pct, quad.imu_climb_cmd, quad.on_ground, s);
                self.draw_text(rx - 26 * s, bot - 39 * s, "IMU", cyan, s, true);
                self.draw_imu_tilt_box(rx - 30 * s, bot - 30 * s, 26 * s, sticks.roll, sticks.pitch, show_trails, s);
            } else {
                let slx = sticks.yaw;
                let sly = sticks.throttle * 2.0 - 1.0;
                let srx = sticks.roll;
                let sry = sticks.pitch;
                if cfg.stick_overlay == StickOverlay::Trails {
                    self.push_stick_trail(slx, sly, srx, sry);
                    self.draw_stick_box_trails(lx, bot - 30 * s, 26 * s, slx, sly, true, s);
                    self.draw_stick_box_trails(rx - 30 * s, bot - 30 * s, 26 * s, srx, sry, false, s);
                } else {
                    self.draw_stick_box(lx, bot - 30 * s, 26 * s, slx, sly, s);
                    self.draw_stick_box(rx - 30 * s, bot - 30 * s, 26 * s, srx, sry, s);
                }
            }
        }
    }

    fn draw_post_flight_stats(&mut self, quad: &QuadState, cfg: &Config) {
        let ui = ui_colors(cfg.ui_theme);
        let mx = 46;
        let my = 12;
        let mw = UI_W - 92;
        let mh = UI_H - 24;
        self.ui_fill_rect(mx, my, mw, mh, ui.header_bg);
        self.ui_draw_rect(mx, my, mw, mh, ui.sel_border);

        let low_batt_stats = quad.disarmed_on_low_battery || quad.is_low_battery(cfg);
        let (title, tcol) = if quad.battery_empty {
            ("BATTERY EMPTY", rgb565(255, 80, 80))
        } else if low_batt_stats {
            ("LOW BATTERY - STATS", ui.warn)
        } else {
            ("DISARMED - STATS", ui.sel_label)
        };
        self.ui_draw_text(UI_W / 2 - (title.len() as i32) * 3, my + 7, title, tcol, 1, false);
        self.ui_draw_hline(mx + 8, mx + mw - 9, my + 17, ui.header_line);

        let ft = quad.flight_time as u32;
        let mins = ft / 60;
        let secs = ft % 60;
        let top = cfg.top_score(cfg.track_index, cfg.game_mode).max(quad.score);
        let score_str = if top > 0 {
            format!("{} (TOP {})", quad.score, top)
        } else {
            format!("{} PTS", quad.score)
        };
        let lines = [
            ("FLIGHT TIME", format!("{mins:02}:{secs:02}")),
            ("USED MAH", format!("{:.0} mAh", quad.mah_used)),
            ("MIN VOLTAGE", format!("{:.2} V", quad.min_cell_voltage)),
            ("MAX SPEED", format!("{:.0} KPH", quad.max_speed_kmh)),
            ("SCORE", score_str),
        ];

        for (i, (k, v)) in lines.iter().enumerate() {
            let y = my + 24 + (i as i32) * 13;
            self.ui_draw_text(mx + 14, y, k, ui.label, 1, false);
            self.ui_draw_text(mx + 124, y, v, ui.sel_val, 1, false);
        }

        let btn_x = mx + 12;
        let btn_y = my + 96;
        let btn_w = mw - 24;
        let btn_h = 18;
        self.ui_fill_rect(btn_x, btn_y, btn_w, btn_h, ui.sel_bg);
        self.ui_draw_rect(btn_x, btn_y, btn_w, btn_h, ui.sel_border);
        self.ui_fill_rect(btn_x, btn_y, 3, btn_h, ui.ok);
        let btn_label = "[ENT] REPLAY DVR FOOTAGE";
        self.ui_draw_text(
            UI_W / 2 - (btn_label.len() as i32) * 3,
            btn_y + 5,
            btn_label,
            ui.sel_label,
            1,
            false,
        );

        let footer = if quad.battery_empty || low_batt_stats {
            "[R] FRESH PACK | [ESC] MENU"
        } else if quad.arm_aux_connected {
            "[ARM] FLY | [R] PACK | [ESC] MENU"
        } else {
            "[Q] ARM | [R] PACK | [ESC] MENU"
        };
        self.ui_draw_text(UI_W / 2 - (footer.len() as i32) * 3, my + mh - 14, footer, ui.tag, 1, false);
    }

    fn draw_stick_box(&mut self, x: i32, y: i32, size: i32, sx: f32, sy: f32, s: i32) {
        let border = rgb565(150, 165, 185);
        let bg = rgb565(18, 22, 30);
        let dot = rgb565(255, 190, 40);
        self.fill_rect(x, y, size, size, bg);
        self.draw_rect_thick(x, y, size, size, s, border);
        let cx = x + size / 2;
        let cy = y + size / 2;
        self.fill_rect(cx, cy, s, s, rgb565(80, 90, 105));
        let half = (size / 2 - 2 * s).max(1) as f32;
        let dx = cx + (clampf(sx, -1.0, 1.0) * half) as i32;
        let dy = cy - (clampf(sy, -1.0, 1.0) * half) as i32;
        self.fill_rect(dx - s, dy - s, 3 * s, 3 * s, dot);
    }

    /// Zero-allocation fading stick-trail gimbal box (~0.002 ms per frame).
    #[allow(clippy::too_many_arguments)]
    fn draw_stick_box_trails(&mut self, x: i32, y: i32, size: i32, sx: f32, sy: f32, left_stick: bool, s: i32) {
        let border = rgb565(150, 165, 185);
        let bg = rgb565(18, 22, 30);
        let dot = rgb565(255, 232, 90);
        let (trail_old, trail_new) = if left_stick {
            (rgb565(28, 78, 108), rgb565(102, 232, 255)) // Deep -> bright cyan trail for throttle/yaw
        } else {
            (rgb565(115, 52, 18), rgb565(255, 165, 50))  // Deep -> bright orange trail for pitch/roll
        };
        self.fill_rect(x, y, size, size, bg);
        self.draw_rect_thick(x, y, size, size, s, border);
        let cx = x + size / 2;
        let cy = y + size / 2;
        self.fill_rect(cx, cy, s, s, rgb565(75, 85, 100));
        let half = (size / 2 - 2 * s).max(1) as f32;

        let n = self.trail_len;
        if n >= 2 {
            let start = (self.trail_head + STICK_TRAIL_LEN - n) % STICK_TRAIL_LEN;
            let mut prev: Option<(i32, i32)> = None;
            for i in 0..n {
                let sample = self.stick_trail[(start + i) % STICK_TRAIL_LEN];
                let (px_f, py_f) = if left_stick { (sample.0, sample.1) } else { (sample.2, sample.3) };
                let px = cx + (clampf(px_f, -1.0, 1.0) * half) as i32;
                let py = cy - (clampf(py_f, -1.0, 1.0) * half) as i32;
                let age_t = (i as f32) / ((n - 1) as f32);
                let col = lerp_rgb565(trail_old, trail_new, age_t);
                if let Some((ox, oy)) = prev {
                    self.draw_line(ox, oy, px, py, col);
                    if s > 1 {
                        self.draw_line(ox + 1, oy, px + 1, py, col);
                        self.draw_line(ox, oy + 1, px, py + 1, col);
                    }
                } else {
                    self.fill_rect(px, py, s, s, col);
                }
                prev = Some((px, py));
            }
        }

        let dx = cx + (clampf(sx, -1.0, 1.0) * half) as i32;
        let dy = cy - (clampf(sy, -1.0, 1.0) * half) as i32;
        self.fill_rect(dx - s, dy - s, 3 * s, 3 * s, dot);
    }

    /// Simplified vertical throttle/altitude gauge for CardputerZero IMU flight (replaces left 2D gimbal).
    #[allow(clippy::too_many_arguments)]
    fn draw_imu_throttle_bar(
        &mut self,
        x: i32,
        y: i32,
        w: i32,
        h: i32,
        throttle_pct: u8,
        climb_cmd: f32,
        on_ground: bool,
        s: i32,
    ) {
        let bg = rgb565(18, 22, 30);
        let border = rgb565(102, 217, 239);
        let hover_tick = rgb565(85, 110, 130);
        let (fill_col, cue, cue_col) = if on_ground && climb_cmd <= 0.05 {
            (rgb565(90, 115, 135), "F/X", rgb565(180, 195, 210))
        } else if climb_cmd > 0.1 {
            (rgb565(85, 235, 125), "+CLB", rgb565(85, 255, 120))
        } else if climb_cmd < -0.1 {
            (rgb565(253, 151, 31), "-DSC", rgb565(255, 175, 65))
        } else {
            (rgb565(75, 210, 245), "=HOV", rgb565(120, 240, 255))
        };

        self.fill_rect(x, y, w, h, bg);
        self.draw_rect_thick(x, y, w, h, s, border);

        // Center auto-hover tick reference
        let mid_y = y + h / 2;
        self.fill_rect(x + 2 * s, mid_y, (w - 4 * s).max(1), s, hover_tick);

        // Live vertical throttle fill
        let inner_h = (h - 4 * s).max(1);
        let frac = (throttle_pct as f32 / 100.0).clamp(0.0, 1.0);
        let fill_h = (frac * inner_h as f32).round() as i32;
        if fill_h > 0 {
            let fy = y + h - 2 * s - fill_h;
            self.fill_rect(x + 2 * s, fy, (w - 4 * s).max(1), fill_h, fill_col);
            self.fill_rect(x + 2 * s, fy, (w - 4 * s).max(1), s, rgb565(255, 245, 150));
        }

        // Compact climb / hover / descend indicator right next to gauge
        self.draw_text(x + w + 3 * s, y + h / 2 - 3 * s, cue, cue_col, s, true);
    }

    /// Simplified 2D IMU tilt reticle box (replaces right gimbal with an attitude/tilt horizon pad).
    #[allow(clippy::too_many_arguments)]
    fn draw_imu_tilt_box(&mut self, x: i32, y: i32, size: i32, roll: f32, pitch: f32, trails: bool, s: i32) {
        let border = rgb565(102, 217, 239);
        let bg = rgb565(18, 22, 30);
        let guide = rgb565(46, 62, 78);
        let dz_col = rgb565(72, 108, 128);
        let dot = rgb565(255, 232, 90);
        let trail_old = rgb565(35, 92, 118);
        let trail_new = rgb565(255, 165, 50);

        self.fill_rect(x, y, size, size, bg);
        self.draw_rect_thick(x, y, size, size, s, border);

        let cx = x + size / 2;
        let cy = y + size / 2;
        // Crosshair axes + small center deadzone box so it visually reads as an IMU tilt pad
        self.fill_rect(x + 2 * s, cy, (size - 4 * s).max(1), s, guide);
        self.fill_rect(cx, y + 2 * s, s, (size - 4 * s).max(1), guide);
        self.draw_rect_thick(cx - 2 * s, cy - 2 * s, 5 * s, 5 * s, s, dz_col);

        let half = (size / 2 - 2 * s).max(1) as f32;
        if trails && self.trail_len >= 2 {
            let n = self.trail_len;
            let start = (self.trail_head + STICK_TRAIL_LEN - n) % STICK_TRAIL_LEN;
            let mut prev: Option<(i32, i32)> = None;
            for i in 0..n {
                let sample = self.stick_trail[(start + i) % STICK_TRAIL_LEN];
                let px = cx + (clampf(sample.2, -1.0, 1.0) * half) as i32;
                let py = cy - (clampf(sample.3, -1.0, 1.0) * half) as i32;
                let age_t = (i as f32) / ((n - 1) as f32);
                let col = lerp_rgb565(trail_old, trail_new, age_t);
                if let Some((ox, oy)) = prev {
                    self.draw_line(ox, oy, px, py, col);
                    if s > 1 {
                        self.draw_line(ox + 1, oy, px + 1, py, col);
                        self.draw_line(ox, oy + 1, px, py + 1, col);
                    }
                } else {
                    self.fill_rect(px, py, s, s, col);
                }
                prev = Some((px, py));
            }
        }

        let dx = cx + (clampf(roll, -1.0, 1.0) * half) as i32;
        let dy = cy - (clampf(pitch, -1.0, 1.0) * half) as i32;
        self.fill_rect(dx - s, dy - s, 3 * s, 3 * s, dot);
    }

    // -----------------------------------------------------------------------
    // Steam-Sim Menu UIs (320 x 170 virtual layout, scaled cleanly to 640x360 / 960x540 on HDMI)
    // -----------------------------------------------------------------------

    /// Live orbiting 3D camera over the currently selected track, dimmed behind floating UI panels.
    /// When `UiTheme::OledBlack` or `OledCare::Full` is active (outside the Gfx Style live preview),
    /// renders a true `#000000` black backdrop to turn OLED pixels OFF and save power.
    fn render_menu_backdrop(&mut self, cfg: &Config, menu_time: f32, dim_alpha: u16) {
        if cfg.oled_care.pixel_shift() {
            let (ox, oy) = Self::oled_orbit_offset(menu_time);
            self.oled_menu_ox = ox;
            self.oled_menu_oy = oy;
        } else {
            self.oled_menu_ox = 0;
            self.oled_menu_oy = 0;
        }

        if (cfg.ui_theme == UiTheme::OledBlack || cfg.oled_care.black_menu_bg()) && dim_alpha > 2 {
            self.fb.fill(0);
            return;
        }

        let track = &TRACKS[cfg.track_index.min(TRACKS.len() - 1)];
        let (mut cx, mut cz) = (track.start_pos.x, track.start_pos.z + 24.0);
        if !track.gates.is_empty() {
            let mut sx = 0.0_f32;
            let mut sz = 0.0_f32;
            for g in track.gates {
                sx += g.pos.x;
                sz += g.pos.z;
            }
            let n = track.gates.len() as f32;
            cx = sx / n;
            cz = sz / n;
        }

        let angle = menu_time * 0.16 + 0.55;
        let radius = 34.0;
        let cam_pos = Vec3::new(
            cx + angle.cos() * radius,
            11.0 + (menu_time * 0.35).sin() * 1.8,
            cz + angle.sin() * radius,
        );
        let dx = cx - cam_pos.x;
        let dz = cz - cam_pos.z;
        let yaw = dx.atan2(dz);
        let pitch = 0.22;
        let cam_rot = Quat::from_axis_angle(Vec3::UP, yaw)
            .mul(Quat::from_axis_angle(Vec3::RIGHT, pitch))
            .normalized();

        self.render_world_scene(cam_pos, cam_rot, cfg, track, Some(0));

        let ui = ui_colors(cfg.ui_theme);
        self.fill_rect_alpha(0, 0, self.w(), self.h(), ui.bg, dim_alpha);
    }

    fn draw_topbar(&mut self, title: &str, right_badge: &str, dot_col: Option<u16>, ui: UiColors) {
        let s = self.ui_scale();
        let (_, oy) = self.ui_origin();
        let bar_h = oy + 20 * s;
        self.fill_rect_alpha(0, 0, self.w(), bar_h, ui.header_bg, 7);
        self.fill_rect(0, 0, 3 * s, bar_h, ui.header_line);
        self.fill_rect(0, bar_h, self.w(), s, ui.header_line);

        if title == "STICKZERO" {
            let shadow = rgb565(12, 12, 10);
            self.ui_draw_text(9, 4, "STICK", shadow, 2, false);
            self.ui_draw_text(69, 4, "ZERO", shadow, 2, false);
            self.ui_draw_text(8, 3, "STICK", ui.title, 2, false);
            self.ui_draw_text(68, 3, "ZERO", ui.brand_zero, 2, false);
        } else {
            self.ui_draw_text(8, 3, title, ui.title, 2, false);
        }

        let rw = (right_badge.len() as i32) * 6;
        let pill_w = rw + if dot_col.is_some() { 16 } else { 8 };
        let px = UI_W - pill_w - 5;
        self.ui_fill_rect(px, 4, pill_w, 12, ui.bg);
        self.ui_draw_rect(px, 4, pill_w, 12, ui.muted);
        let tx = if let Some(dc) = dot_col {
            self.ui_fill_rect(px + 4, 8, 4, 4, dc);
            px + 11
        } else {
            px + 4
        };
        self.ui_draw_text(tx, 7, right_badge, ui.tag, 1, false);
    }

    fn draw_footer(&mut self, hint: &str, dot_col: Option<u16>, ui: UiColors) {
        let s = self.ui_scale();
        let (_, oy) = self.ui_origin();
        let fy = oy + (UI_H - 13) * s;
        self.fill_rect_alpha(0, fy, self.w(), self.h() - fy, ui.header_bg, 7);
        self.fill_rect(0, fy, self.w(), s, ui.muted);
        let tx = if let Some(dc) = dot_col {
            self.ui_fill_rect(6, UI_H - 9, 5, 5, dc);
            15
        } else {
            6
        };
        self.ui_draw_text(tx, UI_H - 10, hint, ui.muted, 1, false);
    }

    #[allow(clippy::too_many_arguments)]
    fn draw_slider_bar(
        &mut self,
        x: i32,
        y: i32,
        w: i32,
        h: i32,
        frac: f32,
        fill_col: u16,
        ui: UiColors,
        selected: bool,
    ) {
        let f = clampf(frac, 0.0, 1.0);
        self.ui_fill_rect(x, y, w, h, ui.header_bg);
        let border = if selected { ui.sel_border } else { ui.muted };
        self.ui_draw_rect(x, y, w, h, border);
        let inner_w = (w - 2).max(1);
        let fill_w = ((inner_w as f32) * f).round() as i32;
        if fill_w > 0 {
            self.ui_fill_rect(x + 1, y + 1, fill_w, (h - 2).max(1), fill_col);
        }
        if selected {
            let knob_x = (x + 1 + fill_w - 1).clamp(x + 1, x + w - 3);
            self.ui_fill_rect(knob_x, y - 1, 3, h + 2, ui.title);
        }
    }

    fn draw_toggle_pill(&mut self, x: i32, y: i32, on: bool, ui: UiColors, selected: bool) {
        let w = 34;
        let h = 11;
        let bg = if on {
            blend_rgb565(ui.header_bg, ui.ok, 3)
        } else {
            ui.header_bg
        };
        let border = if selected {
            ui.sel_border
        } else if on {
            ui.ok
        } else {
            ui.muted
        };
        self.ui_fill_rect(x, y, w, h, bg);
        self.ui_draw_rect(x, y, w, h, border);
        if on {
            self.ui_fill_rect(x + w - 9, y + 2, 7, h - 4, ui.ok);
            self.ui_draw_text(x + 4, y + 2, "ON", ui.title, 1, false);
        } else {
            self.ui_fill_rect(x + 2, y + 2, 7, h - 4, ui.muted);
            self.ui_draw_text(x + 12, y + 2, "OFF", ui.muted, 1, false);
        }
    }

    /// Top-down 2D tactical track minimap showing structures, race path, and gates.
    fn draw_track_minimap(&mut self, x: i32, y: i32, w: i32, h: i32, track: &Track, ui: UiColors) {
        self.ui_fill_rect(x, y, w, h, ui.header_bg);
        self.ui_draw_rect(x, y, w, h, ui.muted);

        let mut min_x = track.start_pos.x;
        let mut max_x = track.start_pos.x;
        let mut min_z = track.start_pos.z;
        let mut max_z = track.start_pos.z;
        for g in track.gates {
            min_x = min_x.min(g.pos.x);
            max_x = max_x.max(g.pos.x);
            min_z = min_z.min(g.pos.z);
            max_z = max_z.max(g.pos.z);
        }
        for s in track.structures {
            min_x = min_x.min(s.min.x);
            max_x = max_x.max(s.max.x);
            min_z = min_z.min(s.min.z);
            max_z = max_z.max(s.max.z);
        }
        let span_x = (max_x - min_x).max(20.0);
        let span_z = (max_z - min_z).max(20.0);
        let pad = 7.0;
        let avail_w = (w as f32 - pad * 2.0).max(8.0);
        let avail_h = (h as f32 - pad * 2.0).max(8.0);
        let scale = (avail_w / span_x).min(avail_h / span_z);
        let cx = (min_x + max_x) * 0.5;
        let cz = (min_z + max_z) * 0.5;
        let map_pt = |wx: f32, wz: f32| -> (i32, i32) {
            let px = x + w / 2 + ((wx - cx) * scale) as i32;
            let py = y + h / 2 - ((wz - cz) * scale) as i32;
            (px.clamp(x + 2, x + w - 3), py.clamp(y + 2, y + h - 3))
        };

        self.ui_draw_hline(x + 2, x + w - 3, y + h / 2, blend_rgb565(ui.header_bg, ui.muted, 2));
        self.ui_draw_vline(x + w / 2, y + 2, y + h - 3, blend_rgb565(ui.header_bg, ui.muted, 2));

        let struct_col = blend_rgb565(ui.header_bg, ui.muted, 4);
        let tree_col = blend_rgb565(ui.header_bg, rgb565(70, 165, 70), 5);
        let hay_col = blend_rgb565(ui.header_bg, rgb565(220, 185, 70), 5);
        let fence_col = blend_rgb565(ui.header_bg, rgb565(150, 105, 65), 4);
        let pvc_col = blend_rgb565(ui.header_bg, rgb565(230, 238, 248), 5);
        let blue_col = blend_rgb565(ui.header_bg, rgb565(64, 178, 250), 5);
        let yellow_col = blend_rgb565(ui.header_bg, rgb565(248, 214, 58), 5);
        for s in track.structures {
            let (sx0, sy1) = map_pt(s.min.x, s.min.z);
            let (sx1, sy0) = map_pt(s.max.x, s.max.z);
            let rx = sx0.min(sx1);
            let ry = sy0.min(sy1);
            let rw = (sx1 - sx0).abs().max(2);
            let rh = (sy1 - sy0).abs().max(2);
            let col = match s.color {
                StructureColor::Foliage => tree_col,
                StructureColor::Hay => hay_col,
                StructureColor::Wood | StructureColor::DarkWood => fence_col,
                StructureColor::PvcWhite => pvc_col,
                StructureColor::PlasticBlue => blue_col,
                StructureColor::PlasticYellow => yellow_col,
                _ => struct_col,
            };
            self.ui_fill_rect(rx, ry, rw, rh, col);
        }

        let path_col = blend_rgb565(ui.header_bg, ui.tag, 4);
        if track.gates.len() >= 2 {
            for i in 0..track.gates.len() {
                let g0 = &track.gates[i];
                let g1 = &track.gates[(i + 1) % track.gates.len()];
                let (x0, y0) = map_pt(g0.pos.x, g0.pos.z);
                let (x1, y1) = map_pt(g1.pos.x, g1.pos.z);
                self.ui_draw_line(x0, y0, x1, y1, path_col);
            }
        }

        for (i, g) in track.gates.iter().enumerate() {
            let (gx, gy) = map_pt(g.pos.x, g.pos.z);
            let col = if i == 0 { ui.ok } else { ui.val };
            self.ui_fill_rect(gx - 2, gy - 2, 5, 5, col);
        }

        let (sp_x, sp_y) = map_pt(track.start_pos.x, track.start_pos.z);
        self.ui_fill_rect(sp_x - 2, sp_y - 2, 4, 4, ui.title);
        self.ui_draw_rect(sp_x - 3, sp_y - 3, 6, 6, ui.tag);
    }

    fn rate_axis_color(tab: RateAxisTab, ui: UiColors) -> u16 {
        match tab {
            RateAxisTab::All => ui.sel_border,
            RateAxisTab::Roll => rgb565(255, 105, 130),
            RateAxisTab::Pitch => rgb565(145, 235, 90),
            RateAxisTab::Yaw => rgb565(100, 215, 255),
        }
    }

    /// Live 3-axis Betaflight Actual Rates response curve (`0..100%` stick -> `deg/s`).
    #[allow(clippy::too_many_arguments)]
    fn draw_rates_curve(
        &mut self,
        x: i32,
        y: i32,
        w: i32,
        h: i32,
        cfg: &Config,
        rate_axis: RateAxisTab,
        ui: UiColors,
    ) {
        self.ui_draw_panel(x, y, w, h, ui.header_bg, ui.muted, 7);
        self.ui_draw_text(x + 5, y + 4, "ACTUAL", ui.tag, 1, false);

        // Compact R / P / Y axis color legend in top-right of curve card
        let legend = [
            (RateAxisTab::Roll, "R", x + w - 34),
            (RateAxisTab::Pitch, "P", x + w - 23),
            (RateAxisTab::Yaw, "Y", x + w - 12),
        ];
        for (ax, lbl, lx) in legend {
            let active = rate_axis == RateAxisTab::All || rate_axis == ax;
            let col = Self::rate_axis_color(ax, ui);
            let draw_col = if active { col } else { blend_rgb565(ui.header_bg, col, 3) };
            self.ui_draw_text(lx, y + 4, lbl, draw_col, 1, false);
        }

        let gx = x + 6;
        let gy = y + 15;
        let gw = w - 12;
        let gh = h - 37;
        self.ui_fill_rect(gx, gy, gw, gh, ui.bg);
        self.ui_draw_rect(gx, gy, gw, gh, ui.muted);

        let grid_col = blend_rgb565(ui.bg, ui.muted, 2);
        for q in 1..4 {
            let lx = gx + (gw * q) / 4;
            let ly = gy + (gh * q) / 4;
            self.ui_draw_vline(lx, gy + 1, gy + gh - 2, grid_col);
            self.ui_draw_hline(gx + 1, gx + gw - 2, ly, grid_col);
        }

        let y_ceil = cfg
            .roll_rates
            .max
            .max(cfg.pitch_rates.max)
            .max(cfg.yaw_rates.max)
            .max(600) as f32;

        // Draw inactive axes subtly first, then active axis(es) vividly on top
        let curves = [
            (RateAxisTab::Yaw, cfg.yaw_rates),
            (RateAxisTab::Pitch, cfg.pitch_rates),
            (RateAxisTab::Roll, cfg.roll_rates),
        ];
        for pass_active in [false, true] {
            for (ax, ar) in curves {
                let is_active = rate_axis == RateAxisTab::All || rate_axis == ax;
                if is_active != pass_active {
                    continue;
                }
                let base_col = Self::rate_axis_color(ax, ui);
                let col = if is_active {
                    base_col
                } else {
                    blend_rgb565(ui.bg, base_col, 3)
                };
                let (center_sens, max_rate, expo) = ar.as_f32();
                let mut prev_px = gx + 1;
                let mut prev_py = gy + gh - 2;
                for step in 1..=24 {
                    let s = (step as f32) / 24.0;
                    let deg_s = QuadState::betaflight_actual(s, center_sens, max_rate, expo).to_degrees();
                    let px = gx + 1 + ((s * (gw - 3) as f32).round() as i32);
                    let py = gy + gh - 2 - (((deg_s / y_ceil).clamp(0.0, 1.0) * (gh - 3) as f32).round() as i32);
                    self.ui_draw_line(prev_px, prev_py, px, py, col);
                    prev_px = px;
                    prev_py = py;
                }
            }
        }

        let sel_rates = cfg.rates_for_tab(rate_axis);
        let (center_sens, max_rate, expo) = sel_rates.as_f32();
        let mid_deg = QuadState::betaflight_actual(0.5, center_sens, max_rate, expo).to_degrees();
        let mx = gx + gw / 2;
        let my = gy + gh - 2 - (((mid_deg / y_ceil).clamp(0.0, 1.0) * (gh - 3) as f32).round() as i32);
        let accent = Self::rate_axis_color(rate_axis, ui);
        self.ui_fill_rect(mx - 2, my - 2, 5, 5, accent);

        let mid_txt = format!("50%:{:.0}d/s", mid_deg);
        let axis_short = match rate_axis {
            RateAxisTab::All => "ALL",
            RateAxisTab::Roll => "ROL",
            RateAxisTab::Pitch => "PIT",
            RateAxisTab::Yaw => "YAW",
        };
        let max_txt = format!("MAX:{} E:{:.2}", sel_rates.max, sel_rates.expo as f32 / 100.0);
        self.ui_draw_text(x + 6, y + h - 19, &mid_txt, accent, 1, false);
        self.ui_draw_text(x + w - 24, y + h - 19, axis_short, ui.muted, 1, false);
        self.ui_draw_text(x + 6, y + h - 10, &max_txt, ui.title, 1, false);
    }

    /// Live Betaflight Throttle Mid/Expo curve (`0..100%` stick -> motor thrust).
    fn draw_throttle_curve(&mut self, x: i32, y: i32, w: i32, h: i32, cfg: &Config, ui: UiColors) {
        self.ui_fill_rect(x, y, w, h, ui.bg);
        self.ui_draw_rect(x, y, w, h, ui.muted);

        let grid_col = blend_rgb565(ui.bg, ui.muted, 2);
        self.ui_draw_vline(x + w / 2, y + 1, y + h - 2, grid_col);
        self.ui_draw_hline(x + 1, x + w - 2, y + h / 2, grid_col);
        self.ui_draw_line(x + 1, y + h - 2, x + w - 2, y + 1, grid_col);

        let mut prev_px = x + 1;
        let mut prev_py = y + h - 2;
        for step in 1..=20 {
            let s = (step as f32) / 20.0;
            let out = QuadState::apply_throttle_expo(s, cfg.thr_mid, cfg.thr_expo);
            let px = x + 1 + ((s * (w - 3) as f32).round() as i32);
            let py = y + h - 2 - ((out.clamp(0.0, 1.0) * (h - 3) as f32).round() as i32);
            self.ui_draw_line(prev_px, prev_py, px, py, ui.tag);
            prev_px = px;
            prev_py = py;
        }

        let m = (cfg.thr_mid as f32 / 100.0).clamp(0.20, 0.70);
        let mx = x + 1 + ((m * (w - 3) as f32).round() as i32);
        let my = y + h - 2 - ((m * (h - 3) as f32).round() as i32);
        self.ui_fill_rect(mx - 2, my - 2, 5, 5, ui.sel_border);
    }

    /// Live side-view quad camera tilt & FOV cone diagram.
    #[allow(clippy::too_many_arguments)]
    fn draw_camera_preview(
        &mut self,
        x: i32,
        y: i32,
        w: i32,
        h: i32,
        cfg: &Config,
        show_rf_panel: bool,
        ui: UiColors,
    ) {
        self.ui_draw_panel(x, y, w, h, ui.header_bg, ui.muted, 7);
        if show_rf_panel {
            self.ui_draw_text(x + 5, y + 4, "5.8G VTX", ui.tag, 1, false);
            let (st_txt, st_col) = if cfg.vtx_channel_sim {
                ("REAL RF", ui.ok)
            } else {
                ("SIM OFF", ui.muted)
            };
            self.ui_draw_text(
                x + w - (st_txt.len() as i32) * 6 - 5,
                y + 4,
                st_txt,
                st_col,
                1,
                false,
            );

            let bx = x + 6;
            let by = y + 16;
            let bw = w - 12;
            let bh = h - 38;
            self.ui_fill_rect(bx, by, bw, bh, ui.bg);
            self.ui_draw_rect(bx, by, bw, bh, ui.muted);

            // Subtle shaded 5 GHz U-NII-3 Wi-Fi band region spanning R3..R6
            let col_w = 11;
            let gap = 1;
            let start_x = bx + (bw - (8 * col_w + 7 * gap)) / 2;
            let wifi_x = start_x + 2 * (col_w + gap) - 1;
            let wifi_w = 4 * col_w + 3 * gap + 2;
            let wifi_bg = blend_rgb565(ui.bg, ui.warn, if cfg.vtx_channel_sim { 2 } else { 1 });
            self.ui_fill_rect(wifi_x, by + 2, wifi_w, bh - 14, wifi_bg);
            self.ui_draw_text(
                wifi_x + (wifi_w - 24) / 2,
                by + 3,
                "WIFI",
                if cfg.vtx_channel_sim { ui.warn } else { ui.muted },
                1,
                false,
            );

            // 8 Raceband channel bars (bar height shows clean LOS signal efficiency vs Wi-Fi noise)
            let bar_base_y = by + bh - 13;
            let bar_max_h = (bh - 26).max(12);
            for (i, ch) in VtxChannel::ALL.iter().enumerate() {
                let cx0 = start_x + (i as i32) * (col_w + gap);
                let is_cur = *ch == cfg.vtx_channel;
                let wifi = ch.wifi_susceptibility();
                // Cleanliness bar height (high = clean RF, shorter = heavy Wi-Fi overlap)
                let clean = if cfg.vtx_channel_sim {
                    (ch.rf_range_scale() * 0.85 - wifi * 0.42).clamp(0.24, 1.0)
                } else {
                    0.82
                };
                let bh_px = ((clean * bar_max_h as f32).round() as i32).clamp(4, bar_max_h);
                let bcol = if is_cur {
                    if cfg.vtx_channel_sim && wifi >= 0.55 {
                        ui.warn
                    } else {
                        ui.ok
                    }
                } else if cfg.vtx_channel_sim && wifi >= 0.55 {
                    blend_rgb565(ui.bg, ui.warn, 4)
                } else {
                    blend_rgb565(ui.bg, ui.tag, 4)
                };
                self.ui_fill_rect(cx0 + 1, bar_base_y - bh_px, col_w - 2, bh_px, bcol);
                if is_cur {
                    self.ui_draw_rect(cx0, bar_base_y - bh_px - 1, col_w, bh_px + 2, ui.title);
                }
                let idx_char = match i {
                    0 => "1",
                    1 => "2",
                    2 => "3",
                    3 => "4",
                    4 => "5",
                    5 => "6",
                    6 => "7",
                    _ => "8",
                };
                self.ui_draw_text(
                    cx0 + 3,
                    bar_base_y + 3,
                    idx_char,
                    if is_cur { ui.title } else { ui.muted },
                    1,
                    false,
                );
            }

            let l1 = format!("{} {}MHz", cfg.vtx_channel.short_tag(), cfg.vtx_channel.freq_mhz());
            let l2 = if cfg.vtx_channel_sim {
                cfg.vtx_channel.rf_hint()
            } else {
                "Sim OFF: OSD only"
            };
            self.ui_draw_text(x + 5, y + h - 18, &l1, ui.sel_border, 1, false);
            self.ui_draw_text(
                x + 5,
                y + h - 9,
                l2,
                if cfg.vtx_channel_sim { ui.title } else { ui.muted },
                1,
                false,
            );
            return;
        }

        let cam_hw = cfg.camera_profile.resolve(cfg.quad);
        let cam_short = cam_hw.short_name();
        self.ui_draw_text(x + 5, y + 4, "CAM", ui.tag, 1, false);
        let cam_col = if cam_hw == CameraProfile::HdZero {
            rgb565(85, 235, 255)
        } else {
            ui.sel_label
        };
        self.ui_draw_text(
            x + w - (cam_short.len() as i32) * 6 - 5,
            y + 4,
            cam_short,
            cam_col,
            1,
            false,
        );

        let bx = x + 6;
        let by = y + 16;
        let bw = w - 12;
        let bh = h - 38;
        self.ui_fill_rect(bx, by, bw, bh, ui.bg);
        self.ui_draw_rect(bx, by, bw, bh, ui.muted);

        let qx = bx + 18;
        let qy = by + (bh * 2) / 3;
        let horiz_col = blend_rgb565(ui.bg, ui.muted, 3);
        self.ui_draw_hline(bx + 2, bx + bw - 3, qy, horiz_col);

        self.ui_fill_rect(qx - 9, qy - 1, 18, 3, ui.title);
        self.ui_draw_hline(qx - 12, qx - 4, qy - 3, ui.muted);
        self.ui_draw_hline(qx + 4, qx + 12, qy - 3, ui.muted);

        let tilt_rad = (cfg.camera_tilt_deg as f32).to_radians();
        let eff_hfov = FovPreset::effective_hfov_deg(cfg.fov_deg);
        let focal_norm = 160.0 / (eff_hfov * 0.5).to_radians().tan();
        let half_fov = (85.0_f32 / focal_norm).atan();
        let ray_len = (bw - 24) as f32;
        let end_pt = |ang: f32| -> (i32, i32) {
            let ex = qx + (ang.cos() * ray_len) as i32;
            let ey = qy - (ang.sin() * ray_len) as i32;
            (ex.clamp(bx + 2, bx + bw - 3), ey.clamp(by + 2, by + bh - 3))
        };
        let (cx, cy) = end_pt(tilt_rad);
        let (tx, ty) = end_pt(tilt_rad + half_fov);
        let (lx, ly) = end_pt(tilt_rad - half_fov);
        self.ui_draw_line(qx + 2, qy - 1, tx, ty, ui.tag);
        self.ui_draw_line(qx + 2, qy - 1, lx, ly, ui.tag);
        self.ui_draw_line(qx + 2, qy - 1, cx, cy, ui.sel_border);
        self.ui_fill_rect(qx, qy - 3, 4, 4, ui.ok);

        let preset = FovPreset::nearest(cfg.fov_deg);
        let l1 = format!("TILT: {} deg", cfg.camera_tilt_deg);
        let l2 = format!("FOV:{}d {}", cfg.fov_deg, preset.short_tag());
        self.ui_draw_text(x + 5, y + h - 18, &l1, ui.sel_border, 1, false);
        self.ui_draw_text(x + 5, y + h - 9, &l2, ui.title, 1, false);
    }

    pub fn render_main_menu(
        &mut self,
        cfg: &Config,
        selected: usize,
        input: &InputManager,
        hdmi_tag: Option<&str>,
        menu_time: f32,
    ) {
        let ui = ui_colors(cfg.ui_theme);
        let dim = if selected == 4 { 2 } else { 4 };
        self.render_menu_backdrop(cfg, menu_time, dim);

        let (ctrl_dot, ctrl_short) = match input.control_source() {
            FlightControlSource::Controller => (ui.ok, "CTRL OK"),
            FlightControlSource::ImuSimplified => (ui.tag, "IMU MODE"),
            FlightControlSource::None if input.is_imu_disabled() && input.has_imu() => (ui.val, "KB MODE"),
            FlightControlSource::None => (ui.warn, "NO CTRL"),
        };
        let right_badge = match hdmi_tag {
            Some(tag) => format!("HDMI {tag}"),
            None => format!("{} | {}", cfg.quad.craft_name(), ctrl_short),
        };
        self.draw_topbar("STICKZERO", &right_badge, Some(ctrl_dot), ui);

        let track = &TRACKS[cfg.track_index.min(TRACKS.len() - 1)];

        // --- Left Navigation Rail ---
        let nav_x = 6;
        let nav_w = 108;

        // Primary CTA: FLY NOW
        {
            let y = 24;
            let h = 20;
            let is_sel = selected == 0;
            let bg = if is_sel {
                blend_rgb565(ui.sel_bg, ui.ok, 2)
            } else {
                ui.header_bg
            };
            let border = if is_sel { ui.ok } else { ui.muted };
            self.ui_draw_panel(nav_x, y, nav_w, h, bg, border, 7);
            if is_sel {
                self.ui_fill_rect(nav_x + 1, y + 1, 3, h - 2, ui.ok);
            }
            let lbl = if is_sel { "> FLY NOW" } else { "  FLY NOW" };
            self.ui_draw_text(nav_x + 7, y + 6, lbl, if is_sel { ui.title } else { ui.ok }, 1, false);
            if cfg.game_mode == GameMode::Race {
                self.ui_draw_text(nav_x + nav_w - 28, y + 6, "RACE", ui.sel_border, 1, false);
            }
        }

        let nav_items: [&str; 6] = ["TRACK", "WORKBENCH", "DVR REPLAY", "THEME", "SETTINGS", "CONTROLLER"];
        for (idx, label) in nav_items.iter().enumerate() {
            let item_i = idx + 1;
            let y = 47 + (idx as i32) * 17;
            let h = 15;
            let is_sel = selected == item_i;
            let bg = if is_sel { ui.sel_bg } else { ui.header_bg };
            let border = if is_sel { ui.sel_border } else { blend_rgb565(ui.bg, ui.muted, 4) };
            self.ui_draw_panel(nav_x, y, nav_w, h, bg, border, if is_sel { 7 } else { 6 });
            if is_sel {
                self.ui_fill_rect(nav_x + 1, y + 1, 3, h - 2, ui.header_line);
            }
            let col = if is_sel { ui.sel_label } else { ui.label };
            let prefix = if is_sel { "> " } else { "  " };
            self.ui_draw_text(nav_x + 6, y + 4, prefix, ui.header_line, 1, false);
            self.ui_draw_text(nav_x + 18, y + 4, label, col, 1, false);
        }

        // --- Right Context Preview Card ---
        let cx = 120;
        let cy = 24;
        let cw = 194;
        let ch = 125;
        let card_alpha = if selected == 4 { 5 } else { 7 };
        self.ui_draw_panel(cx, cy, cw, ch, ui.bg, ui.muted, card_alpha);
        self.ui_fill_rect_alpha(cx + 1, cy + 1, cw - 2, 15, ui.header_bg, 7);
        self.ui_draw_hline(cx + 1, cx + cw - 2, cy + 16, ui.muted);

        match selected {
            0 => {
                self.ui_draw_text(cx + 6, cy + 5, "FLIGHT BRIEFING", ui.tag, 1, false);
                let g_tag = format!("{} GATES", track.gates.len());
                self.ui_draw_text(cx + cw - (g_tag.len() as i32) * 6 - 5, cy + 5, &g_tag, ui.sel_border, 1, false);

                self.ui_draw_text(cx + 6, cy + 21, track.name, ui.title, 1, false);
                let top = cfg.top_score(cfg.track_index, cfg.game_mode);
                if top > 0 {
                    let top_s = format!("BEST {top}");
                    self.ui_draw_text(cx + cw - (top_s.len() as i32) * 6 - 5, cy + 21, &top_s, ui.ok, 1, false);
                }
                self.draw_track_minimap(cx + 6, cy + 32, 86, 68, track, ui);

                let sx = cx + 98;
                self.ui_draw_text(sx, cy + 33, cfg.quad.craft_name(), ui.sel_label, 1, false);
                let wt = format!("{}g {:.1}:1", cfg.weight_g, cfg.effective_twr());
                self.ui_draw_text(sx, cy + 45, &wt, ui.title, 1, false);
                self.ui_draw_text(sx, cy + 57, cfg.battery_pack.short_name(), ui.val, 1, false);
                let fm = if input.control_source() == FlightControlSource::ImuSimplified {
                    "IMU MODE"
                } else {
                    cfg.flight_mode.name()
                };
                self.ui_draw_text(sx, cy + 69, fm, ui.tag, 1, false);
                let cam = format!("{}d FOV{}", cfg.camera_tilt_deg, cfg.fov_deg);
                self.ui_draw_text(sx, cy + 81, &cam, ui.muted, 1, false);
                self.ui_fill_rect(sx, cy + 93, 5, 5, ctrl_dot);
                self.ui_draw_text(sx + 8, cy + 92, ctrl_short, ui.title, 1, false);

                self.ui_fill_rect(cx + 6, cy + 106, cw - 12, 13, blend_rgb565(ui.header_bg, ui.ok, 2));
                self.ui_draw_rect(cx + 6, cy + 106, cw - 12, 13, ui.ok);
                self.ui_draw_text(cx + 12, cy + 109, "[ENT] LAUNCH", ui.title, 1, false);
                let mode_pill = if cfg.game_mode == GameMode::Race { "< RACE >" } else { "< FREESTYLE >" };
                self.ui_draw_text(
                    cx + cw - 11 - (mode_pill.len() as i32) * 6,
                    cy + 109,
                    mode_pill,
                    ui.sel_border,
                    1,
                    false,
                );
            }
            1 => {
                self.ui_draw_text(cx + 6, cy + 5, "TRACK SELECTOR", ui.tag, 1, false);
                let idx_tag = format!("{}/{}", cfg.track_index + 1, TRACKS.len());
                self.ui_draw_text(cx + cw - (idx_tag.len() as i32) * 6 - 5, cy + 5, &idx_tag, ui.sel_border, 1, false);

                self.ui_draw_text(cx + 6, cy + 21, track.name, ui.title, 1, false);
                let top = cfg.top_score(cfg.track_index, cfg.game_mode);
                if top > 0 {
                    let top_s = format!("TOP {top}");
                    self.ui_draw_text(cx + cw - (top_s.len() as i32) * 6 - 5, cy + 21, &top_s, ui.ok, 1, false);
                }
                let sub: String = track.subtitle.chars().take(30).collect();
                self.ui_draw_text(cx + 6, cy + 31, &sub, ui.val, 1, false);
                self.draw_track_minimap(cx + 6, cy + 42, cw - 12, 64, track, ui);
                self.ui_draw_text(cx + 6, cy + 111, "< Switch Track >", ui.sel_label, 1, false);
                let mode_lbl = cfg.game_mode.name();
                self.ui_draw_text(cx + cw - (mode_lbl.len() as i32) * 6 - 6, cy + 111, mode_lbl, ui.tag, 1, false);
            }
            2 => {
                self.ui_draw_text(cx + 6, cy + 5, "DRONE WORKBENCH", ui.tag, 1, false);
                let twr_tag = format!("{:.1}:1", cfg.effective_twr());
                self.ui_draw_text(cx + cw - (twr_tag.len() as i32) * 6 - 5, cy + 5, &twr_tag, ui.ok, 1, false);

                self.ui_draw_text(cx + 6, cy + 21, cfg.quad.name(), ui.title, 1, false);
                self.ui_draw_text(cx + 6, cy + 32, cfg.battery_pack.name(), ui.val, 1, false);
                if cfg.camera_profile.is_hdzero_feed(cfg.quad) {
                    self.ui_draw_text(cx + cw - 42, cy + 32, "HDZERO", rgb565(85, 235, 255), 1, false);
                }

                let stats: [(&str, f32, String, u16); 4] = [
                    ("TWR ", (cfg.effective_twr() / 9.0).clamp(0.0, 1.0), format!("{:.1}:1", cfg.effective_twr()), ui.ok),
                    ("AUW ", ((cfg.weight_g as f32 - 15.0) / 1485.0).clamp(0.02, 1.0).sqrt(), format!("{}g", cfg.weight_g), ui.tag),
                    ("GRIP", (cfg.rotor_grip as f32 / 100.0).clamp(0.0, 1.0), format!("{:.2}", cfg.rotor_grip as f32 / 100.0), ui.accent),
                    ("RESP", (1.0 - (cfg.motor_lag_ms as f32 - 5.0) / 40.0).clamp(0.05, 1.0), format!("{}ms", cfg.motor_lag_ms), ui.val),
                ];
                for (i, (lbl, frac, val, col)) in stats.iter().enumerate() {
                    let sy = cy + 47 + (i as i32) * 15;
                    self.ui_draw_text(cx + 6, sy, lbl, ui.label, 1, false);
                    self.draw_slider_bar(cx + 38, sy, 102, 7, *frac, *col, ui, false);
                    self.ui_draw_text(cx + 146, sy, val, ui.title, 1, false);
                }
                self.ui_draw_text(cx + 6, cy + 111, "[Ent] Tune | < Quad >", ui.sel_label, 1, false);
            }
            3 => {
                self.ui_draw_text(cx + 6, cy + 5, "BLACKBOX DVR", ui.tag, 1, false);
                let clip_tag = format!("{} CLIPS", self.dvr_clip_count);
                self.ui_draw_text(cx + cw - (clip_tag.len() as i32) * 6 - 5, cy + 5, &clip_tag, ui.sel_border, 1, false);

                let rec_s = if cfg.auto_dvr { "ON (0% FPS hit)" } else { "OFF (System)" };
                let rec_col = if cfg.auto_dvr { ui.ok } else { ui.muted };
                let exp_s = format!("{} (~20-60s)", export_format_badge());
                let rows: [(&str, &str, u16); 4] = [
                    ("AUTO REC", rec_s, rec_col),
                    ("PLAYBACK", "60 FPS + Scrub", ui.title),
                    ("EXPORT", &exp_s, ui.warn),
                    ("FOLDER", "~/StickZero-DVR/", ui.val),
                ];
                for (i, &(k, v, vc)) in rows.iter().enumerate() {
                    let ry = cy + 25 + (i as i32) * 19;
                    self.ui_fill_rect(cx + 6, ry - 2, cw - 12, 15, ui.header_bg);
                    self.ui_draw_text(cx + 10, ry + 2, k, ui.sel_border, 1, false);
                    self.ui_draw_text(cx + 64, ry + 2, v, vc, 1, false);
                }
                self.ui_draw_text(cx + 6, cy + 111, "[Enter] Watch / Export DVR", ui.sel_label, 1, false);
            }
            4 => {
                self.ui_draw_text(cx + 6, cy + 5, "ENVIRONMENT", ui.tag, 1, false);
                self.ui_draw_text(cx + cw - 48, cy + 5, "LIVE 3D", ui.ok, 1, false);

                let themes = [
                    (VisualTheme::Summer, "SUM"),
                    (VisualTheme::Evening, "EVE"),
                    (VisualTheme::Night, "NGT"),
                    (VisualTheme::Wireframe, "WIR"),
                ];
                for (i, (th, short)) in themes.iter().enumerate() {
                    let sx = cx + 6 + (i as i32) * 46;
                    let sy = cy + 23;
                    let p = palette(*th);
                    let active = cfg.theme == *th;
                    self.ui_fill_rect(sx, sy, 42, 16, p.sky_top);
                    self.ui_fill_rect(sx, sy + 16, 42, 12, p.ground_near);
                    self.ui_draw_hline(sx, sx + 41, sy + 16, p.active_gate);
                    self.ui_draw_rect(sx, sy, 42, 28, if active { ui.sel_border } else { ui.muted });
                    if active {
                        self.ui_draw_rect(sx + 1, sy + 1, 40, 26, ui.sel_border);
                    }
                    self.ui_draw_text(sx + 12, sy + 32, short, if active { ui.sel_label } else { ui.muted }, 1, false);
                }

                let cur = format!("Theme: {} | {}", cfg.theme.name(), cfg.render_style.short_name());
                self.ui_draw_text(cx + 6, cy + 72, &cur, ui.title, 1, false);
                let style_s = format!("Style: {} ({})", cfg.render_style.name(), cfg.render_style.hint());
                self.ui_draw_text(cx + 6, cy + 86, &style_s, ui.val, 1, false);
                let fx_lbl = if cfg.quad.is_hdzero() { "HDZero FX" } else { "Analog FX" };
                let fx = format!("{fx_lbl}: {} | Sky: {}", if cfg.analog_filter { "ON" } else { "OFF" }, if cfg.sky_detail { "ON" } else { "OFF" });
                self.ui_draw_text(cx + 6, cy + 98, &fx, ui.muted, 1, false);
                self.ui_draw_text(cx + 6, cy + 111, "< Theme > | Settings: Style", ui.sel_label, 1, false);
            }
            5 => {
                self.ui_draw_text(cx + 6, cy + 5, "SIM SETTINGS", ui.tag, 1, false);
                self.ui_draw_text(cx + cw - 42, cy + 5, "5 TABS", ui.sel_border, 1, false);

                let fm = if input.control_source() == FlightControlSource::ImuSimplified {
                    "IMU MODE"
                } else {
                    cfg.flight_mode.name()
                };
                let fx_tag = if cfg.quad.is_hdzero() { "HDZ" } else { "FX" };
                let rows: [(&str, String); 4] = [
                    ("FLIGHT", format!("{} / {}", cfg.game_mode.name(), fm)),
                    ("RATES ", cfg.rates_summary()),
                    ("CAMERA", format!("{}d FOV{} {fx_tag}:{}", cfg.camera_tilt_deg, cfg.fov_deg, if cfg.analog_filter { "ON" } else { "OFF" })),
                    ("SYSTEM", format!("{} | {} | {}", cfg.ui_theme.name(), cfg.render_style.short_name(), cfg.hdmi_resolution.serialize())),
                ];
                for (i, (k, v)) in rows.iter().enumerate() {
                    let ry = cy + 25 + (i as i32) * 20;
                    self.ui_fill_rect(cx + 6, ry - 2, cw - 12, 16, ui.header_bg);
                    self.ui_draw_text(cx + 10, ry + 2, k, ui.sel_border, 1, false);
                    let vt: String = v.chars().take(20).collect();
                    self.ui_draw_text(cx + 52, ry + 2, &vt, ui.title, 1, false);
                }
                self.ui_draw_text(cx + 6, cy + 111, "[Enter] Open Settings", ui.sel_label, 1, false);
            }
            _ => {
                self.ui_draw_text(cx + 6, cy + 5, "RADIO / INPUT", ui.tag, 1, false);
                self.ui_draw_text(cx + cw - (ctrl_short.len() as i32) * 6 - 5, cy + 5, ctrl_short, ctrl_dot, 1, false);

                match input.control_source() {
                    FlightControlSource::Controller => {
                        let name: String = input.controller_name().chars().take(29).collect();
                        self.ui_draw_text(cx + 6, cy + 21, &name, ui.title, 1, false);
                        let sticks = input.flight_sticks(cfg);
                        let s = self.ui_scale();
                        let (ox, oy) = self.ui_origin();
                        self.draw_stick_box(ox + (cx + 30) * s, oy + (cy + 36) * s, 44 * s, sticks.yaw, sticks.throttle * 2.0 - 1.0, s);
                        self.draw_stick_box(ox + (cx + 114) * s, oy + (cy + 36) * s, 44 * s, sticks.roll, sticks.pitch, s);
                        self.ui_draw_text(cx + 38, cy + 84, "L-STK", ui.muted, 1, false);
                        self.ui_draw_text(cx + 122, cy + 84, "R-STK", ui.muted, 1, false);

                        let aux_s = format!(
                            "A:{} M:{} T:{} R:{}",
                            cfg.aux_arm.short_label(),
                            cfg.aux_mode.short_label(),
                            cfg.aux_turtle.short_label(),
                            cfg.aux_respawn.short_label()
                        );
                        let aux_trim: String = aux_s.chars().take(30).collect();
                        self.ui_draw_text(cx + 6, cy + 97, &aux_trim, ui.val, 1, false);
                        self.ui_draw_text(cx + 6, cy + 111, "[Enter] Calibrate & AUX", ui.sel_label, 1, false);
                    }
                    FlightControlSource::ImuSimplified => {
                        self.ui_draw_text(cx + 6, cy + 21, "CardputerZero IMU", ui.title, 1, false);
                        let sticks = input.flight_sticks(cfg);
                        let s = self.ui_scale();
                        let (ox, oy) = self.ui_origin();
                        let thr_pct = (sticks.throttle * 100.0).round() as u8;
                        self.draw_imu_throttle_bar(ox + (cx + 38) * s, oy + (cy + 36) * s, 16 * s, 44 * s, thr_pct, input.imu_climb_cmd(), false, s);
                        self.draw_imu_tilt_box(ox + (cx + 102) * s, oy + (cy + 36) * s, 44 * s, sticks.roll, sticks.pitch, false, s);
                        self.ui_draw_text(cx + 38, cy + 84, "ALT", ui.muted, 1, false);
                        self.ui_draw_text(cx + 112, cy + 84, "TILT", ui.tag, 1, false);
                        self.ui_draw_text(cx + 6, cy + 97, "Tilt Steer | [I] KB Flight", ui.val, 1, false);
                        self.ui_draw_text(cx + 6, cy + 111, "[Enter] IMU & Scan USB/BT", ui.sel_label, 1, false);
                    }
                    FlightControlSource::None => {
                        let hdr = if input.is_imu_disabled() && input.has_imu() {
                            "Keyboard-Only Mode (IMU Off)"
                        } else if input.is_cardputer_lite() {
                            "CardputerZero Lite (No IMU)"
                        } else {
                            "No BT/USB Controller"
                        };
                        self.ui_draw_text(cx + 6, cy + 24, hdr, ui.warn, 1, false);
                        self.ui_draw_text(cx + 6, cy + 41, "Plug USB-C ELRS / Radio", ui.title, 1, false);
                        self.ui_draw_text(cx + 6, cy + 54, "or pair a BT Gamepad.", ui.title, 1, false);
                        self.ui_draw_hline(cx + 6, cx + cw - 7, cy + 71, ui.muted);
                        self.ui_draw_text(cx + 6, cy + 79, "Keyboard flight:", ui.tag, 1, false);
                        self.ui_draw_text(cx + 6, cy + 91, "[FXZC] L-Stk | [KBNM] R-Stk", ui.muted, 1, false);
                        self.ui_draw_text(cx + 6, cy + 111, "[Enter] Controller Setup", ui.sel_label, 1, false);
                    }
                }
            }
        }

        let footer = match selected {
            0 => "[F/X] Nav | [Z/C] Mode | [Ent] Fly",
            2 => "[F/X] Nav | [Z/C] Switch | [Ent] Open",
            1 | 4 => "[F/X] Nav | [Z/C] Switch",
            _ => "[F/X] Nav | [Ent] Open | [Hold Esc] Exit",
        };
        self.draw_footer(footer, Some(ctrl_dot), ui);
    }

    /// Launch warning modal shown when no IMU sensor is detected and/or running on CardputerZero Lite
    /// without a connected USB-C or Bluetooth controller.
    pub fn render_controller_warning(
        &mut self,
        cfg: &Config,
        input: &InputManager,
        hdmi_tag: Option<&str>,
    ) {
        self.render_main_menu(cfg, 0, input, hdmi_tag, 0.5);
        let ui = ui_colors(cfg.ui_theme);
        self.fill_rect_alpha(0, 0, self.w(), self.h(), ui.header_bg, 4);

        let mx = 18;
        let my = 24;
        let mw = UI_W - 36;
        let mh = UI_H - 42;
        let cx = UI_W / 2;
        let warn_border = rgb565(255, 110, 45);
        let banner_bg = rgb565(75, 24, 20);
        let banner_txt = rgb565(255, 215, 70);

        self.ui_fill_rect(mx, my, mw, mh, ui.header_bg);
        self.ui_draw_rect(mx, my, mw, mh, warn_border);
        self.ui_draw_rect(mx + 1, my + 1, mw - 2, mh - 2, warn_border);

        self.ui_fill_rect(mx + 2, my + 2, mw - 4, 19, banner_bg);
        self.ui_draw_hline(mx + 2, mx + mw - 3, my + 21, warn_border);
        let title = "! CONTROLLER REQUIRED !";
        self.ui_draw_text(cx - (title.len() as i32) * 3, my + 8, title, banner_txt, 1, false);

        let reason = if input.is_cardputer_lite() {
            "CardputerZero Lite detected (no IMU)"
        } else {
            "No IMU sensor detected"
        };
        self.ui_draw_text(cx - (reason.len() as i32) * 3, my + 29, reason, ui.title, 1, false);

        let l1 = "A USB-C or Bluetooth controller";
        let l2 = "is required to fly StickZero.";
        self.ui_draw_text(cx - (l1.len() as i32) * 3, my + 45, l1, ui.label, 1, false);
        self.ui_draw_text(cx - (l2.len() as i32) * 3, my + 57, l2, ui.label, 1, false);

        let l3 = "Pair a BT gamepad / ELRS radio";
        let l4 = "or connect via USB-C Host mode.";
        self.ui_draw_text(cx - (l3.len() as i32) * 3, my + 74, l3, ui.tag, 1, false);
        self.ui_draw_text(cx - (l4.len() as i32) * 3, my + 86, l4, ui.tag, 1, false);

        self.ui_draw_hline(mx + 10, mx + mw - 11, my + 103, ui.muted);
        let footer = "[Ent/Esc] Continue | [Hold Esc] Exit";
        self.ui_draw_text(cx - (footer.len() as i32) * 3, my + 111, footer, ui.sel_label, 1, false);
    }

    /// First-time Bluetooth setup briefing modal explaining the best ExpressLRS Lua settings
    /// to prevent BLE queue buildup and progressive input lag on CardputerZero.
    pub fn render_bt_briefing(
        &mut self,
        cfg: &Config,
        input: &InputManager,
        from_controller: bool,
        hdmi_tag: Option<&str>,
        menu_time: f32,
    ) {
        if from_controller {
            self.render_controller_screen(cfg, input, 0, false, None, menu_time);
        } else {
            self.render_main_menu(cfg, 0, input, hdmi_tag, menu_time);
        }

        let ui = ui_colors(cfg.ui_theme);
        self.fill_rect_alpha(0, 0, self.w(), self.h(), ui.header_bg, 5);

        let mx = 8;
        let my = 7;
        let mw = UI_W - 16; // 304
        let mh = UI_H - 14; // 156
        let cx = UI_W / 2;

        let bt_cyan = rgb565(90, 205, 255);
        let banner_bg = blend_rgb565(ui.header_bg, bt_cyan, 2);

        self.ui_fill_rect(mx, my, mw, mh, ui.bg);
        self.ui_draw_rect(mx, my, mw, mh, bt_cyan);
        self.ui_draw_rect(mx + 1, my + 1, mw - 2, mh - 2, blend_rgb565(ui.bg, bt_cyan, 4));

        // Header banner
        self.ui_fill_rect(mx + 2, my + 2, mw - 4, 17, banner_bg);
        self.ui_fill_rect(mx + 2, my + 2, 3, 17, bt_cyan);
        self.ui_draw_hline(mx + 2, mx + mw - 3, my + 19, bt_cyan);
        self.ui_draw_text(mx + 9, my + 7, "ELRS BLUETOOTH BRIEFING", ui.title, 1, false);

        // Dynamic right pill: flags live high-rate / bursty BT traffic if currently detected
        let bt_stats = input.bt_link_stats();
        let (badge_txt, badge_col) = match bt_stats {
            Some(st) if st.is_rate_too_high() => (format!("NOW:{}Hz!", st.pkt_hz), ui.warn),
            Some(st) if st.is_bursty_lag() => ("LAG SPIKE".to_string(), ui.warn),
            _ if !cfg.bt_briefing_seen => ("1ST SETUP".to_string(), bt_cyan),
            _ => ("BLE GUIDE".to_string(), ui.tag),
        };
        let pill_w = (badge_txt.len() as i32) * 6 + 6;
        let pill_x = mx + mw - pill_w - 6;
        self.ui_fill_rect(pill_x, my + 5, pill_w, 11, ui.header_bg);
        self.ui_draw_rect(pill_x, my + 5, pill_w, 11, badge_col);
        self.ui_draw_text(pill_x + 3, my + 7, &badge_txt, badge_col, 1, false);

        // Alert lead explaining why high ELRS packet rates cause growing BLE lag
        let lead = match bt_stats {
            Some(st) if st.is_rate_too_high() => {
                format!("Radio at {}Hz floods BLE & builds lag!", st.pkt_hz)
            }
            Some(st) if st.is_bursty_lag() => {
                "BLE bursts detected! Drop to 50Hz / USB-C.".to_string()
            }
            _ => "High ELRS Hz floods CM0 BLE & causes lag!".to_string(),
        };
        self.ui_draw_text(cx - (lead.len() as i32) * 3, my + 24, &lead, ui.warn, 1, false);

        // Recommended ExpressLRS settings card
        let card_x = mx + 6;
        let card_y = my + 35;
        let card_w = mw - 12; // 292
        let card_h = 65;
        self.ui_fill_rect(card_x, card_y, card_w, card_h, ui.header_bg);
        self.ui_draw_rect(card_x, card_y, card_w, card_h, ui.muted);
        self.ui_fill_rect(card_x + 1, card_y + 1, card_w - 2, 12, blend_rgb565(ui.header_bg, ui.bg, 4));
        self.ui_draw_hline(card_x + 1, card_x + card_w - 2, card_y + 13, ui.muted);
        self.ui_draw_text(
            card_x + 6,
            card_y + 3,
            "RADIO: SYS -> Tools -> ExpressLRS",
            bt_cyan,
            1,
            false,
        );

        let rows: [(&str, &str, u16); 4] = [
            ("Packet Rate", "50Hz or 100Hz Full (no 250+Hz)", ui.ok),
            ("Switch Mode", "Wide/Hybrid @50 | 8ch @100HzF", ui.val),
            ("BLE Joystick", "Scroll down -> Enter to start", ui.val),
            ("Cardputer", if cfg.bt_wifi_autopause { "Auto Wi-Fi OFF in flight (ON)" } else { "Wi-Fi OFF (shared 2.4GHz chip)" }, ui.tag),
        ];
        for (i, &(k, v, vcol)) in rows.iter().enumerate() {
            let ry = card_y + 17 + (i as i32) * 12;
            if i == 0 {
                self.ui_fill_rect(card_x + 2, ry - 1, card_w - 4, 10, blend_rgb565(ui.header_bg, ui.ok, 1));
            }
            self.ui_draw_text(card_x + 6, ry, k, ui.label, 1, false);
            self.ui_draw_text(card_x + 84, ry, v, vcol, 1, false);
        }

        // Honest CM0 BLE hardware floor & USB-C zero-lag option
        let tip1 = "BLE floor on CM0 is ~20-35ms (7.5ms interval).";
        let tip2 = "Plug USB-C Host for ~1ms zero-lag stick input.";
        self.ui_draw_text(cx - (tip1.len() as i32) * 3, my + 106, tip1, ui.title, 1, false);
        self.ui_draw_text(cx - (tip2.len() as i32) * 3, my + 117, tip2, ui.muted, 1, false);

        // Footer bar
        self.ui_draw_hline(mx + 8, mx + mw - 9, my + 132, ui.muted);
        let footer = "[Ent/Esc] Got It! | Controller -> ELRS BT";
        self.ui_draw_text(cx - (footer.len() as i32) * 3, my + 139, footer, ui.sel_label, 1, false);
    }

    /// First-time IMU flight briefing modal showing CardputerZero BMI270 tilt controls
    /// and Fn-free keyboard bindings before taking off in IMU simplified mode.
    pub fn render_imu_briefing(
        &mut self,
        cfg: &Config,
        input: &InputManager,
        hdmi_tag: Option<&str>,
        menu_time: f32,
    ) {
        self.render_main_menu(cfg, 0, input, hdmi_tag, menu_time);

        let ui = ui_colors(cfg.ui_theme);
        self.fill_rect_alpha(0, 0, self.w(), self.h(), ui.header_bg, 5);

        let mx = 8;
        let my = 7;
        let mw = UI_W - 16; // 304
        let mh = UI_H - 14; // 156
        let cx = UI_W / 2;

        let imu_accent = rgb565(90, 225, 165);
        let banner_bg = blend_rgb565(ui.header_bg, imu_accent, 2);

        self.ui_fill_rect(mx, my, mw, mh, ui.bg);
        self.ui_draw_rect(mx, my, mw, mh, imu_accent);
        self.ui_draw_rect(mx + 1, my + 1, mw - 2, mh - 2, blend_rgb565(ui.bg, imu_accent, 4));

        // Header banner
        self.ui_fill_rect(mx + 2, my + 2, mw - 4, 17, banner_bg);
        self.ui_fill_rect(mx + 2, my + 2, 3, 17, imu_accent);
        self.ui_draw_hline(mx + 2, mx + mw - 3, my + 19, imu_accent);
        self.ui_draw_text(mx + 9, my + 7, "IMU FLIGHT BRIEFING", ui.title, 1, false);

        // Right pill
        let badge_txt = if !cfg.imu_briefing_seen { "1ST FLIGHT" } else { "IMU GUIDE" };
        let pill_w = (badge_txt.len() as i32) * 6 + 6;
        let pill_x = mx + mw - pill_w - 6;
        self.ui_fill_rect(pill_x, my + 5, pill_w, 11, ui.header_bg);
        self.ui_draw_rect(pill_x, my + 5, pill_w, 11, imu_accent);
        self.ui_draw_text(pill_x + 3, my + 7, badge_txt, imu_accent, 1, false);

        // Lead line
        let lead = "Tilt CardputerZero to fly! Auto-hover active.";
        self.ui_draw_text(cx - (lead.len() as i32) * 3, my + 23, lead, ui.ok, 1, false);

        // Controls & keybinds card
        let card_x = mx + 6;
        let card_y = my + 34;
        let card_w = mw - 12; // 292
        let card_h = 89;
        self.ui_fill_rect(card_x, card_y, card_w, card_h, ui.header_bg);
        self.ui_draw_rect(card_x, card_y, card_w, card_h, ui.muted);
        self.ui_fill_rect(card_x + 1, card_y + 1, card_w - 2, 12, blend_rgb565(ui.header_bg, ui.bg, 4));
        self.ui_draw_hline(card_x + 1, card_x + card_w - 2, card_y + 13, ui.muted);
        self.ui_draw_text(
            card_x + 6,
            card_y + 3,
            "IMU SIMPLIFIED CONTROLS (BMI270)",
            imu_accent,
            1,
            false,
        );

        let rows: [(&str, &str, u16); 6] = [
            ("Tilt Device", "Pitch / Roll + Bank-to-Turn", ui.ok),
            ("F / X (Up/Dn)", "Climb / Descend (Release=Hover)", ui.val),
            ("Z / C (Lt/Rt)", "Manual Yaw Left / Right", ui.val),
            ("Space", "Zero / Recenter IMU Level", ui.tag),
            ("Q / Tab / R / T", "Arm | Bench | Pack | Turtle", ui.val),
            ("Esc (Short)", "Pause Menu (Hold 0.7s = Exit)", ui.muted),
        ];
        for (i, &(k, v, vcol)) in rows.iter().enumerate() {
            let ry = card_y + 17 + (i as i32) * 12;
            if i == 0 {
                self.ui_fill_rect(card_x + 2, ry - 1, card_w - 4, 10, blend_rgb565(ui.header_bg, imu_accent, 1));
            }
            self.ui_draw_text(card_x + 6, ry, k, ui.label, 1, false);
            let vx = (card_x + 88).max(card_x + 10 + (k.len() as i32) * 6);
            self.ui_draw_text(vx, ry, v, vcol, 1, false);
        }

        // Optional keyboard-only flight toggle tip
        let tip = "Tip: Press [I] in flight for Keyboard-Only mode.";
        self.ui_draw_text(cx - (tip.len() as i32) * 3, my + 126, tip, ui.muted, 1, false);

        // Footer bar
        self.ui_draw_hline(mx + 8, mx + mw - 9, my + 137, ui.muted);
        let footer = "[Enter/Space/Esc] Zero IMU & Fly!";
        self.ui_draw_text(cx - (footer.len() as i32) * 3, my + 142, footer, ui.sel_label, 1, false);
    }

    pub fn render_drone_tuning_menu(&mut self, cfg: &Config, selected: usize, menu_time: f32) {
        let ui = ui_colors(cfg.ui_theme);
        self.render_menu_backdrop(cfg, menu_time, 5);

        let q_name: String = cfg.quad.name().chars().take(24).collect();
        let badge = format!("{q_name} | {}g", cfg.weight_g);
        self.draw_topbar("WORKBENCH", &badge, Some(ui.ok), ui);

        let rows: [(&str, String, Option<f32>); 15] = [
            ("Quad", cfg.quad.craft_name().to_string(), None),
            ("Brand", cfg.battery_pack.brand().name().to_string(), None),
            ("Battery", cfg.battery_pack.short_name().to_string(), None),
            ("Antenna", cfg.vtx_antenna.short_name().to_string(), None),
            ("VTX Power", cfg.vtx_power.name().to_string(), None),
            ("VTX Chan", cfg.vtx_channel.osd_tag().to_string(), None),
            ("Prop Wash", cfg.prop_wash.name().to_string(), None),
            ("Weight", format!("{}g", cfg.weight_g), Some(((cfg.weight_g as f32 - 15.0) / 1485.0).clamp(0.0, 1.0).sqrt())),
            ("Thrust", format!("{}g", cfg.thrust_g), Some(((cfg.thrust_g as f32 - 40.0) / 7960.0).clamp(0.0, 1.0).sqrt())),
            ("Air Drag", format!("{:.2}", cfg.air_drag as f32 / 100.0), Some(((cfg.air_drag as f32 - 5.0) / 95.0).clamp(0.0, 1.0))),
            ("Rotor Grip", format!("{:.2}", cfg.rotor_grip as f32 / 100.0), Some((cfg.rotor_grip as f32 / 100.0).clamp(0.0, 1.0))),
            ("Motor Lag", format!("{}ms", cfg.motor_lag_ms), Some(((cfg.motor_lag_ms as f32 - 5.0) / 40.0).clamp(0.0, 1.0))),
            ("Thr Mid", format!("{:.2}", cfg.thr_mid as f32 / 100.0), Some(((cfg.thr_mid as f32 - 20.0) / 50.0).clamp(0.0, 1.0))),
            ("Thr Expo", format!("{:.2}", cfg.thr_expo as f32 / 100.0), Some((cfg.thr_expo as f32 / 80.0).clamp(0.0, 1.0))),
            ("Reset", "[Enter] Stock".to_string(), None),
        ];

        let lx = 6;
        let ly = 24;
        let lw = 190;
        let lh = 128;
        self.ui_draw_panel(lx, ly, lw, lh, ui.bg, ui.muted, 7);

        const VISIBLE: usize = 7;
        let start = if selected >= VISIBLE {
            (selected + 1 - VISIBLE).min(rows.len() - VISIBLE)
        } else {
            0
        };

        for (slot, i) in (start..(start + VISIBLE).min(rows.len())).enumerate() {
            let (k, ref v, frac) = rows[i];
            let ry = ly + 5 + (slot as i32) * 17;
            let is_sel = i == selected;
            if is_sel {
                self.ui_fill_rect(lx + 3, ry - 2, lw - 11, 15, ui.sel_bg);
                self.ui_draw_rect(lx + 3, ry - 2, lw - 11, 15, ui.sel_border);
                self.ui_fill_rect(lx + 3, ry - 2, 3, 15, ui.header_line);
            }
            let kcol = if is_sel { ui.sel_label } else { ui.label };
            let vcol = if is_sel { ui.sel_val } else { ui.val };
            self.ui_draw_text(lx + 9, ry + 2, k, kcol, 1, false);

            if let Some(f) = frac {
                self.draw_slider_bar(lx + 78, ry + 2, 54, 7, f, if is_sel { ui.ok } else { ui.tag }, ui, is_sel);
                self.ui_draw_text(lx + 137, ry + 2, v, vcol, 1, false);
            } else if i == 3 {
                // Give long FPV antenna names generous width without crowding the scrollbar
                let disp = if is_sel { format!("<{v}>") } else { v.clone() };
                self.ui_draw_text(lx + 62, ry + 2, &disp, vcol, 1, false);
            } else {
                let disp = if is_sel && i < 14 { format!("< {v} >") } else { v.clone() };
                self.ui_draw_text(lx + 78, ry + 2, &disp, vcol, 1, false);
            }
        }

        let sb_x = lx + lw - 5;
        let sb_y = ly + 5;
        let sb_h = lh - 10;
        self.ui_fill_rect(sb_x, sb_y, 2, sb_h, ui.header_bg);
        let thumb_h = ((sb_h * VISIBLE as i32) / rows.len() as i32).max(12);
        let thumb_y = sb_y + ((sb_h - thumb_h) * start as i32) / (rows.len() - VISIBLE).max(1) as i32;
        self.ui_fill_rect(sb_x, thumb_y, 2, thumb_h, ui.tag);

        let rx = 202;
        let ry = 24;
        let rw = 112;
        let rh = 128;
        self.ui_draw_panel(rx, ry, rw, rh, ui.header_bg, ui.muted, 7);
        self.ui_draw_text(rx + 6, ry + 5, "TELEMETRY", ui.tag, 1, false);
        if cfg.camera_profile.is_hdzero_feed(cfg.quad) {
            self.ui_draw_text(rx + rw - 41, ry + 5, "HDZERO", rgb565(85, 235, 255), 1, false);
        }

        let twr = cfg.effective_twr();
        let hover_pct = ((1.0 / twr.max(1.0)) * 100.0).round().clamp(10.0, 95.0) as u8;
        let twr_s = format!("TWR  {:.2}:1", twr);
        let twr_col = if twr >= 5.0 { ui.ok } else if twr >= 2.8 { ui.tag } else { ui.warn };
        self.ui_draw_text(rx + 6, ry + 16, &twr_s, ui.title, 1, false);
        self.draw_slider_bar(rx + 6, ry + 26, rw - 12, 5, (twr / 9.0).clamp(0.0, 1.0), twr_col, ui, false);

        let auw_s = format!("AUW {}g", cfg.weight_g);
        let hov_s = format!("HOV {}%", hover_pct);
        self.ui_draw_text(rx + 6, ry + 35, &auw_s, ui.label, 1, false);
        self.ui_draw_text(rx + 62, ry + 35, &hov_s, ui.val, 1, false);

        let vtx_raw = format!("VTX {} {}", cfg.vtx_power.osd_tag().trim(), cfg.vtx_channel.short_tag());
        let vtx_s: String = vtx_raw.chars().take(16).collect();
        self.ui_draw_text(rx + 6, ry + 45, &vtx_s, ui.sel_border, 1, false);

        let ant_s = cfg.vtx_antenna.telemetry_tag();
        let ant_col = if cfg.vtx_antenna.is_cp() { ui.ok } else { ui.muted };
        self.ui_draw_text(rx + 6, ry + 54, ant_s, ant_col, 1, false);

        self.ui_draw_hline(rx + 4, rx + rw - 5, ry + 64, ui.muted);
        if selected == 1 || selected == 2 {
            let brand = cfg.battery_pack.brand();
            let qparams = cfg.quad.params();
            self.ui_draw_text(rx + 6, ry + 67, brand.card_header(), ui.tag, 1, false);
            for (idx, &pack) in brand.packs().iter().enumerate() {
                let py = ry + 79 + (idx as i32) * 12;
                let active = pack == cfg.battery_pack;
                let compat = pack.is_compatible(cfg.quad);
                if active {
                    self.ui_fill_rect(rx + 4, py - 1, rw - 8, 10, ui.sel_bg);
                    self.ui_fill_rect(rx + 4, py - 1, 2, 10, ui.sel_border);
                }
                let lbl_col = if !compat {
                    ui.muted
                } else if active {
                    ui.sel_label
                } else {
                    ui.label
                };
                self.ui_draw_text(rx + 8, py, pack.pack_label(), lbl_col, 1, false);

                let (spec, spec_col) = if !compat {
                    ("75mm".to_string(), ui.muted)
                } else if pack == BatteryPack::Off {
                    ("NoSag".to_string(), if active { ui.sel_val } else { ui.val })
                } else {
                    let (_, g, _) = pack.specs(&qparams);
                    let s = if g >= 100.0 {
                        format!("{g:.0}g")
                    } else {
                        format!("{g:.1}g")
                    };
                    (s, if active { ui.ok } else { ui.val })
                };
                self.ui_draw_text(
                    rx + rw - 5 - (spec.len() as i32) * 6,
                    py,
                    &spec,
                    spec_col,
                    1,
                    false,
                );
            }
            let chem = if cfg.battery_pack.is_lihv() {
                "4.35V 1S LiHV"
            } else if cfg.battery_pack == BatteryPack::Stock {
                "4.20V Stock"
            } else {
                "Infinite Sim"
            };
            self.ui_draw_text(rx + 6, ry + 116, chem, ui.muted, 1, false);
        } else {
            self.ui_draw_text(rx + 6, ry + 68, "THR CURVE", ui.tag, 1, false);
            self.draw_throttle_curve(rx + 6, ry + 78, rw - 12, 44, cfg, ui);
        }

        self.draw_footer("[F/X] Row | [Z/C] Tune | [Esc] Save", None, ui);
    }

    pub fn render_pause_menu(&mut self, cfg: &Config, quad: &QuadState, selected: usize) {
        let ui = ui_colors(cfg.ui_theme);
        self.fill_rect_alpha(0, 0, self.w(), self.h(), ui.header_bg, 4);

        let mx = 52;
        let my = 15;
        let mw = 216;
        let mh = 132;
        self.ui_draw_panel(mx, my, mw, mh, ui.bg, ui.sel_border, 7);
        self.ui_fill_rect(mx + 1, my + 1, mw - 2, 20, ui.header_bg);
        self.ui_fill_rect(mx + 1, my + 1, 3, 20, ui.header_line);
        self.ui_draw_hline(mx + 1, mx + mw - 2, my + 21, ui.header_line);
        self.ui_draw_text(mx + 8, my + 4, "PAUSED", ui.title, 2, false);

        let mins = (quad.flight_time as u32) / 60;
        let secs = (quad.flight_time as u32) % 60;
        let telem = format!("{:02}:{:02} {:.2}V", mins, secs, quad.cell_voltage);
        self.ui_draw_text(mx + mw - (telem.len() as i32) * 6 - 6, my + 7, &telem, ui.tag, 1, false);

        let items = [
            "RESUME FLIGHT",
            "RESTART RUN",
            "WATCH REPLAY",
            "DRONE WORKBENCH",
            "SETTINGS",
            "MAIN MENU",
        ];
        for (i, label) in items.iter().enumerate() {
            let y = my + 26 + (i as i32) * 17;
            let is_sel = i == selected;
            if is_sel {
                self.ui_fill_rect(mx + 10, y - 1, mw - 20, 14, ui.sel_bg);
                self.ui_draw_rect(mx + 10, y - 1, mw - 20, 14, ui.sel_border);
                self.ui_fill_rect(mx + 10, y - 1, 3, 14, ui.ok);
            } else {
                self.ui_fill_rect(mx + 10, y - 1, mw - 20, 14, ui.header_bg);
            }
            let col = if is_sel { ui.sel_label } else { ui.label };
            self.ui_draw_text(mx + 20, y + 2, label, col, 1, false);
        }

        self.draw_footer("[Esc] Resume | [R] Restart | [Ent] Go", None, ui);
    }

    #[allow(clippy::too_many_arguments)]
    pub fn render_settings_menu(
        &mut self,
        cfg: &Config,
        tab: SettingsTab,
        row: usize,
        focus_tabs: bool,
        rate_axis: RateAxisTab,
        rate_edit: Option<&str>,
        imu_mode: bool,
        hdmi_tag: Option<&str>,
        menu_time: f32,
    ) {
        let ui = ui_colors(cfg.ui_theme);
        let dim = if tab == SettingsTab::System && !focus_tabs && row == 1 { 2 } else { 5 };
        self.render_menu_backdrop(cfg, menu_time, dim);

        let right_badge = match hdmi_tag {
            Some(tag) => format!("HDMI {tag}"),
            None => tab.label().to_string(),
        };
        self.draw_topbar("SETTINGS", &right_badge, None, ui);

        // --- Horizontal Category Tab Strip ---
        let tab_y = 23;
        let tab_h = 15;
        let tab_w = 60;
        for (i, t) in SettingsTab::ALL.iter().enumerate() {
            let tx = 6 + (i as i32) * (tab_w + 2);
            let active = *t == tab;
            let bg = if active { ui.sel_bg } else { ui.header_bg };
            let border = if active && focus_tabs {
                ui.sel_border
            } else if active {
                ui.header_line
            } else {
                ui.muted
            };
            self.ui_draw_panel(tx, tab_y, tab_w, tab_h, bg, border, 7);
            if active {
                self.ui_fill_rect(tx + 1, tab_y + tab_h - 2, tab_w - 2, 2, if focus_tabs { ui.sel_border } else { ui.header_line });
            }
            let lbl = if active && focus_tabs {
                format!("<{}>", t.label())
            } else {
                t.label().to_string()
            };
            let lx = tx + (tab_w - (lbl.len() as i32) * 6) / 2;
            let lcol = if active { ui.title } else { ui.muted };
            self.ui_draw_text(lx, tab_y + 4, &lbl, lcol, 1, false);
        }

        // --- Tab Content ---
        match tab {
            SettingsTab::Flight => {
                self.ui_draw_panel(6, 42, UI_W - 12, 82, ui.bg, ui.muted, 7);
                let flight_mode_val = if imu_mode {
                    "IMU MODE (Locked)".to_string()
                } else {
                    cfg.flight_mode.name().to_string()
                };
                let rows: [(&str, String, &str, bool); 6] = [
                    ("Game Mode", cfg.game_mode.name().to_string(), "Race: timed gate laps | Freestyle: trick combos", false),
                    ("Timed Laps", race_laps_label(cfg.race_laps), "Laps per Time Trial race (default 3)", false),
                    ("AI Bots", cfg.bot_difficulty.name().to_string(), "2 drone clones: race track or random freestyle", false),
                    ("Flight Mode", flight_mode_val, if imu_mode { "Locked to IMU Mode ([I] in flight for KB)" } else { "ACRO: manual | HORIZ: level+flip | ANGLE: 45d cap" }, imu_mode),
                    ("Stick Mode", cfg.stick_mode.name().to_string(), "Mode 2: Thr left, Pit right | Mode 1: Thr right", false),
                    ("Throttle Mode", cfg.throttle_mode.name().to_string(), "RC Full: 0-100% stick | Gamepad: spring-centered", false),
                ];
                const VISIBLE: usize = 4;
                let total = rows.len();
                let start = if !focus_tabs && row >= VISIBLE {
                    (row + 1 - VISIBLE).min(total - VISIBLE)
                } else {
                    0
                };
                for (slot, i) in (start..(start + VISIBLE).min(total)).enumerate() {
                    let (k, ref v, _, locked) = rows[i];
                    let y = 47 + (slot as i32) * 18;
                    let is_sel = !focus_tabs && i == row;
                    if is_sel {
                        self.ui_fill_rect(10, y - 2, UI_W - 24, 15, ui.sel_bg);
                        self.ui_draw_rect(10, y - 2, UI_W - 24, 15, ui.sel_border);
                        self.ui_fill_rect(10, y - 2, 3, 15, ui.header_line);
                    }
                    let kcol = if locked { ui.muted } else if is_sel { ui.sel_label } else { ui.label };
                    let vcol = if locked { ui.muted } else if is_sel { ui.sel_val } else { ui.val };
                    self.ui_draw_text(18, y + 2, k, kcol, 1, false);
                    let disp = if is_sel && !locked { format!("< {v} >") } else { v.clone() };
                    self.ui_draw_text(132, y + 2, &disp, vcol, 1, false);
                }
                // Sleek 2px scrollbar thumb matching System & OSD tabs
                let sb_x = UI_W - 11;
                let sb_y = 46;
                let sb_h = 74;
                self.ui_fill_rect(sb_x, sb_y, 2, sb_h, ui.header_bg);
                let thumb_h = ((sb_h * VISIBLE as i32) / total as i32).max(16);
                let thumb_y = sb_y + ((sb_h - thumb_h) * start as i32) / (total - VISIBLE).max(1) as i32;
                self.ui_fill_rect(sb_x, thumb_y, 2, thumb_h, ui.tag);

                self.ui_draw_panel(6, 128, UI_W - 12, 24, ui.header_bg, ui.muted, 7);
                let desc = if focus_tabs {
                    "Game mode, timed laps, AI bots & stick layout"
                } else {
                    rows[row.min(rows.len() - 1)].2
                };
                let desc_trim: String = desc.chars().take(50).collect();
                self.ui_draw_text(12, 136, &desc_trim, ui.tag, 1, false);
            }
            SettingsTab::Rates => {
                let lx = 6;
                let lw = 178;

                // Row 0: Per-axis sub-tab bar (ALL | ROLL | PITCH | YAW)
                let sub_y = 41;
                let sub_h = 14;
                let sub_w = 43; // 4 * 43 + 3 * 2 = 178
                let axis_row_focused = !focus_tabs && row == 0;
                for (i, ax) in RateAxisTab::ALL.iter().enumerate() {
                    let sx = lx + (i as i32) * (sub_w + 2);
                    let active = *ax == rate_axis;
                    let ax_col = Self::rate_axis_color(*ax, ui);
                    let bg = if active {
                        blend_rgb565(ui.sel_bg, ax_col, 2)
                    } else {
                        ui.header_bg
                    };
                    let border = if active && axis_row_focused {
                        ui.sel_border
                    } else if active {
                        ax_col
                    } else if axis_row_focused {
                        blend_rgb565(ui.header_bg, ui.muted, 5)
                    } else {
                        ui.muted
                    };
                    self.ui_draw_panel(sx, sub_y, sub_w, sub_h, bg, border, 7);
                    if active {
                        self.ui_fill_rect(sx + 1, sub_y + sub_h - 2, sub_w - 2, 2, ax_col);
                    }
                    let lbl = ax.label();
                    let tx = sx + (sub_w - (lbl.len() as i32) * 6) / 2;
                    let tcol = if active { ui.title } else { ui.muted };
                    self.ui_draw_text(tx, sub_y + 3, lbl, tcol, 1, false);
                }

                // Editor panel below sub-tabs: Rows 1..=4 (Preset, Center, Max Rate, Expo)
                let py = 57;
                let ph = 96;
                let active_col = Self::rate_axis_color(rate_axis, ui);
                self.ui_draw_panel(lx, py, lw, ph, ui.bg, ui.muted, 7);

                let ar = cfg.rates_for_tab(rate_axis);

                // Row 1: Preset selector (applies to selected axis tab)
                {
                    let ry = py + 3; // 60..75
                    let is_sel = !focus_tabs && row == 1;
                    if is_sel {
                        self.ui_fill_rect(lx + 4, ry, lw - 8, 15, ui.sel_bg);
                        self.ui_draw_rect(lx + 4, ry, lw - 8, 15, ui.sel_border);
                        self.ui_fill_rect(lx + 4, ry, 3, 15, active_col);
                    }
                    let kcol = if is_sel { ui.sel_label } else { ui.label };
                    let vcol = if is_sel { ui.sel_val } else { ui.val };
                    self.ui_draw_text(lx + 10, ry + 4, "Preset", kcol, 1, false);
                    let pname = cfg.rates.name();
                    let disp = if is_sel { format!("< {pname} >") } else { pname.to_string() };
                    self.ui_draw_text(lx + lw - (disp.len() as i32) * 6 - 7, ry + 4, &disp, vcol, 1, false);
                }

                // Rows 2..=4: Center / Max Rate / Expo (+-10 step or manual typed entry)
                let center_span = (AxisRates::CENTER_MAX - AxisRates::CENTER_MIN) as f32;
                let max_span = (AxisRates::MAX_MAX - AxisRates::MAX_MIN) as f32;
                let fields: [(&str, RateField, String, f32); 3] = [
                    (
                        "Center",
                        RateField::Center,
                        if cfg.rate_field_mixed_on_all(rate_axis, RateField::Center) {
                            format!("MIX {}", ar.center)
                        } else {
                            format!("{} d/s", ar.center)
                        },
                        ((ar.center.saturating_sub(AxisRates::CENTER_MIN) as f32) / center_span).clamp(0.0, 1.0),
                    ),
                    (
                        "Max Rate",
                        RateField::Max,
                        if cfg.rate_field_mixed_on_all(rate_axis, RateField::Max) {
                            format!("MIX {}", ar.max)
                        } else {
                            format!("{} d/s", ar.max)
                        },
                        ((ar.max.saturating_sub(AxisRates::MAX_MIN) as f32) / max_span).clamp(0.0, 1.0),
                    ),
                    (
                        "Expo",
                        RateField::Expo,
                        if cfg.rate_field_mixed_on_all(rate_axis, RateField::Expo) {
                            format!("MIX {:.2}", ar.expo as f32 / 100.0)
                        } else {
                            format!("{:.2}", ar.expo as f32 / 100.0)
                        },
                        (ar.expo as f32 / AxisRates::EXPO_MAX as f32).clamp(0.0, 1.0),
                    ),
                ];

                for (slot, (k, _field, val_txt, frac)) in fields.iter().enumerate() {
                    let row_idx = slot + 2;
                    let ry = py + 20 + (slot as i32) * 25; // 77, 102, 127
                    let is_sel = !focus_tabs && row == row_idx;
                    let is_typing = is_sel && rate_edit.is_some();
                    if is_sel {
                        self.ui_fill_rect(lx + 4, ry, lw - 8, 23, ui.sel_bg);
                        self.ui_draw_rect(
                            lx + 4,
                            ry,
                            lw - 8,
                            23,
                            if is_typing { active_col } else { ui.sel_border },
                        );
                        self.ui_fill_rect(lx + 4, ry, 3, 23, active_col);
                    }
                    let kcol = if is_sel { ui.sel_label } else { ui.label };
                    let vcol = if is_sel { ui.sel_val } else { ui.val };
                    self.ui_draw_text(lx + 10, ry + 2, k, kcol, 1, false);

                    if let Some(buf) = rate_edit.filter(|_| is_sel) {
                        // Highlighted inline numeric entry box with pulsing cursor
                        let bx = lx + lw - 65;
                        let by = ry + 1;
                        let bw = 58;
                        let bh = 10;
                        self.ui_fill_rect(bx, by, bw, bh, ui.bg);
                        self.ui_draw_rect(bx, by, bw, bh, active_col);
                        let shown: String = buf.chars().take(6).collect();
                        let tx = bx + 4;
                        self.ui_draw_text(tx, by + 1, &shown, ui.title, 1, false);
                        let cur_x = tx + (shown.len() as i32) * 6;
                        let pulse_on = ((menu_time * 3.0) as i32) % 2 == 0;
                        let cur_col = if pulse_on { active_col } else { ui.title };
                        if cur_x + 4 < bx + bw {
                            self.ui_draw_text(cur_x, by + 1, "_", cur_col, 1, false);
                        }
                    } else {
                        self.ui_draw_text(
                            lx + lw - (val_txt.len() as i32) * 6 - 7,
                            ry + 2,
                            val_txt,
                            vcol,
                            1,
                            false,
                        );
                    }

                    self.draw_slider_bar(
                        lx + 10,
                        ry + 13,
                        lw - 20,
                        6,
                        *frac,
                        if is_sel { active_col } else { ui.tag },
                        ui,
                        is_sel && !is_typing,
                    );
                }

                self.draw_rates_curve(190, 41, 124, 112, cfg, rate_axis, ui);
            }
            SettingsTab::Camera => {
                let lx = 6;
                let lw = 190;
                self.ui_draw_panel(lx, 42, lw, 110, ui.bg, ui.muted, 7);

                let fx_label = if cfg.camera_profile.is_hdzero_feed(cfg.quad) {
                    "HDZero FX"
                } else {
                    "Analog FX"
                };
                let labels = ["Cam Tilt", "FOV", "Cam Lens", fx_label, "VTX Ch Sim", "VTX Chan"];
                for (i, k) in labels.iter().enumerate() {
                    let y = 46 + (i as i32) * 17;
                    let is_sel = !focus_tabs && i == row;
                    if is_sel {
                        self.ui_fill_rect(lx + 4, y - 1, lw - 8, 15, ui.sel_bg);
                        self.ui_draw_rect(lx + 4, y - 1, lw - 8, 15, ui.sel_border);
                        self.ui_fill_rect(lx + 4, y - 1, 3, 15, ui.header_line);
                    }
                    let kcol = if is_sel { ui.sel_label } else { ui.label };
                    let vcol = if is_sel { ui.sel_val } else { ui.val };
                    self.ui_draw_text(lx + 10, y + 3, k, kcol, 1, false);

                    match i {
                        0 => {
                            let f = (cfg.camera_tilt_deg as f32 / 50.0).clamp(0.0, 1.0);
                            self.draw_slider_bar(lx + 72, y + 3, 72, 7, f, if is_sel { ui.ok } else { ui.tag }, ui, is_sel);
                            let v = format!("{}d", cfg.camera_tilt_deg);
                            self.ui_draw_text(lx + 150, y + 3, &v, vcol, 1, false);
                        }
                        1 => {
                            let s = FovPreset::nearest(cfg.fov_deg).name();
                            let disp = if is_sel { format!("<{s}>") } else { s.to_string() };
                            self.ui_draw_text(lx + lw - (disp.len() as i32) * 6 - 8, y + 3, &disp, vcol, 1, false);
                        }
                        2 => {
                            let s = cfg.camera_profile.name();
                            let disp = if is_sel { format!("<{s}>") } else { s.to_string() };
                            self.ui_draw_text(lx + lw - (disp.len() as i32) * 6 - 8, y + 3, &disp, vcol, 1, false);
                        }
                        3 => {
                            self.draw_toggle_pill(lx + 146, y + 1, cfg.analog_filter, ui, is_sel);
                        }
                        4 => {
                            self.draw_toggle_pill(lx + 146, y + 1, cfg.vtx_channel_sim, ui, is_sel);
                        }
                        _ => {
                            let s = cfg.vtx_channel.osd_tag();
                            let disp = if is_sel { format!("<{s}>") } else { s.to_string() };
                            self.ui_draw_text(lx + lw - (disp.len() as i32) * 6 - 8, y + 3, &disp, vcol, 1, false);
                        }
                    }
                }

                let show_rf_panel = !focus_tabs && row >= 4;
                self.draw_camera_preview(202, 42, 112, 110, cfg, show_rf_panel, ui);
            }
            SettingsTab::Osd => {
                self.ui_draw_panel(6, 42, UI_W - 12, 110, ui.bg, ui.muted, 7);
                let master_hint = if cfg.camera_profile.is_hdzero_feed(cfg.quad) {
                    "HDZero + BF HUD"
                } else {
                    "Master HUD"
                };
                let items: [(&str, &str); 13] = [
                    ("OSD", master_hint),
                    ("Crosshair", "Center aim"),
                    ("Flight Mode", "Mode & score"),
                    ("Timer", "Flight / lap"),
                    ("Throttle %", "Top-right %"),
                    ("Battery", "Volts & mAh"),
                    ("Temperature", "Core/VTX degC"),
                    ("VTX Channel", "Band & MHz"),
                    ("Craft/Speed", "Name, KPH, M"),
                    ("Warnings", "Alerts/popups"),
                    ("Bot Names", "Rival B1/B2"),
                    ("Stick OSD", "Bottom corners"),
                    ("Debug OSD", "FPS & ms"),
                ];
                const VISIBLE: usize = 7;
                let total = items.len();
                let start = if !focus_tabs && row >= VISIBLE {
                    (row + 1 - VISIBLE).min(total - VISIBLE)
                } else {
                    0
                };
                for (slot, i) in (start..(start + VISIBLE).min(total)).enumerate() {
                    let (k, hint) = items[i];
                    let y = 46 + (slot as i32) * 15;
                    let is_sel = !focus_tabs && i == row;
                    let dimmed = i > 0 && !cfg.osd_enabled;
                    if is_sel {
                        self.ui_fill_rect(10, y - 1, UI_W - 24, 13, ui.sel_bg);
                        self.ui_draw_rect(10, y - 1, UI_W - 24, 13, ui.sel_border);
                        self.ui_fill_rect(10, y - 1, 3, 13, ui.header_line);
                    }
                    let kcol = if dimmed && !is_sel { ui.muted } else if is_sel { ui.sel_label } else { ui.label };
                    let vcol = if dimmed && !is_sel { ui.muted } else if is_sel { ui.sel_val } else { ui.val };
                    self.ui_draw_text(18, y + 2, k, kcol, 1, false);

                    match i {
                        0 => self.draw_toggle_pill(116, y, cfg.osd_enabled, ui, is_sel),
                        1 => self.draw_toggle_pill(116, y, cfg.osd_crosshair, ui, is_sel),
                        2 => self.draw_toggle_pill(116, y, cfg.osd_mode_score, ui, is_sel),
                        3 => self.draw_toggle_pill(116, y, cfg.osd_timer, ui, is_sel),
                        4 => self.draw_toggle_pill(116, y, cfg.osd_throttle, ui, is_sel),
                        5 => self.draw_toggle_pill(116, y, cfg.osd_battery, ui, is_sel),
                        6 => self.draw_toggle_pill(116, y, cfg.osd_temp, ui, is_sel),
                        7 => self.draw_toggle_pill(116, y, cfg.osd_vtx_channel, ui, is_sel),
                        8 => self.draw_toggle_pill(116, y, cfg.osd_craft_speed, ui, is_sel),
                        9 => self.draw_toggle_pill(116, y, cfg.osd_warnings, ui, is_sel),
                        10 => self.draw_toggle_pill(116, y, cfg.osd_bot_names, ui, is_sel),
                        11 => {
                            let s = cfg.stick_overlay.name();
                            let d = if is_sel { format!("<{s}>") } else { s.to_string() };
                            self.ui_draw_text(116, y + 2, &d, vcol, 1, false);
                        }
                        _ => self.draw_toggle_pill(116, y, cfg.debug_osd, ui, is_sel),
                    }
                    let hcol = if dimmed { ui.muted } else if i == 0 && !cfg.osd_enabled { ui.warn } else { ui.muted };
                    let htext = if i == 0 && !cfg.osd_enabled { "All OSD hidden" } else { hint };
                    self.ui_draw_text(168, y + 2, htext, hcol, 1, false);
                }
                let sb_x = UI_W - 11;
                let sb_y = 46;
                let sb_h = 102;
                self.ui_fill_rect(sb_x, sb_y, 2, sb_h, ui.header_bg);
                let thumb_h = ((sb_h * VISIBLE as i32) / total as i32).max(16);
                let thumb_y = sb_y + ((sb_h - thumb_h) * start as i32) / (total - VISIBLE).max(1) as i32;
                self.ui_fill_rect(sb_x, thumb_y, 2, thumb_h, ui.tag);
            }
            SettingsTab::System => {
                let panel_alpha = if !focus_tabs && row == 1 { 5 } else { 7 };
                self.ui_draw_panel(6, 42, UI_W - 12, 110, ui.bg, ui.muted, panel_alpha);
                let display_val = match (cfg.display_output, hdmi_tag) {
                    (DisplayOutput::Auto, Some(tag)) => format!("Auto [{tag}]"),
                    (DisplayOutput::Auto, None) => "Auto [LCD]".to_string(),
                    (DisplayOutput::HdmiOnly, Some(tag)) => format!("HDMI [{tag}]"),
                    (DisplayOutput::HdmiOnly, None) => "HDMI Only [No HDMI]".to_string(),
                    (DisplayOutput::LcdOnly, _) => "LCD Only".to_string(),
                };
                let labels = [
                    "UI Theme",
                    "Gfx Style",
                    "Gfx Detail",
                    "Sky Detail",
                    "Sound",
                    "Display",
                    "HDMI Mode",
                    "HDMI Res",
                    "LCD on HDMI",
                    "Wi-Fi",
                    "BT Auto-WiFi",
                    "Auto DVR",
                    "OLED Care",
                ];
                const VISIBLE: usize = 7;
                let total = labels.len();
                let start = if !focus_tabs && row >= VISIBLE {
                    (row + 1 - VISIBLE).min(total - VISIBLE)
                } else {
                    0
                };
                for (slot, i) in (start..(start + VISIBLE).min(total)).enumerate() {
                    let k = labels[i];
                    let y = 46 + (slot as i32) * 15;
                    let is_sel = !focus_tabs && i == row;
                    if is_sel {
                        self.ui_fill_rect(10, y - 1, UI_W - 24, 13, ui.sel_bg);
                        self.ui_draw_rect(10, y - 1, UI_W - 24, 13, ui.sel_border);
                        self.ui_fill_rect(10, y - 1, 3, 13, ui.header_line);
                    }
                    let kcol = if is_sel { ui.sel_label } else { ui.label };
                    let vcol = if is_sel { ui.sel_val } else { ui.val };
                    self.ui_draw_text(18, y + 2, k, kcol, 1, false);

                    match i {
                        0 => {
                            let s = cfg.ui_theme.name();
                            let d = if is_sel { format!("< {s} >") } else { s.to_string() };
                            self.ui_draw_text(120, y + 2, &d, vcol, 1, false);
                            if cfg.ui_theme == UiTheme::OledBlack {
                                self.ui_draw_text(224, y + 2, "True #000", ui.tag, 1, false);
                            }
                        }
                        1 => {
                            let s = cfg.render_style.name();
                            let d = if is_sel { format!("< {s} >") } else { s.to_string() };
                            self.ui_draw_text(120, y + 2, &d, vcol, 1, false);
                            self.ui_draw_text(224, y + 2, cfg.render_style.hint(), ui.tag, 1, false);
                        }
                        2 => {
                            let s = if cfg.detail_high { "High" } else { "Low" };
                            let d = if is_sel { format!("< {s} >") } else { s.to_string() };
                            self.ui_draw_text(120, y + 2, &d, vcol, 1, false);
                            let h = if cfg.detail_high { "Shadows/Grid" } else { "Fast flat" };
                            self.ui_draw_text(224, y + 2, h, ui.muted, 1, false);
                        }
                        3 => {
                            self.draw_toggle_pill(120, y, cfg.sky_detail, ui, is_sel);
                            self.ui_draw_text(162, y + 2, "Clouds/Sun", ui.muted, 1, false);
                        }
                        4 => {
                            self.draw_toggle_pill(120, y, cfg.sound_on, ui, is_sel);
                            self.ui_draw_text(162, y + 2, "Drone Audio", ui.muted, 1, false);
                        }
                        5 => {
                            let d = if is_sel { format!("< {display_val} >") } else { display_val.clone() };
                            self.ui_draw_text(120, y + 2, &d, vcol, 1, false);
                        }
                        6 => {
                            let s = cfg.hdmi_output_mode.name();
                            let d = if is_sel { format!("< {s} >") } else { s.to_string() };
                            self.ui_draw_text(120, y + 2, &d, vcol, 1, false);
                            self.ui_draw_text(240, y + 2, "1080p/720p", ui.muted, 1, false);
                        }
                        7 => {
                            let s = cfg.hdmi_resolution.name();
                            let d = if is_sel { format!("< {s} >") } else { s.to_string() };
                            self.ui_draw_text(120, y + 2, &d, vcol, 1, false);
                            self.ui_draw_text(240, y + 2, "Auto 60FPS", ui.muted, 1, false);
                        }
                        8 => {
                            let s = cfg.hdmi_lcd_backlight.name();
                            let d = if is_sel { format!("< {s} >") } else { s.to_string() };
                            self.ui_draw_text(120, y + 2, &d, vcol, 1, false);
                            self.ui_draw_text(224, y + 2, "Saves SPI/Bat", ui.muted, 1, false);
                        }
                        9 => {
                            let w = self.wifi_ui;
                            match w.state {
                                None => self.ui_draw_text(120, y + 2, "N/A", ui.muted, 1, false),
                                Some(on) => self.draw_toggle_pill(120, y, on, ui, is_sel),
                            }
                            let (hint, hcol) = match w.state {
                                None => ("No Wi-Fi radio", ui.muted),
                                _ if w.busy => ("Switching...", ui.tag),
                                Some(false) if w.auto_paused => ("Paused for BT", ui.tag),
                                Some(false) => ("BT lag-free", ui.ok),
                                Some(true) => ("Can lag BT", ui.warn),
                            };
                            self.ui_draw_text(162, y + 2, hint, hcol, 1, false);
                        }
                        10 => {
                            self.draw_toggle_pill(120, y, cfg.bt_wifi_autopause, ui, is_sel);
                            self.ui_draw_text(162, y + 2, "Off in BT flight", ui.muted, 1, false);
                        }
                        11 => {
                            self.draw_toggle_pill(120, y, cfg.auto_dvr, ui, is_sel);
                            self.ui_draw_text(162, y + 2, "Bg Replay Rec", ui.muted, 1, false);
                        }
                        _ => {
                            let s = cfg.oled_care.name();
                            let d = if is_sel { format!("< {s} >") } else { s.to_string() };
                            self.ui_draw_text(120, y + 2, &d, vcol, 1, false);
                            self.ui_draw_text(218, y + 2, cfg.oled_care.hint(), ui.tag, 1, false);
                        }
                    }
                }
                // Sleek 2px scrollbar thumb matching Drone Workbench
                let sb_x = UI_W - 11;
                let sb_y = 46;
                let sb_h = 102;
                self.ui_fill_rect(sb_x, sb_y, 2, sb_h, ui.header_bg);
                let thumb_h = ((sb_h * VISIBLE as i32) / total as i32).max(16);
                let thumb_y = sb_y + ((sb_h - thumb_h) * start as i32) / (total - VISIBLE).max(1) as i32;
                self.ui_fill_rect(sb_x, thumb_y, 2, thumb_h, ui.tag);
            }
        }

        let footer = if tab == SettingsTab::Rates && rate_edit.is_some() {
            "[0-9/Bksp] Edit | [Ent] Set | [Esc] Cancel"
        } else if focus_tabs {
            "[Z/C/Tab] Tab | [Ent/X] Open | [Esc] Back"
        } else if tab == SettingsTab::Rates && row == 0 {
            "[F/X] Row | [Z/C] Axis | [Esc] Tabs"
        } else if tab == SettingsTab::Rates && row >= 2 {
            "[F/X] Row | [Z/C] +-10 | [0-9] Type"
        } else {
            "[F/X] Row | [Z/C/Ent] Set | [Esc] Tabs"
        };
        self.draw_footer(footer, None, ui);
    }

    /// Static status card drawn once on the built-in 1.9" LCD when `HDMI Only` mode is active.
    pub fn render_hdmi_lcd_notice(&mut self, cfg: &Config, hdmi_info: &str) {
        let ui = ui_colors(cfg.ui_theme);
        self.clear(ui.bg);
        self.draw_topbar("STICKZERO", "HDMI ONLY", Some(ui.ok), ui);
        let cx = UI_W / 2;

        self.ui_fill_rect(18, 34, UI_W - 36, 98, ui.header_bg);
        self.ui_draw_rect(18, 34, UI_W - 36, 98, ui.sel_border);

        let title = "HDMI OUTPUT ACTIVE";
        self.ui_draw_text(cx - (title.len() as i32) * 6, 46, title, ui.sel_label, 2, false);

        self.ui_draw_text(
            cx - (hdmi_info.len() as i32) * 3,
            74,
            hdmi_info,
            ui.tag,
            1,
            false,
        );

        let l1 = if cfg.hdmi_lcd_backlight == HdmiLcdBacklight::Dim {
            "LCD dimmed to save battery & SPI"
        } else {
            "LCD paused to save battery & SPI"
        };
        let l2 = "Unplug HDMI to return to LCD";
        self.ui_draw_text(cx - (l1.len() as i32) * 3, 96, l1, ui.label, 1, false);
        self.ui_draw_text(cx - (l2.len() as i32) * 3, 110, l2, ui.muted, 1, false);

        self.draw_footer("Settings -> System -> Display / LCD on HDMI", None, ui);
    }

    pub fn render_controller_screen(
        &mut self,
        cfg: &Config,
        input: &InputManager,
        selected: usize,
        raw_debug: bool,
        status_note: Option<&str>,
        menu_time: f32,
    ) {
        let ui = ui_colors(cfg.ui_theme);
        self.render_menu_backdrop(cfg, menu_time, 5);

        let ctrl_src = input.control_source();
        let (dot_col, header_tag) = match ctrl_src {
            FlightControlSource::Controller => (ui.ok, input.controller_bus_tag()),
            FlightControlSource::ImuSimplified => (ui.tag, "IMU MODE"),
            FlightControlSource::None if input.is_imu_disabled() && input.has_imu() => (ui.val, "KB MODE"),
            FlightControlSource::None => (ui.warn, "NO INPUT"),
        };
        self.draw_topbar("CONTROLLER", header_tag, Some(dot_col), ui);

        let multi_dev = input.candidate_count > 1;
        let is_bt = input.is_bluetooth_controller();
        let actions = controller_actions(ctrl_src, multi_dev, is_bt);
        let sel = selected.min(actions.len().saturating_sub(1));
        let wizard_active = input.calib.is_some() || input.aux_wiz.is_some() || self.bt_scan_ui.active;

        // --- Left Action Rail ---
        let nav_x = 6;
        let nav_y = 24;
        let nav_w = 108;
        let nav_h = 128;
        self.ui_draw_panel(nav_x, nav_y, nav_w, nav_h, ui.bg, ui.muted, 7);

        let total = actions.len();
        let visible = total.min(CONTROLLER_VISIBLE_ROWS);
        let scrolls = total > CONTROLLER_VISIBLE_ROWS;
        let start = if scrolls && sel >= CONTROLLER_VISIBLE_ROWS {
            (sel + 1 - CONTROLLER_VISIBLE_ROWS).min(total - CONTROLLER_VISIBLE_ROWS)
        } else {
            0
        };
        let (row_step, row_h, start_y) = if visible >= 7 {
            (17, 15, nav_y + 4)
        } else if visible >= 6 {
            (20, 17, nav_y + 4)
        } else {
            (23, 19, nav_y + 4)
        };
        // Leave room for the 2px scrollbar when the rail scrolls
        let row_w = if scrolls { nav_w - 12 } else { nav_w - 8 };
        let badge_r = nav_x + 4 + row_w - 5;

        for (slot, i) in (start..start + visible).enumerate() {
            let act = actions[i];
            let y = start_y + (slot as i32) * row_step;
            let is_sel = !wizard_active && i == sel;
            let is_primary = i == 0 && ctrl_src != FlightControlSource::Controller;
            let bg = if is_sel && is_primary {
                blend_rgb565(ui.sel_bg, ui.ok, 2)
            } else if is_sel {
                ui.sel_bg
            } else {
                ui.header_bg
            };
            let border = if is_sel && is_primary {
                ui.ok
            } else if is_sel {
                ui.sel_border
            } else {
                blend_rgb565(ui.bg, ui.muted, 4)
            };
            self.ui_fill_rect(nav_x + 4, y, row_w, row_h, bg);
            self.ui_draw_rect(nav_x + 4, y, row_w, row_h, border);
            if is_sel {
                self.ui_fill_rect(
                    nav_x + 4,
                    y,
                    3,
                    row_h,
                    if is_primary { ui.ok } else { ui.header_line },
                );
            }

            let ty = y + (row_h - 8) / 2;
            let lcol = if is_sel {
                if is_primary { ui.title } else { ui.sel_label }
            } else if is_primary {
                ui.ok
            } else {
                ui.label
            };
            self.ui_draw_text(nav_x + 11, ty, act.label(), lcol, 1, false);

            match act {
                ControllerAction::ToggleThrottleMode => {
                    let badge = match cfg.throttle_mode {
                        crate::config::ThrottleMode::RcFull => "RC",
                        crate::config::ThrottleMode::GamepadCenter => "PAD",
                    };
                    let bx = badge_r - (badge.len() as i32) * 6;
                    self.ui_draw_text(bx, ty, badge, if is_sel { ui.sel_val } else { ui.tag }, 1, false);
                }
                ControllerAction::BtBriefing => {
                    let badge = "TIP";
                    let bcol = if is_sel { ui.sel_val } else { rgb565(90, 205, 255) };
                    let bx = badge_r - (badge.len() as i32) * 6;
                    self.ui_draw_text(bx, ty, badge, bcol, 1, false);
                }
                ControllerAction::ToggleWifi => {
                    let (badge, bcol) = wifi_badge(self.wifi_ui, ui);
                    let bx = badge_r - (badge.len() as i32) * 6;
                    self.ui_draw_text(bx, ty, badge, bcol, 1, false);
                }
                ControllerAction::ToggleRawDebug => {
                    let badge = if raw_debug { "ON" } else { "OFF" };
                    let bcol = if raw_debug { ui.ok } else { ui.muted };
                    let bx = badge_r - (badge.len() as i32) * 6;
                    self.ui_draw_text(bx, ty, badge, bcol, 1, false);
                }
                _ => {}
            }
        }
        if scrolls {
            // Sleek 2px scrollbar thumb matching Drone Workbench / Settings -> System
            let sb_x = nav_x + nav_w - 6;
            let sb_y = start_y;
            let sb_h = (visible as i32) * row_step - (row_step - row_h);
            self.ui_fill_rect(sb_x, sb_y, 2, sb_h, ui.header_bg);
            let thumb_h = ((sb_h * visible as i32) / total as i32).max(12);
            let thumb_y = sb_y + ((sb_h - thumb_h) * start as i32) / (total - visible).max(1) as i32;
            self.ui_fill_rect(sb_x, thumb_y, 2, thumb_h, ui.tag);
        }

        // --- Right Contextual Setup / Monitor Card ---
        let cx = 120;
        let cy = 24;
        let cw = 194;
        let ch = 128;
        self.ui_draw_panel(cx, cy, cw, ch, ui.bg, ui.muted, 7);
        self.ui_fill_rect_alpha(cx + 1, cy + 1, cw - 2, 15, ui.header_bg, 7);
        self.ui_draw_hline(cx + 1, cx + cw - 2, cy + 16, ui.muted);

        if let Some(ref wiz) = input.calib {
            self.ui_draw_text(cx + 6, cy + 5, "STICK CALIBRATION", ui.tag, 1, false);
            let step_tag = format!("{}/4", (wiz.step + 1).min(4));
            self.ui_draw_text(cx + cw - (step_tag.len() as i32) * 6 - 6, cy + 5, &step_tag, ui.sel_border, 1, false);

            // 4-step segmented progress bar
            for s_idx in 0..4 {
                let sx = cx + 7 + (s_idx as i32) * 46;
                let col = if s_idx < wiz.step {
                    ui.ok
                } else if s_idx == wiz.step {
                    ui.sel_border
                } else {
                    ui.header_bg
                };
                self.ui_fill_rect(sx, cy + 22, 42, 5, col);
                self.ui_draw_rect(sx, cy + 22, 42, 5, ui.muted);
            }

            self.ui_draw_text(cx + 7, cy + 36, wiz.step_prompt(), ui.sel_label, 1, false);
            self.ui_fill_rect(cx + 7, cy + 52, cw - 14, 44, ui.header_bg);
            self.ui_draw_rect(cx + 7, cy + 52, cw - 14, 44, ui.accent);
            let m1: String = wiz.message.chars().take(28).collect();
            let m2: String = wiz.message.chars().skip(28).take(28).collect();
            self.ui_draw_text(cx + 12, cy + 61, &m1, ui.ok, 1, false);
            if !m2.is_empty() {
                self.ui_draw_text(cx + 12, cy + 74, &m2, ui.ok, 1, false);
            }
            self.ui_draw_text(cx + 7, cy + 106, "Push stick fully to detect", ui.title, 1, false);
            self.ui_draw_text(cx + 7, cy + 117, "[Esc] Cancel Calibration", ui.muted, 1, false);
        } else if let Some(ref aw) = input.aux_wiz {
            self.ui_draw_text(cx + 6, cy + 5, "AUX SWITCH BINDER", ui.ok, 1, false);
            let step_tag = format!("{}/4", (aw.step + 1).min(4));
            self.ui_draw_text(cx + cw - (step_tag.len() as i32) * 6 - 6, cy + 5, &step_tag, ui.sel_border, 1, false);

            // 4-step segmented progress bar (Arm, Mode, Crash Flip, Optional Respawn)
            for s_idx in 0..4 {
                let sx = cx + 7 + (s_idx as i32) * 46;
                let col = if s_idx < aw.step {
                    ui.ok
                } else if s_idx == aw.step {
                    ui.sel_border
                } else {
                    ui.header_bg
                };
                self.ui_fill_rect(sx, cy + 22, 42, 5, col);
                self.ui_draw_rect(sx, cy + 22, 42, 5, ui.muted);
            }

            self.ui_draw_text(cx + 7, cy + 36, aw.step_prompt(), ui.sel_label, 1, false);
            self.ui_fill_rect(cx + 7, cy + 52, cw - 14, 44, ui.header_bg);
            self.ui_draw_rect(cx + 7, cy + 52, cw - 14, 44, ui.ok);
            let m1: String = aw.message.chars().take(28).collect();
            let m2: String = aw.message.chars().skip(28).take(28).collect();
            self.ui_draw_text(cx + 12, cy + 61, &m1, ui.tag, 1, false);
            if !m2.is_empty() {
                self.ui_draw_text(cx + 12, cy + 74, &m2, ui.tag, 1, false);
            }
            self.ui_draw_text(cx + 7, cy + 106, "Flip radio switch or button", ui.title, 1, false);
            self.ui_draw_text(cx + 7, cy + 117, "[Ent] Skip | [Esc] Cancel", ui.muted, 1, false);
        } else if self.bt_scan_ui.active {
            let bt = self.bt_scan_ui.clone();
            let bt_cyan = rgb565(90, 205, 255);
            self.ui_draw_text(cx + 6, cy + 5, "BT / USB SCANNER", bt_cyan, 1, false);
            let (tag_txt, tag_col) = if bt.connecting {
                ("LINK...".to_string(), ui.warn)
            } else if bt.scanning {
                (format!("SCAN {}s", bt.remaining_secs), bt_cyan)
            } else if !bt.devices.is_empty() {
                (format!("{} FOUND", bt.devices.len()), ui.ok)
            } else {
                ("DONE".to_string(), ui.muted)
            };
            self.ui_draw_text(
                cx + cw - (tag_txt.len() as i32) * 6 - 6,
                cy + 5,
                &tag_txt,
                tag_col,
                1,
                false,
            );

            // Live scan / connecting progress bar
            let bar_x = cx + 6;
            let bar_y = cy + 20;
            let bar_w = cw - 12;
            self.ui_fill_rect(bar_x, bar_y, bar_w, 4, ui.header_bg);
            self.ui_draw_rect(bar_x, bar_y, bar_w, 4, ui.muted);
            let inner_w = bar_w - 2;
            if bt.connecting {
                let seg_w = (inner_w / 3).max(16);
                let sweep = ((menu_time * 1.4) % 1.0) * (inner_w - seg_w) as f32;
                self.ui_fill_rect(bar_x + 1 + sweep as i32, bar_y + 1, seg_w, 2, ui.warn);
            } else if bt.scanning {
                let fill_w = ((bt.progress.clamp(0.0, 1.0) * inner_w as f32) as i32).max(4);
                self.ui_fill_rect(bar_x + 1, bar_y + 1, fill_w.min(inner_w), 2, bt_cyan);
            } else {
                let col = if bt.devices.is_empty() { ui.muted } else { ui.ok };
                self.ui_fill_rect(bar_x + 1, bar_y + 1, inner_w, 2, col);
            }

            if bt.devices.is_empty() {
                if bt.scanning {
                    let dots = match ((menu_time * 3.0) as u32) % 4 {
                        0 => "Searching BT & USB",
                        1 => "Searching BT & USB.",
                        2 => "Searching BT & USB..",
                        _ => "Searching BT & USB...",
                    };
                    self.ui_draw_text(cx + 12, cy + 40, dots, ui.title, 1, false);
                    self.ui_draw_text(cx + 12, cy + 56, "Start ELRS BLE Joystick", ui.muted, 1, false);
                    self.ui_draw_text(cx + 12, cy + 68, "or turn on BT gamepad.", ui.muted, 1, false);
                    self.ui_draw_text(cx + 12, cy + 82, "USB-C also auto-detects.", ui.tag, 1, false);
                } else if !bt.bt_available {
                    self.ui_draw_text(cx + 12, cy + 44, "bluetoothctl unavailable", ui.warn, 1, false);
                    self.ui_draw_text(cx + 12, cy + 58, "Plug USB-C or pair in OS", ui.muted, 1, false);
                } else {
                    self.ui_draw_text(cx + 12, cy + 44, "No BT/USB devices found", ui.warn, 1, false);
                    self.ui_draw_text(cx + 12, cy + 58, "Enable radio BLE Joystick", ui.muted, 1, false);
                    self.ui_draw_text(cx + 12, cy + 74, "Press [Ent] to scan again", ui.sel_label, 1, false);
                }
            } else {
                const VIS_ROWS: usize = 4;
                let total = bt.devices.len();
                let sel_dev = bt.selected.min(total - 1);
                let start = if total > VIS_ROWS && sel_dev >= VIS_ROWS {
                    (sel_dev + 1 - VIS_ROWS).min(total - VIS_ROWS)
                } else {
                    0
                };
                let visible = total.min(VIS_ROWS);
                let has_scroll = total > VIS_ROWS;
                let row_w = if has_scroll { cw - 18 } else { cw - 12 };
                let list_y = cy + 28;
                let row_step = 18;
                let row_h = 16;

                for (slot, idx) in (start..start + visible).enumerate() {
                    let dev = &bt.devices[idx];
                    let ry = list_y + (slot as i32) * row_step;
                    let is_sel = idx == sel_dev;
                    let bg = if is_sel { ui.sel_bg } else { ui.header_bg };
                    let bd = if is_sel { ui.sel_border } else { blend_rgb565(ui.bg, ui.muted, 4) };
                    self.ui_fill_rect(cx + 6, ry, row_w, row_h, bg);
                    self.ui_draw_rect(cx + 6, ry, row_w, row_h, bd);
                    if is_sel {
                        self.ui_fill_rect(cx + 6, ry, 3, row_h, bt_cyan);
                    }

                    let badge = dev.state.badge();
                    let bcol = match dev.state {
                        BtDeviceState::ConnectedWaitingHid => ui.ok,
                        BtDeviceState::Connecting => ui.warn,
                        BtDeviceState::Paired => bt_cyan,
                        BtDeviceState::Discovered => if is_sel { ui.sel_val } else { ui.tag },
                    };
                    let bx = cx + 6 + row_w - (badge.len() as i32) * 6 - 4;
                    let max_chars = ((bx - (cx + 12)) / 6).max(6) as usize;
                    let trimmed_name: String = dev.name.chars().take(max_chars).collect();
                    let ncol = if is_sel {
                        ui.sel_label
                    } else if dev.is_controller {
                        ui.title
                    } else {
                        ui.label
                    };
                    self.ui_draw_text(cx + 12, ry + 4, &trimmed_name, ncol, 1, false);
                    self.ui_draw_text(bx, ry + 4, badge, bcol, 1, false);
                }

                if has_scroll {
                    let sb_x = cx + cw - 8;
                    let sb_h = (VIS_ROWS as i32) * row_step - 2;
                    self.ui_fill_rect(sb_x, list_y, 2, sb_h, ui.header_bg);
                    let thumb_h = ((sb_h * VIS_ROWS as i32) / total as i32).max(12);
                    let thumb_y = list_y
                        + ((sb_h - thumb_h) * start as i32) / (total - VIS_ROWS).max(1) as i32;
                    self.ui_fill_rect(sb_x, thumb_y, 2, thumb_h, bt_cyan);
                }
            }

            self.ui_draw_hline(cx + 6, cx + cw - 7, cy + 101, ui.muted);
            let st_trim: String = bt.status.chars().take(30).collect();
            let st_col = if bt.connecting {
                ui.warn
            } else if bt.devices.iter().any(|d| d.state == BtDeviceState::ConnectedWaitingHid) {
                ui.ok
            } else {
                bt_cyan
            };
            self.ui_draw_text(cx + 6, cy + 105, &st_trim, st_col, 1, false);
            let hint = if bt.connecting {
                "Waiting for BlueZ & HID..."
            } else if !bt.devices.is_empty() {
                "[Ent] Link | [C] Rescan"
            } else if bt.scanning {
                "Scanning... [Esc] Stop"
            } else {
                "[Ent] Rescan | [Esc] Close"
            };
            self.ui_draw_text(cx + 6, cy + 116, hint, ui.muted, 1, false);
        } else {
            match ctrl_src {
                FlightControlSource::Controller if raw_debug => {
                    self.ui_draw_text(cx + 6, cy + 5, "RAW DIAGNOSTICS", ui.tag, 1, false);
                    let bt_stats = input.bt_link_stats();
                    let (dev_tag, dev_col) = match bt_stats {
                        Some(st) if st.pkt_hz > 0 => {
                            let tag = format!("{} {}Hz", st.backend_tag(), st.pkt_hz);
                            let col = if st.is_rate_too_high() || st.is_bursty_lag() { ui.warn } else { ui.ok };
                            (tag, col)
                        }
                        Some(st) => (st.backend_tag().to_string(), ui.tag),
                        _ if multi_dev => (format!("{} DEVS", input.candidate_count), ui.ok),
                        _ => ("EVDEV".to_string(), ui.ok),
                    };
                    self.ui_draw_text(cx + cw - (dev_tag.len() as i32) * 6 - 6, cy + 5, &dev_tag, dev_col, 1, false);

                    let sticks = input.flight_sticks(cfg);
                    let bars: [(&str, f32, String); 4] = [
                        ("THR", sticks.throttle * 2.0 - 1.0, format!("{:3.0}%", sticks.throttle * 100.0)),
                        ("YAW", sticks.yaw, format!("{:+3.0}%", sticks.yaw * 100.0)),
                        ("PIT", sticks.pitch, format!("{:+3.0}%", sticks.pitch * 100.0)),
                        ("ROL", sticks.roll, format!("{:+3.0}%", sticks.roll * 100.0)),
                    ];
                    for (i, (lbl, val, pct)) in bars.iter().enumerate() {
                        let y = cy + 21 + (i as i32) * 14;
                        self.ui_draw_text(cx + 6, y + 1, lbl, ui.label, 1, false);
                        let bx = cx + 28;
                        let bw = 122;
                        self.ui_fill_rect(bx, y, bw, 9, ui.header_bg);
                        self.ui_draw_rect(bx, y, bw, 9, ui.muted);
                        self.ui_draw_vline(bx + bw / 2, y + 1, y + 7, ui.muted);
                        let pos = bx + ((clampf(*val, -1.0, 1.0) + 1.0) * 0.5 * (bw - 4) as f32) as i32;
                        self.ui_fill_rect(pos, y + 2, 4, 5, ui.ok);
                        self.ui_draw_text(cx + 154, y + 1, pct, ui.title, 1, false);
                    }

                    self.ui_draw_hline(cx + 6, cx + cw - 7, cy + 79, ui.muted);
                    self.ui_draw_text(cx + 6, cy + 83, "RAW EVDEV ABS:", ui.tag, 1, false);
                    let raw = input.raw_axes_summary();
                    let l1: String = raw.chars().take(30).collect();
                    let l2: String = raw.chars().skip(30).take(30).collect();
                    self.ui_draw_text(cx + 6, cy + 94, &l1, ui.ok, 1, false);
                    if !l2.is_empty() {
                        self.ui_draw_text(cx + 6, cy + 104, &l2, ui.ok, 1, false);
                    }
                    let (note_str, note_col) = if let Some(msg) = status_note {
                        (msg.to_string(), ui.ok)
                    } else if let Some(st) = bt_stats {
                        let txt = format!(
                            "BT:{}Hz GAP:{}ms BST:{} {}",
                            st.pkt_hz,
                            st.max_gap_ms,
                            st.max_burst,
                            st.backend_tag()
                        );
                        let col = if st.is_rate_too_high() || st.is_bursty_lag() { ui.warn } else { ui.muted };
                        (txt, col)
                    } else {
                        ("Toggle DEBUG off for Gimbals".to_string(), ui.muted)
                    };
                    let trimmed: String = note_str.chars().take(30).collect();
                    self.ui_draw_text(cx + 6, cy + 116, &trimmed, note_col, 1, false);
                }
                FlightControlSource::Controller => {
                    let cname: String = input.controller_name().chars().take(24).collect();
                    self.ui_draw_text(cx + 6, cy + 5, &cname, ui.sel_label, 1, false);
                    if multi_dev {
                        let dt = format!("[{}]", input.candidate_count);
                        self.ui_draw_text(cx + cw - (dt.len() as i32) * 6 - 6, cy + 5, &dt, ui.tag, 1, false);
                    }

                    let sticks = input.flight_sticks(cfg);
                    let s = self.ui_scale();
                    let (ox, oy) = self.ui_origin();
                    self.draw_stick_box(ox + (cx + 26) * s, oy + (cy + 22) * s, 48 * s, sticks.yaw, sticks.throttle * 2.0 - 1.0, s);
                    self.draw_stick_box(ox + (cx + 116) * s, oy + (cy + 22) * s, 48 * s, sticks.roll, sticks.pitch, s);
                    self.ui_draw_text(cx + 35, cy + 73, "L-STK", ui.muted, 1, false);
                    self.ui_draw_text(cx + 125, cy + 73, "R-STK", ui.muted, 1, false);

                    let thr_txt = match cfg.throttle_mode {
                        crate::config::ThrottleMode::RcFull => "Throttle: RC Full (0-100%)",
                        crate::config::ThrottleMode::GamepadCenter => "Throttle: Gamepad (Spring)",
                    };
                    self.ui_draw_text(cx + 6, cy + 86, thr_txt, ui.title, 1, false);

                    // 4 compact AUX switch status pills (Arm, Mode, Turtle, Optional Respawn)
                    let pills = [
                        ("A", cfg.aux_arm),
                        ("M", cfg.aux_mode),
                        ("T", cfg.aux_turtle),
                        ("R", cfg.aux_respawn),
                    ];
                    for (i, (lbl, binding)) in pills.iter().enumerate() {
                        let px = cx + 6 + (i as i32) * 46;
                        let py = cy + 98;
                        let bound = *binding != AuxBinding::None;
                        let pbg = if bound { blend_rgb565(ui.header_bg, ui.ok, 2) } else { ui.header_bg };
                        let pbd = if bound { ui.ok } else { ui.muted };
                        self.ui_fill_rect(px, py, 44, 13, pbg);
                        self.ui_draw_rect(px, py, 44, 13, pbd);
                        let txt = format!("{}:{}", lbl, binding.short_label());
                        let trim: String = txt.chars().take(6).collect();
                        self.ui_draw_text(px + 3, py + 3, &trim, if bound { ui.title } else { ui.muted }, 1, false);
                    }

                    let (note_str, ncol) = if let Some(msg) = status_note {
                        (msg.to_string(), ui.ok)
                    } else if let Some(st) = input.bt_link_stats() {
                        if st.is_rate_too_high() {
                            (format!("! {}Hz floods BT -> set 50Hz", st.pkt_hz), ui.warn)
                        } else if st.is_bursty_lag() {
                            (format!("! BT {}ms burst -> 50Hz/USB", st.max_gap_ms), ui.warn)
                        } else if st.pkt_hz > 0 {
                            (format!("BT {}Hz {} | Move sticks", st.pkt_hz, st.backend_tag()), ui.ok)
                        } else {
                            ("Move sticks | ELRS BT tips".to_string(), ui.muted)
                        }
                    } else {
                        ("Move sticks to test response".to_string(), ui.muted)
                    };
                    let trimmed: String = note_str.chars().take(30).collect();
                    self.ui_draw_text(cx + 6, cy + 116, &trimmed, ncol, 1, false);
                }
                FlightControlSource::ImuSimplified if raw_debug => {
                    self.ui_draw_text(cx + 6, cy + 5, "IMU DIAGNOSTICS", ui.tag, 1, false);
                    self.ui_draw_text(cx + cw - 42, cy + 5, "SENSOR", ui.ok, 1, false);

                    let sticks = input.flight_sticks(cfg);
                    let s = self.ui_scale();
                    let (ox, oy) = self.ui_origin();
                    let thr_pct = (sticks.throttle * 100.0).round() as u8;
                    self.draw_imu_throttle_bar(ox + (cx + 40) * s, oy + (cy + 22) * s, 16 * s, 40 * s, thr_pct, input.imu_climb_cmd(), false, s);
                    self.draw_imu_tilt_box(ox + (cx + 108) * s, oy + (cy + 22) * s, 40 * s, sticks.roll, sticks.pitch, false, s);

                    let num = format!("R:{:+.2} P:{:+.2} A:{:3}%", sticks.roll, sticks.pitch, thr_pct);
                    self.ui_draw_text(cx + 6, cy + 68, &num, ui.title, 1, false);
                    self.ui_draw_hline(cx + 6, cx + cw - 7, cy + 79, ui.muted);
                    self.ui_draw_text(cx + 6, cy + 84, "RAW IIO SENSOR:", ui.tag, 1, false);
                    let raw = input.imu.summary();
                    let l1: String = raw.chars().take(30).collect();
                    let l2: String = raw.chars().skip(30).take(30).collect();
                    self.ui_draw_text(cx + 6, cy + 95, &l1, ui.ok, 1, false);
                    if !l2.is_empty() {
                        self.ui_draw_text(cx + 6, cy + 105, &l2, ui.ok, 1, false);
                    }
                    let note = status_note.unwrap_or("ZERO IMU to re-level");
                    self.ui_draw_text(cx + 6, cy + 116, note, ui.muted, 1, false);
                }
                FlightControlSource::ImuSimplified => {
                    self.ui_draw_text(cx + 6, cy + 5, "BUILT-IN IMU", ui.tag, 1, false);
                    self.ui_draw_text(cx + cw - 36, cy + 5, "READY", ui.ok, 1, false);

                    let sticks = input.flight_sticks(cfg);
                    let s = self.ui_scale();
                    let (ox, oy) = self.ui_origin();
                    let thr_pct = (sticks.throttle * 100.0).round() as u8;
                    self.draw_imu_throttle_bar(ox + (cx + 38) * s, oy + (cy + 23) * s, 18 * s, 48 * s, thr_pct, input.imu_climb_cmd(), false, s);
                    self.draw_imu_tilt_box(ox + (cx + 104) * s, oy + (cy + 23) * s, 48 * s, sticks.roll, sticks.pitch, false, s);
                    self.ui_draw_text(cx + 38, cy + 74, "ALT", ui.muted, 1, false);
                    self.ui_draw_text(cx + 116, cy + 74, "TILT", ui.tag, 1, false);

                    self.ui_draw_hline(cx + 6, cx + cw - 7, cy + 86, ui.muted);
                    self.ui_draw_text(cx + 6, cy + 92, "Tilt Pitch/Roll | [Z/C] Yaw", ui.title, 1, false);
                    self.ui_draw_text(cx + 6, cy + 104, "[F/X] Alt | Plug USB/BT radio", ui.muted, 1, false);
                    if let Some(note) = status_note {
                        self.ui_draw_text(cx + 6, cy + 116, note, ui.ok, 1, false);
                    } else {
                        self.ui_draw_text(cx + 6, cy + 116, "ZERO IMU sets level hover", ui.sel_label, 1, false);
                    }
                }
                FlightControlSource::None => {
                    self.ui_draw_text(cx + 6, cy + 5, "CONNECT CONTROLLER", ui.tag, 1, false);
                    self.ui_draw_text(cx + cw - 30, cy + 5, "NONE", ui.warn, 1, false);

                    let reason = if input.is_cardputer_lite() {
                        "CardputerZero Lite (No IMU)"
                    } else {
                        "No BT/USB Controller Found"
                    };
                    self.ui_draw_text(cx + 6, cy + 23, reason, ui.warn, 1, false);

                    self.ui_draw_text(cx + 6, cy + 39, "1. USB-C: Plug ELRS / Radio", ui.title, 1, false);
                    self.ui_draw_text(cx + 6, cy + 52, "2. BT: Pair Gamepad / Radio", ui.title, 1, false);
                    self.ui_draw_text(cx + 6, cy + 65, "3. Press SCAN DEV on left", ui.sel_label, 1, false);

                    self.ui_draw_hline(cx + 6, cx + cw - 7, cy + 80, ui.muted);
                    self.ui_draw_text(cx + 6, cy + 86, "Keyboard Fallback (Mode 2):", ui.tag, 1, false);
                    self.ui_draw_text(cx + 6, cy + 98, "[FXZC] Thr/Yaw [KBNM] Pit/Rol", ui.muted, 1, false);

                    if let Some(note) = status_note {
                        self.ui_draw_text(cx + 6, cy + 115, note, ui.ok, 1, false);
                    }
                }
            }
        }

        let footer = if self.bt_scan_ui.active {
            if !self.bt_scan_ui.devices.is_empty() {
                "[F/X] Pick | [Ent] Link | [Esc] Stop"
            } else {
                "[Ent] Rescan | [Esc] Stop Scan"
            }
        } else if wizard_active {
            "Follow prompt above | [Esc] Cancel Wizard"
        } else if ctrl_src == FlightControlSource::Controller && input.candidate_count > 1 {
            "[Ent] Go | [B] AUX | [N] Dev | [Esc] Back"
        } else if ctrl_src == FlightControlSource::Controller {
            "[F/X] Nav | [Ent] Go | [B] AUX | [Esc] Back"
        } else {
            "[F/X] Nav | [Ent] Go | [Esc] Back"
        };
        self.draw_footer(footer, Some(dot_col), ui);
    }

    /// DVR Library screen: browse auto-recorded Blackbox flights, launch 60 FPS replay,
    /// export to `.mp4` (via `ffmpeg`) / `.avi` (built-in MJPEG), or delete old clips.
    pub fn render_dvr_browser(
        &mut self,
        cfg: &Config,
        entries: &[ReplayEntry],
        selected: usize,
        export_prog: Option<(&str, u32, u32)>,
        status_note: Option<&str>,
        menu_time: f32,
    ) {
        let ui = ui_colors(cfg.ui_theme);
        self.render_menu_backdrop(cfg, menu_time, 5);
        self.draw_topbar("BLACKBOX DVR", export_format_badge(), Some(ui.ok), ui);

        let nav_x = 6;
        let nav_y = 24;
        let nav_w = 132;
        let nav_h = 128;
        self.ui_draw_panel(nav_x, nav_y, nav_w, nav_h, ui.bg, ui.muted, 7);

        let cx = 144;
        let cy = 24;
        let cw = 170;
        let ch = 128;
        self.ui_draw_panel(cx, cy, cw, ch, ui.bg, ui.muted, 7);
        self.ui_fill_rect_alpha(cx + 1, cy + 1, cw - 2, 15, ui.header_bg, 7);
        self.ui_draw_hline(cx + 1, cx + cw - 2, cy + 16, ui.muted);

        if entries.is_empty() {
            self.ui_draw_text(nav_x + 12, nav_y + 52, "NO REPLAYS YET", ui.muted, 1, false);
            self.ui_draw_text(cx + 6, cy + 5, "AUTO RECORDER", ui.tag, 1, false);
            let rec_s = if cfg.auto_dvr { "Auto DVR: ON" } else { "Auto DVR: OFF" };
            self.ui_draw_text(cx + 6, cy + 25, rec_s, if cfg.auto_dvr { ui.ok } else { ui.warn }, 1, false);
            self.ui_draw_text(cx + 6, cy + 40, "Fly >= 2s and disarm or", ui.title, 1, false);
            self.ui_draw_text(cx + 6, cy + 52, "exit to auto-save clips.", ui.title, 1, false);
            self.ui_draw_text(cx + 6, cy + 72, "Zero FPS impact in flight", ui.muted, 1, false);
            self.ui_draw_text(cx + 6, cy + 84, "(RAM blackbox ring buf).", ui.muted, 1, false);
            self.ui_draw_text(cx + 6, cy + 93, "Export: ~/StickZero-DVR/", ui.val, 1, false);
            self.ui_draw_text(cx + 6, cy + 104, "Export takes ~20-60s", ui.warn, 1, false);
            if let Some(note) = status_note {
                self.ui_draw_text(cx + 6, cy + 116, note, ui.ok, 1, false);
            }
            self.draw_footer("[Esc] Back | Fly a run to record", None, ui);
            return;
        }

        let sel = selected.min(entries.len() - 1);
        const VISIBLE: usize = 6;
        let total = entries.len();
        let scrolls = total > VISIBLE;
        let start = if scrolls && sel >= VISIBLE {
            (sel + 1 - VISIBLE).min(total - VISIBLE)
        } else {
            0
        };
        let row_w = if scrolls { nav_w - 12 } else { nav_w - 8 };
        for (slot, i) in (start..(start + VISIBLE).min(total)).enumerate() {
            let e = &entries[i];
            let y = nav_y + 4 + (slot as i32) * 20;
            let is_sel = i == sel;
            let bg = if is_sel { ui.sel_bg } else { ui.header_bg };
            let border = if is_sel { ui.sel_border } else { blend_rgb565(ui.bg, ui.muted, 4) };
            self.ui_fill_rect(nav_x + 4, y, row_w, 18, bg);
            self.ui_draw_rect(nav_x + 4, y, row_w, 18, border);
            if is_sel {
                self.ui_fill_rect(nav_x + 4, y, 3, 18, if e.is_live_buffer { ui.ok } else { ui.header_line });
            }
            let lbl = e.list_label();
            let short: String = lbl.chars().take(18).collect();
            let col = if is_sel {
                ui.sel_label
            } else if e.is_live_buffer {
                ui.ok
            } else {
                ui.label
            };
            self.ui_draw_text(nav_x + 10, y + 5, &short, col, 1, false);
        }
        if scrolls {
            let sb_x = nav_x + nav_w - 6;
            let sb_y = nav_y + 4;
            let sb_h = 118;
            self.ui_fill_rect(sb_x, sb_y, 2, sb_h, ui.header_bg);
            let thumb_h = ((sb_h * VISIBLE as i32) / total as i32).max(14);
            let thumb_y = sb_y + ((sb_h - thumb_h) * start as i32) / (total - VISIBLE).max(1) as i32;
            self.ui_fill_rect(sb_x, thumb_y, 2, thumb_h, ui.tag);
        }

        // Right clip detail card
        let cur = &entries[sel];
        let hdr = cur.header;
        let track = &TRACKS[hdr.track_idx()];
        let title_tag = if cur.is_live_buffer { "LIVE BUFFER" } else { "SAVED CLIP" };
        self.ui_draw_text(cx + 6, cy + 5, title_tag, ui.tag, 1, false);
        let dur_s = hdr.duration_label();
        self.ui_draw_text(cx + cw - (dur_s.len() as i32) * 6 - 6, cy + 5, &dur_s, ui.sel_border, 1, false);

        self.ui_draw_text(cx + 6, cy + 21, track.name, ui.title, 1, false);
        self.draw_track_minimap(cx + 6, cy + 32, 74, 56, track, ui);

        let sx = cx + 85;
        let craft: String = hdr.quad_class().craft_name().chars().take(13).collect();
        self.ui_draw_text(sx, cy + 33, &craft, ui.sel_label, 1, false);
        let mode_s = hdr.flight_mode().name();
        self.ui_draw_text(sx, cy + 45, mode_s, ui.tag, 1, false);
        let pts_s = format!("{} PTS", hdr.final_score);
        self.ui_draw_text(sx, cy + 57, &pts_s, ui.ok, 1, false);
        let spd_s = format!("{} KPH", hdr.max_speed_kph);
        self.ui_draw_text(sx, cy + 69, &spd_s, ui.val, 1, false);
        let st_s = hdr.render_style().short_name();
        self.ui_draw_text(sx, cy + 81, st_s, ui.muted, 1, false);

        if let Some(note) = status_note {
            let clipped: String = note.chars().take(26).collect();
            self.ui_draw_text(cx + 6, cy + 91, &clipped, ui.ok, 1, false);
        } else {
            let exp_hint = format!("[E] Export {}", export_button_label());
            self.ui_draw_text(cx + 6, cy + 91, &exp_hint, ui.tag, 1, false);
        }
        self.ui_draw_text(cx + 6, cy + 100, "Export takes ~20-60s", ui.warn, 1, false);

        // Primary watch pill
        self.ui_fill_rect(cx + 6, cy + 111, cw - 12, 13, blend_rgb565(ui.header_bg, ui.ok, 2));
        self.ui_draw_rect(cx + 6, cy + 111, cw - 12, 13, ui.ok);
        self.ui_draw_text(cx + 22, cy + 114, "[ENT] WATCH 60FPS", ui.title, 1, false);

        let footer = format!("[Ent] Watch | [E] {} | [D] Del | [Esc] Back", export_button_label());
        self.draw_footer(&footer, None, ui);

        if let Some((fmt, done, tot)) = export_prog {
            self.draw_export_modal(cfg, fmt, done, tot);
        }
    }

    /// Overlay drawn on top of `render_flight` during 60 FPS Blackbox DVR playback.
    #[allow(clippy::too_many_arguments)]
    pub fn render_dvr_player_overlay(
        &mut self,
        cfg: &Config,
        clip: &ReplayClip,
        frame_idx: usize,
        paused: bool,
        speed_label: &str,
        show_hud: bool,
        export_prog: Option<(&str, u32, u32)>,
        status_note: Option<&str>,
    ) {
        let ui = ui_colors(cfg.ui_theme);

        // Compact top-left DVR pill (always shown when HUD is on or paused)
        if show_hud || paused {
            let pill_txt = if paused {
                "DVR PAUSE".to_string()
            } else {
                format!("DVR {speed_label}")
            };
            let pw = (pill_txt.len() as i32) * 6 + 10;
            self.ui_draw_panel(4, 34, pw, 12, ui.header_bg, if paused { ui.warn } else { ui.tag }, 6);
            self.ui_draw_text(9, 36, &pill_txt, if paused { ui.warn } else { ui.title }, 1, false);
        }

        if let Some(note) = status_note {
            let clipped: String = note.chars().take(44).collect();
            let nw = (clipped.len() as i32) * 6 + 12;
            let nx = (UI_W - nw) / 2;
            self.ui_draw_panel(nx, 24, nw, 14, ui.header_bg, ui.ok, 7);
            self.ui_draw_text(nx + 6, 27, &clipped, ui.ok, 1, false);
        }

        // Bottom playback scrubber bar
        if show_hud || paused {
            let bx = 4;
            let by = UI_H - 28;
            let bw = UI_W - 8;
            let bh = 25;
            self.ui_draw_panel(bx, by, bw, bh, ui.header_bg, ui.muted, 6);

            let fps = clip.header.fps.max(1) as usize;
            let total = clip.frames.len().max(1);
            let cur_s = frame_idx / fps;
            let tot_s = total / fps;
            let time_s = format!("{:02}:{:02}/{:02}:{:02}", cur_s / 60, cur_s % 60, tot_s / 60, tot_s % 60);
            self.ui_draw_text(bx + 5, by + 4, &time_s, ui.title, 1, false);

            // Progress bar
            let px = bx + 76;
            let pw = bw - 82;
            let frac = (frame_idx as f32 / (total.saturating_sub(1).max(1)) as f32).clamp(0.0, 1.0);
            self.ui_fill_rect(px, by + 5, pw, 5, ui.bg);
            let fill = ((pw as f32) * frac).round() as i32;
            self.ui_fill_rect(px, by + 5, fill.max(2).min(pw), 5, ui.ok);
            self.ui_draw_rect(px, by + 5, pw, 5, ui.muted);

            let ctrl = format!(
                "[Spc] {} | [Z/C] Seek | [E] {} | [Tab] HUD",
                if paused { "Play" } else { "Pause" },
                export_button_label()
            );
            self.ui_draw_text(bx + 5, by + 14, &ctrl, ui.sel_label, 1, false);
        }

        if let Some((fmt, done, tot)) = export_prog {
            self.draw_export_modal(cfg, fmt, done, tot);
        }
    }

    fn draw_export_modal(&mut self, cfg: &Config, fmt: &str, done: u32, total: u32) {
        let ui = ui_colors(cfg.ui_theme);
        self.fill_rect_alpha(0, 0, self.w(), self.h(), ui.header_bg, 5);
        let mx = 46;
        let my = 48;
        let mw = 228;
        let mh = 72;
        self.ui_draw_panel(mx, my, mw, mh, ui.bg, ui.sel_border, 7);
        self.ui_fill_rect(mx + 1, my + 1, mw - 2, 16, ui.header_bg);
        self.ui_fill_rect(mx + 1, my + 1, 3, 16, ui.ok);
        self.ui_draw_hline(mx + 1, mx + mw - 2, my + 17, ui.sel_border);

        let title = format!("EXPORTING {fmt} VIDEO");
        self.ui_draw_text(mx + 9, my + 5, &title, ui.title, 1, false);

        let pct = ((done as u64 * 100) / (total.max(1) as u64)).min(100) as u32;
        let pct_s = format!("{pct}%");
        self.ui_draw_text(mx + mw - (pct_s.len() as i32) * 6 - 7, my + 5, &pct_s, ui.ok, 1, false);

        let bx = mx + 12;
        let by = my + 27;
        let bw = mw - 24;
        self.ui_fill_rect(bx, by, bw, 11, ui.header_bg);
        let fill = ((bw as u64 * done as u64) / (total.max(1) as u64)).min(bw as u64) as i32;
        self.ui_fill_rect(bx, by, fill, 11, ui.ok);
        self.ui_draw_rect(bx, by, bw, 11, ui.muted);

        let info = format!("Frame {done}/{total} -> ~/StickZero-DVR/");
        self.ui_draw_text(mx + 12, my + 42, &info, ui.val, 1, false);
        self.ui_draw_text(mx + 21, my + 52, "Encoding video - please wait...", ui.warn, 1, false);
        self.ui_draw_text(mx + 56, my + 61, "[Esc] Cancel Export", ui.muted, 1, false);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::{BotDifficulty, Config, RenderStyle, UiTheme, VisualTheme};
    use crate::input::InputManager;
    use crate::physics::QuadState;
    use crate::tracks::TRACKS;

    #[test]
    fn test_settings_tab_cycle_roundtrip() {
        let mut t = SettingsTab::Flight;
        for expected in [SettingsTab::Rates, SettingsTab::Camera, SettingsTab::Osd, SettingsTab::System, SettingsTab::Flight] {
            t = t.next();
            assert_eq!(t, expected);
        }
        for expected in [SettingsTab::System, SettingsTab::Osd, SettingsTab::Camera, SettingsTab::Rates, SettingsTab::Flight] {
            t = t.prev();
            assert_eq!(t, expected);
        }
        assert_eq!(SettingsTab::Flight.row_count(), 6);
        assert_eq!(SettingsTab::Rates.row_count(), 5);
        assert_eq!(SettingsTab::Camera.row_count(), 6);
        assert_eq!(SettingsTab::Osd.row_count(), 13);
        assert_eq!(SettingsTab::System.row_count(), 13);
    }

    #[test]
    fn test_oled_black_backdrop_and_care_modes() {
        let mut cfg = Config::default();
        let input = InputManager::new();
        let mut r = Renderer::with_size(320, 170);

        // OLED Black theme renders true #000000 menu backdrop pixels
        cfg.ui_theme = UiTheme::OledBlack;
        r.render_main_menu(&cfg, 0, &input, None, 0.0);
        let black_count = r.fb.iter().filter(|&&px| px == 0).count();
        assert!(
            black_count > (r.fb.len() / 2),
            "OLED Black theme should keep majority of menu pixels true #000000 (got {black_count}/{})",
            r.fb.len()
        );

        // Pixel shift orbit advances smoothly every 15s within +/-2 UI px
        assert_eq!(Renderer::oled_orbit_offset(0.0), (0, 0));
        assert_eq!(Renderer::oled_orbit_offset(15.0), (1, 0));
        assert_eq!(Renderer::oled_orbit_offset(30.0), (2, 0));
        assert_ne!(Renderer::oled_orbit_offset(0.0), Renderer::oled_orbit_offset(45.0));

        // Dimming helper strictly reduces brightness while preserving non-zero colors
        let white = rgb565(255, 255, 255);
        let dimmed = dim_rgb565_72(white);
        assert!(dimmed > 0 && dimmed < white);

        // Full Care shifts + dims flight OSD without panicking at 1x and 2x scale
        let track = &TRACKS[0];
        let mut quad = QuadState::spawn(track, &cfg);
        quad.armed = true;
        quad.flight_time = 45.0;
        cfg.oled_care = crate::config::OledCare::Full;
        for (w, h) in [(320, 170), (640, 360)] {
            let mut rf = Renderer::with_size(w, h);
            rf.render_flight(&quad, &cfg, track, StickInput::default(), 60, 1.0);
            rf.render_settings_menu(&cfg, SettingsTab::System, 12, false, RateAxisTab::All, None, false, None, 45.0);
        }
    }

    #[test]
    fn test_osd_toggle_and_crosshair_render() {
        let track = &TRACKS[0];
        let mut cfg = Config::default();
        cfg.analog_filter = false;
        let mut quad = QuadState::spawn(track, &cfg);
        quad.armed = true;
        quad.on_ground = false;
        quad.pos = Vec3::new(0.0, 3.0, 5.0);
        let sticks = StickInput { throttle: 0.4, yaw: 0.0, pitch: 0.0, roll: 0.0 };

        let mut r_full = Renderer::new();
        r_full.render_flight(&quad, &cfg, track, sticks, 60, 16.0);

        cfg.osd_crosshair = false;
        let mut r_no_xhair = Renderer::new();
        r_no_xhair.render_flight(&quad, &cfg, track, sticks, 60, 16.0);
        assert_ne!(r_full.fb, r_no_xhair.fb, "disabling crosshair should change center pixels");

        cfg.osd_enabled = false;
        let mut r_no_osd = Renderer::new();
        r_no_osd.render_flight(&quad, &cfg, track, sticks, 60, 16.0);
        assert_ne!(r_no_xhair.fb, r_no_osd.fb, "disabling master OSD should hide remaining HUD elements");
    }

    #[test]
    fn test_cel_shaded_and_comic_ink_render_distinctly() {
        let track = &TRACKS[0];
        let mut cfg = Config::default();
        cfg.analog_filter = false;
        cfg.theme = VisualTheme::Summer;
        let mut quad = QuadState::spawn(track, &cfg);
        quad.pos = Vec3::new(-1.2, 2.4, 8.0);
        quad.on_ground = false;
        let sticks = StickInput { throttle: 0.5, yaw: 0.0, pitch: 0.0, roll: 0.0 };

        for (w, h) in [(320, 170), (640, 360)] {
            let mut r = Renderer::with_size(w, h);
            cfg.render_style = RenderStyle::Classic;
            r.render_flight(&quad, &cfg, track, sticks, 60, 1.0);
            let fb_classic = r.fb.clone();

            cfg.render_style = RenderStyle::CelShaded;
            r.render_flight(&quad, &cfg, track, sticks, 60, 1.0);
            let fb_cel = r.fb.clone();

            cfg.render_style = RenderStyle::ComicInk;
            r.render_flight(&quad, &cfg, track, sticks, 60, 1.0);
            let fb_comic = r.fb.clone();

            assert_ne!(fb_classic, fb_cel, "Cel-Shaded must differ from Classic at {w}x{h}");
            assert_ne!(fb_cel, fb_comic, "Comic Ink hatching must differ from Cel-Shaded at {w}x{h}");

            // Ensure Evening, Night, and Wireframe all render cleanly in Cel/Comic modes without panicking
            for th in [VisualTheme::Evening, VisualTheme::Night, VisualTheme::Wireframe] {
                cfg.theme = th;
                for detail in [true, false] {
                    cfg.detail_high = detail;
                    r.render_flight(&quad, &cfg, track, sticks, 60, 1.0);
                }
            }
            cfg.theme = VisualTheme::Summer;
            cfg.detail_high = true;
        }
    }

    #[test]
    fn test_controller_actions_adapt_to_hardware() {
        let none_acts = controller_actions(FlightControlSource::None, false, false);
        assert!(!none_acts.contains(&ControllerAction::ToggleRawDebug));
        assert!(!none_acts.contains(&ControllerAction::CalibrateSticks));
        assert!(none_acts.contains(&ControllerAction::ScanDevices));
        assert!(none_acts.contains(&ControllerAction::BtBriefing));

        let imu_acts = controller_actions(FlightControlSource::ImuSimplified, false, false);
        assert!(imu_acts.contains(&ControllerAction::ZeroImu));
        assert!(imu_acts.contains(&ControllerAction::BtBriefing));
        assert!(imu_acts.contains(&ControllerAction::ToggleRawDebug));
        assert!(!imu_acts.contains(&ControllerAction::BindAux));

        let ctrl_usb = controller_actions(FlightControlSource::Controller, false, false);
        assert!(ctrl_usb.contains(&ControllerAction::CalibrateSticks));
        assert!(ctrl_usb.contains(&ControllerAction::BindAux));
        assert!(!ctrl_usb.contains(&ControllerAction::BtBriefing));
        assert!(!ctrl_usb.contains(&ControllerAction::NextDevice));

        let ctrl_bt = controller_actions(FlightControlSource::Controller, false, true);
        assert!(ctrl_bt.contains(&ControllerAction::BtBriefing));
        assert!(!ctrl_bt.contains(&ControllerAction::NextDevice));

        let ctrl_bt_multi = controller_actions(FlightControlSource::Controller, true, true);
        assert!(ctrl_bt_multi.contains(&ControllerAction::BtBriefing));
        assert!(ctrl_bt_multi.contains(&ControllerAction::NextDevice));

        // Wi-Fi toggle is offered wherever Bluetooth matters (BT controller or pairing with none)
        assert!(ctrl_bt.contains(&ControllerAction::ToggleWifi));
        assert!(ctrl_bt_multi.contains(&ControllerAction::ToggleWifi));
        assert!(none_acts.contains(&ControllerAction::ToggleWifi));
        assert!(!ctrl_usb.contains(&ControllerAction::ToggleWifi));
        // Only the BT + multi-device list needs the scrolling rail
        assert!(ctrl_bt.len() <= CONTROLLER_VISIBLE_ROWS);
        assert!(ctrl_bt_multi.len() > CONTROLLER_VISIBLE_ROWS);
    }

    #[test]
    fn test_steam_sim_menus_render_across_resolutions() {
        let mut cfg = Config::default();
        let input = InputManager::new();
        let demo_bt = InputManager::demo_radio_for_preview();
        let quad = QuadState::spawn(&TRACKS[0], &cfg);

        for (w, h) in [(320, 170), (640, 360)] {
            let mut r = Renderer::with_size(w, h);
            for ui_theme in [UiTheme::Monokai, UiTheme::StickTime] {
                cfg.ui_theme = ui_theme;
                for vis in [VisualTheme::Summer, VisualTheme::Evening, VisualTheme::Night, VisualTheme::Wireframe] {
                    cfg.theme = vis;
                    for sel in 0..6 {
                        r.render_main_menu(&cfg, sel, &input, Some("720p"), 1.2);
                    }
                }
                for tab in SettingsTab::ALL {
                    r.render_settings_menu(&cfg, tab, 0, true, RateAxisTab::All, None, false, None, 0.5);
                    for row in 0..tab.row_count() {
                        r.render_settings_menu(&cfg, tab, row, false, RateAxisTab::All, None, false, None, 0.5);
                    }
                }
                for ax in RateAxisTab::ALL {
                    r.render_settings_menu(&cfg, SettingsTab::Rates, 0, false, ax, None, false, None, 0.5);
                    r.render_settings_menu(&cfg, SettingsTab::Rates, 3, false, ax, Some("720"), false, None, 0.0);
                }
                for row in 0..15 {
                    r.render_drone_tuning_menu(&cfg, row, 0.5);
                }
                r.render_pause_menu(&cfg, &quad, 0);
                r.render_controller_screen(&cfg, &input, 0, false, None, 0.5);
                r.render_controller_screen(&cfg, &input, 0, true, Some("Devices rescanned"), 0.5);
                r.render_controller_screen(&cfg, &demo_bt, 3, false, None, 0.5);
                r.render_controller_screen(&cfg, &demo_bt, 4, true, None, 0.5);
                for wifi in [
                    WifiUi { state: Some(true), auto_paused: false, busy: false },
                    WifiUi { state: Some(false), auto_paused: true, busy: false },
                    WifiUi { state: Some(false), auto_paused: false, busy: true },
                    WifiUi { state: None, auto_paused: false, busy: false },
                ] {
                    r.set_wifi_ui(wifi);
                    for sel in 0..8 {
                        r.render_controller_screen(&cfg, &demo_bt, sel, false, None, 0.5);
                    }
                    r.render_settings_menu(&cfg, SettingsTab::System, 9, false, RateAxisTab::All, None, false, None, 0.5);
                    r.render_settings_menu(&cfg, SettingsTab::System, 10, false, RateAxisTab::All, None, false, None, 0.5);
                }
                r.render_bt_briefing(&cfg, &demo_bt, false, Some("720p"), 0.5);
                r.render_bt_briefing(&cfg, &demo_bt, true, None, 0.5);
                for bt_ui in [
                    BtScanUi {
                        active: true,
                        scanning: true,
                        connecting: false,
                        remaining_secs: 6,
                        progress: 0.25,
                        devices: Vec::new(),
                        selected: 0,
                        status: "Scanning BT & USB...".to_string(),
                        bt_available: true,
                    },
                    BtScanUi {
                        active: true,
                        scanning: false,
                        connecting: true,
                        remaining_secs: 0,
                        progress: 1.0,
                        devices: vec![
                            crate::bt::BtDevice {
                                mac: "AA:BB:CC:DD:EE:01".into(),
                                name: "ELRS Joystick".into(),
                                state: BtDeviceState::ConnectedWaitingHid,
                                is_controller: true,
                            },
                            crate::bt::BtDevice {
                                mac: "AA:BB:CC:DD:EE:02".into(),
                                name: "ExpressLRS Joystick".into(),
                                state: BtDeviceState::Connecting,
                                is_controller: true,
                            },
                            crate::bt::BtDevice {
                                mac: "AA:BB:CC:DD:EE:03".into(),
                                name: "Xbox Wireless Controller".into(),
                                state: BtDeviceState::Paired,
                                is_controller: true,
                            },
                            crate::bt::BtDevice {
                                mac: "AA:BB:CC:DD:EE:04".into(),
                                name: "8BitDo Pro 2".into(),
                                state: BtDeviceState::Discovered,
                                is_controller: true,
                            },
                            crate::bt::BtDevice {
                                mac: "AA:BB:CC:DD:EE:05".into(),
                                name: "Desk Speaker".into(),
                                state: BtDeviceState::Discovered,
                                is_controller: false,
                            },
                        ],
                        selected: 4,
                        status: "Linking ExpressLRS Joystick...".to_string(),
                        bt_available: true,
                    },
                ] {
                    r.set_bt_scan_ui(bt_ui);
                    r.render_controller_screen(&cfg, &input, 0, false, None, 0.5);
                }
                r.set_bt_scan_ui(BtScanUi::default());
            }
            assert!(r.fb.iter().any(|&px| px != r.fb[0]));
        }
    }

    #[test]
    fn test_osd_rec_clears_imu_and_fov_presets_render() {
        // Verify REC indicator + drop shadow (8*s tall) sits strictly above "IMU" label (h - 39*s)
        for (h, s) in [(170, 1), (360, 2), (540, 3)] {
            let imu_label_y = h - 39 * s;
            let rec_imu_y = Renderer::osd_rec_y(h, s, true, true);
            assert!(
                rec_imu_y + 8 * s < imu_label_y,
                "REC (y={rec_imu_y}, bottom={}) must clear IMU label (y={imu_label_y}) at scale {s}",
                rec_imu_y + 8 * s
            );
            assert_eq!(Renderer::osd_rec_y(h, s, true, false), h - 41 * s);
            assert_eq!(Renderer::osd_rec_y(h, s, false, true), h - 11 * s);
        }

        // Render flight & Camera Settings across every FOV preset and verify focal shrinks monotonically
        let mut r = Renderer::with_size(320, 170);
        let mut cfg = Config::default();
        let track = &TRACKS[0];
        let mut quad = QuadState::spawn(track, &cfg);
        quad.control_source = FlightControlSource::ImuSimplified;
        quad.on_ground = false;
        quad.pos = Vec3::new(0.0, 2.5, 8.0);
        r.set_dvr_status(true, 1);

        let mut prev_focal = f32::MAX;
        for &preset in &FovPreset::ALL {
            cfg.fov_deg = preset.deg();
            r.render_flight(&quad, &cfg, track, StickInput::default(), 60, 0.5);
            assert!(r.focal < prev_focal, "wider FOV {}d should reduce focal length", preset.deg());
            assert!(r.focal > 50.0, "focal length {} too extreme for {}d", r.focal, preset.deg());
            prev_focal = r.focal;
            r.render_settings_menu(&cfg, SettingsTab::Camera, 1, false, RateAxisTab::All, None, false, None, 0.5);
        }
    }

    #[test]
    fn test_analog_interference_rf_model_and_wide_fov_frustum() {
        let meadow = &TRACKS[0];
        let dive = &TRACKS[2];
        let bando = &TRACKS[3];
        let mut cfg = Config::default();
        cfg.analog_filter = true;
        let mut q = QuadState::spawn(dive, &cfg);
        q.on_ground = false;

        // 1. Clear line-of-sight near center: near-zero interference & ~100% VTX LQ
        q.pos = Vec3::new(0.0, 5.0, 12.0);
        let clear = Renderer::compute_analog_interference(&q, dive);
        assert!(clear < 0.02, "clear LOS near start pad should have minimal static, got {clear:.3}");
        assert!(Renderer::vtx_link_quality(clear) >= 98);

        // 2. Inside map center range, behind solid concrete AND close to the ground (y = 0.45m):
        //    must remain mild & easily flyable initially AND even after hovering there 10s!
        let mut r = Renderer::with_size(320, 170);
        // 2a. Meadow central concrete silo (x=26..30, z=6..10) + hay bales at y=0.45m (~34m from pad)
        q.pos = Vec3::new(32.5, 0.45, 11.2);
        let center_silo_init = Renderer::compute_analog_interference(&q, meadow);
        assert!(
            center_silo_init > 0.05 && center_silo_init < 0.16,
            "inside map center behind silo & close to ground must stay light & flyable, got {center_silo_init:.3}"
        );
        let mut center_silo_dwell = 0.0_f32;
        for _ in 0..600 {
            center_silo_dwell = r.step_analog_interference(&q, meadow, 1.0 / 60.0);
        }
        assert!(
            center_silo_dwell < 0.24 && r.current_vtx_lq() >= 76,
            "staying behind object inside map center must never become unflyable: noise={center_silo_dwell:.3}, lq={}%",
            r.current_vtx_lq()
        );

        // 2b. Bando main hall concrete wall (x=11..14, z=24..64) + low barriers at y=0.45m (~41m from pad)
        r.reset_stick_trail();
        q.pos = Vec3::new(15.5, 0.45, 38.0);
        let bando_center = Renderer::compute_analog_interference(&q, bando);
        assert!(
            bando_center < 0.16,
            "inside Bando center range behind concrete wall & close to ground must stay light, got {bando_center:.3}"
        );

        // 2c. Just behind central 26m Dive Tower (z=52m, y=0.5m close to ground): completely flyable!
        q.pos = Vec3::new(0.0, 0.50, 52.0);
        let tower_close = Renderer::compute_analog_interference(&q, dive);
        assert!(
            tower_close > 0.10 && tower_close < 0.22,
            "dive pullout close to ground behind central tower must remain very flyable, got {tower_close:.3}"
        );

        // 3. Further out (z=84m) behind the concrete Dive Tower:
        //    initial pass is still flyable, while staying behind it too long escalates heavily!
        r.reset_stick_trail();
        q.pos = Vec3::new(0.0, 4.0, 84.0);
        let far_occ_init = Renderer::compute_analog_interference(&q, dive);
        assert!(
            far_occ_init > 0.20 && far_occ_init < 0.36,
            "initial pass further out behind tower should be snowy yet flyable, got {far_occ_init:.3}"
        );
        let mut early = 0.0_f32;
        for _ in 0..18 {
            early = r.step_analog_interference(&q, dive, 1.0 / 60.0);
        }
        assert!(early < 0.36, "brief 0.3s pass further out behind tower must stay flyable, got {early:.3}");
        let early_lq = r.current_vtx_lq();
        let mut mid = 0.0_f32;
        for _ in 0..240 {
            mid = r.step_analog_interference(&q, dive, 1.0 / 60.0);
        }
        let mut late = 0.0_f32;
        for _ in 0..360 {
            late = r.step_analog_interference(&q, dive, 1.0 / 60.0);
        }
        let late_lq = r.current_vtx_lq();
        assert!(
            mid > early + 0.10 && late > mid + 0.08 && late > 0.65,
            "further out while staying behind object too long must escalate heavily: early={early:.3}, mid={mid:.3}, late={late:.3}"
        );
        assert!(
            late_lq + 25 < early_lq,
            "VTX LQ must drop sharply when lingering behind distant obstacle: early={early_lq}%, late={late_lq}%"
        );

        // 4. Returning to clear LOS recovers dwell & restores crisp VTX LQ
        q.pos = Vec3::new(0.0, 5.0, 12.0);
        for _ in 0..120 {
            r.step_analog_interference(&q, dive, 1.0 / 60.0);
        }
        assert!(
            r.current_vtx_lq() >= 98,
            "returning to clear LOS must restore VTX LQ, got {}%",
            r.current_vtx_lq()
        );

        // 5. Further out AND too low to the ground (horiz_dist = 94m, y = 0.35m):
        //    adds Fresnel multipath vs high altitude, and lingering too low & far escalates heavily!
        q.pos = Vec3::new(94.0, 0.35, 0.0);
        let low_far = Renderer::compute_analog_interference(&q, dive);
        q.pos = Vec3::new(94.0, 8.0, 0.0);
        let high_far = Renderer::compute_analog_interference(&q, dive);
        assert!(
            low_far > high_far + 0.12,
            "low-to-ground further out ({low_far:.3}) must add Fresnel multipath over high ({high_far:.3})"
        );
        r.reset_stick_trail();
        q.pos = Vec3::new(94.0, 0.35, 0.0);
        let mut low_far_dwell = 0.0_f32;
        for _ in 0..540 {
            low_far_dwell = r.step_analog_interference(&q, dive, 1.0 / 60.0);
        }
        assert!(
            low_far_dwell > 0.58,
            "staying too low to the ground while further out must worsen into heavy breakup, got {low_far_dwell:.3}"
        );
        // Climbing to altitude at the same distance recovers clean flyable video
        q.pos = Vec3::new(94.0, 8.0, 0.0);
        for _ in 0..120 {
            r.step_analog_interference(&q, dive, 1.0 / 60.0);
        }
        assert!(
            r.current_vtx_lq() >= 90,
            "climbing up from low-ground multipath should recover VTX LQ, got {}%",
            r.current_vtx_lq()
        );

        // 6. On the ground even far out behind the concrete tower: NEVER worsens over time;
        //    stays slight, realistic, randomly fluctuating interference
        q.pos = Vec3::new(0.0, 0.05, 84.0);
        q.on_ground = true;
        r.reset_stick_trail();
        let mut min_g = 1.0_f32;
        let mut max_g = 0.0_f32;
        let mut last_g = 0.0_f32;
        for _ in 0..600 {
            let g = r.step_analog_interference(&q, dive, 1.0 / 60.0);
            min_g = min_g.min(g);
            max_g = max_g.max(g);
            last_g = g;
        }
        assert!(
            max_g < 0.24 && last_g < 0.24,
            "on-ground behind tower must stay slight interference (never escalate), max={max_g:.3}, last={last_g:.3}"
        );
        assert!(
            max_g - min_g > 0.012,
            "on-ground interference should vary slightly at random, range={min_g:.3}..{max_g:.3}"
        );
        assert!(
            r.current_vtx_lq() >= 76,
            "on-ground VTX LQ should stay readable, got {}%",
            r.current_vtx_lq()
        );

        // 7. Pause-safety: calling render_flight repeatedly with unchanged flight_time & pos
        //    must NOT advance bad-signal dwell
        q.pos = Vec3::new(0.0, 4.0, 84.0);
        q.on_ground = false;
        q.flight_time = 10.0;
        r.reset_stick_trail();
        r.render_flight(&q, &cfg, dive, StickInput::default(), 60, 0.5);
        let dwell_before = r.analog_bad_dwell;
        for _ in 0..120 {
            r.render_flight(&q, &cfg, dive, StickInput::default(), 60, 0.5);
        }
        assert_eq!(
            r.analog_bad_dwell, dwell_before,
            "bad-signal dwell must not advance while paused"
        );

        // 8. Out-of-bounds far past level edge: heavy RF breakup
        q.pos = Vec3::new(145.0, 12.0, 0.0);
        let oob = Renderer::compute_analog_interference(&q, dive);
        assert!(oob > 0.70, "out-of-bounds should cause heavy analog breakup, got {oob:.3}");

        // 9. VTX OSD placement strictly clears battery voltage & stick overlay across all scales
        for (h, s) in [(170, 1), (360, 2), (540, 3)] {
            for stick_vis in [true, false] {
                let batt_y = if stick_vis { h - 41 * s } else { h - 11 * s };
                let vtx_y = Renderer::osd_vtx_y(h, s, stick_vis, true);
                assert!(
                    vtx_y + 8 * s < batt_y,
                    "VTX OSD (y={vtx_y}) must sit strictly above battery voltage (y={batt_y}) at scale {s}"
                );
                assert_eq!(Renderer::osd_vtx_y(h, s, stick_vis, false), batt_y);
            }
        }

        // 10. Render across interference levels & VTX OSD bar states (zero panics)
        for level in [0.0_f32, 0.15, 0.30, 0.55, 0.90] {
            r.apply_analog_filter(level);
            r.draw_vtx_signal_osd(4, Renderer::osd_vtx_y(170, 1, true, true), Renderer::vtx_link_quality(level), 1);
        }

        // 11. Wide-FOV (173d) frustum culling must NOT drop a structure visible near the right edge
        //     Dive Tower core sits at x=-3..3, y=0..26, z=44..50. Place camera at x=-20, y=5, z=36
        //     so rel.x = +20, rel.z = +11 -> |x|/z = 1.82 > old hardcoded 1.55, yet squarely in 173d FOV!
        cfg.analog_filter = false;
        cfg.fov_deg = FovPreset::Air16x9_173.deg();
        cfg.render_style = RenderStyle::CelShaded;
        let mut r_fov = Renderer::with_size(320, 170);
        q.pos = Vec3::new(-20.0, 5.0, 36.0);
        q.rot = Quat::IDENTITY;
        r_fov.render_flight(&q, &cfg, dive, StickInput::default(), 60, 1.0);
        // Right half of the screen must contain Z-buffer pixels from the Dive Tower!
        let mut right_edge_z_hits = 0usize;
        for y in 20..150 {
            for x in 200..318 {
                if r_fov.zbuf[y * 320 + x] > 0 {
                    right_edge_z_hits += 1;
                }
            }
        }
        assert!(
            right_edge_z_hits > 100,
            "Wide-FOV object near right screen edge must remain rendered (not abruptly culled), z_hits={right_edge_z_hits}"
        );
    }

    #[test]
    fn test_bot_drones_render_cloned_quad_classes_and_pb_osd() {
        let track = &TRACKS[0];
        let mut cfg = Config::default();
        cfg.game_mode = GameMode::Race;
        cfg.bot_difficulty = BotDifficulty::Hard;
        cfg.analog_filter = false;
        cfg.best_laps_ms[0] = 14_250;

        let mut quad = QuadState::spawn(track, &cfg);
        quad.armed = true;
        quad.pos = Vec3::new(0.0, 2.0, 0.0);
        quad.rot = Quat::IDENTITY;

        let mut bots = BotSwarm::spawn(track, &cfg);
        // Place both bots squarely in front of the camera
        bots.bots[0].pos = Vec3::new(-1.0, 2.2, 5.0);
        bots.bots[1].pos = Vec3::new(1.0, 2.2, 5.5);

        for qc in [
            QuadClass::Whoop65,
            QuadClass::Mobula6FreestyleHD,
            QuadClass::Air75II,
            QuadClass::Mobula7FreestyleHD,
            QuadClass::Meteor75ProII,
            QuadClass::Toothpick3,
            QuadClass::Freestyle5,
            QuadClass::Racer5,
        ] {
            cfg.quad = qc;
            let mut r_without = Renderer::with_size(320, 170);
            let mut r_with = Renderer::with_size(320, 170);
            r_without.render_flight_with_bots(&quad, &cfg, track, StickInput::default(), 60, 1.0, None);
            r_with.render_flight_with_bots(&quad, &cfg, track, StickInput::default(), 60, 1.0, Some(&bots));
            let diff_px = r_without
                .fb
                .iter()
                .zip(r_with.fb.iter())
                .filter(|(a, b)| a != b)
                .count();
            assert!(
                diff_px > 40,
                "Bot clones of {qc:?} should visibly render in 3D + OSD, diff_px={diff_px}"
            );
        }
    }

    #[test]
    fn test_hdzero_visual_filter_and_osd_toggled_by_mobula7() {
        let track = &TRACKS[0];

        // 1. Clean LOS HDZero filter preserves progressive brightness (no dark odd-row NTSC scanlines)
        let solid = rgb565(64, 160, 224);
        let mut r_analog = Renderer::with_size(320, 170);
        let mut r_hdz = Renderer::with_size(320, 170);
        r_analog.fb.fill(solid);
        r_hdz.fb.fill(solid);
        r_analog.apply_analog_filter(0.0);
        r_hdz.apply_hdzero_filter(0.0);
        assert_ne!(
            r_analog.fb[85 * 320 + 160],
            solid,
            "Analog filter should darken odd NTSC scanlines"
        );
        // Most center progressive pixels on HDZero remain full brightness (only ~1/256 micro-dither)
        let center_unchanged = (120..200)
            .filter(|&x| r_hdz.fb[85 * 320 + x] == solid)
            .count();
        assert!(
            center_unchanged >= 74,
            "Clean LOS HDZero must stay progressive without dark NTSC scanlines, unchanged={center_unchanged}/80"
        );

        // 2. Degraded RF HDZero filter injects crisp digital chroma/slice interference while keeping vivid color
        let vivid_blue = rgb565(32, 96, 240);
        r_hdz.fb.fill(vivid_blue);
        r_hdz.apply_hdzero_filter(0.70);
        let mut glitch_px = 0usize;
        let mut vivid_kept = 0usize;
        for &c in &r_hdz.fb {
            if c != vivid_blue {
                glitch_px += 1;
            } else {
                vivid_kept += 1;
            }
        }
        assert!(glitch_px > 1200, "Heavy HDZero RF interference must produce visible digital glitch slices/sparklies, glitch_px={glitch_px}");
        assert!(vivid_kept > 10_000, "HDZero must preserve vivid scene color rather than desaturating entire frame to B&W, vivid_kept={vivid_kept}");

        // Exercise full HDZero interference sweep + 4-antenna diversity widget without panics
        for level in [0.0_f32, 0.15, 0.35, 0.65, 0.92] {
            r_hdz.apply_hdzero_filter(level);
            r_hdz.draw_hdzero_vtx_osd(
                4,
                Renderer::osd_vtx_y(170, 1, true, true),
                Renderer::vtx_link_quality(level),
                Quat::IDENTITY,
                1,
            );
        }

        // 3. HDZero OSD elements toggle automatically on Mobula7 & Mobula6 Freestyle HD and revert on other quads
        for (w, h) in [(320usize, 170usize), (640, 360), (960, 540)] {
            let mut cfg_air = Config::default();
            cfg_air.set_quad(QuadClass::Air75II);
            cfg_air.set_battery_pack(BatteryPack::LavaII480);
            cfg_air.analog_filter = false;

            for hdz_quad in [QuadClass::Mobula7FreestyleHD, QuadClass::Mobula6FreestyleHD] {
                let mut cfg_mob = cfg_air.clone();
                cfg_mob.set_quad(hdz_quad);
                if hdz_quad == QuadClass::Mobula7FreestyleHD {
                    cfg_mob.set_battery_pack(BatteryPack::LavaII480);
                }

                let mut q = QuadState::spawn(track, &cfg_mob);
                q.armed = true;
                q.on_ground = false;
                q.pos = Vec3::new(0.0, 4.0, 0.0);
                q.rot = Quat::IDENTITY;
                q.throttle_pct = 45;

                let mut r_air = Renderer::with_size(w, h);
                let mut r_mob = Renderer::with_size(w, h);
                r_air.render_flight(&q, &cfg_air, track, StickInput::default(), 60, 1.0);
                r_mob.render_flight(&q, &cfg_mob, track, StickInput::default(), 60, 1.0);

                // Top HDZero goggle bar region (y = 0..14*s, between Mode and Timer, and between Timer and THR)
                let s = (w / 320).max(1);
                let cx = w / 2;
                let mut top_hdz_diff = 0usize;
                for y in 0..(14 * s) {
                    for x in (cx - 98 * s)..(cx - 40 * s) {
                        if r_air.fb[y * w + x] != r_mob.fb[y * w + x] {
                            top_hdz_diff += 1;
                        }
                    }
                    for x in (cx + 40 * s)..(cx + 98 * s) {
                        if r_air.fb[y * w + x] != r_mob.fb[y * w + x] {
                            top_hdz_diff += 1;
                        }
                    }
                }
                assert!(
                    top_hdz_diff > 40 * s * s,
                    "{hdz_quad:?} must render HDZero top-bar goggle OSD at {w}x{h}, diff={top_hdz_diff}"
                );

                // Disabling master OSD hides HDZero OSD elements cleanly
                let mut cfg_no_osd = cfg_mob.clone();
                cfg_no_osd.osd_enabled = false;
                let mut r_no_osd = Renderer::with_size(w, h);
                r_no_osd.render_flight(&q, &cfg_no_osd, track, StickInput::default(), 60, 1.0);
                assert_ne!(r_mob.fb, r_no_osd.fb);
            }
        }
    }

    #[test]
    fn test_vtx_power_rf_interference_ordering() {
        let dive = &TRACKS[2];
        let cfg = Config::default();
        let mut q = QuadState::spawn(dive, &cfg);
        q.on_ground = false;

        // 1. Mid-range occluded position behind Dive Tower (z=68m): strict Pit > 25mW > 100mW > 200mW > 400mW
        q.pos = Vec3::new(0.0, 4.0, 68.0);
        let n_pit = Renderer::compute_analog_interference_with_vtx(&q, dive, VtxPower::Pit);
        let n_25 = Renderer::compute_analog_interference_with_vtx(&q, dive, VtxPower::Mw25);
        let n_100 = Renderer::compute_analog_interference_with_vtx(&q, dive, VtxPower::Mw100);
        let n_200 = Renderer::compute_analog_interference_with_vtx(&q, dive, VtxPower::Mw200);
        let n_400 = Renderer::compute_analog_interference_with_vtx(&q, dive, VtxPower::Mw400);
        assert!(
            n_pit > n_25 && n_25 > n_100 && n_100 > n_200 && n_200 > n_400,
            "VTX RF interference must strictly follow Pit({n_pit:.3}) > 25mW({n_25:.3}) > 100mW({n_100:.3}) > 200mW({n_200:.3}) > 400mW({n_400:.3})"
        );
        assert!(
            (n_200 - Renderer::compute_analog_interference(&q, dive)).abs() < 1e-6,
            "default compute_analog_interference must match 200mW baseline"
        );

        // 2. Near-field Pit mode breakup past ~15-25m even in clear LOS
        q.pos = Vec3::new(26.0, 4.0, 0.0);
        let pit_near = Renderer::compute_analog_interference_with_vtx(&q, dive, VtxPower::Pit);
        let mw200_near = Renderer::compute_analog_interference_with_vtx(&q, dive, VtxPower::Mw200);
        assert!(
            pit_near > 0.40 && mw200_near < 0.02,
            "Pit mode should break up past ~15-25m (got {pit_near:.3}) while 200mW stays crystal-clear ({mw200_near:.3})"
        );

        // 3. Stateful step_analog_interference_with_vtx preserves strict ordering
        q.pos = Vec3::new(0.0, 4.0, 68.0);
        let mut prev = 2.0_f32;
        for pwr in [
            VtxPower::Pit,
            VtxPower::Mw25,
            VtxPower::Mw100,
            VtxPower::Mw200,
            VtxPower::Mw400,
        ] {
            let mut r = Renderer::with_size(320, 170);
            let mut val = 0.0_f32;
            for _ in 0..60 {
                val = r.step_analog_interference_with_vtx(&q, dive, 1.0 / 60.0, pwr);
            }
            assert!(
                val < prev,
                "stepped interference for {pwr:?} ({val:.3}) must be strictly lower than lower VTX power ({prev:.3})"
            );
            prev = val;
        }
    }

    #[test]
    fn test_camera_hardware_profiles_render_distinctly() {
        let track = &TRACKS[0];
        let mut cfg = Config::default();
        cfg.camera_tilt_deg = 30;
        cfg.osd_enabled = false;
        cfg.analog_filter = false;

        let mut quad = QuadState::spawn(track, &cfg);
        quad.armed = true;
        quad.on_ground = false;
        quad.pos = Vec3::new(-1.2, 2.6, 8.0);
        let sticks = StickInput { throttle: 0.5, yaw: 0.0, pitch: 0.0, roll: 0.0 };

        let profiles = [
            CameraProfile::C03,
            CameraProfile::Pinchy,
            CameraProfile::AirCam,
            CameraProfile::HdZero,
        ];
        let mut frames: Vec<(CameraProfile, Vec<u16>)> = Vec::new();
        for &prof in &profiles {
            cfg.camera_profile = prof;
            let mut r = Renderer::with_size(320, 170);
            r.render_flight(&quad, &cfg, track, sticks, 60, 1.0);
            frames.push((prof, r.fb.clone()));
        }

        for i in 0..frames.len() {
            for j in (i + 1)..frames.len() {
                assert_ne!(
                    frames[i].1, frames[j].1,
                    "CameraProfile {:?} and {:?} must render distinct color/optics",
                    frames[i].0, frames[j].0
                );
            }
        }
    }

    #[test]
    fn test_low_angle_prop_visibility_zero_vs_high_tilt() {
        let track = &TRACKS[0];
        let mut cfg = Config::default();
        cfg.osd_enabled = false;
        cfg.analog_filter = false;

        let mut quad = QuadState::spawn(track, &cfg);
        quad.on_ground = false;
        quad.pos = Vec3::new(0.0, 3.5, 8.0);

        // Verify direct low-angle prop overlay modifies bottom corners at 0 deg tilt (both stopped and spinning)
        // and leaves framebuffer completely untouched at 45 deg tilt.
        let backdrop = rgb565(70, 130, 90);
        cfg.camera_tilt_deg = 45;
        let mut r_high = Renderer::with_size(320, 170);
        r_high.fb.fill(backdrop);
        quad.armed = true;
        quad.motor_thr = 0.55;
        r_high.draw_low_angle_props(&quad, &cfg);
        assert!(
            r_high.fb.iter().all(|&px| px == backdrop),
            "45 deg camera tilt must have zero prop intrusion in frame"
        );

        cfg.camera_tilt_deg = 0;
        // Stationary disarmed blades
        let mut r_stopped = Renderer::with_size(320, 170);
        r_stopped.fb.fill(backdrop);
        quad.armed = false;
        quad.motor_thr = 0.0;
        r_stopped.draw_low_angle_props(&quad, &cfg);

        // Spinning armed blur disc + rolling-shutter streaks
        let mut r_spin = Renderer::with_size(320, 170);
        r_spin.fb.fill(backdrop);
        quad.armed = true;
        quad.motor_thr = 0.60;
        quad.flight_time = 1.25;
        r_spin.draw_low_angle_props(&quad, &cfg);

        let mut left_corner_px = 0usize;
        let mut right_corner_px = 0usize;
        for y in 125..170 {
            for x in 0..115 {
                if r_spin.fb[y * 320 + x] != backdrop {
                    left_corner_px += 1;
                }
            }
            for x in 205..320 {
                if r_spin.fb[y * 320 + x] != backdrop {
                    right_corner_px += 1;
                }
            }
        }
        assert!(
            left_corner_px > 120 && right_corner_px > 120,
            "0 deg camera tilt must render front-left ({left_corner_px}) and front-right ({right_corner_px}) props in bottom corners"
        );
        assert_ne!(
            r_stopped.fb, r_spin.fb,
            "stationary 3-blade silhouette must differ from spinning prop blur disc"
        );

        // Stock 25 deg camera tilt must also show front props/ducts in both bottom corners (less than 0 deg)
        cfg.camera_tilt_deg = 25;
        let mut r_25_stopped = Renderer::with_size(320, 170);
        r_25_stopped.fb.fill(backdrop);
        quad.armed = false;
        quad.motor_thr = 0.0;
        r_25_stopped.draw_low_angle_props(&quad, &cfg);

        let mut r_25_spin = Renderer::with_size(320, 170);
        r_25_spin.fb.fill(backdrop);
        quad.armed = true;
        quad.motor_thr = 0.60;
        r_25_spin.draw_low_angle_props(&quad, &cfg);

        let mut left_25 = 0usize;
        let mut right_25 = 0usize;
        for y in 125..170 {
            for x in 0..115 {
                if r_25_spin.fb[y * 320 + x] != backdrop {
                    left_25 += 1;
                }
            }
            for x in 205..320 {
                if r_25_spin.fb[y * 320 + x] != backdrop {
                    right_25 += 1;
                }
            }
        }
        assert!(
            left_25 > 40 && right_25 > 40,
            "25 deg stock camera tilt must render front-left ({left_25}) and front-right ({right_25}) props in bottom corners"
        );
        assert!(
            left_corner_px > left_25 && right_corner_px > right_25,
            "0 deg tilt ({left_corner_px}/{right_corner_px}) must show more prop intrusion than 25 deg ({left_25}/{right_25})"
        );
        assert_ne!(
            r_25_stopped.fb, r_25_spin.fb,
            "25 deg stationary and spinning props must render distinctly"
        );
    }

    #[test]
    fn test_directional_hit_indicator_renders_only_hit_side_and_scales_with_impact() {
        let track = &TRACKS[0];
        let cfg = Config::default();
        let backdrop = rgb565(60, 110, 140);

        // 1. Left-only hit modifies left edge exclusively
        let mut q_left = QuadState::spawn(track, &cfg);
        q_left.hit_edge_left = 0.8;
        let mut r_left = Renderer::with_size(320, 170);
        r_left.fb.fill(backdrop);
        r_left.draw_directional_hit_indicator(&q_left);

        let count_rect = |fb: &[u16], x0: usize, x1: usize, y0: usize, y1: usize| -> usize {
            let mut n = 0usize;
            for y in y0..y1 {
                for x in x0..x1 {
                    if fb[y * 320 + x] != backdrop {
                        n += 1;
                    }
                }
            }
            n
        };
        assert!(count_rect(&r_left.fb, 0, 40, 60, 110) > 100, "Left edge must glow red");
        assert_eq!(count_rect(&r_left.fb, 280, 320, 60, 110), 0, "Right edge must stay untouched");
        assert_eq!(count_rect(&r_left.fb, 120, 200, 0, 30), 0, "Top center must stay untouched");
        assert_eq!(count_rect(&r_left.fb, 120, 200, 140, 170), 0, "Bottom center must stay untouched");

        // 2. Bottom-only hit modifies bottom edge exclusively
        let mut q_bot = QuadState::spawn(track, &cfg);
        q_bot.hit_edge_bottom = 0.8;
        let mut r_bot = Renderer::with_size(320, 170);
        r_bot.fb.fill(backdrop);
        r_bot.draw_directional_hit_indicator(&q_bot);

        assert!(count_rect(&r_bot.fb, 120, 200, 140, 170) > 100, "Bottom edge must glow red");
        assert_eq!(count_rect(&r_bot.fb, 120, 200, 0, 30), 0, "Top edge must stay untouched");
        assert_eq!(count_rect(&r_bot.fb, 0, 40, 60, 110), 0, "Left edge center must stay untouched");
        assert_eq!(count_rect(&r_bot.fb, 280, 320, 60, 110), 0, "Right edge center must stay untouched");

        // 3. Stronger impact intensity paints more pixels / deeper red shift than weaker impact
        let mut q_weak = QuadState::spawn(track, &cfg);
        q_weak.hit_edge_left = 0.25;
        let mut r_weak = Renderer::with_size(320, 170);
        r_weak.fb.fill(backdrop);
        r_weak.draw_directional_hit_indicator(&q_weak);

        let mut q_strong = QuadState::spawn(track, &cfg);
        q_strong.hit_edge_left = 0.95;
        let mut r_strong = Renderer::with_size(320, 170);
        r_strong.fb.fill(backdrop);
        r_strong.draw_directional_hit_indicator(&q_strong);

        let weak_px = count_rect(&r_weak.fb, 0, 50, 60, 110);
        let strong_px = count_rect(&r_strong.fb, 0, 50, 60, 110);
        let red_ch = |c: u16| (c >> 11) & 0x1F;
        assert!(
            strong_px > weak_px,
            "Stronger hit ({strong_px} px) must span deeper than weaker hit ({weak_px} px)"
        );
        assert!(
            red_ch(r_strong.fb[85 * 320]) > red_ch(r_weak.fb[85 * 320]),
            "Stronger hit must produce deeper red intensity at edge"
        );
    }

    #[test]
    fn test_close_object_no_near_plane_clipping() {
        use crate::tracks::{Structure, StructureColor, Track};
        static WALL: [Structure; 1] = [Structure::aabb(-2.0, 0.0, 2.0, 2.0, 4.0, 4.0, StructureColor::Concrete)];
        let track = Track {
            name: "Close Wall",
            subtitle: "Near-plane clipping test",
            start_pos: Vec3::ZERO,
            start_yaw: 0.0,
            gates: &[],
            structures: &WALL,
        };
        let mut cfg = Config::default();
        cfg.analog_filter = false;
        cfg.camera_tilt_deg = 0;

        let mut r = Renderer::with_size(960, 540);
        // Camera at 0.045m in front of the wall (smallest tinywhoop collision half-height)
        let cam_pos = Vec3::new(0.0, 2.0, 2.0 - 0.045);
        r.render_world_scene(cam_pos, Quat::IDENTITY, &cfg, &track, None);

        // Center of the screen must hit the wall face (high Z-buffer value, not clipped away!)
        let center_z = r.zbuf[270 * 960 + 480];
        assert!(
            center_z > 10_000,
            "Wall face at 0.045m must not clip behind NEAR_Z; got center zbuf={center_z}"
        );
    }

    #[test]
    fn test_altitude_rf_recovery_bounds_cutout_antennas_and_vtx_channels() {
        let dive = &TRACKS[2];
        let bando = &TRACKS[3];
        let mut cfg = Config::default();
        let mut q = QuadState::spawn(dive, &cfg);
        q.on_ground = false;
        q.rot = Quat::IDENTITY;

        // 1. Flying up high enough improves signal (escapes ground clutter & extends 5.8 GHz link)
        let low_params = VtxRfParams::from_power(VtxPower::Mw25);
        q.pos = Vec3::new(82.0, 2.5, 0.0);
        let n_low_alt = Renderer::compute_analog_interference_full(&q, dive, low_params);
        q.pos = Vec3::new(82.0, 26.0, 0.0);
        let n_high_alt = Renderer::compute_analog_interference_full(&q, dive, low_params);
        assert!(
            n_low_alt > n_high_alt + 0.10,
            "climbing high at range must noticeably improve signal: low={n_low_alt:.3}, high={n_high_alt:.3}"
        );

        // 2. Inside playable map bounds, even worst-case Pit + Linear + Wi-Fi + dwell stays usable (<= 0.76);
        //    only flying beyond map bounds ramps to complete cutout (> 0.90 -> 1.00)
        let bounds_r = dive.map_bounds_radius();
        let worst_in = VtxRfParams {
            power: VtxPower::Pit,
            antenna: VtxAntenna::LinearDipole,
            channel: VtxChannel::R4,
            channel_sim: true,
            bot_splatter: 0.35,
            sim_time: 1.5,
        };
        q.pos = Vec3::new(0.0, 1.0, bounds_r - 2.0);
        let mut r = Renderer::with_size(320, 170);
        let mut in_bounds_dwell = 0.0_f32;
        for _ in 0..600 {
            in_bounds_dwell = r.step_analog_interference_full(&q, dive, 1.0 / 60.0, worst_in);
        }
        assert!(
            in_bounds_dwell <= 0.765,
            "inside map bounds interference must stay capped/usable (<=0.76), got {in_bounds_dwell:.3}"
        );

        // Past map bounds (even with 400mW + TBS Triumph Pro + high altitude): complete cutout!
        let best_gear = VtxRfParams {
            power: VtxPower::Mw400,
            antenna: VtxAntenna::TbsTriumphPro,
            channel: VtxChannel::R1,
            channel_sim: true,
            bot_splatter: 0.0,
            sim_time: 0.0,
        };
        q.pos = Vec3::new(bounds_r + 52.0, 24.0, 0.0);
        let oob_cutout = Renderer::compute_analog_interference_full(&q, dive, best_gear);
        assert!(
            oob_cutout >= 0.98,
            "flying well past out-of-map bounds must cut out completely, got {oob_cutout:.3}"
        );

        // Filter check: in-bounds usable cap (0.75) preserves scene detail vs out-of-bounds cutout (1.0)
        let vivid_blue = rgb565(32, 96, 240);
        let mut r_hdz = Renderer::with_size(320, 170);
        r_hdz.fb.fill(vivid_blue);
        r_hdz.apply_hdzero_filter(0.75);
        let kept_in_bounds = r_hdz.fb.iter().filter(|&&c| c == vivid_blue).count();
        r_hdz.fb.fill(vivid_blue);
        r_hdz.apply_hdzero_filter(1.0);
        let kept_oob = r_hdz.fb.iter().filter(|&&c| c == vivid_blue).count();
        assert!(
            kept_in_bounds > 15_000 && kept_oob < 5_000,
            "HDZero must stay usable inside bounds (kept={kept_in_bounds}) and cut out past bounds (kept={kept_oob})"
        );

        // 3. VTX Antenna ordering & linear vs CP banking cross-polarization fade
        q.pos = Vec3::new(0.0, 4.0, 68.0);
        q.rot = Quat::IDENTITY;
        let mut prev_ant_noise = 2.0_f32;
        for &ant in &VtxAntenna::ALL {
            let p = VtxRfParams { antenna: ant, ..VtxRfParams::from_power(VtxPower::Mw200) };
            let n = Renderer::compute_analog_interference_full(&q, dive, p);
            assert!(
                n < prev_ant_noise,
                "upgraded antenna {ant:?} ({n:.3}) must outperform previous ({prev_ant_noise:.3})"
            );
            prev_ant_noise = n;
        }
        // Knife-edge 90 deg roll at 55m open LOS: Linear Dipole fades, RHCP stays crystal-clear
        q.pos = Vec3::new(55.0, 16.0, 0.0);
        q.rot = Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), std::f32::consts::FRAC_PI_2);
        let n_lin_bank = Renderer::compute_analog_interference_full(
            &q,
            dive,
            VtxRfParams { antenna: VtxAntenna::LinearDipole, ..VtxRfParams::from_power(VtxPower::Mw200) },
        );
        let n_cp_bank = Renderer::compute_analog_interference_full(
            &q,
            dive,
            VtxRfParams { antenna: VtxAntenna::TrueRcSingularity, ..VtxRfParams::from_power(VtxPower::Mw200) },
        );
        assert!(
            n_lin_bank > n_cp_bank + 0.05 && n_cp_bank < 0.01,
            "CP antenna must eliminate linear banking fade: linear={n_lin_bank:.3}, cp={n_cp_bank:.3}"
        );

        // 4. VTX Channel realistic simulation: OFF by default has zero effect; ON differentiates R1/R4/R8
        q.rot = Quat::IDENTITY;
        q.pos = Vec3::new(42.0, 3.0, 0.0);
        let r1_off = Renderer::compute_analog_interference_full(
            &q,
            bando,
            VtxRfParams { channel: VtxChannel::R1, channel_sim: false, ..VtxRfParams::from_power(VtxPower::Mw200) },
        );
        let r4_off = Renderer::compute_analog_interference_full(
            &q,
            bando,
            VtxRfParams { channel: VtxChannel::R4, channel_sim: false, ..VtxRfParams::from_power(VtxPower::Mw200) },
        );
        assert!(
            (r1_off - r4_off).abs() < 1e-6,
            "with vtx_channel_sim OFF, channels must behave identically: R1={r1_off:.3}, R4={r4_off:.3}"
        );

        let r1_bando = Renderer::compute_analog_interference_full(
            &q,
            bando,
            VtxRfParams { channel: VtxChannel::R1, channel_sim: true, sim_time: 1.0, ..VtxRfParams::from_power(VtxPower::Mw200) },
        );
        let r4_bando = Renderer::compute_analog_interference_full(
            &q,
            bando,
            VtxRfParams { channel: VtxChannel::R4, channel_sim: true, sim_time: 1.0, ..VtxRfParams::from_power(VtxPower::Mw200) },
        );
        let r8_bando = Renderer::compute_analog_interference_full(
            &q,
            bando,
            VtxRfParams { channel: VtxChannel::R8, channel_sim: true, sim_time: 1.0, ..VtxRfParams::from_power(VtxPower::Mw200) },
        );
        assert!(
            r4_bando > r1_bando + 0.05 && r4_bando > r8_bando + 0.05,
            "in Wi-Fi-heavy Bando, R4 ({r4_bando:.3}) must suffer more Wi-Fi interference than R1 ({r1_bando:.3}) and R8 ({r8_bando:.3})"
        );
        // Climbing high in Bando clears ground-level 5 GHz Wi-Fi on R4
        q.pos = Vec3::new(42.0, 26.0, 0.0);
        let r4_bando_high = Renderer::compute_analog_interference_full(
            &q,
            bando,
            VtxRfParams { channel: VtxChannel::R4, channel_sim: true, sim_time: 1.0, ..VtxRfParams::from_power(VtxPower::Mw200) },
        );
        assert!(
            r4_bando > r4_bando_high + 0.04,
            "climbing high in Bando must clear ground-level Wi-Fi noise: low={r4_bando:.3}, high={r4_bando_high:.3}"
        );

        // Behind concrete Dive Tower: lower-frequency R1 penetrates better than high-band-edge R8
        q.pos = Vec3::new(0.0, 4.0, 68.0);
        let r1_pen = Renderer::compute_analog_interference_full(
            &q,
            dive,
            VtxRfParams { channel: VtxChannel::R1, channel_sim: true, ..VtxRfParams::from_power(VtxPower::Mw200) },
        );
        let r8_pen = Renderer::compute_analog_interference_full(
            &q,
            dive,
            VtxRfParams { channel: VtxChannel::R8, channel_sim: true, ..VtxRfParams::from_power(VtxPower::Mw200) },
        );
        assert!(
            r1_pen < r8_pen,
            "R1 (5658 MHz, {r1_pen:.3}) must penetrate concrete better than R8 (5917 MHz, {r8_pen:.3})"
        );

        // Multi-pilot AI bot splatter: Bot 0 on R4 blasts pilot RX if player shares R4, zero on R1/R8
        cfg.bot_difficulty = BotDifficulty::Hard;
        cfg.vtx_channel_sim = true;
        let mut bots = BotSwarm::spawn(dive, &cfg);
        bots.bots[0].pos = Vec3::new(2.0, 2.0, 3.0);
        cfg.vtx_channel = VtxChannel::R4;
        let sp_r4 = Renderer::compute_bot_channel_splatter(&q, dive, &cfg, Some(&bots));
        cfg.vtx_channel = VtxChannel::R5;
        let sp_r5 = Renderer::compute_bot_channel_splatter(&q, dive, &cfg, Some(&bots));
        cfg.vtx_channel = VtxChannel::R1;
        let sp_r1 = Renderer::compute_bot_channel_splatter(&q, dive, &cfg, Some(&bots));
        assert!(
            sp_r4 > sp_r5 && sp_r5 > 0.0 && sp_r1 == 0.0,
            "bot channel splatter must peak co-channel R4 ({sp_r4:.3}) > adjacent R5 ({sp_r5:.3}) > clean R1 ({sp_r1:.3})"
        );

        // 5. OSD VTX Channel toggle updates top-bar pixels on both Analog and HDZero
        cfg = Config::default();
        cfg.analog_filter = false;
        cfg.osd_enabled = true;
        q = QuadState::spawn(dive, &cfg);
        q.armed = true;
        q.on_ground = false;
        q.pos = Vec3::new(0.0, 4.0, 0.0);
        for quad_class in [QuadClass::Air75II, QuadClass::Mobula7FreestyleHD, QuadClass::Mobula6FreestyleHD] {
            cfg.set_quad(quad_class);
            cfg.osd_vtx_channel = true;
            cfg.vtx_channel = VtxChannel::R1;
            let mut r_on = Renderer::with_size(320, 170);
            r_on.render_flight(&q, &cfg, dive, StickInput::default(), 60, 1.0);

            cfg.vtx_channel = VtxChannel::R8;
            let mut r_r8 = Renderer::with_size(320, 170);
            r_r8.render_flight(&q, &cfg, dive, StickInput::default(), 60, 1.0);

            cfg.osd_vtx_channel = false;
            let mut r_off = Renderer::with_size(320, 170);
            r_off.render_flight(&q, &cfg, dive, StickInput::default(), 60, 1.0);

            assert_ne!(r_on.fb, r_off.fb, "osd_vtx_channel toggle must show/hide channel on {quad_class:?}");
            assert_ne!(r_on.fb, r_r8.fb, "switching VTX channel R1->R8 must update OSD on {quad_class:?}");
        }
    }

    #[test]
    fn test_stack_buf_formats_and_truncates_safely() {
        use std::fmt::Write as _;

        let mut b = StackBuf::<24>::new();
        let _ = write!(b, "G {}/{} L{}/{}", 3, 8, 2, 5);
        assert_eq!(b.as_str(), "G 3/8 L2/5");

        let mut perf = StackBuf::<24>::new();
        let _ = write!(perf, "{}F {:.1}ms", 60, 1.25_f32);
        assert_eq!(perf.as_str(), "60F 1.2ms");

        let mut spd = StackBuf::<24>::new();
        let _ = write!(spd, "{:3.0}KPH {:2.0}M", 42.0_f32, 7.0_f32);
        assert_eq!(spd.as_str(), " 42KPH  7M");

        // Overflow truncates cleanly without panicking and preserves UTF-8 boundaries.
        let mut tiny = StackBuf::<5>::new();
        let _ = write!(tiny, "123456789");
        assert_eq!(tiny.as_str(), "12345");

        let mut utf8 = StackBuf::<4>::new();
        let _ = write!(utf8, "abécd");
        assert_eq!(utf8.as_str(), "abé");
    }

    #[test]
    fn test_close_rolled_objects_no_tearing_or_false_ink() {
        use crate::tracks::{Structure, StructureColor, Track};

        let distances = [0.25_f32, 1.0, 2.5, 4.2];
        static FRONT_WALLS: [[Structure; 1]; 4] = [
            [Structure::aabb(-30.0, 0.0, 0.25, 30.0, 30.0, 2.25, StructureColor::Concrete)],
            [Structure::aabb(-30.0, 0.0, 1.0, 30.0, 30.0, 3.0, StructureColor::Concrete)],
            [Structure::aabb(-30.0, 0.0, 2.5, 30.0, 30.0, 4.5, StructureColor::Concrete)],
            [Structure::aabb(-30.0, 0.0, 4.2, 30.0, 30.0, 6.2, StructureColor::Concrete)],
        ];
        static SIDE_WALLS: [[Structure; 1]; 4] = [
            [Structure::aabb(-6.5, 0.0, -2.0, -0.25, 30.0, 30.0, StructureColor::Concrete)],
            [Structure::aabb(-6.5, 0.0, -2.0, -1.0, 30.0, 30.0, StructureColor::Concrete)],
            [Structure::aabb(-6.5, 0.0, -2.0, -2.5, 30.0, 30.0, StructureColor::Concrete)],
            [Structure::aabb(-6.5, 0.0, -2.0, -4.2, 30.0, 30.0, StructureColor::Concrete)],
        ];
        let rolls_deg = [0.0_f32, 25.0, 45.0, 75.0];
        let ink_col = cel_palette(VisualTheme::Summer).ink;

        for (w, h) in [(320usize, 170usize), (640, 360)] {
            for (di, &dist) in distances.iter().enumerate() {
                // 1. Wide front-facing wall covering the viewport at close range across all roll angles
                let front_track = Track {
                    name: "FrontWall",
                    subtitle: "",
                    start_pos: Vec3::ZERO,
                    start_yaw: 0.0,
                    gates: &[],
                    structures: &FRONT_WALLS[di],
                };

                // 2. Grazing left-side wall running past the camera
                let side_track = Track {
                    name: "SideWall",
                    subtitle: "",
                    start_pos: Vec3::ZERO,
                    start_yaw: 0.0,
                    gates: &[],
                    structures: &SIDE_WALLS[di],
                };

                for style in [RenderStyle::CelShaded, RenderStyle::ComicInk] {
                    let mut cfg = Config::default();
                    cfg.theme = VisualTheme::Summer;
                    cfg.render_style = style;
                    cfg.osd_enabled = false;
                    cfg.analog_filter = false;
                    cfg.camera_tilt_deg = 0;

                    for &roll_deg in &rolls_deg {
                        let mut q = QuadState::spawn(&front_track, &cfg);
                        q.armed = true;
                        q.on_ground = false;
                        q.pos = Vec3::new(0.0, 14.0, 0.0);
                        q.rot = Quat::from_axis_angle(Vec3::FORWARD, roll_deg.to_radians());

                        let mut r_front = Renderer::with_size(w, h);
                        r_front.render_flight(&q, &cfg, &front_track, StickInput::default(), 60, 1.0);

                        // Central wall footprint must have zero sky/ground tear holes (zbuf > 0 everywhere)
                        let mut holes = 0usize;
                        let mut center_ink = 0usize;
                        for y in (h / 4)..(3 * h / 4) {
                            for x in (w / 4)..(3 * w / 4) {
                                let idx = y * w + x;
                                if r_front.zbuf[idx] == 0 {
                                    holes += 1;
                                } else if style == RenderStyle::ComicInk && r_front.fb[idx] == ink_col {
                                    center_ink += 1;
                                }
                            }
                        }
                        assert_eq!(
                            holes, 0,
                            "Front wall at {dist}m roll={roll_deg}° {style:?} {w}x{h} had {holes} zbuf tear holes"
                        );
                        if style == RenderStyle::ComicInk {
                            assert_eq!(
                                center_ink, 0,
                                "Front wall interior at {dist}m roll={roll_deg}° {w}x{h} had {center_ink} false ink pixels"
                            );
                        }

                        if style == RenderStyle::ComicInk {
                            let mut r_side = Renderer::with_size(w, h);
                            r_side.render_flight(&q, &cfg, &side_track, StickInput::default(), 60, 1.0);
                            // Count false interior ink pixels strictly inside the grazing wall
                            // (all 3x3 neighbors on the wall, and not touching the vertical silhouette/box edge).
                            let mut interior_ink = 0usize;
                            for y in 2..(h - 2) {
                                for x in 2..(w - 2) {
                                    let idx = y * w + x;
                                    if r_side.fb[idx] != ink_col || r_side.zbuf[idx] == 0 {
                                        continue;
                                    }
                                    let mut all_wall = true;
                                    for dy in -2i32..=2 {
                                        for dx in -2i32..=2 {
                                            let nx = (x as i32 + dx) as usize;
                                            let ny = (y as i32 + dy) as usize;
                                            if r_side.zbuf[ny * w + nx] == 0 {
                                                all_wall = false;
                                            }
                                        }
                                    }
                                    if all_wall {
                                        interior_ink += 1;
                                    }
                                }
                            }
                            assert!(
                                interior_ink <= 12,
                                "Grazing side wall at {dist}m roll={roll_deg}° {w}x{h} had {interior_ink} false interior ink pixels"
                            );
                        }
                    }
                }
            }
        }
    }
}
