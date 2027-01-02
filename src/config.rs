//! Configuration, BetaFPV & Happymodel whoop & quad presets (Air75 II, Meteor75 Pro II, Mobula7/Mobula6 Freestyle HD),
//! optional "The Zone"-style Drone Tuning (Thrust, Weight, Air Drag, Rotor Grip, Motor Resp, Thr Expo),
//! Lava II 480mAh / 580mAh / 680mAh battery packs, Prop Wash (Off/Stock/Max),
//! Acro / Horizon / Angle flight modes, custom Betaflight Actual rates, UI Theme (Classic/Monokai),
//! and radio AUX switch/button bindings.

use std::fs;
use std::path::PathBuf;

use crate::tracks::NUM_TRACKS;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum QuadClass {
    Air75II,
    Meteor75ProII,
    Mobula7FreestyleHD,
    Mobula6FreestyleHD,
    Whoop65,
    Toothpick3,
    Freestyle5,
    Racer5,
}

impl QuadClass {
    pub fn name(self) -> &'static str {
        match self {
            Self::Air75II => "Air75 II 75mm",
            Self::Meteor75ProII => "Meteor75 Pro II",
            Self::Mobula7FreestyleHD => "Mobula7 Freestyle HD",
            Self::Mobula6FreestyleHD => "Mobula6 Freestyle HD",
            Self::Whoop65 => "65mm Whoop",
            Self::Toothpick3 => "3\" Toothpick",
            Self::Freestyle5 => "5\" Freestyle",
            Self::Racer5 => "5\" Racer",
        }
    }

    pub fn craft_name(self) -> &'static str {
        match self {
            Self::Air75II => "AIR75 II",
            Self::Meteor75ProII => "METEOR75",
            Self::Mobula7FreestyleHD => "MOBULA7 HD",
            Self::Mobula6FreestyleHD => "MOBULA6 HD",
            Self::Whoop65 => "WHOOP65",
            Self::Toothpick3 => "TPICK 3",
            Self::Freestyle5 => "FREE 5",
            Self::Racer5 => "RACER 5",
        }
    }

    pub fn next(self) -> Self {
        match self {
            Self::Air75II => Self::Meteor75ProII,
            Self::Meteor75ProII => Self::Mobula7FreestyleHD,
            Self::Mobula7FreestyleHD => Self::Mobula6FreestyleHD,
            Self::Mobula6FreestyleHD => Self::Whoop65,
            Self::Whoop65 => Self::Toothpick3,
            Self::Toothpick3 => Self::Freestyle5,
            Self::Freestyle5 => Self::Racer5,
            Self::Racer5 => Self::Air75II,
        }
    }

    pub fn prev(self) -> Self {
        match self {
            Self::Air75II => Self::Racer5,
            Self::Meteor75ProII => Self::Air75II,
            Self::Mobula7FreestyleHD => Self::Meteor75ProII,
            Self::Mobula6FreestyleHD => Self::Mobula7FreestyleHD,
            Self::Whoop65 => Self::Mobula6FreestyleHD,
            Self::Toothpick3 => Self::Whoop65,
            Self::Freestyle5 => Self::Toothpick3,
            Self::Racer5 => Self::Freestyle5,
        }
    }

    /// True for ducted tinywhoops whose prop shrouds add strong edgewise bluff drag and cornering bite.
    #[inline]
    pub const fn is_ducted(self) -> bool {
        matches!(
            self,
            Self::Air75II
                | Self::Meteor75ProII
                | Self::Mobula7FreestyleHD
                | Self::Mobula6FreestyleHD
                | Self::Whoop65
        )
    }

    /// True for quads equipped with an HDZero digital video transmitter (toggles HDZero visual filter + OSD).
    #[inline]
    pub const fn is_hdzero(self) -> bool {
        matches!(self, Self::Mobula7FreestyleHD | Self::Mobula6FreestyleHD)
    }

    /// Stock camera uptilt angle (degrees, matching the 5° Camera Tilt slider step).
    #[inline]
    pub const fn stock_camera_tilt_deg(self) -> u8 {
        match self {
            Self::Whoop65 | Self::Mobula6FreestyleHD => 20,
            Self::Air75II | Self::Meteor75ProII | Self::Mobula7FreestyleHD => 25,
            Self::Toothpick3 | Self::Freestyle5 => 30,
            Self::Racer5 => 45,
        }
    }

    /// Authentic stock camera lens FOV preset matching `CameraProfile::Auto.resolve(self)`.
    #[inline]
    pub const fn stock_fov_preset(self) -> FovPreset {
        match self {
            Self::Air75II => FovPreset::Air4x3_141,
            Self::Meteor75ProII => FovPreset::C03_160,
            Self::Mobula7FreestyleHD | Self::Mobula6FreestyleHD => FovPreset::HdZero130,
            Self::Whoop65 => FovPreset::C03_160,
            Self::Toothpick3 => FovPreset::Freestyle120,
            Self::Freestyle5 => FovPreset::Dji155,
            Self::Racer5 => FovPreset::Freestyle120,
        }
    }

    /// Horizontal (XZ) collision radius in meters (compact for 65mm/75mm tinywhoops, wider for 3"/5").
    #[inline]
    pub const fn collision_radius_xy(self) -> f32 {
        match self {
            Self::Whoop65 | Self::Mobula6FreestyleHD => 0.085,
            Self::Air75II | Self::Mobula7FreestyleHD => 0.095,
            Self::Meteor75ProII => 0.100,
            Self::Toothpick3 => 0.135,
            Self::Freestyle5 | Self::Racer5 => 0.185,
        }
    }

    /// Vertical half-height (ground & overhead clearance) in meters.
    /// Tinywhoops are flat, low-profile frames (~5cm eye/half-height) rather than tall spheres.
    #[inline]
    pub const fn collision_half_height(self) -> f32 {
        match self {
            Self::Whoop65 => 0.045,
            Self::Mobula6FreestyleHD => 0.047,
            Self::Air75II => 0.050,
            Self::Mobula7FreestyleHD => 0.052,
            Self::Meteor75ProII => 0.055,
            Self::Toothpick3 => 0.075,
            Self::Freestyle5 | Self::Racer5 => 0.100,
        }
    }

    /// Single-propeller radius in meters for Glauert H-force, translational lift, and ground effect.
    #[inline]
    pub const fn prop_radius_m(self) -> f32 {
        match self {
            Self::Whoop65 | Self::Mobula6FreestyleHD => 0.0155,       // 31mm props
            Self::Air75II | Self::Mobula7FreestyleHD => 0.0200,       // 40mm props
            Self::Meteor75ProII => 0.0225,                            // 45mm props
            Self::Toothpick3 => 0.0381,                               // 3" props
            Self::Freestyle5 | Self::Racer5 => 0.0648,                // 5.1" props
        }
    }

    pub fn params(self) -> QuadParams {
        match self {
            // BetaFPV Air75 II Freestyle 75mm (~21g dry + 12g Stock 450mAh = 33g, 34g w/ Lava480, 35g w/ Lava580, 38g w/ Lava680)
            // 0802SE 23000KV + 40mm props: ~155g static thrust (~4.3:1 TWR on 580mAh, ~4.1:1 on 680mAh)
            Self::Air75II => QuadParams {
                thrust_g: 155,
                air_drag: 46,     // 0.46 ducted tinywhoop bluff drag
                rotor_grip: 58,   // 0.58 shrouded duct cornering bite
                motor_lag_ms: 12, // 12 ms crisp 23000KV response
                thr_mid: 32,      // 0.32
                idle_accel: 0.22,
                dry_mass_g: 21.0,
                ref_batt_g: 12.0,
                mah: 450.0,
                full_amp: 15.5,
            },
            // BetaFPV Meteor75 Pro II 75mm (~31g dry + 13.5g Stock 550mAh = 45g, 44g w/ Lava480, 45g w/ Lava580, 48g w/ Lava680)
            // 1102 22000KV + 45mm props: ~184g effective static thrust (~4.09:1 on 580mAh, ~3.83:1 on heavy 680mAh)
            Self::Meteor75ProII => QuadParams {
                thrust_g: 184,
                air_drag: 42,     // 0.42 realistic 45mm ducted bluff drag
                rotor_grip: 54,   // 0.54 heavier 45mm Pro frame carries wider cornering arc
                motor_lag_ms: 15, // 15 ms chunkier 1102/45mm spool
                thr_mid: 32,      // 0.32
                idle_accel: 0.22,
                dry_mass_g: 31.0,
                ref_batt_g: 13.5,
                mah: 550.0,
                full_amp: 17.5,
            },
            // Happymodel Mobula7 Freestyle HD 75mm (24.5g dry w/ HDZero AIO5 + Lux 720p60 cam;
            // 37g w/ Lava480, 39g w/ Lava580, 41g w/ Lava680)
            // RS0802 25000KV + HQProp 1.6" (40mm) tri-blade: ~175g static thrust (~4.7:1 TWR on 480mAh, ~4.5:1 on 580mAh)
            Self::Mobula7FreestyleHD => QuadParams {
                thrust_g: 175,
                air_drag: 45,     // 0.45 75mm ducted freestyle whoop bluff drag
                rotor_grip: 60,   // 0.60 40mm HQProp tri-blade shrouded cornering bite
                motor_lag_ms: 11, // 11 ms ultra-snappy 25000KV RS0802 Bluejay response
                thr_mid: 32,      // 0.32
                idle_accel: 0.22,
                dry_mass_g: 24.5,
                ref_batt_g: 12.6,
                mah: 480.0,
                full_amp: 16.8,
            },
            // Happymodel Mobula6 Freestyle HD 65mm (19.6g dry w/ HDZero AIO5 + Lux 720p60 cam + 8.2g 1S 300mAh = 28g AUW)
            // SE0702 28000KV + 31mm props: ~132g static thrust (~4.7:1 TWR on 300mAh A30/BT2.0)
            Self::Mobula6FreestyleHD => QuadParams {
                thrust_g: 132,
                air_drag: 50,     // 0.50 65mm ducted whoop bluff drag
                rotor_grip: 66,   // 0.66 tight 31mm shrouded cornering bite
                motor_lag_ms: 10, // 10 ms ultra-snappy 28000KV SE0702 response
                thr_mid: 32,      // 0.32
                idle_accel: 0.20,
                dry_mass_g: 19.6,
                ref_batt_g: 8.2,
                mah: 300.0,
                full_amp: 13.2,
            },
            // 65mm Indoor Whoop (~18g dry + 8.5g 300mAh = 27g AUW, 0702 27000KV + 31mm props)
            Self::Whoop65 => QuadParams {
                thrust_g: 124,
                air_drag: 52,     // 0.52 tight indoor duct drag
                rotor_grip: 68,   // 0.68 ultra-tight indoor cornering
                motor_lag_ms: 11, // 11 ms snappy 31mm prop spool
                thr_mid: 32,      // 0.32
                idle_accel: 0.18,
                dry_mass_g: 18.0,
                ref_batt_g: 8.5,
                mah: 300.0,
                full_amp: 12.0,
            },
            // 3" Sub-120g Toothpick (~68g dry + 36g 2S/3S = 104g AUW)
            Self::Toothpick3 => QuadParams {
                thrust_g: 540,
                air_drag: 32,     // 0.32
                rotor_grip: 28,   // 0.28
                motor_lag_ms: 14, // 14 ms
                thr_mid: 34,      // 0.34
                idle_accel: 0.26,
                dry_mass_g: 68.0,
                ref_batt_g: 36.0,
                mah: 450.0,
                full_amp: 28.0,
            },
            // 5" 6S Freestyle (~410g dry + 220g 1300mAh = 630g AUW)
            Self::Freestyle5 => QuadParams {
                thrust_g: 4100,
                air_drag: 32,     // 0.32
                rotor_grip: 26,   // 0.26
                motor_lag_ms: 16, // 16 ms
                thr_mid: 30,      // 0.30
                idle_accel: 0.32,
                dry_mass_g: 410.0,
                ref_batt_g: 220.0,
                mah: 1300.0,
                full_amp: 78.0,
            },
            // 5" 6S Racer (~320g dry + 210g 1300mAh = 530g AUW)
            Self::Racer5 => QuadParams {
                thrust_g: 4350,
                air_drag: 28,     // 0.28
                rotor_grip: 24,   // 0.24
                motor_lag_ms: 12, // 12 ms
                thr_mid: 26,      // 0.26
                idle_accel: 0.35,
                dry_mass_g: 320.0,
                ref_batt_g: 210.0,
                mah: 1300.0,
                full_amp: 95.0,
            },
        }
    }
}

#[derive(Copy, Clone, Debug)]
pub struct QuadParams {
    /// Total static max thrust in grams
    pub thrust_g: u16,
    /// Aerodynamic drag coefficient * 100 (e.g. 29 -> 0.29)
    pub air_drag: u8,
    /// In-plane rotor H-force grip * 100 (e.g. 34 -> 0.34)
    pub rotor_grip: u8,
    /// Motor/ESC spin-up time constant in milliseconds
    pub motor_lag_ms: u8,
    /// Betaflight throttle mid * 100 (e.g. 38 -> 0.38)
    pub thr_mid: u8,
    pub idle_accel: f32,
    pub dry_mass_g: f32,
    pub ref_batt_g: f32,
    pub mah: f32,
    pub full_amp: f32,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum BatteryBrand {
    BetaFpv,
    WeBleed,
    Tattu,
    Gnb,
    Stock,
}

impl BatteryBrand {
    pub const ALL: [BatteryBrand; 5] = [
        Self::BetaFpv,
        Self::WeBleed,
        Self::Tattu,
        Self::Gnb,
        Self::Stock,
    ];

    pub const fn name(self) -> &'static str {
        match self {
            Self::BetaFpv => "BetaFPV",
            Self::WeBleed => "weBLEED",
            Self::Tattu => "Tattu",
            Self::Gnb => "GNB",
            Self::Stock => "Stock",
        }
    }

    pub const fn card_header(self) -> &'static str {
        match self {
            Self::BetaFpv => "BETAFPV LAVA II",
            Self::WeBleed => "WEBLEED FPV",
            Self::Tattu => "TATTU R-LINE",
            Self::Gnb => "GNB GAONENG",
            Self::Stock => "STOCK / SIM",
        }
    }

    pub const fn packs(self) -> &'static [BatteryPack] {
        match self {
            Self::BetaFpv => &[
                BatteryPack::LavaII480,
                BatteryPack::LavaII580,
                BatteryPack::LavaII680,
            ],
            Self::WeBleed => &[BatteryPack::WeBleed300, BatteryPack::WeBleed450],
            Self::Tattu => &[BatteryPack::Tattu300, BatteryPack::Tattu450],
            Self::Gnb => &[BatteryPack::Gnb340, BatteryPack::Gnb530],
            Self::Stock => &[BatteryPack::Stock, BatteryPack::Off],
        }
    }

    pub fn is_compatible(self, quad: QuadClass) -> bool {
        self.packs().iter().any(|p| p.is_compatible(quad))
    }

    pub fn default_pack_for_quad(self, quad: QuadClass) -> BatteryPack {
        self.packs()
            .iter()
            .copied()
            .find(|p| p.is_compatible(quad))
            .unwrap_or(BatteryPack::Stock)
    }

    pub fn next_for_quad(self, quad: QuadClass) -> Self {
        let idx = Self::ALL.iter().position(|&b| b == self).unwrap_or(0);
        for step in 1..=Self::ALL.len() {
            let cand = Self::ALL[(idx + step) % Self::ALL.len()];
            if cand.is_compatible(quad) {
                return cand;
            }
        }
        Self::Stock
    }

    pub fn prev_for_quad(self, quad: QuadClass) -> Self {
        let idx = Self::ALL.iter().position(|&b| b == self).unwrap_or(0);
        for step in 1..=Self::ALL.len() {
            let cand = Self::ALL[(idx + Self::ALL.len() - step) % Self::ALL.len()];
            if cand.is_compatible(quad) {
                return cand;
            }
        }
        Self::Stock
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum BatteryPack {
    // BetaFPV Lava II
    LavaII480,
    LavaII580,
    LavaII680,
    // weBLEEDfpv
    WeBleed300,
    WeBleed450,
    // Tattu
    Tattu300,
    Tattu450,
    // GNB
    Gnb340,
    Gnb530,
    // Stock / Sim
    Stock,
    Off,
}

impl BatteryPack {
    pub const ALL: [BatteryPack; 11] = [
        // BetaFPV Lava II
        Self::LavaII480,
        Self::LavaII580,
        Self::LavaII680,
        // weBLEEDfpv
        Self::WeBleed300,
        Self::WeBleed450,
        // Tattu
        Self::Tattu300,
        Self::Tattu450,
        // GNB
        Self::Gnb340,
        Self::Gnb530,
        // Stock / Sim
        Self::Stock,
        Self::Off,
    ];

    pub const fn brand(self) -> BatteryBrand {
        match self {
            Self::LavaII480 | Self::LavaII580 | Self::LavaII680 => BatteryBrand::BetaFpv,
            Self::WeBleed300 | Self::WeBleed450 => BatteryBrand::WeBleed,
            Self::Tattu300 | Self::Tattu450 => BatteryBrand::Tattu,
            Self::Gnb340 | Self::Gnb530 => BatteryBrand::Gnb,
            Self::Stock | Self::Off => BatteryBrand::Stock,
        }
    }

    pub const fn pack_label(self) -> &'static str {
        match self {
            Self::LavaII480 => "Lava 480mAh",
            Self::LavaII580 => "Lava 580mAh",
            Self::LavaII680 => "Lava 680mAh",
            Self::WeBleed300 => "300mAh BT2",
            Self::WeBleed450 => "450mAh BT2",
            Self::Tattu300 => "300mAh BT2",
            Self::Tattu450 => "450mAh BT2",
            Self::Gnb340 => "340mAh HV",
            Self::Gnb530 => "530mAh HV",
            Self::Stock => "Stock Pack",
            Self::Off => "Off (Inf)",
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::LavaII480 => "Lava II 480mAh",
            Self::LavaII580 => "Lava II 580mAh",
            Self::LavaII680 => "Lava II 680mAh",
            Self::WeBleed300 => "weBLEED 300mAh BT2",
            Self::WeBleed450 => "weBLEED 450mAh BT2",
            Self::Tattu300 => "Tattu 300mAh BT2",
            Self::Tattu450 => "Tattu 450mAh BT2",
            Self::Gnb340 => "GNB 340mAh HV",
            Self::Gnb530 => "GNB 530mAh HV",
            Self::Stock => "Stock Pack",
            Self::Off => "Off (Infinite)",
        }
    }

    pub fn short_name(self) -> &'static str {
        match self {
            Self::LavaII480 => "Lava480",
            Self::LavaII580 => "Lava580",
            Self::LavaII680 => "Lava680",
            Self::WeBleed300 => "weBLEED300",
            Self::WeBleed450 => "weBLEED450",
            Self::Tattu300 => "Tattu300",
            Self::Tattu450 => "Tattu450",
            Self::Gnb340 => "GNB340",
            Self::Gnb530 => "GNB530",
            Self::Stock => "Stock",
            Self::Off => "Inf",
        }
    }

    pub const fn capacity_mah_1s(self) -> Option<u16> {
        match self {
            Self::WeBleed300 | Self::Tattu300 => Some(300),
            Self::Gnb340 => Some(340),
            Self::WeBleed450 | Self::Tattu450 => Some(450),
            Self::LavaII480 => Some(480),
            Self::Gnb530 => Some(530),
            Self::LavaII580 => Some(580),
            Self::LavaII680 => Some(680),
            Self::Stock | Self::Off => None,
        }
    }

    #[inline]
    pub const fn is_lihv(self) -> bool {
        self.capacity_mah_1s().is_some()
    }

    /// True if this battery pack physically fits the given quad class (65mm whoops limited to <= 340mAh).
    pub const fn is_compatible(self, quad: QuadClass) -> bool {
        if matches!(self, Self::Stock | Self::Off) {
            return true;
        }
        match quad {
            QuadClass::Whoop65 | QuadClass::Mobula6FreestyleHD => {
                matches!(self.capacity_mah_1s(), Some(mah) if mah <= 340)
            }
            QuadClass::Air75II | QuadClass::Meteor75ProII | QuadClass::Mobula7FreestyleHD => true,
            QuadClass::Toothpick3 | QuadClass::Freestyle5 | QuadClass::Racer5 => false,
        }
    }

    pub fn next(self) -> Self {
        let idx = Self::ALL.iter().position(|&b| b == self).unwrap_or(0);
        Self::ALL[(idx + 1) % Self::ALL.len()]
    }

    pub fn prev(self) -> Self {
        let idx = Self::ALL.iter().position(|&b| b == self).unwrap_or(0);
        Self::ALL[(idx + Self::ALL.len() - 1) % Self::ALL.len()]
    }

    pub fn next_for_quad(self, quad: QuadClass) -> Self {
        let mut cand = self.next();
        for _ in 0..Self::ALL.len() {
            if cand.is_compatible(quad) {
                return cand;
            }
            cand = cand.next();
        }
        Self::Stock
    }

    pub fn prev_for_quad(self, quad: QuadClass) -> Self {
        let mut cand = self.prev();
        for _ in 0..Self::ALL.len() {
            if cand.is_compatible(quad) {
                return cand;
            }
            cand = cand.prev();
        }
        Self::Stock
    }

    /// Returns (capacity_mah, mass_g, sag_factor) where lower sag_factor = higher C-rating.
    pub fn specs(self, quad: &QuadParams) -> (f32, f32, f32) {
        let is_1s_whoop = quad.dry_mass_g <= 40.0;
        match self {
            // weBLEEDfpv 1S 300mAh BT2.0 LiHV (4.35V, 8.1g, ultra-low sag)
            Self::WeBleed300 => {
                if is_1s_whoop {
                    (300.0, 8.1, 0.21)
                } else {
                    (quad.mah * 0.65, (quad.ref_batt_g * 0.68).round(), 0.21)
                }
            }
            // Tattu 1S 300mAh BT2.0 LiHV (4.35V, 7.7g, lightweight race cell)
            Self::Tattu300 => {
                if is_1s_whoop {
                    (300.0, 7.7, 0.22)
                } else {
                    (quad.mah * 0.65, (quad.ref_batt_g * 0.65).round(), 0.22)
                }
            }
            // GNB 1S 340mAh HV LiHV (4.35V, 8.9g, max 65mm capacity)
            Self::Gnb340 => {
                if is_1s_whoop {
                    (340.0, 8.9, 0.24)
                } else {
                    (quad.mah * 0.72, (quad.ref_batt_g * 0.74).round(), 0.24)
                }
            }
            // weBLEEDfpv 1S 450mAh BT2.0 LiHV (4.35V, 12.4g, ultra-low sag)
            Self::WeBleed450 => {
                if is_1s_whoop {
                    (450.0, 12.4, 0.21)
                } else {
                    (quad.mah * 0.90, (quad.ref_batt_g * 0.90).round(), 0.21)
                }
            }
            // Tattu 1S 450mAh BT2.0 LiHV (4.35V, 12.1g, punchy 75mm pack)
            Self::Tattu450 => {
                if is_1s_whoop {
                    (450.0, 12.1, 0.22)
                } else {
                    (quad.mah * 0.90, (quad.ref_batt_g * 0.88).round(), 0.22)
                }
            }
            // BetaFPV LAVA II 1S 480mAh 95C LiHV (4.35V, 12.6g, BT2.0, Z-folding low-IR cell)
            Self::LavaII480 => {
                if is_1s_whoop {
                    (480.0, 12.6, 0.24)
                } else {
                    (quad.mah * 0.95, (quad.ref_batt_g * 0.92).round(), 0.24)
                }
            }
            // GNB 1S 530mAh HV LiHV (4.35V, 13.5g, popular mid-weight 75mm pack)
            Self::Gnb530 => {
                if is_1s_whoop {
                    (530.0, 13.5, 0.23)
                } else {
                    (quad.mah * 1.05, (quad.ref_batt_g * 1.04).round(), 0.23)
                }
            }
            Self::LavaII580 => {
                if is_1s_whoop {
                    (580.0, 14.4, 0.22)
                } else {
                    (quad.mah * 1.15, (quad.ref_batt_g * 1.12).round(), 0.22)
                }
            }
            Self::LavaII680 => {
                if is_1s_whoop {
                    (680.0, 16.9, 0.20)
                } else {
                    (quad.mah * 1.35, (quad.ref_batt_g * 1.28).round(), 0.20)
                }
            }
            Self::Stock => (quad.mah, quad.ref_batt_g, 0.34),
            Self::Off => (quad.mah, quad.ref_batt_g, 0.0),
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PropWashLevel {
    Off,
    Stock,
    Max,
}

impl PropWashLevel {
    pub fn name(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Stock => "Stock",
            Self::Max => "Max",
        }
    }

    pub fn next(self) -> Self {
        match self {
            Self::Off => Self::Stock,
            Self::Stock => Self::Max,
            Self::Max => Self::Off,
        }
    }

    pub fn prev(self) -> Self {
        match self {
            Self::Off => Self::Max,
            Self::Stock => Self::Off,
            Self::Max => Self::Stock,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FlightMode {
    Acro,
    Horizon,
    Angle,
}

impl FlightMode {
    pub fn name(self) -> &'static str {
        match self {
            Self::Acro => "ACRO",
            Self::Horizon => "HORIZON",
            Self::Angle => "ANGLE",
        }
    }

    pub fn next(self) -> Self {
        match self {
            Self::Acro => Self::Horizon,
            Self::Horizon => Self::Angle,
            Self::Angle => Self::Acro,
        }
    }

    pub fn prev(self) -> Self {
        match self {
            Self::Acro => Self::Angle,
            Self::Horizon => Self::Acro,
            Self::Angle => Self::Horizon,
        }
    }
}

/// Betaflight Actual rates for a single rotation axis (Roll, Pitch, or Yaw).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct AxisRates {
    /// Center sensitivity in deg/s (10..=500)
    pub center: u16,
    /// Maximum stick rate in deg/s (100..=1500)
    pub max: u16,
    /// Expo percentage (0..=100 -> 0.00..=1.00)
    pub expo: u8,
}

impl AxisRates {
    pub const CENTER_MIN: u16 = 10;
    pub const CENTER_MAX: u16 = 500;
    pub const MAX_MIN: u16 = 100;
    pub const MAX_MAX: u16 = 1500;
    pub const EXPO_MIN: u8 = 0;
    pub const EXPO_MAX: u8 = 100;

    #[inline]
    pub const fn new(center: u16, max: u16, expo: u8) -> Self {
        Self { center, max, expo }
    }

    /// Return `(center_deg_s, max_deg_s, expo_0_to_1)` for Betaflight Actual rate evaluation.
    #[inline]
    pub fn as_f32(self) -> (f32, f32, f32) {
        (
            self.center as f32,
            self.max.max(self.center) as f32,
            (self.expo as f32) / 100.0,
        )
    }

    /// Step a rate field cleanly by +-10 within valid bounds.
    pub fn step_field_10(&mut self, field: RateField, increase: bool) {
        match field {
            RateField::Center => {
                self.center = if increase {
                    self.center.saturating_add(10).min(Self::CENTER_MAX)
                } else {
                    self.center.saturating_sub(10).max(Self::CENTER_MIN)
                };
                if self.max < self.center {
                    self.max = self.center.max(Self::MAX_MIN);
                }
            }
            RateField::Max => {
                self.max = if increase {
                    self.max.saturating_add(10).min(Self::MAX_MAX)
                } else {
                    self.max.saturating_sub(10).max(Self::MAX_MIN)
                };
                if self.center > self.max {
                    self.center = self.max.min(Self::CENTER_MAX);
                }
            }
            RateField::Expo => {
                self.expo = if increase {
                    self.expo.saturating_add(10).min(Self::EXPO_MAX)
                } else {
                    self.expo.saturating_sub(10)
                };
            }
        }
    }

    /// Parse a manually typed numeric string and apply it to `field`.
    /// For `Expo`, accepts both percentages (`25` -> 25%) and Betaflight decimals (`0.25` / `.25` -> 25%).
    pub fn parse_and_set_field(&mut self, field: RateField, raw: &str) -> bool {
        let s = raw.trim();
        if s.is_empty() {
            return false;
        }
        match field {
            RateField::Center => {
                let Ok(v) = s.parse::<f32>() else { return false };
                let clamped = (v.round() as i32).clamp(Self::CENTER_MIN as i32, Self::CENTER_MAX as i32) as u16;
                self.center = clamped;
                if self.max < self.center {
                    self.max = self.center.max(Self::MAX_MIN);
                }
                true
            }
            RateField::Max => {
                let Ok(v) = s.parse::<f32>() else { return false };
                let clamped = (v.round() as i32).clamp(Self::MAX_MIN as i32, Self::MAX_MAX as i32) as u16;
                self.max = clamped;
                if self.center > self.max {
                    self.center = self.max.min(Self::CENTER_MAX);
                }
                true
            }
            RateField::Expo => {
                let Ok(v) = s.parse::<f32>() else { return false };
                let hundredths = if (0.0..=1.0).contains(&v) {
                    (v * 100.0).round() as i32
                } else {
                    v.round() as i32
                };
                self.expo = hundredths.clamp(Self::EXPO_MIN as i32, Self::EXPO_MAX as i32) as u8;
                true
            }
        }
    }
}

/// Axis sub-tabs inside the Settings -> Rates sub-menu.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum RateAxisTab {
    All,
    Roll,
    Pitch,
    Yaw,
}

impl RateAxisTab {
    pub const ALL: [RateAxisTab; 4] = [
        RateAxisTab::All,
        RateAxisTab::Roll,
        RateAxisTab::Pitch,
        RateAxisTab::Yaw,
    ];

    pub fn index(self) -> usize {
        match self {
            Self::All => 0,
            Self::Roll => 1,
            Self::Pitch => 2,
            Self::Yaw => 3,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::All => "ALL",
            Self::Roll => "ROLL",
            Self::Pitch => "PITCH",
            Self::Yaw => "YAW",
        }
    }

    pub fn next(self) -> Self {
        Self::ALL[(self.index() + 1) % Self::ALL.len()]
    }

    pub fn prev(self) -> Self {
        Self::ALL[(self.index() + Self::ALL.len() - 1) % Self::ALL.len()]
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum RateField {
    Center,
    Max,
    Expo,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum RatesPreset {
    Soft,
    Normal,
    Fast,
    Custom,
}

impl RatesPreset {
    pub fn name(self) -> &'static str {
        match self {
            Self::Soft => "Soft",
            Self::Normal => "Normal",
            Self::Fast => "Fast",
            Self::Custom => "Custom",
        }
    }

    pub fn next_preset(self) -> Self {
        match self {
            Self::Soft => Self::Normal,
            Self::Normal => Self::Fast,
            Self::Fast | Self::Custom => Self::Soft,
        }
    }

    pub fn prev_preset(self) -> Self {
        match self {
            Self::Soft | Self::Custom => Self::Fast,
            Self::Normal => Self::Soft,
            Self::Fast => Self::Normal,
        }
    }

    /// Betaflight Actual rate presets: `(roll, pitch, yaw)` — all clean multiples of 10.
    pub fn axis_defaults(self) -> (AxisRates, AxisRates, AxisRates) {
        match self {
            Self::Soft | Self::Custom => (
                AxisRates::new(100, 480, 20),
                AxisRates::new(100, 480, 20),
                AxisRates::new(90, 400, 20),
            ),
            Self::Normal => (
                AxisRates::new(160, 640, 40),
                AxisRates::new(160, 640, 40),
                AxisRates::new(140, 520, 40),
            ),
            Self::Fast => (
                AxisRates::new(220, 860, 50),
                AxisRates::new(220, 860, 50),
                AxisRates::new(190, 700, 50),
            ),
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum VisualTheme {
    Summer,
    Evening,
    Night,
    Wireframe,
}

impl VisualTheme {
    pub fn name(self) -> &'static str {
        match self {
            Self::Summer => "Summer",
            Self::Evening => "Evening",
            Self::Night => "Night",
            Self::Wireframe => "Wireframe",
        }
    }

    pub fn next(self) -> Self {
        match self {
            Self::Summer => Self::Evening,
            Self::Evening => Self::Night,
            Self::Night => Self::Wireframe,
            Self::Wireframe => Self::Summer,
        }
    }

    pub fn prev(self) -> Self {
        match self {
            Self::Summer => Self::Wireframe,
            Self::Evening => Self::Summer,
            Self::Night => Self::Evening,
            Self::Wireframe => Self::Night,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum RenderStyle {
    /// Original StickZero flat-shaded 3D look.
    Classic,
    /// Cel-shaded comic look: bold ink silhouettes, 3-band directional toon lighting, banded sky, inked clouds & hard shadows.
    CelShaded,
    /// Full Borderlands/WebFPV-inspired comic style: Cel-Shaded + drawn diagonal shadow hatching & cross-hatching.
    ComicInk,
}

impl RenderStyle {
    pub fn name(self) -> &'static str {
        match self {
            Self::Classic => "Classic",
            Self::CelShaded => "Cel-Shaded",
            Self::ComicInk => "Comic Ink",
        }
    }

    pub fn short_name(self) -> &'static str {
        match self {
            Self::Classic => "Classic",
            Self::CelShaded => "Cel",
            Self::ComicInk => "Comic",
        }
    }

    pub fn hint(self) -> &'static str {
        match self {
            Self::Classic => "Flat",
            Self::CelShaded => "Clean Toon",
            Self::ComicInk => "Bold Ink+Hatch",
        }
    }

    #[inline(always)]
    pub fn is_cel(self) -> bool {
        matches!(self, Self::CelShaded | Self::ComicInk)
    }

    #[inline(always)]
    pub fn has_hatching(self) -> bool {
        self == Self::ComicInk
    }

    #[inline(always)]
    pub fn has_comic_ink(self) -> bool {
        self == Self::ComicInk
    }

    pub fn next(self) -> Self {
        match self {
            Self::Classic => Self::CelShaded,
            Self::CelShaded => Self::ComicInk,
            Self::ComicInk => Self::Classic,
        }
    }

    pub fn prev(self) -> Self {
        match self {
            Self::Classic => Self::ComicInk,
            Self::CelShaded => Self::Classic,
            Self::ComicInk => Self::CelShaded,
        }
    }

    pub fn serialize(self) -> &'static str {
        match self {
            Self::Classic => "classic",
            Self::CelShaded => "cel",
            Self::ComicInk => "comic",
        }
    }

    pub fn parse(s: &str) -> Self {
        match s {
            "classic" | "flat" | "off" => Self::Classic,
            "comic" | "comic_ink" | "hatch" => Self::ComicInk,
            _ => Self::CelShaded,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum UiTheme {
    Monokai,
    StickTime,
    OledBlack,
}

impl UiTheme {
    pub fn name(self) -> &'static str {
        match self {
            Self::Monokai => "Monokai",
            Self::StickTime => "StickTime",
            Self::OledBlack => "OLED Black",
        }
    }

    pub fn next(self) -> Self {
        match self {
            Self::Monokai => Self::StickTime,
            Self::StickTime => Self::OledBlack,
            Self::OledBlack => Self::Monokai,
        }
    }

    pub fn prev(self) -> Self {
        match self {
            Self::Monokai => Self::OledBlack,
            Self::StickTime => Self::Monokai,
            Self::OledBlack => Self::StickTime,
        }
    }
}

/// OLED display protection & power-saving mode (for HDMI OLED monitors / OLED FPV goggles).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum OledCare {
    /// Standard rendering (no pixel shift or OSD dimming).
    Off,
    /// Gentle +/-2 UI pixel orbit on static flight OSD and menu chrome every ~15 s.
    Shift,
    /// Pixel shift + ~72% luminance OSD dimming + true #000000 black menu backdrops.
    Full,
}

impl OledCare {
    pub fn name(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Shift => "Pixel Shift",
            Self::Full => "Full Care",
        }
    }

    pub fn hint(self) -> &'static str {
        match self {
            Self::Off => "Standard",
            Self::Shift => "OSD+UI orbit",
            Self::Full => "Shift+Dim+#000",
        }
    }

    #[inline]
    pub const fn pixel_shift(self) -> bool {
        !matches!(self, Self::Off)
    }

    #[inline]
    pub const fn dim_osd(self) -> bool {
        matches!(self, Self::Full)
    }

    #[inline]
    pub const fn black_menu_bg(self) -> bool {
        matches!(self, Self::Full)
    }

    pub fn next(self) -> Self {
        match self {
            Self::Off => Self::Shift,
            Self::Shift => Self::Full,
            Self::Full => Self::Off,
        }
    }

    pub fn prev(self) -> Self {
        match self {
            Self::Off => Self::Full,
            Self::Shift => Self::Off,
            Self::Full => Self::Shift,
        }
    }

    pub fn serialize(self) -> &'static str {
        match self {
            Self::Off => "off",
            Self::Shift => "shift",
            Self::Full => "full",
        }
    }

    pub fn parse(v: &str) -> Self {
        match v {
            "shift" | "pixel_shift" => Self::Shift,
            "full" | "on" | "1" => Self::Full,
            _ => Self::Off,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum StickOverlay {
    Off,
    Dot,
    Trails,
}

impl StickOverlay {
    pub fn name(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Dot => "On (Dot)",
            Self::Trails => "Trails",
        }
    }

    pub fn is_visible(self) -> bool {
        self != Self::Off
    }

    pub fn next(self) -> Self {
        match self {
            Self::Off => Self::Dot,
            Self::Dot => Self::Trails,
            Self::Trails => Self::Off,
        }
    }

    pub fn prev(self) -> Self {
        match self {
            Self::Off => Self::Trails,
            Self::Dot => Self::Off,
            Self::Trails => Self::Dot,
        }
    }
}

/// Popular FPV camera & simulator Field-of-View presets.
/// Values above 90 deg correspond to real-world wide-angle FPV camera lens specs
/// (e.g. BetaFPV Air Cam 4:3 141°, DJI O3/O4 155°, BetaFPV C03 / Caddx Ant 160°,
/// BetaFPV Air Cam 16:9 173°) and map smoothly to a playable rectilinear horizontal FOV.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FovPreset {
    Classic90,
    Sim110,
    Freestyle120,
    HdZero130,
    Air4x3_141,
    Dji155,
    C03_160,
    Air16x9_173,
}

impl FovPreset {
    pub const ALL: [Self; 8] = [
        Self::Classic90,
        Self::Sim110,
        Self::Freestyle120,
        Self::HdZero130,
        Self::Air4x3_141,
        Self::Dji155,
        Self::C03_160,
        Self::Air16x9_173,
    ];

    #[inline]
    pub const fn deg(self) -> u8 {
        match self {
            Self::Classic90 => 90,
            Self::Sim110 => 110,
            Self::Freestyle120 => 120,
            Self::HdZero130 => 130,
            Self::Air4x3_141 => 141,
            Self::Dji155 => 155,
            Self::C03_160 => 160,
            Self::Air16x9_173 => 173,
        }
    }

    pub const fn name(self) -> &'static str {
        match self {
            Self::Classic90 => "90d Classic",
            Self::Sim110 => "110d Sim",
            Self::Freestyle120 => "120d Freestyle",
            Self::HdZero130 => "130d HDZero",
            Self::Air4x3_141 => "141d Air 4:3",
            Self::Dji155 => "155d DJI O3/O4",
            Self::C03_160 => "160d C03/Ant",
            Self::Air16x9_173 => "173d Air 16:9",
        }
    }

    pub const fn short_tag(self) -> &'static str {
        match self {
            Self::Classic90 => "Classic",
            Self::Sim110 => "Sim",
            Self::Freestyle120 => "Free",
            Self::HdZero130 => "HDZero",
            Self::Air4x3_141 => "Air4:3",
            Self::Dji155 => "O3/O4",
            Self::C03_160 => "C03",
            Self::Air16x9_173 => "Air16:9",
        }
    }

    pub fn next(self) -> Self {
        let idx = Self::ALL.iter().position(|&p| p == self).unwrap_or(0);
        Self::ALL[(idx + 1) % Self::ALL.len()]
    }

    pub fn prev(self) -> Self {
        let idx = Self::ALL.iter().position(|&p| p == self).unwrap_or(0);
        Self::ALL[(idx + Self::ALL.len() - 1) % Self::ALL.len()]
    }

    /// Snap any saved FOV degree value (including legacy 75..=105 configs) to the nearest preset.
    pub fn nearest(deg: u8) -> Self {
        let mut best = Self::Classic90;
        let mut best_diff = deg.abs_diff(best.deg());
        for &p in &Self::ALL[1..] {
            let d = deg.abs_diff(p.deg());
            if d < best_diff {
                best = p;
                best_diff = d;
            }
        }
        best
    }

    /// Convert rated FPV lens FOV (`70..=175`) into the rectilinear horizontal FOV
    /// used by the pinhole 3D software renderer.
    /// - `<= 90°` stays 1:1 rectilinear (exact compatibility with classic 90° view & legacy replays).
    /// - `> 90°` models real wide-angle fisheye FPV camera specs (diagonal lens FOV) smoothly
    ///   into a wide, distortion-free rectilinear H-FOV (`90°..131.5°`), keeping gates & gaps crisp.
    #[inline]
    pub fn effective_hfov_deg(fov_deg: u8) -> f32 {
        let f = (fov_deg as f32).clamp(70.0, 175.0);
        if f <= 90.0 {
            f
        } else {
            90.0 + (f - 90.0) * 0.5
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum GameMode {
    Race,
    Freestyle,
}

impl GameMode {
    pub fn name(self) -> &'static str {
        match self {
            Self::Race => "Time Trial",
            Self::Freestyle => "Freestyle",
        }
    }

    pub fn toggle(self) -> Self {
        match self {
            Self::Race => Self::Freestyle,
            Self::Freestyle => Self::Race,
        }
    }
}

/// Competition AI bot difficulty (2 bots cloned from the player's selected drone in distinct colors).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum BotDifficulty {
    Off,
    Easy,
    Hard,
}

impl BotDifficulty {
    pub fn name(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Easy => "Easy (2)",
            Self::Hard => "Hard (2)",
        }
    }

    pub fn is_enabled(self) -> bool {
        self != Self::Off
    }

    pub fn next(self) -> Self {
        match self {
            Self::Off => Self::Easy,
            Self::Easy => Self::Hard,
            Self::Hard => Self::Off,
        }
    }

    pub fn prev(self) -> Self {
        match self {
            Self::Off => Self::Hard,
            Self::Easy => Self::Off,
            Self::Hard => Self::Easy,
        }
    }

    pub fn serialize(self) -> &'static str {
        match self {
            Self::Off => "off",
            Self::Easy => "easy",
            Self::Hard => "hard",
        }
    }

    pub fn parse(v: &str) -> Self {
        match v {
            "easy" => Self::Easy,
            "hard" => Self::Hard,
            _ => Self::Off,
        }
    }
}

/// Default number of timed laps in Time Trial / Race mode (adjusted from 6 to 3).
pub const DEFAULT_RACE_LAPS: u8 = 3;
/// Selectable timed lap counts (0 = Endless).
pub const RACE_LAP_OPTIONS: [u8; 7] = [1, 2, 3, 5, 6, 10, 0];

pub fn next_race_laps(cur: u8) -> u8 {
    let idx = RACE_LAP_OPTIONS.iter().position(|&v| v == cur).unwrap_or(2);
    RACE_LAP_OPTIONS[(idx + 1) % RACE_LAP_OPTIONS.len()]
}

pub fn prev_race_laps(cur: u8) -> u8 {
    let idx = RACE_LAP_OPTIONS.iter().position(|&v| v == cur).unwrap_or(2);
    RACE_LAP_OPTIONS[(idx + RACE_LAP_OPTIONS.len() - 1) % RACE_LAP_OPTIONS.len()]
}

pub fn race_laps_label(laps: u8) -> String {
    if laps == 0 {
        "Endless".to_string()
    } else if laps == 1 {
        "1 Lap".to_string()
    } else {
        format!("{laps} Laps")
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum StickMode {
    Mode2,
    Mode1,
}

impl StickMode {
    pub fn name(self) -> &'static str {
        match self {
            Self::Mode2 => "Mode 2",
            Self::Mode1 => "Mode 1",
        }
    }

    pub fn toggle(self) -> Self {
        match self {
            Self::Mode2 => Self::Mode1,
            Self::Mode1 => Self::Mode2,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ThrottleMode {
    RcFull,
    GamepadCenter,
}

impl ThrottleMode {
    pub fn name(self) -> &'static str {
        match self {
            Self::RcFull => "RC Full",
            Self::GamepadCenter => "Pad Center",
        }
    }

    pub fn toggle(self) -> Self {
        match self {
            Self::RcFull => Self::GamepadCenter,
            Self::GamepadCenter => Self::RcFull,
        }
    }
}

/// Output routing between CardputerZero's 1.9" ST7789v3 LCD and Mini-HDMI external display.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DisplayOutput {
    /// Mirror to HDMI automatically whenever an HDMI display is connected (hotplug supported).
    Auto,
    /// Render exclusively to HDMI (shows static status card on LCD; falls back to LCD if unplugged).
    HdmiOnly,
    /// Render strictly to the built-in 1.9" LCD and ignore HDMI.
    LcdOnly,
}

impl DisplayOutput {
    #[cfg(test)]
    pub fn name(self) -> &'static str {
        match self {
            Self::Auto => "Auto (Mirror)",
            Self::HdmiOnly => "HDMI Only",
            Self::LcdOnly => "LCD Only",
        }
    }

    pub fn next(self) -> Self {
        match self {
            Self::Auto => Self::HdmiOnly,
            Self::HdmiOnly => Self::LcdOnly,
            Self::LcdOnly => Self::Auto,
        }
    }

    pub fn prev(self) -> Self {
        match self {
            Self::Auto => Self::LcdOnly,
            Self::HdmiOnly => Self::Auto,
            Self::LcdOnly => Self::HdmiOnly,
        }
    }

    pub fn serialize(self) -> &'static str {
        match self {
            Self::Auto => "auto",
            Self::HdmiOnly => "hdmi",
            Self::LcdOnly => "lcd",
        }
    }

    pub fn parse(s: &str) -> Self {
        match s {
            "hdmi" | "hdmi_only" => Self::HdmiOnly,
            "lcd" | "lcd_only" => Self::LcdOnly,
            _ => Self::Auto,
        }
    }
}

/// Internal software render resolution when Mini-HDMI output is active.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum HdmiResolution {
    /// Native built-in LCD resolution (320x170, lowest CPU & power).
    Native320,
    /// True 16:9 HD render (640x360: exact 2x to 720p, exact 3x to 1080p, no letterbox bars).
    Hd640,
    /// Extra-sharp 16:9 qHD render (960x540: exact 2x to 1080p).
    Qhd960,
}

impl HdmiResolution {
    pub fn name(self) -> &'static str {
        match self {
            Self::Native320 => "320x170 (1x)",
            Self::Hd640 => "640x360 (16:9)",
            Self::Qhd960 => "960x540 (qHD)",
        }
    }

    pub const fn dimensions(self) -> (usize, usize) {
        match self {
            Self::Native320 => (320, 170),
            Self::Hd640 => (640, 360),
            Self::Qhd960 => (960, 540),
        }
    }

    pub fn next(self) -> Self {
        match self {
            Self::Native320 => Self::Hd640,
            Self::Hd640 => Self::Qhd960,
            Self::Qhd960 => Self::Native320,
        }
    }

    pub fn prev(self) -> Self {
        match self {
            Self::Native320 => Self::Qhd960,
            Self::Hd640 => Self::Native320,
            Self::Qhd960 => Self::Hd640,
        }
    }

    pub fn serialize(self) -> &'static str {
        match self {
            Self::Native320 => "320",
            Self::Hd640 => "640",
            Self::Qhd960 => "960",
        }
    }

    pub fn parse(s: &str) -> Self {
        match s {
            "320" | "320x170" | "1x" => Self::Native320,
            "960" | "960x540" | "qhd" => Self::Qhd960,
            _ => Self::Hd640,
        }
    }
}

/// Physical Mini-HDMI display scanout mode (defaults to 1080p Full HD with 720p selectable for performance).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum HdmiOutputMode {
    /// 1920x1080 Full HD output (Default).
    Fhd1080p,
    /// 1280x720 HD output (Performance option — 2.25x lower scanout memory bandwidth).
    Hd720p,
}

impl HdmiOutputMode {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Fhd1080p => "1080p (Default)",
            Self::Hd720p => "720p (Perf)",
        }
    }

    pub const fn toggle(self) -> Self {
        match self {
            Self::Fhd1080p => Self::Hd720p,
            Self::Hd720p => Self::Fhd1080p,
        }
    }

    pub const fn serialize(self) -> &'static str {
        match self {
            Self::Fhd1080p => "1080p",
            Self::Hd720p => "720p",
        }
    }

    pub fn parse(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "720" | "720p" | "1280x720" | "perf" => Self::Hd720p,
            _ => Self::Fhd1080p,
        }
    }
}

/// Selectable 5.8 GHz VTX RF output power in the Drone Workbench.
/// Directly impacts effective RF range, obstacle NLOS penetration, VTX thermal output, and idle battery draw.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum VtxPower {
    Pit,
    Mw25,
    Mw100,
    Mw200,
    Mw400,
}

impl VtxPower {
    #[cfg(test)]
    pub const ALL: [Self; 5] = [
        Self::Pit,
        Self::Mw25,
        Self::Mw100,
        Self::Mw200,
        Self::Mw400,
    ];

    pub const fn name(self) -> &'static str {
        match self {
            Self::Pit => "Pit (0mW)",
            Self::Mw25 => "25 mW",
            Self::Mw100 => "100 mW",
            Self::Mw200 => "200 mW",
            Self::Mw400 => "400 mW",
        }
    }

    /// Fixed 5-character top-right OSD badge matching the Mobula7 HDZero layout (`"200MW"`, `" 25MW"`, `"  PIT"`).
    pub const fn osd_tag(self) -> &'static str {
        match self {
            Self::Pit => "  PIT",
            Self::Mw25 => " 25MW",
            Self::Mw100 => "100MW",
            Self::Mw200 => "200MW",
            Self::Mw400 => "400MW",
        }
    }

    /// Effective 5.8 GHz line-of-sight range multiplier (`200mW` = `1.00` baseline).
    #[inline]
    pub const fn rf_range_scale(self) -> f32 {
        match self {
            Self::Pit => 0.16,
            Self::Mw25 => 0.62,
            Self::Mw100 => 0.84,
            Self::Mw200 => 1.00,
            Self::Mw400 => 1.30,
        }
    }

    /// Effective NLOS obstacle attenuation multiplier (`< 1.0` = stronger penetration, `> 1.0` = more breakup).
    #[inline]
    pub const fn rf_occlusion_scale(self) -> f32 {
        match self {
            Self::Pit => 2.65,
            Self::Mw25 => 1.42,
            Self::Mw100 => 1.15,
            Self::Mw200 => 1.00,
            Self::Mw400 => 0.78,
        }
    }

    /// Baseline VTX + FC electronics current draw (in Amps, 1S-equivalent) even while disarmed.
    #[inline]
    pub const fn idle_amps(self) -> f32 {
        match self {
            Self::Pit => 0.18,
            Self::Mw25 => 0.34,
            Self::Mw100 => 0.48,
            Self::Mw200 => 0.64,
            Self::Mw400 => 0.88,
        }
    }

    /// Steady-state VTX self-heating contribution (in °C above ambient with zero airflow).
    #[inline]
    pub const fn idle_heat_c(self) -> f32 {
        match self {
            Self::Pit => 10.0,
            Self::Mw25 => 20.0,
            Self::Mw100 => 30.0,
            Self::Mw200 => 38.0,
            Self::Mw400 => 49.0,
        }
    }

    pub const fn next(self) -> Self {
        match self {
            Self::Pit => Self::Mw25,
            Self::Mw25 => Self::Mw100,
            Self::Mw100 => Self::Mw200,
            Self::Mw200 => Self::Mw400,
            Self::Mw400 => Self::Pit,
        }
    }

    pub const fn prev(self) -> Self {
        match self {
            Self::Pit => Self::Mw400,
            Self::Mw25 => Self::Pit,
            Self::Mw100 => Self::Mw25,
            Self::Mw200 => Self::Mw100,
            Self::Mw400 => Self::Mw200,
        }
    }

    pub const fn serialize(self) -> &'static str {
        match self {
            Self::Pit => "pit",
            Self::Mw25 => "25mw",
            Self::Mw100 => "100mw",
            Self::Mw200 => "200mw",
            Self::Mw400 => "400mw",
        }
    }

    pub fn parse(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "0" | "pit" | "0mw" => Self::Pit,
            "25" | "25mw" => Self::Mw25,
            "100" | "100mw" => Self::Mw100,
            "400" | "400mw" => Self::Mw400,
            _ => Self::Mw200,
        }
    }
}

/// Selectable 5.8 GHz VTX antenna in the Drone Workbench.
/// Adjusts both physical quad AUW (`weight_g`) and 5.8 GHz RF range, NLOS penetration, and multipath rejection.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum VtxAntenna {
    /// Stock ultralight linear dipole / whip (~0.8g baseline, +0g delta).
    LinearDipole,
    /// TrueRC Singularity 5.8 Micro/Lite RHCP (~2.0g, +1g delta) — ultralight whoop CP upgrade.
    TrueRcSingularity,
    /// Foxeer Lollipop 4 Stubby RHCP (~4.0g, +3g delta) — rugged 2.6 dBi freestyle CP.
    FoxeerLollipop,
    /// Lumenier AXII 2 RHCP (~6.5g, +6g delta) — tight axial ratio, high clarity.
    LumenierAxii,
    /// VAS Ion Pro RHCP (~8.0g, +7g delta) — long-range high-efficiency omni.
    VasIonPro,
    /// TBS Triumph Pro RHCP (~11.0g, +10g delta) — tank-grade 5" freestyle antenna, heaviest on micros.
    TbsTriumphPro,
}

impl VtxAntenna {
    #[cfg(test)]
    pub const ALL: [Self; 6] = [
        Self::LinearDipole,
        Self::TrueRcSingularity,
        Self::FoxeerLollipop,
        Self::LumenierAxii,
        Self::VasIonPro,
        Self::TbsTriumphPro,
    ];

    /// Compact label fitting inside the Drone Workbench value column.
    pub const fn short_name(self) -> &'static str {
        match self {
            Self::LinearDipole => "Linear Dipole",
            Self::TrueRcSingularity => "TrueRC Singul.",
            Self::FoxeerLollipop => "Foxeer Lollipop",
            Self::LumenierAxii => "Lumenier AXII 2",
            Self::VasIonPro => "VAS Ion Pro",
            Self::TbsTriumphPro => "TBS Triumph Pro",
        }
    }

    /// Compact telemetry card tag (`"<brand> +<g>g <pol>"`, max 16 chars).
    pub const fn telemetry_tag(self) -> &'static str {
        match self {
            Self::LinearDipole => "Linear +0g LIN",
            Self::TrueRcSingularity => "TrueRC +1g CP",
            Self::FoxeerLollipop => "Lolli4 +3g CP",
            Self::LumenierAxii => "AXII 2 +6g CP",
            Self::VasIonPro => "IonPro +7g CP",
            Self::TbsTriumphPro => "Triumph +10g CP",
        }
    }

    /// Additional mass in grams relative to the stock linear dipole (~0.8g included in dry mass).
    #[inline]
    pub const fn weight_delta_g(self) -> u16 {
        match self {
            Self::LinearDipole => 0,
            Self::TrueRcSingularity => 1,
            Self::FoxeerLollipop => 3,
            Self::LumenierAxii => 6,
            Self::VasIonPro => 7,
            Self::TbsTriumphPro => 10,
        }
    }

    /// True for circularly polarized (RHCP/LHCP) antennas; false for linear dipoles.
    #[inline]
    pub const fn is_cp(self) -> bool {
        !matches!(self, Self::LinearDipole)
    }

    /// Effective 5.8 GHz range multiplier (`LinearDipole` = `1.00` baseline).
    #[inline]
    pub const fn rf_range_scale(self) -> f32 {
        match self {
            Self::LinearDipole => 1.00,
            Self::TrueRcSingularity => 1.12,
            Self::FoxeerLollipop => 1.20,
            Self::LumenierAxii => 1.28,
            Self::VasIonPro => 1.34,
            Self::TbsTriumphPro => 1.38,
        }
    }

    /// NLOS obstacle attenuation multiplier (`< 1.0` = cleaner penetration through walls/foliage).
    #[inline]
    pub const fn rf_occlusion_scale(self) -> f32 {
        match self {
            Self::LinearDipole => 1.00,
            Self::TrueRcSingularity => 0.86,
            Self::FoxeerLollipop => 0.80,
            Self::LumenierAxii => 0.74,
            Self::VasIonPro => 0.70,
            Self::TbsTriumphPro => 0.66,
        }
    }

    /// Ground-Fresnel & concrete multipath reflection susceptibility (`< 1.0` = stronger CP rejection).
    #[inline]
    pub const fn multipath_scale(self) -> f32 {
        match self {
            Self::LinearDipole => 1.00,
            Self::TrueRcSingularity => 0.62,
            Self::FoxeerLollipop => 0.55,
            Self::LumenierAxii => 0.48,
            Self::VasIonPro => 0.45,
            Self::TbsTriumphPro => 0.42,
        }
    }

    pub const fn next(self) -> Self {
        match self {
            Self::LinearDipole => Self::TrueRcSingularity,
            Self::TrueRcSingularity => Self::FoxeerLollipop,
            Self::FoxeerLollipop => Self::LumenierAxii,
            Self::LumenierAxii => Self::VasIonPro,
            Self::VasIonPro => Self::TbsTriumphPro,
            Self::TbsTriumphPro => Self::LinearDipole,
        }
    }

    pub const fn prev(self) -> Self {
        match self {
            Self::LinearDipole => Self::TbsTriumphPro,
            Self::TrueRcSingularity => Self::LinearDipole,
            Self::FoxeerLollipop => Self::TrueRcSingularity,
            Self::LumenierAxii => Self::FoxeerLollipop,
            Self::VasIonPro => Self::LumenierAxii,
            Self::TbsTriumphPro => Self::VasIonPro,
        }
    }

    pub const fn serialize(self) -> &'static str {
        match self {
            Self::LinearDipole => "linear",
            Self::TrueRcSingularity => "singularity",
            Self::FoxeerLollipop => "lollipop",
            Self::LumenierAxii => "axii2",
            Self::VasIonPro => "ionpro",
            Self::TbsTriumphPro => "triumph",
        }
    }

    pub fn parse(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "singularity" | "truerc" => Self::TrueRcSingularity,
            "lollipop" | "foxeer" => Self::FoxeerLollipop,
            "axii" | "axii2" | "lumenier" => Self::LumenierAxii,
            "ion" | "ionpro" | "vas" => Self::VasIonPro,
            "triumph" | "triumphpro" | "tbs" => Self::TbsTriumphPro,
            _ => Self::LinearDipole,
        }
    }
}

/// Standard 5.8 GHz FPV Raceband VTX channels (`R1`..=`R8`, 5658–5917 MHz).
/// When `vtx_channel_sim` is enabled, each channel realistically reacts to 5 GHz Wi-Fi overlap,
/// wavelength-dependent wall/foliage penetration, antenna band-edge VSWR, and multi-pilot IMD spacing.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum VtxChannel {
    R1,
    R2,
    R3,
    R4,
    R5,
    R6,
    R7,
    R8,
}

impl VtxChannel {
    pub const ALL: [Self; 8] = [
        Self::R1,
        Self::R2,
        Self::R3,
        Self::R4,
        Self::R5,
        Self::R6,
        Self::R7,
        Self::R8,
    ];

    #[inline]
    pub const fn index(self) -> usize {
        match self {
            Self::R1 => 0,
            Self::R2 => 1,
            Self::R3 => 2,
            Self::R4 => 3,
            Self::R5 => 4,
            Self::R6 => 5,
            Self::R7 => 6,
            Self::R8 => 7,
        }
    }

    #[inline]
    pub const fn freq_mhz(self) -> u16 {
        match self {
            Self::R1 => 5658,
            Self::R2 => 5695,
            Self::R3 => 5732,
            Self::R4 => 5769,
            Self::R5 => 5806,
            Self::R6 => 5843,
            Self::R7 => 5880,
            Self::R8 => 5917,
        }
    }

    /// 2-character Raceband badge (`"R1"`..`"R8"`).
    pub const fn short_tag(self) -> &'static str {
        match self {
            Self::R1 => "R1",
            Self::R2 => "R2",
            Self::R3 => "R3",
            Self::R4 => "R4",
            Self::R5 => "R5",
            Self::R6 => "R6",
            Self::R7 => "R7",
            Self::R8 => "R8",
        }
    }

    /// Compact 7-character OSD badge (`"R1 5658"`..`"R8 5917"`).
    pub const fn osd_tag(self) -> &'static str {
        match self {
            Self::R1 => "R1 5658",
            Self::R2 => "R2 5695",
            Self::R3 => "R3 5732",
            Self::R4 => "R4 5769",
            Self::R5 => "R5 5806",
            Self::R6 => "R6 5843",
            Self::R7 => "R7 5880",
            Self::R8 => "R8 5917",
        }
    }

    /// Short RF trait summary for menus (max 16 chars).
    pub const fn rf_hint(self) -> &'static str {
        match self {
            Self::R1 => "HiPen / No WiFi",
            Self::R2 => "Clean / GoodPen",
            Self::R3 => "MidLOS / WiFi",
            Self::R4 => "MaxLOS / HiWiFi",
            Self::R5 => "HiLOS / HiWiFi",
            Self::R6 => "Bal / LoWiFi",
            Self::R7 => "NoWiFi / Crisp",
            Self::R8 => "IMD6 / ShortRng",
        }
    }

    /// Open-field LOS range multiplier (5.80 GHz center R4/R5 matches antenna VSWR peak; R8 has band-edge rolloff).
    #[inline]
    pub const fn rf_range_scale(self) -> f32 {
        match self {
            Self::R1 => 1.01,
            Self::R2 => 1.03,
            Self::R3 => 1.04,
            Self::R4 => 1.08,
            Self::R5 => 1.07,
            Self::R6 => 1.02,
            Self::R7 => 0.96,
            Self::R8 => 0.91,
        }
    }

    /// Obstacle/foliage NLOS attenuation multiplier (lower frequency = longer wavelength = better penetration).
    #[inline]
    pub const fn rf_occlusion_scale(self) -> f32 {
        match self {
            Self::R1 => 0.88,
            Self::R2 => 0.91,
            Self::R3 => 0.95,
            Self::R4 => 0.99,
            Self::R5 => 1.02,
            Self::R6 => 1.06,
            Self::R7 => 1.12,
            Self::R8 => 1.20,
        }
    }

    /// 5 GHz U-NII-3 Wi-Fi overlap factor (`0.0` = clean of Wi-Fi ch 149-165, `1.0` = direct peak overlap on R4).
    #[inline]
    pub const fn wifi_susceptibility(self) -> f32 {
        match self {
            Self::R1 => 0.06,
            Self::R2 => 0.10,
            Self::R3 => 0.55,
            Self::R4 => 1.00,
            Self::R5 => 0.85,
            Self::R6 => 0.30,
            Self::R7 => 0.03,
            Self::R8 => 0.00,
        }
    }

    /// Indoor/ground multipath reflection sensitivity (higher Raceband channels reject reflective echo cleanly).
    #[inline]
    pub const fn multipath_scale(self) -> f32 {
        match self {
            Self::R1 => 1.06,
            Self::R2 => 1.03,
            Self::R3 => 1.00,
            Self::R4 => 0.98,
            Self::R5 => 0.95,
            Self::R6 => 0.90,
            Self::R7 => 0.84,
            Self::R8 => 0.78,
        }
    }

    pub const fn next(self) -> Self {
        Self::ALL[(self.index() + 1) % 8]
    }

    pub const fn prev(self) -> Self {
        Self::ALL[(self.index() + 7) % 8]
    }

    pub const fn serialize(self) -> &'static str {
        match self {
            Self::R1 => "r1",
            Self::R2 => "r2",
            Self::R3 => "r3",
            Self::R4 => "r4",
            Self::R5 => "r5",
            Self::R6 => "r6",
            Self::R7 => "r7",
            Self::R8 => "r8",
        }
    }

    pub fn parse(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "r2" | "2" | "5695" => Self::R2,
            "r3" | "3" | "5732" => Self::R3,
            "r4" | "4" | "5769" => Self::R4,
            "r5" | "5" | "5806" => Self::R5,
            "r6" | "6" | "5843" => Self::R6,
            "r7" | "7" | "5880" => Self::R7,
            "r8" | "8" | "5917" => Self::R8,
            _ => Self::R1,
        }
    }
}

/// FPV camera & lens hardware visual profiles selectable in Settings -> Camera.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum CameraProfile {
    /// Automatically matches the active quadcopter's stock camera hardware.
    Auto,
    /// BetaFPV C03 1200TVL 1/3" micro CMOS + 2.1mm 160° M7 lens (warm punchy micro-CMOS, moderate vignette).
    C03,
    /// TinyWhoop Pinchy Cam 1.8mm fisheye nano CMOS (strong barrel fisheye warp, rounded dark vignette, vivid contrast).
    Pinchy,
    /// BetaFPV Air Cam / ultralight race CMOS (neutral-cool daylight WDR, lifted shadow detail, crisp edges).
    AirCam,
    /// HDZero Nano Lite / Lux 720p60 digital progressive CMOS (scanline-free digital feed + RGB chroma packet breakup).
    HdZero,
}

impl CameraProfile {
    #[cfg(test)]
    pub const ALL: [Self; 5] = [
        Self::Auto,
        Self::C03,
        Self::Pinchy,
        Self::AirCam,
        Self::HdZero,
    ];

    pub const fn name(self) -> &'static str {
        match self {
            Self::Auto => "Auto (Quad)",
            Self::C03 => "BetaFPV C03",
            Self::Pinchy => "Pinchy Fisheye",
            Self::AirCam => "Air Cam WDR",
            Self::HdZero => "HDZero 720p",
        }
    }

    pub const fn short_name(self) -> &'static str {
        match self {
            Self::Auto => "Auto",
            Self::C03 => "C03",
            Self::Pinchy => "Pinchy",
            Self::AirCam => "AirCam",
            Self::HdZero => "HDZero",
        }
    }

    /// Resolve `Auto` to the authentic stock camera mounted on `quad`.
    #[inline]
    pub const fn resolve(self, quad: QuadClass) -> Self {
        match self {
            Self::Auto => match quad {
                QuadClass::Mobula7FreestyleHD | QuadClass::Mobula6FreestyleHD => Self::HdZero,
                QuadClass::Whoop65 => Self::Pinchy,
                QuadClass::Air75II => Self::AirCam,
                QuadClass::Meteor75ProII => Self::C03,
                QuadClass::Toothpick3 | QuadClass::Freestyle5 | QuadClass::Racer5 => Self::AirCam,
            },
            explicit => explicit,
        }
    }

    /// True when the active camera/VTX chain outputs an HDZero progressive digital feed.
    #[inline]
    pub const fn is_hdzero_feed(self, quad: QuadClass) -> bool {
        matches!(self.resolve(quad), Self::HdZero)
    }

    pub const fn next(self) -> Self {
        match self {
            Self::Auto => Self::C03,
            Self::C03 => Self::Pinchy,
            Self::Pinchy => Self::AirCam,
            Self::AirCam => Self::HdZero,
            Self::HdZero => Self::Auto,
        }
    }

    pub const fn prev(self) -> Self {
        match self {
            Self::Auto => Self::HdZero,
            Self::C03 => Self::Auto,
            Self::Pinchy => Self::C03,
            Self::AirCam => Self::Pinchy,
            Self::HdZero => Self::AirCam,
        }
    }

    pub const fn serialize(self) -> &'static str {
        match self {
            Self::Auto => "auto",
            Self::C03 => "c03",
            Self::Pinchy => "pinchy",
            Self::AirCam => "aircam",
            Self::HdZero => "hdzero",
        }
    }

    pub fn parse(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "c03" => Self::C03,
            "pinchy" => Self::Pinchy,
            "air" | "aircam" | "air_cam" => Self::AirCam,
            "hdz" | "hdzero" => Self::HdZero,
            _ => Self::Auto,
        }
    }
}

/// Built-in 1.9" LCD backlight policy while Mini-HDMI output is active.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum HdmiLcdBacklight {
    /// Dim the built-in LCD backlight (~12%) while HDMI is active to save battery.
    Dim,
    /// Turn the built-in LCD backlight completely off (0%) and pause SPI blits while HDMI is active.
    Off,
    /// Leave the built-in LCD backlight untouched at full user brightness.
    KeepOn,
}

impl HdmiLcdBacklight {
    pub fn name(self) -> &'static str {
        match self {
            Self::Dim => "Dim (12%)",
            Self::Off => "Off (0%)",
            Self::KeepOn => "Keep On",
        }
    }

    pub fn next(self) -> Self {
        match self {
            Self::Dim => Self::Off,
            Self::Off => Self::KeepOn,
            Self::KeepOn => Self::Dim,
        }
    }

    pub fn prev(self) -> Self {
        match self {
            Self::Dim => Self::KeepOn,
            Self::Off => Self::Dim,
            Self::KeepOn => Self::Off,
        }
    }

    pub fn serialize(self) -> &'static str {
        match self {
            Self::Dim => "dim",
            Self::Off => "off",
            Self::KeepOn => "on",
        }
    }

    pub fn parse(s: &str) -> Self {
        match s {
            "off" | "0" => Self::Off,
            "on" | "keep" | "keep_on" => Self::KeepOn,
            _ => Self::Dim,
        }
    }
}

/// Binding for a radio controller AUX switch (EV_ABS axis) or button (EV_KEY code).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum AuxBinding {
    None,
    Axis { code: u16, invert: bool },
    Button { code: u16 },
}

impl AuxBinding {
    pub fn short_label(self) -> String {
        match self {
            Self::None => "-".to_string(),
            Self::Axis { code, invert } => {
                if invert { format!("A{code}-") } else { format!("A{code}+") }
            }
            Self::Button { code } => format!("B{code}"),
        }
    }

    pub fn serialize(self) -> String {
        match self {
            Self::None => "none".to_string(),
            Self::Axis { code, invert } => format!("axis:{code}:{}", invert as u8),
            Self::Button { code } => format!("btn:{code}"),
        }
    }

    pub fn parse(s: &str) -> Self {
        let mut parts = s.split(':');
        match parts.next() {
            Some("axis") => {
                if let Some(Ok(code)) = parts.next().map(|x| x.parse::<u16>()) {
                    let invert = parts.next() == Some("1");
                    return Self::Axis { code, invert };
                }
            }
            Some("btn") => {
                if let Some(Ok(code)) = parts.next().map(|x| x.parse::<u16>()) {
                    return Self::Button { code };
                }
            }
            _ => {}
        }
        Self::None
    }
}

#[derive(Clone, Debug)]
pub struct Config {
    pub quad: QuadClass,
    pub battery_pack: BatteryPack,
    pub prop_wash: PropWashLevel,
    pub vtx_power: VtxPower,
    pub vtx_antenna: VtxAntenna,
    pub vtx_channel: VtxChannel,
    /// When enabled, VTX channels R1–R8 realistically react to 5 GHz Wi-Fi, penetration, VSWR, and multi-pilot splatter.
    pub vtx_channel_sim: bool,
    // "The Zone"-style real physical Drone Tuning parameters (no abstract percentages!)
    pub weight_g: u16,     // Total AUW in grams (15..=1500 g)
    pub thrust_g: u16,     // Max static thrust in grams (40..=8000 g)
    pub air_drag: u8,      // Aerodynamic drag * 100 (5..=100 -> 0.05..=1.00)
    pub rotor_grip: u8,    // In-plane rotor grip * 100 (0..=100 -> 0.00..=1.00)
    pub motor_lag_ms: u8,  // Motor/ESC spool lag in ms (5..=45 ms)
    pub thr_mid: u8,       // Betaflight throttle mid * 100 (20..=70 -> 0.20..=0.70)
    pub thr_expo: u8,      // Betaflight throttle expo * 100 (0..=80 -> 0.00..=0.80)

    pub flight_mode: FlightMode,
    pub rates: RatesPreset,
    pub roll_rates: AxisRates,
    pub pitch_rates: AxisRates,
    pub yaw_rates: AxisRates,
    pub camera_tilt_deg: u8,
    pub camera_profile: CameraProfile,
    pub theme: VisualTheme,
    pub render_style: RenderStyle,
    pub ui_theme: UiTheme,
    pub detail_high: bool,
    pub sky_detail: bool,
    pub analog_filter: bool,
    pub sound_on: bool,
    pub osd_enabled: bool,
    pub osd_crosshair: bool,
    pub osd_mode_score: bool,
    pub osd_timer: bool,
    pub osd_throttle: bool,
    pub osd_battery: bool,
    pub osd_temp: bool,
    pub osd_vtx_channel: bool,
    pub osd_craft_speed: bool,
    pub osd_warnings: bool,
    pub osd_bot_names: bool,
    pub debug_osd: bool,
    pub fov_deg: u8,
    pub game_mode: GameMode,
    /// Timed race lap count (default 3; 0 = Endless).
    pub race_laps: u8,
    /// Competition AI bots toggle & difficulty (Off / Easy / Hard).
    pub bot_difficulty: BotDifficulty,
    pub track_index: usize,
    pub stick_mode: StickMode,
    pub throttle_mode: ThrottleMode,
    pub invert_pitch: bool,
    pub invert_throttle: bool,
    pub invert_yaw: bool,
    pub invert_roll: bool,
    pub axis_thr: Option<u16>,
    pub axis_yaw: Option<u16>,
    pub axis_pit: Option<u16>,
    pub axis_rol: Option<u16>,
    pub aux_arm: AuxBinding,
    pub aux_mode: AuxBinding,
    pub aux_turtle: AuxBinding,
    /// Optional radio controller switch/button for instant quick respawn.
    pub aux_respawn: AuxBinding,
    pub stick_overlay: StickOverlay,
    pub display_output: DisplayOutput,
    pub hdmi_output_mode: HdmiOutputMode,
    pub hdmi_resolution: HdmiResolution,
    pub hdmi_lcd_backlight: HdmiLcdBacklight,
    pub bt_briefing_seen: bool,
    pub imu_briefing_seen: bool,
    /// BT Auto-WiFi: pause the shared 2.4 GHz Wi-Fi radio while flying on a Bluetooth controller.
    pub bt_wifi_autopause: bool,
    /// Auto DVR: record lightweight blackbox flight replays in the background during flight.
    pub auto_dvr: bool,
    /// OLED burn-in protection & true-black power saving (for OLED HDMI monitors/goggles).
    pub oled_care: OledCare,
    pub best_laps_ms: [u32; NUM_TRACKS],
    pub best_freestyle_scores: [u32; NUM_TRACKS],
    pub best_race_scores: [u32; NUM_TRACKS],
}

impl Default for Config {
    fn default() -> Self {
        let (roll_rates, pitch_rates, yaw_rates) = RatesPreset::Soft.axis_defaults();
        Self {
            quad: QuadClass::Air75II,
            battery_pack: BatteryPack::LavaII580,
            prop_wash: PropWashLevel::Stock,
            vtx_power: VtxPower::Mw200,
            vtx_antenna: VtxAntenna::LinearDipole,
            vtx_channel: VtxChannel::R1,
            vtx_channel_sim: false,
            weight_g: 35,
            thrust_g: 155,
            air_drag: 46,
            rotor_grip: 58,
            motor_lag_ms: 12,
            thr_mid: 32,
            thr_expo: 25,
            flight_mode: FlightMode::Acro,
            rates: RatesPreset::Soft,
            roll_rates,
            pitch_rates,
            yaw_rates,
            camera_tilt_deg: QuadClass::Air75II.stock_camera_tilt_deg(),
            camera_profile: CameraProfile::Auto,
            theme: VisualTheme::Summer,
            render_style: RenderStyle::CelShaded,
            ui_theme: UiTheme::Monokai,
            detail_high: true,
            sky_detail: true,
            analog_filter: true,
            sound_on: true,
            osd_enabled: true,
            osd_crosshair: true,
            osd_mode_score: true,
            osd_timer: true,
            osd_throttle: true,
            osd_battery: true,
            osd_temp: true,
            osd_vtx_channel: true,
            osd_craft_speed: true,
            osd_warnings: true,
            osd_bot_names: true,
            debug_osd: false,
            fov_deg: QuadClass::Air75II.stock_fov_preset().deg(),
            game_mode: GameMode::Freestyle,
            race_laps: DEFAULT_RACE_LAPS,
            bot_difficulty: BotDifficulty::Off,
            track_index: 0,
            stick_mode: StickMode::Mode2,
            throttle_mode: ThrottleMode::RcFull,
            invert_pitch: false,
            invert_throttle: false,
            invert_yaw: false,
            invert_roll: false,
            axis_thr: None,
            axis_yaw: None,
            axis_pit: None,
            axis_rol: None,
            aux_arm: AuxBinding::None,
            aux_mode: AuxBinding::None,
            aux_turtle: AuxBinding::None,
            aux_respawn: AuxBinding::None,
            stick_overlay: StickOverlay::Trails,
            display_output: DisplayOutput::Auto,
            hdmi_output_mode: HdmiOutputMode::Fhd1080p,
            hdmi_resolution: HdmiResolution::Hd640,
            hdmi_lcd_backlight: HdmiLcdBacklight::Dim,
            bt_briefing_seen: false,
            imu_briefing_seen: false,
            bt_wifi_autopause: true,
            auto_dvr: true,
            oled_care: OledCare::Off,
            best_laps_ms: [0; NUM_TRACKS],
            best_freestyle_scores: [0; NUM_TRACKS],
            best_race_scores: [0; NUM_TRACKS],
        }
    }
}

impl Config {
    /// Returns the stored top score for the given map index and game mode.
    #[inline]
    pub fn top_score(&self, track_index: usize, mode: GameMode) -> u32 {
        let idx = track_index.min(NUM_TRACKS - 1);
        match mode {
            GameMode::Freestyle => self.best_freestyle_scores[idx],
            GameMode::Race => self.best_race_scores[idx],
        }
    }

    /// Returns the highest score achieved on the given map across all game modes.
    #[cfg(test)]
    #[inline]
    pub fn max_map_score(&self, track_index: usize) -> u32 {
        let idx = track_index.min(NUM_TRACKS - 1);
        self.best_freestyle_scores[idx].max(self.best_race_scores[idx])
    }

    /// Records a score for the given map index and game mode. Returns `true` if a new top score was set.
    #[inline]
    pub fn record_score(&mut self, track_index: usize, mode: GameMode, score: u32) -> bool {
        let idx = track_index.min(NUM_TRACKS - 1);
        let slot = match mode {
            GameMode::Freestyle => &mut self.best_freestyle_scores[idx],
            GameMode::Race => &mut self.best_race_scores[idx],
        };
        if score > *slot {
            *slot = score;
            true
        } else {
            false
        }
    }
    /// Switch quad preset and load its real-world physical stock specs (grams, drag, grip, motor lag).
    pub fn set_quad(&mut self, new_quad: QuadClass) {
        self.quad = new_quad;
        if !self.battery_pack.is_compatible(new_quad) {
            self.battery_pack = BatteryPack::Stock;
        }
        self.reset_drone_tuning();
        self.apply_quad_stock_camera();
    }

    /// Apply the active quadcopter's authentic stock camera tilt, lens FOV preset, and Auto optics profile.
    pub fn apply_quad_stock_camera(&mut self) {
        self.camera_tilt_deg = self.quad.stock_camera_tilt_deg();
        self.fov_deg = self.quad.stock_fov_preset().deg();
        self.camera_profile = CameraProfile::Auto;
    }

    /// Switch battery pack and adjust total `weight_g` by the real battery mass delta without rounding drift.
    pub fn set_battery_pack(&mut self, new_pack: BatteryPack) {
        let eff_pack = if new_pack.is_compatible(self.quad) {
            new_pack
        } else {
            BatteryPack::Stock
        };
        let p = self.quad.params();
        let (_, old_g, _) = self.battery_pack.specs(&p);
        let (_, new_g, _) = eff_pack.specs(&p);
        let ant_g = self.vtx_antenna.weight_delta_g() as f32;
        let base_old = (p.dry_mass_g + old_g + ant_g).round() as i32;
        let base_new = (p.dry_mass_g + new_g + ant_g).round() as i32;
        let user_offset = self.weight_g as i32 - base_old;
        self.battery_pack = eff_pack;
        self.weight_g = (base_new + user_offset).clamp(15, 1500) as u16;
    }

    /// Switch VTX antenna and adjust total `weight_g` by the real antenna mass delta.
    pub fn set_antenna(&mut self, new_antenna: VtxAntenna) {
        let delta = new_antenna.weight_delta_g() as i32 - self.vtx_antenna.weight_delta_g() as i32;
        self.vtx_antenna = new_antenna;
        self.weight_g = (self.weight_g as i32 + delta).clamp(15, 1500) as u16;
    }

    /// Reset all numeric drone tuning values back to the current Quad Preset + Battery Pack stock specs.
    pub fn reset_drone_tuning(&mut self) {
        let p = self.quad.params();
        let (_, batt_g, _) = self.battery_pack.specs(&p);
        self.vtx_antenna = VtxAntenna::LinearDipole;
        self.vtx_power = VtxPower::Mw200;
        self.weight_g = (p.dry_mass_g + batt_g + self.vtx_antenna.weight_delta_g() as f32)
            .round()
            .clamp(15.0, 1500.0) as u16;
        self.thrust_g = p.thrust_g;
        self.air_drag = p.air_drag;
        self.rotor_grip = p.rotor_grip;
        self.motor_lag_ms = p.motor_lag_ms;
        self.thr_mid = p.thr_mid;
        self.thr_expo = 25;
    }

    /// Thrust-to-weight ratio computed directly from `thrust_g / weight_g`.
    pub fn effective_twr(&self) -> f32 {
        (self.thrust_g as f32) / (self.weight_g as f32).max(15.0)
    }

    /// Return the representative `AxisRates` for a Rates sub-tab (`All` displays `roll_rates`).
    #[inline]
    pub fn rates_for_tab(&self, tab: RateAxisTab) -> AxisRates {
        match tab {
            RateAxisTab::All | RateAxisTab::Roll => self.roll_rates,
            RateAxisTab::Pitch => self.pitch_rates,
            RateAxisTab::Yaw => self.yaw_rates,
        }
    }

    /// True when viewing the `ALL` rates tab and the three axes currently differ on `field`.
    pub fn rate_field_mixed_on_all(&self, tab: RateAxisTab, field: RateField) -> bool {
        if tab != RateAxisTab::All {
            return false;
        }
        match field {
            RateField::Center => {
                self.roll_rates.center != self.pitch_rates.center
                    || self.roll_rates.center != self.yaw_rates.center
            }
            RateField::Max => {
                self.roll_rates.max != self.pitch_rates.max
                    || self.roll_rates.max != self.yaw_rates.max
            }
            RateField::Expo => {
                self.roll_rates.expo != self.pitch_rates.expo
                    || self.roll_rates.expo != self.yaw_rates.expo
            }
        }
    }

    /// Apply a rate preset to all axes (on `All`) or to a single axis (`Roll`/`Pitch`/`Yaw`).
    pub fn apply_rate_preset_for(&mut self, tab: RateAxisTab, preset: RatesPreset) {
        let (r, p, y) = preset.axis_defaults();
        match tab {
            RateAxisTab::All => {
                self.roll_rates = r;
                self.pitch_rates = p;
                self.yaw_rates = y;
                self.rates = preset;
            }
            RateAxisTab::Roll => {
                self.roll_rates = r;
                self.refresh_rates_preset_tag();
            }
            RateAxisTab::Pitch => {
                self.pitch_rates = p;
                self.refresh_rates_preset_tag();
            }
            RateAxisTab::Yaw => {
                self.yaw_rates = y;
                self.refresh_rates_preset_tag();
            }
        }
    }

    /// Adjust `field` by +-10 on the chosen axis tab (`All` steps all three axes independently).
    pub fn step_rate_10(&mut self, tab: RateAxisTab, field: RateField, increase: bool) {
        match tab {
            RateAxisTab::All => {
                self.roll_rates.step_field_10(field, increase);
                self.pitch_rates.step_field_10(field, increase);
                self.yaw_rates.step_field_10(field, increase);
            }
            RateAxisTab::Roll => self.roll_rates.step_field_10(field, increase),
            RateAxisTab::Pitch => self.pitch_rates.step_field_10(field, increase),
            RateAxisTab::Yaw => self.yaw_rates.step_field_10(field, increase),
        }
        self.refresh_rates_preset_tag();
    }

    /// Parse a manually typed number and assign it to `field` on `tab` (`All` sets all three axes).
    pub fn set_rate_manual(&mut self, tab: RateAxisTab, field: RateField, raw: &str) -> bool {
        let ok = match tab {
            RateAxisTab::All => {
                let mut probe = self.roll_rates;
                if probe.parse_and_set_field(field, raw) {
                    self.roll_rates.parse_and_set_field(field, raw);
                    self.pitch_rates.parse_and_set_field(field, raw);
                    self.yaw_rates.parse_and_set_field(field, raw);
                    true
                } else {
                    false
                }
            }
            RateAxisTab::Roll => self.roll_rates.parse_and_set_field(field, raw),
            RateAxisTab::Pitch => self.pitch_rates.parse_and_set_field(field, raw),
            RateAxisTab::Yaw => self.yaw_rates.parse_and_set_field(field, raw),
        };
        if ok {
            self.refresh_rates_preset_tag();
        }
        ok
    }

    fn refresh_rates_preset_tag(&mut self) {
        for preset in [RatesPreset::Soft, RatesPreset::Normal, RatesPreset::Fast] {
            let (r, p, y) = preset.axis_defaults();
            if self.roll_rates == r && self.pitch_rates == p && self.yaw_rates == y {
                self.rates = preset;
                return;
            }
        }
        self.rates = RatesPreset::Custom;
    }

    /// Compact summary string of current rates for the Main Menu Settings preview card.
    pub fn rates_summary(&self) -> String {
        if self.roll_rates == self.pitch_rates && self.rates != RatesPreset::Custom {
            format!("{} {}/{}", self.rates.name(), self.roll_rates.center, self.roll_rates.max)
        } else {
            format!(
                "R:{} P:{} Y:{}",
                self.roll_rates.max, self.pitch_rates.max, self.yaw_rates.max
            )
        }
    }

    fn config_path() -> PathBuf {
        let home = std::env::var("HOME").unwrap_or_else(|_| "/tmp".to_string());
        PathBuf::from(home).join(".config").join("stickzero").join("config.txt")
    }

    pub fn load() -> Self {
        Self::load_from_path(&Self::config_path())
    }

    pub fn load_from_path(path: &std::path::Path) -> Self {
        let Ok(text) = fs::read_to_string(path) else {
            return Self::default();
        };
        Self::parse_from_str(&text)
    }

    pub fn parse_from_str(text: &str) -> Self {
        let mut cfg = Self::default();
        let mut tuning_ver: u8 = 1;
        let mut custom_weight: Option<u16> = None;
        let mut custom_thrust: Option<u16> = None;
        let mut custom_drag: Option<u8> = None;
        let mut custom_grip: Option<u8> = None;
        let mut custom_lag: Option<u8> = None;
        let mut custom_mid: Option<u8> = None;
        let mut custom_vtx: Option<VtxPower> = None;
        let mut custom_antenna: Option<VtxAntenna> = None;

        let mut legacy_center: Option<u16> = None;
        let mut legacy_max: Option<u16> = None;
        let mut legacy_expo: Option<u8> = None;

        let mut roll_c: Option<u16> = None;
        let mut roll_m: Option<u16> = None;
        let mut roll_e: Option<u8> = None;
        let mut pitch_c: Option<u16> = None;
        let mut pitch_m: Option<u16> = None;
        let mut pitch_e: Option<u8> = None;
        let mut yaw_c: Option<u16> = None;
        let mut yaw_m: Option<u16> = None;
        let mut yaw_e: Option<u8> = None;

        for line in text.lines() {
            let Some((k, v)) = line.split_once('=') else { continue };
            let k = k.trim();
            let v = v.trim();
            match k {
                "tuning_ver" => if let Ok(n) = v.parse::<u8>() { tuning_ver = n; },
                "quad" => cfg.quad = match v {
                    "air75ii" => QuadClass::Air75II,
                    "meteor75proii" | "meteor85proii" => QuadClass::Meteor75ProII,
                    "mobula7hd" | "mobula7" | "mobula7freestylehd" => QuadClass::Mobula7FreestyleHD,
                    "mobula6hd" | "mobula6" | "mobula6freestylehd" => QuadClass::Mobula6FreestyleHD,
                    "whoop65" => QuadClass::Whoop65,
                    "toothpick3" => QuadClass::Toothpick3,
                    "freestyle5" => QuadClass::Freestyle5,
                    "racer5" => QuadClass::Racer5,
                    _ => QuadClass::Air75II,
                },
                "battery_pack" => cfg.battery_pack = match v {
                    "webleed300" => BatteryPack::WeBleed300,
                    "tattu300" => BatteryPack::Tattu300,
                    "gnb340" => BatteryPack::Gnb340,
                    "webleed450" => BatteryPack::WeBleed450,
                    "tattu450" => BatteryPack::Tattu450,
                    "lava480" => BatteryPack::LavaII480,
                    "gnb530" => BatteryPack::Gnb530,
                    "lava580" => BatteryPack::LavaII580,
                    "lava680" => BatteryPack::LavaII680,
                    "stock" => BatteryPack::Stock,
                    "off" => BatteryPack::Off,
                    _ => BatteryPack::LavaII580,
                },
                "prop_wash" => cfg.prop_wash = match v {
                    "0" | "off" => PropWashLevel::Off,
                    "2" | "max" => PropWashLevel::Max,
                    _ => PropWashLevel::Stock,
                },
                "vtx_power" => custom_vtx = Some(VtxPower::parse(v)),
                "vtx_antenna" => custom_antenna = Some(VtxAntenna::parse(v)),
                "vtx_channel" => cfg.vtx_channel = VtxChannel::parse(v),
                "vtx_channel_sim" => cfg.vtx_channel_sim = v == "1",
                "weight_g" => if let Ok(n) = v.parse::<u16>() { custom_weight = Some(n.clamp(15, 1500)); },
                "thrust_g" => if let Ok(n) = v.parse::<u16>() { custom_thrust = Some(n.clamp(40, 8000)); },
                "air_drag" => if let Ok(n) = v.parse::<u8>() { custom_drag = Some(n.clamp(5, 100)); },
                "rotor_grip" => if let Ok(n) = v.parse::<u8>() { custom_grip = Some(n.clamp(0, 100)); },
                "motor_lag_ms" => if let Ok(n) = v.parse::<u8>() { custom_lag = Some(n.clamp(5, 45)); },
                "thr_mid" => if let Ok(n) = v.parse::<u8>() { custom_mid = Some(n.clamp(20, 70)); },
                "thr_expo" => if let Ok(n) = v.parse::<u8>() { cfg.thr_expo = n.clamp(0, 80); },
                "flight_mode" => cfg.flight_mode = match v {
                    "horizon" => FlightMode::Horizon,
                    "angle" => FlightMode::Angle,
                    _ => FlightMode::Acro,
                },
                "rates" => cfg.rates = match v {
                    "soft" => RatesPreset::Soft,
                    "normal" => RatesPreset::Normal,
                    "fast" => RatesPreset::Fast,
                    "custom" => RatesPreset::Custom,
                    _ => RatesPreset::Soft,
                },
                "rate_center" => if let Ok(n) = v.parse::<u16>() {
                    legacy_center = Some(n.clamp(AxisRates::CENTER_MIN, AxisRates::CENTER_MAX));
                },
                "rate_max" => if let Ok(n) = v.parse::<u16>() {
                    legacy_max = Some(n.clamp(AxisRates::MAX_MIN, AxisRates::MAX_MAX));
                },
                "rate_expo" => if let Ok(n) = v.parse::<u8>() {
                    legacy_expo = Some(n.clamp(AxisRates::EXPO_MIN, AxisRates::EXPO_MAX));
                },
                "roll_center" => if let Ok(n) = v.parse::<u16>() { roll_c = Some(n.clamp(AxisRates::CENTER_MIN, AxisRates::CENTER_MAX)); },
                "roll_max" => if let Ok(n) = v.parse::<u16>() { roll_m = Some(n.clamp(AxisRates::MAX_MIN, AxisRates::MAX_MAX)); },
                "roll_expo" => if let Ok(n) = v.parse::<u8>() { roll_e = Some(n.clamp(AxisRates::EXPO_MIN, AxisRates::EXPO_MAX)); },
                "pitch_center" => if let Ok(n) = v.parse::<u16>() { pitch_c = Some(n.clamp(AxisRates::CENTER_MIN, AxisRates::CENTER_MAX)); },
                "pitch_max" => if let Ok(n) = v.parse::<u16>() { pitch_m = Some(n.clamp(AxisRates::MAX_MIN, AxisRates::MAX_MAX)); },
                "pitch_expo" => if let Ok(n) = v.parse::<u8>() { pitch_e = Some(n.clamp(AxisRates::EXPO_MIN, AxisRates::EXPO_MAX)); },
                "yaw_center" => if let Ok(n) = v.parse::<u16>() { yaw_c = Some(n.clamp(AxisRates::CENTER_MIN, AxisRates::CENTER_MAX)); },
                "yaw_max" => if let Ok(n) = v.parse::<u16>() { yaw_m = Some(n.clamp(AxisRates::MAX_MIN, AxisRates::MAX_MAX)); },
                "yaw_expo" => if let Ok(n) = v.parse::<u8>() { yaw_e = Some(n.clamp(AxisRates::EXPO_MIN, AxisRates::EXPO_MAX)); },
                "camera_tilt" => if let Ok(d) = v.parse::<u8>() { cfg.camera_tilt_deg = d.clamp(0, 55); },
                "camera_profile" => cfg.camera_profile = CameraProfile::parse(v),
                "theme" => cfg.theme = match v {
                    "evening" => VisualTheme::Evening,
                    "night" => VisualTheme::Night,
                    "wireframe" => VisualTheme::Wireframe,
                    _ => VisualTheme::Summer,
                },
                "render_style" => cfg.render_style = RenderStyle::parse(v),
                "ui_theme" => cfg.ui_theme = match v {
                    "sticktime" | "classic" => UiTheme::StickTime,
                    "oled_black" | "oled" => UiTheme::OledBlack,
                    _ => UiTheme::Monokai,
                },
                "oled_care" => cfg.oled_care = OledCare::parse(v),
                "detail_high" => cfg.detail_high = v != "0",
                "sky_detail" => cfg.sky_detail = v != "0",
                "analog_filter" => cfg.analog_filter = v != "0",
                "sound_on" => cfg.sound_on = v != "0",
                "osd_enabled" => cfg.osd_enabled = v != "0",
                "osd_crosshair" => cfg.osd_crosshair = v != "0",
                "osd_mode_score" => cfg.osd_mode_score = v != "0",
                "osd_timer" => cfg.osd_timer = v != "0",
                "osd_throttle" => cfg.osd_throttle = v != "0",
                "osd_battery" => cfg.osd_battery = v != "0",
                "osd_temp" => cfg.osd_temp = v != "0",
                "osd_vtx_channel" => cfg.osd_vtx_channel = v != "0",
                "osd_craft_speed" => cfg.osd_craft_speed = v != "0",
                "osd_warnings" => cfg.osd_warnings = v != "0",
                "osd_bot_names" => cfg.osd_bot_names = v != "0",
                "debug_osd" => cfg.debug_osd = v == "1",
                "fov_deg" => if let Ok(f) = v.parse::<u8>() { cfg.fov_deg = FovPreset::nearest(f).deg(); },
                "game_mode" => cfg.game_mode = if v == "race" { GameMode::Race } else { GameMode::Freestyle },
                "race_laps" => if let Ok(n) = v.parse::<u8>() { cfg.race_laps = n.min(20); },
                "bots" => cfg.bot_difficulty = BotDifficulty::parse(v),
                "track" => if let Ok(i) = v.parse::<usize>() { cfg.track_index = i.min(NUM_TRACKS - 1); },
                "stick_mode" => cfg.stick_mode = if v == "mode1" { StickMode::Mode1 } else { StickMode::Mode2 },
                "throttle_mode" => cfg.throttle_mode = if v == "pad" { ThrottleMode::GamepadCenter } else { ThrottleMode::RcFull },
                "invert_pitch" => cfg.invert_pitch = v == "1",
                "invert_throttle" => cfg.invert_throttle = v == "1",
                "invert_yaw" => cfg.invert_yaw = v == "1",
                "invert_roll" => cfg.invert_roll = v == "1",
                "axis_thr" => cfg.axis_thr = v.parse::<u16>().ok(),
                "axis_yaw" => cfg.axis_yaw = v.parse::<u16>().ok(),
                "axis_pit" => cfg.axis_pit = v.parse::<u16>().ok(),
                "axis_rol" => cfg.axis_rol = v.parse::<u16>().ok(),
                "aux_arm" => cfg.aux_arm = AuxBinding::parse(v),
                "aux_mode" => cfg.aux_mode = AuxBinding::parse(v),
                "aux_turtle" => cfg.aux_turtle = AuxBinding::parse(v),
                "aux_respawn" => cfg.aux_respawn = AuxBinding::parse(v),
                "stick_overlay" => cfg.stick_overlay = match v {
                    "off" => StickOverlay::Off,
                    "dot" => StickOverlay::Dot,
                    _ => StickOverlay::Trails,
                },
                "show_sticks" => cfg.stick_overlay = if v == "0" { StickOverlay::Off } else { StickOverlay::Trails },
                "display_output" => cfg.display_output = DisplayOutput::parse(v),
                "hdmi_output_mode" => cfg.hdmi_output_mode = HdmiOutputMode::parse(v),
                "hdmi_resolution" => cfg.hdmi_resolution = HdmiResolution::parse(v),
                "hdmi_lcd_backlight" => cfg.hdmi_lcd_backlight = HdmiLcdBacklight::parse(v),
                "bt_briefing_seen" => cfg.bt_briefing_seen = v == "1",
                "imu_briefing_seen" => cfg.imu_briefing_seen = v == "1",
                "bt_wifi_autopause" => cfg.bt_wifi_autopause = v == "1",
                "auto_dvr" => cfg.auto_dvr = v == "1",
                key => {
                    if let Some(rest) = key.strip_prefix("best_fs") {
                        if let (Ok(i), Ok(s)) = (rest.parse::<usize>(), v.parse::<u32>()) {
                            if i < NUM_TRACKS {
                                cfg.best_freestyle_scores[i] = s;
                            }
                        }
                    } else if let Some(rest) = key.strip_prefix("best_race") {
                        if let (Ok(i), Ok(s)) = (rest.parse::<usize>(), v.parse::<u32>()) {
                            if i < NUM_TRACKS {
                                cfg.best_race_scores[i] = s;
                            }
                        }
                    } else if let Some(rest) = key.strip_prefix("best") {
                        if let (Ok(i), Ok(ms)) = (rest.parse::<usize>(), v.parse::<u32>()) {
                            if i < NUM_TRACKS {
                                cfg.best_laps_ms[i] = ms;
                            }
                        }
                    }
                }
            }
        }

        // Resolve per-axis rates: start from preset defaults, apply legacy shared keys if present,
        // then apply independent roll/pitch/yaw keys.
        let (dr, dp, dy) = cfg.rates.axis_defaults();
        cfg.roll_rates = dr;
        cfg.pitch_rates = dp;
        cfg.yaw_rates = dy;
        let has_per_axis = roll_c.is_some()
            || roll_m.is_some()
            || roll_e.is_some()
            || pitch_c.is_some()
            || pitch_m.is_some()
            || pitch_e.is_some()
            || yaw_c.is_some()
            || yaw_m.is_some()
            || yaw_e.is_some();
        if !has_per_axis && (legacy_center.is_some() || legacy_max.is_some() || legacy_expo.is_some()) {
            let c = legacy_center.unwrap_or(dr.center);
            let m = legacy_max.unwrap_or(dr.max).max(c);
            let e = legacy_expo.unwrap_or(dr.expo);
            cfg.roll_rates = AxisRates::new(c, m, e);
            cfg.pitch_rates = AxisRates::new(c, m, e);
            // Preserve prior ~0.85x/0.82x yaw feel rounded to clean 10s when migrating legacy single-rate configs
            let yc = (((c as f32 * 0.85) / 10.0).round() as u16 * 10)
                .clamp(AxisRates::CENTER_MIN, AxisRates::CENTER_MAX);
            let ym = (((m as f32 * 0.82) / 10.0).round() as u16 * 10)
                .clamp(AxisRates::MAX_MIN, AxisRates::MAX_MAX)
                .max(yc);
            cfg.yaw_rates = AxisRates::new(yc, ym, e);
        } else {
            if let Some(v) = roll_c { cfg.roll_rates.center = v; }
            if let Some(v) = roll_m { cfg.roll_rates.max = v.max(cfg.roll_rates.center); }
            if let Some(v) = roll_e { cfg.roll_rates.expo = v; }
            if let Some(v) = pitch_c { cfg.pitch_rates.center = v; }
            if let Some(v) = pitch_m { cfg.pitch_rates.max = v.max(cfg.pitch_rates.center); }
            if let Some(v) = pitch_e { cfg.pitch_rates.expo = v; }
            if let Some(v) = yaw_c { cfg.yaw_rates.center = v; }
            if let Some(v) = yaw_m { cfg.yaw_rates.max = v.max(cfg.yaw_rates.center); }
            if let Some(v) = yaw_e { cfg.yaw_rates.expo = v; }
        }
        cfg.refresh_rates_preset_tag();

        // Enforce quad battery compatibility (e.g. <= 340mAh on 65mm whoops) before loading baseline specs.
        if !cfg.battery_pack.is_compatible(cfg.quad) {
            cfg.battery_pack = BatteryPack::Stock;
        }

        // Initialize baseline real-unit specs from the loaded quad & battery pack, then apply saved custom values.
        // Migrate untouched v1 stock tinywhoop values to the v2 crisp ducted tinywhoop baseline automatically.
        let saved_expo = cfg.thr_expo;
        cfg.reset_drone_tuning();
        cfg.thr_expo = saved_expo;
        if let Some(vtx) = custom_vtx {
            cfg.vtx_power = vtx;
        }
        if let Some(ant) = custom_antenna {
            cfg.set_antenna(ant);
        }
        let is_legacy_stock_whoop = tuning_ver < 2
            && match cfg.quad {
                QuadClass::Air75II => {
                    custom_thrust == Some(125) && custom_drag == Some(29) && custom_grip == Some(34)
                }
                QuadClass::Meteor75ProII => {
                    custom_thrust == Some(155) && custom_drag == Some(26) && custom_grip == Some(38)
                }
                QuadClass::Whoop65 => {
                    custom_thrust == Some(90) && custom_drag == Some(38) && custom_grip == Some(42)
                }
                _ => false,
            };
        if !is_legacy_stock_whoop {
            if let Some(w) = custom_weight { cfg.weight_g = w; }
            if let Some(t) = custom_thrust { cfg.thrust_g = t; }
            if let Some(d) = custom_drag { cfg.air_drag = d; }
            if let Some(g) = custom_grip { cfg.rotor_grip = g; }
            if let Some(l) = custom_lag { cfg.motor_lag_ms = l; }
            if let Some(m) = custom_mid { cfg.thr_mid = m; }
        }
        cfg
    }

    pub fn serialize_to_string(&self) -> String {
        let quad = match self.quad {
            QuadClass::Air75II => "air75ii",
            QuadClass::Meteor75ProII => "meteor75proii",
            QuadClass::Mobula7FreestyleHD => "mobula7hd",
            QuadClass::Mobula6FreestyleHD => "mobula6hd",
            QuadClass::Whoop65 => "whoop65",
            QuadClass::Toothpick3 => "toothpick3",
            QuadClass::Freestyle5 => "freestyle5",
            QuadClass::Racer5 => "racer5",
        };
        let batt = match self.battery_pack {
            BatteryPack::WeBleed300 => "webleed300",
            BatteryPack::Tattu300 => "tattu300",
            BatteryPack::Gnb340 => "gnb340",
            BatteryPack::WeBleed450 => "webleed450",
            BatteryPack::Tattu450 => "tattu450",
            BatteryPack::LavaII480 => "lava480",
            BatteryPack::Gnb530 => "gnb530",
            BatteryPack::LavaII580 => "lava580",
            BatteryPack::LavaII680 => "lava680",
            BatteryPack::Stock => "stock",
            BatteryPack::Off => "off",
        };
        let pw = match self.prop_wash {
            PropWashLevel::Off => "off",
            PropWashLevel::Stock => "stock",
            PropWashLevel::Max => "max",
        };
        let vtx = self.vtx_power.serialize();
        let vtx_ant = self.vtx_antenna.serialize();
        let vtx_ch = self.vtx_channel.serialize();
        let fm = match self.flight_mode {
            FlightMode::Acro => "acro",
            FlightMode::Horizon => "horizon",
            FlightMode::Angle => "angle",
        };
        let rates = match self.rates {
            RatesPreset::Soft => "soft",
            RatesPreset::Normal => "normal",
            RatesPreset::Fast => "fast",
            RatesPreset::Custom => "custom",
        };
        let cam_prof = self.camera_profile.serialize();
        let theme = match self.theme {
            VisualTheme::Summer => "summer",
            VisualTheme::Evening => "evening",
            VisualTheme::Night => "night",
            VisualTheme::Wireframe => "wireframe",
        };
        let render_style = self.render_style.serialize();
        let ui = match self.ui_theme {
            UiTheme::Monokai => "monokai",
            UiTheme::StickTime => "sticktime",
            UiTheme::OledBlack => "oled_black",
        };
        let oled_care = self.oled_care.serialize();
        let so = match self.stick_overlay {
            StickOverlay::Off => "off",
            StickOverlay::Dot => "dot",
            StickOverlay::Trails => "trails",
        };
        let disp = self.display_output.serialize();
        let hdmi_out = self.hdmi_output_mode.serialize();
        let hdmi_res = self.hdmi_resolution.serialize();
        let hdmi_bl = self.hdmi_lcd_backlight.serialize();
        let gm = match self.game_mode {
            GameMode::Race => "race",
            GameMode::Freestyle => "freestyle",
        };
        let bots = self.bot_difficulty.serialize();
        let sm = match self.stick_mode {
            StickMode::Mode2 => "mode2",
            StickMode::Mode1 => "mode1",
        };
        let tm = match self.throttle_mode {
            ThrottleMode::RcFull => "rc",
            ThrottleMode::GamepadCenter => "pad",
        };
        let fmt_opt = |o: Option<u16>| o.map(|x| x.to_string()).unwrap_or_else(|| "auto".to_string());
        let mut out = format!(
            "tuning_ver=2\nquad={quad}\nbattery_pack={batt}\nprop_wash={pw}\nvtx_power={vtx}\nvtx_antenna={vtx_ant}\nvtx_channel={vtx_ch}\nvtx_channel_sim={}\nweight_g={}\nthrust_g={}\nair_drag={}\nrotor_grip={}\nmotor_lag_ms={}\nthr_mid={}\nthr_expo={}\nflight_mode={fm}\nrates={rates}\nrate_center={}\nrate_max={}\nrate_expo={}\nroll_center={}\nroll_max={}\nroll_expo={}\npitch_center={}\npitch_max={}\npitch_expo={}\nyaw_center={}\nyaw_max={}\nyaw_expo={}\ncamera_tilt={}\ncamera_profile={cam_prof}\ntheme={theme}\nrender_style={render_style}\nui_theme={ui}\noled_care={oled_care}\ndetail_high={}\nsky_detail={}\nanalog_filter={}\nsound_on={}\nosd_enabled={}\nosd_crosshair={}\nosd_mode_score={}\nosd_timer={}\nosd_throttle={}\nosd_battery={}\nosd_temp={}\nosd_vtx_channel={}\nosd_craft_speed={}\nosd_warnings={}\nosd_bot_names={}\ndebug_osd={}\nfov_deg={}\ngame_mode={gm}\nrace_laps={}\nbots={bots}\ntrack={}\nstick_mode={sm}\nthrottle_mode={tm}\ninvert_pitch={}\ninvert_throttle={}\ninvert_yaw={}\ninvert_roll={}\naxis_thr={}\naxis_yaw={}\naxis_pit={}\naxis_rol={}\naux_arm={}\naux_mode={}\naux_turtle={}\naux_respawn={}\nstick_overlay={so}\ndisplay_output={disp}\nhdmi_output_mode={hdmi_out}\nhdmi_resolution={hdmi_res}\nhdmi_lcd_backlight={hdmi_bl}\nbt_briefing_seen={}\nimu_briefing_seen={}\nbt_wifi_autopause={}\nauto_dvr={}\n",
            self.vtx_channel_sim as u8,
            self.weight_g,
            self.thrust_g,
            self.air_drag,
            self.rotor_grip,
            self.motor_lag_ms,
            self.thr_mid,
            self.thr_expo,
            self.roll_rates.center,
            self.roll_rates.max,
            self.roll_rates.expo,
            self.roll_rates.center,
            self.roll_rates.max,
            self.roll_rates.expo,
            self.pitch_rates.center,
            self.pitch_rates.max,
            self.pitch_rates.expo,
            self.yaw_rates.center,
            self.yaw_rates.max,
            self.yaw_rates.expo,
            self.camera_tilt_deg,
            self.detail_high as u8,
            self.sky_detail as u8,
            self.analog_filter as u8,
            self.sound_on as u8,
            self.osd_enabled as u8,
            self.osd_crosshair as u8,
            self.osd_mode_score as u8,
            self.osd_timer as u8,
            self.osd_throttle as u8,
            self.osd_battery as u8,
            self.osd_temp as u8,
            self.osd_vtx_channel as u8,
            self.osd_craft_speed as u8,
            self.osd_warnings as u8,
            self.osd_bot_names as u8,
            self.debug_osd as u8,
            self.fov_deg,
            self.race_laps,
            self.track_index,
            self.invert_pitch as u8,
            self.invert_throttle as u8,
            self.invert_yaw as u8,
            self.invert_roll as u8,
            fmt_opt(self.axis_thr),
            fmt_opt(self.axis_yaw),
            fmt_opt(self.axis_pit),
            fmt_opt(self.axis_rol),
            self.aux_arm.serialize(),
            self.aux_mode.serialize(),
            self.aux_turtle.serialize(),
            self.aux_respawn.serialize(),
            self.bt_briefing_seen as u8,
            self.imu_briefing_seen as u8,
            self.bt_wifi_autopause as u8,
            self.auto_dvr as u8,
        );
        use std::fmt::Write as _;
        for (i, &ms) in self.best_laps_ms.iter().enumerate() {
            let _ = writeln!(out, "best{i}={ms}");
        }
        for (i, &score) in self.best_freestyle_scores.iter().enumerate() {
            let _ = writeln!(out, "best_fs{i}={score}");
        }
        for (i, &score) in self.best_race_scores.iter().enumerate() {
            let _ = writeln!(out, "best_race{i}={score}");
        }
        out
    }

    pub fn save_to_path(&self, path: &std::path::Path) {
        if let Some(parent) = path.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let _ = fs::write(path, self.serialize_to_string());
    }

    pub fn save(&self) {
        #[cfg(not(test))]
        self.save_to_path(&Self::config_path());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_render_style_cycle_and_roundtrip() {
        let mut s = RenderStyle::Classic;
        assert!(!s.is_cel());
        assert!(!s.has_hatching());
        assert_eq!(RenderStyle::parse(s.serialize()), RenderStyle::Classic);
        s = s.next();
        assert_eq!(s, RenderStyle::CelShaded);
        assert!(s.is_cel());
        assert!(!s.has_hatching());
        assert_eq!(RenderStyle::parse(s.serialize()), RenderStyle::CelShaded);
        s = s.next();
        assert_eq!(s, RenderStyle::ComicInk);
        assert!(s.is_cel());
        assert!(s.has_hatching());
        assert_eq!(RenderStyle::parse(s.serialize()), RenderStyle::ComicInk);
        assert_eq!(s.next(), RenderStyle::Classic);
        assert_eq!(s.prev(), RenderStyle::CelShaded);
    }

    #[test]
    fn test_display_output_cycle_and_roundtrip() {
        let mut d = DisplayOutput::Auto;
        assert_eq!(d.name(), "Auto (Mirror)");
        assert_eq!(DisplayOutput::parse(d.serialize()), DisplayOutput::Auto);
        d = d.next();
        assert_eq!(d, DisplayOutput::HdmiOnly);
        assert_eq!(d.name(), "HDMI Only");
        assert_eq!(DisplayOutput::parse(d.serialize()), DisplayOutput::HdmiOnly);
        d = d.next();
        assert_eq!(d, DisplayOutput::LcdOnly);
        assert_eq!(d.name(), "LCD Only");
        assert_eq!(DisplayOutput::parse(d.serialize()), DisplayOutput::LcdOnly);
        assert_eq!(d.next(), DisplayOutput::Auto);
        assert_eq!(d.prev(), DisplayOutput::HdmiOnly);
    }

    #[test]
    fn test_bt_wifi_autopause_default_and_roundtrip() {
        let mut cfg = Config::default();
        assert!(cfg.bt_wifi_autopause, "BT Auto-WiFi should default ON");
        assert!(cfg.auto_dvr, "Auto DVR should default ON");
        let parsed_default = Config::parse_from_str(&cfg.serialize_to_string());
        assert!(parsed_default.bt_wifi_autopause);
        assert!(parsed_default.auto_dvr);
        cfg.bt_wifi_autopause = false;
        cfg.auto_dvr = false;
        let text = cfg.serialize_to_string();
        assert!(text.contains("bt_wifi_autopause=0"));
        assert!(text.contains("auto_dvr=0"));
        let parsed = Config::parse_from_str(&text);
        assert!(!parsed.bt_wifi_autopause);
        assert!(!parsed.auto_dvr);
        // Older config files without the keys keep the defaults (ON)
        let legacy = Config::parse_from_str("quad=air75ii\n");
        assert!(legacy.bt_wifi_autopause);
        assert!(legacy.auto_dvr);
    }

    #[test]
    fn test_hdmi_resolution_and_backlight_roundtrip() {
        let mut r = HdmiResolution::Hd640;
        assert_eq!(r.dimensions(), (640, 360));
        assert_eq!(HdmiResolution::parse(r.serialize()), HdmiResolution::Hd640);
        r = r.next();
        assert_eq!(r, HdmiResolution::Qhd960);
        assert_eq!(r.dimensions(), (960, 540));
        assert_eq!(HdmiResolution::parse(r.serialize()), HdmiResolution::Qhd960);
        r = r.next();
        assert_eq!(r, HdmiResolution::Native320);
        assert_eq!(r.dimensions(), (320, 170));
        assert_eq!(HdmiResolution::parse(r.serialize()), HdmiResolution::Native320);
        assert_eq!(r.next(), HdmiResolution::Hd640);
        assert_eq!(r.prev(), HdmiResolution::Qhd960);

        let mut b = HdmiLcdBacklight::Dim;
        assert_eq!(HdmiLcdBacklight::parse(b.serialize()), HdmiLcdBacklight::Dim);
        b = b.next();
        assert_eq!(b, HdmiLcdBacklight::Off);
        assert_eq!(HdmiLcdBacklight::parse(b.serialize()), HdmiLcdBacklight::Off);
        b = b.next();
        assert_eq!(b, HdmiLcdBacklight::KeepOn);
        assert_eq!(HdmiLcdBacklight::parse(b.serialize()), HdmiLcdBacklight::KeepOn);
        assert_eq!(b.next(), HdmiLcdBacklight::Dim);
        assert_eq!(b.prev(), HdmiLcdBacklight::Off);
    }

    #[test]
    fn test_independent_axis_rates_step_10_manual_entry_and_persistence() {
        let mut cfg = Config::default();
        assert_eq!(cfg.roll_rates, AxisRates::new(100, 480, 20));
        assert_eq!(cfg.pitch_rates, AxisRates::new(100, 480, 20));
        assert_eq!(cfg.yaw_rates, AxisRates::new(90, 400, 20));

        // Step Roll independently by +10 across all three fields
        cfg.step_rate_10(RateAxisTab::Roll, RateField::Center, true);
        cfg.step_rate_10(RateAxisTab::Roll, RateField::Max, true);
        cfg.step_rate_10(RateAxisTab::Roll, RateField::Expo, true);
        assert_eq!(cfg.roll_rates, AxisRates::new(110, 490, 30));
        assert_eq!(cfg.pitch_rates, AxisRates::new(100, 480, 20));
        assert_eq!(cfg.yaw_rates, AxisRates::new(90, 400, 20));
        assert_eq!(cfg.rates, RatesPreset::Custom);
        assert!(cfg.rate_field_mixed_on_all(RateAxisTab::All, RateField::Max));

        // Manual entry on Pitch (integer) and Yaw (decimal expo)
        assert!(cfg.set_rate_manual(RateAxisTab::Pitch, RateField::Center, "135"));
        assert!(cfg.set_rate_manual(RateAxisTab::Pitch, RateField::Max, "725"));
        assert!(cfg.set_rate_manual(RateAxisTab::Pitch, RateField::Expo, "35"));
        assert!(cfg.set_rate_manual(RateAxisTab::Yaw, RateField::Max, "540"));
        assert!(cfg.set_rate_manual(RateAxisTab::Yaw, RateField::Expo, "0.25"));
        assert_eq!(cfg.pitch_rates, AxisRates::new(135, 725, 35));
        assert_eq!(cfg.yaw_rates, AxisRates::new(90, 540, 25));

        // Roundtrip serialize -> parse preserves independent per-axis rates
        let serialized = cfg.serialize_to_string();
        let reloaded = Config::parse_from_str(&serialized);
        assert_eq!(reloaded.roll_rates, cfg.roll_rates);
        assert_eq!(reloaded.pitch_rates, cfg.pitch_rates);
        assert_eq!(reloaded.yaw_rates, cfg.yaw_rates);

        // Legacy v1 stock Air75II config auto-migrates to v2 crisp tinywhoop baseline
        let legacy = "quad=air75ii\nbattery_pack=lava680\nweight_g=37\nthrust_g=125\nair_drag=29\nrotor_grip=34\nrate_center=160\nrate_max=640\nrate_expo=45\n";
        let migrated = Config::parse_from_str(legacy);
        assert_eq!(migrated.thrust_g, 155);
        assert_eq!(migrated.air_drag, 46);
        assert_eq!(migrated.rotor_grip, 58);
        assert_eq!(migrated.roll_rates, AxisRates::new(160, 640, 45));
        assert_eq!(migrated.pitch_rates, AxisRates::new(160, 640, 45));
        assert_eq!(migrated.yaw_rates.max, 520);
    }

    #[test]
    fn test_fov_presets_cycle_nearest_and_roundtrip() {
        let mut cur = FovPreset::Classic90;
        let mut seen = Vec::new();
        for _ in 0..FovPreset::ALL.len() {
            seen.push(cur.deg());
            cur = cur.next();
        }
        assert_eq!(seen, vec![90, 110, 120, 130, 141, 155, 160, 173]);
        assert_eq!(cur, FovPreset::Classic90);
        assert_eq!(cur.prev(), FovPreset::Air16x9_173);

        // Legacy values snap cleanly to nearest preset
        assert_eq!(FovPreset::nearest(75), FovPreset::Classic90);
        assert_eq!(FovPreset::nearest(90), FovPreset::Classic90);
        assert_eq!(FovPreset::nearest(105), FovPreset::Sim110);
        assert_eq!(FovPreset::nearest(141), FovPreset::Air4x3_141);
        assert_eq!(FovPreset::nearest(160), FovPreset::C03_160);
        assert_eq!(FovPreset::nearest(173), FovPreset::Air16x9_173);

        // Effective rectilinear H-FOV is strictly monotonic and keeps 90° exact
        assert!((FovPreset::effective_hfov_deg(90) - 90.0).abs() < 1e-4);
        let mut prev_eff = 0.0_f32;
        for &p in &FovPreset::ALL {
            let eff = FovPreset::effective_hfov_deg(p.deg());
            assert!(eff > prev_eff, "effective H-FOV must increase with preset");
            assert!(eff <= 135.0, "effective H-FOV must stay distortion-safe");
            prev_eff = eff;

            let mut cfg = Config::default();
            cfg.fov_deg = p.deg();
            let parsed = Config::parse_from_str(&cfg.serialize_to_string());
            assert_eq!(parsed.fov_deg, p.deg());
        }
    }

    #[test]
    fn test_osd_elements_default_and_roundtrip() {
        let def = Config::default();
        assert!(def.osd_enabled);
        assert!(def.osd_crosshair);
        assert!(def.osd_mode_score);
        assert!(def.osd_timer);
        assert!(def.osd_throttle);
        assert!(def.osd_battery);
        assert!(def.osd_craft_speed);
        assert!(def.osd_warnings);

        let mut cfg = Config::default();
        cfg.osd_enabled = false;
        cfg.osd_crosshair = false;
        cfg.osd_mode_score = false;
        cfg.osd_timer = false;
        cfg.osd_throttle = false;
        cfg.osd_battery = false;
        cfg.osd_craft_speed = false;
        cfg.osd_warnings = false;
        let parsed = Config::parse_from_str(&cfg.serialize_to_string());
        assert!(!parsed.osd_enabled);
        assert!(!parsed.osd_crosshair);
        assert!(!parsed.osd_mode_score);
        assert!(!parsed.osd_timer);
        assert!(!parsed.osd_throttle);
        assert!(!parsed.osd_battery);
        assert!(!parsed.osd_craft_speed);
        assert!(!parsed.osd_warnings);
    }

    #[test]
    fn test_race_laps_default_3_and_bot_difficulty_roundtrip() {
        let def = Config::default();
        assert_eq!(def.race_laps, 3, "Timed laps must default to 3");
        assert_eq!(def.bot_difficulty, BotDifficulty::Off);
        assert_eq!(next_race_laps(3), 5);
        assert_eq!(prev_race_laps(3), 2);
        assert_eq!(race_laps_label(3), "3 Laps");
        assert_eq!(race_laps_label(0), "Endless");

        for diff in [BotDifficulty::Off, BotDifficulty::Easy, BotDifficulty::Hard] {
            let mut cfg = Config::default();
            cfg.race_laps = 5;
            cfg.bot_difficulty = diff;
            let parsed = Config::parse_from_str(&cfg.serialize_to_string());
            assert_eq!(parsed.race_laps, 5);
            assert_eq!(parsed.bot_difficulty, diff);
        }
    }

    #[test]
    fn test_new_tracks_and_best_laps_roundtrip() {
        for ti in [4usize, 5usize] {
            let mut cfg = Config::default();
            cfg.track_index = ti;
            cfg.best_laps_ms[4] = 16_420;
            cfg.best_laps_ms[5] = 22_890;
            let parsed = Config::parse_from_str(&cfg.serialize_to_string());
            assert_eq!(parsed.track_index, ti);
            assert_eq!(parsed.best_laps_ms[4], 16_420);
            assert_eq!(parsed.best_laps_ms[5], 22_890);
        }
    }

    #[test]
    fn test_top_scores_per_map_and_mode_roundtrip() {
        let mut cfg = Config::default();
        assert_eq!(cfg.top_score(0, GameMode::Freestyle), 0);
        assert_eq!(cfg.top_score(2, GameMode::Race), 0);

        assert!(cfg.record_score(0, GameMode::Freestyle, 650));
        assert!(!cfg.record_score(0, GameMode::Freestyle, 400));
        assert!(cfg.record_score(2, GameMode::Race, 1200));
        assert!(cfg.record_score(5, GameMode::Freestyle, 950));

        let parsed = Config::parse_from_str(&cfg.serialize_to_string());
        assert_eq!(parsed.top_score(0, GameMode::Freestyle), 650);
        assert_eq!(parsed.top_score(0, GameMode::Race), 0);
        assert_eq!(parsed.top_score(2, GameMode::Race), 1200);
        assert_eq!(parsed.top_score(5, GameMode::Freestyle), 950);
    }

    #[test]
    fn test_mobula7_freestyle_hd_and_lava480_roundtrip() {
        // Cycle through all 8 quads cleanly
        let mut q = QuadClass::Air75II;
        let expected_q = [
            QuadClass::Air75II,
            QuadClass::Meteor75ProII,
            QuadClass::Mobula7FreestyleHD,
            QuadClass::Mobula6FreestyleHD,
            QuadClass::Whoop65,
            QuadClass::Toothpick3,
            QuadClass::Freestyle5,
            QuadClass::Racer5,
        ];
        for &exp in &expected_q {
            assert_eq!(q, exp);
            assert_eq!(q.next().prev(), q);
            q = q.next();
        }
        assert_eq!(q, QuadClass::Air75II);

        // Only Mobula7 & Mobula6 Freestyle HD toggle HDZero mode
        assert!(QuadClass::Mobula7FreestyleHD.is_hdzero());
        assert!(QuadClass::Mobula7FreestyleHD.is_ducted());
        assert!(QuadClass::Mobula6FreestyleHD.is_hdzero());
        assert!(QuadClass::Mobula6FreestyleHD.is_ducted());
        for &other in &expected_q {
            if !matches!(other, QuadClass::Mobula7FreestyleHD | QuadClass::Mobula6FreestyleHD) {
                assert!(!other.is_hdzero());
            }
        }

        // Cycle through all 11 battery packs including weBLEED, Tattu, GNB, and Lava II
        let mut b = BatteryPack::ALL[0];
        for &exp in &BatteryPack::ALL {
            assert_eq!(b, exp);
            assert_eq!(b.next().prev(), b);
            b = b.next();
        }
        assert_eq!(b, BatteryPack::ALL[0]);

        // Verify Mobula7 Freestyle HD + Lava II 480mAh AUW & persistence
        let mut cfg = Config::default();
        cfg.set_quad(QuadClass::Mobula7FreestyleHD);
        cfg.set_battery_pack(BatteryPack::LavaII480);
        assert_eq!(cfg.quad, QuadClass::Mobula7FreestyleHD);
        assert_eq!(cfg.battery_pack, BatteryPack::LavaII480);
        assert_eq!(cfg.weight_g, 37, "24.5g dry + 12.6g Lava II 480mAh = 37g AUW");
        assert_eq!(cfg.thrust_g, 175);

        let text = cfg.serialize_to_string();
        assert!(text.contains("quad=mobula7hd"));
        assert!(text.contains("battery_pack=lava480"));
        let parsed = Config::parse_from_str(&text);
        assert_eq!(parsed.quad, QuadClass::Mobula7FreestyleHD);
        assert_eq!(parsed.battery_pack, BatteryPack::LavaII480);
        assert_eq!(parsed.weight_g, 37);

        // Switching to 65mm Mobula6 Freestyle HD resets Lava II 480mAh to Stock and sets 28g AUW
        cfg.set_quad(QuadClass::Mobula6FreestyleHD);
        assert_eq!(cfg.quad, QuadClass::Mobula6FreestyleHD);
        assert_eq!(cfg.battery_pack, BatteryPack::Stock);
        assert_eq!(cfg.weight_g, 28, "19.6g dry + 8.2g 300mAh = 28g AUW");
        assert_eq!(cfg.thrust_g, 132);
        let m6_text = cfg.serialize_to_string();
        assert!(m6_text.contains("quad=mobula6hd"));
        let m6_parsed = Config::parse_from_str(&m6_text);
        assert_eq!(m6_parsed.quad, QuadClass::Mobula6FreestyleHD);
        assert_eq!(m6_parsed.weight_g, 28);
        assert_eq!(m6_parsed.thrust_g, 132);

        // Switching to a non-75mm quad resets Lava II 480mAh to Stock
        cfg.set_quad(QuadClass::Freestyle5);
        assert_eq!(cfg.battery_pack, BatteryPack::Stock);
    }

    #[test]
    fn test_vtx_camera_hdmi1080p_and_osd_toggles_roundtrip() {
        let mut cfg = Config::default();
        assert_eq!(cfg.hdmi_output_mode, HdmiOutputMode::Fhd1080p, "HDMI output must default to 1080p");
        assert_eq!(cfg.vtx_power, VtxPower::Mw200);
        assert_eq!(cfg.camera_profile, CameraProfile::Auto);
        assert!(cfg.osd_temp);
        assert!(cfg.osd_bot_names);

        // Cycle VtxPower & verify monotonic RF range / occlusion / thermal scaling
        let mut prev_range = 0.0f32;
        let mut prev_heat = 0.0f32;
        for &p in &VtxPower::ALL {
            assert_eq!(p.osd_tag().len(), 5);
            assert_eq!(VtxPower::parse(p.serialize()), p);
            assert_eq!(p.next().prev(), p);
            assert!(p.rf_range_scale() > prev_range);
            assert!(p.idle_heat_c() > prev_heat);
            prev_range = p.rf_range_scale();
            prev_heat = p.idle_heat_c();
        }

        // Cycle CameraProfile & verify Auto resolution per quad
        for &cp in &CameraProfile::ALL {
            assert_eq!(CameraProfile::parse(cp.serialize()), cp);
            assert_eq!(cp.next().prev(), cp);
        }
        assert_eq!(CameraProfile::Auto.resolve(QuadClass::Mobula7FreestyleHD), CameraProfile::HdZero);
        assert_eq!(CameraProfile::Auto.resolve(QuadClass::Mobula6FreestyleHD), CameraProfile::HdZero);
        assert_eq!(CameraProfile::Auto.resolve(QuadClass::Whoop65), CameraProfile::Pinchy);
        assert_eq!(CameraProfile::Auto.resolve(QuadClass::Meteor75ProII), CameraProfile::C03);
        assert_eq!(CameraProfile::Auto.resolve(QuadClass::Air75II), CameraProfile::AirCam);

        // Toggle HdmiOutputMode & new OSD fields and persist via save_to_path / load_from_path
        cfg.hdmi_output_mode = cfg.hdmi_output_mode.toggle();
        assert_eq!(cfg.hdmi_output_mode, HdmiOutputMode::Hd720p);
        cfg.vtx_power = VtxPower::Mw400;
        cfg.camera_profile = CameraProfile::Pinchy;
        cfg.osd_temp = false;
        cfg.osd_bot_names = false;

        let tmp = std::env::temp_dir().join(format!("stickzero_cfg_test_{}.txt", std::process::id()));
        cfg.save_to_path(&tmp);
        let loaded = Config::load_from_path(&tmp);
        let _ = fs::remove_file(&tmp);

        assert_eq!(loaded.hdmi_output_mode, HdmiOutputMode::Hd720p);
        assert_eq!(loaded.vtx_power, VtxPower::Mw400);
        assert_eq!(loaded.camera_profile, CameraProfile::Pinchy);
        assert!(!loaded.osd_temp);
        assert!(!loaded.osd_bot_names);
    }

    #[test]
    fn test_oled_theme_and_care_roundtrip() {
        let mut cfg = Config::default();
        assert_eq!(cfg.oled_care, OledCare::Off);
        assert_eq!(UiTheme::Monokai.next(), UiTheme::StickTime);
        assert_eq!(UiTheme::StickTime.next(), UiTheme::OledBlack);
        assert_eq!(UiTheme::OledBlack.next(), UiTheme::Monokai);
        assert_eq!(UiTheme::Monokai.prev(), UiTheme::OledBlack);

        for mode in [OledCare::Off, OledCare::Shift, OledCare::Full] {
            assert_eq!(OledCare::parse(mode.serialize()), mode);
            assert_eq!(mode.next().prev(), mode);
        }
        assert!(!OledCare::Off.pixel_shift());
        assert!(OledCare::Shift.pixel_shift());
        assert!(!OledCare::Shift.dim_osd());
        assert!(OledCare::Full.pixel_shift());
        assert!(OledCare::Full.dim_osd());
        assert!(OledCare::Full.black_menu_bg());

        cfg.ui_theme = UiTheme::OledBlack;
        cfg.oled_care = OledCare::Full;
        let text = cfg.serialize_to_string();
        assert!(text.contains("ui_theme=oled_black"));
        assert!(text.contains("oled_care=full"));
        let reloaded = Config::parse_from_str(&text);
        assert_eq!(reloaded.ui_theme, UiTheme::OledBlack);
        assert_eq!(reloaded.oled_care, OledCare::Full);
    }

    #[test]
    fn test_vtx_antenna_channel_sim_osd_and_respawn_roundtrip() {
        let mut cfg = Config::default();
        assert_eq!(cfg.vtx_antenna, VtxAntenna::LinearDipole);
        assert_eq!(cfg.vtx_channel, VtxChannel::R1);
        assert!(!cfg.vtx_channel_sim, "VTX realistic channel interference must default OFF");
        assert!(cfg.osd_vtx_channel, "OSD VTX channel badge should default ON");
        assert_eq!(cfg.aux_respawn, AuxBinding::None);

        let stock_w = cfg.weight_g;
        let mut prev_g = 0u16;
        let mut prev_rng = 0.0f32;
        let mut prev_occ = 2.0f32;
        let mut prev_mp = 2.0f32;
        for (idx, &ant) in VtxAntenna::ALL.iter().enumerate() {
            assert_eq!(VtxAntenna::parse(ant.serialize()), ant);
            assert_eq!(ant.next().prev(), ant);
            if idx == 0 {
                assert!(!ant.is_cp());
                assert_eq!(ant.weight_delta_g(), 0);
            } else {
                assert!(ant.is_cp());
                assert!(ant.weight_delta_g() > prev_g);
            }
            assert!(ant.rf_range_scale() > prev_rng);
            assert!(ant.rf_occlusion_scale() < prev_occ);
            assert!(ant.multipath_scale() < prev_mp);

            cfg.set_antenna(ant);
            assert_eq!(
                cfg.weight_g,
                stock_w + ant.weight_delta_g(),
                "set_antenna({ant:?}) must adjust AUW by +{}g",
                ant.weight_delta_g()
            );
            prev_g = ant.weight_delta_g();
            prev_rng = ant.rf_range_scale();
            prev_occ = ant.rf_occlusion_scale();
            prev_mp = ant.multipath_scale();
        }

        // Swapping battery (default LavaII580 -> heavier LavaII680) preserves equipped antenna weight delta
        cfg.set_antenna(VtxAntenna::FoxeerLollipop);
        let with_lollipop = cfg.weight_g;
        cfg.set_battery_pack(BatteryPack::LavaII680);
        assert!(cfg.weight_g > with_lollipop);
        let after_batt = cfg.weight_g;
        cfg.set_antenna(VtxAntenna::LinearDipole);
        assert_eq!(cfg.weight_g, after_batt - VtxAntenna::FoxeerLollipop.weight_delta_g());

        // Resetting drone tuning restores LinearDipole + stock AUW
        cfg.set_antenna(VtxAntenna::TbsTriumphPro);
        cfg.reset_drone_tuning();
        assert_eq!(cfg.vtx_antenna, VtxAntenna::LinearDipole);

        // Raceband R1..R8 roundtrip & physical frequency/Wi-Fi profile sanity
        for (i, &ch) in VtxChannel::ALL.iter().enumerate() {
            assert_eq!(ch.index(), i);
            assert_eq!(VtxChannel::parse(ch.serialize()), ch);
            assert_eq!(ch.next().prev(), ch);
            assert!(ch.freq_mhz() >= 5658 && ch.freq_mhz() <= 5917);
        }
        assert!(VtxChannel::R4.wifi_susceptibility() > VtxChannel::R1.wifi_susceptibility());
        assert!(VtxChannel::R4.wifi_susceptibility() > VtxChannel::R8.wifi_susceptibility());
        assert!(VtxChannel::R1.rf_occlusion_scale() < VtxChannel::R8.rf_occlusion_scale());

        // Full config serialize/parse roundtrip
        cfg.vtx_antenna = VtxAntenna::TrueRcSingularity;
        cfg.vtx_channel = VtxChannel::R7;
        cfg.vtx_channel_sim = true;
        cfg.osd_vtx_channel = false;
        cfg.aux_respawn = AuxBinding::Axis { code: 6, invert: false };

        let text = cfg.serialize_to_string();
        assert!(text.contains("vtx_antenna=singularity"));
        assert!(text.contains("vtx_channel=r7"));
        assert!(text.contains("vtx_channel_sim=1"));
        assert!(text.contains("osd_vtx_channel=0"));
        assert!(text.contains("aux_respawn=axis:6:0"));

        let parsed = Config::parse_from_str(&text);
        assert_eq!(parsed.vtx_antenna, VtxAntenna::TrueRcSingularity);
        assert_eq!(parsed.vtx_channel, VtxChannel::R7);
        assert!(parsed.vtx_channel_sim);
        assert!(!parsed.osd_vtx_channel);
        assert_eq!(parsed.aux_respawn, AuxBinding::Axis { code: 6, invert: false });
    }

    #[test]
    fn test_battery_pack_cycle_exact_weights_without_rounding_drift() {
        let mut cfg = Config::default();
        cfg.set_quad(QuadClass::Air75II);
        cfg.set_battery_pack(BatteryPack::Stock);
        assert_eq!(cfg.weight_g, 33);
        cfg.set_battery_pack(BatteryPack::LavaII480);
        assert_eq!(cfg.weight_g, 34);
        cfg.set_battery_pack(BatteryPack::LavaII580);
        assert_eq!(cfg.weight_g, 35);
        cfg.set_battery_pack(BatteryPack::LavaII680);
        assert_eq!(cfg.weight_g, 38);

        // Repeated full cycles across all battery options never drift weight_g
        for _ in 0..(BatteryPack::ALL.len() * 2) {
            let next = cfg.battery_pack.next();
            cfg.set_battery_pack(next);
        }
        assert_eq!(cfg.battery_pack, BatteryPack::LavaII680);
        assert_eq!(cfg.weight_g, 38);
    }

    #[test]
    fn test_webleed_tattu_gnb_batteries_and_65mm_340mah_limit() {
        // 1. Serialize/parse roundtrip for all 11 packs on Air75 II
        for &pack in &BatteryPack::ALL {
            let mut cfg = Config::default();
            cfg.set_quad(QuadClass::Air75II);
            cfg.set_battery_pack(pack);
            let parsed = Config::parse_from_str(&cfg.serialize_to_string());
            assert_eq!(parsed.quad, QuadClass::Air75II);
            assert_eq!(parsed.battery_pack, pack, "roundtrip failed for {pack:?}");
        }

        // 2. Verify AUW weights of new packs on Air75 II (21g dry) and Whoop65 (18g dry)
        let mut cfg = Config::default();
        cfg.set_quad(QuadClass::Air75II);
        for (pack, exp_g) in [
            (BatteryPack::WeBleed300, 29),
            (BatteryPack::Tattu300, 29),
            (BatteryPack::Gnb340, 30),
            (BatteryPack::WeBleed450, 33),
            (BatteryPack::Tattu450, 33),
            (BatteryPack::Gnb530, 35),
        ] {
            cfg.set_battery_pack(pack);
            assert_eq!(cfg.weight_g, exp_g, "Air75 II + {pack:?} weight_g");
        }
        cfg.set_quad(QuadClass::Whoop65);
        for (pack, exp_g) in [
            (BatteryPack::WeBleed300, 26),
            (BatteryPack::Tattu300, 26),
            (BatteryPack::Gnb340, 27),
        ] {
            cfg.set_battery_pack(pack);
            assert_eq!(cfg.weight_g, exp_g, "Whoop65 + {pack:?} weight_g");
        }

        // 3. Compatibility matrix: 65mm limited strictly to <= 340mAh + Stock/Off
        let expected_65 = [
            BatteryPack::WeBleed300,
            BatteryPack::Tattu300,
            BatteryPack::Gnb340,
            BatteryPack::Stock,
            BatteryPack::Off,
        ];
        let disallowed_65 = [
            BatteryPack::WeBleed450,
            BatteryPack::Tattu450,
            BatteryPack::LavaII480,
            BatteryPack::Gnb530,
            BatteryPack::LavaII580,
            BatteryPack::LavaII680,
        ];
        for quad in [QuadClass::Whoop65, QuadClass::Mobula6FreestyleHD] {
            for &pack in &expected_65 {
                assert!(pack.is_compatible(quad), "{pack:?} must fit {quad:?}");
            }
            for &pack in &disallowed_65 {
                assert!(!pack.is_compatible(quad), "{pack:?} (>340mAh) must NOT fit {quad:?}");
            }

            // next_for_quad / prev_for_quad visit only the 5 compatible packs in order
            let mut b = expected_65[0];
            for &exp in &expected_65 {
                assert_eq!(b, exp, "next_for_quad order on {quad:?}");
                assert_eq!(b.next_for_quad(quad).prev_for_quad(quad), b);
                b = b.next_for_quad(quad);
            }
            assert_eq!(b, expected_65[0]);
        }

        // Air75 II visits all 11; Freestyle5 visits only Stock & Off
        let mut b75 = BatteryPack::ALL[0];
        for &exp in &BatteryPack::ALL {
            assert_eq!(b75, exp);
            assert_eq!(b75.next_for_quad(QuadClass::Air75II).prev_for_quad(QuadClass::Air75II), b75);
            b75 = b75.next_for_quad(QuadClass::Air75II);
        }
        assert_eq!(b75, BatteryPack::ALL[0]);
        assert_eq!(BatteryPack::Stock.next_for_quad(QuadClass::Freestyle5), BatteryPack::Off);
        assert_eq!(BatteryPack::Off.next_for_quad(QuadClass::Freestyle5), BatteryPack::Stock);
        assert_eq!(BatteryPack::Stock.prev_for_quad(QuadClass::Freestyle5), BatteryPack::Off);

        // 4. set_battery_pack clamps incompatible packs to Stock on 65mm
        for quad in [QuadClass::Whoop65, QuadClass::Mobula6FreestyleHD] {
            cfg.set_quad(quad);
            cfg.set_battery_pack(BatteryPack::LavaII480);
            assert_eq!(cfg.battery_pack, BatteryPack::Stock);
            cfg.set_battery_pack(BatteryPack::LavaII680);
            assert_eq!(cfg.battery_pack, BatteryPack::Stock);
        }

        // 5. set_quad(Whoop65) keeps WeBleed300, resets WeBleed450 to Stock
        cfg.set_quad(QuadClass::Air75II);
        cfg.set_battery_pack(BatteryPack::WeBleed300);
        cfg.set_quad(QuadClass::Whoop65);
        assert_eq!(cfg.battery_pack, BatteryPack::WeBleed300);

        cfg.set_quad(QuadClass::Air75II);
        cfg.set_battery_pack(BatteryPack::WeBleed450);
        cfg.set_quad(QuadClass::Whoop65);
        assert_eq!(cfg.battery_pack, BatteryPack::Stock);

        // 6. parse_from_str clamps >340mAh on 65mm and keeps gnb340
        let clamped = Config::parse_from_str("quad=whoop65\nbattery_pack=lava680\n");
        assert_eq!(clamped.quad, QuadClass::Whoop65);
        assert_eq!(clamped.battery_pack, BatteryPack::Stock);
        assert_eq!(clamped.weight_g, 27); // 18.0 dry + 8.5 ref = 26.5 -> 27

        let kept = Config::parse_from_str("quad=whoop65\nbattery_pack=gnb340\n");
        assert_eq!(kept.quad, QuadClass::Whoop65);
        assert_eq!(kept.battery_pack, BatteryPack::Gnb340);
        assert_eq!(kept.weight_g, 27); // 18.0 dry + 8.9 gnb340 = 26.9 -> 27
    }

    #[test]
    fn test_set_quad_auto_adjusts_stock_camera_and_preserves_saved_overrides() {
        let cases = [
            (QuadClass::Air75II, 25, FovPreset::Air4x3_141),
            (QuadClass::Meteor75ProII, 25, FovPreset::C03_160),
            (QuadClass::Mobula7FreestyleHD, 25, FovPreset::HdZero130),
            (QuadClass::Mobula6FreestyleHD, 20, FovPreset::HdZero130),
            (QuadClass::Whoop65, 20, FovPreset::C03_160),
            (QuadClass::Toothpick3, 30, FovPreset::Freestyle120),
            (QuadClass::Freestyle5, 30, FovPreset::Dji155),
            (QuadClass::Racer5, 45, FovPreset::Freestyle120),
        ];

        let mut cfg = Config::default();
        assert_eq!(cfg.camera_tilt_deg, 25);
        assert_eq!(cfg.fov_deg, FovPreset::Air4x3_141.deg());
        assert_eq!(cfg.camera_profile, CameraProfile::Auto);

        for (quad, exp_tilt, exp_fov) in cases {
            cfg.camera_tilt_deg = 10;
            cfg.fov_deg = FovPreset::Classic90.deg();
            cfg.camera_profile = CameraProfile::Pinchy;
            cfg.set_quad(quad);
            assert_eq!(cfg.camera_tilt_deg, exp_tilt, "{quad:?} stock camera tilt");
            assert_eq!(cfg.fov_deg, exp_fov.deg(), "{quad:?} stock FOV preset");
            assert_eq!(cfg.camera_profile, CameraProfile::Auto, "{quad:?} resets camera profile to Auto");
        }

        // Custom user camera overrides survive serialize/parse roundtrip
        cfg.set_quad(QuadClass::Racer5);
        cfg.camera_tilt_deg = 35;
        cfg.fov_deg = FovPreset::Classic90.deg();
        cfg.camera_profile = CameraProfile::C03;
        let text = cfg.serialize_to_string();
        let loaded = Config::parse_from_str(&text);
        assert_eq!(loaded.quad, QuadClass::Racer5);
        assert_eq!(loaded.camera_tilt_deg, 35);
        assert_eq!(loaded.fov_deg, FovPreset::Classic90.deg());
        assert_eq!(loaded.camera_profile, CameraProfile::C03);
    }

    #[test]
    fn test_batteries_organized_by_brand_and_brand_cycling() {
        // 1. BatteryPack::ALL is grouped contiguously by brand with ascending mAh inside each brand
        let mut seen_brands: Vec<BatteryBrand> = Vec::new();
        let mut prev_brand: Option<BatteryBrand> = None;
        let mut prev_mah: Option<u16> = None;
        for &pack in &BatteryPack::ALL {
            let brand = pack.brand();
            if prev_brand != Some(brand) {
                assert!(
                    !seen_brands.contains(&brand),
                    "Brand {brand:?} appears in multiple non-contiguous runs in BatteryPack::ALL"
                );
                seen_brands.push(brand);
                prev_brand = Some(brand);
                prev_mah = None;
            }
            if let Some(mah) = pack.capacity_mah_1s() {
                if let Some(pm) = prev_mah {
                    assert!(
                        mah > pm,
                        "Capacities within {brand:?} must ascend ({pm} -> {mah})"
                    );
                }
                prev_mah = Some(mah);
            }
        }
        assert_eq!(seen_brands, BatteryBrand::ALL.to_vec());

        // Every brand's packs() slice matches the packs whose .brand() == brand
        for &brand in &BatteryBrand::ALL {
            assert!(!brand.packs().is_empty());
            for &pack in brand.packs() {
                assert_eq!(pack.brand(), brand);
            }
            let matching: Vec<BatteryPack> = BatteryPack::ALL
                .iter()
                .copied()
                .filter(|p| p.brand() == brand)
                .collect();
            assert_eq!(brand.packs(), matching.as_slice());
        }

        // 2. 75mm cycles all 5 brands forward and backward
        let mut b = BatteryBrand::ALL[0];
        for &exp in &BatteryBrand::ALL {
            assert_eq!(b, exp);
            assert_eq!(b.next_for_quad(QuadClass::Air75II).prev_for_quad(QuadClass::Air75II), b);
            b = b.next_for_quad(QuadClass::Air75II);
        }
        assert_eq!(b, BatteryBrand::ALL[0]);

        // 3. 65mm skips BetaFpv (>340mAh only) and cycles WeBleed -> Tattu -> Gnb -> Stock
        let expected_65 = [
            BatteryBrand::WeBleed,
            BatteryBrand::Tattu,
            BatteryBrand::Gnb,
            BatteryBrand::Stock,
        ];
        assert!(!BatteryBrand::BetaFpv.is_compatible(QuadClass::Whoop65));
        let mut b65 = expected_65[0];
        for &exp in &expected_65 {
            assert_eq!(b65, exp);
            assert_eq!(b65.next_for_quad(QuadClass::Whoop65).prev_for_quad(QuadClass::Whoop65), b65);
            b65 = b65.next_for_quad(QuadClass::Whoop65);
        }
        assert_eq!(b65, expected_65[0]);

        // 4. 5-inch only allows Stock
        assert_eq!(BatteryBrand::Stock.next_for_quad(QuadClass::Freestyle5), BatteryBrand::Stock);
        assert_eq!(BatteryBrand::Stock.prev_for_quad(QuadClass::Freestyle5), BatteryBrand::Stock);
        assert_eq!(BatteryBrand::BetaFpv.default_pack_for_quad(QuadClass::Air75II), BatteryPack::LavaII480);
        assert_eq!(BatteryBrand::BetaFpv.default_pack_for_quad(QuadClass::Whoop65), BatteryPack::Stock);
    }
}
