//! 3D FPV race tracks and freestyle environments.

use crate::math::Vec3;

/// Shared 3D solid gate beam half-extents (matched 1:1 between renderer and physics).
pub const GATE_POST_HW: f32 = 0.14;
pub const GATE_TOP_HW: f32 = 0.18;
pub const GATE_BOT_HW_ELEV: f32 = 0.14;
pub const GATE_BOT_HW_GROUND: f32 = 0.14;
pub const GATE_BANNER_H: f32 = 0.36;
pub const GATE_BANNER_HD: f32 = 0.05;
pub const GATE_STILT_HW: f32 = 0.09;
pub const GATE_DIVE_HW: f32 = 0.16;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum GateKind {
    /// Standard upright rectangular racing gate.
    Box,
    /// Horizontal dive gate (fly down through it).
    Dive,
}

#[derive(Copy, Clone, Debug)]
pub struct Gate {
    pub pos: Vec3,
    /// Yaw angle in radians (0 = facing +Z).
    pub yaw: f32,
    pub width: f32,
    pub height: f32,
    pub kind: GateKind,
}

impl Gate {
    pub const fn box_gate(x: f32, y: f32, z: f32, yaw_deg: f32, w: f32, h: f32) -> Self {
        Self {
            pos: Vec3::new(x, y, z),
            yaw: yaw_deg * std::f32::consts::PI / 180.0,
            width: w,
            height: h,
            kind: GateKind::Box,
        }
    }

    pub const fn dive_gate(x: f32, y: f32, z: f32, yaw_deg: f32, size: f32) -> Self {
        Self {
            pos: Vec3::new(x, y, z),
            yaw: yaw_deg * std::f32::consts::PI / 180.0,
            width: size,
            height: size,
            kind: GateKind::Dive,
        }
    }

    /// Forward normal of the gate plane.
    #[inline]
    pub fn forward(&self) -> Vec3 {
        match self.kind {
            GateKind::Dive => Vec3::new(0.0, -1.0, 0.0),
            GateKind::Box => Vec3::new(self.yaw.sin(), 0.0, self.yaw.cos()),
        }
    }

    #[inline]
    pub fn right(&self) -> Vec3 {
        Vec3::new(self.yaw.cos(), 0.0, -self.yaw.sin())
    }

    /// Center Y and vertical/depth half-width of the solid bottom crossbar of a box gate.
    /// Ground-level gates sit flush on y=0 (`center_y = pos.y + 0.12`, `hw = 0.12`);
    /// elevated gates center the bottom beam at `pos.y` (`hw = 0.14`).
    #[inline]
    pub fn bottom_bar_y_hw(&self) -> (f32, f32) {
        if self.pos.y > 0.2 {
            (self.pos.y, GATE_BOT_HW_ELEV)
        } else {
            (self.pos.y + GATE_BOT_HW_GROUND, GATE_BOT_HW_GROUND)
        }
    }

    /// Center of the gate opening in world coordinates.
    #[inline]
    pub fn center(&self) -> Vec3 {
        match self.kind {
            GateKind::Dive => self.pos,
            GateKind::Box => Vec3::new(self.pos.x, self.pos.y + self.height * 0.5, self.pos.z),
        }
    }

    /// Check if movement from `prev` to `curr` passed through this gate.
    pub fn check_pass(&self, prev: Vec3, curr: Vec3) -> bool {
        match self.kind {
            GateKind::Box => {
                let c = self.center();
                let n = self.forward();
                let d0 = prev.sub(c).dot(n);
                let d1 = curr.sub(c).dot(n);
                // Crossed plane in either direction (generous for fun) or forward
                if (d0 <= 0.0 && d1 > 0.0) || (d0 >= 0.0 && d1 < 0.0) {
                    let denom = d0 - d1;
                    let t = if denom.abs() > 1e-6 { d0 / denom } else { 0.5 };
                    let hit = prev.add(curr.sub(prev).scale(t));
                    let rel = hit.sub(c);
                    let r = self.right();
                    let lx = rel.dot(r).abs();
                    let ly = rel.y.abs();
                    // Must pass strictly INSIDE the inner gate opening (never outside the posts/crossbar!)
                    let inner_hw = (self.width * 0.5 - 0.14).max(0.4);
                    let inner_hh = (self.height * 0.5 - 0.14).max(0.4);
                    lx <= inner_hw && ly <= inner_hh
                } else {
                    false
                }
            }
            GateKind::Dive => {
                let c = self.pos;
                if (prev.y >= c.y && curr.y < c.y) || (prev.y <= c.y && curr.y > c.y) {
                    let dy = (prev.y - curr.y).abs();
                    let t = if dy > 1e-6 { (prev.y - c.y).abs() / dy } else { 0.5 };
                    let hit = prev.add(curr.sub(prev).scale(t));
                    let dx = (hit.x - c.x).abs();
                    let dz = (hit.z - c.z).abs();
                    let inner_hw = (self.width * 0.5 - 0.14).max(0.4);
                    let inner_hd = (self.height * 0.5 - 0.14).max(0.4);
                    dx <= inner_hw && dz <= inner_hd
                } else {
                    false
                }
            }
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum StructureColor {
    Concrete,
    Steel,
    RedWhite,
    Wood,
    DarkWood,
    Foliage,
    Hay,
    PvcWhite,
    PlasticBlue,
    PlasticYellow,
}

/// Axis-aligned 3D solid box obstacle (tower, tree trunk/canopy, fence, hay bale, wall, gantry).
#[derive(Copy, Clone, Debug)]
pub struct Structure {
    pub min: Vec3,
    pub max: Vec3,
    pub color: StructureColor,
}

impl Structure {
    pub const fn aabb(x0: f32, y0: f32, z0: f32, x1: f32, y1: f32, z1: f32, color: StructureColor) -> Self {
        Self {
            min: Vec3::new(x0, y0, z0),
            max: Vec3::new(x1, y1, z1),
            color,
        }
    }

    pub fn center(&self) -> Vec3 {
        Vec3::new(
            (self.min.x + self.max.x) * 0.5,
            (self.min.y + self.max.y) * 0.5,
            (self.min.z + self.max.z) * 0.5,
        )
    }
}

pub struct Track {
    pub name: &'static str,
    pub subtitle: &'static str,
    pub start_pos: Vec3,
    pub start_yaw: f32,
    pub gates: &'static [Gate],
    pub structures: &'static [Structure],
}

impl Track {
    /// Outer playable map boundary radius (meters from `start_pos` on the XZ plane).
    /// Covers all gates and structure corners plus a 14 m outer perimeter margin (minimum 88 m).
    /// Inside this radius video interference stays degraded-but-usable; flying further out
    /// beyond this boundary ramps smoothly into full RF signal cutout.
    pub fn map_bounds_radius(&self) -> f32 {
        let sx = self.start_pos.x;
        let sz = self.start_pos.z;
        let mut max_r_sq = 0.0_f32;
        for g in self.gates {
            let dx = g.pos.x - sx;
            let dz = g.pos.z - sz;
            let r_sq = dx * dx + dz * dz;
            if r_sq > max_r_sq {
                max_r_sq = r_sq;
            }
        }
        for s in self.structures {
            for x in [s.min.x, s.max.x] {
                for z in [s.min.z, s.max.z] {
                    let dx = x - sx;
                    let dz = z - sz;
                    let r_sq = dx * dx + dz * dz;
                    if r_sq > max_r_sq {
                        max_r_sq = r_sq;
                    }
                }
            }
        }
        (max_r_sq.sqrt() + 14.0).max(88.0)
    }

    /// Ambient 5 GHz U-NII-3 Wi-Fi noise environment (`0.0..=1.0`) for realistic VTX channel simulation.
    /// Indoor/urban tracks carry heavy 5 GHz Wi-Fi traffic on Raceband R3-R6, while open fields are clean.
    #[inline]
    pub fn wifi_noise_level(&self) -> f32 {
        match self.name {
            "Whoop PVC" => 0.90,
            "Bando" => 0.82,
            "Playground" => 0.68,
            "Trippy Spin" => 0.35,
            "Figure 8" => 0.30,
            "Dive Tower" => 0.22,
            "Meadow Loop" => 0.15,
            _ => 0.25,
        }
    }
}

// ---------------------------------------------------------------------------
// Track 0: Meadow Loop (farmstead oval packed with fences, trees, hay & barn)
// ---------------------------------------------------------------------------
static MEADOW_GATES: [Gate; 8] = [
    Gate::box_gate(0.0, 0.0, 22.0, 0.0, 4.8, 3.6),
    Gate::box_gate(18.0, 0.0, 54.0, 34.0, 4.8, 3.6),
    Gate::box_gate(52.0, 2.0, 66.0, 90.0, 4.8, 3.6),
    Gate::box_gate(72.0, 0.0, 34.0, 162.0, 4.8, 3.6),
    Gate::box_gate(64.0, 0.0, -12.0, 196.0, 4.8, 3.6),
    Gate::box_gate(34.0, 1.8, -42.0, 245.0, 4.8, 3.6),
    Gate::box_gate(-14.0, 0.0, -38.0, 292.0, 4.8, 3.6),
    Gate::box_gate(-26.0, 0.0, -4.0, 342.0, 4.8, 3.6),
];

static MEADOW_STRUCTURES: [Structure; 44] = [
    // Start paddock tent & wooden fence line on left of start straight
    Structure::aabb(-13.0, 0.0, -4.0, -9.0, 3.4, 2.0, StructureColor::RedWhite),
    Structure::aabb(-8.5, 0.0, 6.0, -8.0, 1.35, 24.0, StructureColor::DarkWood),
    Structure::aabb(8.0, 0.0, 10.0, 8.5, 1.35, 28.0, StructureColor::DarkWood),

    // Hay bale chicane & stack between Gate 0 -> Gate 1
    Structure::aabb(5.5, 0.0, 34.0, 8.2, 1.4, 36.2, StructureColor::Hay),
    Structure::aabb(8.4, 0.0, 34.0, 11.1, 1.4, 36.2, StructureColor::Hay),
    Structure::aabb(6.9, 1.4, 34.1, 9.6, 2.7, 36.1, StructureColor::Hay),
    Structure::aabb(-4.5, 0.0, 42.0, -2.0, 1.4, 44.5, StructureColor::Hay),

    // Tree 1 (left of Gate 0->1 straight — fly under canopy or powerloop over!)
    Structure::aabb(-11.5, 0.0, 36.0, -10.5, 4.2, 37.0, StructureColor::DarkWood),
    Structure::aabb(-13.8, 4.2, 33.7, -8.2, 7.8, 39.3, StructureColor::Foliage),

    // Tree 2 (infield oak between Gate 1 & center pylon)
    Structure::aabb(24.5, 0.0, 28.0, 25.6, 4.6, 29.1, StructureColor::DarkWood),
    Structure::aabb(21.8, 4.6, 25.3, 28.3, 8.8, 31.8, StructureColor::Foliage),

    // Mid-field landmark concrete silo + hay bales at base
    Structure::aabb(26.0, 0.0, 6.0, 30.0, 15.0, 10.0, StructureColor::Concrete),
    Structure::aabb(31.0, 0.0, 7.0, 33.6, 1.4, 9.2, StructureColor::Hay),
    Structure::aabb(22.2, 0.0, 6.5, 24.8, 1.4, 8.8, StructureColor::Hay),

    // North meadow tower + paddock fence guiding Gate 1 -> Gate 2
    Structure::aabb(32.0, 0.0, 74.0, 36.0, 16.0, 78.0, StructureColor::RedWhite),
    Structure::aabb(26.0, 0.0, 66.5, 42.0, 1.35, 67.0, StructureColor::DarkWood),
    Structure::aabb(35.0, 0.0, 50.0, 37.8, 1.4, 52.2, StructureColor::Hay),

    // Tree 3 (north-east corner grove between Gate 2 -> Gate 3)
    Structure::aabb(66.0, 0.0, 56.0, 67.1, 4.4, 57.1, StructureColor::DarkWood),
    Structure::aabb(63.4, 4.4, 53.4, 69.7, 8.4, 59.7, StructureColor::Foliage),

    // Tree 4 (inside east bend — great orbit / gap tree)
    Structure::aabb(49.5, 0.0, 42.0, 50.5, 4.0, 43.0, StructureColor::DarkWood),
    Structure::aabb(47.2, 4.0, 39.7, 52.8, 7.6, 45.3, StructureColor::Foliage),

    // East paddock fence & chicane barrier between Gate 3 -> Gate 4
    Structure::aabb(57.0, 0.0, 10.0, 59.5, 7.5, 14.0, StructureColor::Wood),
    Structure::aabb(78.5, 0.0, 4.0, 79.0, 1.4, 24.0, StructureColor::DarkWood),
    Structure::aabb(66.5, 0.0, 12.0, 69.2, 1.4, 14.2, StructureColor::Hay),
    Structure::aabb(66.5, 1.4, 12.1, 69.0, 2.7, 14.1, StructureColor::Hay),

    // Tree 5 (southeast grove between Gate 4 -> Gate 5)
    Structure::aabb(56.0, 0.0, -32.0, 57.1, 4.8, -30.9, StructureColor::DarkWood),
    Structure::aabb(53.2, 4.8, -34.8, 59.9, 9.2, -28.1, StructureColor::Foliage),

    // Southeast steel mast & south paddock fence
    Structure::aabb(72.0, 0.0, -34.0, 75.5, 13.0, -30.5, StructureColor::Steel),
    Structure::aabb(10.0, 0.0, -48.5, 28.0, 1.35, -48.0, StructureColor::DarkWood),

    // Hay pyramid on south backstretch (Gate 5 -> Gate 6)
    Structure::aabb(10.0, 0.0, -36.0, 12.8, 1.4, -33.8, StructureColor::Hay),
    Structure::aabb(13.0, 0.0, -36.0, 15.8, 1.4, -33.8, StructureColor::Hay),
    Structure::aabb(11.5, 1.4, -35.9, 14.3, 2.7, -33.9, StructureColor::Hay),

    // Tree 6 (south infield tree)
    Structure::aabb(16.0, 0.0, -18.0, 17.0, 4.2, -17.0, StructureColor::DarkWood),
    Structure::aabb(13.5, 4.2, -20.5, 19.5, 8.0, -14.5, StructureColor::Foliage),

    // South backstretch tower
    Structure::aabb(4.0, 0.0, -56.0, 7.5, 12.5, -52.5, StructureColor::Steel),

    // West meadow wooden barn (with raised gable roof tier) + fence
    Structure::aabb(-46.0, 0.0, -24.0, -38.0, 6.5, -14.0, StructureColor::Wood),
    Structure::aabb(-45.0, 6.5, -23.5, -39.0, 8.8, -14.5, StructureColor::RedWhite),
    Structure::aabb(-34.0, 0.0, -26.0, -33.5, 1.35, -10.0, StructureColor::DarkWood),

    // Hay stack near Gate 6 -> Gate 7
    Structure::aabb(-26.0, 0.0, -22.0, -23.2, 1.4, -19.8, StructureColor::Hay),

    // Tree 7 (west flank between Gate 7 -> Gate 0)
    Structure::aabb(-34.0, 0.0, 14.0, -33.0, 4.4, 15.0, StructureColor::DarkWood),
    Structure::aabb(-36.4, 4.4, 11.6, -30.6, 8.2, 17.4, StructureColor::Foliage),

    // Tree 8 (northwest corner tall tree)
    Structure::aabb(-24.0, 0.0, 44.0, -22.9, 5.0, 45.1, StructureColor::DarkWood),
    Structure::aabb(-26.8, 5.0, 41.2, -20.1, 9.5, 47.9, StructureColor::Foliage),

    // Northwest concrete pylon
    Structure::aabb(-40.0, 0.0, 38.0, -36.5, 14.0, 41.5, StructureColor::Concrete),
];

// ---------------------------------------------------------------------------
// Track 1: Figure 8 (tight crossover bridge, park trees, fences & hay bales)
// ---------------------------------------------------------------------------
static FIG8_GATES: [Gate; 8] = [
    Gate::box_gate(0.0, 0.0, 22.0, 0.0, 4.6, 3.5),
    Gate::box_gate(22.0, 2.2, 52.0, 38.0, 4.6, 3.5),
    Gate::box_gate(62.0, 4.0, 54.0, 115.0, 4.6, 3.5),
    Gate::box_gate(36.0, 1.5, 14.0, 215.0, 4.6, 3.5),
    Gate::box_gate(-24.0, 0.0, -32.0, 225.0, 4.6, 3.5),
    Gate::box_gate(-64.0, 3.0, 10.0, 315.0, 4.6, 3.5),
    Gate::box_gate(-42.0, 5.0, 54.0, 35.0, 4.6, 3.5),
    Gate::box_gate(-12.0, 0.0, -6.0, 15.0, 4.6, 3.5),
];

static FIG8_STRUCTURES: [Structure; 42] = [
    // Center crossover bridge (two steel pillars + overhead bridge deck at y=9.5..11.2 + guardrails)
    Structure::aabb(10.0, 0.0, 26.0, 12.5, 9.5, 29.0, StructureColor::Steel),
    Structure::aabb(-14.5, 0.0, 26.0, -12.0, 9.5, 29.0, StructureColor::Steel),
    Structure::aabb(-15.0, 9.5, 25.5, 13.0, 11.2, 29.5, StructureColor::Concrete),
    Structure::aabb(-15.0, 11.2, 25.5, 13.0, 12.1, 25.9, StructureColor::Steel),
    Structure::aabb(-15.0, 11.2, 29.1, 13.0, 12.1, 29.5, StructureColor::Steel),

    // Split-rail wooden fences lining the start & crossover chutes
    Structure::aabb(-8.0, 0.0, 6.0, -7.5, 1.35, 20.0, StructureColor::DarkWood),
    Structure::aabb(7.5, 0.0, 6.0, 8.0, 1.35, 20.0, StructureColor::DarkWood),
    Structure::aabb(16.0, 0.0, 38.0, 30.0, 1.35, 38.5, StructureColor::DarkWood),
    Structure::aabb(-34.0, 0.0, 38.0, -20.0, 1.35, 38.5, StructureColor::DarkWood),

    // East lobe apex tower + hay barriers
    Structure::aabb(74.0, 0.0, 56.0, 77.5, 18.0, 59.5, StructureColor::RedWhite),
    Structure::aabb(46.0, 0.0, 36.0, 48.8, 1.4, 38.2, StructureColor::Hay),
    Structure::aabb(49.0, 0.0, 36.0, 51.8, 1.4, 38.2, StructureColor::Hay),
    Structure::aabb(47.5, 1.4, 36.1, 50.3, 2.7, 38.1, StructureColor::Hay),

    // East lobe trees (center of east loop + outer flank)
    Structure::aabb(38.0, 0.0, 34.0, 39.0, 4.4, 35.0, StructureColor::DarkWood),
    Structure::aabb(35.4, 4.4, 31.4, 41.6, 8.4, 37.6, StructureColor::Foliage),
    Structure::aabb(66.0, 0.0, 24.0, 67.1, 4.8, 25.1, StructureColor::DarkWood),
    Structure::aabb(63.2, 4.8, 21.2, 69.9, 9.2, 27.9, StructureColor::Foliage),
    Structure::aabb(44.0, 0.0, 64.0, 45.0, 4.2, 65.0, StructureColor::DarkWood),
    Structure::aabb(41.6, 4.2, 61.6, 47.4, 7.8, 67.4, StructureColor::Foliage),

    // West lobe apex tower + hay barriers
    Structure::aabb(-76.0, 0.0, 14.0, -72.5, 17.5, 17.5, StructureColor::RedWhite),
    Structure::aabb(-46.0, 0.0, 24.0, -43.2, 1.4, 26.2, StructureColor::Hay),
    Structure::aabb(-43.0, 0.0, 24.0, -40.2, 1.4, 26.2, StructureColor::Hay),

    // West lobe trees (center of west loop + flank)
    Structure::aabb(-42.0, 0.0, 16.0, -41.0, 4.6, 17.0, StructureColor::DarkWood),
    Structure::aabb(-44.6, 4.6, 13.4, -38.4, 8.8, 19.6, StructureColor::Foliage),
    Structure::aabb(-62.0, 0.0, 42.0, -60.9, 4.5, 43.1, StructureColor::DarkWood),
    Structure::aabb(-64.8, 4.5, 39.2, -58.1, 8.8, 45.9, StructureColor::Foliage),
    Structure::aabb(-26.0, 0.0, 62.0, -25.0, 4.0, 63.0, StructureColor::DarkWood),
    Structure::aabb(-28.4, 4.0, 59.6, -22.6, 7.6, 65.4, StructureColor::Foliage),

    // South lobe outer pylon, wooden fence & hay stack
    Structure::aabb(-36.0, 0.0, -54.0, -32.5, 14.5, -50.5, StructureColor::Concrete),
    Structure::aabb(-46.0, 0.0, -26.0, -34.0, 1.35, -25.5, StructureColor::DarkWood),
    Structure::aabb(-6.0, 0.0, -30.0, -3.2, 1.4, -27.8, StructureColor::Hay),
    Structure::aabb(-6.0, 1.4, -29.9, -3.4, 2.7, -27.9, StructureColor::Hay),

    // South trees (framing Gate 3 -> Gate 4 -> Gate 5)
    Structure::aabb(16.0, 0.0, -14.0, 17.0, 4.4, -13.0, StructureColor::DarkWood),
    Structure::aabb(13.5, 4.4, -16.5, 19.5, 8.2, -10.5, StructureColor::Foliage),
    Structure::aabb(-46.0, 0.0, -12.0, -45.0, 4.2, -11.0, StructureColor::DarkWood),
    Structure::aabb(-48.4, 4.2, -14.4, -42.6, 7.8, -8.6, StructureColor::Foliage),

    // Southeast timber shed & fence
    Structure::aabb(46.0, 0.0, -28.0, 52.0, 6.5, -22.0, StructureColor::Wood),
    Structure::aabb(32.0, 0.0, -22.0, 44.0, 1.35, -21.5, StructureColor::DarkWood),

    // North apex marker & northwest pylon
    Structure::aabb(2.0, 0.0, 74.0, 5.5, 16.0, 77.5, StructureColor::Concrete),
    Structure::aabb(-58.0, 0.0, 68.0, -54.5, 13.5, 71.5, StructureColor::Steel),

    // Extra infield tree near north crossover
    Structure::aabb(6.0, 0.0, 48.0, 7.0, 4.2, 49.0, StructureColor::DarkWood),
    Structure::aabb(3.6, 4.2, 45.6, 9.4, 7.8, 51.4, StructureColor::Foliage),
];

// ---------------------------------------------------------------------------
// Track 2: Dive Tower (28m central tower + forest grove, ranch fences & hay)
// ---------------------------------------------------------------------------
static DIVE_GATES: [Gate; 7] = [
    Gate::box_gate(0.0, 0.0, 20.0, 0.0, 4.8, 3.8),
    Gate::box_gate(0.0, 12.0, 38.0, 0.0, 5.2, 4.2),
    Gate::dive_gate(0.0, 15.0, 63.5, 0.0, 6.5),
    Gate::box_gate(32.0, 0.0, 60.0, 82.0, 4.8, 3.6),
    Gate::box_gate(58.0, 1.8, 12.0, 175.0, 4.8, 3.6),
    Gate::box_gate(24.0, 0.0, -38.0, 240.0, 4.8, 3.6),
    Gate::box_gate(-34.0, 1.5, -12.0, 335.0, 4.8, 3.6),
];

static DIVE_STRUCTURES: [Structure; 43] = [
    // 26m Dive Tower core (sits cleanly beneath the crown — anchored at z=44..50)
    Structure::aabb(-3.0, 0.0, 44.0, 3.0, 26.0, 50.0, StructureColor::Concrete),
    // Tower top crown (sits cleanly on top of core at y=26.0..28.5)
    Structure::aabb(-4.5, 26.0, 42.5, 4.5, 28.5, 51.5, StructureColor::RedWhite),

    // Northeast underpass right off the dive pullout (pillars y=0..8.5, roof y=8.5..10.5)
    Structure::aabb(29.5, 0.0, 52.0, 32.0, 8.5, 54.5, StructureColor::Steel),
    Structure::aabb(29.5, 0.0, 65.5, 32.0, 8.5, 68.0, StructureColor::Steel),
    Structure::aabb(29.0, 8.5, 51.5, 32.5, 10.5, 68.5, StructureColor::Concrete),

    // Start approach fences & hay bales framing the tower run-up
    Structure::aabb(-9.5, 0.0, 8.0, -9.0, 1.35, 28.0, StructureColor::DarkWood),
    Structure::aabb(9.0, 0.0, 8.0, 9.5, 1.35, 28.0, StructureColor::DarkWood),
    Structure::aabb(10.5, 0.0, 32.0, 13.3, 1.4, 34.2, StructureColor::Hay),
    Structure::aabb(-13.5, 0.0, 34.0, -10.7, 1.4, 36.2, StructureColor::Hay),
    Structure::aabb(-13.5, 1.4, 34.1, -10.9, 2.7, 36.1, StructureColor::Hay),

    // Dive pullout hay stacks (shifted north so z=63.5 -> Gate 3 pullout is wide open) & fence
    Structure::aabb(14.0, 0.0, 69.0, 16.8, 1.4, 71.2, StructureColor::Hay),
    Structure::aabb(17.0, 0.0, 69.0, 19.8, 1.4, 71.2, StructureColor::Hay),
    Structure::aabb(42.0, 0.0, 44.0, 42.5, 1.35, 60.0, StructureColor::DarkWood),

    // East forest grove (4 trees between Gate 3 -> Gate 4 -> Gate 5 for awesome slalom!)
    Structure::aabb(48.0, 0.0, 42.0, 49.1, 4.8, 43.1, StructureColor::DarkWood),
    Structure::aabb(45.2, 4.8, 39.2, 51.9, 9.2, 45.9, StructureColor::Foliage),
    Structure::aabb(36.0, 0.0, 26.0, 37.0, 4.2, 27.0, StructureColor::DarkWood),
    Structure::aabb(33.5, 4.2, 23.5, 39.5, 8.0, 29.5, StructureColor::Foliage),
    Structure::aabb(68.0, 0.0, 28.0, 69.1, 5.2, 29.1, StructureColor::DarkWood),
    Structure::aabb(65.0, 5.2, 25.0, 72.1, 10.0, 32.1, StructureColor::Foliage),
    Structure::aabb(44.0, 0.0, -8.0, 45.0, 4.5, -7.0, StructureColor::DarkWood),
    Structure::aabb(41.4, 4.5, -10.6, 47.6, 8.6, -4.4, StructureColor::Foliage),

    // East relay tower + wooden supply barn + hay stack
    Structure::aabb(68.0, 0.0, -14.0, 71.5, 20.0, -10.5, StructureColor::RedWhite),
    Structure::aabb(54.0, 0.0, -26.0, 61.0, 6.2, -19.0, StructureColor::Wood),
    Structure::aabb(48.0, 0.0, -24.0, 50.8, 1.4, -21.8, StructureColor::Hay),
    Structure::aabb(48.0, 1.4, -23.9, 50.6, 2.7, -21.9, StructureColor::Hay),

    // South perimeter monolith, ranch fence & trees
    Structure::aabb(6.0, 0.0, -56.0, 10.5, 16.5, -51.5, StructureColor::Concrete),
    Structure::aabb(-14.0, 0.0, -40.5, 8.0, 1.35, -40.0, StructureColor::DarkWood),
    Structure::aabb(14.0, 0.0, -16.0, 15.0, 4.2, -15.0, StructureColor::DarkWood),
    Structure::aabb(11.6, 4.2, -18.4, 17.4, 7.8, -12.6, StructureColor::Foliage),
    Structure::aabb(-12.0, 0.0, -26.0, -10.9, 4.8, -24.9, StructureColor::DarkWood),
    Structure::aabb(-14.8, 4.8, -28.8, -8.1, 9.2, -22.1, StructureColor::Foliage),

    // Hay chicane between Gate 5 -> Gate 6
    Structure::aabb(-2.0, 0.0, -28.0, 0.8, 1.4, -25.8, StructureColor::Hay),
    Structure::aabb(1.0, 0.0, -28.0, 3.8, 1.4, -25.8, StructureColor::Hay),
    Structure::aabb(-0.5, 1.4, -27.9, 2.3, 2.7, -25.9, StructureColor::Hay),

    // West flank tower, ranch fence & trees between Gate 6 -> Gate 0
    Structure::aabb(-54.0, 0.0, 16.0, -49.5, 18.0, 20.5, StructureColor::Steel),
    Structure::aabb(-44.5, 0.0, -28.0, -44.0, 1.35, -8.0, StructureColor::DarkWood),
    Structure::aabb(-26.0, 0.0, 16.0, -25.0, 4.4, 17.0, StructureColor::DarkWood),
    Structure::aabb(-28.5, 4.4, 13.5, -22.5, 8.2, 19.5, StructureColor::Foliage),
    Structure::aabb(-38.0, 0.0, 42.0, -36.9, 5.0, 43.1, StructureColor::DarkWood),
    Structure::aabb(-40.8, 5.0, 39.2, -34.1, 9.5, 45.9, StructureColor::Foliage),

    // Northwest timber tower + hay stack
    Structure::aabb(-42.0, 0.0, 68.0, -38.0, 14.5, 72.0, StructureColor::Wood),
    Structure::aabb(-18.0, 0.0, 56.0, -15.2, 1.4, 58.2, StructureColor::Hay),
    Structure::aabb(-18.0, 0.0, 58.4, -15.2, 1.4, 60.6, StructureColor::Hay),
];

// ---------------------------------------------------------------------------
// Track 3: Bando Freestyle (concrete ruin, overgrown trees, barriers & crates)
// ---------------------------------------------------------------------------
static BANDO_GATES: [Gate; 6] = [
    Gate::box_gate(0.0, 0.0, 18.0, 0.0, 5.4, 4.2),
    Gate::box_gate(0.0, 7.5, 46.0, 0.0, 5.4, 4.2),
    Gate::dive_gate(32.0, 13.5, 52.0, 90.0, 6.5),
    Gate::box_gate(46.0, 0.0, -8.0, 180.0, 5.4, 4.2),
    Gate::box_gate(-38.0, 3.2, 26.0, 270.0, 5.4, 4.2),
    Gate::box_gate(-28.0, 0.0, -32.0, 155.0, 5.4, 4.2),
];

static BANDO_STRUCTURES: [Structure; 44] = [
    // Main bando hall left & right walls (y = 0..12.0; right wall anchored at x=11..14, z=24..64)
    Structure::aabb(-14.0, 0.0, 24.0, -11.0, 12.0, 64.0, StructureColor::Concrete),
    Structure::aabb(11.0, 0.0, 24.0, 14.0, 12.0, 64.0, StructureColor::Concrete),
    // Roof beams resting cleanly on top of the hall walls (y = 12.0..14.0, huge powerloop gap in middle!)
    Structure::aabb(-14.0, 12.0, 24.0, 14.0, 14.0, 30.0, StructureColor::Concrete),
    Structure::aabb(-14.0, 12.0, 58.0, 14.0, 14.0, 64.0, StructureColor::Concrete),

    // Concrete jersey barriers & wooden crates framing the hall entrance
    Structure::aabb(-10.0, 0.0, 10.0, -5.0, 1.3, 11.4, StructureColor::Concrete),
    Structure::aabb(5.0, 0.0, 10.0, 10.0, 1.3, 11.4, StructureColor::Concrete),
    Structure::aabb(-9.5, 0.0, 34.0, -7.2, 1.8, 36.5, StructureColor::Wood),
    Structure::aabb(7.2, 0.0, 48.0, 9.5, 2.0, 50.5, StructureColor::Wood),
    Structure::aabb(7.4, 2.0, 48.2, 9.3, 3.5, 50.3, StructureColor::Wood),

    // Tall concrete smokestack beside the dive gate (30m, 7.75m east of dive gate edge)
    Structure::aabb(43.0, 0.0, 49.0, 47.5, 30.0, 53.5, StructureColor::Concrete),

    // Steel powerloop gantry in the east yard (between dive gate & Gate 3)
    Structure::aabb(24.0, 0.0, 20.0, 26.2, 9.0, 22.2, StructureColor::Steel),
    Structure::aabb(38.0, 0.0, 20.0, 40.2, 9.0, 22.2, StructureColor::Steel),
    Structure::aabb(23.5, 9.0, 19.8, 40.7, 10.8, 22.4, StructureColor::Steel),

    // East yard concrete ruin wall, jersey barriers & stacked wooden pallets
    Structure::aabb(34.0, 0.0, -28.0, 37.5, 10.5, -14.0, StructureColor::Concrete),
    Structure::aabb(56.0, 0.0, 8.0, 60.0, 19.0, 12.0, StructureColor::Wood),
    Structure::aabb(48.0, 0.0, 24.0, 56.0, 1.4, 25.2, StructureColor::Concrete),
    Structure::aabb(26.0, 0.0, 4.0, 28.8, 1.6, 6.5, StructureColor::Wood),
    Structure::aabb(26.2, 1.6, 4.2, 28.6, 3.0, 6.3, StructureColor::Hay),

    // Overgrown courtyard trees (east & northeast ruins)
    Structure::aabb(24.0, 0.0, 34.0, 25.0, 4.4, 35.0, StructureColor::DarkWood),
    Structure::aabb(21.5, 4.4, 31.5, 27.5, 8.2, 37.5, StructureColor::Foliage),
    Structure::aabb(52.0, 0.0, 36.0, 53.1, 4.8, 37.1, StructureColor::DarkWood),
    Structure::aabb(49.2, 4.8, 33.2, 55.9, 9.2, 39.9, StructureColor::Foliage),
    Structure::aabb(24.0, 0.0, -24.0, 25.0, 4.2, -23.0, StructureColor::DarkWood),
    Structure::aabb(21.6, 4.2, -26.4, 27.4, 7.8, -20.6, StructureColor::Foliage),

    // West compound slalom steel pillars + chain-link/wood perimeter barricade
    Structure::aabb(-32.0, 0.0, 8.0, -29.2, 14.0, 10.8, StructureColor::Steel),
    Structure::aabb(-48.0, 0.0, 42.0, -45.2, 15.0, 44.8, StructureColor::Steel),
    Structure::aabb(-26.0, 0.0, 44.0, -23.5, 11.0, 46.5, StructureColor::Concrete),
    Structure::aabb(-50.5, 0.0, 2.0, -50.0, 1.6, 22.0, StructureColor::DarkWood),
    Structure::aabb(-28.0, 0.0, -10.0, -20.0, 1.4, -8.8, StructureColor::Concrete),

    // Overgrown west courtyard trees
    Structure::aabb(-36.0, 0.0, 46.0, -35.0, 4.4, 47.0, StructureColor::DarkWood),
    Structure::aabb(-38.5, 4.4, 43.5, -32.5, 8.2, 49.5, StructureColor::Foliage),
    Structure::aabb(-46.0, 0.0, -16.0, -45.0, 4.6, -15.0, StructureColor::DarkWood),
    Structure::aabb(-48.6, 4.6, -18.6, -42.4, 8.8, -12.4, StructureColor::Foliage),

    // South ruin outposts, low walls, crates & hay bales
    Structure::aabb(-14.0, 0.0, -48.0, -9.5, 13.0, -43.5, StructureColor::Concrete),
    Structure::aabb(14.0, 0.0, -46.0, 18.0, 10.5, -42.0, StructureColor::Steel),
    Structure::aabb(-8.0, 0.0, -36.0, 6.0, 1.5, -34.6, StructureColor::Concrete),
    Structure::aabb(8.0, 0.0, -22.0, 10.8, 1.4, -19.8, StructureColor::Hay),
    Structure::aabb(11.0, 0.0, -22.0, 13.8, 1.4, -19.8, StructureColor::Hay),
    Structure::aabb(-16.0, 0.0, -18.0, -13.2, 1.6, -15.5, StructureColor::Wood),

    // North crane pylon, fence & trees behind bando hall
    Structure::aabb(-14.0, 0.0, 78.0, -10.0, 18.5, 82.0, StructureColor::RedWhite),
    Structure::aabb(6.0, 0.0, 74.0, 22.0, 1.4, 74.6, StructureColor::DarkWood),
    Structure::aabb(12.0, 0.0, 80.0, 13.1, 4.8, 81.1, StructureColor::DarkWood),
    Structure::aabb(9.2, 4.8, 77.2, 15.9, 9.2, 83.9, StructureColor::Foliage),
    Structure::aabb(-26.0, 0.0, 66.0, -23.2, 1.6, 68.5, StructureColor::Wood),
];

// ---------------------------------------------------------------------------
// Track 4: Whoop PVC (tight 10-gate tinywhoop PVC pipe racetrack)
// ---------------------------------------------------------------------------
static WHOOP_PVC_GATES: [Gate; 10] = [
    Gate::box_gate(0.0, 0.0, 14.0, 0.0, 3.6, 2.8),
    Gate::box_gate(8.0, 0.0, 38.0, 42.0, 3.6, 2.8),
    Gate::box_gate(26.0, 3.6, 40.0, 108.0, 3.6, 2.8),
    Gate::box_gate(32.0, 0.0, 18.0, 180.0, 3.6, 2.8),
    Gate::box_gate(26.0, 3.0, -4.0, 205.0, 3.6, 2.8),
    Gate::dive_gate(16.0, 6.2, -22.0, 240.0, 4.6),
    Gate::box_gate(-4.0, 0.0, -32.0, 275.0, 3.6, 2.8),
    Gate::box_gate(-24.0, 0.0, -28.0, 335.0, 3.6, 2.8),
    Gate::box_gate(-22.0, 2.2, -12.0, 32.0, 3.6, 2.8),
    Gate::box_gate(-8.0, 0.0, -2.0, 28.0, 3.6, 2.8),
];

static WHOOP_PVC_STRUCTURES: [Structure; 86] = [
    // Start/Finish PVC Arch Gantry (z = 7.0, wide opening x = -5.40..+5.40, y = 0..4.80)
    Structure::aabb(-5.50, 0.0, 6.95, -5.40, 4.80, 7.05, StructureColor::PvcWhite),
    Structure::aabb(5.40, 0.0, 6.95, 5.50, 4.80, 7.05, StructureColor::PvcWhite),
    Structure::aabb(-5.66, 0.0, 6.60, -5.50, 0.14, 7.40, StructureColor::PlasticBlue),
    Structure::aabb(5.50, 0.0, 6.60, 5.66, 0.14, 7.40, StructureColor::PlasticBlue),
    Structure::aabb(-5.50, 4.80, 6.95, 5.50, 4.90, 7.05, StructureColor::PvcWhite),
    Structure::aabb(-5.40, 4.90, 6.96, 5.40, 5.55, 7.04, StructureColor::PlasticYellow),

    // 3-Rib PVC Speed Tunnel along north straight (z = 20.0, 24.5, 29.0; inner x = -3.10..3.10, y = 0..3.40)
    Structure::aabb(-3.19, 0.0, 19.95, -3.10, 3.40, 20.04, StructureColor::PvcWhite),
    Structure::aabb(3.10, 0.0, 19.95, 3.19, 3.40, 20.04, StructureColor::PvcWhite),
    Structure::aabb(-3.19, 3.40, 19.95, 3.19, 3.49, 20.04, StructureColor::PvcWhite),
    Structure::aabb(-2.90, 3.49, 19.93, 2.90, 3.62, 20.06, StructureColor::PlasticBlue),

    Structure::aabb(-3.19, 0.0, 24.45, -3.10, 3.40, 24.54, StructureColor::PvcWhite),
    Structure::aabb(3.10, 0.0, 24.45, 3.19, 3.40, 24.54, StructureColor::PvcWhite),
    Structure::aabb(-3.19, 3.40, 24.45, 3.19, 3.49, 24.54, StructureColor::PvcWhite),
    Structure::aabb(-2.90, 3.49, 24.43, 2.90, 3.62, 24.56, StructureColor::PlasticYellow),

    Structure::aabb(-3.19, 0.0, 28.95, -3.10, 3.40, 29.04, StructureColor::PvcWhite),
    Structure::aabb(3.10, 0.0, 28.95, 3.19, 3.40, 29.04, StructureColor::PvcWhite),
    Structure::aabb(-3.19, 3.40, 28.95, 3.19, 3.49, 29.04, StructureColor::PvcWhite),
    Structure::aabb(-2.90, 3.49, 28.93, 2.90, 3.62, 29.06, StructureColor::PlasticBlue),

    // Ground PVC tunnel base runners joining ribs cleanly (0.08m x 0.08m schedule-40 runners)
    Structure::aabb(-3.185, 0.0, 20.04, -3.105, 0.08, 24.45, StructureColor::PvcWhite),
    Structure::aabb(-3.185, 0.0, 24.54, -3.105, 0.08, 28.95, StructureColor::PvcWhite),
    Structure::aabb(3.105, 0.0, 20.04, 3.185, 0.08, 24.45, StructureColor::PvcWhite),
    Structure::aabb(3.105, 0.0, 24.54, 3.185, 0.08, 28.95, StructureColor::PvcWhite),

    // Infield Center PVC Split-S Double-Decker Frame (lower bay y=0..3.35, upper bay y=3.48..7.20)
    Structure::aabb(10.00, 0.0, 14.13, 10.10, 7.20, 14.23, StructureColor::PvcWhite),
    Structure::aabb(16.90, 0.0, 14.13, 17.00, 7.20, 14.23, StructureColor::PvcWhite),
    Structure::aabb(10.10, 3.35, 14.115, 16.90, 3.48, 14.245, StructureColor::PlasticYellow),
    Structure::aabb(10.00, 7.20, 14.13, 17.00, 7.30, 14.23, StructureColor::PvcWhite),
    Structure::aabb(10.30, 7.30, 14.14, 16.70, 7.65, 14.22, StructureColor::RedWhite),

    // Northeast PVC corner apex pole, raised PVC perimeter hurdle rail & flag tower
    Structure::aabb(17.955, 0.0, 29.955, 18.045, 4.40, 30.045, StructureColor::PvcWhite),
    Structure::aabb(17.93, 4.40, 29.93, 18.07, 6.00, 30.07, StructureColor::PlasticYellow),
    Structure::aabb(12.00, 0.0, 45.64, 12.09, 0.85, 45.73, StructureColor::PvcWhite),
    Structure::aabb(19.30, 0.0, 45.64, 19.39, 0.85, 45.73, StructureColor::PvcWhite),
    Structure::aabb(26.60, 0.0, 45.64, 26.69, 0.85, 45.73, StructureColor::PvcWhite),
    Structure::aabb(33.91, 0.0, 45.64, 34.00, 0.85, 45.73, StructureColor::PvcWhite),
    Structure::aabb(12.00, 0.85, 45.64, 34.00, 0.94, 45.73, StructureColor::PvcWhite),
    Structure::aabb(14.00, 0.94, 45.62, 32.00, 1.10, 45.75, StructureColor::PlasticBlue),
    Structure::aabb(34.70, 0.0, 36.20, 34.81, 8.00, 36.31, StructureColor::PvcWhite),
    Structure::aabb(34.68, 8.00, 36.18, 34.83, 10.20, 36.33, StructureColor::RedWhite),

    // East PVC Slalom Arch & staggered pool-noodle slalom poles (between Gate 3 -> Gate 4)
    Structure::aabb(24.30, 0.0, 7.45, 24.40, 5.20, 7.55, StructureColor::PvcWhite),
    Structure::aabb(33.60, 0.0, 7.45, 33.70, 5.20, 7.55, StructureColor::PvcWhite),
    Structure::aabb(24.30, 5.20, 7.45, 33.70, 5.30, 7.55, StructureColor::PvcWhite),
    Structure::aabb(24.80, 5.30, 7.46, 33.20, 5.62, 7.54, StructureColor::PlasticYellow),
    Structure::aabb(21.955, 0.0, 12.955, 22.045, 3.80, 13.045, StructureColor::PvcWhite),
    Structure::aabb(21.93, 3.80, 12.93, 22.07, 5.20, 13.07, StructureColor::PlasticBlue),
    Structure::aabb(35.955, 0.0, 0.955, 36.045, 4.00, 1.045, StructureColor::PvcWhite),
    Structure::aabb(35.93, 4.00, 0.93, 36.07, 5.40, 1.07, StructureColor::PlasticYellow),

    // Southeast Open-Frame PVC Dive Cage Tower beside Dive Gate 5 (hollow inside!)
    Structure::aabb(22.50, 0.0, -25.00, 22.60, 10.80, -24.90, StructureColor::PvcWhite),
    Structure::aabb(27.40, 0.0, -25.00, 27.50, 10.80, -24.90, StructureColor::PvcWhite),
    Structure::aabb(22.50, 0.0, -20.10, 22.60, 10.80, -20.00, StructureColor::PvcWhite),
    Structure::aabb(27.40, 0.0, -20.10, 27.50, 10.80, -20.00, StructureColor::PvcWhite),
    Structure::aabb(22.60, 5.00, -25.01, 27.40, 5.12, -24.89, StructureColor::PlasticBlue),
    Structure::aabb(22.60, 5.00, -20.11, 27.40, 5.12, -19.99, StructureColor::PlasticBlue),
    Structure::aabb(22.49, 5.00, -24.90, 22.60, 5.12, -20.10, StructureColor::PlasticBlue),
    Structure::aabb(27.40, 5.00, -24.90, 27.51, 5.12, -20.10, StructureColor::PlasticBlue),
    Structure::aabb(22.49, 10.80, -25.01, 27.51, 10.94, -24.89, StructureColor::PlasticYellow),
    Structure::aabb(22.49, 10.80, -20.11, 27.51, 10.94, -19.99, StructureColor::PlasticYellow),
    Structure::aabb(22.49, 10.80, -24.89, 22.61, 10.94, -20.11, StructureColor::PlasticYellow),
    Structure::aabb(27.39, 10.80, -24.89, 27.51, 10.94, -20.11, StructureColor::PlasticYellow),

    // South PVC Over-Under Hurdle Arch & raised PVC perimeter barrier rail (Gate 5 -> Gate 6)
    Structure::aabb(5.95, 0.0, -31.80, 6.05, 4.40, -31.70, StructureColor::PvcWhite),
    Structure::aabb(5.95, 0.0, -24.30, 6.05, 4.40, -24.20, StructureColor::PvcWhite),
    Structure::aabb(5.95, 4.40, -31.80, 6.05, 4.50, -24.20, StructureColor::PvcWhite),
    Structure::aabb(5.96, 4.50, -31.20, 6.04, 4.82, -24.80, StructureColor::PlasticBlue),
    Structure::aabb(-20.00, 0.0, -37.06, -19.91, 0.85, -36.97, StructureColor::PvcWhite),
    Structure::aabb(-9.50, 0.0, -37.06, -9.41, 0.85, -36.97, StructureColor::PvcWhite),
    Structure::aabb(1.50, 0.0, -37.06, 1.59, 0.85, -36.97, StructureColor::PvcWhite),
    Structure::aabb(11.91, 0.0, -37.06, 12.00, 0.85, -36.97, StructureColor::PvcWhite),
    Structure::aabb(-20.00, 0.85, -37.06, 12.00, 0.94, -36.97, StructureColor::PvcWhite),
    Structure::aabb(-18.00, 0.94, -37.08, 10.00, 1.10, -36.95, StructureColor::RedWhite),

    // West 3-Tier PVC Powerloop Ladder & Sweeper Arch (Gate 7 -> Gate 8)
    Structure::aabb(-31.87, 0.0, -12.00, -31.77, 8.20, -11.90, StructureColor::PvcWhite),
    Structure::aabb(-31.87, 0.0, -4.10, -31.77, 8.20, -4.00, StructureColor::PvcWhite),
    Structure::aabb(-31.88, 2.60, -11.90, -31.76, 2.72, -4.10, StructureColor::PlasticBlue),
    Structure::aabb(-31.88, 5.40, -11.90, -31.76, 5.52, -4.10, StructureColor::PlasticYellow),
    Structure::aabb(-31.87, 8.20, -12.00, -31.77, 8.30, -4.00, StructureColor::PvcWhite),
    Structure::aabb(-27.30, 0.0, -20.05, -27.20, 5.20, -19.95, StructureColor::PvcWhite),
    Structure::aabb(-19.20, 0.0, -20.05, -19.10, 5.20, -19.95, StructureColor::PvcWhite),
    Structure::aabb(-27.30, 5.20, -20.05, -19.10, 5.30, -19.95, StructureColor::PvcWhite),
    Structure::aabb(-26.80, 5.30, -20.04, -19.60, 5.62, -19.96, StructureColor::RedWhite),

    // Pilot Pit Canopy (slim 0.08m PVC legs + Red/White awning + Lipo bench) & 4 Corner Arena Truss Masts
    Structure::aabb(-17.00, 0.0, 12.00, -16.92, 3.20, 12.08, StructureColor::PvcWhite),
    Structure::aabb(-11.08, 0.0, 12.00, -11.00, 3.20, 12.08, StructureColor::PvcWhite),
    Structure::aabb(-17.00, 0.0, 17.92, -16.92, 3.20, 18.00, StructureColor::PvcWhite),
    Structure::aabb(-11.08, 0.0, 17.92, -11.00, 3.20, 18.00, StructureColor::PvcWhite),
    Structure::aabb(-17.12, 3.20, 11.88, -10.88, 3.36, 18.12, StructureColor::RedWhite),
    Structure::aabb(-15.5, 0.0, 14.0, -12.5, 1.05, 16.0, StructureColor::Wood),
    Structure::aabb(-36.0, 0.0, 40.0, -34.4, 15.0, 41.6, StructureColor::Steel),
    Structure::aabb(38.0, 0.0, 46.0, 39.6, 15.0, 47.6, StructureColor::Steel),
    Structure::aabb(36.0, 0.0, -34.0, 37.6, 15.0, -32.4, StructureColor::Steel),
    Structure::aabb(-36.0, 0.0, -36.0, -34.4, 15.0, -34.4, StructureColor::Steel),
];

// ---------------------------------------------------------------------------
// Track 5: Playground (freestyle park: play fort, slides, swings & monkey bars)
// ---------------------------------------------------------------------------
static PLAYGROUND_GATES: [Gate; 8] = [
    Gate::box_gate(0.0, 0.0, 14.0, 0.0, 4.8, 3.6),
    Gate::box_gate(0.0, 0.0, 44.0, 18.0, 4.8, 3.6),
    Gate::box_gate(24.0, 2.2, 50.0, 95.0, 4.8, 3.6),
    Gate::box_gate(36.0, 0.0, 22.0, 178.0, 4.8, 3.6),
    Gate::box_gate(20.0, 2.6, -4.0, 200.0, 4.8, 3.6),
    Gate::box_gate(2.0, 0.0, -28.0, 270.0, 4.8, 3.6),
    Gate::box_gate(-28.0, 1.6, -18.0, 330.0, 4.8, 3.6),
    Gate::box_gate(-14.0, 0.0, -2.0, 38.0, 4.8, 3.6),
];

static PLAYGROUND_STRUCTURES: [Structure; 136] = [
    // Centerpiece Timber Play Fort — West Tower (open ground bay y=0..3.2 + upper window y=3.65..6.4)
    Structure::aabb(-10.0, 0.0, 26.0, -9.5, 3.2, 26.5, StructureColor::DarkWood),
    Structure::aabb(-4.5, 0.0, 26.0, -4.0, 3.2, 26.5, StructureColor::DarkWood),
    Structure::aabb(-10.0, 0.0, 31.5, -9.5, 3.2, 32.0, StructureColor::DarkWood),
    Structure::aabb(-4.5, 0.0, 31.5, -4.0, 3.2, 32.0, StructureColor::DarkWood),
    Structure::aabb(-10.2, 3.2, 25.8, -3.8, 3.65, 32.2, StructureColor::Wood),
    Structure::aabb(-10.0, 3.65, 26.0, -9.5, 6.4, 26.5, StructureColor::DarkWood),
    Structure::aabb(-4.5, 3.65, 26.0, -4.0, 6.4, 26.5, StructureColor::DarkWood),
    Structure::aabb(-10.0, 3.65, 31.5, -9.5, 6.4, 32.0, StructureColor::DarkWood),
    Structure::aabb(-4.5, 3.65, 31.5, -4.0, 6.4, 32.0, StructureColor::DarkWood),
    Structure::aabb(-10.5, 6.4, 25.5, -3.5, 7.2, 32.5, StructureColor::RedWhite),
    Structure::aabb(-9.4, 7.2, 26.6, -4.6, 8.1, 31.4, StructureColor::RedWhite),

    // Centerpiece Timber Play Fort — East Lookout Tower (taller! open ground y=0..4.0 + upper y=4.45..7.6)
    Structure::aabb(4.0, 0.0, 26.0, 4.5, 4.0, 26.5, StructureColor::DarkWood),
    Structure::aabb(9.5, 0.0, 26.0, 10.0, 4.0, 26.5, StructureColor::DarkWood),
    Structure::aabb(4.0, 0.0, 31.5, 4.5, 4.0, 32.0, StructureColor::DarkWood),
    Structure::aabb(9.5, 0.0, 31.5, 10.0, 4.0, 32.0, StructureColor::DarkWood),
    Structure::aabb(3.8, 4.0, 25.8, 10.2, 4.45, 32.2, StructureColor::Wood),
    Structure::aabb(4.0, 4.45, 26.0, 4.5, 7.6, 26.5, StructureColor::DarkWood),
    Structure::aabb(9.5, 4.45, 26.0, 10.0, 7.6, 26.5, StructureColor::DarkWood),
    Structure::aabb(4.0, 4.45, 31.5, 4.5, 7.6, 32.0, StructureColor::DarkWood),
    Structure::aabb(9.5, 4.45, 31.5, 10.0, 7.6, 32.0, StructureColor::DarkWood),
    Structure::aabb(3.5, 7.6, 25.5, 10.5, 8.5, 32.5, StructureColor::PlasticBlue),
    Structure::aabb(4.8, 8.5, 26.8, 9.2, 9.5, 31.2, StructureColor::PlasticBlue),

    // Skybridge connecting West & East Towers (deck overlaps both tower deck faces cleanly)
    Structure::aabb(-3.8, 3.45, 27.6, 3.8, 4.15, 30.4, StructureColor::Wood),
    Structure::aabb(-3.8, 4.15, 27.6, 3.8, 4.80, 27.9, StructureColor::PlasticYellow),
    Structure::aabb(-3.8, 4.15, 30.1, 3.8, 4.80, 30.4, StructureColor::PlasticYellow),

    // Stepped Blue Playground Slide off West Tower (4 face-joined steps anchored to ground + post)
    Structure::aabb(-12.4, 2.65, 28.1, -10.2, 3.50, 29.9, StructureColor::PlasticBlue),
    Structure::aabb(-14.6, 1.75, 28.1, -12.4, 3.00, 29.9, StructureColor::PlasticBlue),
    Structure::aabb(-16.8, 0.85, 28.1, -14.6, 2.10, 29.9, StructureColor::PlasticBlue),
    Structure::aabb(-18.6, 0.0, 28.1, -16.8, 1.20, 29.9, StructureColor::PlasticBlue),
    Structure::aabb(-13.7, 0.0, 28.8, -13.3, 1.75, 29.2, StructureColor::Steel),

    // Stepped Yellow Wave Slide off East Tower (4 face-joined steps anchored to ground + post)
    Structure::aabb(10.2, 3.20, 28.1, 12.6, 4.35, 29.9, StructureColor::PlasticYellow),
    Structure::aabb(12.6, 2.10, 28.1, 15.0, 3.60, 29.9, StructureColor::PlasticYellow),
    Structure::aabb(15.0, 1.00, 28.1, 17.4, 2.50, 29.9, StructureColor::PlasticYellow),
    Structure::aabb(17.4, 0.0, 28.1, 19.2, 1.40, 29.9, StructureColor::PlasticYellow),
    Structure::aabb(13.6, 0.0, 28.8, 14.0, 2.10, 29.2, StructureColor::Steel),

    // West Tower Back Access Steps (4 face-joined timber stairs anchored to ground + support legs)
    Structure::aabb(-8.2, 0.0, 34.6, -5.8, 0.90, 35.4, StructureColor::Wood),
    Structure::aabb(-8.2, 0.60, 33.8, -5.8, 1.75, 34.6, StructureColor::Wood),
    Structure::aabb(-8.2, 1.45, 33.0, -5.8, 2.60, 33.8, StructureColor::Wood),
    Structure::aabb(-8.2, 2.30, 32.2, -5.8, 3.45, 33.0, StructureColor::Wood),
    Structure::aabb(-8.2, 0.0, 32.4, -7.85, 2.30, 32.8, StructureColor::DarkWood),
    Structure::aabb(-6.15, 0.0, 32.4, -5.8, 2.30, 32.8, StructureColor::DarkWood),

    // Giant Swing Set (2 outer swings with twin chains + center hollow 1.56m x 1.56m fly-through Tire Swing!)
    Structure::aabb(-34.0, 0.0, 15.75, -33.5, 6.2, 16.25, StructureColor::RedWhite),
    Structure::aabb(-18.5, 0.0, 15.75, -18.0, 6.2, 16.25, StructureColor::RedWhite),
    Structure::aabb(-34.2, 6.2, 15.7, -17.8, 6.65, 16.3, StructureColor::Steel),
    Structure::aabb(-30.52, 1.85, 15.92, -30.36, 6.2, 16.08, StructureColor::Steel),
    Structure::aabb(-29.14, 1.85, 15.92, -28.98, 6.2, 16.08, StructureColor::Steel),
    Structure::aabb(-30.6, 1.5, 15.5, -28.9, 1.85, 16.5, StructureColor::PlasticYellow),
    Structure::aabb(-26.08, 3.40, 15.92, -25.92, 6.20, 16.08, StructureColor::Steel),
    Structure::aabb(-27.00, 3.18, 15.82, -25.00, 3.40, 16.18, StructureColor::PlasticBlue),
    Structure::aabb(-27.00, 1.40, 15.82, -25.00, 1.62, 16.18, StructureColor::PlasticBlue),
    Structure::aabb(-27.00, 1.62, 15.82, -26.78, 3.18, 16.18, StructureColor::PlasticBlue),
    Structure::aabb(-25.22, 1.62, 15.82, -25.00, 3.18, 16.18, StructureColor::PlasticBlue),
    Structure::aabb(-22.92, 1.85, 15.92, -22.76, 6.2, 16.08, StructureColor::Steel),
    Structure::aabb(-21.64, 1.85, 15.92, -21.48, 6.2, 16.08, StructureColor::Steel),
    Structure::aabb(-23.0, 1.5, 15.5, -21.4, 1.85, 16.5, StructureColor::PlasticYellow),

    // Overhead Monkey Bars / Jungle Tunnel (fly through tunnel or weave between rungs!)
    Structure::aabb(18.0, 0.0, 10.0, 18.36, 4.5, 10.36, StructureColor::Steel),
    Structure::aabb(29.64, 0.0, 10.0, 30.0, 4.5, 10.36, StructureColor::Steel),
    Structure::aabb(18.0, 0.0, 13.64, 18.36, 4.5, 14.0, StructureColor::Steel),
    Structure::aabb(29.64, 0.0, 13.64, 30.0, 4.5, 14.0, StructureColor::Steel),
    Structure::aabb(18.0, 4.5, 10.0, 30.0, 4.88, 10.36, StructureColor::PlasticYellow),
    Structure::aabb(18.0, 4.5, 13.64, 30.0, 4.88, 14.0, StructureColor::PlasticYellow),
    Structure::aabb(20.2, 4.52, 10.36, 20.52, 4.84, 13.64, StructureColor::PlasticBlue),
    Structure::aabb(22.7, 4.52, 10.36, 23.02, 4.84, 13.64, StructureColor::PlasticBlue),
    Structure::aabb(25.2, 4.52, 10.36, 25.52, 4.84, 13.64, StructureColor::PlasticBlue),
    Structure::aabb(27.7, 4.52, 10.36, 28.02, 4.84, 13.64, StructureColor::PlasticBlue),

    // Northeast Open Climber Jungle Cube (multi-axis gap frame!)
    Structure::aabb(18.0, 0.0, 36.0, 18.4, 5.4, 36.4, StructureColor::PlasticBlue),
    Structure::aabb(23.6, 0.0, 36.0, 24.0, 5.4, 36.4, StructureColor::PlasticBlue),
    Structure::aabb(18.0, 0.0, 40.6, 18.4, 5.4, 41.0, StructureColor::PlasticBlue),
    Structure::aabb(23.6, 0.0, 40.6, 24.0, 5.4, 41.0, StructureColor::PlasticBlue),
    Structure::aabb(18.0, 5.4, 36.0, 24.0, 5.8, 36.4, StructureColor::PlasticYellow),
    Structure::aabb(18.0, 5.4, 40.6, 24.0, 5.8, 41.0, StructureColor::PlasticYellow),
    Structure::aabb(18.0, 5.4, 36.4, 18.4, 5.8, 40.6, StructureColor::PlasticYellow),
    Structure::aabb(23.6, 5.4, 36.4, 24.0, 5.8, 40.6, StructureColor::PlasticYellow),

    // Basketball Half-Court Stanchion, White Backboard, Diveable Hollow 4-Bar Rim & Court Curb
    Structure::aabb(28.80, 0.0, -15.30, 29.35, 6.50, -14.75, StructureColor::Steel),
    Structure::aabb(28.35, 4.75, -17.10, 28.80, 7.30, -12.90, StructureColor::PvcWhite),
    Structure::aabb(28.23, 5.10, -15.87, 28.35, 5.24, -14.13, StructureColor::RedWhite),
    Structure::aabb(26.61, 5.10, -15.87, 26.73, 5.24, -14.13, StructureColor::RedWhite),
    Structure::aabb(26.73, 5.10, -15.87, 28.23, 5.24, -15.75, StructureColor::RedWhite),
    Structure::aabb(26.73, 5.10, -14.25, 28.23, 5.24, -14.13, StructureColor::RedWhite),
    Structure::aabb(31.0, 0.0, -23.0, 32.0, 0.45, -7.0, StructureColor::Concrete),

    // Giant Seesaw (Teeter-Totter)
    Structure::aabb(-18.4, 0.0, -17.3, -17.6, 1.4, -16.7, StructureColor::Steel),
    Structure::aabb(-23.2, 1.4, -17.4, -12.8, 1.75, -16.6, StructureColor::PlasticYellow),
    Structure::aabb(-23.0, 1.75, -17.45, -21.8, 2.2, -16.55, StructureColor::RedWhite),
    Structure::aabb(-14.2, 1.75, -17.45, -13.0, 2.2, -16.55, StructureColor::RedWhite),

    // Wooden Sandbox & Blue Crawl-Through Tunnel Arch
    Structure::aabb(-6.0, 0.0, -21.5, 6.0, 0.65, -20.9, StructureColor::Wood),
    Structure::aabb(-6.0, 0.0, -15.1, 6.0, 0.65, -14.5, StructureColor::Wood),
    Structure::aabb(-6.0, 0.0, -20.9, -5.4, 0.65, -15.1, StructureColor::Wood),
    Structure::aabb(5.4, 0.0, -20.9, 6.0, 0.65, -15.1, StructureColor::Wood),
    Structure::aabb(-2.6, 0.0, -19.2, -2.2, 2.6, -16.8, StructureColor::PlasticBlue),
    Structure::aabb(2.2, 0.0, -19.2, 2.6, 2.6, -16.8, StructureColor::PlasticBlue),
    Structure::aabb(-2.6, 2.6, -19.2, 2.6, 3.0, -16.8, StructureColor::PlasticBlue),

    // Open-Sided Park Picnic Pavilion / Gazebo & Picnic Table
    Structure::aabb(-34.0, 0.0, 36.0, -33.4, 4.5, 36.6, StructureColor::DarkWood),
    Structure::aabb(-24.6, 0.0, 36.0, -24.0, 4.5, 36.6, StructureColor::DarkWood),
    Structure::aabb(-34.0, 0.0, 43.4, -33.4, 4.5, 44.0, StructureColor::DarkWood),
    Structure::aabb(-24.6, 0.0, 43.4, -24.0, 4.5, 44.0, StructureColor::DarkWood),
    Structure::aabb(-34.6, 4.5, 35.4, -23.4, 5.6, 44.6, StructureColor::RedWhite),
    Structure::aabb(-31.0, 0.0, 39.0, -27.0, 1.05, 41.0, StructureColor::Wood),

    // Tall Steel Park Flagpole (classic trippy-spin / orbit obstacle!)
    Structure::aabb(-19.25, 0.0, 1.75, -18.75, 15.0, 2.25, StructureColor::Steel),
    Structure::aabb(-18.75, 13.0, 1.85, -16.0, 14.8, 2.15, StructureColor::RedWhite),

    // 3-Arch Rainbow Tunnel Slalom in East-Infield Lawn (2.88m x 2.55m portals at z = -2.0, -5.5, -9.0)
    Structure::aabb(9.64, 0.0, -2.22, 9.96, 2.55, -1.78, StructureColor::RedWhite),
    Structure::aabb(12.84, 0.0, -2.22, 13.16, 2.55, -1.78, StructureColor::RedWhite),
    Structure::aabb(9.64, 2.55, -2.22, 13.16, 2.87, -1.78, StructureColor::RedWhite),
    Structure::aabb(9.64, 0.0, -5.72, 9.96, 2.55, -5.28, StructureColor::PlasticYellow),
    Structure::aabb(12.84, 0.0, -5.72, 13.16, 2.55, -5.28, StructureColor::PlasticYellow),
    Structure::aabb(9.64, 2.55, -5.72, 13.16, 2.87, -5.28, StructureColor::PlasticYellow),
    Structure::aabb(9.64, 0.0, -9.22, 9.96, 2.55, -8.78, StructureColor::PlasticBlue),
    Structure::aabb(12.84, 0.0, -9.22, 13.16, 2.55, -8.78, StructureColor::PlasticBlue),
    Structure::aabb(9.64, 2.55, -9.22, 13.16, 2.87, -8.78, StructureColor::PlasticBlue),

    // Double-Deck Timber & Plastic Lookout Climbing Arch on West Lawn (aligned with Tire Swing!)
    Structure::aabb(-29.20, 0.0, 3.80, -28.75, 2.55, 4.25, StructureColor::DarkWood),
    Structure::aabb(-23.25, 0.0, 3.80, -22.80, 2.55, 4.25, StructureColor::DarkWood),
    Structure::aabb(-29.20, 0.0, 5.75, -28.75, 2.55, 6.20, StructureColor::DarkWood),
    Structure::aabb(-23.25, 0.0, 5.75, -22.80, 2.55, 6.20, StructureColor::DarkWood),
    Structure::aabb(-29.35, 2.55, 3.65, -22.65, 2.90, 6.35, StructureColor::Wood),
    Structure::aabb(-29.15, 2.90, 3.80, -28.75, 5.20, 4.20, StructureColor::PlasticBlue),
    Structure::aabb(-23.25, 2.90, 3.80, -22.85, 5.20, 4.20, StructureColor::PlasticBlue),
    Structure::aabb(-29.15, 2.90, 5.80, -28.75, 5.20, 6.20, StructureColor::PlasticBlue),
    Structure::aabb(-23.25, 2.90, 5.80, -22.85, 5.20, 6.20, StructureColor::PlasticBlue),
    Structure::aabb(-29.45, 5.20, 3.55, -22.55, 5.65, 6.45, StructureColor::PlasticYellow),

    // North-Lawn Opposing Streetball Hoop (diveable 1.50m x 1.50m hollow 4-bar rim!)
    Structure::aabb(-8.80, 0.0, 54.45, -8.25, 6.50, 55.00, StructureColor::Steel),
    Structure::aabb(-10.60, 4.75, 54.00, -6.40, 7.30, 54.45, StructureColor::PvcWhite),
    Structure::aabb(-9.37, 5.10, 53.88, -7.63, 5.24, 54.00, StructureColor::RedWhite),
    Structure::aabb(-9.37, 5.10, 52.26, -7.63, 5.24, 52.38, StructureColor::RedWhite),
    Structure::aabb(-9.37, 5.10, 52.38, -9.25, 5.24, 53.88, StructureColor::RedWhite),
    Structure::aabb(-7.75, 5.10, 52.38, -7.63, 5.24, 53.88, StructureColor::RedWhite),

    // 5 Lush Park Shade Trees (trunks + elevated canopies to dive & weave under!)
    Structure::aabb(-18.0, 0.0, 50.0, -17.0, 4.6, 51.0, StructureColor::DarkWood),
    Structure::aabb(-20.8, 4.6, 47.2, -14.2, 8.8, 53.8, StructureColor::Foliage),
    Structure::aabb(36.0, 0.0, 44.0, 37.0, 4.8, 45.0, StructureColor::DarkWood),
    Structure::aabb(33.2, 4.8, 41.2, 39.8, 9.2, 47.8, StructureColor::Foliage),
    Structure::aabb(44.0, 0.0, 4.0, 45.0, 4.4, 5.0, StructureColor::DarkWood),
    Structure::aabb(41.4, 4.4, 1.4, 47.6, 8.4, 7.6, StructureColor::Foliage),
    Structure::aabb(24.0, 0.0, -34.0, 25.0, 4.6, -33.0, StructureColor::DarkWood),
    Structure::aabb(21.2, 4.6, -36.8, 27.8, 8.8, -30.2, StructureColor::Foliage),
    Structure::aabb(-38.0, 0.0, -4.0, -37.0, 4.5, -3.0, StructureColor::DarkWood),
    Structure::aabb(-40.6, 4.5, -6.6, -34.4, 8.6, -0.4, StructureColor::Foliage),

    // Wooden park perimeter fence segments
    Structure::aabb(-12.0, 0.0, 56.0, 14.0, 1.35, 56.4, StructureColor::DarkWood),
    Structure::aabb(-18.0, 0.0, -36.4, 14.0, 1.35, -36.0, StructureColor::DarkWood),
];

// ---------------------------------------------------------------------------
// Track 6: Trippy Spin (4-tier practice map: Beginner, Intermediate, Advanced, Pro)
// ---------------------------------------------------------------------------
static TRIPPY_GATES: [Gate; 8] = [
    Gate::box_gate(0.0, 0.0, 10.0, 0.0, 5.0, 3.8),
    Gate::box_gate(0.0, 3.5, 42.0, 0.0, 5.0, 3.8),
    Gate::dive_gate(0.0, 13.0, 60.0, 0.0, 6.0),
    Gate::box_gate(22.0, 1.5, 36.0, 135.0, 5.0, 3.8),
    Gate::box_gate(34.0, 0.0, 2.0, 180.0, 5.0, 3.8),
    Gate::box_gate(14.0, 0.0, -24.0, 255.0, 5.0, 3.8),
    Gate::box_gate(-18.0, 0.0, -16.0, 300.0, 5.0, 3.8),
    Gate::box_gate(-16.0, 2.0, 16.0, 50.0, 5.0, 3.8),
];

static TRIPPY_STRUCTURES: [Structure; 73] = [
    // Start pad wooden fences
    Structure::aabb(-8.5, 0.0, -5.0, -8.0, 1.35, 6.0, StructureColor::DarkWood),
    Structure::aabb(8.0, 0.0, -5.0, 8.5, 1.35, 6.0, StructureColor::DarkWood),

    // Section 1 — Beginner (center-north (0, 24)): wide 1.90m solo tower + 8 ground orbit ring markers (r = 8.0m)
    Structure::aabb(-1.35, 0.0, 22.65, 1.35, 0.60, 25.35, StructureColor::Concrete),
    Structure::aabb(-0.95, 0.60, 23.05, 0.95, 6.00, 24.95, StructureColor::RedWhite),
    Structure::aabb(-0.95, 6.00, 23.05, 0.95, 12.00, 24.95, StructureColor::Steel),
    Structure::aabb(-0.95, 12.00, 23.05, 0.95, 15.20, 24.95, StructureColor::RedWhite),
    Structure::aabb(-1.25, 15.20, 22.75, 1.25, 16.00, 25.25, StructureColor::PlasticYellow),
    Structure::aabb(-0.45, 0.0, 15.55, 0.45, 0.55, 16.45, StructureColor::PlasticYellow),
    Structure::aabb(-0.45, 0.0, 31.55, 0.45, 0.55, 32.45, StructureColor::PlasticYellow),
    Structure::aabb(7.55, 0.0, 23.55, 8.45, 0.55, 24.45, StructureColor::PlasticYellow),
    Structure::aabb(-8.45, 0.0, 23.55, -7.55, 0.55, 24.45, StructureColor::PlasticYellow),
    Structure::aabb(5.25, 0.0, 17.95, 6.05, 0.45, 18.75, StructureColor::PlasticBlue),
    Structure::aabb(-6.05, 0.0, 17.95, -5.25, 0.45, 18.75, StructureColor::PlasticBlue),
    Structure::aabb(5.25, 0.0, 29.25, 6.05, 0.45, 30.05, StructureColor::PlasticBlue),
    Structure::aabb(-6.05, 0.0, 29.25, -5.25, 0.45, 30.05, StructureColor::PlasticBlue),

    // Section 2 — Intermediate (east): 1.10m pole at (34, 18) + 4 reference masts (r = 9.0m)
    Structure::aabb(33.15, 0.0, 17.15, 34.85, 0.55, 18.85, StructureColor::Concrete),
    Structure::aabb(33.45, 0.55, 17.45, 34.55, 7.50, 18.55, StructureColor::PlasticBlue),
    Structure::aabb(33.45, 7.50, 17.45, 34.55, 14.50, 18.55, StructureColor::PvcWhite),
    Structure::aabb(33.25, 14.50, 17.25, 34.75, 15.20, 18.75, StructureColor::PlasticYellow),
    Structure::aabb(42.75, 0.0, 17.75, 43.25, 9.50, 18.25, StructureColor::Steel),
    Structure::aabb(24.75, 0.0, 17.75, 25.25, 9.50, 18.25, StructureColor::Steel),
    Structure::aabb(33.75, 0.0, 26.75, 34.25, 9.50, 27.25, StructureColor::Steel),
    Structure::aabb(33.75, 0.0, 8.75, 34.25, 9.50, 9.25, StructureColor::Steel),

    // Section 2 — Intermediate twin (34, -14): 0.96m pole + 4 ground bollards (r = 6.0m) for Figure-8 transitions
    Structure::aabb(33.25, 0.0, -14.75, 34.75, 0.50, -13.25, StructureColor::Concrete),
    Structure::aabb(33.52, 0.50, -14.48, 34.48, 7.20, -13.52, StructureColor::PlasticYellow),
    Structure::aabb(33.52, 7.20, -14.48, 34.48, 13.80, -13.52, StructureColor::RedWhite),
    Structure::aabb(33.30, 13.80, -14.70, 34.70, 14.50, -13.30, StructureColor::PlasticBlue),
    Structure::aabb(39.70, 0.0, -14.30, 40.30, 0.70, -13.70, StructureColor::PlasticBlue),
    Structure::aabb(27.70, 0.0, -14.30, 28.30, 0.70, -13.70, StructureColor::PlasticBlue),
    Structure::aabb(33.70, 0.0, -8.30, 34.30, 0.70, -7.70, StructureColor::PlasticBlue),
    Structure::aabb(33.70, 0.0, -20.30, 34.30, 0.70, -19.70, StructureColor::PlasticBlue),

    // Section 3 — Advanced (west (-32, 18)): slim 0.64m pole inside open-sided 13m x 13m steel/blue cage
    Structure::aabb(-32.55, 0.0, 17.45, -31.45, 0.45, 18.55, StructureColor::Concrete),
    Structure::aabb(-32.32, 0.45, 17.68, -31.68, 7.20, 18.32, StructureColor::RedWhite),
    Structure::aabb(-32.32, 7.20, 17.68, -31.68, 13.90, 18.32, StructureColor::Steel),
    Structure::aabb(-32.48, 13.90, 17.52, -31.52, 14.60, 18.48, StructureColor::PlasticYellow),
    Structure::aabb(-38.75, 0.0, 11.25, -38.25, 13.20, 11.75, StructureColor::Steel),
    Structure::aabb(-25.75, 0.0, 11.25, -25.25, 13.20, 11.75, StructureColor::Steel),
    Structure::aabb(-38.75, 0.0, 24.25, -38.25, 13.20, 24.75, StructureColor::Steel),
    Structure::aabb(-25.75, 0.0, 24.25, -25.25, 13.20, 24.75, StructureColor::Steel),
    Structure::aabb(-38.25, 12.80, 11.30, -25.75, 13.20, 11.70, StructureColor::PlasticBlue),
    Structure::aabb(-38.25, 12.80, 24.30, -25.75, 13.20, 24.70, StructureColor::PlasticBlue),
    Structure::aabb(-38.70, 12.80, 11.75, -38.30, 13.20, 24.25, StructureColor::PlasticBlue),
    Structure::aabb(-25.70, 12.80, 11.75, -25.30, 13.20, 24.25, StructureColor::PlasticBlue),

    // Section 3 — Advanced whoop corner (-30, -16): low-altitude 0.46m PVC spin pole + 4 corner posts (r = 5.5m)
    Structure::aabb(-30.45, 0.0, -16.45, -29.55, 0.35, -15.55, StructureColor::Concrete),
    Structure::aabb(-30.23, 0.35, -16.23, -29.77, 4.20, -15.77, StructureColor::PvcWhite),
    Structure::aabb(-30.23, 4.20, -16.23, -29.77, 7.60, -15.77, StructureColor::PlasticYellow),
    Structure::aabb(-30.36, 7.60, -16.36, -29.64, 8.20, -15.64, StructureColor::RedWhite),
    Structure::aabb(-35.62, 0.0, -21.62, -35.38, 4.80, -21.38, StructureColor::PvcWhite),
    Structure::aabb(-24.62, 0.0, -21.62, -24.38, 4.80, -21.38, StructureColor::PvcWhite),
    Structure::aabb(-35.62, 0.0, -10.62, -35.38, 4.80, -10.38, StructureColor::PvcWhite),
    Structure::aabb(-24.62, 0.0, -10.62, -24.38, 4.80, -10.38, StructureColor::PvcWhite),
    Structure::aabb(-35.66, 4.80, -21.66, -35.34, 5.40, -21.34, StructureColor::PlasticBlue),
    Structure::aabb(-24.66, 4.80, -21.66, -24.34, 5.40, -21.34, StructureColor::PlasticBlue),
    Structure::aabb(-35.66, 4.80, -10.66, -35.34, 5.40, -10.34, StructureColor::PlasticBlue),
    Structure::aabb(-24.66, 4.80, -10.66, -24.34, 5.40, -10.34, StructureColor::PlasticBlue),

    // Section 4 — Pro / Expert (far north): twin ultra-skinny 0.38m steel needles at (-7, 60) & (+7, 60)
    Structure::aabb(-7.42, 0.0, 59.58, -6.58, 0.45, 60.42, StructureColor::Concrete),
    Structure::aabb(-7.19, 0.45, 59.81, -6.81, 14.00, 60.19, StructureColor::Steel),
    Structure::aabb(-7.19, 14.00, 59.81, -6.81, 18.20, 60.19, StructureColor::RedWhite),
    Structure::aabb(-7.28, 18.20, 59.72, -6.72, 19.00, 60.28, StructureColor::PlasticYellow),
    Structure::aabb(6.58, 0.0, 59.58, 7.42, 0.45, 60.42, StructureColor::Concrete),
    Structure::aabb(6.81, 0.45, 59.81, 7.19, 14.00, 60.19, StructureColor::Steel),
    Structure::aabb(6.81, 14.00, 59.81, 7.19, 18.20, 60.19, StructureColor::RedWhite),
    Structure::aabb(6.72, 18.20, 59.72, 7.28, 19.00, 60.28, StructureColor::PlasticYellow),
    Structure::aabb(-17.10, 0.0, 50.90, -15.90, 14.00, 52.10, StructureColor::Concrete),
    Structure::aabb(-17.15, 14.00, 50.85, -15.85, 15.00, 52.15, StructureColor::RedWhite),
    Structure::aabb(15.90, 0.0, 50.90, 17.10, 14.00, 52.10, StructureColor::Concrete),
    Structure::aabb(15.85, 14.00, 50.85, 17.15, 15.00, 52.15, StructureColor::RedWhite),
    Structure::aabb(-17.10, 0.0, 67.90, -15.90, 14.00, 69.10, StructureColor::Concrete),
    Structure::aabb(-17.15, 14.00, 67.85, -15.85, 15.00, 69.15, StructureColor::RedWhite),
    Structure::aabb(15.90, 0.0, 67.90, 17.10, 14.00, 69.10, StructureColor::Concrete),
    Structure::aabb(15.85, 14.00, 67.85, 17.15, 15.00, 69.15, StructureColor::RedWhite),

    // South landmark tower
    Structure::aabb(-1.60, 0.0, -35.60, 1.60, 10.50, -32.40, StructureColor::Concrete),
    Structure::aabb(-1.80, 10.50, -35.80, 1.80, 12.20, -32.20, StructureColor::RedWhite),
];

pub const NUM_TRACKS: usize = 7;

pub static TRACKS: [Track; NUM_TRACKS] = [
    Track {
        name: "Meadow Loop",
        subtitle: "8 gates - farm, trees & hay",
        start_pos: Vec3::new(0.0, 0.35, 0.0),
        start_yaw: 0.0,
        gates: &MEADOW_GATES,
        structures: &MEADOW_STRUCTURES,
    },
    Track {
        name: "Figure 8",
        subtitle: "8 gates - bridge & park",
        start_pos: Vec3::new(0.0, 0.35, 0.0),
        start_yaw: 0.0,
        gates: &FIG8_GATES,
        structures: &FIG8_STRUCTURES,
    },
    Track {
        name: "Dive Tower",
        subtitle: "28m tower, grove & ranch",
        start_pos: Vec3::new(0.0, 0.35, 0.0),
        start_yaw: 0.0,
        gates: &DIVE_GATES,
        structures: &DIVE_STRUCTURES,
    },
    Track {
        name: "Bando",
        subtitle: "Ruin hall, trees & yard",
        start_pos: Vec3::new(0.0, 0.35, 0.0),
        start_yaw: 0.0,
        gates: &BANDO_GATES,
        structures: &BANDO_STRUCTURES,
    },
    Track {
        name: "Whoop PVC",
        subtitle: "10 gates - PVC hoops & slalom",
        start_pos: Vec3::new(0.0, 0.35, 0.0),
        start_yaw: 0.0,
        gates: &WHOOP_PVC_GATES,
        structures: &WHOOP_PVC_STRUCTURES,
    },
    Track {
        name: "Playground",
        subtitle: "Freestyle park - fort & swings",
        start_pos: Vec3::new(0.0, 0.35, 0.0),
        start_yaw: 0.0,
        gates: &PLAYGROUND_GATES,
        structures: &PLAYGROUND_STRUCTURES,
    },
    Track {
        name: "Trippy Spin",
        subtitle: "4 tiers: wide to pro spin",
        start_pos: Vec3::new(0.0, 0.35, 0.0),
        start_yaw: 0.0,
        gates: &TRIPPY_GATES,
        structures: &TRIPPY_STRUCTURES,
    },
];

#[cfg(test)]
mod tests {
    use super::*;

    fn point_inside_expanded(p: Vec3, s: &Structure, pad: f32) -> bool {
        p.x >= s.min.x - pad
            && p.x <= s.max.x + pad
            && p.y >= s.min.y - pad
            && p.y <= s.max.y + pad
            && p.z >= s.min.z - pad
            && p.z <= s.max.z + pad
    }

    fn aabbs_overlap_strictly(a: &Structure, b: &Structure) -> bool {
        const EPS: f32 = 1e-4;
        a.min.x + EPS < b.max.x
            && a.max.x > b.min.x + EPS
            && a.min.y + EPS < b.max.y
            && a.max.y > b.min.y + EPS
            && a.min.z + EPS < b.max.z
            && a.max.z > b.min.z + EPS
    }

    #[test]
    fn test_all_tracks_have_dense_obstacles_with_clear_spawn_and_gates() {
        for (ti, track) in TRACKS.iter().enumerate() {
            assert!(
                track.structures.len() >= 40,
                "Track '{}' should be richly populated with obstacles, got {}",
                track.name,
                track.structures.len()
            );
            assert!(
                track.subtitle.chars().count() <= 30,
                "Track '{}' subtitle '{}' exceeds 30 chars",
                track.name,
                track.subtitle
            );
            assert!(
                track.gates.len() <= 16,
                "Track '{}' gate count {} exceeds QuadState::gate_cooldowns capacity (16)",
                track.name,
                track.gates.len()
            );

            // Original 4 outdoor rural/bando tracks keep trees/fences/hay;
            // Whoop PVC features white PVC & neon plastic; Playground features park trees & play structures.
            if ti < 4 {
                let has_trees = track.structures.iter().any(|s| s.color == StructureColor::Foliage);
                let has_fences = track.structures.iter().any(|s| s.color == StructureColor::DarkWood);
                let has_hay = track.structures.iter().any(|s| s.color == StructureColor::Hay);
                assert!(has_trees, "Track '{}' should include trees", track.name);
                assert!(has_fences, "Track '{}' should include fences/wood posts", track.name);
                assert!(has_hay, "Track '{}' should include hay bales", track.name);
            } else if ti == 4 {
                let pvc_count = track
                    .structures
                    .iter()
                    .filter(|s| s.color == StructureColor::PvcWhite)
                    .count();
                assert!(pvc_count >= 25, "Whoop PVC should be built predominantly from PVC pipes, got {pvc_count}");
                assert!(track.structures.iter().any(|s| s.color == StructureColor::PlasticBlue));
                assert!(track.structures.iter().any(|s| s.color == StructureColor::PlasticYellow));
            } else if ti == 5 {
                assert!(track.structures.iter().any(|s| s.color == StructureColor::Foliage));
                assert!(track.structures.iter().any(|s| s.color == StructureColor::PlasticBlue));
                assert!(track.structures.iter().any(|s| s.color == StructureColor::PlasticYellow));
                assert!(track.structures.iter().any(|s| s.color == StructureColor::Wood));
            } else if ti == 6 {
                assert!(track.structures.iter().any(|s| s.color == StructureColor::Steel));
                assert!(track.structures.iter().any(|s| s.color == StructureColor::RedWhite));
                assert!(track.structures.iter().any(|s| s.color == StructureColor::PlasticBlue));
                assert!(track.structures.iter().any(|s| s.color == StructureColor::PlasticYellow));
                assert!(track.structures.iter().any(|s| s.color == StructureColor::PvcWhite));
            }

            // Spawn point must have clean takeoff clearance
            for s in track.structures {
                assert!(
                    !point_inside_expanded(track.start_pos, s, 3.0),
                    "Track '{}' structure {:?} intrudes on start pad",
                    track.name,
                    s
                );
            }

            // Every gate center must remain unobstructed
            for (idx, g) in track.gates.iter().enumerate() {
                let c = g.center();
                for s in track.structures {
                    assert!(
                        !point_inside_expanded(c, s, 1.2),
                        "Track '{}' gate {} at {:?} is blocked by structure {:?}",
                        track.name,
                        idx,
                        c,
                        s
                    );
                }
            }

            // Verify zero overlapping structure volumes on new tracks (prevents Z-fighting)
            if ti >= 4 {
                for i in 0..track.structures.len() {
                    let a = &track.structures[i];
                    assert!(
                        a.min.x < a.max.x && a.min.y < a.max.y && a.min.z < a.max.z,
                        "Track '{}' structure {} has degenerate bounds {:?}",
                        track.name,
                        i,
                        a
                    );
                    for j in (i + 1)..track.structures.len() {
                        let b = &track.structures[j];
                        assert!(
                            !aabbs_overlap_strictly(a, b),
                            "Track '{}' structures {} {:?} and {} {:?} overlap!",
                            track.name,
                            i,
                            a,
                            j,
                            b
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn test_dive_gates_have_generous_tower_and_smokestack_clearance() {
        let dive_gate = &DIVE_GATES[2];
        assert_eq!(dive_gate.kind, GateKind::Dive);

        // Dive Tower core & crown are the tall central structures (>20m high) on Track 2.
        let tower_max_z = DIVE_STRUCTURES
            .iter()
            .filter(|s| s.max.y >= 20.0 && s.min.x < 0.0 && s.max.x > 0.0)
            .map(|s| s.max.z)
            .fold(f32::NEG_INFINITY, f32::max);
        assert!(
            tower_max_z <= 51.5 + 1e-4,
            "Expected Dive Tower & crown z <= 51.5, got {tower_max_z}"
        );

        let inner_half = (dive_gate.height * 0.5 - 0.14).max(0.4);
        let dive_inner_south_z = dive_gate.pos.z - inner_half;
        let dive_outer_south_z = dive_gate.pos.z - dive_gate.height * 0.5 - GATE_DIVE_HW;
        assert!(
            dive_inner_south_z - tower_max_z >= 7.5,
            "DIVE_GATES[2] inner edge ({dive_inner_south_z}) must be >= 7.5m clear of Dive Tower crown ({tower_max_z})"
        );
        assert!(
            dive_outer_south_z - tower_max_z >= 7.5,
            "DIVE_GATES[2] outer frame ({dive_outer_south_z}) must be >= 7.5m clear of Dive Tower crown ({tower_max_z})"
        );

        // Also verify Bando's 30m smokestack sits well clear of BANDO_GATES[2].
        let bando_dive = &BANDO_GATES[2];
        assert_eq!(bando_dive.kind, GateKind::Dive);
        let smokestack = BANDO_STRUCTURES
            .iter()
            .find(|s| s.max.y >= 25.0)
            .expect("Bando should contain its 30m smokestack");
        let bando_outer_east_x = bando_dive.pos.x + bando_dive.width * 0.5;
        assert!(
            smokestack.min.x - bando_outer_east_x >= 7.5,
            "Bando smokestack ({}) should sit >= 7.5m clear of BANDO_GATES[2] ({bando_outer_east_x})",
            smokestack.min.x
        );
    }

    #[test]
    fn test_whoop_pvc_pipes_have_realistic_slim_cross_sections() {
        let mut pvc_count = 0usize;
        for (idx, s) in WHOOP_PVC_STRUCTURES.iter().enumerate() {
            if s.color == StructureColor::PvcWhite {
                pvc_count += 1;
                let mut dims = [s.max.x - s.min.x, s.max.y - s.min.y, s.max.z - s.min.z];
                dims.sort_by(|a, b| a.partial_cmp(b).unwrap());
                assert!(
                    dims[0] >= 0.07 && dims[0] <= 0.14,
                    "Whoop PVC pipe #{idx} {:?} thinnest axis {:.3}m outside realistic PVC range (0.07..=0.14m)",
                    s,
                    dims[0]
                );
                assert!(
                    dims[1] <= 0.14,
                    "Whoop PVC pipe #{idx} {:?} second cross-sectional axis {:.3}m exceeds 0.14m (not a slim pipe!)",
                    s,
                    dims[1]
                );
            }
        }
        assert!(pvc_count >= 35, "Expected >= 35 PvcWhite pipes, got {pvc_count}");
    }

    #[test]
    fn test_playground_hollow_hoops_tire_swing_and_freestyle_portals() {
        let contains_pt = |p: Vec3| -> Option<&'static Structure> {
            PLAYGROUND_STRUCTURES
                .iter()
                .find(|s| point_inside_expanded(p, s, 0.0))
        };

        // 1. East Basketball Hoop interior center (27.48, 5.17, -15.0) is hollow with >= 0.60m 3D clearance
        let hoop_center = Vec3::new(27.48, 5.17, -15.0);
        for s in &PLAYGROUND_STRUCTURES {
            assert!(
                !point_inside_expanded(hoop_center, s, 0.60),
                "Basketball hoop center {:?} obstructed by {:?}",
                hoop_center,
                s
            );
        }
        // Surrounded on all 4 horizontal sides (+X, -X, -Z, +Z) by RedWhite rim bars
        for probe in [
            Vec3::new(28.29, 5.17, -15.0),
            Vec3::new(26.67, 5.17, -15.0),
            Vec3::new(27.48, 5.17, -15.81),
            Vec3::new(27.48, 5.17, -14.19),
        ] {
            let hit = contains_pt(probe).unwrap_or_else(|| {
                panic!("Expected basketball rim bar at probe {:?}, found empty space", probe)
            });
            assert_eq!(hit.color, StructureColor::RedWhite);
        }

        // 2. North Streetball Hoop interior center (-8.50, 5.17, 53.13) is also hollow and surrounded by 4 rim bars
        let north_hoop = Vec3::new(-8.50, 5.17, 53.13);
        for s in &PLAYGROUND_STRUCTURES {
            assert!(
                !point_inside_expanded(north_hoop, s, 0.60),
                "North streetball hoop center {:?} obstructed by {:?}",
                north_hoop,
                s
            );
        }
        for probe in [
            Vec3::new(-8.50, 5.17, 53.94),
            Vec3::new(-8.50, 5.17, 52.32),
            Vec3::new(-9.31, 5.17, 53.13),
            Vec3::new(-7.69, 5.17, 53.13),
        ] {
            let hit = contains_pt(probe).unwrap_or_else(|| {
                panic!("Expected north basketball rim bar at probe {:?}, found empty space", probe)
            });
            assert_eq!(hit.color, StructureColor::RedWhite);
        }

        // 3. Hanging Tire-Swing center (-26.0, 2.40, 16.0) is hollow and surrounded on all 4 X/Y sides
        let tire_center = Vec3::new(-26.0, 2.40, 16.0);
        for s in &PLAYGROUND_STRUCTURES {
            assert!(
                !point_inside_expanded(tire_center, s, 0.65),
                "Hanging tire-swing center {:?} obstructed by {:?}",
                tire_center,
                s
            );
        }
        for probe in [
            Vec3::new(-26.0, 3.29, 16.0),
            Vec3::new(-26.0, 1.51, 16.0),
            Vec3::new(-26.89, 2.40, 16.0),
            Vec3::new(-25.11, 2.40, 16.0),
        ] {
            let hit = contains_pt(probe).unwrap_or_else(|| {
                panic!("Expected tire-swing ring bar at probe {:?}, found empty space", probe)
            });
            assert_eq!(hit.color, StructureColor::PlasticBlue);
        }

        // 4. Rainbow Tunnel Slalom portals and Double-Deck Lookout Climbing Arch bays are open & flyable
        for fly_pt in [
            Vec3::new(11.40, 1.25, -2.0),
            Vec3::new(11.40, 1.25, -5.5),
            Vec3::new(11.40, 1.25, -9.0),
            Vec3::new(-26.0, 1.25, 5.0),
            Vec3::new(-26.0, 4.05, 5.0),
        ] {
            for s in &PLAYGROUND_STRUCTURES {
                assert!(
                    !point_inside_expanded(fly_pt, s, 0.90),
                    "Playground freestyle gap point {:?} obstructed by {:?}",
                    fly_pt,
                    s
                );
            }
        }
    }

    #[test]
    fn test_all_track_structures_are_face_connected_to_ground_without_overlaps() {
        const EPS: f32 = 0.015;
        let faces_touch = |a: &Structure, b: &Structure| -> bool {
            let ox = a.max.x.min(b.max.x) - a.min.x.max(b.min.x);
            let oy = a.max.y.min(b.max.y) - a.min.y.max(b.min.y);
            let oz = a.max.z.min(b.max.z) - a.min.z.max(b.min.z);
            let x_touch = ((a.max.x - b.min.x).abs() <= EPS || (b.max.x - a.min.x).abs() <= EPS)
                && oy > EPS
                && oz > EPS;
            let y_touch = ((a.max.y - b.min.y).abs() <= EPS || (b.max.y - a.min.y).abs() <= EPS)
                && ox > EPS
                && oz > EPS;
            let z_touch = ((a.max.z - b.min.z).abs() <= EPS || (b.max.z - a.min.z).abs() <= EPS)
                && ox > EPS
                && oy > EPS;
            x_touch || y_touch || z_touch
        };

        for track in &TRACKS {
            let n = track.structures.len();
            // Zero strict AABB volume overlaps across all 7 maps
            for i in 0..n {
                for j in (i + 1)..n {
                    assert!(
                        !aabbs_overlap_strictly(&track.structures[i], &track.structures[j]),
                        "Track '{}' structures {} {:?} and {} {:?} overlap!",
                        track.name,
                        i,
                        track.structures[i],
                        j,
                        track.structures[j]
                    );
                }
            }

            // BFS from grounded structures (`min.y <= 0.015`) through real 2D face contacts
            let mut visited = vec![false; n];
            let mut queue = Vec::new();
            for (i, s) in track.structures.iter().enumerate() {
                if s.min.y <= EPS {
                    visited[i] = true;
                    queue.push(i);
                }
            }
            while let Some(u) = queue.pop() {
                for v in 0..n {
                    if !visited[v] && faces_touch(&track.structures[u], &track.structures[v]) {
                        visited[v] = true;
                        queue.push(v);
                    }
                }
            }
            for (i, &ok) in visited.iter().enumerate() {
                assert!(
                    ok,
                    "Track '{}' structure #{} {:?} is NOT face-connected to the ground!",
                    track.name,
                    i,
                    track.structures[i]
                );
            }
        }
    }

    #[test]
    fn test_trippy_spin_practice_map_has_four_difficulty_sections() {
        let track = &TRACKS[6];
        assert_eq!(track.name, "Trippy Spin");

        // Locate main shaft width at mid-height (`y = 4.0m`) for each difficulty section center
        let shaft_width_at = |cx: f32, cz: f32, y: f32| -> f32 {
            let s = track
                .structures
                .iter()
                .find(|s| {
                    cx >= s.min.x
                        && cx <= s.max.x
                        && cz >= s.min.z
                        && cz <= s.max.z
                        && y >= s.min.y
                        && y <= s.max.y
                })
                .unwrap_or_else(|| panic!("Expected Trippy Spin pole shaft at ({cx}, {y}, {cz})"));
            (s.max.x - s.min.x).max(s.max.z - s.min.z)
        };

        let w_beg = shaft_width_at(0.0, 24.0, 4.0);
        let w_int_a = shaft_width_at(34.0, 18.0, 4.0);
        let w_int_b = shaft_width_at(34.0, -14.0, 4.0);
        let w_adv_a = shaft_width_at(-32.0, 18.0, 4.0);
        let w_adv_b = shaft_width_at(-30.0, -16.0, 4.0);
        let w_pro_l = shaft_width_at(-7.0, 60.0, 4.0);
        let w_pro_r = shaft_width_at(7.0, 60.0, 4.0);

        assert!(
            w_beg > w_int_a && w_int_a > w_int_b && w_int_b > w_adv_a && w_adv_a > w_adv_b && w_adv_b > w_pro_l,
            "Trippy Spin poles must narrow monotonically across difficulty tiers: beg={w_beg:.2} > intA={w_int_a:.2} > intB={w_int_b:.2} > advA={w_adv_a:.2} > advB={w_adv_b:.2} > pro={w_pro_l:.2}"
        );
        assert!((w_pro_l - w_pro_r).abs() < 1e-4, "Twin pro needles should have matching shaft widths");

        // Verify clear orbital airspace around every pole at typical Trippy Spin radius (3.0m) and height (4.0m)
        for (cx, cz, r, h) in [
            (0.0_f32, 24.0_f32, 3.0_f32, 4.0_f32),
            (34.0, 18.0, 3.0, 4.0),
            (34.0, -14.0, 3.0, 4.0),
            (-32.0, 18.0, 3.0, 4.0),
            (-30.0, -16.0, 3.0, 3.5),
            (-7.0, 60.0, 2.5, 6.0),
            (7.0, 60.0, 2.5, 6.0),
        ] {
            for deg in [0.0_f32, 90.0, 180.0, 270.0] {
                let rad = deg.to_radians();
                let p = Vec3::new(cx + r * rad.cos(), h, cz + r * rad.sin());
                for s in track.structures {
                    assert!(
                        !point_inside_expanded(p, s, 0.85),
                        "Trippy Spin orbit point {:?} around ({cx},{cz}) obstructed by {:?}",
                        p,
                        s
                    );
                }
            }
        }
    }
}
