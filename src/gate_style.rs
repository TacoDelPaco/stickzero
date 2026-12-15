//! Gate role classification and theme/style-aware 3D gate color palettes.
//!
//! Owned by Workstream C (Maps, Gates & Level Geometry) and consumed read-only by [`crate::renderer`].

use crate::config::{RenderStyle, VisualTheme};

#[inline(always)]
const fn rgb565(r: u8, g: u8, b: u8) -> u16 {
    (((r as u16) & 0xF8) << 8) | (((g as u16) & 0xFC) << 3) | ((b as u16) >> 3)
}

#[inline(always)]
fn blend565(a: u16, b: u16, alpha_8: u16) -> u16 {
    let ar = (a >> 11) & 0x1F;
    let ag = (a >> 5) & 0x3F;
    let ab = a & 0x1F;
    let br = (b >> 11) & 0x1F;
    let bg = (b >> 5) & 0x3F;
    let bb = b & 0x1F;
    let inv = 8u16.saturating_sub(alpha_8);
    let r = (ar * inv + br * alpha_8) >> 3;
    let g = (ag * inv + bg * alpha_8) >> 3;
    let bl = (ab * inv + bb * alpha_8) >> 3;
    (r << 11) | (g << 5) | bl
}

/// Logical racing role of a gate for the current frame.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum GateRole {
    /// Current target gate in Timed/Race mode (or every gate in Freestyle mode).
    Active,
    /// Immediate next gate following `Active` in Timed/Race mode (`(active + 1) % total_gates`).
    UpNext,
    /// Remaining non-target gates in Timed/Race mode.
    Idle,
}

/// Resolved RGB565 surface & edge colors plus banner flag for rendering a 3D gate.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct GateVisualStyle {
    pub role: GateRole,
    pub main_col: u16,
    pub hi_col: u16,
    pub main_side: u16,
    pub hi_side: u16,
    pub beam_edge: u16,
    pub top_edge: u16,
    pub banner_edge: u16,
    pub show_banner: bool,
}

/// Classify a gate's role in Timed/Race (`active_gate = Some(ag)`) vs Freestyle (`None`).
#[inline]
pub fn classify_gate_role(gate_idx: usize, total_gates: usize, active_gate: Option<usize>) -> GateRole {
    match active_gate {
        None => GateRole::Active,
        Some(ag) => {
            if gate_idx == ag {
                GateRole::Active
            } else if total_gates > 1 && gate_idx == (ag + 1) % total_gates {
                GateRole::UpNext
            } else {
                GateRole::Idle
            }
        }
    }
}

/// Resolve full RGB565 visual styling for a gate across all themes (including Wireframe) and render styles.
pub fn resolve_gate_style(
    gate_idx: usize,
    total_gates: usize,
    active_gate: Option<usize>,
    theme: VisualTheme,
    render_style: RenderStyle,
) -> GateVisualStyle {
    let role = classify_gate_role(gate_idx, total_gates, active_gate);
    let show_banner = role == GateRole::Active;

    // Wireframe mode always uses high-contrast vector neon colors (even if render_style is
    // CelShaded or ComicInk, since renderer disables cel/ink outlines in Wireframe).
    if let VisualTheme::Wireframe = theme {
        let (main_col, hi_col, top_edge, banner_edge) = match role {
            GateRole::Active => (
                rgb565(75, 255, 95),
                rgb565(225, 255, 120),
                rgb565(245, 255, 175),
                rgb565(255, 255, 195),
            ),
            GateRole::UpNext => (
                rgb565(55, 185, 225),
                rgb565(135, 232, 255),
                rgb565(55, 185, 225),
                rgb565(135, 232, 255),
            ),
            GateRole::Idle => (
                rgb565(36, 62, 82),
                rgb565(64, 102, 128),
                rgb565(36, 62, 82),
                rgb565(64, 102, 128),
            ),
        };
        let main_side = blend565(main_col, rgb565(8, 18, 22), 3);
        let hi_side = blend565(hi_col, main_col, 3);
        return GateVisualStyle {
            role,
            main_col,
            hi_col,
            main_side,
            hi_side,
            beam_edge: hi_col,
            top_edge,
            banner_edge,
            show_banner,
        };
    }

    let (main_col, hi_col, shade_dark, ink) = match theme {
        VisualTheme::Summer => {
            let (m, h) = match role {
                GateRole::Active => (rgb565(255, 105, 18), rgb565(255, 232, 64)),
                GateRole::UpNext => (rgb565(208, 156, 72), rgb565(245, 224, 132)),
                GateRole::Idle => (rgb565(112, 126, 146), rgb565(156, 170, 188)),
            };
            (m, h, rgb565(22, 28, 38), rgb565(14, 16, 22))
        }
        VisualTheme::Evening => {
            let (m, h) = match role {
                GateRole::Active => (rgb565(255, 148, 28), rgb565(255, 246, 165)),
                GateRole::UpNext => (rgb565(198, 112, 92), rgb565(242, 186, 138)),
                GateRole::Idle => (rgb565(104, 96, 124), rgb565(146, 138, 168)),
            };
            (m, h, rgb565(28, 18, 34), rgb565(18, 12, 22))
        }
        VisualTheme::Night => {
            let (m, h) = match role {
                GateRole::Active => (rgb565(35, 245, 195), rgb565(195, 255, 235)),
                GateRole::UpNext => (rgb565(48, 138, 215), rgb565(118, 196, 248)),
                GateRole::Idle => (rgb565(56, 68, 92), rgb565(88, 104, 134)),
            };
            (m, h, rgb565(10, 14, 24), rgb565(8, 10, 16))
        }
        VisualTheme::Wireframe => unreachable!(),
    };

    let (main_side, hi_side, beam_edge, top_edge, banner_edge) = match render_style {
        RenderStyle::Classic => {
            let ms = blend565(main_col, shade_dark, 2);
            let hs = blend565(hi_col, main_col, 3);
            (ms, hs, hi_col, main_col, hi_col)
        }
        RenderStyle::CelShaded => {
            let ms = blend565(main_col, shade_dark, 3);
            let hs = blend565(hi_col, main_col, 4);
            (ms, hs, ms, hs, ms)
        }
        RenderStyle::ComicInk => {
            let ms = blend565(main_col, shade_dark, 4);
            let hs = blend565(hi_col, main_col, 5);
            (ms, hs, main_col, hi_col, ink)
        }
    };

    GateVisualStyle {
        role,
        main_col,
        hi_col,
        main_side,
        hi_side,
        beam_edge,
        top_edge,
        banner_edge,
        show_banner,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ALL_THEMES: [VisualTheme; 4] = [
        VisualTheme::Wireframe,
        VisualTheme::Summer,
        VisualTheme::Evening,
        VisualTheme::Night,
    ];

    const ALL_STYLES: [RenderStyle; 3] = [
        RenderStyle::Classic,
        RenderStyle::CelShaded,
        RenderStyle::ComicInk,
    ];

    fn luma565(c: u16) -> u32 {
        let r = (((c >> 11) & 0x1F) as u32) * 255 / 31;
        let g = (((c >> 5) & 0x3F) as u32) * 255 / 63;
        let b = ((c & 0x1F) as u32) * 255 / 31;
        299 * r + 587 * g + 114 * b
    }

    #[test]
    fn test_classify_gate_role_freestyle_and_wraparound() {
        // Freestyle (active_gate = None): all gates are Active
        for idx in 0..8 {
            assert_eq!(classify_gate_role(idx, 8, None), GateRole::Active);
        }

        // Standard Timed/Race progression
        assert_eq!(classify_gate_role(2, 8, Some(2)), GateRole::Active);
        assert_eq!(classify_gate_role(3, 8, Some(2)), GateRole::UpNext);
        assert_eq!(classify_gate_role(4, 8, Some(2)), GateRole::Idle);
        assert_eq!(classify_gate_role(1, 8, Some(2)), GateRole::Idle);

        // Wrap-around on final gate: ag = total - 1 -> UpNext = 0
        assert_eq!(classify_gate_role(7, 8, Some(7)), GateRole::Active);
        assert_eq!(classify_gate_role(0, 8, Some(7)), GateRole::UpNext);
        for idx in 1..7 {
            assert_eq!(classify_gate_role(idx, 8, Some(7)), GateRole::Idle);
        }

        // Single-gate degenerate case never assigns UpNext to the active gate
        assert_eq!(classify_gate_role(0, 1, Some(0)), GateRole::Active);
    }

    #[test]
    fn test_distinct_roles_and_banners_across_all_themes_and_render_styles() {
        for theme in ALL_THEMES {
            for style in ALL_STYLES {
                let active = resolve_gate_style(0, 8, Some(0), theme, style);
                let up_next = resolve_gate_style(1, 8, Some(0), theme, style);
                let idle = resolve_gate_style(2, 8, Some(0), theme, style);

                assert_eq!(active.role, GateRole::Active);
                assert_eq!(up_next.role, GateRole::UpNext);
                assert_eq!(idle.role, GateRole::Idle);

                // Banner must show ONLY for Active (including in Wireframe!)
                assert!(active.show_banner, "Active gate must show banner in {:?}/{:?}", theme, style);
                assert!(!up_next.show_banner, "UpNext gate must not show banner in {:?}/{:?}", theme, style);
                assert!(!idle.show_banner, "Idle gate must not show banner in {:?}/{:?}", theme, style);

                // Primary, highlight, and edge colors must be pairwise distinct across roles
                assert_ne!(active.main_col, up_next.main_col);
                assert_ne!(up_next.main_col, idle.main_col);
                assert_ne!(active.main_col, idle.main_col);

                assert_ne!(active.hi_col, up_next.hi_col);
                assert_ne!(up_next.hi_col, idle.hi_col);
                assert_ne!(active.hi_col, idle.hi_col);

                assert_ne!(active.beam_edge, up_next.beam_edge);
                assert_ne!(up_next.beam_edge, idle.beam_edge);
                assert_ne!(active.top_edge, up_next.top_edge);
                assert_ne!(up_next.top_edge, idle.top_edge);

                // Luminance hierarchy: Active highlight > UpNext > Idle
                assert!(
                    luma565(up_next.main_col) > luma565(idle.main_col),
                    "UpNext should be visibly illuminated above Idle in {:?}/{:?}",
                    theme,
                    style
                );
                assert!(
                    luma565(active.hi_col) > luma565(up_next.main_col),
                    "Active gate must remain brighter than UpNext in {:?}/{:?}",
                    theme,
                    style
                );
            }
        }
    }

    #[test]
    fn test_wireframe_active_gate_stands_out_regardless_of_render_style() {
        let wf_classic = resolve_gate_style(4, 7, Some(4), VisualTheme::Wireframe, RenderStyle::Classic);
        let wf_cel = resolve_gate_style(4, 7, Some(4), VisualTheme::Wireframe, RenderStyle::CelShaded);
        let wf_ink = resolve_gate_style(4, 7, Some(4), VisualTheme::Wireframe, RenderStyle::ComicInk);
        assert_eq!(wf_classic, wf_cel);
        assert_eq!(wf_classic, wf_ink);
        assert!(wf_classic.show_banner);

        let wf_next = resolve_gate_style(5, 7, Some(4), VisualTheme::Wireframe, RenderStyle::Classic);
        let wf_idle = resolve_gate_style(0, 7, Some(4), VisualTheme::Wireframe, RenderStyle::Classic);
        assert!(luma565(wf_classic.main_col) > luma565(wf_next.main_col) + 25_000);
        assert!(luma565(wf_next.main_col) > luma565(wf_idle.main_col) + 60_000);
    }

    #[test]
    fn test_render_style_edge_conventions_on_lit_themes() {
        for theme in [VisualTheme::Summer, VisualTheme::Evening, VisualTheme::Night] {
            let classic = resolve_gate_style(0, 6, Some(0), theme, RenderStyle::Classic);
            let cel = resolve_gate_style(0, 6, Some(0), theme, RenderStyle::CelShaded);
            let ink = resolve_gate_style(0, 6, Some(0), theme, RenderStyle::ComicInk);

            assert_eq!(classic.beam_edge, classic.hi_col);
            assert_eq!(classic.top_edge, classic.main_col);

            assert_eq!(cel.beam_edge, cel.main_side);
            assert_eq!(cel.top_edge, cel.hi_side);

            assert_eq!(ink.beam_edge, ink.main_col);
            assert_eq!(ink.top_edge, ink.hi_col);
            assert!(luma565(ink.banner_edge) < 30_000, "ComicInk banner edge should be dark ink");
        }
    }
}
