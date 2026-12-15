//! Freestyle collision point penalties and persistent per-map high-score tracking.
//!
//! Owned by Workstream D (Game Modes & Scoring Persistence) and called from [`crate::physics`]
//! and UI renderers.

use crate::config::{Config, GameMode};
use crate::tracks::NUM_TRACKS;
use std::path::Path;

/// Points deducted in Freestyle mode for a hard ground crash or high-speed object slam (`>= 6.5 m/s`).
#[allow(dead_code)]
pub const FREESTYLE_CRASH_PENALTY: u32 = 100;
/// Points deducted in Freestyle mode for a solid object collision (`2.2..6.5 m/s`).
#[allow(dead_code)]
pub const FREESTYLE_HIT_PENALTY: u32 = 50;
/// Points deducted in Freestyle mode for a light grazing object tap or scrape (`< 2.2 m/s`).
#[allow(dead_code)]
pub const FREESTYLE_SCRAPE_PENALTY: u32 = 25;

/// Inward impact speed (m/s) at or above which a structure/gate hit counts as a hard slam (`-100`).
#[allow(dead_code)]
pub const HARD_SLAM_SPEED_MPS: f32 = 6.5;
/// Inward impact speed (m/s) at or above which a structure/gate hit counts as a solid hit (`-50`).
#[allow(dead_code)]
pub const SOLID_HIT_SPEED_MPS: f32 = 2.2;

/// Cooldown (seconds) applied after a `-100` hard slam / ground crash deduction.
#[allow(dead_code)]
pub const CRASH_PENALTY_COOLDOWN_S: f32 = 0.75;
/// Cooldown (seconds) applied after a `-50` solid object collision deduction.
#[allow(dead_code)]
pub const HIT_PENALTY_COOLDOWN_S: f32 = 0.65;
/// Cooldown (seconds) applied after a `-25` grazing object scrape deduction.
#[allow(dead_code)]
pub const SCRAPE_PENALTY_COOLDOWN_S: f32 = 0.55;

/// Snapshot of a collision event evaluated once per physics step for Freestyle penalty deduction.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct CollisionEvent {
    /// True when the drone slammed hard into the ground or landed inverted.
    pub hard_ground_crash: bool,
    /// True when the drone struck any solid 3D structure (wall, roof, overhang, tree, pipe) or gate frame.
    pub object_hit: bool,
    /// Peak inward impact speed (m/s, `>= 0.0`) recorded on structure/gate/ground contact this step.
    pub impact_speed_mps: f32,
    /// True if the drone is currently armed.
    pub armed: bool,
    /// True if the drone has flown or is airborne/moving under power.
    pub airborne_or_moving: bool,
    /// True while Betaflight Crash Flip / Turtle Mode is actively engaged.
    pub turtle_active: bool,
}

#[inline]
const fn clamp_track_index(track_index: usize) -> usize {
    if track_index < NUM_TRACKS {
        track_index
    } else {
        NUM_TRACKS - 1
    }
}

/// Evaluates and deducts tiered Freestyle collision penalty points when the drone hits objects or crashes.
///
/// Severity tiers (active only in [`GameMode::Freestyle`] when `!ev.turtle_active`,
/// `ev.airborne_or_moving`, `*cooldown <= 0.0`, and `ev.hard_ground_crash || ev.object_hit`):
/// - **Hard Slam / Ground Crash** (`ev.hard_ground_crash || (ev.object_hit && ev.impact_speed_mps >= 6.5)`):
///   deducts `100` pts (`"CRASH -100"`, `combo_timer = 1.2`, `cooldown = 0.75`).
/// - **Solid Object Collision** (`ev.object_hit && ev.impact_speed_mps >= 2.2`):
///   deducts `50` pts (`"HIT -50"`, `combo_timer = 1.0`, `cooldown = 0.65`).
/// - **Grazing Object Tap / Scrape** (`ev.object_hit && ev.impact_speed_mps < 2.2`):
///   deducts `25` pts (`"SCRAPE -25"`, `combo_timer = 0.85`, `cooldown = 0.55`).
///
/// Uses saturating subtraction so `score` never underflows below `0`, always updates OSD
/// `combo_text` / `combo_timer` and `cooldown` on qualifying hits (even when `score` saturates to `0`),
/// and returns the actual number of points deducted from `score` (`prev_score - new_score`, or `0` if
/// no penalty applied or `score` was already `0`).
#[inline]
pub fn apply_freestyle_collision_penalty(
    score: &mut u32,
    cooldown: &mut f32,
    combo_text: &mut &'static str,
    combo_timer: &mut f32,
    mode: GameMode,
    ev: CollisionEvent,
) -> u32 {
    if mode != GameMode::Freestyle
        || ev.turtle_active
        || !ev.airborne_or_moving
        || !(*cooldown <= 0.0)
        || (!ev.hard_ground_crash && !ev.object_hit)
    {
        return 0;
    }

    let impact_speed = if ev.impact_speed_mps.is_finite() {
        ev.impact_speed_mps.max(0.0)
    } else {
        0.0
    };

    let (penalty, label, timer, next_cooldown) = if ev.hard_ground_crash
        || (ev.object_hit && impact_speed >= HARD_SLAM_SPEED_MPS)
    {
        (
            FREESTYLE_CRASH_PENALTY,
            "CRASH -100",
            1.2_f32,
            CRASH_PENALTY_COOLDOWN_S,
        )
    } else if impact_speed >= SOLID_HIT_SPEED_MPS {
        (
            FREESTYLE_HIT_PENALTY,
            "HIT -50",
            1.0_f32,
            HIT_PENALTY_COOLDOWN_S,
        )
    } else {
        (
            FREESTYLE_SCRAPE_PENALTY,
            "SCRAPE -25",
            0.85_f32,
            SCRAPE_PENALTY_COOLDOWN_S,
        )
    };

    let before = *score;
    *score = before.saturating_sub(penalty);
    *combo_text = label;
    *combo_timer = timer;
    *cooldown = next_cooldown;
    before - *score
}

/// Records `score` for `(track_index, mode)` and immediately persists `cfg` to disk if a new map high score was achieved.
///
/// Zero-allocation fast path: returns `false` with no disk I/O whenever `score <= cfg.top_score(track_index, mode)`.
#[inline]
pub fn record_and_persist_map_high_score(
    cfg: &mut Config,
    track_index: usize,
    mode: GameMode,
    score: u32,
) -> bool {
    let idx = clamp_track_index(track_index);
    if score <= cfg.top_score(idx, mode) {
        return false;
    }
    let is_new_best = cfg.record_score(idx, mode, score);
    if is_new_best {
        cfg.save();
    }
    is_new_best
}

/// Records `score` for `(track_index, mode)` and persists directly to `path` if a new map high score was achieved.
///
/// Zero-allocation fast path: returns `false` with no disk I/O whenever `score <= cfg.top_score(track_index, mode)`.
#[inline]
#[allow(dead_code)]
pub fn record_and_persist_to_path(
    cfg: &mut Config,
    track_index: usize,
    mode: GameMode,
    score: u32,
    path: &Path,
) -> bool {
    let idx = clamp_track_index(track_index);
    if score <= cfg.top_score(idx, mode) {
        return false;
    }
    let is_new_best = cfg.record_score(idx, mode, score);
    if is_new_best {
        cfg.save_to_path(path);
    }
    is_new_best
}

/// Returns the stored maximum points achieved on `track_index` in `mode`.
#[inline]
#[allow(dead_code)]
pub fn map_high_score(cfg: &Config, track_index: usize, mode: GameMode) -> u32 {
    cfg.top_score(clamp_track_index(track_index), mode)
}

/// Returns the overall highest points achieved on `track_index` across all game modes.
#[inline]
#[allow(dead_code)]
pub fn map_overall_best_score(cfg: &Config, track_index: usize) -> u32 {
    cfg.max_map_score(clamp_track_index(track_index))
}

/// Formats a map high-score badge into a caller-provided 16-byte stack buffer with zero heap allocation.
///
/// Returns `"BEST --"` when `best == 0` (no score recorded yet), or `"BEST <score>"` (e.g. `"BEST 750"`).
/// Maximum output length is 15 bytes (`"BEST 4294967295"`), guaranteed to fit inside `[u8; 16]`.
#[inline]
#[allow(dead_code)]
pub fn format_map_best_badge(best: u32, buf: &mut [u8; 16]) -> &str {
    buf[..5].copy_from_slice(b"BEST ");
    if best == 0 {
        buf[5] = b'-';
        buf[6] = b'-';
        return std::str::from_utf8(&buf[..7]).unwrap_or("BEST --");
    }
    let mut digits = [0u8; 10];
    let mut n = best;
    let mut count = 0usize;
    while n > 0 {
        digits[count] = b'0' + (n % 10) as u8;
        n /= 10;
        count += 1;
    }
    let mut i = 0usize;
    while i < count {
        buf[5 + i] = digits[count - 1 - i];
        i += 1;
    }
    std::str::from_utf8(&buf[..5 + count]).unwrap_or("BEST --")
}

/// Resets stored Freestyle and Race high scores for a single map (`Some(track_index)`)
/// or across all `NUM_TRACKS` maps (`None`), persisting to disk if any non-zero score was cleared.
#[allow(dead_code)]
pub fn reset_map_high_scores(cfg: &mut Config, track_index: Option<usize>) {
    let changed = match track_index {
        Some(raw_idx) => {
            let idx = clamp_track_index(raw_idx);
            let had_score = cfg.best_freestyle_scores[idx] != 0 || cfg.best_race_scores[idx] != 0;
            cfg.best_freestyle_scores[idx] = 0;
            cfg.best_race_scores[idx] = 0;
            had_score
        }
        None => {
            let had_score = cfg.best_freestyle_scores.iter().any(|&s| s != 0)
                || cfg.best_race_scores.iter().any(|&s| s != 0);
            cfg.best_freestyle_scores = [0; NUM_TRACKS];
            cfg.best_race_scores = [0; NUM_TRACKS];
            had_score
        }
    };
    if changed {
        cfg.save();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn temp_cfg_path(tag: &str) -> PathBuf {
        std::env::temp_dir().join(format!(
            "stickzero_scoring_test_{}_{}.cfg",
            tag,
            std::process::id()
        ))
    }

    #[test]
    fn test_freestyle_collision_penalty_tiers() {
        // 1. Grazing scrape (< 2.2 m/s) -> -25 pts
        let mut score = 400u32;
        let mut cooldown = 0.0f32;
        let mut combo_text: &'static str = "";
        let mut combo_timer = 0.0f32;
        let deducted = apply_freestyle_collision_penalty(
            &mut score,
            &mut cooldown,
            &mut combo_text,
            &mut combo_timer,
            GameMode::Freestyle,
            CollisionEvent {
                hard_ground_crash: false,
                object_hit: true,
                impact_speed_mps: 1.35,
                armed: true,
                airborne_or_moving: true,
                turtle_active: false,
            },
        );
        assert_eq!(deducted, 25);
        assert_eq!(score, 375);
        assert_eq!(combo_text, "SCRAPE -25");
        assert!((combo_timer - 0.85).abs() < 1e-6);
        assert!((cooldown - 0.55).abs() < 1e-6);

        // 2. Solid object collision (2.2 <= speed < 6.5 m/s) -> -50 pts
        cooldown = 0.0;
        let deducted = apply_freestyle_collision_penalty(
            &mut score,
            &mut cooldown,
            &mut combo_text,
            &mut combo_timer,
            GameMode::Freestyle,
            CollisionEvent {
                hard_ground_crash: false,
                object_hit: true,
                impact_speed_mps: 2.2,
                armed: true,
                airborne_or_moving: true,
                turtle_active: false,
            },
        );
        assert_eq!(deducted, 50);
        assert_eq!(score, 325);
        assert_eq!(combo_text, "HIT -50");
        assert!((combo_timer - 1.0).abs() < 1e-6);
        assert!((cooldown - 0.65).abs() < 1e-6);

        // 3. High-speed object slam (>= 6.5 m/s) -> -100 pts
        cooldown = 0.0;
        let deducted = apply_freestyle_collision_penalty(
            &mut score,
            &mut cooldown,
            &mut combo_text,
            &mut combo_timer,
            GameMode::Freestyle,
            CollisionEvent {
                hard_ground_crash: false,
                object_hit: true,
                impact_speed_mps: 6.5,
                armed: true,
                airborne_or_moving: true,
                turtle_active: false,
            },
        );
        assert_eq!(deducted, 100);
        assert_eq!(score, 225);
        assert_eq!(combo_text, "CRASH -100");
        assert!((combo_timer - 1.2).abs() < 1e-6);
        assert!((cooldown - 0.75).abs() < 1e-6);

        // 4. Hard ground crash (regardless of impact_speed_mps) -> -100 pts
        cooldown = 0.0;
        let deducted = apply_freestyle_collision_penalty(
            &mut score,
            &mut cooldown,
            &mut combo_text,
            &mut combo_timer,
            GameMode::Freestyle,
            CollisionEvent {
                hard_ground_crash: true,
                object_hit: false,
                impact_speed_mps: 0.9,
                armed: true,
                airborne_or_moving: true,
                turtle_active: false,
            },
        );
        assert_eq!(deducted, 100);
        assert_eq!(score, 125);
        assert_eq!(combo_text, "CRASH -100");
        assert!((combo_timer - 1.2).abs() < 1e-6);
        assert!((cooldown - 0.75).abs() < 1e-6);
    }

    #[test]
    fn test_freestyle_collision_zero_underflow_saturation() {
        // Score = 15 hit for -50 clamps cleanly to 0 without underflowing
        let mut score = 15u32;
        let mut cooldown = 0.0f32;
        let mut combo_text: &'static str = "";
        let mut combo_timer = 0.0f32;

        let deducted = apply_freestyle_collision_penalty(
            &mut score,
            &mut cooldown,
            &mut combo_text,
            &mut combo_timer,
            GameMode::Freestyle,
            CollisionEvent {
                hard_ground_crash: false,
                object_hit: true,
                impact_speed_mps: 3.8,
                armed: true,
                airborne_or_moving: true,
                turtle_active: false,
            },
        );
        assert_eq!(score, 0);
        assert_eq!(deducted, 15);
        assert_eq!(combo_text, "HIT -50");
        assert!((combo_timer - 1.0).abs() < 1e-6);
        assert!((cooldown - 0.65).abs() < 1e-6);

        // Score already at 0 still stays 0 and arms cooldown + OSD callout
        cooldown = 0.0;
        combo_text = "";
        combo_timer = 0.0;
        let deducted_at_zero = apply_freestyle_collision_penalty(
            &mut score,
            &mut cooldown,
            &mut combo_text,
            &mut combo_timer,
            GameMode::Freestyle,
            CollisionEvent {
                hard_ground_crash: true,
                object_hit: false,
                impact_speed_mps: 7.5,
                armed: true,
                airborne_or_moving: true,
                turtle_active: false,
            },
        );
        assert_eq!(score, 0);
        assert_eq!(deducted_at_zero, 0);
        assert_eq!(combo_text, "CRASH -100");
        assert!((combo_timer - 1.2).abs() < 1e-6);
        assert!((cooldown - 0.75).abs() < 1e-6);
    }

    #[test]
    fn test_freestyle_collision_cooldown_prevents_multi_substep_double_deduction() {
        let mut score = 300u32;
        let mut cooldown = 0.0f32;
        let mut combo_text: &'static str = "";
        let mut combo_timer = 0.0f32;

        let wall_hit = CollisionEvent {
            hard_ground_crash: false,
            object_hit: true,
            impact_speed_mps: 3.2,
            armed: true,
            airborne_or_moving: true,
            turtle_active: false,
        };

        // Initial contact deducts 50 pts and sets 0.65s cooldown
        assert_eq!(
            apply_freestyle_collision_penalty(
                &mut score,
                &mut cooldown,
                &mut combo_text,
                &mut combo_timer,
                GameMode::Freestyle,
                wall_hit,
            ),
            50
        );
        assert_eq!(score, 250);
        assert!((cooldown - 0.65).abs() < 1e-6);

        // Next 240 Hz substeps while still sliding against the wall must not double-deduct
        for remaining in [0.64f32, 0.30, 0.001] {
            cooldown = remaining;
            let d = apply_freestyle_collision_penalty(
                &mut score,
                &mut cooldown,
                &mut combo_text,
                &mut combo_timer,
                GameMode::Freestyle,
                wall_hit,
            );
            assert_eq!(d, 0);
            assert_eq!(score, 250);
            assert!((cooldown - remaining).abs() < 1e-6);
        }

        // Once cooldown expires (<= 0.0), a new scrape deducts normally
        cooldown = 0.0;
        let scrape = CollisionEvent {
            impact_speed_mps: 1.0,
            ..wall_hit
        };
        assert_eq!(
            apply_freestyle_collision_penalty(
                &mut score,
                &mut cooldown,
                &mut combo_text,
                &mut combo_timer,
                GameMode::Freestyle,
                scrape,
            ),
            25
        );
        assert_eq!(score, 225);
        assert_eq!(combo_text, "SCRAPE -25");
        assert!((cooldown - 0.55).abs() < 1e-6);
    }

    #[test]
    fn test_freestyle_collision_ignored_in_race_turtle_and_resting_pad() {
        let severe = CollisionEvent {
            hard_ground_crash: true,
            object_hit: true,
            impact_speed_mps: 9.0,
            armed: true,
            airborne_or_moving: true,
            turtle_active: false,
        };

        // 1. GameMode::Race never deducts Freestyle collision points
        let mut score = 500u32;
        let mut cooldown = 0.0f32;
        let mut combo_text: &'static str = "GATE +100";
        let mut combo_timer = 0.5f32;
        assert_eq!(
            apply_freestyle_collision_penalty(
                &mut score,
                &mut cooldown,
                &mut combo_text,
                &mut combo_timer,
                GameMode::Race,
                severe,
            ),
            0
        );
        assert_eq!(score, 500);
        assert_eq!(combo_text, "GATE +100");
        assert_eq!(cooldown, 0.0);

        // 2. Turtle mode active never deducts points
        assert_eq!(
            apply_freestyle_collision_penalty(
                &mut score,
                &mut cooldown,
                &mut combo_text,
                &mut combo_timer,
                GameMode::Freestyle,
                CollisionEvent {
                    turtle_active: true,
                    ..severe
                },
            ),
            0
        );
        assert_eq!(score, 500);

        // 3. Resting on launch pad (airborne_or_moving == false) never deducts points
        assert_eq!(
            apply_freestyle_collision_penalty(
                &mut score,
                &mut cooldown,
                &mut combo_text,
                &mut combo_timer,
                GameMode::Freestyle,
                CollisionEvent {
                    airborne_or_moving: false,
                    ..severe
                },
            ),
            0
        );
        assert_eq!(score, 500);

        // 4. Clean flight with neither ground crash nor object hit never deducts points
        assert_eq!(
            apply_freestyle_collision_penalty(
                &mut score,
                &mut cooldown,
                &mut combo_text,
                &mut combo_timer,
                GameMode::Freestyle,
                CollisionEvent {
                    hard_ground_crash: false,
                    object_hit: false,
                    ..severe
                },
            ),
            0
        );
        assert_eq!(score, 500);
    }

    #[test]
    fn test_peak_score_persists_even_after_collision_deduction() {
        let path = temp_cfg_path("peak_persist");
        let _ = std::fs::remove_file(&path);

        let mut cfg = Config::default();
        let map_idx = 3usize;
        let mut live_score = 0u32;
        let mut cooldown = 0.0f32;
        let mut combo_text: &'static str = "";
        let mut combo_timer = 0.0f32;

        // Score 0 does not trigger persistence or disk write
        assert!(!record_and_persist_to_path(
            &mut cfg,
            map_idx,
            GameMode::Freestyle,
            live_score,
            &path
        ));
        assert!(!path.exists(), "zero score must not perform disk I/O");

        // Pilot scores 750 pts on map 3 -> immediately persisted as new map high score
        live_score = 750;
        assert!(record_and_persist_to_path(
            &mut cfg,
            map_idx,
            GameMode::Freestyle,
            live_score,
            &path
        ));
        assert_eq!(map_high_score(&cfg, map_idx, GameMode::Freestyle), 750);
        assert!(path.exists());

        // Pilot crashes hard for -100 pts (live_score drops to 650)
        let deducted = apply_freestyle_collision_penalty(
            &mut live_score,
            &mut cooldown,
            &mut combo_text,
            &mut combo_timer,
            GameMode::Freestyle,
            CollisionEvent {
                hard_ground_crash: true,
                object_hit: false,
                impact_speed_mps: 8.0,
                armed: true,
                airborne_or_moving: true,
                turtle_active: false,
            },
        );
        assert_eq!(deducted, 100);
        assert_eq!(live_score, 650);

        // Verify persisted file still holds peak 750
        let reloaded = Config::load_from_path(&path);
        assert_eq!(map_high_score(&reloaded, map_idx, GameMode::Freestyle), 750);

        // Remove file and verify subsequent 240 Hz steps with live_score = 650 (and 750) perform ZERO disk writes
        let _ = std::fs::remove_file(&path);
        assert!(!record_and_persist_to_path(
            &mut cfg,
            map_idx,
            GameMode::Freestyle,
            live_score,
            &path
        ));
        assert!(!record_and_persist_to_path(
            &mut cfg,
            map_idx,
            GameMode::Freestyle,
            750,
            &path
        ));
        assert!(
            !path.exists(),
            "non-improving score must skip disk I/O completely"
        );
        assert_eq!(map_high_score(&cfg, map_idx, GameMode::Freestyle), 750);

        // Exceeding 750 (e.g. 900) immediately persists the new record
        live_score = 900;
        assert!(record_and_persist_to_path(
            &mut cfg,
            map_idx,
            GameMode::Freestyle,
            live_score,
            &path
        ));
        let reloaded_new = Config::load_from_path(&path);
        assert_eq!(
            map_high_score(&reloaded_new, map_idx, GameMode::Freestyle),
            900
        );

        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn test_per_map_and_mode_isolation_roundtrip_and_helpers() {
        assert_eq!(NUM_TRACKS, 6);
        let path = temp_cfg_path("all_maps_roundtrip");
        let _ = std::fs::remove_file(&path);

        let mut cfg = Config::default();
        let fs_scores: [u32; NUM_TRACKS] = [350, 1200, 825, 0, 1950, 640];
        let race_scores: [u32; NUM_TRACKS] = [500, 900, 0, 1450, 1100, 640];

        for i in 0..NUM_TRACKS {
            if fs_scores[i] > 0 {
                assert!(record_and_persist_to_path(
                    &mut cfg,
                    i,
                    GameMode::Freestyle,
                    fs_scores[i],
                    &path
                ));
            }
            if race_scores[i] > 0 {
                assert!(record_and_persist_to_path(
                    &mut cfg,
                    i,
                    GameMode::Race,
                    race_scores[i],
                    &path
                ));
            }
        }

        // Reload from disk and verify complete per-map & per-mode isolation across all 6 maps
        let loaded = Config::load_from_path(&path);
        for i in 0..NUM_TRACKS {
            assert_eq!(map_high_score(&loaded, i, GameMode::Freestyle), fs_scores[i]);
            assert_eq!(map_high_score(&loaded, i, GameMode::Race), race_scores[i]);
            assert_eq!(
                map_overall_best_score(&loaded, i),
                fs_scores[i].max(race_scores[i])
            );
        }

        // Out-of-range track_index clamps safely to NUM_TRACKS - 1 (index 5)
        let mut clamped_cfg = loaded;
        assert_eq!(map_high_score(&clamped_cfg, 99, GameMode::Freestyle), 640);
        assert!(record_and_persist_map_high_score(
            &mut clamped_cfg,
            99,
            GameMode::Freestyle,
            1500
        ));
        assert_eq!(
            map_high_score(&clamped_cfg, NUM_TRACKS - 1, GameMode::Freestyle),
            1500
        );
        assert_eq!(map_overall_best_score(&clamped_cfg, 99), 1500);

        // Zero-alloc badge formatting
        let mut badge_buf = [0u8; 16];
        assert_eq!(format_map_best_badge(0, &mut badge_buf), "BEST --");
        assert_eq!(format_map_best_badge(7, &mut badge_buf), "BEST 7");
        assert_eq!(format_map_best_badge(750, &mut badge_buf), "BEST 750");
        assert_eq!(
            format_map_best_badge(u32::MAX, &mut badge_buf),
            "BEST 4294967295"
        );

        // Single-map and all-map reset helper
        reset_map_high_scores(&mut clamped_cfg, Some(1));
        assert_eq!(map_high_score(&clamped_cfg, 1, GameMode::Freestyle), 0);
        assert_eq!(map_high_score(&clamped_cfg, 1, GameMode::Race), 0);
        assert_eq!(map_high_score(&clamped_cfg, 0, GameMode::Freestyle), 350);
        assert_eq!(map_high_score(&clamped_cfg, 4, GameMode::Freestyle), 1950);

        reset_map_high_scores(&mut clamped_cfg, None);
        for i in 0..NUM_TRACKS {
            assert_eq!(map_overall_best_score(&clamped_cfg, i), 0);
        }

        let _ = std::fs::remove_file(&path);
    }
}
