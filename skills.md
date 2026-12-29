# skills.md — StickZero Engineering Playbook

High-signal context for AI coding agents working on **StickZero** (`/home/antigravity/TacoDelPaco/stickzero`). Read this first to locate code quickly, avoid regressions on the M5Stack CardputerZero, and keep builds fast and warning-free.

## 1. Architecture & Module Map

Zero external crates (`Cargo.toml` is `std`-only + raw Linux FFI in `src/linux_sys.rs`). Edition 2021, `opt-level = 3`, `lto = "fat"`, `codegen-units = 1`, `panic = "abort"`, `strip = true`. Target config in `.cargo/config.toml` builds static `aarch64-unknown-linux-musl` with `target-cpu=cortex-a53` and `rust-lld`.

| Module | Responsibility |
| --- | --- |
| `src/main.rs` | App state machine, 60 FPS loop, 240 Hz physics accumulator, CLI flags (`--bench`, `--hdmi-diag`, screenshot generators), menu routing |
| `src/config.rs` | Persistent config (`Config`), 7 quad presets, battery packs, VTX power/channel/antenna, camera profiles, themes, rates, AUX bindings, per-map high scores |
| `src/linux_sys.rs` | Raw Linux `libc` / `ioctl` / DRM / evdev / hidraw / socket FFI bindings & ABI size tests |
| `src/math.rs` | `Vec3`, `Quat`, `clampf` (basis, integrate_body_omega, rotate) |
| `src/physics.rs` | 240 Hz quaternion flight dynamics, Actual Rates, acro/horizon/angle/IMU-simplified, duct momentum drag, ground/foliage snag, Turtle Mode, battery sag & thermals |
| `src/tracks.rs` | 6 tracks (Meadow Loop, Figure 8, Dive Tower, Bando, Whoop PVC, Playground) + obstacle & gate geometry |
| `src/gate_style.rs` | Gate role classification (`Active`, `UpNext`, normal) and theme/style RGB565 palettes |
| `src/bots.rs` | 2 AI rival bots using thrust-vector model, slew limits, motor lag, and race ranking |
| `src/scoring.rs` | Tiered Freestyle collision penalties (scrape −25, hit −50, crash −100, cooldown) and zero-I/O high-score fast path |
| `src/renderer.rs` | Software RGB565 3D rasterizer, 16-bit `1/z` Z-buffer, Cel-Shaded / Comic Ink / Classic styles, sky/ground LUTs, RF/VTX & camera filters, HDZero/Betaflight OSD, menus |
| `src/font.rs` | Built-in 5×7 bitmap glyph table (`GLYPH_W`, `GLYPH_H`) |
| `src/png.rs` | Minimal zero-dep RGB565 PNG encoder (screenshots) |
| `src/display.rs` | `DisplayManager` (LCD + HDMI hotplug every 1.5 s), `FbDisplay`, `Blitter` (16/24/32 bpp, integer scales 1/2/3/4 specialized), backlight control |
| `src/wayland.rs` | Raw Wayland wire-protocol client (`labwc-pi`, `xdg_shell`, `wp_viewporter`, double-buffered SHM) |
| `src/drm.rs` | Direct DRM/KMS mode selection (1080p default, 720p perf), CRTC activation, `DPMS=ON`, `RGB565` → `XRGB8888` fallback |
| `src/input.rs` | Evdev/joydev hot-plug, keyboard fallback, stick calibration wizard, AUX binder, `EVIOCSABS` fuzz/flat clearing |
| `src/hidraw.rs` | Raw `/dev/hidraw*` sidecar parser (recovers ELRS BLE CH8 / `A7+` axes dropped by `hid-input`) |
| `src/imu.rs` | Non-blocking background Bosch BMI270 IIO sysfs driver (disabled on CardputerZero Lite) |
| `src/bt.rs` | BlueZ BLE polling/latency stats & briefing state |
| `src/wifi.rs` | `rfkill`/net Wi-Fi toggle and `BT Auto-WiFi` pause/restore |
| `src/audio.rs` | Real-time synthesized motor audio matched to quad presets |
| `src/dvr.rs` | RAM ring-buffer Blackbox DVR recording & `.szr` replay file management |
| `src/dvr_export.rs` | Background replay export via `ffmpeg` (`.mp4`) or pure-Rust MJPEG `.avi` encoder |

## 2. Performance & Zero-Allocation Rules

- **Target hardware**: Raspberry Pi CM0 (4× Cortex-A53 @ 1 GHz, 512 MB LPDDR2). Every saved branch or heap alloc matters at 640×360 / 960×540.
- **Zero-alloc flight loop**: Never use `format!`, `.to_string()`, `String::new()`, or growing `Vec` inside per-frame flight/physics/OSD paths.
  - Use `StackBuf<N>` (`src/renderer.rs`) with `use std::fmt::Write as _; let _ = write!(buf, ...);` for OSD strings (`draw_osd`).
  - Use fixed stack arrays `[u8; 16]` for timers (`Renderer::fmt_osd_time`) and VTX readouts.
- **Rasterizer & post-process invariants**:
  - `fill_tri_z` and `fill_tri_flat` split scanlines at `y_mid` and step edges incrementally (`xa_l += dxa_dy`). Keep inner pixel loops branch-minimal.
  - `apply_cel_silhouette_ink` splits interior `(0..h-1, 0..w-1)` from right/bottom borders and fast-skips `(z0 | z_r | z_d) == 0` pixels. Keep border handling in sync with interior logic.
  - `Blitter::blit_16` copies directly from `src_row` at `int_scale == Some(1)`; `blit_16` and `blit_32` specialize integer scales `2`, `3`, and `4` using `as_chunks_mut::<N>()`.
- **Benchmark command**: `cargo run --release -- --bench` (600 frames Z-buf + 240 Hz physics).
  - Reference x86_64 baseline (post-optimization):
    - `320x170`: Classic `0.288 ms`, Cel-Shaded `0.278 ms`, Comic Ink `0.340 ms` (down from `0.418 ms`)
    - `640x360`: Classic `1.017 ms`, Cel-Shaded `1.078 ms`, Comic Ink `1.275 ms` (down from `1.546 ms`)
    - `960x540`: Cel-Shaded `2.035 ms`, Comic Ink `2.439 ms` (down from `3.098 ms`)
  - Treat any >5% slowdown across these modes as a regression.

## 3. Hardware, Display & Input Contracts

- **Display fallback order**: Wayland (`labwc-pi` + `wp_viewporter`) → direct DRM/KMS (`DPMS=ON`) → `fbdev` (unblank + forced mode activation for `fbcon=map:off`).
- **Display modes & overrides**: `Auto (Mirror)` (default), `HDMI Only`, `LCD Only`; HDMI output `1080p` (default) or `720p` (perf); render sizes `320x170`, `640x360`, `960x540`. Diagnostics: `--hdmi-diag`. Env overrides: `STICKZERO_FBDEV`, `STICKZERO_HDMI_BACKEND`, `STICKZERO_BACKLIGHT_DIR`, `STICKZERO_AUDIO_DEV`, `STICKZERO_IIO_ROOT`.
- **CardputerZero keyboard (Fn-free)**: Left gimbal `F/X/Z/C`, right gimbal `K/N/B/M`, arm/disarm `Q`, Drone Workbench `Tab`, turtle mode `T` (disarmed), cycle flight mode `E`, respawn `R`, re-zero IMU `Space`, pause / exit (0.7 s hold) `Esc`.
- **IMU fallback**: BMI270 axes mapped to screen coordinates (`+x = +raw_y`, `+y = -raw_x`, `+z = +raw_z`). Disabled on CardputerZero Lite. Preserved when no controller is connected.
- **BLE & udev (`package.sh`)**: Installs `70-stickzero.rules` (`evdev` + `hidraw` + `rfkill`), `tmpfiles.d/stickzero.conf` (backlight & rfkill permissions), and BlueZ 7.5 ms BLE floor (`Min=6, Max=6, Latency=0, Timeout=600`).

## 4. Common Pitfalls & Anti-Patterns

- **Never add external crates** to `Cargo.toml`. Keep everything `std` + `src/linux_sys.rs`.
- **Do not use `#[allow(dead_code)]` to hide test-only helpers** — gate test-only APIs with `#[cfg(test)]` and delete genuinely unused code.
- **Avoid approximate math literals** (`6.283_185`, `1.570_796`) — use `std::f32::consts::{TAU, FRAC_PI_2, PI}` (clippy denies `approx_constant`).
- **Avoid `format!` in `draw_osd`**, redundant `&*renderer.fb` derefs, manual `div_ceil`, manual `Range::contains`, and `chunks_exact_mut` with constant literals (use `as_chunks_mut::<N>()`).
- **Keep version synced** across all 4 files when bumping: `Cargo.toml`, `package.sh`, `app-builder.json`, and `README.md`.
- **Test-side defaults**: Unit tests may mutate `Config::default()`, so run `cargo clippy --bin stickzero` for the strict zero-warning gate.
- **Preserve comments/docstrings** unrelated to your edits, and avoid stale task/workstream labels (describe module responsibilities directly).

## 5. Verification & Release Workflow

Run in order after every code change:

```bash
cargo test
cargo clippy --bin stickzero                                  # must be 0 errors, 0 warnings
cargo run --release -- --bench                                # check physics/render/blit perf
cargo build --release --target aarch64-unknown-linux-musl     # rustup target add aarch64-unknown-linux-musl
bash ./package.sh                                             # updates dist/stickzero_<version>_arm64.deb
```

Then stage all modified/new source files, docs, and the rebuilt `dist/stickzero_*_arm64.deb`, commit with a concise message, and push to `origin/main` (unless asked to use a branch/PR).
