# skills.md — StickZero Engineering Playbook

High-signal context for AI coding agents working on **StickZero** (`/home/antigravity/TacoDelPaco/stickzero`). Read this first to locate code quickly, avoid regressions on the M5Stack CardputerZero, and keep builds fast and warning-free.

## 1. Architecture & Module Map

Zero external crates (`Cargo.toml` is `std`-only + raw Linux FFI in `src/linux_sys.rs`). Edition 2021, `opt-level = 3`, `lto = "fat"`, `codegen-units = 1`, `panic = "abort"`, `strip = true`. Target config in `.cargo/config.toml` builds static `aarch64-unknown-linux-musl` with `target-cpu=cortex-a53` and `rust-lld`.

| Module | Responsibility |
| --- | --- |
| `src/main.rs` | App state machine, 60 FPS loop, hardened 240 Hz physics accumulator (`dt.min(0.10)`, `MAX_SUBSTEPS = 24`, mid-loop stick refresh, chunked `bots.step`, 60 Hz DVR accumulator), `HdmiPerfGuard` wiring, CLI flags (`--bench`, `--hdmi-diag`, screenshot generators), menu routing |
| `src/config.rs` | Persistent config (`Config`), 8 quad presets (incl. Mobula6/Mobula7 Freestyle HD), battery packs, VTX power/channel/antenna, camera profiles, themes, rates, AUX bindings, per-map high scores |
| `src/linux_sys.rs` | Raw Linux `libc` / `ioctl` / DRM / evdev / hidraw / socket FFI bindings & ABI size tests |
| `src/math.rs` | `Vec3`, `Quat`, `clampf` (basis, integrate_body_omega, rotate) |
| `src/physics.rs` | 240 Hz quaternion flight dynamics, Actual Rates, acro/horizon/angle/IMU-simplified, duct momentum drag, ground/foliage snag, Turtle Mode, battery sag & thermals |
| `src/tracks.rs` | 6 tracks (Meadow Loop, Figure 8, Dive Tower, Bando, Whoop PVC, Playground) + obstacle & gate geometry |
| `src/gate_style.rs` | Gate role classification (`Active`, `UpNext`, normal) and theme/style RGB565 palettes |
| `src/bots.rs` | 2 AI rival bots using thrust-vector model, slew limits, motor lag, and race ranking |
| `src/scoring.rs` | Tiered Freestyle collision penalties (scrape −25, hit −50, crash −100, cooldown) and zero-I/O high-score fast path |
| `src/renderer.rs` | Software RGB565 3D rasterizer, 16-bit `1/z` Z-buffer, multi-core Cel-Shaded / Comic Ink / Classic styles, sky/ground band/LUT fills, 64K camera RGB565 LUTs, parallel RF/VTX & camera filters, HDZero/Betaflight OSD, menus |
| `src/workers.rs` | Zero-dep persistent stripe worker pool (`par_stripes`, up to 4 threads, zero heap alloc per dispatch, `SendPtr`/`SendMutPtr::as_ptr(&self)` helpers) |
| `src/font.rs` | Built-in 5×7 bitmap glyph table (`GLYPH_W`, `GLYPH_H`) |
| `src/png.rs` | Minimal zero-dep RGB565 PNG encoder (screenshots) |
| `src/display.rs` | `DisplayManager` (LCD + HDMI hotplug every 1.5 s, 20 Hz secondary SPI LCD mirror throttling on HDMI), `HdmiPerfGuard`, `FbDisplay`, parallel `Blitter` (16/24/32 bpp, integer scales 1/2/3/4 specialized), backlight control |
| `src/wayland.rs` | Raw Wayland wire-protocol client (`labwc-pi`, `xdg_shell`, `wp_viewporter`, double-buffered SHM, zero-alloc stack wire buffer) |
| `src/drm.rs` | Direct DRM/KMS mode selection (1080p default, 720p perf), CRTC activation, `DPMS=ON`, `RGB565` → `XRGB8888` fallback |
| `src/input.rs` | Evdev/joydev hot-plug, keyboard fallback, stick calibration wizard, AUX binder, zero-alloc `refresh_gamepad_axes`, `EVIOCSABS` fuzz/flat clearing |
| `src/hidraw.rs` | Raw `/dev/hidraw*` sidecar parser (recovers ELRS BLE CH8 / `A7+` axes dropped by `hid-input`) |
| `src/imu.rs` | Non-blocking background Bosch BMI270 IIO sysfs driver (disabled on CardputerZero Lite) |
| `src/bt.rs` | BlueZ BLE polling/latency stats & briefing state |
| `src/wifi.rs` | `rfkill`/net Wi-Fi toggle and `BT Auto-WiFi` pause/restore |
| `src/audio.rs` | Real-time synthesized motor audio matched to all 8 quad presets (index `0..=7`) |
| `src/dvr.rs` | RAM ring-buffer Blackbox DVR recording & `.szr` replay file management (quad index `0..=7`) |
| `src/dvr_export.rs` | Background replay export via `ffmpeg` (`.mp4`) or pure-Rust MJPEG `.avi` encoder |

## 2. Performance & Zero-Allocation Rules

- **Target hardware**: Raspberry Pi CM0 (4× Cortex-A53 @ 1 GHz, 512 MB LPDDR2). Every saved branch or heap alloc matters at 640×360 / 960×540.
- **Zero-alloc flight loop**: Never use `format!`, `.to_string()`, `String::new()`, or growing `Vec` inside per-frame flight/physics/OSD/Wayland paths.
  - Use `StackBuf<N>` (`src/renderer.rs`) with `use std::fmt::Write as _; let _ = write!(buf, ...);` for OSD strings (`draw_osd`).
  - Use fixed stack arrays `[u8; 16]` for timers (`Renderer::fmt_osd_time`) and `[u8; 52]` for Wayland commit wire messages.
- **Multi-core & post-process invariants**:
  - `workers::par_stripes` runs inline below `min_total` and distributes contiguous stripes across up to 4 threads (3 persistent workers + calling thread) with zero heap alloc per dispatch. Always call `SendPtr`/`SendMutPtr::as_ptr(&self)` inside closures (not `.0`) to avoid Rust 2021 disjoint field capture of raw pointers.
  - `fill_tri_z`, `fill_tri_flat`, and `fill_tri_z_hatched` split scanlines at `y_mid` and step edges incrementally.
  - `apply_cel_silhouette_ink` parallelizes interior rows with seam-excluded guard bands (`extra_px + 1`), 4-pixel empty-Z fast-skip, serial seam cleanup, and bottom border pass.
  - `apply_camera_hardware_profile` uses lazily-initialized 64K RGB565 LUTs; `apply_analog_filter` and `apply_hdzero_filter` precompute per-row RNG scratch (`analog_tear_scratch`, `hdz_slice_scratch`) sequentially before parallelizing row passes.
  - `Blitter::blit_16` / `blit_32` specialize integer scales `1..=4` (`as_chunks_mut::<N>()`) and parallelize when `out_w * out_h >= 500_000`.
  - `HdmiPerfGuard` tracks render+present `work_ms` (`ema_ms` `0.85/0.15`), stepping down (`960x540 → 640x360 → 480x270 → 320x170`) if `ema_ms > 13.8` (10 frames) or `work_ms > 16.0` (4 frames), and stepping up when `ema_ms < 8.5` (180 frames).
  - Hardened physics loop caps `dt <= 0.10 s` and `MAX_SUBSTEPS = 24`, refreshes live gamepad axes via `input.refresh_gamepad_axes()` every 4 substeps, steps `bots.step` in `<= 1/60 s` chunks, gates `dvr.record_frame` at 60 Hz (max 2/frame), and resets `phys_accum`/`dvr_rec_accum` on every entry to `AppScreen::Flying`.
- **Benchmark command**: `cargo run --release -- --bench` (600 frames Z-buf + 240 Hz physics + 1080p Blitter).
  - Reference x86_64 baseline (multi-core parallelized):
    - `320x170`: Classic `0.114 ms`, Cel-Shaded `0.201 ms`, Comic Ink `0.248 ms`
    - `640x360`: Classic `0.587 ms`, Cel-Shaded `0.643 ms`, Comic Ink `0.661 ms`
    - `960x540`: Cel-Shaded `0.744 ms`, Comic Ink `0.949 ms`, Full-FX HDZ Comic Ink `1.283 ms`
    - `Blit 960x540 → 1920x1080`: RGB565 `0.112 ms` | XRGB8888 `0.244 ms`
  - Treat any >5% slowdown across these modes as a regression.

## 3. Hardware, Display & Input Contracts

- **Display fallback order**: Wayland (`labwc-pi` + `wp_viewporter`) → direct DRM/KMS (`DPMS=ON`) → `fbdev` (unblank + forced mode activation for `fbcon=map:off`).
- **Display modes & overrides**: `Auto (Mirror)` (default, secondary SPI LCD throttled to 20 Hz while HDMI is active), `HDMI Only`, `LCD Only`; HDMI output `1080p` (default) or `720p` (perf); render sizes `320x170`, `640x360`, `960x540` (with `HdmiPerfGuard` fallback tier `480x270`). Diagnostics: `--hdmi-diag`. Env overrides: `STICKZERO_FBDEV`, `STICKZERO_HDMI_BACKEND`, `STICKZERO_BACKLIGHT_DIR`, `STICKZERO_AUDIO_DEV`, `STICKZERO_IIO_ROOT`.
- **CardputerZero keyboard (Fn-free)**: Left gimbal `F/X/Z/C`, right gimbal `K/N/B/M`, arm/disarm `Q`, Drone Workbench `Tab`, turtle mode `T` (disarmed), cycle flight mode `E` (DVR export), respawn `R` (Pause restart), re-zero IMU `Space` (DVR play/pause), pause / exit (0.7 s hold) `Esc`. Menu shortcuts: Main Menu row 0 `Z/C` toggles `Freestyle`/`Race`; Controller screen `B` opens AUX binder, `N` cycles multi-device controllers; DVR player `Z/C` seeks.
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
