# StickZero

A zero-dependency, native **Rust** 3D FPV quadcopter simulator for the **M5Stack CardputerZero** (Raspberry Pi CM0, 4× Cortex-A53 @ 1 GHz, 512 MB RAM, 1.9" 320×170 ST7789v3 LCD + Mini-HDMI).

Inspired by [StickTime-Pi](https://github.com/juricabi/sticktime-pi), StickZero ships as a single statically-linked `aarch64-unknown-linux-musl` binary with zero external crates: no Lua, SDL, X11, or runtime library dependencies. It runs 240 Hz quaternion physics and a 60 FPS Z-buffered software rasterizer, and the flight loop makes no allocations per frame.

## Features

### Flight physics (240 Hz)
- **Modes:** `ACRO`, `HORIZON` and `ANGLE`, plus an **IMU Simplified** fallback (BMI270 tilt-to-fly with 38° self-leveling) when no controller is connected.
- **Circular stick model & Actual Rates:** roll and pitch are clamped to a circle and use radial Betaflight Actual Rates (with `0.00`–`1.00` decimal expo display). Corner deflection does not double rotation rate, and self-leveling uses a shortest-arc controller.
- **Planted tinywhoop & freestyle aero:** ducted-whoop momentum drag eliminates ice-skating drift and floatiness, throttle-cut freefall drops with crisp weight, and sideways flight lift transitions smoothly across bank and momentum regimes.
- **Ground & foliage contact:** sliding/skidding friction scales with all-up weight, and tree canopy tops apply branch-snag drag on foliage contact.
- **Betaflight-style Turtle Mode (`T` / AUX):** works while disarmed (including on elevated surfaces). Arm in turtle mode, then deflect a stick to flip; power scales with deflection.
- **Battery and thermals:**
  - Voltage sag under load, plus idle VTX drain while disarmed.
  - Motor and ESC core temperature, with an overheat warning and thrust derate (86 °C trigger, 80 °C recovery).
  - Vbat sag compensation and thrust linearization are **not** applied, preserving realistic sag and non-linear throttle curves.
- **8 quad presets** (Air75 II, Meteor75 Pro II, Mobula7 HD, Mobula6 HD, 65 mm Whoop, 3" Toothpick, 5" Freestyle, 5" Racer), each with matched motor audio. The **Drone Workbench** (`Tab`) tunes battery pack, prop wash, weight, thrust, drag, grip, motor lag, throttle mid/expo, **VTX power**, **VTX channel**, and **FPV antenna**.

### Game modes and scoring
- **Race / Timed:** the OSD shows lap timing and total elapsed time. Two optional AI rival bots fly a thrust-vector model with attitude slew limits and motor lag, carrying real momentum through corners.
- **Freestyle:** trick scoring with collision penalties (scrape −25, hit −50, hard crash −100, with cooldown).
- **Per-map high scores:** best scores for each map and mode are saved to config and shown in the briefing.

### Maps and gates
- **6 tracks:** Meadow Loop, Figure 8, Dive Tower, Bando, Whoop PVC (true 8–11 cm whoop-scale pipes), and Playground.
- **Playground obstacles:** hollow diveable basketball hoops, tire swing, three-arch tunnel, and two-tier arch.
- **Gate highlighting:** the active gate is highlighted in every theme, and the next gate glows softly ahead.

### OSD, camera, RF, and display
- **Betaflight / HDZero-style OSD:** timer, throttle, mAh, cell voltage, speed, altitude, **VTX power/channel**, and **temperature** (with individual toggles in `Settings → OSD`).
- **RF & VTX simulation:** selectable VTX power (`Pit` / `25` / `100` / `200` / `400 mW`), VTX channels, and FPV antennas with altitude-aware RF cutout and obstacle NLOS breakup.
- **Camera profiles** (`Settings → Camera`): Auto, C03, Pinchy Fisheye, Air Cam WDR, and HDZero 720p, with FOV presets from 90° to 173° and props visible at low camera tilt angles.
- **End-of-flight stats:** Betaflight-style summary opens automatically when the battery pack runs empty.
- **Render styles & themes:** Cel-Shaded (default), Comic Ink, and Classic. Flight themes: Summer, Evening, Night, and Wireframe. Menu themes: Monokai, StickTime, and **OLED Black** (`#000000`). **OLED Care** (`Settings → System`) adds ±2 px OSD/UI pixel shift, dimmed OSD, and true-black menu backdrops.
- **Blackbox DVR:** RAM ring-buffer recording, in-app replay viewer (`[Spc]` pause, `[Z/C]` seek), and one-key export (`E`) to `.mp4` via ffmpeg or the built-in pure-Rust MJPEG `.avi` encoder.

## Controls (CardputerZero keyboard, Fn-free)

| Key | Flight | Menus |
| --- | --- | --- |
| `F` / `X` / `Z` / `C` | Left gimbal: throttle up/down, yaw | Navigate (`Z/C` toggles mode on `FLY NOW`) |
| `K` / `N` / `B` / `M` | Right gimbal: pitch fwd/back, roll L/R | `B` AUX binder, `N` next dev (Controller) |
| `Q` | Arm / disarm | — |
| `Tab` | Open Drone Workbench | Next tab/row |
| `T` | Turtle mode (disarmed only) | — |
| `E` | Cycle flight mode | Export replay (DVR) |
| `R` | Respawn | Restart run (Pause) |
| `Space` | Re-zero IMU | Select / Play-Pause (DVR) |
| `Esc` short / long (0.7 s) | Pause / exit to APPLaunch | Back |

Controllers: Bluetooth or USB evdev/hidraw devices are hot-plugged (RadioMaster Pocket / EdgeTX, ELRS BLE, Xbox, PlayStation, Switch Pro, 8BitDo). The controller menu includes stick calibration, an AUX binder (`B`) for Arm, 3-position Mode, Turtle, and quick Respawn, and device switching (`N`). `BT Auto-WiFi` pauses the shared 2.4 GHz Wi-Fi radio while flying over Bluetooth.

## Display output
- **Modes:** `Auto (Mirror)` (default, throttles secondary SPI LCD mirroring to 20 Hz while HDMI is active), `HDMI Only`, and `LCD Only`. HDMI hotplug is checked every 1.5 s (with live DRM connector probing on startup and settings changes).
- **HDMI output mode** (`Settings → System → HDMI Mode`): progressive **1080p** (default) or **720p** (performance), with automatic fallback across progressive modes, CRTCs, and `RGB565` → `XRGB8888`. Render resolution can be 320×170, 640×360, or 960×540, accelerated across all 4 cores with an adaptive 60 FPS resolution guard (`HdmiPerfGuard`) that steps down (`960×540 → 640×360 → 480×270 → 320×170`) under sustained load to protect 60 FPS physics.
- **Backends, tried in order:** Wayland (`labwc-pi`, `wp_viewporter`), then direct DRM/KMS (with `DPMS=ON`), then fbdev (with unblank and forced mode activation for `fbcon=map:off`). The LCD backlight can stay on, dim to 12%, or turn off while HDMI is active.
- **Diagnostics & overrides:** run `/usr/share/APPLaunch/bin/stickzero --hdmi-diag` to inspect DRM/Wayland/fbdev HDMI state; override via `STICKZERO_FBDEV`, `STICKZERO_HDMI_BACKEND=wayland|drm|fbdev`, `STICKZERO_BACKLIGHT_DIR`, `STICKZERO_AUDIO_DEV`.

## Build and install

```bash
cargo test
cargo run --release -- --bench
cargo build --release --target aarch64-unknown-linux-musl
bash ./package.sh            # -> dist/stickzero_0.2.2_arm64.deb
```

To install on the CardputerZero:

```bash
curl -fLO https://raw.githubusercontent.com/TacoDelPaco/stickzero/main/dist/stickzero_0.2.2_arm64.deb \
  && sudo dpkg -i stickzero_0.2.2_arm64.deb \
  && systemctl --user restart APPLaunch.service
# or from a PC:  ./deploy.sh pi@cardputerzero.local   |   ./deploy.sh adb
```

The `.deb` installs udev rules for non-root `hidraw` and `evdev` access, and configures BlueZ for a 7.5 ms BLE connection interval. For an ELRS BLE Joystick, set `Packet Rate` to `50Hz` (`Wide`/`Hybrid`) or `100Hz Full` (`8ch`), then select `BLE Joystick`.
