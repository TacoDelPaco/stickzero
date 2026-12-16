# StickZero

A zero-dependency, native **Rust** 3D FPV quadcopter simulator for the **M5Stack CardputerZero** (Raspberry Pi CM0, 4× Cortex-A53 @ 1 GHz, 512 MB RAM, 1.9" 320×170 ST7789v3 LCD + Mini-HDMI).

Inspired by [StickTime-Pi](https://github.com/juricabi/sticktime-pi), StickZero ships as a single ~400 KB statically-linked `aarch64-unknown-linux-musl` binary: no Lua, SDL, X11 or external crates. It runs 240 Hz quaternion physics and a 60 FPS Z-buffered software rasterizer, and the flight loop makes no allocations per frame.

## Features

### Flight physics (240 Hz)
- **Modes:** `ACRO`, `HORIZON` and `ANGLE`, plus an **IMU Simplified** fallback (BMI270 tilt-to-fly with 38° self-leveling) when no controller is connected.
- **Circular stick model:** roll and pitch are clamped to a circle and use radial Betaflight Actual Rates. Corner deflection no longer doubles the rotation rate. Self-leveling uses a shortest-arc controller, so diagonal stick inputs can't flip or spin the quad.
- **Momentum-preserving aero:** translational lift while banked lets throttle carry a sideways throw or trippy spin instead of dropping out. Ducted-whoop and open-prop drag, propwash, and inflow climb and descent damping are modelled.
- **Ground contact:** sliding and skidding friction scale with all-up weight, so heavy builds slide further.
- **Betaflight-style Turtle Mode (`T` / AUX):** works only while disarmed. Arm in turtle mode, then deflect a stick to flip; the power is proportional to the deflection.
- **Battery and thermals:**
  - Voltage sag under load, plus idle VTX drain while disarmed.
  - Motor and ESC core temperature, with an overheat warning and thrust derate (86 °C trigger, 80 °C recovery).
  - Battery temperature is tracked as well.
  - Vbat sag compensation is **not** applied: thrust falls as voltage drops. Thrust linearization is **not** applied: the motor curve is non-linear.
- **7 quad presets** (Air75 II, Meteor75 Pro II, Mobula7 HD, 65 mm Whoop, 3" Toothpick, 5" Freestyle, 5" Racer), each with matched motor audio. The **Drone Workbench** sets battery pack, prop wash, weight, thrust, drag, grip, motor lag, throttle mid and expo, and **VTX power**.

### Game modes and scoring
- **Race / Timed:** the OSD shows lap timing and total elapsed time. Two optional AI rival bots fly a thrust-vector model with a limited attitude slew rate and motor lag, so they carry real momentum, bank into corners and look ahead to the next gate.
- **Freestyle:** trick scoring with collision penalties. A scrape costs 25 points, a solid hit 50, and a hard crash 100, with a cooldown between penalties.
- **Per-map high scores:** the best score for each map and mode is saved to the config file and shown in the briefing.

### Maps and gates
- **6 tracks:** Meadow Loop, Figure 8, Dive Tower (dive gate moved further from the tower), Bando, Whoop PVC (pipes rescaled to 8–11 cm, true to whoop scale), and Playground.
- **Playground obstacles:** a hollow, diveable basketball hoop, a second hoop, a tire swing, a three-arch tunnel and a two-tier arch.
- **Gate highlighting:** the active gate is clearly highlighted in every theme (neon lime with a banner in Wireframe), and the gate after it glows faintly.

### OSD, camera and display
- **Betaflight / HDZero-style OSD:** timer, throttle, mAh, cell voltage, speed and altitude. **VTX power and temperature** appear top-right on every drone. Temperature and bot name tags each have their own toggle (`Settings → OSD`).
- **Camera profiles** (`Settings → Camera`): Auto, C03, Pinchy Fisheye, Air Cam WDR and HDZero 720p, each with its own lens distortion and image look. Selectable FOV presets go from 90° to 173°.
- **Props in view:** propellers become visible in the camera feed at low camera tilt angles.
- **VTX power** (Pit / 25 / 100 / 200 / 400 mW) changes RF range, occlusion breakup and idle current draw.
- **End-of-flight stats:** Betaflight-style stats open automatically when you disarm on a low battery or the pack runs empty.
- **Render styles:** Cel-Shaded (default), Comic Ink and Classic. Flight themes: Summer, Evening, Night and Wireframe. Menu themes: Monokai, StickTime and **OLED Black** (`#000000` background). **OLED Care** (`Settings → System`) adds ±2 px OSD/UI pixel shift, dimmed OSD and true-black menu backdrops.
- **Blackbox DVR:** RAM ring-buffer recording, an in-app replay viewer, and one-key export (`E`) to `.mp4` via ffmpeg, or to the built-in MJPEG `.avi` encoder if ffmpeg isn't installed.

## Controls (CardputerZero keyboard, Fn-free)

| Key | Flight | Menus |
| --- | --- | --- |
| `F` / `X` / `Z` / `C` | Left gimbal: throttle up/down, yaw | Navigate |
| `K` / `N` / `B` / `M` | Right gimbal: pitch fwd/back, roll L/R | — |
| `Q` | Arm / disarm | — |
| `Tab` | Open Drone Workbench | Next tab/row |
| `T` | Turtle mode (disarmed only) | — |
| `E` | Cycle flight mode | — |
| `R` | Respawn | — |
| `Space` | Re-zero IMU | Select |
| `Esc` short / long (0.7 s) | Pause / exit to APPLaunch | Back |

Controllers: Bluetooth or USB evdev devices are hot-plugged (RadioMaster Pocket / EdgeTX, ELRS BLE, Xbox, PlayStation, Switch Pro, 8BitDo). The controller menu has stick calibration (`C`) and an AUX binder (`B`) for Arm, 3-position Mode and Turtle. `BT Auto-WiFi` pauses the shared 2.4 GHz Wi-Fi radio while you fly over Bluetooth.

## Display output
- **Modes:** `Auto (Mirror)` (default), `HDMI Only` and `LCD Only`. HDMI hotplug is checked every 1.5 s.
- **HDMI output mode** (`Settings → System → HDMI Mode`): **1080p** is the default and **720p** is the lower-load option. The render resolution can be 320×170, 640×360 or 960×540.
- **Backends, tried in order:** Wayland (`labwc-pi`, `wp_viewporter`), then DRM/KMS, then fbdev. The LCD backlight can stay on, dim to 12% or turn off while HDMI is active.
- **Environment overrides:** `STICKZERO_FBDEV`, `STICKZERO_HDMI_BACKEND=wayland|drm|fbdev`, `STICKZERO_BACKLIGHT_DIR`, `STICKZERO_AUDIO_DEV`.

## Build and install

```bash
cargo test
cargo run --release -- --bench
cargo build --release --target aarch64-unknown-linux-musl
bash ./package.sh            # -> dist/stickzero_0.2.1_arm64.deb
```

To install on the CardputerZero:

```bash
curl -fLO https://raw.githubusercontent.com/TacoDelPaco/stickzero/main/dist/stickzero_0.2.1_arm64.deb \
  && sudo dpkg -i stickzero_0.2.1_arm64.deb \
  && systemctl --user restart APPLaunch.service
# or from a PC:  ./deploy.sh pi@cardputerzero.local   |   ./deploy.sh adb
```

The `.deb` installs udev rules for non-root `hidraw` and `evdev` access, and sets BlueZ to a 7.5 ms BLE connection interval. For an ELRS BLE Joystick, set `Packet Rate` to `50Hz` (`Wide`/`Hybrid`) or `100Hz Full` (`8ch`), then select `BLE Joystick`.
