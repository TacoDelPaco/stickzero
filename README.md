# StickZero

A minimal, zero-dependency, native **Rust** 3D FPV quadcopter simulator built specifically for the **M5Stack CardputerZero** (Raspberry Pi CM0, Quad-Core ARM Cortex-A53 @ 1 GHz, 512 MB RAM, 1.9" 320×170 ST7789v3 LCD).

Inspired by [StickTime-Pi](https://github.com/juricabi/sticktime-pi), **StickZero** replaces the Lua interpreter and desktop/GUI stack with a single statically-linked `aarch64-unknown-linux-musl` Rust binary that renders directly to CardputerZero's RGB565 framebuffer while reading Bluetooth or USB-C controllers over Linux `evdev`.

## Why Rust on CardputerZero?

StickTime-Pi runs `StickTime.lua` inside an embedded Lua 5.3 interpreter (designed for a Raspberry Pi 4, and noticeably slower on a Pi Zero 2 W / CM0). Writing the simulator natively in Rust gives major advantages on CardputerZero's limited hardware:

- **Zero interpreter overhead**: 6-DOF quaternion physics (240 Hz substeps) and 3D software rasterization compile directly to Cortex-A53 ARMv8 machine code.
- **Zero-allocation flight loop**: Pre-allocated 108.8 KB RGB565 framebuffer (`320 × 170 × 2`) and draw command buffer — no GC pauses, deterministic sub-millisecond frame times.
- **Zero external dependencies**: No Lua, no X11/Wayland, no SDL, no LVGL, no glibc version coupling.
- **Single static AArch64 binary**: ~400 KB stripped, < 4 MB RAM, instant startup.

## Features

- **6-DOF FPV Flight Physics (240 Hz)**:
  - **Flight Modes**: `ACRO` (full 3D flips/rolls/dives), `HORIZON` (self-leveling near center, full acro flips past 55%–85% stick), and `ANGLE` (self-leveling).
  - **7 Quad Presets & Drone-Matched Audio**: `Air75 II 75mm`, `Meteor75 Pro II`, `Mobula7 Freestyle HD` (Happymodel 75mm HDZero AIO5 + RS0802 25000KV + 40mm tri-blade), `65mm Whoop`, `3" Toothpick`, `5" Freestyle`, and `5" Racer` — each paired with its own synthesized motor pitch curve, harmonic timbre, propwash shudder, airflow noise, and ESC arming tone.
  - **Drone Tuning Menu** (*The Zone*-style real physical units): **Battery Pack** (`Lava II 480mAh`, `Lava II 580mAh`, `Lava II 680mAh`, `Stock`, `Off`), **Prop Wash** (`Off` / `Stock` / `Max`), **Weight (g)** (`15–1500 g` AUW), **Thrust (g)** (`40–8000 g` with live TWR readout), **Air Drag** (`0.05–1.00`), **Rotor Grip** (`0.00–1.00`), **Motor Lag (ms)** (`5–45 ms`), **Thr Mid** (`0.20–0.70`), and **Thr Expo** (`0.00–0.80`).
  - **Ducted Tinywhoop & Open-Prop Aerodynamics**: Axial inflow climb damping & descent cushion, translational lift, realistic ducted edgewise drag & thrust-coupled rotor H-force cornering bite (so 480/580/680mAh tinywhoops scrub throttle-cut glide tightly and carve corners crisply while still dropping and carrying real battery weight during zero-throttle freefalls and throws), ground friction & yaw-while-grounded, solid 3D gate collisions, and grounded **Turtle Mode**.
  - **Per-Axis Betaflight Actual Rates**: `ALL | ROLL | PITCH | YAW` sub-tabs inside `Settings → Rates` with independent Roll, Pitch, and Yaw tuning, `±10` stepping or direct manual numeric typing (`0-9`, `.`, `Bksp`, `Ent`), `Soft`/`Normal`/`Fast` presets, and a live 3-axis curve graph.
- **Per-Pixel 16-bit Z-Buffered 3D Engine & 6 Tracks**:
  - `Meadow Loop`, `Figure 8`, `Dive Tower`, `Bando`, `Whoop PVC` (tight 10-gate PVC pipe tinywhoop circuit with ribbed speed tunnel, split-S frame, dive cage & powerloop ladder), and `Playground` (freestyle park with twin-tower play fort, skybridge, slides, swing set, monkey bars, climber cube, basketball hoop, seesaw & flagpole) — solid 3D gate posts & beams that never clip or vanish.
- **3 Render Styles + 4 Flight Themes + 2 Menu UI Themes**:
  - Render Style (`Settings → System → Gfx Style`): **`Cel-Shaded`** *(default)* (Borderlands/WebFPVSimulator-inspired 3-band directional toon lighting, distance-weighted Z-buffer outer ink silhouettes, posterized banded sky, 3D-oriented hard-edged inked cumulus clouds, and flat ground drop shadows), **`Comic Ink`** (full cel-shading + drawn diagonal pen hatching in shade & cross-hatching in deep shadow), and **`Classic`** (original flat-shaded StickZero look).
  - Flight Themes: `Summer`, `Evening`, `Night`, and two-pass hidden-line neon `Wireframe` (strictly occluded dark hologram walls with neon edges vs glowing orange/yellow gates and emerald green ground grid).
  - Menus: **Monokai** (default) and **StickTime** UI themes toggleable in Settings.
- **Authentic Betaflight & HDZero OSD + Camera FOV Presets + Post-Flight Stats**: Clean flight timer, throttle %, mAh used, cell voltage, craft name, speed/altitude, blinking `REC` dot during DVR capture (raised cleanly above the `IMU` label in IMU Easy mode), selectable **FPV Camera FOV Presets** (`90° Classic`, `110° Sim`, `120° Freestyle`, `130° HDZero`, `141° Air 4:3`, `155° DJI O3/O4`, `160° C03/Ant`, `173° Air 16:9`), toggleable **Stick OSD** (`Off` / `On (Dot)` / `Trails`), toggleable `Debug OSD` (FPS/ms), optional NTSC/RF `Analog FX`, automatic **HDZero Digital-Analog Filter + HDZero Goggle OSD** (`R1 720P60`, `25MW`/`200MW`, live AIO5 VTX temp, 4-antenna diversity RSSI `HDZ %`, crisp MSP reticle, horizontal slice digital sparklies & YUV chroma glitch interference) toggled when flying the **Mobula7 Freestyle HD**, and Betaflight post-flight stats card on disarm or empty pack.
- **Background Blackbox DVR & Video Export (`.mp4` / `.avi`)**:
  - **`Auto DVR`** (`Settings → System`, ON by default) records every flight at 60 Hz into a pre-allocated 5-minute RAM ring buffer (~1.15 MB, **0% FPS impact** and zero microSD I/O during flight) and auto-saves `.szr` replays on disarm/exit (keeping the newest 24 flights).
  - **60 FPS In-App Replay Viewer** (`Main Menu → DVR REPLAY` or `Pause → WATCH REPLAY`): Play/pause (`Space`/`Ent`), seek `-3s/+3s` or frame-step while paused (`Z`/`C`), speed control (`0.25x`–`2.0x` via `F`/`X`), and clean HUD toggle (`Tab`).
  - **One-Key Video Export (`E` → `~/StickZero-DVR/`)**: Automatically detects `ffmpeg` on CardputerZero and pipes `640×360 @ 30 FPS` frames directly to H.264/MPEG4 **`.mp4`**; if `ffmpeg` is not installed, seamlessly falls back to a built-in, zero-dependency pure-Rust Baseline JPEG 4:2:0 **MJPEG `.avi`** encoder (`320×170 @ 30 FPS` with full seek index).
- **Bluetooth & USB-C Controller Support (EdgeTX / ELRS / Gamepads)**:
  - Hot-plugs standard Linux `evdev` controllers automatically every 1.5s, including **RadioMaster Pocket** (`RM Pocket`), EdgeTX USB Joysticks, ELRS BLE Joysticks, Xbox, PlayStation, Switch Pro, and 8BitDo.
  - Built-in 4-step **Stick Calibration (`C`)** and 3-step **AUX Switch/Button Binder (`B`)** for **Arm/Disarm**, **3-pos Flight Mode (`ACRO`/`HORIZON`/`ANGLE`)**, and **Turtle Mode**.
  - **Automatic Bluetooth Wi-Fi Pause & In-Menu Wi-Fi Toggle**: `BT Auto-WiFi` (on by default) automatically pauses CardputerZero's shared 2.4 GHz Wi-Fi radio during Bluetooth flight sessions and restores it on returning to the Main Menu or exiting (even after a hard kill), plus a manual **Wi-Fi** toggle right inside `Controller` and `Settings → System`.
  - **CardputerZero IMU Simplified Flight (No Controller Fallback)**: Automatically reads the onboard **Bosch BMI270** over Linux IIO when no controller is connected — tilt forward/back and left/right to fly with 38° self-leveling, coordinated bank-to-turn yaw, auto-hover altitude hold (`F`/`Up` climb, `X`/`Down` descend/land, `Z`/`C` manual yaw, `Space` re-zero tilt), and a dedicated simplified OSD stick layout (vertical altitude/hover gauge + single `IMU` tilt reticle). On **CardputerZero Lite** or hardware without an IMU sensor, StickZero warns on launch that a controller is required to fly.
  - **Fn-free CardputerZero Keyboard Controls (Keyboard-Only Menus)**: Menus are controlled exclusively via the keyboard (radio sticks/switches never accidentally scroll or trigger menus): `F/X/Z/C` or Arrow keys in menus and for the **Left Gimbal** (Throttle/Yaw) in flight; **`K/B/N/M`** for the **Right Gimbal** (`K` pitch fwd, `N` pitch back, `B` roll left, `M` roll right); `Space` zero IMU, `Tab` arm/disarm, `E` mode cycle (disabled in IMU mode), `T` turtle, `R` respawn, **Short `Esc`** pause/back, **Long `Esc` (0.7s)** clean exit to APPLaunch.

## Building & Packaging

```bash
# 1. Run unit tests & performance benchmark on host
cargo test
cargo run --release -- --bench

# 2. Cross-compile static AArch64 binary for CardputerZero
cargo build --release --target aarch64-unknown-linux-musl

# 3. Build CardputerZero APPLaunch .deb package
bash ./package.sh
```

## Installing on CardputerZero

### Option A: One-line install directly on CardputerZero (over Wi-Fi)

```bash
curl -fLO https://raw.githubusercontent.com/TacoDelPaco/stickzero/main/dist/stickzero_0.2.0_arm64.deb \
  && sudo dpkg -i stickzero_0.2.0_arm64.deb \
  && systemctl --user restart APPLaunch.service
```

### Option B: Deploy from your PC via SSH or ADB

```bash
./deploy.sh pi@cardputerzero.local
# or
./deploy.sh adb
```

### Low-Latency Bluetooth Controller Setup (ELRS BLE & Gamepads)

StickZero drains controller `evdev` + sibling `/dev/hidraw*` packets strictly to `EAGAIN` on a dedicated zero-contention background thread, decodes **Bluetooth RC radios & `hid-generic` controllers straight from zero-fuzz `/dev/hidraw*`** (recovering ELRS BLE CH8 `SD` onto `A7+`), clears Linux kernel `evdev` per-axis `fuzz`/`flat` via `EVIOCSABS` for non-hidraw controllers, replaces the old 4% hard deadband with a smooth 0.5% RC gimbal deadzone (0% on full-range RC throttle), stops lingering `bluetoothctl` discovery scans + requests a 7.50 ms `hcitool lecup` interval on connect, displays live BT packet rate / gap / burst / backend (`RAW` / `EV0` / `EVD` / `JS`) telemetry in `Controller → DEBUG`, and shows a one-time **ELRS Bluetooth Briefing** modal on first-time Bluetooth setup (reopenable anytime via `Controller → ELRS BT`).

Installing the `.deb` package automatically configures `/usr/lib/udev/rules.d/70-stickzero.rules` (for non-root `/dev/hidraw*` and `evdev` `O_RDWR` access) and locks `/etc/bluetooth/main.conf` (`[General] FastConnectable = true`, `[LE]`) plus already-paired BLE controller `/var/lib/bluetooth/*/*/info` (`[ConnectionParameters]`) to the **strict 7.50 ms BLE floor** (`Min=6, Max=6, Latency=0, Timeout=600`). For best wireless responsiveness:

1. **ExpressLRS BLE Joystick (RadioMaster Pocket, etc.)**: Create a dedicated `SIM` model, open `SYS → ExpressLRS`, set **Packet Rate** to **`50Hz`** (best on Pi CM0 — BLE Joystick sends all 8 channels at full 16-bit resolution directly from CRSF even at `50Hz`, and 20 ms spacing prevents ESP32 NimBLE TX FIFO queuing if the CYW4343x chip skips an interval; `100Hz Full` also works if `Controller → DEBUG` stays at `BST:1–2`), **Switch Mode** to **`8ch`**, and **Telem Ratio** to **`Off`**, then select **`[BLE Joystick]`** and **hold `RTN`** to exit the Lua script while keeping BLE running.
2. **Reconnect once after updating `.deb`**: Power-cycle / reconnect your Bluetooth radio so BlueZ negotiates the tightened 7.50 ms connection interval, and verify `RAW` (or `EV0`) + `BST:1` in `Controller → DEBUG`.
3. **2.4 GHz Wi-Fi / BT Coexistence (Automatic!)**: CardputerZero's Pi CM0 shares one 2.4 GHz radio (`CYW4343x`) for Wi-Fi and Bluetooth — StickZero's **`BT Auto-WiFi`** (enabled by default in `Settings → System`) automatically pauses Wi-Fi while you fly on Bluetooth and restores it when you return to the Main Menu or exit (and you can also toggle **Wi-Fi** manually anytime from `Controller` or `Settings → System`). Even at the 7.50 ms BLE spec floor, BLE HID through the CM0 Broadcom radio + BlueZ `uhid` has an inherent ~20–35 ms wireless floor; flip the USB switch to **Host** for ~1 ms wired USB-C input.

### Display Detection & Mini-HDMI Output

StickZero automatically detects CardputerZero's built-in 320×170 ST7789v3 LCD (honoring `APPLAUNCH_LINUX_FBDEV_DEVICE`, `LV_LINUX_FBDEV_DEVICE`, `/proc/fb`, and `/dev/fb_lcd`) **and** supports live-hotplug **Mini-HDMI output** to TVs, monitors, and HDMI-in FPV goggles with zero external dependencies:

- **Display Modes (`Settings → Display`)**:
  - **`Auto (Mirror)`** *(default)*: Mirrors to HDMI automatically whenever a monitor/goggles are plugged in (hotplug checked every 1.5s) while keeping the built-in 1.9" LCD active (downscaled cleanly from HDMI resolution when dimmed/on, or paused when `HDMI LCD` is `Off`).
  - **`HDMI Only`**: Outputs exclusively to HDMI and displays a static status card on the 1.9" LCD to save SPI bandwidth and battery; automatically returns to the built-in LCD if HDMI is unplugged.
  - **`LCD Only`**: Renders strictly to the 1.9" LCD and ignores HDMI.
- **HDMI Render Resolution (`Settings → HDMI Res`)**:
  - **`640×360 (16:9)`** *(default)*: Renders true 16:9 HD (~4.2× sharper than `320×170`) with **zero black letterbox bars** (exact 2× integer scale to 720p, exact 3× to 1080p) at locked 60 FPS on Pi CM0.
  - **`960×540 (qHD)`**: Extra-sharp 16:9 render (exact 2× integer scale to 1080p).
  - **`320×170 (1x)`**: Native LCD resolution for lowest CPU & power draw.
- **Battery-Saving LCD Backlight (`Settings → HDMI LCD`)**:
  - **`Dim (12%)`** *(default)*: Automatically dims CardputerZero's ST7789v3 PWM backlight (`/sys/class/backlight/backlight/brightness`) to ~12% while HDMI is active and restores your original brightness on unplug or exit.
  - **`Off (0%)`**: Turns the built-in LCD backlight completely off and pauses 60 Hz SPI transfers while HDMI is active for maximum battery life; automatically restores brightness on unplug or exit.
  - **`Keep On`**: Leaves the built-in LCD backlight untouched.
- **Zero-Dependency HDMI Backends (auto-selected in order)**:
  1. **Wayland (`WL`)**: Connects directly to stock CardputerZero's `labwc-pi` compositor (`wayland-0`) fullscreen on the HDMI output, using `wp_viewporter` for GPU-accelerated scaling (<0.15 ms CPU) and non-blocking double-buffered `wl_shm` that resizes live with `HDMI Res`.
  2. **DRM/KMS (`DRM`)**: Drives `/dev/dri/card*` `HDMI-A`/`HDMI-B` directly when no compositor owns DRM master (headless / `lightdm` disabled / Raspberry Pi OS Lite), preferring **1280×720 @ 60 Hz** (exact 2× integer scale of `640×360`) and 16-bit `DRM_FORMAT_RGB565` with automatic `XRGB8888` fallback and clean CRTC restore on exit.
  3. **Linux fbdev (`FB`)**: Fast LUT + row-repeat scaled blitting for 16-bit RGB565, 24-bit RGB888, and 32-bit XRGB8888/XBGR8888 framebuffers (`vc4drmfb`, `BCM2708 FB`, `simpledrm`).
- **Optional Environment Overrides**:
  - `STICKZERO_FBDEV=/dev/fbX` — force a single specific framebuffer device.
  - `STICKZERO_HDMI_BACKEND=wayland|drm|fbdev` — force a specific HDMI backend.
  - `STICKZERO_BACKLIGHT_DIR=/sys/class/backlight/<name>` — override LCD backlight sysfs directory.
  - `STICKZERO_AUDIO_DEV=plughw:CARD=vc4hdmi,DEV=0` — override ALSA `aplay -D` device (e.g. for HDMI audio on ALSA-only setups).
