//! StickZero — Minimal native Rust 3D FPV quadcopter simulator for M5Stack CardputerZero.
//!
//! Designed for low-latency flight on CardputerZero's Raspberry Pi CM0 (Quad Cortex-A53 @ 1GHz)
//! and 320x170 ST7789v3 LCD over Linux fbdev, with USB-C & Bluetooth controller support.

mod audio;
mod bots;
mod bt;
mod config;
mod display;
mod drm;
mod dvr;
mod dvr_export;
mod font;
mod gate_style;
mod hidraw;
mod imu;
mod input;
mod linux_sys;
mod math;
mod physics;
mod png;
mod renderer;
mod scoring;
mod tracks;
mod wayland;
mod wifi;
mod workers;

use audio::AudioEngine;
use bots::BotSwarm;
use bt::{BtScanUi, BtScanner};
use config::{
    next_race_laps, prev_race_laps, AuxBinding, BatteryPack, CameraProfile, Config, FlightMode,
    FovPreset, HdmiOutputMode, HdmiResolution, RateAxisTab, RateField, RenderStyle, StickOverlay,
    ThrottleMode, UiTheme, VisualTheme, VtxAntenna, VtxChannel, VtxPower,
};
use display::{Blitter, DisplayManager, HdmiPerfGuard, PixelLayout, SCREEN_H, SCREEN_W};
use dvr::{DvrRecorder, ReplayClip, ReplayEntry};
use dvr_export::ExportJob;
use input::{FlightControlSource, InputManager};
use linux_sys::{signal, SIGINT, SIGTERM};
use math::{Quat, Vec3};
use physics::{QuadState, StickInput, PHYSICS_DT};
use renderer::{controller_actions, ControllerAction, Renderer, SettingsTab};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};
use tracks::TRACKS;
use wifi::{WifiManager, WifiUi};

static RUNNING: AtomicBool = AtomicBool::new(true);

extern "C" fn handle_signal(_sig: i32) {
    RUNNING.store(false, Ordering::SeqCst);
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum AppScreen {
    ControllerWarning,
    BtBriefing,
    ImuBriefing,
    MainMenu,
    DroneTuning,
    DvrBrowser,
    DvrPlayer,
    Flying,
    Paused,
    Settings,
    Controller,
}

fn run_benchmark() {
    let mut cfg = Config::default();
    let mut renderer = Renderer::new();
    let track = &TRACKS[3]; // Bando (heaviest geometry)
    let mut quad = QuadState::spawn(track, &cfg);
    quad.pos = Vec3::new(0.0, 5.0, 10.0);
    quad.vel = Vec3::new(0.0, 0.0, 18.0);
    quad.on_ground = false;

    const FRAMES: usize = 600;
    let cases = [
        (HdmiResolution::Native320, RenderStyle::Classic, StickOverlay::Trails),
        (HdmiResolution::Native320, RenderStyle::CelShaded, StickOverlay::Trails),
        (HdmiResolution::Native320, RenderStyle::ComicInk, StickOverlay::Trails),
        (HdmiResolution::Hd640, RenderStyle::Classic, StickOverlay::Trails),
        (HdmiResolution::Hd640, RenderStyle::CelShaded, StickOverlay::Trails),
        (HdmiResolution::Hd640, RenderStyle::ComicInk, StickOverlay::Trails),
        (HdmiResolution::Qhd960, RenderStyle::CelShaded, StickOverlay::Trails),
        (HdmiResolution::Qhd960, RenderStyle::ComicInk, StickOverlay::Trails),
    ];
    for (res, style, overlay) in cases {
        let (w, h) = res.dimensions();
        renderer.set_size(w, h);
        cfg.render_style = style;
        cfg.stick_overlay = overlay;
        renderer.reset_stick_trail();
        let t0 = Instant::now();
        for f in 0..FRAMES {
            let phase = (f as f32) * 0.12;
            let sticks = StickInput {
                throttle: 0.52 + 0.12 * phase.sin(),
                yaw: 0.18 * phase.cos(),
                pitch: 0.22 * (phase * 1.3).sin(),
                roll: 0.28 * (phase * 0.9).cos(),
            };
            for _ in 0..4 {
                quad.step(sticks, &mut cfg, track);
            }
            renderer.render_flight(&quad, &cfg, track, sticks, 60, 1.0);
        }
        let elapsed = t0.elapsed();
        let ms_per_frame = elapsed.as_secs_f64() * 1000.0 / (FRAMES as f64);
        let fps = 1000.0 / ms_per_frame;
        println!(
            "StickZero benchmark [{:3}x{:<3} | Style: {:10} | OSD: {:6}] ({} frames Z-buf + 240Hz): {:.3} ms/frame ({:.0} FPS)",
            w, h, style.name(), overlay.name(), FRAMES, ms_per_frame, fps
        );
    }

    // Worst-case 960x540 full-FX benchmark (Comic Ink + high detail + sky + analog/VTX filter)
    {
        let (w, h) = HdmiResolution::Qhd960.dimensions();
        renderer.set_size(w, h);
        cfg.render_style = RenderStyle::ComicInk;
        cfg.stick_overlay = StickOverlay::Trails;
        cfg.detail_high = true;
        cfg.sky_detail = true;
        cfg.analog_filter = true;
        cfg.vtx_channel_sim = true;
        cfg.camera_profile = CameraProfile::HdZero;
        renderer.reset_stick_trail();
        let t0 = Instant::now();
        for f in 0..FRAMES {
            let phase = (f as f32) * 0.12;
            let sticks = StickInput {
                throttle: 0.52 + 0.12 * phase.sin(),
                yaw: 0.18 * phase.cos(),
                pitch: 0.22 * (phase * 1.3).sin(),
                roll: 0.28 * (phase * 0.9).cos(),
            };
            for _ in 0..4 {
                quad.step(sticks, &mut cfg, track);
            }
            renderer.render_flight(&quad, &cfg, track, sticks, 60, 1.0);
        }
        let ms_per_frame = t0.elapsed().as_secs_f64() * 1000.0 / (FRAMES as f64);
        println!(
            "StickZero benchmark [{:3}x{:<3} | Full-FX HDZ | Comic Ink ] ({} frames Z-buf + 240Hz): {:.3} ms/frame ({:.0} FPS)",
            w, h, FRAMES, ms_per_frame, 1000.0 / ms_per_frame
        );
    }

    // 1080p Blitter benchmark (960x540 -> 1920x1080 exact 2x integer scale)
    {
        const BLIT_FRAMES: usize = 300;
        let (sw, sh) = HdmiResolution::Qhd960.dimensions();
        let (dw, dh) = (1920usize, 1080usize);
        let mut blitter16 = Blitter::new_for_source(sw, sh, dw, dh, dw * 2, PixelLayout::Rgb565);
        let mut dst16 = vec![0u8; dw * dh * 2];
        let t0 = Instant::now();
        for _ in 0..BLIT_FRAMES {
            blitter16.blit_rgb565(&renderer.fb, sw, sh, dst16.as_mut_ptr(), dst16.len());
        }
        let ms16 = t0.elapsed().as_secs_f64() * 1000.0 / (BLIT_FRAMES as f64);

        let mut blitter32 = Blitter::new_for_source(sw, sh, dw, dh, dw * 4, PixelLayout::xrgb8888());
        let mut dst32 = vec![0u8; dw * dh * 4];
        let t1 = Instant::now();
        for _ in 0..BLIT_FRAMES {
            blitter32.blit_rgb565(&renderer.fb, sw, sh, dst32.as_mut_ptr(), dst32.len());
        }
        let ms32 = t1.elapsed().as_secs_f64() * 1000.0 / (BLIT_FRAMES as f64);
        println!(
            "StickZero benchmark [Blit 960x540 -> 1920x1080] RGB565: {:.3} ms | XRGB8888: {:.3} ms ({} frames)",
            ms16, ms32, BLIT_FRAMES
        );
    }
}

fn seed_demo_stick_trail(renderer: &mut Renderer, end_sticks: StickInput) {
    renderer.reset_stick_trail();
    for i in 0..16 {
        let t = (i as f32) / 15.0;
        let lx = end_sticks.yaw - 0.55 * (1.0 - t);
        let ly = (end_sticks.throttle * 2.0 - 1.0) - 0.55 * (1.0 - t) * (1.0 - 0.35 * t);
        let rx = end_sticks.roll - 0.65 * (1.0 - t) * (1.0 - 0.3 * t);
        let ry = end_sticks.pitch - 0.55 * (1.0 - t) * (t * 2.0).cos();
        renderer.push_stick_trail(lx, ly, rx, ry);
    }
}

fn generate_screenshots(dir: &Path) -> Result<(), String> {
    let mut cfg = Config::default(); // Monokai default + StickOverlay::Trails
    let mut renderer = Renderer::new();
    let input = InputManager::new();

    // 1. Main Menu (Monokai default — Steam-sim split-pane over live 3D Meadow Loop)
    renderer.render_main_menu(&cfg, 0, &input, None, 0.8);
    png::save_rgb565_png(&dir.join("01-main-menu.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 2. Summer Meadow Race Flight (with Analog FX + Betaflight OSD + Trailing Sticks)
    cfg.theme = VisualTheme::Summer;
    cfg.track_index = 0;
    cfg.game_mode = config::GameMode::Race;
    let track = &TRACKS[0];
    let mut quad = QuadState::spawn(track, &cfg);
    quad.pos = Vec3::new(-1.2, 2.4, 8.0);
    quad.vel = Vec3::new(1.0, 0.2, 16.5);
    quad.on_ground = false;
    quad.rot = Quat::from_axis_angle(Vec3::FORWARD, -0.18).mul(Quat::from_axis_angle(Vec3::RIGHT, 0.12));
    quad.lap_time = 12.48;
    quad.flight_time = 44.0;
    quad.mah_used = 128.0;
    quad.throttle_pct = 54;
    quad.cell_voltage = 3.94;
    let sticks = StickInput { throttle: 0.54, yaw: 0.12, pitch: 0.28, roll: 0.22 };
    seed_demo_stick_trail(&mut renderer, sticks);
    renderer.render_flight(&quad, &cfg, track, sticks, 60, 0.9);
    png::save_rgb565_png(&dir.join("02-meadow-summer.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 3. Night Bando Freestyle (Z-buffered concrete ruin + high-contrast night horizon)
    cfg.theme = VisualTheme::Night;
    cfg.track_index = 3;
    cfg.game_mode = config::GameMode::Freestyle;
    let bando = &TRACKS[3];
    let mut q2 = QuadState::spawn(bando, &cfg);
    q2.pos = Vec3::new(0.0, 6.5, 8.0);
    q2.vel = Vec3::new(0.5, 1.5, 18.0);
    q2.on_ground = false;
    q2.rot = Quat::from_axis_angle(Vec3::FORWARD, 0.28);
    q2.score = 1450;
    q2.flight_time = 82.0;
    q2.mah_used = 245.0;
    q2.throttle_pct = 62;
    q2.combo_text = "POWER FLIP +250";
    q2.combo_timer = 1.0;
    q2.cell_voltage = 3.78;
    let sticks2 = StickInput { throttle: 0.62, yaw: -0.14, pitch: 0.36, roll: -0.32 };
    seed_demo_stick_trail(&mut renderer, sticks2);
    renderer.render_flight(&q2, &cfg, bando, sticks2, 60, 1.1);
    png::save_rgb565_png(&dir.join("03-bando-night.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 4. Controller Setup screen (Monokai, connected ELRS radio preview)
    cfg.throttle_mode = ThrottleMode::RcFull;
    cfg.aux_arm = AuxBinding::Axis { code: 4, invert: false };
    cfg.aux_mode = AuxBinding::Axis { code: 5, invert: false };
    cfg.aux_turtle = AuxBinding::Axis { code: 7, invert: false };
    let demo_radio = InputManager::demo_radio_for_preview();
    renderer.render_controller_screen(&cfg, &demo_radio, 0, false, None, 0.8);
    png::save_rgb565_png(&dir.join("04-controller.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    println!("Saved 4 CardputerZero 320x170 screenshots to {}", dir.display());
    Ok(())
}

fn generate_previews(dir: &Path) -> Result<(), String> {
    let mut cfg = Config::default();
    let mut renderer = Renderer::new();
    let input = InputManager::new();
    let demo_radio = InputManager::demo_radio_for_preview();

    // 1. Monokai Main Menu (Default — stylized STICKZERO logo + Fly Briefing)
    cfg.ui_theme = UiTheme::Monokai;
    renderer.render_main_menu(&cfg, 0, &input, None, 0.8);
    png::save_rgb565_png(&dir.join("monokai-main-menu.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 2. StickTime Main Menu (Track Selector + Minimap)
    cfg.ui_theme = UiTheme::StickTime;
    renderer.render_main_menu(&cfg, 1, &input, None, 0.8);
    png::save_rgb565_png(&dir.join("sticktime-main-menu.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 3. Monokai Drone Workbench (Telemetry + Live Throttle Curve)
    cfg.ui_theme = UiTheme::Monokai;
    cfg.set_battery_pack(BatteryPack::LavaII680);
    renderer.render_drone_tuning_menu(&cfg, 4, 0.8);
    png::save_rgb565_png(&dir.join("monokai-drone-tuning.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 4. Monokai Settings — Rates Tab (ALL + independent YAW + manual typing box)
    cfg.flight_mode = FlightMode::Horizon;
    cfg.stick_overlay = StickOverlay::Trails;
    cfg.apply_rate_preset_for(RateAxisTab::All, config::RatesPreset::Normal);
    renderer.render_settings_menu(&cfg, SettingsTab::Rates, 3, false, RateAxisTab::All, None, false, None, 0.8);
    png::save_rgb565_png(&dir.join("monokai-settings-rates.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    cfg.set_rate_manual(RateAxisTab::Roll, RateField::Max, "720");
    cfg.set_rate_manual(RateAxisTab::Yaw, RateField::Max, "480");
    renderer.render_settings_menu(&cfg, SettingsTab::Rates, 0, false, RateAxisTab::Yaw, None, false, None, 0.8);
    png::save_rgb565_png(&dir.join("monokai-settings-rates-yaw.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    renderer.render_settings_menu(&cfg, SettingsTab::Rates, 3, false, RateAxisTab::Roll, Some("720"), false, None, 0.0);
    png::save_rgb565_png(&dir.join("monokai-settings-rates-typing.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 5. Monokai Settings — Camera Tab (Live Camera Tilt & FOV Preset Cone)
    let saved_fov = cfg.fov_deg;
    cfg.fov_deg = FovPreset::C03_160.deg();
    renderer.render_settings_menu(&cfg, SettingsTab::Camera, 1, false, RateAxisTab::All, None, false, None, 0.8);
    png::save_rgb565_png(&dir.join("monokai-settings-camera.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;
    cfg.fov_deg = saved_fov;

    // 6. Monokai Settings — System Tab (Display, HDMI Res, LCD on HDMI)
    renderer.render_settings_menu(&cfg, SettingsTab::System, 5, false, RateAxisTab::All, None, false, Some("720p"), 0.8);
    png::save_rgb565_png(&dir.join("monokai-settings-system.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 7. Monokai Settings — Flight Tab
    renderer.render_settings_menu(&cfg, SettingsTab::Flight, 1, false, RateAxisTab::All, None, false, None, 0.8);
    png::save_rgb565_png(&dir.join("monokai-settings.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 8. Controller Setup — No Controller connected (clean onboarding, zero debug clutter)
    renderer.render_controller_screen(&cfg, &input, 0, false, None, 0.8);
    png::save_rgb565_png(&dir.join("monokai-controller-none.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 9. Controller Setup — Connected BT/USB Radio (clean gimbals + AUX badges)
    cfg.aux_arm = AuxBinding::Axis { code: 4, invert: false };
    cfg.aux_mode = AuxBinding::Axis { code: 5, invert: false };
    cfg.aux_turtle = AuxBinding::None;
    renderer.render_controller_screen(&cfg, &demo_radio, 0, false, None, 0.8);
    png::save_rgb565_png(&dir.join("monokai-controller-radio.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 10. Controller Setup — Connected BT/USB Radio (DEBUG ON: channel bars + raw evdev ABS)
    renderer.render_controller_screen(&cfg, &demo_radio, 4, true, None, 0.8);
    png::save_rgb565_png(&dir.join("monokai-controller-debug.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 10a. Controller Setup — BT radio with Wi-Fi toggle selected (Wi-Fi OFF = BT lag-free)
    renderer.set_wifi_ui(WifiUi { state: Some(false), auto_paused: false, busy: false });
    renderer.render_controller_screen(&cfg, &demo_radio, 4, false, Some("Wi-Fi OFF: BT lag-free"), 0.8);
    png::save_rgb565_png(&dir.join("monokai-controller-wifi.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 10a2. Settings — System Tab scrolled to Wi-Fi + BT Auto-WiFi rows
    renderer.set_wifi_ui(WifiUi { state: Some(true), auto_paused: false, busy: false });
    renderer.render_settings_menu(&cfg, SettingsTab::System, 9, false, RateAxisTab::All, None, false, None, 0.8);
    png::save_rgb565_png(&dir.join("monokai-settings-system-wifi.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;
    renderer.set_wifi_ui(WifiUi { state: Some(false), auto_paused: true, busy: false });
    renderer.render_settings_menu(&cfg, SettingsTab::System, 10, false, RateAxisTab::All, None, false, None, 0.8);
    png::save_rgb565_png(&dir.join("monokai-settings-system-autowifi.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 10b. First-time ExpressLRS Bluetooth Setup Briefing modal (320x170 LCD & 640x360 HDMI)
    cfg.bt_briefing_seen = false;
    renderer.render_bt_briefing(&cfg, &demo_radio, true, None, 0.8);
    png::save_rgb565_png(&dir.join("monokai-bt-briefing.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;
    renderer.set_size(640, 360);
    renderer.render_bt_briefing(&cfg, &demo_radio, false, Some("720p"), 0.8);
    png::save_rgb565_png(&dir.join("monokai-bt-briefing-640.png"), 640, 360, &renderer.fb)?;
    renderer.set_size(SCREEN_W, SCREEN_H);

    // 10c. Main Menu DVR card + DVR Library Browser + 60 FPS Replay Player & Export Modal
    renderer.set_dvr_status(false, 4);
    renderer.render_main_menu(&cfg, 3, &input, None, 0.8);
    png::save_rgb565_png(&dir.join("monokai-main-dvr.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;
    let demo_track = &TRACKS[3];
    let mut dq = QuadState::spawn(demo_track, &cfg);
    dq.pos = Vec3::new(-1.5, 4.2, 8.5);
    dq.vel = Vec3::new(0.0, 0.0, 14.0);
    dq.max_speed_kmh = 54.0;
    dq.score = 1250;
    dq.armed = true;
    dq.has_flown = true;
    dq.on_ground = false;
    let demo_hdr = dvr::ReplayHeader::from_flight(&cfg, &dq, 1440, 1_700_000_000);
    let demo_entries = vec![
        ReplayEntry { path: None, is_live_buffer: true, header: demo_hdr },
        ReplayEntry { path: None, is_live_buffer: false, header: demo_hdr },
    ];
    renderer.render_dvr_browser(&cfg, &demo_entries, 0, None, None, 0.8);
    png::save_rgb565_png(&dir.join("monokai-dvr-browser.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;
    let demo_clip = ReplayClip {
        header: demo_hdr,
        frames: vec![dvr::ReplayFrame::from_state(&dq, StickInput { throttle: 0.55, yaw: 0.0, pitch: 0.3, roll: -0.2 }); 1440],
    };
    renderer.render_flight(&dq, &cfg, demo_track, StickInput { throttle: 0.55, yaw: 0.0, pitch: 0.3, roll: -0.2 }, 60, 0.5);
    let mut sample_jpg = Vec::new();
    dvr_export::encode_rgb565_jpeg(&renderer.fb, SCREEN_W, SCREEN_H, &mut sample_jpg);
    std::fs::write(dir.join("dvr-mjpeg-frame.jpg"), &sample_jpg).map_err(|e| e.to_string())?;
    renderer.render_dvr_player_overlay(&cfg, &demo_clip, 540, false, "1.0x", true, None, None);
    png::save_rgb565_png(&dir.join("monokai-dvr-player.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;
    renderer.render_dvr_player_overlay(&cfg, &demo_clip, 540, true, "1.0x", true, Some(("MP4", 420, 720)), None);
    png::save_rgb565_png(&dir.join("monokai-dvr-export.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 4. Clean zero-overlap Wireframe Bando + Trailing Sticks OSD
    cfg.theme = VisualTheme::Wireframe;
    cfg.track_index = 3;
    cfg.game_mode = config::GameMode::Freestyle;
    cfg.analog_filter = false;
    let bando = &TRACKS[3];
    let mut q = QuadState::spawn(bando, &cfg);
    q.pos = Vec3::new(-4.5, 4.2, 6.0);
    q.vel = Vec3::new(1.5, 0.4, 15.0);
    q.on_ground = false;
    q.rot = Quat::from_axis_angle(Vec3::UP, 0.14)
        .mul(Quat::from_axis_angle(Vec3::FORWARD, -0.14))
        .mul(Quat::from_axis_angle(Vec3::RIGHT, 0.06));
    q.score = 820;
    q.flight_time = 51.0;
    q.mah_used = 165.0;
    q.throttle_pct = 52;
    q.cell_voltage = 3.88;
    let sticks = StickInput { throttle: 0.52, yaw: 0.25, pitch: 0.34, roll: -0.28 };
    seed_demo_stick_trail(&mut renderer, sticks);
    renderer.render_flight(&q, &cfg, bando, sticks, 60, 0.4);
    png::save_rgb565_png(&dir.join("wireframe-bando.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 5. Clean zero-overlap Wireframe Dive Tower + Trailing Sticks OSD
    cfg.track_index = 2;
    let dive = &TRACKS[2];
    let mut qd = QuadState::spawn(dive, &cfg);
    qd.pos = Vec3::new(6.0, 9.5, 22.0);
    qd.vel = Vec3::new(-1.0, 0.5, 16.0);
    qd.on_ground = false;
    qd.rot = Quat::from_axis_angle(Vec3::UP, -0.18)
        .mul(Quat::from_axis_angle(Vec3::RIGHT, 0.16));
    qd.score = 640;
    qd.flight_time = 38.0;
    qd.mah_used = 112.0;
    qd.throttle_pct = 58;
    qd.cell_voltage = 3.92;
    let sticks_d = StickInput { throttle: 0.58, yaw: -0.22, pitch: 0.40, roll: 0.35 };
    seed_demo_stick_trail(&mut renderer, sticks_d);
    renderer.render_flight(&qd, &cfg, dive, sticks_d, 60, 0.4);
    png::save_rgb565_png(&dir.join("wireframe-dive-tower.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 6. CardputerZero IMU Simplified Flight OSD (Summer Meadow, hover-assist vertical gauge + IMU tilt pad)
    cfg.theme = VisualTheme::Summer;
    cfg.track_index = 0;
    cfg.game_mode = config::GameMode::Race;
    cfg.analog_filter = true;
    let meadow = &TRACKS[0];
    let mut qi = QuadState::spawn(meadow, &cfg);
    qi.control_source = FlightControlSource::ImuSimplified;
    qi.imu_climb_cmd = 0.0;
    qi.pos = Vec3::new(-0.8, 2.2, 8.0);
    qi.vel = Vec3::new(0.8, 0.0, 12.5);
    qi.on_ground = false;
    qi.rot = Quat::from_axis_angle(Vec3::FORWARD, -0.14).mul(Quat::from_axis_angle(Vec3::RIGHT, 0.10));
    qi.lap_time = 9.35;
    qi.flight_time = 24.0;
    qi.mah_used = 64.0;
    qi.throttle_pct = 38;
    qi.cell_voltage = 4.02;
    let sticks_i = StickInput { throttle: 0.50, yaw: 0.16, pitch: 0.30, roll: 0.26 };
    seed_demo_stick_trail(&mut renderer, sticks_i);
    renderer.set_dvr_status(true, 1);
    renderer.render_flight(&qi, &cfg, meadow, sticks_i, 60, 0.9);
    renderer.set_dvr_status(false, 1);
    png::save_rgb565_png(&dir.join("imu-simplified-osd.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 7. Launch Controller Required Warning (No IMU / CardputerZero Lite)
    cfg.ui_theme = UiTheme::Monokai;
    renderer.render_controller_warning(&cfg, &input, None);
    png::save_rgb565_png(&dir.join("controller-required-warning.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 8. Settings -> System tab focused on Gfx Style (live 3D Cel-Shaded backdrop)
    cfg.theme = VisualTheme::Summer;
    cfg.render_style = RenderStyle::ComicInk;
    cfg.track_index = 0;
    renderer.render_settings_menu(&cfg, SettingsTab::System, 1, false, RateAxisTab::All, None, false, Some("720p"), 0.8);
    png::save_rgb565_png(&dir.join("settings-system-gfx-style.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    // 9. Meadow Summer comparisons (Analog FX OFF to inspect crisp shading & ink at 320x170 and 640x360)
    cfg.analog_filter = false;
    cfg.game_mode = config::GameMode::Race;
    let mut qm = QuadState::spawn(meadow, &cfg);
    qm.pos = Vec3::new(-1.2, 2.4, 8.0);
    qm.vel = Vec3::new(1.0, 0.2, 16.5);
    qm.on_ground = false;
    qm.rot = Quat::from_axis_angle(Vec3::FORWARD, -0.18).mul(Quat::from_axis_angle(Vec3::RIGHT, 0.12));
    qm.lap_time = 12.48;
    qm.flight_time = 44.0;
    qm.mah_used = 128.0;
    qm.throttle_pct = 54;
    qm.cell_voltage = 3.94;
    let st_m = StickInput { throttle: 0.54, yaw: 0.12, pitch: 0.28, roll: 0.22 };

    for (style, tag) in [
        (RenderStyle::Classic, "classic"),
        (RenderStyle::CelShaded, "cel"),
        (RenderStyle::ComicInk, "comic"),
    ] {
        cfg.render_style = style;
        renderer.set_size(SCREEN_W, SCREEN_H);
        seed_demo_stick_trail(&mut renderer, st_m);
        renderer.render_flight(&qm, &cfg, meadow, st_m, 60, 0.8);
        png::save_rgb565_png(&dir.join(format!("meadow-summer-{tag}-320.png")), SCREEN_W, SCREEN_H, &renderer.fb)?;

        renderer.set_size(640, 360);
        seed_demo_stick_trail(&mut renderer, st_m);
        renderer.render_flight(&qm, &cfg, meadow, st_m, 60, 1.4);
        png::save_rgb565_png(&dir.join(format!("meadow-summer-{tag}-640.png")), 640, 360, &renderer.fb)?;
    }

    // 10. Evening Meadow & Bando Comic Ink at 640x360
    cfg.render_style = RenderStyle::ComicInk;
    cfg.theme = VisualTheme::Evening;
    renderer.set_size(640, 360);
    seed_demo_stick_trail(&mut renderer, st_m);
    renderer.render_flight(&qm, &cfg, meadow, st_m, 60, 1.4);
    png::save_rgb565_png(&dir.join("meadow-evening-comic-640.png"), 640, 360, &renderer.fb)?;

    cfg.theme = VisualTheme::Summer;
    cfg.track_index = 3;
    cfg.game_mode = config::GameMode::Freestyle;
    let bando = &TRACKS[3];
    let mut qb = QuadState::spawn(bando, &cfg);
    qb.pos = Vec3::new(-4.5, 4.2, 6.0);
    qb.vel = Vec3::new(1.5, 0.4, 15.0);
    qb.on_ground = false;
    qb.rot = Quat::from_axis_angle(Vec3::UP, 0.14)
        .mul(Quat::from_axis_angle(Vec3::FORWARD, -0.14))
        .mul(Quat::from_axis_angle(Vec3::RIGHT, 0.06));
    qb.score = 1250;
    qb.flight_time = 64.0;
    qb.mah_used = 188.0;
    qb.throttle_pct = 58;
    qb.cell_voltage = 3.84;
    seed_demo_stick_trail(&mut renderer, st_m);
    renderer.render_flight(&qb, &cfg, bando, st_m, 60, 1.4);
    png::save_rgb565_png(&dir.join("bando-summer-comic-640.png"), 640, 360, &renderer.fb)?;

    // 11. Whoop PVC & Playground Summer Cel-Shaded previews at 640x360 + Track Selector minimaps
    cfg.render_style = RenderStyle::CelShaded;
    cfg.theme = VisualTheme::Summer;
    cfg.analog_filter = false;
    cfg.track_index = 4;
    cfg.game_mode = config::GameMode::Race;
    let whoop_pvc = &TRACKS[4];
    let mut qpvc = QuadState::spawn(whoop_pvc, &cfg);
    qpvc.pos = Vec3::new(-0.8, 2.2, 2.5);
    qpvc.vel = Vec3::new(0.4, 0.1, 13.5);
    qpvc.on_ground = false;
    qpvc.rot = Quat::from_axis_angle(Vec3::UP, 0.04)
        .mul(Quat::from_axis_angle(Vec3::FORWARD, -0.10))
        .mul(Quat::from_axis_angle(Vec3::RIGHT, 0.14));
    qpvc.lap_time = 8.42;
    qpvc.flight_time = 26.0;
    qpvc.mah_used = 92.0;
    qpvc.throttle_pct = 58;
    qpvc.cell_voltage = 3.96;
    renderer.set_size(640, 360);
    seed_demo_stick_trail(&mut renderer, st_m);
    renderer.render_flight(&qpvc, &cfg, whoop_pvc, st_m, 60, 1.2);
    png::save_rgb565_png(&dir.join("whoop-pvc-summer-640.png"), 640, 360, &renderer.fb)?;

    renderer.set_size(SCREEN_W, SCREEN_H);
    renderer.render_main_menu(&cfg, 1, &input, None, 1.4);
    png::save_rgb565_png(&dir.join("whoop-pvc-menu-320.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    cfg.track_index = 5;
    cfg.game_mode = config::GameMode::Freestyle;
    let playground = &TRACKS[5];
    let mut qpg = QuadState::spawn(playground, &cfg);
    qpg.pos = Vec3::new(-4.0, 4.4, 4.0);
    qpg.vel = Vec3::new(0.6, 0.2, 12.0);
    qpg.on_ground = false;
    qpg.rot = Quat::from_axis_angle(Vec3::UP, 0.08)
        .mul(Quat::from_axis_angle(Vec3::FORWARD, -0.12))
        .mul(Quat::from_axis_angle(Vec3::RIGHT, 0.08));
    qpg.score = 950;
    qpg.flight_time = 38.0;
    qpg.mah_used = 114.0;
    qpg.throttle_pct = 52;
    qpg.cell_voltage = 3.91;
    renderer.set_size(640, 360);
    seed_demo_stick_trail(&mut renderer, st_m);
    renderer.render_flight(&qpg, &cfg, playground, st_m, 60, 1.2);
    png::save_rgb565_png(&dir.join("playground-summer-640.png"), 640, 360, &renderer.fb)?;

    renderer.set_size(SCREEN_W, SCREEN_H);
    renderer.render_main_menu(&cfg, 1, &input, None, 2.2);
    png::save_rgb565_png(&dir.join("playground-menu-320.png"), SCREEN_W, SCREEN_H, &renderer.fb)?;

    println!("Saved CardputerZero preview PNGs to {}", dir.display());
    Ok(())
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.iter().any(|a| a == "--bench") {
        run_benchmark();
        return;
    }
    if args.iter().any(|a| a == "--hdmi-diag") {
        display::run_hdmi_diagnostics();
        return;
    }
    if let Some(pos) = args.iter().position(|a| a == "--screenshot") {
        let dir = args.get(pos + 1).map(|s| s.as_str()).unwrap_or("screenshots");
        if let Err(e) = generate_screenshots(Path::new(dir)) {
            eprintln!("screenshot error: {e}");
            std::process::exit(1);
        }
        return;
    }
    if let Some(pos) = args.iter().position(|a| a == "--preview") {
        let dir = args.get(pos + 1).map(|s| s.as_str()).unwrap_or("previews");
        if let Err(e) = generate_previews(Path::new(dir)) {
            eprintln!("preview error: {e}");
            std::process::exit(1);
        }
        return;
    }

    unsafe {
        signal(SIGINT, handle_signal);
        signal(SIGTERM, handle_signal);
    }

    let mut cfg = Config::load();
    let mut display = match DisplayManager::open(
        cfg.display_output,
        cfg.hdmi_output_mode,
        cfg.hdmi_lcd_backlight,
    ) {
        Ok(d) => d,
        Err(e) => {
            eprintln!("StickZero display init failed: {e}");
            eprintln!("Tip: set STICKZERO_FBDEV=/dev/fb1 or run with --bench / --screenshot <dir>");
            std::process::exit(1);
        }
    };

    let audio = AudioEngine::start(cfg.sound_on, cfg.quad);
    let mut input = InputManager::new();
    // Restores Wi-Fi left paused by a killed previous session; sysfs-only, never blocks.
    let mut wifi = WifiManager::new();
    let mut bt_scan = BtScanner::new();
    let mut bt_evdev_poll = Instant::now();
    // Pre-allocates the 5-min Blackbox replay ring buffer once (~1.15 MB); zero allocs in flight.
    let mut dvr = DvrRecorder::new();
    let mut dvr_entries: Vec<ReplayEntry> = dvr.list_entries(false);
    let mut dvr_idx: usize = 0;
    let mut dvr_return = AppScreen::MainMenu;
    let mut dvr_player_return = AppScreen::DvrBrowser;
    let mut dvr_clip: Option<ReplayClip> = None;
    let mut dvr_frame: usize = 0;
    let mut dvr_accum: f32 = 0.0;
    let mut dvr_paused = false;
    let mut dvr_speed_idx: usize = 2; // 0.25x, 0.5x, 1.0x, 2.0x
    let mut dvr_show_hud = true;
    let mut dvr_export: Option<ExportJob> = None;
    let mut dvr_note: Option<(String, Instant)> = None;
    let mut dvr_quad = QuadState::spawn(&TRACKS[cfg.track_index], &cfg);
    let mut perf_guard = HdmiPerfGuard::new(cfg.hdmi_resolution);
    let (init_w, init_h) = perf_guard.effective_size(cfg.hdmi_resolution, display.is_hdmi_active());
    let mut renderer = Renderer::with_size(init_w, init_h);
    let mut notice_renderer: Option<Renderer> = None;
    let mut screen = if input.needs_controller_warning() {
        AppScreen::ControllerWarning
    } else {
        AppScreen::MainMenu
    };
    let mut sub_return = AppScreen::MainMenu;
    let mut bt_briefing_return = AppScreen::MainMenu;
    let mut menu_idx: usize = 0;
    let mut drone_idx: usize = 0;
    let mut pause_idx: usize = 0;
    let mut settings_tab = SettingsTab::Flight;
    let mut settings_row: usize = 0;
    let mut settings_focus_tabs = false;
    let mut rate_axis = RateAxisTab::All;
    let mut rate_edit: Option<String> = None;
    let mut ctrl_idx: usize = 0;
    let mut ctrl_debug = false;
    let mut ctrl_note: Option<(&'static str, Instant)> = None;
    let mut menu_time: f32 = 0.0;
    let mut quad = QuadState::spawn(&TRACKS[cfg.track_index], &cfg);
    quad.control_source = input.control_source();
    let mut bots = BotSwarm::spawn(&TRACKS[cfg.track_index], &cfg);

    let target_frame = Duration::from_micros(16_667); // 60 Hz target
    let mut last_frame = Instant::now();
    let mut phys_accum = 0.0_f32;
    let mut dvr_rec_accum = 0.0_f32;
    let mut fps_counter = 0u32;
    let mut fps_display = 60u32;
    let mut fps_timer = Instant::now();
    let mut last_render_ms = 1.0_f32;
    let mut prev_aux_respawn_high = false;

    while RUNNING.load(Ordering::Relaxed) {
        let frame_start = Instant::now();
        let dt = (frame_start - last_frame).as_secs_f32().min(0.10);
        last_frame = frame_start;
        let mut flying_render_start: Option<Instant> = None;

        display.sync_hotplug(
            cfg.display_output,
            cfg.hdmi_output_mode,
            cfg.hdmi_lcd_backlight,
            false,
        );
        let hdmi_active = display.is_hdmi_active();
        let (rw, rh) = perf_guard.effective_size(cfg.hdmi_resolution, hdmi_active);
        renderer.set_size(rw, rh);
        let hdmi_tag = display.hdmi_compact_tag();

        let in_menu = screen != AppScreen::Flying;
        if in_menu && (bt_scan.is_active() || dvr_export.is_some()) {
            menu_time += dt;
        }
        let motors_sounding = !in_menu && quad.armed && (!quad.turtle_active || quad.motor_thr > 0.03);
        audio.set_flying(
            motors_sounding,
            cfg.analog_filter && !cfg.camera_profile.is_hdzero_feed(cfg.quad),
        );
        input.poll(dt, in_menu, &cfg);
        if in_menu {
            prev_aux_respawn_high = input.aux_inputs(&cfg).respawn_switch == Some(true);
        }
        let act = input.take_menu_actions();

        // BT Auto-WiFi: keep the shared 2.4 GHz radio quiet for the whole Bluetooth flight session
        // (Flying + Pause menu + Workbench/Settings/DVR opened from Flight/Pause) and restore on Main Menu/exit.
        let in_flight_session = matches!(screen, AppScreen::Flying | AppScreen::Paused)
            || (matches!(screen, AppScreen::Settings | AppScreen::DroneTuning)
                && matches!(sub_return, AppScreen::Paused | AppScreen::Flying))
            || (matches!(screen, AppScreen::DvrBrowser | AppScreen::DvrPlayer)
                && matches!(dvr_return, AppScreen::Paused | AppScreen::Flying));
        wifi.on_flight_state(in_flight_session, input.is_bluetooth_controller(), cfg.bt_wifi_autopause);
        if in_menu {
            wifi.refresh_cached();
        }
        renderer.set_wifi_ui(wifi.ui());
        if screen != AppScreen::Controller && bt_scan.is_active() {
            bt_scan.stop_and_close();
            renderer.set_bt_scan_ui(BtScanUi::default());
        }
        renderer.set_dvr_status(screen == AppScreen::Flying && dvr.is_recording(), dvr_entries.len());

        // Poll background DVR video export job (if active)
        if let Some(ref job) = dvr_export {
            if let Some(res) = job.take_result() {
                let msg = match res {
                    Ok(ok) => {
                        let fname = ok.path.file_name().and_then(|s| s.to_str()).unwrap_or("video");
                        format!("Saved {} ({})", fname, ok.format_tag)
                    }
                    Err(e) => e,
                };
                dvr_note = Some((msg, Instant::now()));
                dvr_export = None;
            }
        }

        if act.exit_app {
            break;
        }

        // First-time Bluetooth setup briefing: auto-show once when a Bluetooth controller connects
        // for the very first time so pilots know the optimal ExpressLRS BLE Joystick settings.
        if !cfg.bt_briefing_seen
            && input.is_bluetooth_controller()
            && matches!(screen, AppScreen::MainMenu | AppScreen::Controller)
            && input.calib.is_none()
            && input.aux_wiz.is_none()
        {
            bt_briefing_return = screen;
            screen = AppScreen::BtBriefing;
        }

        // First-time IMU flight briefing: auto-show once if flying with the onboard IMU sensor
        // (covers both starting a flight and mid-flight fallback if a controller is unplugged).
        if !cfg.imu_briefing_seen
            && screen == AppScreen::Flying
            && input.control_source() == FlightControlSource::ImuSimplified
        {
            screen = AppScreen::ImuBriefing;
        }

        match screen {
            AppScreen::ControllerWarning => {
                if input.has_controller() || !input.needs_controller_warning() || act.select || act.back {
                    screen = AppScreen::MainMenu;
                }
                renderer.render_controller_warning(&cfg, &input, hdmi_tag.as_deref());
            }
            AppScreen::BtBriefing => {
                if act.select || act.back {
                    if !cfg.bt_briefing_seen {
                        cfg.bt_briefing_seen = true;
                        cfg.save();
                    }
                    screen = bt_briefing_return;
                }
                renderer.render_bt_briefing(
                    &cfg,
                    &input,
                    bt_briefing_return == AppScreen::Controller,
                    hdmi_tag.as_deref(),
                    menu_time,
                );
            }
            AppScreen::ImuBriefing => {
                if act.select || act.back {
                    if !cfg.imu_briefing_seen {
                        cfg.imu_briefing_seen = true;
                        cfg.save();
                    }
                    if input.control_source() == FlightControlSource::ImuSimplified {
                        input.recenter_imu();
                    }
                    if quad.armed {
                        audio.trigger_arm();
                    }
                    phys_accum = 0.0;
                    dvr_rec_accum = 0.0;
                    screen = AppScreen::Flying;
                }
                renderer.render_imu_briefing(
                    &cfg,
                    &input,
                    hdmi_tag.as_deref(),
                    menu_time,
                );
            }
            AppScreen::MainMenu => {
                const NUM_MAIN: usize = 7;
                if act.up || act.tab_prev { menu_idx = (menu_idx + NUM_MAIN - 1) % NUM_MAIN; }
                if act.down || act.tab_next { menu_idx = (menu_idx + 1) % NUM_MAIN; }
                if act.left || act.right || act.select {
                    match menu_idx {
                        0 => {
                            if act.select {
                                quad = QuadState::spawn(&TRACKS[cfg.track_index], &cfg);
                                quad.control_source = input.control_source();
                                bots.reset(&TRACKS[cfg.track_index], &cfg);
                                input.reset_kb_throttle();
                                if quad.control_source == FlightControlSource::ImuSimplified {
                                    input.recenter_imu();
                                }
                                dvr.reset_flight();
                                renderer.reset_stick_trail();
                                phys_accum = 0.0;
                                dvr_rec_accum = 0.0;
                                if quad.control_source == FlightControlSource::ImuSimplified && !cfg.imu_briefing_seen {
                                    screen = AppScreen::ImuBriefing;
                                } else {
                                    if quad.armed {
                                        audio.trigger_arm();
                                    }
                                    screen = AppScreen::Flying;
                                }
                            } else {
                                cfg.game_mode = cfg.game_mode.toggle();
                                bots.reset(&TRACKS[cfg.track_index], &cfg);
                                cfg.save();
                            }
                        }
                        1 => {
                            cfg.track_index = if act.left {
                                (cfg.track_index + TRACKS.len() - 1) % TRACKS.len()
                            } else {
                                (cfg.track_index + 1) % TRACKS.len()
                            };
                            cfg.save();
                        }
                        2 => {
                            if act.select {
                                drone_idx = 0;
                                sub_return = AppScreen::MainMenu;
                                screen = AppScreen::DroneTuning;
                            } else {
                                let next_q = if act.left { cfg.quad.prev() } else { cfg.quad.next() };
                                cfg.set_quad(next_q);
                                audio.set_quad_class(cfg.quad);
                                cfg.save();
                            }
                        }
                        3 if act.select => {
                            dvr_entries = dvr.list_entries(false);
                            dvr_idx = 0;
                            dvr_note = None;
                            dvr_return = AppScreen::MainMenu;
                            screen = AppScreen::DvrBrowser;
                        }
                        4 => {
                            cfg.theme = if act.left { cfg.theme.prev() } else { cfg.theme.next() };
                            cfg.save();
                        }
                        5 if act.select => {
                            settings_row = 0;
                            settings_focus_tabs = true;
                            rate_edit = None;
                            sub_return = AppScreen::MainMenu;
                            screen = AppScreen::Settings;
                        }
                        6 if act.select => {
                            input.scan_devices();
                            ctrl_idx = 0;
                            ctrl_note = None;
                            screen = AppScreen::Controller;
                        }
                        _ => {}
                    }
                }
                renderer.render_main_menu(&cfg, menu_idx, &input, hdmi_tag.as_deref(), menu_time);
            }
            AppScreen::DvrBrowser => {
                if let Some(ref job) = dvr_export {
                    if act.back {
                        job.cancel();
                    }
                } else if act.back {
                    screen = dvr_return;
                } else if !dvr_entries.is_empty() {
                    if dvr_idx >= dvr_entries.len() {
                        dvr_idx = dvr_entries.len() - 1;
                    }
                    if act.up || act.tab_prev {
                        dvr_idx = (dvr_idx + dvr_entries.len() - 1) % dvr_entries.len();
                    }
                    if act.down || act.tab_next {
                        dvr_idx = (dvr_idx + 1) % dvr_entries.len();
                    }
                    if act.select {
                        match dvr.load_entry(&dvr_entries[dvr_idx]) {
                            Ok(clip) => {
                                dvr_clip = Some(clip);
                                dvr_frame = 0;
                                dvr_accum = 0.0;
                                dvr_paused = false;
                                dvr_speed_idx = 2;
                                dvr_show_hud = true;
                                dvr_note = None;
                                dvr_player_return = AppScreen::DvrBrowser;
                                renderer.reset_stick_trail();
                                screen = AppScreen::DvrPlayer;
                            }
                            Err(e) => {
                                dvr_note = Some((e, Instant::now()));
                            }
                        }
                    } else if act.export {
                        match dvr.load_entry(&dvr_entries[dvr_idx]) {
                            Ok(clip) => {
                                dvr_export = Some(ExportJob::start(clip, cfg.clone()));
                                dvr_note = None;
                            }
                            Err(e) => {
                                dvr_note = Some((e, Instant::now()));
                            }
                        }
                    } else if act.delete && dvr.delete_entry(&dvr_entries[dvr_idx]) {
                        dvr_entries = dvr.list_entries(dvr_return == AppScreen::Paused);
                        if dvr_idx >= dvr_entries.len() && !dvr_entries.is_empty() {
                            dvr_idx = dvr_entries.len() - 1;
                        }
                        dvr_note = Some(("Replay deleted".to_string(), Instant::now()));
                    }
                }
                if dvr_note.as_ref().is_some_and(|(_, ts)| ts.elapsed() >= Duration::from_secs(4)) {
                    dvr_note = None;
                }
                let active_note = dvr_note.as_ref().map(|(m, _)| m.as_str());
                let export_prog = dvr_export.as_ref().map(|j| {
                    let (d, t) = j.progress();
                    (j.format_tag, d, t)
                });
                renderer.render_dvr_browser(&cfg, &dvr_entries, dvr_idx, export_prog, active_note, menu_time);
            }
            AppScreen::DvrPlayer => {
                const SPEEDS: [(&str, f32); 4] = [("0.25x", 0.25), ("0.5x", 0.5), ("1.0x", 1.0), ("2.0x", 2.0)];
                if let Some(ref clip) = dvr_clip {
                    let total = clip.frames.len().max(1);
                    let fps = clip.header.fps.max(1) as f32;
                    let seek_step = if dvr_paused { 1usize } else { (fps as usize) * 3 };

                    if let Some(ref job) = dvr_export {
                        if act.back {
                            job.cancel();
                        }
                    } else if act.back {
                        dvr_entries = dvr.list_entries(dvr_return == AppScreen::Paused || dvr_return == AppScreen::Flying);
                        screen = dvr_player_return;
                    } else {
                        if act.select {
                            if dvr_frame + 1 >= total && dvr_paused {
                                dvr_frame = 0;
                                dvr_accum = 0.0;
                                renderer.reset_stick_trail();
                                dvr_paused = false;
                            } else {
                                dvr_paused = !dvr_paused;
                            }
                        }
                        if act.left {
                            dvr_frame = dvr_frame.saturating_sub(seek_step);
                            dvr_accum = 0.0;
                            renderer.reset_stick_trail();
                        }
                        if act.right {
                            dvr_frame = (dvr_frame + seek_step).min(total - 1);
                            dvr_accum = 0.0;
                            renderer.reset_stick_trail();
                        }
                        if act.up {
                            dvr_speed_idx = (dvr_speed_idx + 1).min(SPEEDS.len() - 1);
                        }
                        if act.down {
                            dvr_speed_idx = dvr_speed_idx.saturating_sub(1);
                        }
                        if act.tab_next {
                            dvr_show_hud = !dvr_show_hud;
                        }
                        if act.respawn {
                            dvr_frame = 0;
                            dvr_accum = 0.0;
                            dvr_paused = false;
                            renderer.reset_stick_trail();
                        }
                        if act.export {
                            dvr_paused = true;
                            dvr_export = Some(ExportJob::start(clip.clone(), cfg.clone()));
                            dvr_note = None;
                        }

                        if !dvr_paused && dvr_export.is_none() {
                            dvr_accum += dt * fps * SPEEDS[dvr_speed_idx].1;
                            let adv = dvr_accum as usize;
                            if adv > 0 {
                                dvr_accum -= adv as f32;
                                if dvr_frame + adv >= total {
                                    dvr_frame = total - 1;
                                    dvr_paused = true;
                                } else {
                                    dvr_frame += adv;
                                }
                            }
                        }
                    }

                    let play_cfg = clip.render_config(&cfg);
                    let track = &TRACKS[play_cfg.track_index];
                    let sticks = clip.apply_frame(dvr_frame, &mut dvr_quad);
                    renderer.set_dvr_status(false, dvr_entries.len());
                    renderer.render_flight(&dvr_quad, &play_cfg, track, sticks, fps_display, last_render_ms);

                    if dvr_note.as_ref().is_some_and(|(_, ts)| ts.elapsed() >= Duration::from_secs(4)) {
                        dvr_note = None;
                    }
                    let active_note = dvr_note.as_ref().map(|(m, _)| m.as_str());
                    let export_prog = dvr_export.as_ref().map(|j| {
                        let (d, t) = j.progress();
                        (j.format_tag, d, t)
                    });
                    renderer.render_dvr_player_overlay(
                        &cfg,
                        clip,
                        dvr_frame,
                        dvr_paused,
                        SPEEDS[dvr_speed_idx].0,
                        dvr_show_hud,
                        export_prog,
                        active_note,
                    );
                } else {
                    screen = dvr_player_return;
                }
            }
            AppScreen::DroneTuning => {
                const NUM_DRONE: usize = 15;
                if act.back {
                    cfg.save();
                    if sub_return == AppScreen::Flying {
                        phys_accum = 0.0;
                        dvr_rec_accum = 0.0;
                    }
                    screen = sub_return;
                } else {
                    if act.up || act.tab_prev { drone_idx = (drone_idx + NUM_DRONE - 1) % NUM_DRONE; }
                    if act.down || act.tab_next { drone_idx = (drone_idx + 1) % NUM_DRONE; }
                    if act.left || act.right || act.select {
                        match drone_idx {
                            0 => {
                                let next_q = if act.left { cfg.quad.prev() } else { cfg.quad.next() };
                                cfg.set_quad(next_q);
                                audio.set_quad_class(cfg.quad);
                                if quad.on_ground && quad.pos.y < 0.25 {
                                    quad.pos.y = cfg.quad.collision_half_height();
                                }
                            }
                            1 => {
                                let cur_brand = cfg.battery_pack.brand();
                                let next_brand = if act.left {
                                    cur_brand.prev_for_quad(cfg.quad)
                                } else {
                                    cur_brand.next_for_quad(cfg.quad)
                                };
                                if next_brand != cur_brand {
                                    cfg.set_battery_pack(next_brand.default_pack_for_quad(cfg.quad));
                                }
                            }
                            2 => {
                                let next_b = if act.left {
                                    cfg.battery_pack.prev_for_quad(cfg.quad)
                                } else {
                                    cfg.battery_pack.next_for_quad(cfg.quad)
                                };
                                cfg.set_battery_pack(next_b);
                            }
                            3 => {
                                let next_ant: VtxAntenna = if act.left {
                                    cfg.vtx_antenna.prev()
                                } else {
                                    cfg.vtx_antenna.next()
                                };
                                cfg.set_antenna(next_ant);
                            }
                            4 => {
                                let next_vtx: VtxPower = if act.left {
                                    cfg.vtx_power.prev()
                                } else {
                                    cfg.vtx_power.next()
                                };
                                cfg.vtx_power = next_vtx;
                            }
                            5 => {
                                let next_ch: VtxChannel = if act.left {
                                    cfg.vtx_channel.prev()
                                } else {
                                    cfg.vtx_channel.next()
                                };
                                cfg.vtx_channel = next_ch;
                            }
                            6 => {
                                cfg.prop_wash = if act.left {
                                    cfg.prop_wash.prev()
                                } else {
                                    cfg.prop_wash.next()
                                };
                            }
                            7 => {
                                let step: u16 = if cfg.weight_g <= 100 { 1 } else if cfg.weight_g <= 250 { 5 } else { 10 };
                                cfg.weight_g = if act.left {
                                    cfg.weight_g.saturating_sub(step).max(15)
                                } else {
                                    (cfg.weight_g + step).min(1500)
                                };
                            }
                            8 => {
                                let step: u16 = if cfg.thrust_g <= 300 { 5 } else if cfg.thrust_g <= 1000 { 20 } else { 100 };
                                cfg.thrust_g = if act.left {
                                    cfg.thrust_g.saturating_sub(step).max(40)
                                } else {
                                    (cfg.thrust_g + step).min(8000)
                                };
                            }
                            9 => {
                                cfg.air_drag = if act.left {
                                    cfg.air_drag.saturating_sub(2).max(5)
                                } else {
                                    (cfg.air_drag + 2).min(100)
                                };
                            }
                            10 => {
                                cfg.rotor_grip = if act.left {
                                    cfg.rotor_grip.saturating_sub(2)
                                } else {
                                    (cfg.rotor_grip + 2).min(100)
                                };
                            }
                            11 => {
                                cfg.motor_lag_ms = if act.left {
                                    cfg.motor_lag_ms.saturating_sub(1).max(5)
                                } else {
                                    (cfg.motor_lag_ms + 1).min(45)
                                };
                            }
                            12 => {
                                cfg.thr_mid = if act.left {
                                    cfg.thr_mid.saturating_sub(2).max(20)
                                } else {
                                    (cfg.thr_mid + 2).min(70)
                                };
                            }
                            13 => {
                                cfg.thr_expo = if act.left {
                                    cfg.thr_expo.saturating_sub(5)
                                } else {
                                    (cfg.thr_expo + 5).min(80)
                                };
                            }
                            14 if act.select => {
                                cfg.reset_drone_tuning();
                                cfg.apply_quad_stock_camera();
                            }
                            _ => {}
                        }
                        cfg.save();
                    }
                }
                renderer.render_drone_tuning_menu(&cfg, drone_idx, menu_time);
            }
            AppScreen::Flying => {
                if act.back {
                    pause_idx = 0;
                    renderer.capture_pause_backdrop();
                    screen = AppScreen::Paused;
                } else if act.open_workbench {
                    drone_idx = 0;
                    sub_return = AppScreen::Flying;
                    screen = AppScreen::DroneTuning;
                } else if quad.show_post_flight_stats() && act.select {
                    // End-of-flight "REPLAY DVR FOOTAGE": jump straight into the just-finished
                    // flight's DVR clip, or open the DVR library if no frames were captured.
                    dvr_return = AppScreen::Flying;
                    dvr_entries = dvr.list_entries(true);
                    dvr_idx = 0;
                    dvr_note = None;
                    if let Some(clip) = dvr.snapshot_live_clip() {
                        dvr_clip = Some(clip);
                        dvr_frame = 0;
                        dvr_accum = 0.0;
                        dvr_paused = false;
                        dvr_speed_idx = 2;
                        dvr_show_hud = true;
                        dvr_player_return = AppScreen::Flying;
                        renderer.reset_stick_trail();
                        screen = AppScreen::DvrPlayer;
                    } else {
                        screen = AppScreen::DvrBrowser;
                    }
                } else {
                    let track = &TRACKS[cfg.track_index];
                    if act.toggle_imu && input.has_imu() && !input.has_controller() {
                        let imu_on = input.toggle_imu_flight(!quad.on_ground);
                        quad.control_source = input.control_source();
                        renderer.reset_stick_trail();
                        quad.combo_text = if imu_on { "IMU MODE ON" } else { "KEYBOARD MODE" };
                        quad.combo_timer = 1.2;
                    }
                    let ctrl_src = input.control_source();
                    if ctrl_src != quad.control_source {
                        quad.control_source = ctrl_src;
                        renderer.reset_stick_trail();
                        if ctrl_src == FlightControlSource::ImuSimplified {
                            input.recenter_imu();
                        }
                    }
                    let sticks = input.flight_sticks(&cfg);
                    let aux = input.aux_inputs(&cfg);
                    let respawn_high = aux.respawn_switch == Some(true);
                    let aux_respawn = aux.respawn_trigger || (respawn_high && !prev_aux_respawn_high);
                    prev_aux_respawn_high = respawn_high;
                    if act.respawn || aux_respawn {
                        dvr.autosave_async();
                        dvr.reset_flight();
                        quad.respawn_at_start(track, &cfg);
                        bots.reset(track, &cfg);
                        input.reset_kb_throttle();
                        if quad.control_source == FlightControlSource::ImuSimplified {
                            input.recenter_imu();
                        }
                        renderer.reset_stick_trail();
                        if quad.armed {
                            audio.trigger_arm();
                        }
                    }
                    if act.recenter_imu && quad.control_source == FlightControlSource::ImuSimplified {
                        input.recenter_imu();
                        quad.combo_text = "IMU ZEROED";
                        quad.combo_timer = 0.9;
                    }
                    quad.imu_climb_cmd = input.imu_climb_cmd();
                    if quad.apply_aux(aux, sticks, &mut cfg) {
                        audio.trigger_arm();
                    }

                    let prev_score = quad.score;
                    phys_accum += dt;
                    const MAX_SUBSTEPS: usize = 24;
                    let mut substeps: usize = 0;
                    let mut live_sticks = sticks;
                    while phys_accum >= PHYSICS_DT && substeps < MAX_SUBSTEPS {
                        if substeps > 0 && substeps.is_multiple_of(4) {
                            input.refresh_gamepad_axes();
                            live_sticks = input.flight_sticks(&cfg);
                            quad.imu_climb_cmd = input.imu_climb_cmd();
                        }
                        quad.step(live_sticks, &mut cfg, track);
                        phys_accum -= PHYSICS_DT;
                        substeps += 1;
                    }
                    if phys_accum >= PHYSICS_DT {
                        // Drop excess backlog if the system stalled severely (> 100 ms) so
                        // subsequent frames never spiral into multi-frame catch-up stalls.
                        phys_accum = 0.0;
                    }

                    // Keep bot steering smooth by stepping in <= 1/60 s chunks.
                    const MAX_BOT_DT: f32 = 1.0 / 60.0;
                    let mut bot_rem = dt;
                    while bot_rem > 0.0001 {
                        let step_dt = bot_rem.min(MAX_BOT_DT);
                        bots.step(step_dt, track, &cfg, &quad);
                        bot_rem -= step_dt;
                    }

                    // Zero-allocation 60 Hz Blackbox DVR snapshot (auto-saves asynchronously on disarm)
                    const DVR_DT: f32 = 1.0 / 60.0;
                    dvr_rec_accum = (dvr_rec_accum + dt).min(DVR_DT * 2.0);
                    while dvr_rec_accum >= DVR_DT {
                        dvr.record_frame(&quad, &cfg, live_sticks);
                        dvr_rec_accum -= DVR_DT;
                    }
                    renderer.set_dvr_status(dvr.is_recording(), dvr_entries.len());

                    if quad.score > prev_score {
                        audio.trigger_gate();
                    }
                    let hit_sound = quad.take_hit_sound();
                    if hit_sound > 0.0 {
                        audio.trigger_hit(hit_sound);
                    }
                    let low_batt = quad.armed && cfg.battery_pack != BatteryPack::Off && quad.cell_voltage < 3.45;
                    audio.update_telemetry(
                        quad.motor_thr,
                        quad.vel.len(),
                        quad.prop_wash_level,
                        live_sticks.pitch,
                        live_sticks.roll,
                        low_batt,
                    );
                    let r0 = Instant::now();
                    flying_render_start = Some(r0);
                    renderer.render_flight_with_bots(&quad, &cfg, track, live_sticks, fps_display, last_render_ms, Some(&bots));
                    last_render_ms = r0.elapsed().as_secs_f32() * 1000.0;
                }
            }
            AppScreen::Paused => {
                const NUM_PAUSE: usize = 6;
                let track = &TRACKS[cfg.track_index];
                let sticks = input.flight_sticks(&cfg);
                if act.back {
                    renderer.clear_pause_backdrop();
                    phys_accum = 0.0;
                    dvr_rec_accum = 0.0;
                    screen = AppScreen::Flying;
                } else if act.respawn {
                    renderer.clear_pause_backdrop();
                    dvr.autosave_async();
                    dvr.reset_flight();
                    quad.respawn_at_start(track, &cfg);
                    quad.control_source = input.control_source();
                    bots.reset(track, &cfg);
                    input.reset_kb_throttle();
                    if quad.control_source == FlightControlSource::ImuSimplified {
                        input.recenter_imu();
                    }
                    renderer.reset_stick_trail();
                    if quad.armed {
                        audio.trigger_arm();
                    }
                    phys_accum = 0.0;
                    dvr_rec_accum = 0.0;
                    screen = AppScreen::Flying;
                } else {
                    if act.up || act.tab_prev { pause_idx = (pause_idx + NUM_PAUSE - 1) % NUM_PAUSE; }
                    if act.down || act.tab_next { pause_idx = (pause_idx + 1) % NUM_PAUSE; }
                    if act.select {
                        match pause_idx {
                            0 => {
                                renderer.clear_pause_backdrop();
                                phys_accum = 0.0;
                                dvr_rec_accum = 0.0;
                                screen = AppScreen::Flying;
                            }
                            1 => {
                                renderer.clear_pause_backdrop();
                                dvr.autosave_async();
                                dvr.reset_flight();
                                quad.respawn_at_start(track, &cfg);
                                quad.control_source = input.control_source();
                                bots.reset(track, &cfg);
                                input.reset_kb_throttle();
                                if quad.control_source == FlightControlSource::ImuSimplified {
                                    input.recenter_imu();
                                }
                                renderer.reset_stick_trail();
                                if quad.armed {
                                    audio.trigger_arm();
                                }
                                phys_accum = 0.0;
                                dvr_rec_accum = 0.0;
                                screen = AppScreen::Flying;
                            }
                            2 => {
                                // Instant Replay: jump straight into watching the current flight if recorded,
                                // or open the DVR library if no frames were captured yet.
                                dvr_return = AppScreen::Paused;
                                dvr_entries = dvr.list_entries(true);
                                dvr_idx = 0;
                                dvr_note = None;
                                if let Some(clip) = dvr.snapshot_live_clip() {
                                    dvr_clip = Some(clip);
                                    dvr_frame = 0;
                                    dvr_accum = 0.0;
                                    dvr_paused = false;
                                    dvr_speed_idx = 2;
                                    dvr_show_hud = true;
                                    dvr_player_return = AppScreen::Paused;
                                    renderer.reset_stick_trail();
                                    screen = AppScreen::DvrPlayer;
                                } else {
                                    screen = AppScreen::DvrBrowser;
                                }
                            }
                            3 => {
                                renderer.clear_pause_backdrop();
                                drone_idx = 0;
                                sub_return = AppScreen::Paused;
                                screen = AppScreen::DroneTuning;
                            }
                            4 => {
                                renderer.clear_pause_backdrop();
                                settings_row = 0;
                                settings_focus_tabs = true;
                                rate_edit = None;
                                sub_return = AppScreen::Paused;
                                screen = AppScreen::Settings;
                            }
                            5 => {
                                renderer.clear_pause_backdrop();
                                dvr.flush_if_needed();
                                dvr_entries = dvr.list_entries(false);
                                screen = AppScreen::MainMenu;
                            }
                            _ => {}
                        }
                    }
                }
                if !renderer.restore_pause_backdrop() {
                    renderer.render_flight_with_bots(&quad, &cfg, track, sticks, fps_display, last_render_ms, Some(&bots));
                    renderer.capture_pause_backdrop();
                }
                renderer.render_pause_menu(&cfg, &quad, pause_idx);
            }
            AppScreen::Settings => {
                let imu_mode = input.control_source() == FlightControlSource::ImuSimplified;
                if rate_edit.is_some() {
                    let field = match settings_row {
                        2 => Some(RateField::Center),
                        3 => Some(RateField::Max),
                        4 => Some(RateField::Expo),
                        _ => None,
                    };
                    if let Some(ch) = act.typed_char {
                        if let Some(ref mut buf) = rate_edit {
                            let allow_dot = field == Some(RateField::Expo) && !buf.contains('.');
                            if (ch.is_ascii_digit() || (ch == '.' && allow_dot)) && buf.len() < 5 {
                                buf.push(ch);
                            }
                        }
                    } else if act.backspace {
                        if let Some(ref mut buf) = rate_edit {
                            buf.pop();
                        }
                    } else if act.select {
                        if let (Some(f), Some(buf)) = (field, rate_edit.take()) {
                            if cfg.set_rate_manual(rate_axis, f, &buf) {
                                cfg.save();
                            }
                        }
                    } else if act.back {
                        rate_edit = None;
                    }
                } else if act.back {
                    if !settings_focus_tabs {
                        settings_focus_tabs = true;
                    } else {
                        cfg.save();
                        screen = sub_return;
                    }
                } else if act.tab_prev {
                    let (nt, nr, nf) = step_settings_tab(settings_tab, settings_row, settings_focus_tabs, false);
                    settings_tab = nt;
                    settings_row = nr;
                    settings_focus_tabs = nf;
                } else if act.tab_next {
                    let (nt, nr, nf) = step_settings_tab(settings_tab, settings_row, settings_focus_tabs, true);
                    settings_tab = nt;
                    settings_row = nr;
                    settings_focus_tabs = nf;
                } else if settings_focus_tabs {
                    if act.left {
                        settings_tab = settings_tab.prev();
                        settings_row = 0;
                    } else if act.right {
                        settings_tab = settings_tab.next();
                        settings_row = 0;
                    } else if act.down || act.select {
                        settings_focus_tabs = false;
                        settings_row = 0;
                    } else if act.up {
                        settings_focus_tabs = false;
                        settings_row = settings_tab.row_count().saturating_sub(1);
                    }
                } else if settings_tab == SettingsTab::Rates
                    && (2..=4).contains(&settings_row)
                    && act.typed_char.is_some()
                {
                    let ch = act.typed_char.unwrap();
                    let allow_dot = settings_row == 4 && ch == '.';
                    if ch.is_ascii_digit() || allow_dot {
                        rate_edit = Some(ch.to_string());
                    }
                } else {
                    let rows = settings_tab.row_count();
                    if act.up {
                        if settings_row == 0 {
                            settings_focus_tabs = true;
                        } else {
                            settings_row -= 1;
                        }
                    } else if act.down {
                        if settings_row + 1 >= rows {
                            settings_focus_tabs = true;
                        } else {
                            settings_row += 1;
                        }
                    } else if act.left || act.right || act.select {
                        let mut changed = true;
                        match (settings_tab, settings_row) {
                            // FLIGHT tab
                            (SettingsTab::Flight, 0) => {
                                cfg.game_mode = cfg.game_mode.toggle();
                                bots.reset(&TRACKS[cfg.track_index], &cfg);
                            }
                            (SettingsTab::Flight, 1) => {
                                cfg.race_laps = if act.left {
                                    prev_race_laps(cfg.race_laps)
                                } else {
                                    next_race_laps(cfg.race_laps)
                                };
                            }
                            (SettingsTab::Flight, 2) => {
                                cfg.bot_difficulty = if act.left {
                                    cfg.bot_difficulty.prev()
                                } else {
                                    cfg.bot_difficulty.next()
                                };
                                bots.reset(&TRACKS[cfg.track_index], &cfg);
                            }
                            (SettingsTab::Flight, 3) => {
                                if !imu_mode {
                                    cfg.flight_mode = if act.left {
                                        cfg.flight_mode.prev()
                                    } else {
                                        cfg.flight_mode.next()
                                    };
                                }
                            }
                            (SettingsTab::Flight, 4) => cfg.stick_mode = cfg.stick_mode.toggle(),
                            (SettingsTab::Flight, 5) => cfg.throttle_mode = cfg.throttle_mode.toggle(),

                            // RATES tab (Row 0 = Axis Sub-Tabs, Row 1 = Preset, Rows 2..=4 = +-10 or Manual Type)
                            (SettingsTab::Rates, 0) => {
                                rate_axis = if act.left {
                                    rate_axis.prev()
                                } else {
                                    rate_axis.next()
                                };
                                changed = false;
                            }
                            (SettingsTab::Rates, 1) => {
                                let next = if act.left {
                                    cfg.rates.prev_preset()
                                } else {
                                    cfg.rates.next_preset()
                                };
                                cfg.apply_rate_preset_for(rate_axis, next);
                            }
                            (SettingsTab::Rates, r @ 2..=4) => {
                                let field = match r {
                                    2 => RateField::Center,
                                    3 => RateField::Max,
                                    _ => RateField::Expo,
                                };
                                if act.select && !act.left && !act.right {
                                    rate_edit = Some(String::new());
                                    changed = false;
                                } else {
                                    cfg.step_rate_10(rate_axis, field, act.right);
                                }
                            }

                            // CAMERA tab
                            (SettingsTab::Camera, 0) => {
                                if act.left {
                                    cfg.camera_tilt_deg = cfg.camera_tilt_deg.saturating_sub(5);
                                } else if act.select && !act.right && cfg.camera_tilt_deg >= 50 {
                                    cfg.camera_tilt_deg = 0;
                                } else {
                                    cfg.camera_tilt_deg = (cfg.camera_tilt_deg + 5).min(50);
                                }
                            }
                            (SettingsTab::Camera, 1) => {
                                let cur = FovPreset::nearest(cfg.fov_deg);
                                cfg.fov_deg = if act.left { cur.prev() } else { cur.next() }.deg();
                            }
                            (SettingsTab::Camera, 2) => {
                                let next_cam: CameraProfile = if act.left {
                                    cfg.camera_profile.prev()
                                } else {
                                    cfg.camera_profile.next()
                                };
                                cfg.camera_profile = next_cam;
                            }
                            (SettingsTab::Camera, 3) => cfg.analog_filter = !cfg.analog_filter,
                            (SettingsTab::Camera, 4) => cfg.vtx_channel_sim = !cfg.vtx_channel_sim,
                            (SettingsTab::Camera, 5) => {
                                cfg.vtx_channel = if act.left {
                                    cfg.vtx_channel.prev()
                                } else {
                                    cfg.vtx_channel.next()
                                };
                            }

                            // OSD tab
                            (SettingsTab::Osd, 0) => cfg.osd_enabled = !cfg.osd_enabled,
                            (SettingsTab::Osd, 1) => cfg.osd_crosshair = !cfg.osd_crosshair,
                            (SettingsTab::Osd, 2) => cfg.osd_mode_score = !cfg.osd_mode_score,
                            (SettingsTab::Osd, 3) => cfg.osd_timer = !cfg.osd_timer,
                            (SettingsTab::Osd, 4) => cfg.osd_throttle = !cfg.osd_throttle,
                            (SettingsTab::Osd, 5) => cfg.osd_battery = !cfg.osd_battery,
                            (SettingsTab::Osd, 6) => cfg.osd_temp = !cfg.osd_temp,
                            (SettingsTab::Osd, 7) => cfg.osd_vtx_channel = !cfg.osd_vtx_channel,
                            (SettingsTab::Osd, 8) => cfg.osd_craft_speed = !cfg.osd_craft_speed,
                            (SettingsTab::Osd, 9) => cfg.osd_warnings = !cfg.osd_warnings,
                            (SettingsTab::Osd, 10) => cfg.osd_bot_names = !cfg.osd_bot_names,
                            (SettingsTab::Osd, 11) => {
                                cfg.stick_overlay = if act.left {
                                    cfg.stick_overlay.prev()
                                } else {
                                    cfg.stick_overlay.next()
                                };
                                renderer.reset_stick_trail();
                            }
                            (SettingsTab::Osd, 12) => cfg.debug_osd = !cfg.debug_osd,

                            // SYSTEM tab
                            (SettingsTab::System, 0) => {
                                cfg.ui_theme = if act.left {
                                    cfg.ui_theme.prev()
                                } else {
                                    cfg.ui_theme.next()
                                };
                            }
                            (SettingsTab::System, 1) => {
                                cfg.render_style = if act.left {
                                    cfg.render_style.prev()
                                } else {
                                    cfg.render_style.next()
                                };
                                perf_guard.reset_to(cfg.hdmi_resolution);
                            }
                            (SettingsTab::System, 2) => {
                                cfg.detail_high = !cfg.detail_high;
                                perf_guard.reset_to(cfg.hdmi_resolution);
                            }
                            (SettingsTab::System, 3) => cfg.sky_detail = !cfg.sky_detail,
                            (SettingsTab::System, 4) => {
                                cfg.sound_on = !cfg.sound_on;
                                audio.set_enabled(cfg.sound_on);
                            }
                            (SettingsTab::System, 5) => {
                                cfg.display_output = if act.left {
                                    cfg.display_output.prev()
                                } else {
                                    cfg.display_output.next()
                                };
                                display.sync_hotplug(
                                    cfg.display_output,
                                    cfg.hdmi_output_mode,
                                    cfg.hdmi_lcd_backlight,
                                    true,
                                );
                                perf_guard.reset_to(cfg.hdmi_resolution);
                                let (rw, rh) = perf_guard.effective_size(cfg.hdmi_resolution, display.is_hdmi_active());
                                renderer.set_size(rw, rh);
                            }
                            (SettingsTab::System, 6) => {
                                let next_mode: HdmiOutputMode = cfg.hdmi_output_mode.toggle();
                                cfg.hdmi_output_mode = next_mode;
                                display.sync_hotplug(
                                    cfg.display_output,
                                    cfg.hdmi_output_mode,
                                    cfg.hdmi_lcd_backlight,
                                    true,
                                );
                                perf_guard.reset_to(cfg.hdmi_resolution);
                                let (rw, rh) = perf_guard.effective_size(cfg.hdmi_resolution, display.is_hdmi_active());
                                renderer.set_size(rw, rh);
                            }
                            (SettingsTab::System, 7) => {
                                cfg.hdmi_resolution = if act.left {
                                    cfg.hdmi_resolution.prev()
                                } else {
                                    cfg.hdmi_resolution.next()
                                };
                                perf_guard.reset_to(cfg.hdmi_resolution);
                                let (rw, rh) = perf_guard.effective_size(cfg.hdmi_resolution, display.is_hdmi_active());
                                renderer.set_size(rw, rh);
                            }
                            (SettingsTab::System, 8) => {
                                cfg.hdmi_lcd_backlight = if act.left {
                                    cfg.hdmi_lcd_backlight.prev()
                                } else {
                                    cfg.hdmi_lcd_backlight.next()
                                };
                                display.sync_hotplug(
                                    cfg.display_output,
                                    cfg.hdmi_output_mode,
                                    cfg.hdmi_lcd_backlight,
                                    true,
                                );
                            }
                            (SettingsTab::System, 9) => {
                                // Live radio state (not persisted): applied on a background thread
                                wifi.toggle_manual();
                                renderer.set_wifi_ui(wifi.ui());
                                changed = false;
                            }
                            (SettingsTab::System, 10) => cfg.bt_wifi_autopause = !cfg.bt_wifi_autopause,
                            (SettingsTab::System, 11) => cfg.auto_dvr = !cfg.auto_dvr,
                            (SettingsTab::System, 12) => {
                                cfg.oled_care = if act.left {
                                    cfg.oled_care.prev()
                                } else {
                                    cfg.oled_care.next()
                                };
                            }
                            _ => {
                                changed = false;
                            }
                        }
                        if changed {
                            cfg.save();
                        }
                    }
                }
                let settings_hdmi_tag = display.hdmi_compact_tag();
                renderer.render_settings_menu(
                    &cfg,
                    settings_tab,
                    settings_row,
                    settings_focus_tabs,
                    rate_axis,
                    rate_edit.as_deref(),
                    imu_mode,
                    settings_hdmi_tag.as_deref(),
                    menu_time,
                );
            }
            AppScreen::Controller => {
                let ctrl_src = input.control_source();
                let multi_dev = input.candidate_count > 1;
                let is_bt = input.is_bluetooth_controller();
                let actions = controller_actions(ctrl_src, multi_dev, is_bt);
                if ctrl_idx >= actions.len() {
                    ctrl_idx = 0;
                }
                if ctrl_src == FlightControlSource::None {
                    ctrl_debug = false;
                }

                if bt_scan.is_active() {
                    if bt_evdev_poll.elapsed() >= Duration::from_millis(300) {
                        bt_evdev_poll = Instant::now();
                        input.scan_devices();
                    }
                    if input.has_controller() {
                        bt_scan.stop_and_close();
                        ctrl_note = Some(("Controller connected!", Instant::now()));
                    } else if act.back {
                        bt_scan.stop_and_close();
                        ctrl_note = Some(("Scan stopped", Instant::now()));
                    } else {
                        let snap = bt_scan.ui();
                        if act.up || act.tab_prev {
                            bt_scan.move_selection(-1);
                        }
                        if act.down || act.tab_next {
                            bt_scan.move_selection(1);
                        }
                        if act.select {
                            if !snap.devices.is_empty() && !snap.connecting {
                                bt_scan.connect_selected();
                            } else if snap.devices.is_empty() && !snap.scanning && !snap.connecting {
                                bt_scan.start_scan();
                                bt_evdev_poll = Instant::now();
                            }
                        } else if (act.left || act.right) && !snap.scanning && !snap.connecting {
                            bt_scan.start_scan();
                            bt_evdev_poll = Instant::now();
                        }
                    }
                } else if input.calib.is_some() {
                    if act.back {
                        input.calib = None;
                        ctrl_note = Some(("Calibration canceled", Instant::now()));
                    } else {
                        input.update_calibration(&mut cfg);
                        if input.calib.is_none() {
                            ctrl_note = Some(("Sticks calibrated!", Instant::now()));
                        }
                    }
                } else if input.aux_wiz.is_some() {
                    if act.back {
                        input.aux_wiz = None;
                        ctrl_note = Some(("AUX binding canceled", Instant::now()));
                    } else {
                        input.update_aux_wizard(&mut cfg, act.select);
                        if input.aux_wiz.is_none() {
                            ctrl_note = Some(("AUX switches saved!", Instant::now()));
                        }
                    }
                } else if act.back {
                    cfg.save();
                    screen = AppScreen::MainMenu;
                } else if act.bind_aux && input.has_controller() {
                    input.start_aux_wizard(&cfg);
                } else if act.next_device && multi_dev {
                    input.cycle_device();
                    ctrl_note = Some(("Switched controller", Instant::now()));
                } else {
                    if act.up || act.tab_prev {
                        ctrl_idx = (ctrl_idx + actions.len() - 1) % actions.len();
                    }
                    if act.down || act.tab_next {
                        ctrl_idx = (ctrl_idx + 1) % actions.len();
                    }
                    let chosen = actions[ctrl_idx];
                    let toggle_hit = (act.left || act.right)
                        && matches!(
                            chosen,
                            ControllerAction::ToggleThrottleMode
                                | ControllerAction::ToggleRawDebug
                                | ControllerAction::ToggleWifi
                                | ControllerAction::NextDevice
                        );
                    if act.select || toggle_hit {
                        match chosen {
                            ControllerAction::CalibrateSticks => {
                                if input.has_controller() {
                                    input.start_calibration();
                                }
                            }
                            ControllerAction::BindAux => {
                                if input.has_controller() {
                                    input.start_aux_wizard(&cfg);
                                }
                            }
                            ControllerAction::ToggleThrottleMode => {
                                cfg.throttle_mode = cfg.throttle_mode.toggle();
                                cfg.save();
                            }
                            ControllerAction::BtBriefing => {
                                bt_briefing_return = AppScreen::Controller;
                                screen = AppScreen::BtBriefing;
                            }
                            ControllerAction::ToggleWifi => {
                                ctrl_note = Some((
                                    match wifi.toggle_manual() {
                                        Some(false) => "Wi-Fi OFF: BT lag-free",
                                        Some(true) => "Wi-Fi ON (may lag BT)",
                                        None => "No Wi-Fi radio found",
                                    },
                                    Instant::now(),
                                ));
                                renderer.set_wifi_ui(wifi.ui());
                            }
                            ControllerAction::ToggleRawDebug => {
                                ctrl_debug = !ctrl_debug;
                            }
                            ControllerAction::NextDevice => {
                                input.cycle_device();
                                ctrl_note = Some(("Switched controller", Instant::now()));
                            }
                            ControllerAction::ResetMapping => {
                                cfg.axis_thr = None;
                                cfg.axis_yaw = None;
                                cfg.axis_pit = None;
                                cfg.axis_rol = None;
                                cfg.invert_throttle = false;
                                cfg.invert_yaw = false;
                                cfg.invert_pitch = false;
                                cfg.invert_roll = false;
                                cfg.aux_arm = AuxBinding::None;
                                cfg.aux_mode = AuxBinding::None;
                                cfg.aux_turtle = AuxBinding::None;
                                cfg.aux_respawn = AuxBinding::None;
                                cfg.save();
                                input.scan_devices();
                                ctrl_note = Some(("Mappings reset to Auto", Instant::now()));
                            }
                            ControllerAction::ZeroImu => {
                                input.recenter_imu();
                                ctrl_note = Some(("IMU level zeroed!", Instant::now()));
                            }
                            ControllerAction::ScanDevices => {
                                input.scan_devices();
                                if input.has_controller() {
                                    ctrl_note = Some(("Controller detected!", Instant::now()));
                                } else {
                                    bt_scan.start_scan();
                                    bt_evdev_poll = Instant::now();
                                    ctrl_note = None;
                                }
                            }
                            ControllerAction::Back => {
                                cfg.save();
                                screen = AppScreen::MainMenu;
                            }
                        }
                    }
                }

                let active_note = ctrl_note.and_then(|(msg, ts)| {
                    if ts.elapsed() < Duration::from_secs(3) {
                        Some(msg)
                    } else {
                        None
                    }
                });
                if active_note.is_none() {
                    ctrl_note = None;
                }
                renderer.set_bt_scan_ui(bt_scan.ui());
                renderer.render_controller_screen(
                    &cfg,
                    &input,
                    ctrl_idx,
                    ctrl_debug,
                    active_note,
                    menu_time,
                );
            }
        }

        let hdmi_notice_fb = if display.needs_hdmi_notice(cfg.display_output, cfg.hdmi_lcd_backlight) {
            let nr = notice_renderer.get_or_insert_with(Renderer::new);
            let info = display.hdmi_status_text();
            nr.render_hdmi_lcd_notice(&cfg, &info);
            Some(nr.fb.as_slice())
        } else {
            None
        };
        display.present(
            &renderer.fb,
            renderer.width,
            renderer.height,
            cfg.display_output,
            cfg.hdmi_lcd_backlight,
            hdmi_notice_fb,
        );
        if let Some(r0) = flying_render_start {
            let work_ms = r0.elapsed().as_secs_f32() * 1000.0;
            perf_guard.record_frame(work_ms, cfg.hdmi_resolution, hdmi_active);
        }

        fps_counter += 1;
        if fps_timer.elapsed() >= Duration::from_secs(1) {
            fps_display = fps_counter;
            fps_counter = 0;
            fps_timer = Instant::now();
        }

        let spent = frame_start.elapsed();
        if spent < target_frame {
            std::thread::sleep(target_frame - spent);
        }
    }

    // Hold-Esc exit, SIGINT and SIGTERM all land here: save any unsaved DVR run & restore Wi-Fi.
    bt_scan.stop_and_close();
    dvr.flush_if_needed();
    wifi.restore_sync_on_exit();
    cfg.save();
}

/// Step within the active Settings focus level, looping around:
/// - When `focus_tabs` is true (on the tab strip): `Tab` advances to the next tab
///   (`Shift+Tab` goes to the previous tab).
/// - When `focus_tabs` is false (inside a tab's options): `Tab` advances to the next row
///   within the current tab (`Shift+Tab` goes to the previous row); `Esc` backs out to the tab strip.
fn step_settings_tab(
    tab: SettingsTab,
    row: usize,
    focus_tabs: bool,
    forward: bool,
) -> (SettingsTab, usize, bool) {
    if focus_tabs {
        let next_tab = if forward { tab.next() } else { tab.prev() };
        (next_tab, 0, true)
    } else {
        let rows = tab.row_count().max(1);
        let next_row = if forward {
            (row + 1) % rows
        } else {
            (row + rows - 1) % rows
        };
        (tab, next_row, false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_settings_tab_cycles_tabs_and_rows_independently() {
        // On the tab strip, Tab cycles through all category tabs and loops
        let mut cur = (SettingsTab::Flight, 0usize, true);
        let mut visited_tabs = Vec::new();
        for _ in 0..SettingsTab::ALL.len() {
            visited_tabs.push(cur.0);
            cur = step_settings_tab(cur.0, cur.1, cur.2, true);
            assert!(cur.2, "Tab on tab strip must stay on tab strip");
            assert_eq!(cur.1, 0);
        }
        assert_eq!(cur, (SettingsTab::Flight, 0, true));
        assert_eq!(visited_tabs.as_slice(), &SettingsTab::ALL);

        // Reverse (Shift+Tab) walks tabs in exact reverse order
        for expected in SettingsTab::ALL.iter().rev() {
            cur = step_settings_tab(cur.0, cur.1, cur.2, false);
            assert_eq!(cur, (*expected, 0, true));
        }

        // Inside any tab, Tab cycles through that tab's rows and loops without leaving the tab
        assert_eq!(SettingsTab::Camera.row_count(), 6);
        assert_eq!(SettingsTab::Osd.row_count(), 13);
        assert_eq!(SettingsTab::System.row_count(), 13);
        for tab in SettingsTab::ALL {
            let rows = tab.row_count();
            let mut r = (tab, 0usize, false);
            for expected_row in 0..rows {
                assert_eq!(r, (tab, expected_row, false));
                r = step_settings_tab(r.0, r.1, r.2, true);
            }
            assert_eq!(r, (tab, 0, false), "Tab inside {tab:?} must loop to row 0");
            let prev = step_settings_tab(r.0, r.1, r.2, false);
            assert_eq!(prev, (tab, rows - 1, false), "Shift+Tab at row 0 must wrap to last row");
        }
    }
}
