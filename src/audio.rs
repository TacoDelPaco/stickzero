//! Zero-dependency real-time drone audio synthesizer matched to each `QuadClass`.
//!
//! Runs on a dedicated background thread (keeping the 3D render thread at 0ms audio overhead)
//! and streams 22.05 kHz 16-bit mono PCM to ALSA (`aplay`) so it works seamlessly with
//! CardputerZero's ES8389 speaker and 3.5mm headphone jack while keeping a 100% static musl binary.

use crate::config::QuadClass;
use std::io::Write;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

const SAMPLE_RATE: f32 = 22050.0;
const CHUNK_SAMPLES: usize = 256; // ~11.6 ms per chunk for crisp low-latency audio

/// Acoustic synthesis profile tailored to a specific drone frame, prop size, KV, and duct style.
#[derive(Copy, Clone, Debug)]
pub struct DroneAudioProfile {
    pub idle_hz: f32,
    pub span_hz: f32,
    pub thr_exp: f32,
    pub max_hz: f32,
    pub spool_alpha: f32,
    pub sub_amp: f32,
    pub h2_amp: f32,
    pub h3_amp: f32,
    pub h4_amp: f32,
    pub grit: f32,
    pub wash_lfo_hz: f32,
    pub wash_depth: f32,
    pub noise_lp: f32,
    pub wind_gain: f32,
    pub wash_noise_gain: f32,
    pub motor_gain_idle: f32,
    pub motor_gain_full: f32,
    pub diff_mix: f32,
    pub arm_freqs: [f32; 3],
}

impl DroneAudioProfile {
    pub const fn for_quad(quad: QuadClass) -> Self {
        match quad {
            // 65mm Indoor Whoop: 0702 27000KV + 31mm tiny ducted props -> ultra-high bright mosquito buzz
            QuadClass::Whoop65 => Self {
                idle_hz: 410.0,
                span_hz: 1480.0,
                thr_exp: 0.78,
                max_hz: 2600.0,
                spool_alpha: 0.0034,
                sub_amp: 0.00,
                h2_amp: 0.42,
                h3_amp: 0.20,
                h4_amp: 0.08,
                grit: 0.05,
                wash_lfo_hz: 23.0,
                wash_depth: 0.075,
                noise_lp: 0.22,
                wind_gain: 0.065,
                wash_noise_gain: 0.11,
                motor_gain_idle: 0.048,
                motor_gain_full: 0.145,
                diff_mix: 0.045,
                arm_freqs: [1320.0, 1760.0, 2350.0],
            },
            // BetaFPV Air75 II: 0802SE 23000KV + 40mm 2-blade ducted props -> crisp lively 1S whine
            QuadClass::Air75II => Self {
                idle_hz: 315.0,
                span_hz: 1120.0,
                thr_exp: 0.80,
                max_hz: 2250.0,
                spool_alpha: 0.0029,
                sub_amp: 0.04,
                h2_amp: 0.36,
                h3_amp: 0.12,
                h4_amp: 0.05,
                grit: 0.08,
                wash_lfo_hz: 20.0,
                wash_depth: 0.085,
                noise_lp: 0.16,
                wind_gain: 0.085,
                wash_noise_gain: 0.13,
                motor_gain_idle: 0.052,
                motor_gain_full: 0.155,
                diff_mix: 0.055,
                arm_freqs: [1100.0, 1480.0, 1980.0],
            },
            // BetaFPV Meteor75 Pro II: 1102 22000KV + 45mm 3-blade ducted props -> fuller warm tri-blade hum
            QuadClass::Meteor75ProII => Self {
                idle_hz: 255.0,
                span_hz: 930.0,
                thr_exp: 0.84,
                max_hz: 2000.0,
                spool_alpha: 0.0024,
                sub_amp: 0.10,
                h2_amp: 0.30,
                h3_amp: 0.28,
                h4_amp: 0.08,
                grit: 0.12,
                wash_lfo_hz: 18.0,
                wash_depth: 0.095,
                noise_lp: 0.13,
                wind_gain: 0.095,
                wash_noise_gain: 0.145,
                motor_gain_idle: 0.056,
                motor_gain_full: 0.165,
                diff_mix: 0.058,
                arm_freqs: [980.0, 1320.0, 1760.0],
            },
            // Happymodel Mobula7 Freestyle HD: RS0802 25000KV + HQProp 40mm 3-blade ducted props -> snappy bright tri-blade rip
            QuadClass::Mobula7FreestyleHD => Self {
                idle_hz: 335.0,
                span_hz: 1210.0,
                thr_exp: 0.79,
                max_hz: 2380.0,
                spool_alpha: 0.0032,
                sub_amp: 0.05,
                h2_amp: 0.34,
                h3_amp: 0.26,
                h4_amp: 0.09,
                grit: 0.10,
                wash_lfo_hz: 21.0,
                wash_depth: 0.088,
                noise_lp: 0.17,
                wind_gain: 0.09,
                wash_noise_gain: 0.135,
                motor_gain_idle: 0.053,
                motor_gain_full: 0.160,
                diff_mix: 0.057,
                arm_freqs: [1180.0, 1580.0, 2120.0],
            },
            // Happymodel Mobula6 Freestyle HD: SE0702 28000KV + 31mm ducted props -> ultra-high-KV buzzing shriek
            QuadClass::Mobula6FreestyleHD => Self {
                idle_hz: 430.0,
                span_hz: 1540.0,
                thr_exp: 0.77,
                max_hz: 2700.0,
                spool_alpha: 0.0036,
                sub_amp: 0.01,
                h2_amp: 0.40,
                h3_amp: 0.28,
                h4_amp: 0.10,
                grit: 0.07,
                wash_lfo_hz: 24.0,
                wash_depth: 0.078,
                noise_lp: 0.21,
                wind_gain: 0.07,
                wash_noise_gain: 0.115,
                motor_gain_idle: 0.049,
                motor_gain_full: 0.150,
                diff_mix: 0.048,
                arm_freqs: [1380.0, 1840.0, 2460.0],
            },
            // 3" Sub-120g Toothpick: open 3" props, 2S/3S -> snappy mid-high open-air zip & rip
            QuadClass::Toothpick3 => Self {
                idle_hz: 215.0,
                span_hz: 840.0,
                thr_exp: 0.86,
                max_hz: 1850.0,
                spool_alpha: 0.0030,
                sub_amp: 0.14,
                h2_amp: 0.44,
                h3_amp: 0.22,
                h4_amp: 0.14,
                grit: 0.22,
                wash_lfo_hz: 17.0,
                wash_depth: 0.10,
                noise_lp: 0.25,
                wind_gain: 0.12,
                wash_noise_gain: 0.16,
                motor_gain_idle: 0.055,
                motor_gain_full: 0.17,
                diff_mix: 0.075,
                arm_freqs: [880.0, 1180.0, 1580.0],
            },
            // 5" 6S Freestyle: 2207 1950KV + 5.1" 3-blade props -> deep throaty growl & booming propwash
            QuadClass::Freestyle5 => Self {
                idle_hz: 132.0,
                span_hz: 565.0,
                thr_exp: 0.90,
                max_hz: 1350.0,
                spool_alpha: 0.0019,
                sub_amp: 0.28,
                h2_amp: 0.52,
                h3_amp: 0.38,
                h4_amp: 0.20,
                grit: 0.38,
                wash_lfo_hz: 13.5,
                wash_depth: 0.13,
                noise_lp: 0.11,
                wind_gain: 0.14,
                wash_noise_gain: 0.20,
                motor_gain_idle: 0.062,
                motor_gain_full: 0.185,
                diff_mix: 0.085,
                arm_freqs: [620.0, 820.0, 1100.0],
            },
            // 5" 6S Racer: high-KV 2207 + steep racing props -> fierce screaming shriek & instant bark
            QuadClass::Racer5 => Self {
                idle_hz: 162.0,
                span_hz: 720.0,
                thr_exp: 0.85,
                max_hz: 1650.0,
                spool_alpha: 0.0033,
                sub_amp: 0.20,
                h2_amp: 0.58,
                h3_amp: 0.44,
                h4_amp: 0.28,
                grit: 0.48,
                wash_lfo_hz: 16.0,
                wash_depth: 0.11,
                noise_lp: 0.18,
                wind_gain: 0.15,
                wash_noise_gain: 0.18,
                motor_gain_idle: 0.060,
                motor_gain_full: 0.19,
                diff_mix: 0.095,
                arm_freqs: [740.0, 990.0, 1320.0],
            },
        }
    }
}

#[inline]
fn quad_to_u8(quad: QuadClass) -> u8 {
    match quad {
        QuadClass::Air75II => 0,
        QuadClass::Meteor75ProII => 1,
        QuadClass::Whoop65 => 2,
        QuadClass::Toothpick3 => 3,
        QuadClass::Freestyle5 => 4,
        QuadClass::Racer5 => 5,
        QuadClass::Mobula7FreestyleHD => 6,
        QuadClass::Mobula6FreestyleHD => 7,
    }
}

#[inline]
fn quad_from_u8(v: u8) -> QuadClass {
    match v {
        1 => QuadClass::Meteor75ProII,
        2 => QuadClass::Whoop65,
        3 => QuadClass::Toothpick3,
        4 => QuadClass::Freestyle5,
        5 => QuadClass::Racer5,
        6 => QuadClass::Mobula7FreestyleHD,
        7 => QuadClass::Mobula6FreestyleHD,
        _ => QuadClass::Air75II,
    }
}

/// Bounded peak linear gain for collision audio (`0.152..=0.38`, clearly audible on small speakers).
#[inline]
pub(crate) fn hit_sound_gain(intensity: f32) -> f32 {
    0.14 + 0.24 * intensity.clamp(0.05, 1.0)
}

/// Soft linear gain for gate/score chimes (~10 dB quieter than prior `0.18`).
#[inline]
pub(crate) const fn gate_sound_gain() -> f32 {
    0.062
}

const SIN_LUT_LEN: usize = 2048;

/// Precompute one full cycle of `sin(2π·x)` in a compact L1-resident table (zero per-sample trig).
fn build_sin_lut() -> [f32; SIN_LUT_LEN] {
    let mut lut = [0.0f32; SIN_LUT_LEN];
    let step = std::f32::consts::TAU / SIN_LUT_LEN as f32;
    for (i, slot) in lut.iter_mut().enumerate() {
        *slot = (i as f32 * step).sin();
    }
    lut
}

/// Linearly interpolated sine lookup taking `cycles` in any range (typically `0.0..2.0`).
#[inline(always)]
fn fast_sin(lut: &[f32; SIN_LUT_LEN], cycles: f32) -> f32 {
    let idx_f = cycles * SIN_LUT_LEN as f32;
    let i0 = (idx_f.floor() as i32).rem_euclid(SIN_LUT_LEN as i32) as usize;
    let i1 = (i0 + 1) & (SIN_LUT_LEN - 1);
    let frac = idx_f - idx_f.floor();
    lut[i0] + (lut[i1] - lut[i0]) * frac
}

/// Fast rational Pade soft-clip approximating `x.tanh()` without libm calls.
#[inline(always)]
fn fast_tanh(x: f32) -> f32 {
    if x <= -3.0 {
        -1.0
    } else if x >= 3.0 {
        1.0
    } else {
        let x2 = x * x;
        x * (27.0 + x2) / (27.0 + 9.0 * x2)
    }
}

/// Lock-free telemetry snapshot shared from physics/main loop to the audio synth thread.
pub struct AudioShared {
    pub enabled: AtomicBool,
    pub flying: AtomicBool,
    pub analog_fx: AtomicBool,
    pub quad_class: AtomicU8,
    pub throttle_bits: AtomicU32,
    pub speed_bits: AtomicU32,
    pub prop_wash_bits: AtomicU32,
    pub pitch_mix_bits: AtomicU32,
    pub roll_mix_bits: AtomicU32,
    pub low_batt: AtomicBool,
    pub event_arm: AtomicBool,
    pub event_gate: AtomicBool,
    pub event_hit_bits: AtomicU32,
    pub quit: AtomicBool,
}

impl AudioShared {
    pub fn new(enabled: bool, quad: QuadClass) -> Self {
        Self {
            enabled: AtomicBool::new(enabled),
            flying: AtomicBool::new(false),
            analog_fx: AtomicBool::new(true),
            quad_class: AtomicU8::new(quad_to_u8(quad)),
            throttle_bits: AtomicU32::new(0.0f32.to_bits()),
            speed_bits: AtomicU32::new(0.0f32.to_bits()),
            prop_wash_bits: AtomicU32::new(0.0f32.to_bits()),
            pitch_mix_bits: AtomicU32::new(0.0f32.to_bits()),
            roll_mix_bits: AtomicU32::new(0.0f32.to_bits()),
            low_batt: AtomicBool::new(false),
            event_arm: AtomicBool::new(false),
            event_gate: AtomicBool::new(false),
            event_hit_bits: AtomicU32::new(0),
            quit: AtomicBool::new(false),
        }
    }
}

pub struct AudioEngine {
    pub shared: Arc<AudioShared>,
    handle: Option<JoinHandle<()>>,
}

impl AudioEngine {
    pub fn start(enabled: bool, quad: QuadClass) -> Self {
        let shared = Arc::new(AudioShared::new(enabled, quad));
        let bg = Arc::clone(&shared);
        let handle = thread::spawn(move || audio_thread(bg));
        Self {
            shared,
            handle: Some(handle),
        }
    }

    pub fn set_enabled(&self, on: bool) {
        self.shared.enabled.store(on, Ordering::Relaxed);
    }

    pub fn set_quad_class(&self, quad: QuadClass) {
        self.shared.quad_class.store(quad_to_u8(quad), Ordering::Relaxed);
    }

    pub fn set_flying(&self, flying: bool, analog_fx: bool) {
        self.shared.flying.store(flying, Ordering::Relaxed);
        self.shared.analog_fx.store(analog_fx, Ordering::Relaxed);
    }

    pub fn update_telemetry(
        &self,
        throttle: f32,
        speed_mps: f32,
        prop_wash: f32,
        pitch_cmd: f32,
        roll_cmd: f32,
        low_batt: bool,
    ) {
        self.shared.throttle_bits.store(throttle.to_bits(), Ordering::Relaxed);
        self.shared.speed_bits.store(speed_mps.to_bits(), Ordering::Relaxed);
        self.shared.prop_wash_bits.store(prop_wash.to_bits(), Ordering::Relaxed);
        self.shared.pitch_mix_bits.store(pitch_cmd.to_bits(), Ordering::Relaxed);
        self.shared.roll_mix_bits.store(roll_cmd.to_bits(), Ordering::Relaxed);
        self.shared.low_batt.store(low_batt, Ordering::Relaxed);
    }

    pub fn trigger_arm(&self) {
        self.shared.event_arm.store(true, Ordering::Relaxed);
    }

    pub fn trigger_gate(&self) {
        self.shared.event_gate.store(true, Ordering::Relaxed);
    }

    pub fn trigger_hit(&self, intensity: f32) {
        let clamped = intensity.clamp(0.05, 1.0);
        // Positive IEEE-754 f32 values preserve monotonic ordering as u32 bits.
        self.shared.event_hit_bits.fetch_max(clamped.to_bits(), Ordering::Relaxed);
    }
}

impl Drop for AudioEngine {
    fn drop(&mut self) {
        self.shared.quit.store(true, Ordering::Relaxed);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

fn spawn_aplay() -> Option<Child> {
    let mut cmd = Command::new("aplay");
    if let Ok(dev) = std::env::var("STICKZERO_AUDIO_DEV") {
        let dev = dev.trim();
        if !dev.is_empty() {
            cmd.args(["-D", dev]);
        }
    }
    cmd.args([
            "-q",
            "-t", "raw",
            "-f", "S16_LE",
            "-c", "1",
            "-r", "22050",
            "--buffer-time=80000",
            "--period-time=16000",
        ])
        .stdin(Stdio::piped())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .ok()
}

fn audio_thread(shared: Arc<AudioShared>) {
    let sin_lut = build_sin_lut();
    let mut child: Option<Child> = None;
    let mut pcm = [0u8; CHUNK_SAMPLES * 2];
    let chunk_dur = Duration::from_secs_f64(CHUNK_SAMPLES as f64 / SAMPLE_RATE as f64);
    let mut next_chunk_at = Instant::now();

    // 4 brushless motor oscillators (FL, FR, RL, RR) in cycles wrapped at 2.0 so 0.5x sub-harmonics stay click-free
    let mut phases = [0.0f32; 4];
    let detune = [1.000f32, 1.019, 0.984, 1.033];
    let mut wash_lfo = 0.0f32;
    let mut lp_noise = 0.0f32;
    let mut rng: u32 = 0x9E37_79B9;

    // Event envelopes with independent phase accumulators to avoid inter-tone clicks
    let mut arm_timer = 0.0f32;
    let mut arm_phase = 0.0f32;
    let mut gate_timer = 0.0f32;
    let mut gate_phase = 0.0f32;
    let mut hit_timer = 0.0f32;
    let mut hit_dur = 0.10f32;
    let mut hit_intensity = 0.0f32;
    let mut hit_phase = 0.0f32;
    let mut hit_lp = 0.0f32;
    let mut batt_beep_accum = 0.0f32;
    let mut batt_phase = 0.0f32;

    // Smoothed throttle and flying envelope for click-free RPM & arm/disarm transitions
    let mut smooth_thr = 0.0f32;
    let mut motor_env = 0.0f32;

    while !shared.quit.load(Ordering::Relaxed) {
        let enabled = shared.enabled.load(Ordering::Relaxed);
        let flying = shared.flying.load(Ordering::Relaxed);

        if !enabled {
            if let Some(mut c) = child.take() {
                let _ = c.kill();
                let _ = c.wait();
            }
            thread::sleep(Duration::from_millis(50));
            next_chunk_at = Instant::now();
            continue;
        }

        if child.is_none() {
            child = spawn_aplay();
            // Pre-fill ~35 ms (3 chunks) immediately so ALSA starts with underrun headroom
            next_chunk_at = Instant::now()
                .checked_sub(chunk_dur * 3)
                .unwrap_or_else(Instant::now);
            if child.is_none() {
                thread::sleep(Duration::from_millis(1000));
                continue;
            }
        }

        // Wall-clock pacing prevents filling the 64 KB Linux pipe buffer while keeping ~35 ms cushion
        let now = Instant::now();
        if next_chunk_at > now {
            thread::sleep(next_chunk_at - now);
        } else if now.duration_since(next_chunk_at) > Duration::from_millis(45) {
            next_chunk_at = now;
        }
        next_chunk_at += chunk_dur;

        // Check one-shot triggers
        if shared.event_arm.swap(false, Ordering::Relaxed) {
            arm_timer = 0.42;
            arm_phase = 0.0;
        }
        if shared.event_gate.swap(false, Ordering::Relaxed) {
            gate_timer = 0.18;
            gate_phase = 0.0;
        }
        let hit_bits = shared.event_hit_bits.swap(0, Ordering::Relaxed);
        if hit_bits != 0 {
            let inten = f32::from_bits(hit_bits).clamp(0.05, 1.0);
            if hit_timer <= 0.0 || inten >= hit_intensity {
                hit_intensity = inten;
                hit_dur = 0.095 + 0.050 * inten;
                hit_timer = hit_dur;
                hit_phase = 0.0;
            }
        }

        let quad = quad_from_u8(shared.quad_class.load(Ordering::Relaxed));
        let prof = DroneAudioProfile::for_quad(quad);

        let target_thr = f32::from_bits(shared.throttle_bits.load(Ordering::Relaxed)).clamp(0.0, 1.0);
        let speed = f32::from_bits(shared.speed_bits.load(Ordering::Relaxed)).clamp(0.0, 50.0);
        let prop_wash = f32::from_bits(shared.prop_wash_bits.load(Ordering::Relaxed)).clamp(0.0, 1.0);
        let pitch_mix = f32::from_bits(shared.pitch_mix_bits.load(Ordering::Relaxed)).clamp(-1.0, 1.0);
        let roll_mix = f32::from_bits(shared.roll_mix_bits.load(Ordering::Relaxed)).clamp(-1.0, 1.0);
        let low_batt = shared.low_batt.load(Ordering::Relaxed);
        let analog_fx = shared.analog_fx.load(Ordering::Relaxed);

        let dt = 1.0 / SAMPLE_RATE;
        let norm = 1.0 / (1.0 + prof.sub_amp + prof.h2_amp + prof.h3_amp + prof.h4_amp);
        let motor_norm = 0.25 * norm * 1.45;
        let dm = prof.diff_mix;
        let mixes = [
            1.0 + dm * pitch_mix + dm * roll_mix,
            1.0 + dm * pitch_mix - dm * roll_mix,
            1.0 - dm * pitch_mix + dm * roll_mix,
            1.0 - dm * pitch_mix - dm * roll_mix,
        ];
        let speed_wind = (speed / 30.0).clamp(0.0, 1.0) * prof.wind_gain + prop_wash * prof.wash_noise_gain;
        let ctrl_spool = (prof.spool_alpha * 16.0).min(1.0);
        let motor_env_target = if flying { 1.0 } else { 0.0 };
        let use_grit = prof.grit > 0.05;
        let use_sub = prof.sub_amp > 0.0;
        let hit_gain = hit_sound_gain(hit_intensity);
        let gate_gain = gate_sound_gain();

        let mut drive = 1.0f32;
        let mut inv_sqrt_drive = 1.0f32;
        let mut motor_vol = prof.motor_gain_idle;
        let mut wind_vol = 0.0f32;
        let mut freq_steps = [0.0f32; 4];

        for i in 0..CHUNK_SAMPLES {
            // Fast xorshift32 white noise in -1..1
            rng ^= rng << 13;
            rng ^= rng >> 17;
            rng ^= rng << 5;
            let white = ((rng as i32) as f32) * (1.0 / 2147483648.0);
            lp_noise += (white - lp_noise) * prof.noise_lp;

            // Update expensive nonlinear curves at 16-sample control rate (~1.38 kHz)
            if (i & 15) == 0 {
                if flying {
                    smooth_thr += (target_thr - smooth_thr) * ctrl_spool;
                } else {
                    smooth_thr *= 0.923;
                }
                let base_freq = prof.idle_hz + smooth_thr.powf(prof.thr_exp) * prof.span_hz;
                drive = 1.0 + prof.grit * (0.35 + 1.45 * smooth_thr);
                inv_sqrt_drive = 1.0 / drive.sqrt();
                motor_vol = prof.motor_gain_idle + smooth_thr * prof.motor_gain_full;
                wind_vol = speed_wind;

                wash_lfo += dt * 16.0 * prof.wash_lfo_hz;
                if wash_lfo >= 1.0 {
                    wash_lfo -= 1.0;
                }
                let wash_mod = 1.0 + fast_sin(&sin_lut, wash_lfo) * prop_wash * prof.wash_depth;
                for m in 0..4 {
                    let f = (base_freq * detune[m] * mixes[m] * wash_mod).clamp(90.0, prof.max_hz);
                    freq_steps[m] = f * dt;
                }
            }

            motor_env += (motor_env_target - motor_env) * 0.0030;
            let mut sample = 0.0f32;

            if motor_env > 0.001 {
                let mut motor_sum = 0.0f32;
                for m in 0..4 {
                    let mut p = phases[m] + freq_steps[m];
                    if p >= 2.0 {
                        p -= 2.0;
                    }
                    phases[m] = p;
                    let mut tone = fast_sin(&sin_lut, p)
                        + fast_sin(&sin_lut, p * 2.0) * prof.h2_amp
                        + fast_sin(&sin_lut, p * 3.0) * prof.h3_amp
                        + fast_sin(&sin_lut, p * 4.0) * prof.h4_amp;
                    if use_sub {
                        tone += fast_sin(&sin_lut, p * 0.5) * prof.sub_amp;
                    }
                    if use_grit {
                        tone = fast_tanh(tone * drive) * inv_sqrt_drive;
                    }
                    motor_sum += tone;
                }
                let prop_sample = motor_sum * motor_norm * motor_vol + lp_noise * wind_vol;
                sample += prop_sample * motor_env;

                // Subtle 5.8GHz analog VTX audio hiss floor
                if analog_fx {
                    sample += white * 0.009 * motor_env;
                }

                // Low battery Betaflight double-beep (softened)
                if low_batt {
                    batt_beep_accum += dt;
                    if batt_beep_accum > 2.6 {
                        batt_beep_accum = 0.0;
                    }
                    let beep_on = (batt_beep_accum < 0.07)
                        || (batt_beep_accum > 0.13 && batt_beep_accum < 0.20);
                    if beep_on {
                        batt_phase += dt * 2100.0;
                        if batt_phase >= 1.0 {
                            batt_phase -= 1.0;
                        }
                        sample += fast_sin(&sin_lut, batt_phase) * 0.08;
                    }
                } else {
                    batt_beep_accum = 0.5;
                }
            }

            // Bluejay / BLHeli / AM32 arming chirp (softened with smooth per-note envelope)
            if arm_timer > 0.0 {
                arm_timer = (arm_timer - dt).max(0.0);
                let (freq, local_u) = if arm_timer > 0.28 {
                    (prof.arm_freqs[0], (0.42 - arm_timer) / 0.14)
                } else if arm_timer > 0.14 {
                    (prof.arm_freqs[1], (0.28 - arm_timer) / 0.14)
                } else {
                    (prof.arm_freqs[2], (0.14 - arm_timer) / 0.14)
                };
                let lu = local_u.clamp(0.0, 1.0);
                let note_env = (lu * 9.0).min(1.0) * (1.0 - lu).max(0.0).sqrt();
                arm_phase += dt * freq;
                if arm_phase >= 1.0 {
                    arm_phase -= 1.0;
                }
                sample += fast_sin(&sin_lut, arm_phase) * 0.10 * note_env;
            }

            // Gate / loop score chime (warm quiet dual-tone with smooth per-note envelope)
            if gate_timer > 0.0 {
                gate_timer = (gate_timer - dt).max(0.0);
                let (freq, local_u) = if gate_timer > 0.09 {
                    (880.0, (0.18 - gate_timer) / 0.09)
                } else {
                    (1175.0, (0.09 - gate_timer) / 0.09)
                };
                let lu = local_u.clamp(0.0, 1.0);
                let note_env = (lu * 8.0).min(1.0) * (1.0 - lu).max(0.0).sqrt();
                gate_phase += dt * freq;
                if gate_phase >= 1.0 {
                    gate_phase -= 1.0;
                }
                sample += fast_sin(&sin_lut, gate_phase) * gate_gain * note_env;
            }

            // Wall/ground impact speaker-audible polycarbonate frame thump + duct slap transient
            if hit_timer > 0.0 {
                hit_timer = (hit_timer - dt).max(0.0);
                let u = (hit_timer / hit_dur.max(0.01)).clamp(0.0, 1.0);
                let env = u * u;
                let thock_hz = 115.0 + (155.0 + 85.0 * hit_intensity) * env;
                hit_phase += dt * thock_hz;
                if hit_phase >= 1.0 {
                    hit_phase -= 1.0;
                }
                hit_lp += (white - hit_lp) * 0.28;
                let crackle = if analog_fx && hit_intensity > 0.55 {
                    white * 0.025 * (hit_intensity - 0.55)
                } else {
                    0.0
                };
                sample += (fast_sin(&sin_lut, hit_phase) * 0.62 + hit_lp * 0.65) * hit_gain * env
                    + crackle * env;
            }

            // Gentle master soft clip and convert to S16_LE
            let clipped = fast_tanh(sample * 1.05).clamp(-0.98, 0.98);
            let s16 = (clipped * 30000.0) as i16;
            let bytes = s16.to_le_bytes();
            pcm[i * 2] = bytes[0];
            pcm[i * 2 + 1] = bytes[1];
        }

        if let Some(ref mut c) = child {
            if let Some(ref mut stdin) = c.stdin {
                if stdin.write_all(&pcm).is_err() {
                    let _ = c.kill();
                    let _ = c.wait();
                    child = None;
                }
            }
        }
    }

    if let Some(mut c) = child {
        let _ = c.kill();
        let _ = c.wait();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_drone_audio_profiles_match_each_quad_class() {
        let mob6 = DroneAudioProfile::for_quad(QuadClass::Mobula6FreestyleHD);
        let w65 = DroneAudioProfile::for_quad(QuadClass::Whoop65);
        let mob7 = DroneAudioProfile::for_quad(QuadClass::Mobula7FreestyleHD);
        let air75 = DroneAudioProfile::for_quad(QuadClass::Air75II);
        let met75 = DroneAudioProfile::for_quad(QuadClass::Meteor75ProII);
        let tp3 = DroneAudioProfile::for_quad(QuadClass::Toothpick3);
        let rac5 = DroneAudioProfile::for_quad(QuadClass::Racer5);
        let fre5 = DroneAudioProfile::for_quad(QuadClass::Freestyle5);

        // Smaller high-KV whoops spin at noticeably higher blade-pass frequencies than 3" and 5" quads
        assert!(mob6.idle_hz > w65.idle_hz);
        assert!(w65.idle_hz > mob7.idle_hz);
        assert!(mob7.idle_hz > air75.idle_hz);
        assert!(air75.idle_hz > met75.idle_hz);
        assert!(met75.idle_hz > tp3.idle_hz);
        assert!(tp3.idle_hz > rac5.idle_hz);
        assert!(rac5.idle_hz > fre5.idle_hz);

        // 5" quads carry deeper sub-harmonic growl and prop bite than tinywhoops
        assert!(fre5.sub_amp > air75.sub_amp);
        assert!(rac5.grit > fre5.grit && fre5.grit > air75.grit);
        assert!(met75.h3_amp > air75.h3_amp, "45mm tri-blade Meteor75 should have stronger 3rd harmonic than 2-blade Air75");
        assert!(mob7.h3_amp > air75.h3_amp, "40mm tri-blade Mobula7 HD should have stronger 3rd harmonic than 2-blade Air75");

        // All quad classes roundtrip through atomic u8 index
        for q in [
            QuadClass::Air75II,
            QuadClass::Meteor75ProII,
            QuadClass::Mobula7FreestyleHD,
            QuadClass::Mobula6FreestyleHD,
            QuadClass::Whoop65,
            QuadClass::Toothpick3,
            QuadClass::Freestyle5,
            QuadClass::Racer5,
        ] {
            assert_eq!(quad_from_u8(quad_to_u8(q)), q);
        }
    }

    #[test]
    fn test_hit_audio_intensity_scaling_and_bounded_gain() {
        let shared = Arc::new(AudioShared::new(false, QuadClass::Air75II));
        let engine = AudioEngine {
            shared: Arc::clone(&shared),
            handle: None,
        };

        // Retains maximum intensity across multiple triggers within a frame and clamps to 0.05..=1.0
        engine.trigger_hit(0.25);
        engine.trigger_hit(0.72);
        engine.trigger_hit(0.40);
        let bits = shared.event_hit_bits.swap(0, Ordering::Relaxed);
        let peak = f32::from_bits(bits);
        assert!((peak - 0.72).abs() < 1e-5, "Expected max retained intensity 0.72, got {peak}");
        assert_eq!(shared.event_hit_bits.load(Ordering::Relaxed), 0, "Swap must clear pending hit");

        // Clamping lower and upper bounds
        engine.trigger_hit(0.0);
        assert!((f32::from_bits(shared.event_hit_bits.swap(0, Ordering::Relaxed)) - 0.05).abs() < 1e-5);
        engine.trigger_hit(2.5);
        assert!((f32::from_bits(shared.event_hit_bits.swap(0, Ordering::Relaxed)) - 1.0).abs() < 1e-5);

        // Hit gain is strictly monotonic and audible on small speakers (0.14..=0.40)
        let g_lo = hit_sound_gain(0.05);
        let g_mid = hit_sound_gain(0.5);
        let g_hi = hit_sound_gain(1.0);
        assert!(g_lo >= 0.14 && g_lo < g_mid && g_mid < g_hi && g_hi <= 0.40);

        // Gate chime must stay soft and noticeably quieter than a mid-strength hit
        let g_gate = gate_sound_gain();
        assert!(g_gate > 0.0 && g_gate <= 0.08 && g_gate < g_mid);

        // Fast sine LUT and Pade tanh accuracy checks
        let lut = build_sin_lut();
        for k in 0..=400 {
            let cyc = k as f32 / 200.0; // 0.0..=2.0 cycles
            let err = (fast_sin(&lut, cyc) - (cyc * std::f32::consts::TAU).sin()).abs();
            assert!(err < 2e-3, "fast_sin error {err} too large at cycle {cyc}");
        }
        for k in -60..=60 {
            let x = k as f32 / 20.0; // -3.0..=3.0
            let err = (fast_tanh(x) - x.tanh()).abs();
            assert!(err < 0.025, "fast_tanh error {err} too large at x={x}");
        }
    }
}
