//! Video exporter for StickZero Blackbox DVR replays.
//!
//! - Automatically detects `ffmpeg` on the system (`PATH`): when available, pipes rendered
//!   `640x360 @ 30 FPS` RGB565 frames directly into `ffmpeg` stdin to produce a compact,
//!   universally shareable H.264 `.mp4` (with automatic `mpeg4` fallback if `libx264` is absent).
//! - If `ffmpeg` is not installed (or fails), seamlessly falls back to a built-in, zero-dependency
//!   pure-Rust **Baseline JPEG (YCbCr 4:2:0) + RIFF MJPEG `.avi`** encoder (`320x170 @ 30 FPS`
//!   with full `idx1` keyframe seek index).
//! - Runs asynchronously on a dedicated background thread (`ExportJob`) with live frame progress
//!   and clean cancellation so StickZero's UI never freezes.

use crate::config::Config;
use crate::dvr::{default_export_dir, track_slug, ReplayClip};
use crate::physics::QuadState;
use crate::renderer::Renderer;
use crate::tracks::TRACKS;
use std::fs::{self, File};
use std::io::{BufWriter, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

pub const EXPORT_FPS: u32 = 30;
const FFMPEG_W: usize = 640;
const FFMPEG_H: usize = 360;
const MJPEG_W: usize = 320;
const MJPEG_H: usize = 170;

static HAS_FFMPEG: OnceLock<bool> = OnceLock::new();

fn is_executable_file(path: &Path) -> bool {
    use std::os::unix::fs::PermissionsExt;
    fs::metadata(path)
        .map(|m| m.is_file() && (m.permissions().mode() & 0o111) != 0)
        .unwrap_or(false)
}

/// Zero-spawn cached check for whether `ffmpeg` is installed on the host / CardputerZero.
/// Avoids spawning `ffmpeg -version` on the UI thread (which stalls the CM0 when scrolling
/// over DVR REPLAY in the main menu).
pub fn has_ffmpeg() -> bool {
    *HAS_FFMPEG.get_or_init(|| {
        for dir in ["/usr/bin", "/usr/local/bin", "/bin"] {
            if is_executable_file(&Path::new(dir).join("ffmpeg")) {
                return true;
            }
        }
        if let Ok(path_var) = std::env::var("PATH") {
            for dir in path_var.split(':') {
                if !dir.is_empty() && is_executable_file(&Path::new(dir).join("ffmpeg")) {
                    return true;
                }
            }
        }
        false
    })
}

/// Short UI label describing which export format will be used on this device.
pub fn export_format_badge() -> &'static str {
    if has_ffmpeg() { "MP4 (ffmpeg)" } else { "AVI (MJPEG)" }
}

pub fn export_button_label() -> &'static str {
    if has_ffmpeg() { "MP4" } else { "AVI" }
}

#[derive(Clone, Debug)]
pub struct ExportResult {
    pub path: PathBuf,
    pub format_tag: &'static str,
}

/// Background video export handle polled at 60 Hz by the DVR UI.
pub struct ExportJob {
    pub format_tag: &'static str,
    done_frames: Arc<AtomicU32>,
    total_frames: Arc<AtomicU32>,
    cancel: Arc<AtomicBool>,
    result: Arc<Mutex<Option<Result<ExportResult, String>>>>,
}

impl ExportJob {
    /// Starts exporting `clip` into `~/StickZero-DVR/` on a background thread.
    pub fn start(clip: ReplayClip, base_cfg: Config) -> Self {
        Self::start_into(clip, base_cfg, default_export_dir(), has_ffmpeg())
    }

    pub fn start_into(
        clip: ReplayClip,
        base_cfg: Config,
        out_dir: PathBuf,
        prefer_ffmpeg: bool,
    ) -> Self {
        let step = ((clip.header.fps as usize) / (EXPORT_FPS as usize)).max(1);
        let total = clip.frames.len().div_ceil(step).max(1) as u32;
        let done_frames = Arc::new(AtomicU32::new(0));
        let total_frames = Arc::new(AtomicU32::new(total));
        let cancel = Arc::new(AtomicBool::new(false));
        let result = Arc::new(Mutex::new(None));
        let format_tag = if prefer_ffmpeg { "MP4" } else { "AVI" };

        let d = Arc::clone(&done_frames);
        let c = Arc::clone(&cancel);
        let r = Arc::clone(&result);
        let _ = std::thread::Builder::new()
            .name("sz-dvr-export".into())
            .spawn(move || {
                let res = run_export(&clip, &base_cfg, &out_dir, prefer_ffmpeg, &d, &c);
                if let Ok(mut g) = r.lock() {
                    *g = Some(res);
                }
            });

        Self { format_tag, done_frames, total_frames, cancel, result }
    }

    pub fn progress(&self) -> (u32, u32) {
        (
            self.done_frames.load(Ordering::Relaxed),
            self.total_frames.load(Ordering::Relaxed).max(1),
        )
    }

    pub fn cancel(&self) {
        self.cancel.store(true, Ordering::SeqCst);
    }

    pub fn take_result(&self) -> Option<Result<ExportResult, String>> {
        self.result.lock().ok().and_then(|mut g| g.take())
    }
}

fn run_export(
    clip: &ReplayClip,
    base_cfg: &Config,
    out_dir: &Path,
    prefer_ffmpeg: bool,
    done: &AtomicU32,
    cancel: &AtomicBool,
) -> Result<ExportResult, String> {
    fs::create_dir_all(out_dir).map_err(|e| format!("mkdir {}: {e}", out_dir.display()))?;
    let slug = track_slug(clip.header.track_idx());
    let ts = clip.header.timestamp_secs;
    let stem = format!("stickzero_{ts}_{slug}");

    if prefer_ffmpeg {
        let mp4_path = out_dir.join(format!("{stem}.mp4"));
        match export_via_ffmpeg(clip, base_cfg, &mp4_path, done, cancel) {
            Ok(_) => {
                return Ok(ExportResult { path: mp4_path, format_tag: "MP4" });
            }
            Err(e) if cancel.load(Ordering::Relaxed) => {
                let _ = fs::remove_file(&mp4_path);
                return Err(e);
            }
            Err(_) => {
                // Clean up failed ffmpeg attempt and seamlessly fall back to built-in MJPEG AVI
                let _ = fs::remove_file(&mp4_path);
                done.store(0, Ordering::Relaxed);
            }
        }
    }

    let avi_path = out_dir.join(format!("{stem}.avi"));
    export_mjpeg_avi(clip, base_cfg, &avi_path, MJPEG_W, MJPEG_H, done, cancel)?;
    Ok(ExportResult { path: avi_path, format_tag: "AVI" })
}

fn export_via_ffmpeg(
    clip: &ReplayClip,
    base_cfg: &Config,
    out_path: &Path,
    done: &AtomicU32,
    cancel: &AtomicBool,
) -> Result<u32, String> {
    for codec_args in [
        &["-c:v", "libx264", "-preset", "ultrafast", "-crf", "20"][..],
        &["-c:v", "mpeg4", "-q:v", "4"][..],
    ] {
        done.store(0, Ordering::Relaxed);
        match pipe_to_ffmpeg(clip, base_cfg, out_path, FFMPEG_W, FFMPEG_H, codec_args, done, cancel) {
            Ok(n) => return Ok(n),
            Err(e) if cancel.load(Ordering::Relaxed) => return Err(e),
            Err(_) => continue,
        }
    }
    Err("ffmpeg encode failed".into())
}

#[allow(clippy::too_many_arguments)]
fn pipe_to_ffmpeg(
    clip: &ReplayClip,
    base_cfg: &Config,
    out_path: &Path,
    w: usize,
    h: usize,
    codec_args: &[&str],
    done: &AtomicU32,
    cancel: &AtomicBool,
) -> Result<u32, String> {
    let size_arg = format!("{w}x{h}");
    let fps_arg = EXPORT_FPS.to_string();
    let mut cmd = Command::new("ffmpeg");
    cmd.args([
        "-y",
        "-loglevel", "error",
        "-f", "rawvideo",
        "-pix_fmt", "rgb565le",
        "-s", &size_arg,
        "-r", &fps_arg,
        "-i", "pipe:0",
    ])
    .args(codec_args)
    .args(["-pix_fmt", "yuv420p", "-movflags", "+faststart"])
    .arg(out_path)
    .stdin(Stdio::piped())
    .stdout(Stdio::null())
    .stderr(Stdio::null());

    let mut child = cmd.spawn().map_err(|e| format!("spawn ffmpeg: {e}"))?;
    let mut stdin = child.stdin.take().ok_or_else(|| "ffmpeg stdin unavailable".to_string())?;

    let cfg = clip.render_config(base_cfg);
    let track = &TRACKS[cfg.track_index];
    let mut renderer = Renderer::with_size(w, h);
    let mut quad = QuadState::spawn(track, &cfg);
    let step = ((clip.header.fps as usize) / (EXPORT_FPS as usize)).max(1);
    let mut row_bytes = vec![0u8; w * h * 2];
    let mut written = 0u32;

    for idx in (0..clip.frames.len()).step_by(step) {
        if cancel.load(Ordering::Relaxed) {
            drop(stdin);
            let _ = child.kill();
            let _ = child.wait();
            return Err("Export canceled".into());
        }
        let sticks = clip.apply_frame(idx, &mut quad);
        renderer.render_flight(&quad, &cfg, track, sticks, EXPORT_FPS, 16.0);
        for (i, &px) in renderer.fb.iter().enumerate() {
            let le = px.to_le_bytes();
            row_bytes[i * 2] = le[0];
            row_bytes[i * 2 + 1] = le[1];
        }
        if stdin.write_all(&row_bytes).is_err() {
            drop(stdin);
            let _ = child.wait();
            return Err("ffmpeg pipe closed".into());
        }
        written += 1;
        done.store(written, Ordering::Relaxed);
    }

    drop(stdin);
    let status = child.wait().map_err(|e| format!("wait ffmpeg: {e}"))?;
    if !status.success() {
        return Err(format!("ffmpeg exited with {status}"));
    }
    Ok(written)
}

/// Zero-dependency pure-Rust MJPEG `.avi` exporter.
pub fn export_mjpeg_avi(
    clip: &ReplayClip,
    base_cfg: &Config,
    out_path: &Path,
    w: usize,
    h: usize,
    done: &AtomicU32,
    cancel: &AtomicBool,
) -> Result<u32, String> {
    let cfg = clip.render_config(base_cfg);
    let track = &TRACKS[cfg.track_index];
    let mut renderer = Renderer::with_size(w, h);
    let mut quad = QuadState::spawn(track, &cfg);
    let step = ((clip.header.fps as usize) / (EXPORT_FPS as usize)).max(1);

    let file = File::create(out_path).map_err(|e| format!("create {}: {e}", out_path.display()))?;
    let mut avi = MjpegAviWriter::new(BufWriter::new(file), w as u32, h as u32, EXPORT_FPS)?;
    let mut jpeg_buf = Vec::with_capacity(32 * 1024);
    let mut written = 0u32;

    for idx in (0..clip.frames.len()).step_by(step) {
        if cancel.load(Ordering::Relaxed) {
            drop(avi);
            let _ = fs::remove_file(out_path);
            return Err("Export canceled".into());
        }
        let sticks = clip.apply_frame(idx, &mut quad);
        renderer.render_flight(&quad, &cfg, track, sticks, EXPORT_FPS, 16.0);
        jpeg_buf.clear();
        encode_rgb565_jpeg(&renderer.fb, w, h, &mut jpeg_buf);
        avi.write_frame(&jpeg_buf).map_err(|e| format!("write avi frame: {e}"))?;
        written += 1;
        done.store(written, Ordering::Relaxed);
    }

    avi.finish().map_err(|e| format!("finalize avi: {e}"))?;
    Ok(written)
}

// ================================================================================================
// RIFF AVI 1.0 (MJPEG) Container Writer (Zero External Dependencies)
// ================================================================================================

struct AviIndexEntry {
    offset: u32,
    size: u32,
}

struct MjpegAviWriter<W: Write + Seek> {
    w: W,
    width: u32,
    height: u32,
    fps: u32,
    frames: u32,
    max_frame_size: u32,
    movi_list_size_pos: u64,
    movi_start_pos: u64,
    avih_total_frames_pos: u64,
    avih_buf_size_pos: u64,
    strh_length_pos: u64,
    strh_buf_size_pos: u64,
    index: Vec<AviIndexEntry>,
}

impl<W: Write + Seek> MjpegAviWriter<W> {
    fn new(mut w: W, width: u32, height: u32, fps: u32) -> Result<Self, String> {
        let usec_per_frame = 1_000_000u32 / fps.max(1);
        let write_u32 = |out: &mut W, v: u32| -> Result<(), String> {
            out.write_all(&v.to_le_bytes()).map_err(|e| e.to_string())
        };
        let write_u16 = |out: &mut W, v: u16| -> Result<(), String> {
            out.write_all(&v.to_le_bytes()).map_err(|e| e.to_string())
        };

        // RIFF header (size patched in finish)
        w.write_all(b"RIFF").map_err(|e| e.to_string())?;
        write_u32(&mut w, 0)?;
        w.write_all(b"AVI ").map_err(|e| e.to_string())?;

        // LIST hdrl: 4 ("hdrl") + 8+56 (avih) + 12+8+56+8+40 (strl) = 192 bytes
        w.write_all(b"LIST").map_err(|e| e.to_string())?;
        write_u32(&mut w, 4 + 64 + 124)?;
        w.write_all(b"hdrl").map_err(|e| e.to_string())?;

        // avih (56-byte MainAVIHeader)
        w.write_all(b"avih").map_err(|e| e.to_string())?;
        write_u32(&mut w, 56)?;
        write_u32(&mut w, usec_per_frame)?; // dwMicroSecPerFrame
        write_u32(&mut w, width * height * 3 * fps)?; // dwMaxBytesPerSec
        write_u32(&mut w, 0)?; // dwPaddingGranularity
        write_u32(&mut w, 0x0000_0010)?; // dwFlags = AVIF_HASINDEX
        let avih_total_frames_pos = w.stream_position().map_err(|e| e.to_string())?;
        write_u32(&mut w, 0)?; // dwTotalFrames (patched)
        write_u32(&mut w, 0)?; // dwInitialFrames
        write_u32(&mut w, 1)?; // dwStreams
        let avih_buf_size_pos = w.stream_position().map_err(|e| e.to_string())?;
        write_u32(&mut w, 0)?; // dwSuggestedBufferSize (patched)
        write_u32(&mut w, width)?;
        write_u32(&mut w, height)?;
        for _ in 0..4 {
            write_u32(&mut w, 0)?; // dwReserved[4]
        }

        // LIST strl: 4 ("strl") + 8+56 (strh) + 8+40 (strf) = 116 bytes (+8 header = 124)
        w.write_all(b"LIST").map_err(|e| e.to_string())?;
        write_u32(&mut w, 4 + 64 + 48)?;
        w.write_all(b"strl").map_err(|e| e.to_string())?;

        // strh (56-byte AVIStreamHeader)
        w.write_all(b"strh").map_err(|e| e.to_string())?;
        write_u32(&mut w, 56)?;
        w.write_all(b"vids").map_err(|e| e.to_string())?;
        w.write_all(b"MJPG").map_err(|e| e.to_string())?;
        write_u32(&mut w, 0)?; // dwFlags
        write_u16(&mut w, 0)?; // wPriority
        write_u16(&mut w, 0)?; // wLanguage
        write_u32(&mut w, 0)?; // dwInitialFrames
        write_u32(&mut w, 1)?; // dwScale
        write_u32(&mut w, fps)?; // dwRate
        write_u32(&mut w, 0)?; // dwStart
        let strh_length_pos = w.stream_position().map_err(|e| e.to_string())?;
        write_u32(&mut w, 0)?; // dwLength (patched)
        let strh_buf_size_pos = w.stream_position().map_err(|e| e.to_string())?;
        write_u32(&mut w, 0)?; // dwSuggestedBufferSize (patched)
        write_u32(&mut w, 0xFFFF_FFFF)?; // dwQuality (default)
        write_u32(&mut w, 0)?; // dwSampleSize
        write_u16(&mut w, 0)?; // rcFrame.left
        write_u16(&mut w, 0)?; // rcFrame.top
        write_u16(&mut w, width as u16)?;
        write_u16(&mut w, height as u16)?;

        // strf (40-byte BITMAPINFOHEADER)
        w.write_all(b"strf").map_err(|e| e.to_string())?;
        write_u32(&mut w, 40)?;
        write_u32(&mut w, 40)?; // biSize
        write_u32(&mut w, width)?;
        write_u32(&mut w, height)?;
        write_u16(&mut w, 1)?; // biPlanes
        write_u16(&mut w, 24)?; // biBitCount
        w.write_all(b"MJPG").map_err(|e| e.to_string())?; // biCompression
        write_u32(&mut w, width * height * 3)?; // biSizeImage
        write_u32(&mut w, 0)?; // biXPelsPerMeter
        write_u32(&mut w, 0)?; // biYPelsPerMeter
        write_u32(&mut w, 0)?; // biClrUsed
        write_u32(&mut w, 0)?; // biClrImportant

        // LIST movi (size patched in finish)
        w.write_all(b"LIST").map_err(|e| e.to_string())?;
        let movi_list_size_pos = w.stream_position().map_err(|e| e.to_string())?;
        write_u32(&mut w, 0)?;
        let movi_start_pos = w.stream_position().map_err(|e| e.to_string())?;
        w.write_all(b"movi").map_err(|e| e.to_string())?;

        Ok(Self {
            w,
            width,
            height,
            fps,
            frames: 0,
            max_frame_size: 0,
            movi_list_size_pos,
            movi_start_pos,
            avih_total_frames_pos,
            avih_buf_size_pos,
            strh_length_pos,
            strh_buf_size_pos,
            index: Vec::new(),
        })
    }

    fn write_frame(&mut self, jpeg: &[u8]) -> std::io::Result<()> {
        let pos = self.w.stream_position()?;
        let rel_offset = (pos - self.movi_start_pos) as u32;
        let size = jpeg.len() as u32;
        self.w.write_all(b"00dc")?;
        self.w.write_all(&size.to_le_bytes())?;
        self.w.write_all(jpeg)?;
        if (size & 1) != 0 {
            self.w.write_all(&[0u8])?;
        }
        self.index.push(AviIndexEntry { offset: rel_offset, size });
        self.frames += 1;
        if size > self.max_frame_size {
            self.max_frame_size = size;
        }
        Ok(())
    }

    fn finish(mut self) -> std::io::Result<()> {
        let _ = (self.width, self.height, self.fps);
        let movi_end = self.w.stream_position()?;
        let movi_size = (movi_end - self.movi_start_pos) as u32;

        // idx1 chunk
        let idx_size = (self.index.len() * 16) as u32;
        self.w.write_all(b"idx1")?;
        self.w.write_all(&idx_size.to_le_bytes())?;
        for e in &self.index {
            self.w.write_all(b"00dc")?;
            self.w.write_all(&0x0000_0010u32.to_le_bytes())?; // AVIIF_KEYFRAME
            self.w.write_all(&e.offset.to_le_bytes())?;
            self.w.write_all(&e.size.to_le_bytes())?;
        }

        let file_end = self.w.stream_position()?;
        let riff_size = (file_end - 8) as u32;

        self.w.seek(SeekFrom::Start(4))?;
        self.w.write_all(&riff_size.to_le_bytes())?;
        self.w.seek(SeekFrom::Start(self.movi_list_size_pos))?;
        self.w.write_all(&movi_size.to_le_bytes())?;
        self.w.seek(SeekFrom::Start(self.avih_total_frames_pos))?;
        self.w.write_all(&self.frames.to_le_bytes())?;
        self.w.seek(SeekFrom::Start(self.avih_buf_size_pos))?;
        self.w.write_all(&self.max_frame_size.to_le_bytes())?;
        self.w.seek(SeekFrom::Start(self.strh_length_pos))?;
        self.w.write_all(&self.frames.to_le_bytes())?;
        self.w.seek(SeekFrom::Start(self.strh_buf_size_pos))?;
        self.w.write_all(&self.max_frame_size.to_le_bytes())?;
        self.w.flush()
    }
}

// ================================================================================================
// Pure-Rust Baseline JFIF JPEG Encoder (YCbCr 4:2:0, Annex K Tables, Zero External Crates)
// ================================================================================================

const ZIGZAG: [usize; 64] = [
     0,  1,  5,  6, 14, 15, 27, 28,
     2,  4,  7, 13, 16, 26, 29, 42,
     3,  8, 12, 17, 25, 30, 41, 43,
     9, 11, 18, 24, 31, 40, 44, 53,
    10, 19, 23, 32, 39, 45, 52, 54,
    20, 22, 33, 38, 46, 51, 55, 60,
    21, 34, 37, 47, 50, 56, 59, 61,
    35, 36, 48, 49, 57, 58, 62, 63,
];

/// Quality ~82 luminance quantization table (natural order, derived from JPEG Annex K).
const QUANT_Y: [u8; 64] = [
     6,  4,  4,  6,  9, 14, 18, 22,
     4,  4,  5,  7,  9, 21, 22, 20,
     5,  5,  6,  9, 14, 21, 25, 20,
     5,  6,  8, 10, 18, 31, 29, 22,
     6,  8, 13, 20, 24, 39, 37, 28,
     9, 13, 20, 23, 29, 37, 41, 33,
    18, 23, 28, 31, 37, 44, 43, 36,
    26, 33, 34, 35, 40, 36, 37, 36,
];

/// Quality ~82 chrominance quantization table (natural order, derived from JPEG Annex K).
const QUANT_C: [u8; 64] = [
     6,  6,  9, 17, 36, 36, 36, 36,
     6,  8,  9, 24, 36, 36, 36, 36,
     9,  9, 20, 36, 36, 36, 36, 36,
    17, 24, 36, 36, 36, 36, 36, 36,
    36, 36, 36, 36, 36, 36, 36, 36,
    36, 36, 36, 36, 36, 36, 36, 36,
    36, 36, 36, 36, 36, 36, 36, 36,
    36, 36, 36, 36, 36, 36, 36, 36,
];

// Standard JPEG Annex K Huffman tables
const DC_Y_BITS: [u8; 16] = [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0];
const DC_Y_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
const DC_C_BITS: [u8; 16] = [0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0];
const DC_C_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];

const AC_Y_BITS: [u8; 16] = [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d];
const AC_Y_VALS: [u8; 162] = [
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
    0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
];

const AC_C_BITS: [u8; 16] = [0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77];
const AC_C_VALS: [u8; 162] = [
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
    0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
    0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
    0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
    0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
    0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
];

struct JpegTables {
    cos_t: [[f32; 8]; 8],
    inv_qy: [f32; 64],
    inv_qc: [f32; 64],
    dc_y: [(u16, u8); 12],
    dc_c: [(u16, u8); 12],
    ac_y: [(u16, u8); 256],
    ac_c: [(u16, u8); 256],
}

static JPEG_TABLES: OnceLock<JpegTables> = OnceLock::new();

fn jpeg_tables() -> &'static JpegTables {
    JPEG_TABLES.get_or_init(|| {
        let mut cos_t = [[0.0f32; 8]; 8];
        for (u, row) in cos_t.iter_mut().enumerate() {
            let cu = if u == 0 { std::f32::consts::FRAC_1_SQRT_2 } else { 1.0 };
            for (x, slot) in row.iter_mut().enumerate() {
                let angle = ((2 * x + 1) * u) as f32 * std::f32::consts::PI / 16.0;
                *slot = 0.5 * cu * angle.cos();
            }
        }
        let mut inv_qy = [0.0f32; 64];
        let mut inv_qc = [0.0f32; 64];
        for i in 0..64 {
            inv_qy[i] = 1.0 / (QUANT_Y[i] as f32);
            inv_qc[i] = 1.0 / (QUANT_C[i] as f32);
        }
        JpegTables {
            cos_t,
            inv_qy,
            inv_qc,
            dc_y: build_huff_dc(&DC_Y_BITS, &DC_Y_VALS),
            dc_c: build_huff_dc(&DC_C_BITS, &DC_C_VALS),
            ac_y: build_huff_ac(&AC_Y_BITS, &AC_Y_VALS),
            ac_c: build_huff_ac(&AC_C_BITS, &AC_C_VALS),
        }
    })
}

fn build_huff_dc(bits: &[u8; 16], vals: &[u8; 12]) -> [(u16, u8); 12] {
    let mut tbl = [(0u16, 0u8); 12];
    let mut code = 0u16;
    let mut vi = 0usize;
    for (len_idx, &count) in bits.iter().enumerate() {
        let bit_len = (len_idx + 1) as u8;
        for _ in 0..count {
            let sym = vals[vi] as usize;
            tbl[sym] = (code, bit_len);
            code += 1;
            vi += 1;
        }
        code <<= 1;
    }
    tbl
}

fn build_huff_ac(bits: &[u8; 16], vals: &[u8; 162]) -> [(u16, u8); 256] {
    let mut tbl = [(0u16, 0u8); 256];
    let mut code = 0u16;
    let mut vi = 0usize;
    for (len_idx, &count) in bits.iter().enumerate() {
        let bit_len = (len_idx + 1) as u8;
        for _ in 0..count {
            let sym = vals[vi] as usize;
            tbl[sym] = (code, bit_len);
            code += 1;
            vi += 1;
        }
        code <<= 1;
    }
    tbl
}

struct BitWriter<'a> {
    out: &'a mut Vec<u8>,
    buf: u32,
    bits: u32,
}

impl<'a> BitWriter<'a> {
    #[inline]
    fn write_bits(&mut self, val: u16, n: u8) {
        let n = n as u32;
        self.buf = (self.buf << n) | ((val as u32) & ((1u32 << n) - 1));
        self.bits += n;
        while self.bits >= 8 {
            self.bits -= 8;
            let byte = ((self.buf >> self.bits) & 0xFF) as u8;
            self.out.push(byte);
            if byte == 0xFF {
                self.out.push(0x00);
            }
        }
    }

    fn flush(mut self) {
        if self.bits > 0 {
            let pad = (8 - self.bits) as u8;
            self.write_bits((1u16 << pad) - 1, pad);
        }
    }
}

#[inline]
fn rgb565_to_ycbcr(px: u16) -> (f32, f32, f32) {
    let r5 = ((px >> 11) & 0x1F) as i32;
    let g6 = ((px >> 5) & 0x3F) as i32;
    let b5 = (px & 0x1F) as i32;
    let r = (r5 << 3) | (r5 >> 2);
    let g = (g6 << 2) | (g6 >> 4);
    let b = (b5 << 3) | (b5 >> 2);
    let y = (((77 * r + 150 * g + 29 * b + 128) >> 8) - 128) as f32;
    let cb = ((-43 * r - 85 * g + 128 * b + 128) >> 8) as f32;
    let cr = ((128 * r - 107 * g - 21 * b + 128) >> 8) as f32;
    (y, cb, cr)
}

#[inline]
fn encode_block(
    block: &[f32; 64],
    inv_q: &[f32; 64],
    cos_t: &[[f32; 8]; 8],
    dc_tbl: &[(u16, u8); 12],
    ac_tbl: &[(u16, u8); 256],
    prev_dc: &mut i32,
    bw: &mut BitWriter<'_>,
) {
    // Separable 2D 8x8 DCT: rows then columns
    let mut tmp = [0.0f32; 64];
    for r in 0..8 {
        let row = r * 8;
        for u in 0..8 {
            let c = &cos_t[u];
            tmp[row + u] = block[row] * c[0]
                + block[row + 1] * c[1]
                + block[row + 2] * c[2]
                + block[row + 3] * c[3]
                + block[row + 4] * c[4]
                + block[row + 5] * c[5]
                + block[row + 6] * c[6]
                + block[row + 7] * c[7];
        }
    }

    let mut zz = [0i32; 64];
    for (v, c) in cos_t.iter().enumerate() {
        let vrow = v * 8;
        for u in 0..8 {
            let val = tmp[u] * c[0]
                + tmp[8 + u] * c[1]
                + tmp[16 + u] * c[2]
                + tmp[24 + u] * c[3]
                + tmp[32 + u] * c[4]
                + tmp[40 + u] * c[5]
                + tmp[48 + u] * c[6]
                + tmp[56 + u] * c[7];
            let nat = vrow + u;
            zz[ZIGZAG[nat]] = (val * inv_q[nat]).round() as i32;
        }
    }

    // DC coefficient (differential)
    let diff = zz[0] - *prev_dc;
    *prev_dc = zz[0];
    let (cat, bits) = vli_encode(diff);
    let (hcode, hlen) = dc_tbl[cat as usize];
    bw.write_bits(hcode, hlen);
    if cat > 0 {
        bw.write_bits(bits, cat);
    }

    // AC coefficients (RLE + Huffman)
    let mut last_nz = 63usize;
    while last_nz > 0 && zz[last_nz] == 0 {
        last_nz -= 1;
    }
    let mut run = 0u8;
    for &v in zz.iter().take(last_nz + 1).skip(1) {
        if v == 0 {
            run += 1;
            if run == 16 {
                let (zc, zl) = ac_tbl[0xF0]; // ZRL
                bw.write_bits(zc, zl);
                run = 0;
            }
        } else {
            let (cat, bits) = vli_encode(v);
            let sym = ((run << 4) | cat) as usize;
            let (hc, hl) = ac_tbl[sym];
            bw.write_bits(hc, hl);
            bw.write_bits(bits, cat);
            run = 0;
        }
    }
    if last_nz < 63 {
        let (eob_c, eob_l) = ac_tbl[0x00]; // EOB
        bw.write_bits(eob_c, eob_l);
    }
}

#[inline]
fn vli_encode(v: i32) -> (u8, u16) {
    if v == 0 {
        return (0, 0);
    }
    let abs = v.unsigned_abs().min(2047);
    let cat = (32 - abs.leading_zeros()) as u8;
    let bits = if v > 0 {
        abs as u16
    } else {
        ((1u32 << cat) - 1 - abs) as u16
    };
    (cat, bits)
}

fn write_dqt(out: &mut Vec<u8>, id: u8, q_nat: &[u8; 64]) {
    out.extend_from_slice(&[0xFF, 0xDB, 0x00, 67, id]);
    let mut q_zz = [0u8; 64];
    for nat in 0..64 {
        q_zz[ZIGZAG[nat]] = q_nat[nat];
    }
    out.extend_from_slice(&q_zz);
}

fn write_dht(out: &mut Vec<u8>, class_id: u8, bits: &[u8; 16], vals: &[u8]) {
    let len = (2 + 1 + 16 + vals.len()) as u16;
    out.extend_from_slice(&[0xFF, 0xC4, (len >> 8) as u8, (len & 0xFF) as u8, class_id]);
    out.extend_from_slice(bits);
    out.extend_from_slice(vals);
}

/// Encodes an RGB565 framebuffer into a spec-compliant Baseline JFIF JPEG (YCbCr 4:2:0).
pub fn encode_rgb565_jpeg(fb: &[u16], width: usize, height: usize, out: &mut Vec<u8>) {
    let tbl = jpeg_tables();

    // SOI + APP0 (JFIF 1.01)
    out.extend_from_slice(&[
        0xFF, 0xD8,
        0xFF, 0xE0, 0x00, 0x10, b'J', b'F', b'I', b'F', 0x00, 0x01, 0x01, 0x00,
        0x00, 0x01, 0x00, 0x01, 0x00, 0x00,
    ]);

    write_dqt(out, 0, &QUANT_Y);
    write_dqt(out, 1, &QUANT_C);

    // SOF0 (Baseline DCT, 8-bit, 3 components, 4:2:0)
    let w16 = width as u16;
    let h16 = height as u16;
    out.extend_from_slice(&[
        0xFF, 0xC0, 0x00, 17, 8,
        (h16 >> 8) as u8, (h16 & 0xFF) as u8,
        (w16 >> 8) as u8, (w16 & 0xFF) as u8,
        3,
        1, 0x22, 0, // Y: 2x2, quant 0
        2, 0x11, 1, // Cb: 1x1, quant 1
        3, 0x11, 1, // Cr: 1x1, quant 1
    ]);

    write_dht(out, 0x00, &DC_Y_BITS, &DC_Y_VALS);
    write_dht(out, 0x10, &AC_Y_BITS, &AC_Y_VALS);
    write_dht(out, 0x01, &DC_C_BITS, &DC_C_VALS);
    write_dht(out, 0x11, &AC_C_BITS, &AC_C_VALS);

    // SOS
    out.extend_from_slice(&[
        0xFF, 0xDA, 0x00, 12, 3,
        1, 0x00, // Y: DC 0, AC 0
        2, 0x11, // Cb: DC 1, AC 1
        3, 0x11, // Cr: DC 1, AC 1
        0x00, 0x3F, 0x00,
    ]);

    let mut bw = BitWriter { out, buf: 0, bits: 0 };
    let mut prev_y = 0i32;
    let mut prev_cb = 0i32;
    let mut prev_cr = 0i32;

    let mut y_blocks = [[0.0f32; 64]; 4];
    let mut cb_block = [0.0f32; 64];
    let mut cr_block = [0.0f32; 64];

    let max_x = width.saturating_sub(1);
    let max_y = height.saturating_sub(1);

    for my in (0..height).step_by(16) {
        for mx in (0..width).step_by(16) {
            for cy in 0..8 {
                let y0 = (my + cy * 2).min(max_y) * width;
                let y1 = (my + cy * 2 + 1).min(max_y) * width;
                for cx in 0..8 {
                    let x0 = (mx + cx * 2).min(max_x);
                    let x1 = (mx + cx * 2 + 1).min(max_x);

                    let (ya, cba, cra) = rgb565_to_ycbcr(fb[y0 + x0]);
                    let (yb, cbb, crb) = rgb565_to_ycbcr(fb[y0 + x1]);
                    let (yc, cbc, crc) = rgb565_to_ycbcr(fb[y1 + x0]);
                    let (yd, cbd, crd) = rgb565_to_ycbcr(fb[y1 + x1]);

                    let q_idx = ((cy >> 2) << 1) | (cx >> 2);
                    let ly = (cy & 3) * 2;
                    let lx = (cx & 3) * 2;
                    y_blocks[q_idx][ly * 8 + lx] = ya;
                    y_blocks[q_idx][ly * 8 + lx + 1] = yb;
                    y_blocks[q_idx][(ly + 1) * 8 + lx] = yc;
                    y_blocks[q_idx][(ly + 1) * 8 + lx + 1] = yd;

                    let cidx = cy * 8 + cx;
                    cb_block[cidx] = 0.25 * (cba + cbb + cbc + cbd);
                    cr_block[cidx] = 0.25 * (cra + crb + crc + crd);
                }
            }

            for yb in &y_blocks {
                encode_block(yb, &tbl.inv_qy, &tbl.cos_t, &tbl.dc_y, &tbl.ac_y, &mut prev_y, &mut bw);
            }
            encode_block(&cb_block, &tbl.inv_qc, &tbl.cos_t, &tbl.dc_c, &tbl.ac_c, &mut prev_cb, &mut bw);
            encode_block(&cr_block, &tbl.inv_qc, &tbl.cos_t, &tbl.dc_c, &tbl.ac_c, &mut prev_cr, &mut bw);
        }
    }

    bw.flush();
    // EOI
    out.extend_from_slice(&[0xFF, 0xD9]);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dvr::{ReplayFrame, ReplayHeader};
    use crate::math::{Quat, Vec3};
    use crate::physics::StickInput;

    #[test]
    fn test_pure_rust_jpeg_and_mjpeg_avi_export() {
        let dir = std::env::temp_dir().join(format!("sz_avi_test_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        let cfg = Config::default();
        let mut quad = QuadState::spawn(&TRACKS[0], &cfg);
        quad.armed = true;
        quad.has_flown = true;
        quad.on_ground = false;

        let mut frames = Vec::new();
        for i in 0..12 {
            quad.pos = Vec3::new(0.0, 2.5 + i as f32 * 0.1, 4.0 + i as f32 * 0.4);
            quad.rot = Quat::from_axis_angle(Vec3::UP, i as f32 * 0.04);
            quad.flight_time = i as f32 / 60.0;
            frames.push(ReplayFrame::from_state(
                &quad,
                StickInput { throttle: 0.5, yaw: 0.0, pitch: 0.25, roll: 0.0 },
            ));
        }
        let hdr = ReplayHeader::from_flight(&cfg, &quad, frames.len() as u32, 1_700_000_000);
        let clip = ReplayClip { header: hdr, frames };

        let avi_path = dir.join("test_out.avi");
        let done = AtomicU32::new(0);
        let cancel = AtomicBool::new(false);
        let count = export_mjpeg_avi(&clip, &cfg, &avi_path, MJPEG_W, MJPEG_H, &done, &cancel)
            .expect("pure-Rust MJPEG AVI export");
        assert_eq!(count, 6); // 12 frames @ 60Hz -> 6 frames @ 30fps

        let bytes = fs::read(&avi_path).unwrap();
        assert_eq!(&bytes[0..4], b"RIFF");
        assert_eq!(&bytes[8..12], b"AVI ");
        assert!(bytes.windows(4).any(|w| w == b"MJPG"));
        assert!(bytes.windows(4).any(|w| w == b"movi"));
        assert!(bytes.windows(4).any(|w| w == b"00dc"));
        assert!(bytes.windows(4).any(|w| w == b"idx1"));
        // Verify embedded JPEG SOI/EOI markers exist
        assert!(bytes.windows(2).any(|w| w == [0xFF, 0xD8]));
        assert!(bytes.windows(2).any(|w| w == [0xFF, 0xD9]));

        let _ = fs::remove_dir_all(&dir);
    }
}
