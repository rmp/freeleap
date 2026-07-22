//! freeleap-viewer — minimal side-by-side stereo viewer.
//!
//! Shows the left|right camera images in a minifb window. Keys:
//!
//! * `e` / `Shift+E` — exposure up / down
//! * `g` / `Shift+G` — analog gain up / down
//! * `l` — cycle LED patterns (all → left → center → right → off)
//! * `h` — toggle HDR
//! * `d` — toggle disparity view (needs calibration; uses freeleap-geom)
//! * `q` / `Esc` — quit
//!
//! Run `freeleap-viewer --replay file.flr` for a hardware-free demo.

use std::io::Read as _;
use std::path::{Path, PathBuf};
use std::time::Duration;

use freeleap::{Context, Device, Error, SyncFrameGrabber};
use freeleap_geom::{disparity_to_gray, BlockMatcher, StereoRectifier};
use freeleap_proto::controls::Control;
use freeleap_proto::frame::StereoFrame;
use freeleap_proto::modes::{VideoMode, DEFAULT_MODE};
use minifb::{Key, KeyRepeat, Scale, Window, WindowOptions};

#[derive(thiserror::Error, Debug)]
enum ViewerError {
    #[error(transparent)]
    Core(#[from] freeleap::Error),
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error("window: {0}")]
    Window(String),
    #[error("{0}")]
    Other(String),
}

/// LED cycle patterns: (left, center, right).
const LED_PATTERNS: [(bool, bool, bool); 5] = [
    (true, true, true),
    (true, false, false),
    (false, true, false),
    (false, false, true),
    (false, false, false),
];

struct State {
    exposure: u16,
    gain: u8,
    led_cycle: usize,
    hdr: bool,
    show_disparity: bool,
}

fn main() -> std::process::ExitCode {
    env_logger::init();
    let mut replay: Option<PathBuf> = None;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--replay" => replay = args.next().map(PathBuf::from),
            "--help" | "-h" => {
                println!("usage: freeleap-viewer [--replay file.flr]");
                println!("keys: e/E exposure, g/G gain, l LEDs, h HDR, d disparity, q quit");
                return std::process::ExitCode::SUCCESS;
            }
            other => {
                eprintln!("freeleap-viewer: unknown argument '{other}' (see --help)");
                return std::process::ExitCode::FAILURE;
            }
        }
    }
    match run(replay) {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("freeleap-viewer: {e}");
            std::process::ExitCode::FAILURE
        }
    }
}

fn run(replay: Option<PathBuf>) -> Result<(), ViewerError> {
    let (ctx, mode) = match &replay {
        Some(path) => (Context::replay(path)?, replay_mode(path)?),
        None => (Context::new()?, DEFAULT_MODE),
    };
    let mut device = ctx.open_first()?;
    println!(
        "streaming {}x{} @ {:.1} fps from {}",
        mode.width,
        mode.height,
        mode.fps(),
        device.info().backend_id
    );

    // Disparity view needs the calibration; missing calibration only
    // disables the `d` key.
    let rectifier = match device.read_calibration() {
        Ok(c) => match StereoRectifier::new(&c, mode.width, mode.height) {
            Ok(r) => Some(r),
            Err(e) => {
                log::warn!("disparity view disabled: {e}");
                None
            }
        },
        Err(e) => {
            log::warn!("disparity view disabled (no calibration): {e}");
            None
        }
    };
    let matcher = BlockMatcher {
        block_size: 9,
        min_disparity: 0,
        num_disparities: 64,
        ..BlockMatcher::default()
    };

    let (listener, grabber) = SyncFrameGrabber::pair(4);
    let handle = device.start(mode, listener)?;

    let (w, h) = (mode.width as usize, mode.height as usize);
    let mut window = Window::new(
        "freeleap-viewer — left | right (q quits)",
        2 * w,
        h,
        WindowOptions {
            scale: if h <= 240 { Scale::X2 } else { Scale::X1 },
            ..WindowOptions::default()
        },
    )
    .map_err(|e| ViewerError::Window(e.to_string()))?;
    window.set_target_fps(120);

    let mut state = State {
        exposure: 4000,
        gain: 24,
        led_cycle: 0,
        hdr: false,
        show_disparity: false,
    };
    let mut buffer = vec![0u32; 2 * w * h];
    let mut last_frame: Option<StereoFrame> = None;

    let result = loop {
        if !window.is_open() {
            break Ok(());
        }
        match grabber.next_frame(Duration::from_millis(50)) {
            Ok(f) => last_frame = Some(f),
            Err(Error::Timeout) => {} // no new frame yet — keep the UI live
            Err(e) => break Err(ViewerError::Core(e)),
        }
        if let Some(f) = &last_frame {
            render(&mut buffer, f, &state, rectifier.as_ref(), &matcher);
        }
        if handle_keys(&mut window, &mut device, &mut state, rectifier.is_some()) {
            break Ok(());
        }
        window
            .update_with_buffer(&buffer, 2 * w, h)
            .map_err(|e| ViewerError::Window(e.to_string()))?;
    };
    handle.stop();
    result
}

/// Compose the window buffer: left|right grayscale, or (in disparity mode)
/// rectified-left | disparity visualization.
fn render(
    buffer: &mut [u32],
    frame: &StereoFrame,
    state: &State,
    rectifier: Option<&StereoRectifier>,
    matcher: &BlockMatcher,
) {
    let (w, h) = (frame.width as usize, frame.height as usize);
    if state.show_disparity {
        if let Some(r) = rectifier {
            let rect = r.rectify(frame);
            let disparity = matcher.compute(&rect);
            let gray = disparity_to_gray(&disparity);
            blit_gray(buffer, 2 * w, 0, &rect.left, w, h);
            blit_gray(
                buffer,
                2 * w,
                w,
                &gray,
                disparity.width as usize,
                disparity.height as usize,
            );
            return;
        }
    }
    blit_gray(buffer, 2 * w, 0, &frame.left, w, h);
    blit_gray(buffer, 2 * w, w, &frame.right, w, h);
}

/// Copy a `w`×`h` grayscale image into an ARGB buffer of row stride
/// `stride`, starting at column `x0`.
fn blit_gray(buffer: &mut [u32], stride: usize, x0: usize, gray: &[u8], w: usize, h: usize) {
    for y in 0..h {
        for x in 0..w {
            let Some(&g) = gray.get(y * w + x) else {
                return;
            };
            let Some(px) = buffer.get_mut(y * stride + x0 + x) else {
                return;
            };
            *px = u32::from_le_bytes([g, g, g, 0]);
        }
    }
}

/// Process pressed keys; returns `true` when the user asked to quit.
fn handle_keys(
    window: &mut Window,
    device: &mut Device,
    state: &mut State,
    have_rectifier: bool,
) -> bool {
    if window.is_key_pressed(Key::Q, KeyRepeat::No)
        || window.is_key_pressed(Key::Escape, KeyRepeat::No)
    {
        return true;
    }
    let shift = window.is_key_down(Key::LeftShift) || window.is_key_down(Key::RightShift);

    if window.is_key_pressed(Key::E, KeyRepeat::Yes) {
        state.exposure = if shift {
            state.exposure.saturating_sub(250).max(10)
        } else {
            state.exposure.saturating_add(250)
        };
        set(device, Control::ExposureUs(state.exposure));
        println!("exposure -> {} us", state.exposure);
    }
    if window.is_key_pressed(Key::G, KeyRepeat::Yes) {
        state.gain = if shift {
            state.gain.saturating_sub(1).max(16)
        } else {
            (state.gain + 1).min(63)
        };
        set(device, Control::AnalogGain(state.gain));
        println!("analog gain -> {}", state.gain);
    }
    if window.is_key_pressed(Key::L, KeyRepeat::No) {
        state.led_cycle = (state.led_cycle + 1) % LED_PATTERNS.len();
        let (l, c, r) = LED_PATTERNS[state.led_cycle];
        set(device, Control::LedLeft(l));
        set(device, Control::LedCenter(c));
        set(device, Control::LedRight(r));
        println!("LEDs -> left={l} center={c} right={r}");
    }
    if window.is_key_pressed(Key::H, KeyRepeat::No) {
        state.hdr = !state.hdr;
        set(device, Control::Hdr(state.hdr));
        println!("HDR -> {}", state.hdr);
    }
    if window.is_key_pressed(Key::D, KeyRepeat::No) {
        if have_rectifier {
            state.show_disparity = !state.show_disparity;
            println!(
                "view -> {}",
                if state.show_disparity {
                    "rectified | disparity"
                } else {
                    "left | right"
                }
            );
        } else {
            println!("disparity view unavailable (no calibration)");
        }
    }
    false
}

/// Fire-and-forget control write: a failed knob (e.g. on replay) never kills
/// the viewer.
fn set(device: &mut Device, control: Control) {
    if let Err(e) = device.set_control(control) {
        log::warn!("set_control {control:?} failed: {e}");
    }
}

/// Read just the video mode from an `.flr` recording header
/// (`magic "FLR1" | u32 header_len | header JSON`, integers little-endian).
fn replay_mode(path: &Path) -> Result<VideoMode, ViewerError> {
    let mut file = std::fs::File::open(path)?;
    let mut fixed = [0u8; 8];
    file.read_exact(&mut fixed)?;
    if &fixed[0..4] != b"FLR1" {
        return Err(ViewerError::Other(format!(
            "{} is not an .flr recording (bad magic)",
            path.display()
        )));
    }
    let header_len = u32::from_le_bytes([fixed[4], fixed[5], fixed[6], fixed[7]]) as usize;
    let mut header = vec![0u8; header_len];
    file.read_exact(&mut header)?;
    let json: serde_json::Value = serde_json::from_slice(&header)
        .map_err(|e| ViewerError::Other(format!("bad .flr header: {e}")))?;
    let field = |k: &str| -> Result<u32, ViewerError> {
        json["mode"][k]
            .as_u64()
            .and_then(|v| u32::try_from(v).ok())
            .ok_or_else(|| ViewerError::Other(format!("bad .flr header: missing mode.{k}")))
    };
    Ok(VideoMode {
        frame_index: field("frame_index")? as u8,
        width: field("width")?,
        height: field("height")?,
        frame_interval_100ns: field("frame_interval_100ns")?,
    })
}
