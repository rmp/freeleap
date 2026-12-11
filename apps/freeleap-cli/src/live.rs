//! Subcommands driven through the freeleap core [`freeleap::Context`]:
//! `list`, `info`, `calib`, `record`, `stream`, `set`. All of them work
//! against either the USB backend or (with `--replay`) the replay backend.

use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use freeleap::{Device, Error, Recorder, SyncFrameGrabber};
use freeleap_proto::controls::Control;
use freeleap_proto::frame::StereoFrame;
use freeleap_proto::modes::{mode_by_resolution, VideoMode, DEFAULT_MODE, MODES};
use freeleap_proto::stream::RawFrame;

use crate::{context, flr, CliError};

/// `fleap list` — enumerate devices, flagging models we can only identify.
pub fn list(replay: &Option<PathBuf>, usb: bool) -> Result<(), CliError> {
    let ctx = context(replay, usb)?;
    let devices = ctx.devices()?;
    if devices.is_empty() {
        println!("no Leap devices found");
        println!("(is the device plugged in? on macOS raw USB access needs sudo)");
        return Ok(());
    }
    for (i, d) in devices.iter().enumerate() {
        let note = if d.model.is_supported() {
            ""
        } else {
            "  [enumerate-only: model not supported for streaming]"
        };
        println!(
            "{i}: {} {:04x}:{:04x} serial={} bus={} id={}{note}",
            d.model.name(),
            d.vid,
            d.pid,
            d.serial.as_deref().unwrap_or("-"),
            d.bus_info,
            d.backend_id,
        );
    }
    Ok(())
}

/// `fleap info` — descriptors, fixed mode table and firmware hints for the
/// first device.
pub fn info(replay: &Option<PathBuf>, usb: bool) -> Result<(), CliError> {
    let ctx = context(replay, usb)?;
    let devices = ctx.devices()?;
    let d = devices
        .first()
        .ok_or_else(|| CliError::Usage("no device found".into()))?;
    println!(
        "device   : {} ({:04x}:{:04x})",
        d.model.name(),
        d.vid,
        d.pid
    );
    println!("serial   : {}", d.serial.as_deref().unwrap_or("-"));
    println!("bus      : {}", d.bus_info);
    println!("backend  : {}", d.backend_id);
    println!(
        "supported: {}",
        if d.model.is_supported() {
            "yes"
        } else {
            "no (enumerate-only)"
        }
    );
    println!();
    println!("video modes (UVC format 1, interleaved stereo, 2 bytes/pixel):");
    println!("  index  resolution   fps    frame bytes");
    for m in &MODES {
        println!(
            "  {:>5}  {:>4}x{:<4}  {:>6.1}  {:>10}",
            m.frame_index,
            m.width,
            m.height,
            m.fps(),
            m.interleaved_frame_len()
        );
    }
    println!();
    println!("firmware hints:");
    println!("  - raw streaming requires firmware >= 1.7.1 (LeapUVC-unlocked)");
    println!("  - older stock firmware needs an undocumented auth handshake (unsupported)");
    println!("  - see docs/firmware.md for how to check and recover firmware");
    Ok(())
}

/// `fleap calib [--json] [--raw out.bin]` — read, parse and print the
/// factory calibration.
pub fn calib(replay: &Option<PathBuf>, usb: bool, json: bool, raw: Option<&Path>) -> Result<(), CliError> {
    let ctx = context(replay, usb)?;
    let mut device = ctx.open_first()?;
    let c = device.read_calibration()?;

    if let Some(path) = raw {
        // The core API returns the parsed struct; re-serialize it into the
        // 156-byte on-device layout. Byte-exact except the two ignored
        // signature bytes, which are canonicalized to 0xAA 0x55.
        let blob = freeleap_proto::testgen::calibration_blob(&c);
        std::fs::write(path, blob)?;
        println!("raw calibration blob (156 bytes) -> {}", path.display());
    }

    if json {
        println!("{}", c.to_json());
        return Ok(());
    }
    println!(
        "version {} score {} timestamp {} baseline {:.3} mm q2init {}",
        c.version, c.score, c.timestamp, c.baseline_mm, c.q2_init
    );
    for (name, cam) in [("left", &c.left), ("right", &c.right)] {
        println!("{name} camera:");
        println!("  focal      : {:.4} px (ref 640x480)", cam.focal);
        println!(
            "  offset     : ({:.4}, {:.4}) from (320, 240)",
            cam.offset.0, cam.offset.1
        );
        println!(
            "  tangential : p1={:.6} p2={:.6}",
            cam.tangential.0, cam.tangential.1
        );
        println!(
            "  radial k1-6: {:?} (undistort direction)",
            cam.radial_undistort
        );
        println!("  cayley     : {:?}", cam.cayley);
    }
    println!("checksum: {:#010x} (stored, not verified)", c.checksum);
    Ok(())
}

/// Options for [`record`].
pub struct RecordOpts {
    /// Output `.flr` path.
    pub output: PathBuf,
    /// Requested mode as `WxH`.
    pub mode: String,
    /// Stop after this many seconds.
    pub seconds: Option<f64>,
    /// Stop after this many frames.
    pub frames: Option<u64>,
    /// Exposure (µs) to set before recording.
    pub exposure: Option<u16>,
    /// Analog gain to set before recording.
    pub gain: Option<u8>,
    /// `on`/`off` for all three LEDs before recording.
    pub leds: Option<String>,
}

/// `fleap record` — stream and write frames into a `.flr` recording.
pub fn record(replay: &Option<PathBuf>, usb: bool, opts: RecordOpts) -> Result<(), CliError> {
    let mode = pick_mode(replay, &opts.mode)?;
    let ctx = context(replay, usb)?;
    let mut device = ctx.open_first()?;

    if let Some(us) = opts.exposure {
        device.set_control(Control::ExposureUs(us))?;
    }
    if let Some(g) = opts.gain {
        device.set_control(Control::AnalogGain(g))?;
    }
    if let Some(leds) = &opts.leds {
        let on = parse_bool("leds", leds)?;
        set_all_leds(&mut device, on)?;
    }

    // Embed the calibration when the device yields one, so the recording is
    // usable by `fleap depth`. A device/recording without calibration is
    // still recordable.
    let calib_blob = match device.read_calibration() {
        Ok(c) => Some(freeleap_proto::testgen::calibration_blob(&c)),
        Err(e) => {
            log::warn!("recording without calibration: {e}");
            None
        }
    };

    let mut recorder = Recorder::create(&opts.output, &mode, calib_blob.as_ref().map(|b| &b[..]))?;

    let (listener, grabber) = SyncFrameGrabber::pair(8);
    let handle = device.start(mode, listener)?;

    let deadline = deadline_for(opts.seconds, opts.frames);
    let mut written = 0u64;
    let mut fid = false;
    let result: Result<(), CliError> = loop {
        if let Some(limit) = opts.frames {
            if written >= limit {
                break Ok(());
            }
        }
        if let Some(t) = deadline {
            if Instant::now() >= t {
                break Ok(());
            }
        }
        match grabber.next_frame(Duration::from_millis(500)) {
            Ok(frame) => {
                let raw = interleave(&frame, fid);
                fid = !fid;
                if let Err(e) = recorder.write_frame(&raw) {
                    break Err(e.into());
                }
                written += 1;
            }
            Err(Error::Timeout) => continue,
            Err(e) => break Err(e.into()),
        }
    };
    let stats = handle.stats();
    handle.stop();
    result?;
    recorder.finish()?;
    println!(
        "wrote {written} frame(s) ({}x{} @ {:.1} fps) -> {} \
         [stream: {} ok, {} dropped, {} payload errors]",
        mode.width,
        mode.height,
        mode.fps(),
        opts.output.display(),
        stats.frames_ok,
        stats.frames_dropped,
        stats.payload_errors
    );
    Ok(())
}

/// `fleap stream --stats [--seconds N]` — stream and print running stats.
pub fn stream(replay: &Option<PathBuf>, usb: bool, stats: bool, seconds: Option<f64>) -> Result<(), CliError> {
    let mode = pick_mode(replay, "")?;
    let ctx = context(replay, usb)?;
    let mut device = ctx.open_first()?;

    // Initialize the sensor before streaming: the Leap's firmware may not
    // push frames until exposure/LEDs are configured.
    if replay.is_none() {
        log::info!("initializing sensor: LEDs on, exposure=1000µs, gain=32");
        let _ = device.set_control(Control::LedLeft(true));
        let _ = device.set_control(Control::LedCenter(true));
        let _ = device.set_control(Control::LedRight(true));
        let _ = device.set_control(Control::ExposureUs(1000));
        let _ = device.set_control(Control::AnalogGain(32));
    }

    let (listener, grabber) = SyncFrameGrabber::pair(8);
    let handle = device.start(mode, listener)?;

    let run_for = seconds.unwrap_or(5.0).max(0.0);
    let start = Instant::now();
    let mut total = 0u64;
    let mut window_frames = 0u64;
    let mut window_start = start;
    let mut last_meta: Option<freeleap_proto::frame::EmbeddedLine> = None;
    let result: Result<(), CliError> = loop {
        if start.elapsed().as_secs_f64() >= run_for {
            break Ok(());
        }
        match grabber.next_frame(Duration::from_millis(500)) {
            Ok(frame) => {
                total += 1;
                window_frames += 1;
                last_meta = Some(frame.meta);
            }
            Err(Error::Timeout) => {} // benign: retry until the deadline
            Err(e) => break Err(e.into()),
        }
        if stats && window_start.elapsed() >= Duration::from_secs(1) {
            let s = handle.stats();
            let fps = window_frames as f64 / window_start.elapsed().as_secs_f64();
            let meta = last_meta
                .map(|m| {
                    format!(
                        "dark={} exposure={} gain={}",
                        m.dark_frame_label, m.exposure, m.gain
                    )
                })
                .unwrap_or_else(|| "no frame yet".into());
            println!(
                "{:.1} fps | ok {} dropped {} payload_errors {} | {}",
                fps, s.frames_ok, s.frames_dropped, s.payload_errors, meta
            );
            window_frames = 0;
            window_start = Instant::now();
        }
    };
    let s = handle.stats();
    handle.stop();
    result?;
    let elapsed = start.elapsed().as_secs_f64().max(1e-9);
    println!(
        "{total} frame(s) in {elapsed:.2} s ({:.1} fps) | ok {} dropped {} payload_errors {}",
        total as f64 / elapsed,
        s.frames_ok,
        s.frames_dropped,
        s.payload_errors
    );
    Ok(())
}

/// `fleap set <control> <value>` — one-shot control write.
pub fn set(replay: &Option<PathBuf>, usb: bool, control: &str, value: &str) -> Result<(), CliError> {
    let ctx = context(replay, usb)?;
    let mut device = ctx.open_first()?;
    match control {
        "exposure" => device.set_control(Control::ExposureUs(parse_num(control, value)?))?,
        "gain" => device.set_control(Control::AnalogGain(parse_num(control, value)?))?,
        "dgain" => device.set_control(Control::DigitalGain(parse_num(control, value)?))?,
        "gamma" => device.set_control(Control::GammaEnabled(parse_bool(control, value)?))?,
        "dark-interval" => {
            device.set_control(Control::DarkFrameInterval(parse_num(control, value)?))?
        }
        "leds" => set_all_leds(&mut device, parse_bool(control, value)?)?,
        "hdr" => device.set_control(Control::Hdr(parse_bool(control, value)?))?,
        "rotate" => device.set_control(Control::Rotate180(parse_bool(control, value)?))?,
        other => {
            return Err(CliError::Usage(format!(
                "unknown control '{other}' (expected exposure, gain, dgain, gamma, \
                 dark-interval, leds, hdr, rotate)"
            )))
        }
    }
    println!("set {control} = {value}");
    Ok(())
}

/// Resolve the mode to stream: for replay sources the recording's own mode
/// (a replay only contains what it contains); otherwise the requested
/// `WxH` string, defaulting to 752x480.
fn pick_mode(replay: &Option<PathBuf>, requested: &str) -> Result<VideoMode, CliError> {
    if let Some(path) = replay {
        let mode = flr::read(path)?.mode;
        if !requested.is_empty() && requested != "752x480" {
            log::warn!(
                "--mode {requested} ignored for replay; using the recording's {}x{}",
                mode.width,
                mode.height
            );
        }
        return Ok(mode);
    }
    if requested.is_empty() {
        return Ok(DEFAULT_MODE);
    }
    parse_mode(requested)
}

fn parse_mode(s: &str) -> Result<VideoMode, CliError> {
    let (w, h) = s
        .split_once(['x', 'X'])
        .and_then(|(w, h)| Some((w.parse::<u32>().ok()?, h.parse::<u32>().ok()?)))
        .ok_or_else(|| CliError::Usage(format!("bad --mode '{s}' (expected WxH)")))?;
    mode_by_resolution(w, h).ok_or_else(|| {
        let all = MODES
            .iter()
            .map(|m| format!("{}x{}", m.width, m.height))
            .collect::<Vec<_>>()
            .join(", ");
        CliError::Usage(format!("the LMC has no {w}x{h} mode (available: {all})"))
    })
}

fn parse_bool(name: &str, s: &str) -> Result<bool, CliError> {
    match s {
        "on" | "1" | "true" => Ok(true),
        "off" | "0" | "false" => Ok(false),
        _ => Err(CliError::Usage(format!(
            "bad value '{s}' for {name} (expected on|off)"
        ))),
    }
}

fn parse_num<T: std::str::FromStr>(name: &str, s: &str) -> Result<T, CliError> {
    s.parse()
        .map_err(|_| CliError::Usage(format!("bad numeric value '{s}' for {name}")))
}

fn set_all_leds(device: &mut Device, on: bool) -> Result<(), CliError> {
    device.set_control(Control::LedLeft(on))?;
    device.set_control(Control::LedCenter(on))?;
    device.set_control(Control::LedRight(on))?;
    Ok(())
}

/// Re-interleave a deinterleaved stereo frame back into the raw wire layout
/// (even bytes left, odd bytes right) so it can be written by the
/// [`Recorder`]. The embedded metadata line lives inside the image bytes, so
/// it survives the round trip.
fn interleave(frame: &StereoFrame, fid: bool) -> RawFrame {
    let n = frame.width as usize * frame.height as usize;
    let mut data = vec![0u8; 2 * n];
    for i in 0..n.min(frame.left.len()).min(frame.right.len()) {
        data[2 * i] = frame.left[i];
        data[2 * i + 1] = frame.right[i];
    }
    RawFrame {
        data,
        pts: frame.pts,
        fid,
    }
}

fn deadline_for(seconds: Option<f64>, frames: Option<u64>) -> Option<Instant> {
    match (seconds, frames) {
        (Some(s), _) => Some(Instant::now() + Duration::from_secs_f64(s.max(0.0))),
        (None, Some(_)) => None, // frame-count limited only
        (None, None) => Some(Instant::now() + Duration::from_secs(5)),
    }
}
