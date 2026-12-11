//! `fleap` — command-line tool for the freeleap driver.
//!
//! Every subcommand also works without hardware via `--replay <file.flr>`,
//! which swaps the USB backend for the recording-replay backend.

mod flr;
mod live;
mod offline;

use std::path::PathBuf;
use std::process::ExitCode;

use clap::{Parser, Subcommand};

/// Top-level CLI error: a thin wrapper over the library error types plus a
/// usage variant for argument-level problems.
#[derive(thiserror::Error, Debug)]
pub enum CliError {
    /// Error from the freeleap core crate (USB, replay, streaming).
    #[error(transparent)]
    Core(#[from] freeleap::Error),
    /// Error from the geometry pipeline.
    #[error(transparent)]
    Geom(#[from] freeleap_geom::GeomError),
    /// Error from protocol parsing.
    #[error(transparent)]
    Proto(#[from] freeleap_proto::ProtoError),
    /// Filesystem error.
    #[error(transparent)]
    Io(#[from] std::io::Error),
    /// A malformed `.flr` recording container.
    #[error("bad .flr file: {0}")]
    Flr(String),
    /// Bad command-line usage not expressible in the clap grammar.
    #[error("{0}")]
    Usage(String),
}

#[derive(Parser)]
#[command(
    name = "fleap",
    version,
    about = "Command-line tool for the Leap Motion Controller (freeleap driver)"
)]
struct Cli {
    /// Replay a .flr recording instead of opening USB hardware.
    #[arg(long, global = true, value_name = "FILE")]
    replay: Option<PathBuf>,

    /// Force the raw USB backend instead of the platform default (e.g.
    /// AVFoundation on macOS).
    #[arg(long, global = true)]
    usb: bool,

    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Enumerate attached Leap devices (and replay pseudo-devices).
    List,
    /// Show descriptors, the fixed mode table, and firmware hints for the
    /// first device.
    Info,
    /// Read and print the factory stereo calibration.
    Calib {
        /// Print the calibration as JSON instead of a readable summary.
        #[arg(long)]
        json: bool,
        /// Also write the 156-byte calibration blob to this file.
        #[arg(long, value_name = "FILE")]
        raw: Option<PathBuf>,
    },
    /// Record the stream into a .flr file.
    Record {
        /// Output .flr path.
        #[arg(short, long, value_name = "FILE")]
        output: PathBuf,
        /// Video mode, e.g. 752x480, 640x120.
        #[arg(long, default_value = "752x480")]
        mode: String,
        /// Stop after this many seconds (default 5 when --frames is absent).
        #[arg(long, conflicts_with = "frames")]
        seconds: Option<f64>,
        /// Stop after this many frames.
        #[arg(long)]
        frames: Option<u64>,
        /// Set exposure (µs) before recording.
        #[arg(long, value_name = "US")]
        exposure: Option<u16>,
        /// Set analog gain (16..=63) before recording.
        #[arg(long, value_name = "G")]
        gain: Option<u8>,
        /// Switch all three IR LEDs on or off before recording.
        #[arg(long, value_name = "on|off")]
        leds: Option<String>,
    },
    /// Decode a recording and print frame statistics.
    Play {
        /// The .flr file to decode (also accepted via --replay).
        file: Option<PathBuf>,
        /// Print a per-frame stats table in addition to the summary.
        #[arg(long)]
        stats: bool,
    },
    /// Stream live and print running statistics.
    Stream {
        /// Print running statistics once per second.
        #[arg(long)]
        stats: bool,
        /// Stop after this many seconds (default 5).
        #[arg(long)]
        seconds: Option<f64>,
    },
    /// One-shot control write: exposure, gain, dgain, gamma, dark-interval,
    /// leds, hdr, rotate.
    Set {
        /// Control name.
        control: String,
        /// Value (number, or on/off for switches).
        value: String,
    },
    /// Run the stereo-depth pipeline on a recorded frame.
    Depth {
        /// Output point-cloud path (.ply).
        #[arg(short, long, value_name = "FILE")]
        output: PathBuf,
        /// Frame number within the recording (0-based).
        #[arg(long, default_value_t = 0)]
        frame: usize,
        /// Also write a disparity visualization (written as binary PGM).
        #[arg(long, value_name = "FILE")]
        png: Option<PathBuf>,
    },
}

fn main() -> ExitCode {
    env_logger::init();
    let cli = Cli::parse();
    match run(cli) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("fleap: {e}");
            ExitCode::FAILURE
        }
    }
}

fn run(cli: Cli) -> Result<(), CliError> {
    match cli.command {
        Command::List => live::list(&cli.replay, cli.usb),
        Command::Info => live::info(&cli.replay, cli.usb),
        Command::Calib { json, raw } => live::calib(&cli.replay, cli.usb, json, raw.as_deref()),
        Command::Record {
            output,
            mode,
            seconds,
            frames,
            exposure,
            gain,
            leds,
        } => live::record(
            &cli.replay,
            cli.usb,
            live::RecordOpts {
                output,
                mode,
                seconds,
                frames,
                exposure,
                gain,
                leds,
            },
        ),
        Command::Play { file, stats } => {
            let path = file.or(cli.replay).ok_or_else(|| {
                CliError::Usage("play needs a file: fleap play <file.flr>".into())
            })?;
            offline::play(&path, stats)
        }
        Command::Stream { stats, seconds } => live::stream(&cli.replay, cli.usb, stats, seconds),
        Command::Set { control, value } => live::set(&cli.replay, cli.usb, &control, &value),
        Command::Depth { output, frame, png } => {
            let path = cli.replay.ok_or_else(|| {
                CliError::Usage("depth needs a recording: fleap depth --replay <file.flr>".into())
            })?;
            offline::depth(&path, &output, frame, png.as_deref())
        }
    }
}

/// Build a [`freeleap::Context`]: the replay backend when `--replay` was
/// given, the default USB backend otherwise.
fn context(replay: &Option<PathBuf>, force_usb: bool) -> Result<freeleap::Context, CliError> {
    match replay {
        Some(path) => Ok(freeleap::Context::replay(path)?),
        None if force_usb => Ok(freeleap::Context::new()?),
        None => Ok(freeleap::Context::auto()?),
    }
}
