//! Integration tests: run the built `fleap` binary against the committed
//! fixtures.
//!
//! NOTE: these tests need the whole `freeleap-cli` crate (and therefore the
//! `freeleap` core and `freeleap-geom` crates) to build. They are not
//! `#[ignore]`d because compilation, not execution, is the gate — once the
//! workspace builds, they must pass.

use std::path::PathBuf;
use std::process::Command;

fn fixture() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../fixtures/sample-640x120.flr")
}

fn tmp_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir()
        .join("freeleap-cli-int-tests")
        .join(name);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

fn fleap(args: &[&str]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_fleap"))
        .args(args)
        .output()
        .expect("failed to spawn fleap")
}

#[test]
fn play_stats_decodes_the_fixture() {
    let fixture = fixture();
    let out = fleap(&["play", fixture.to_str().unwrap(), "--stats"]);
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(
        out.status.success(),
        "fleap play failed: {}\n{}",
        stdout,
        String::from_utf8_lossy(&out.stderr)
    );
    assert!(stdout.contains("640x120"), "missing mode line:\n{stdout}");
    assert!(
        stdout.contains("5 frame(s)"),
        "missing frame count:\n{stdout}"
    );
    assert!(
        stdout.contains("calibration embedded"),
        "fixture calibration not reported:\n{stdout}"
    );
    assert!(
        stdout.contains("decoded 5 frame(s), 0 undecodable"),
        "frames did not all decode:\n{stdout}"
    );
    // --stats prints one table row per frame.
    for i in 0..5 {
        assert!(
            stdout
                .lines()
                .any(|l| l.trim_start().starts_with(&format!("{i} "))),
            "missing per-frame row {i}:\n{stdout}"
        );
    }
}

#[test]
fn play_via_replay_flag() {
    let fixture = fixture();
    let out = fleap(&["--replay", fixture.to_str().unwrap(), "play"]);
    assert!(out.status.success());
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(stdout.contains("640x120"), "{stdout}");
}

#[test]
fn depth_writes_ply_and_pgm() {
    let fixture = fixture();
    let dir = tmp_dir("depth");
    let ply = dir.join("out.ply");
    let pgm = dir.join("out.pgm");
    let out = fleap(&[
        "depth",
        "--replay",
        fixture.to_str().unwrap(),
        "-o",
        ply.to_str().unwrap(),
        "--frame",
        "1",
        "--png",
        pgm.to_str().unwrap(),
    ]);
    assert!(
        out.status.success(),
        "fleap depth failed: {}\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );

    let ply_bytes = std::fs::read(&ply).expect("ply not written");
    assert!(ply_bytes.starts_with(b"ply"), "not a PLY file");

    let pgm_bytes = std::fs::read(&pgm).expect("pgm not written");
    assert!(pgm_bytes.starts_with(b"P5\n"), "not a binary PGM file");
    // The disparity map is rendered at the recording's per-camera size.
    let header = String::from_utf8_lossy(&pgm_bytes[..pgm_bytes.len().min(32)]);
    assert!(header.contains("640 120"), "unexpected PGM size: {header}");
}

#[test]
fn depth_rejects_out_of_range_frame() {
    let fixture = fixture();
    let dir = tmp_dir("depth-range");
    let ply = dir.join("out.ply");
    let out = fleap(&[
        "depth",
        "--replay",
        fixture.to_str().unwrap(),
        "-o",
        ply.to_str().unwrap(),
        "--frame",
        "99",
    ]);
    assert!(!out.status.success());
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(stderr.contains("out of range"), "{stderr}");
}
