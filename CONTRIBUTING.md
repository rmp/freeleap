# Contributing to freeleap

Thanks for helping keep this hardware alive. Two things matter above all
here: the **clean-room policy** and the **hardware-free test policy**. Read
both before opening a PR.

## Clean-room policy (non-negotiable)

This repository is Apache-2.0. Two well-known bodies of Leap Motion code
exist that we **must not** derive from:

- **leapuvc** (`leapmotion/leapuvc`) — published under the proprietary
  Ultraleap/Leap Motion SDK Agreement.
- **OpenLeap** (`elinalijouvni/OpenLeap`) — GPL-3.0.

Neither license is compatible with Apache-2.0. Therefore:

1. **Never copy code, comments, or identifier names** from leapuvc, OpenLeap,
   the official SDKs, or any decompiled/disassembled vendor binary.
2. **Facts are fine.** Protocol facts — control selectors, byte layouts,
   descriptor values, timing requirements — are not copyrightable. You may
   read those sources to *learn facts*, but the facts must flow through
   [`PROTOCOL.md`](PROTOCOL.md): document the fact there (with its source),
   then implement from `PROTOCOL.md`, not from the original code.
3. `PROTOCOL.md` is the single ground truth. If the code and `PROTOCOL.md`
   disagree, the code is wrong (or the doc needs a sourced correction —
   send that as its own PR).
4. Do not vendor, commit, or link the proprietary firmware-unlock tools or
   any vendor binary (see [docs/firmware.md](docs/firmware.md)).
5. By submitting a PR you assert your contribution is your original work (or
   compatibly licensed) and follows the rules above.

If you have written or studied leapuvc/OpenLeap code in depth, the safest way
to contribute in that area is to contribute *facts and traces* to
`PROTOCOL.md` and let the implementation be written from the spec.

## Test policy

- **CI has no hardware.** Every feature must be testable on a bare runner on
  Linux, macOS, and Windows. Protocol logic lives in `freeleap-proto`
  (no I/O), transports hide behind the `Backend` trait, and the `replay`
  backend plus `freeleap_proto::testgen` provide synthetic devices, frames,
  UVC byte streams, and calibration blobs.
- Keep committed fixtures tiny (see `fixtures/tiny.flr`, ~5 frames at
  640×120). Generate anything bigger at test time.
- New protocol behavior needs unit tests in the crate that owns it; new CLI
  behavior should work against `--replay` and be exercised by an integration
  test where practical.
- Quality gates (all enforced in CI):
  `cargo fmt --all --check`, `cargo clippy --all-targets -- -D warnings`
  (default members), `cargo build`, `cargo test`.
- No `unwrap()`/`expect()` outside tests and `main` argument handling; errors
  use `thiserror`. `unsafe` only where FFI demands it, each block commented.
  Public items are documented.

## Capturing USB traces for protocol work

Protocol claims in `PROTOCOL.md` should be backed by observable evidence.
The easiest evidence is a USB capture of real hardware:

- **Linux**: `sudo modprobe usbmon`, then capture the device's bus with
  Wireshark (interface `usbmonN`) or `tcpdump -i usbmonN`. Use
  `lsusb -d f182:0003` to find the bus/device number, and filter on the
  device address. Control transfers show the probe/commit and control writes;
  bulk URBs on endpoint 0x83 show payload headers.
- **Windows**: install [USBPcap](https://desowin.org/usbpcap/) and capture
  with Wireshark. This is the most useful platform for observing the
  *official* software or the historical unlock tools talking to the device.
- **macOS**: Wireshark can capture via the `XHC20` interface after
  `sudo ifconfig XHC20 up` (availability varies by macOS version); running
  `sudo fleap` under capture is often simpler.

When adding a fact to `PROTOCOL.md`, state where it came from (descriptor
dump, capture, vendor documentation) so it can be re-verified later.

## Practical notes

- Rust edition 2021, MSRV 1.85 (stable minus ~1 year).
- Add dependencies with `cargo add`; keep the tree lean — no async runtime,
  no OpenCV, no image crates in core/geom.
- Run `cargo fmt` before committing.
