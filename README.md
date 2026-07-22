# freeleap

Highly experimental, open-source, cross-platform (Linux / Windows /
macOS) userspace driver and application framework for the original
**Leap Motion Controller**.

Written in Rust, licensed Apache-2.0, implemented **clean-room** from
protocol facts only (see [`PROTOCOL.md`](PROTOCOL.md) and the
[clean-room policy](CONTRIBUTING.md)).

## Why this exists

The Leap Motion Controller is a small USB stereo NIR camera that shipped by
the hundreds of thousands and still works beautifully — but its vendor is
gone. Leap Motion became Ultraleap; through 2024–2025 the company was
dismantled, with its hand-tracking operations going to ROLI and its patent
portfolio to SIM IP. The official **Gemini (V5)** release was the last SDK
that supported the original controller. As of mid-2026 the vendor downloads
are still online, but they are proprietary, unmaintained, and could vanish at
any moment.

freeleap is the insurance policy: a from-scratch, permissively licensed driver
so the hardware keeps working on modern systems — no vendor service, no
proprietary SDK, no time bomb.

## Status

| Platform | Live streaming | How | Notes |
|---|---|---|---|
| **Linux** | ✅ works | udev rule + `nusb` (kernel driver detach) | install [`platform/linux/70-freeleap.rules`](platform/linux/70-freeleap.rules) — see [docs/platform-linux.md](docs/platform-linux.md) |
| **Windows** | ✅ works | WinUSB bound via Zadig | device stops being a normal camera while bound — see [docs/platform-windows.md](docs/platform-windows.md) |
| **macOS** | ⚠️ root only | `sudo fleap …` | macOS ≥ 12.3 holds UVC devices system-exclusively; AVFoundation cooperative backend is on the roadmap — see [docs/platform-macos.md](docs/platform-macos.md) |

Everything below the transport works identically everywhere, and everything is
usable **without hardware** through `.flr` replay files.

| Component | Status |
|---|---|
| Protocol (`freeleap-proto`): modes, UVC probe/commit, frame assembly, controls, calibration parse | ✅ |
| Core (`freeleap`): USB + replay backends, streaming, recording, live controls | ✅ |
| Geometry (`freeleap-geom`): undistort/rectify, stereo block matching, point clouds | ✅ |
| CLI (`fleap`): list / info / calib / record / play / stream / set / depth | ✅ |
| Viewer (`freeleap-viewer`): live stereo view, interactive controls | ✅ |
| C ABI (`freeleap-ffi`) and Python bindings (`freeleap-py`) | ✅ |
| Hand tracking | 🚧 roadmap (V2/V3 below) |

**Firmware note:** streaming requires firmware ≥ 1.7.1 (LeapUVC-unlocked) or
the stock "CyPeripheral" 1.7.0. Older firmware needs an undocumented
handshake and is not supported — see [docs/firmware.md](docs/firmware.md).

## Quickstart

Build everything (Rust stable ≥ 1.85):

```sh
cargo build --release
```

### One-time platform setup

- **Linux** — install the udev rule, then replug the device:

  ```sh
  sudo cp platform/linux/70-freeleap.rules /etc/udev/rules.d/
  sudo udevadm control --reload-rules && sudo udevadm trigger
  ```

- **Windows** — bind the WinUSB driver to the controller with
  [Zadig](https://zadig.akeo.ie/); full walkthrough (and how to revert) in
  [docs/platform-windows.md](docs/platform-windows.md).

- **macOS** — no setup, but raw USB access currently requires root: prefix
  live-device commands with `sudo` ([why](docs/platform-macos.md)).

### Use it

```sh
# 1. Find the device
fleap list

# 2. Watch live stream statistics (frames/s, drops, embedded exposure/gain)
fleap stream --stats --seconds 10

# 3. Record a clip to the freeleap container format (.flr)
fleap record -o clip.flr --seconds 5 --mode 752x480

# 4. Compute a depth map / point cloud from a recording (no hardware needed)
fleap depth --replay clip.flr -o cloud.ply --png disparity.png

# 5. Run the GUI viewer (live, or hardware-free via --replay)
freeleap-viewer --replay clip.flr
```

More: `fleap info` (descriptors and mode table), `fleap calib --json`
(factory stereo calibration), `fleap play clip.flr --stats`,
`fleap set exposure 2000` (also `gain`, `dgain`, `gamma`, `dark-interval`,
`leds`, `hdr`, `rotate`). Every subcommand accepts `--replay <file>` so the
whole stack runs without a device. Viewer keys: `e`/`E` exposure, `g`/`G`
gain, `l` cycle LEDs, `h` HDR, `d` disparity view, `q` quit.

Python:

```python
import freeleap
ctx = freeleap.replay("clip.flr")   # or freeleap.Context() for live USB
```

## Roadmap

| Version | Scope | Status |
|---|---|---|
| **V0** | Raw streaming: enumerate, negotiate, bulk capture, deinterleave, controls, calibration readout, record/replay | ✅ done |
| **V1** | Geometry: undistort/rectify from factory calibration, stereo block matching, disparity → point cloud | ✅ done |
| **V2** | Classical hand tracking: fingertip detection from depth/IR (no ML) | planned |
| **V3** | ML skeleton tracking: Monado *Mercury*-style hand-skeleton integration | planned |

Platform roadmap: macOS AVFoundation cooperative backend (frames without
root), Windows `usbvideo.sys`/MediaFoundation cooperative backend (frames
without rebinding the driver).

## Architecture

Six crates, one rule: everything that parses bytes is pure and I/O-free, so
all tests run in CI on all three platforms with zero hardware. See
[docs/architecture.md](docs/architecture.md).

## Related projects

| Project | What it is | License |
|---|---|---|
| [leapmotion/leapuvc](https://github.com/leapmotion/leapuvc) | Official LeapUVC examples and the (historical) firmware-unlock tools | Ultraleap SDK Agreement (proprietary) |
| [OpenLeap](https://github.com/elinalijouvni/OpenLeap) | Pioneering community reverse engineering: bulk streaming, frame delimiting | GPL-3.0 |
| tinyrigel | Minimal reader for the interleaved stereo format on Rigel/SIR170-class devices | see repository |
| [wtfuzz/leapuvc](https://github.com/wtfuzz/leapuvc) | Pre-official observations of the UVC init sequence | none declared |

None of their code appears here: leapuvc is under a proprietary agreement and
OpenLeap is GPL-3, both incompatible with this repo's Apache-2.0 license.
They were consulted for *facts only*, which are recorded with sources in
[`PROTOCOL.md`](PROTOCOL.md).

## License

Apache-2.0 — see [LICENSE](LICENSE) and [NOTICE](NOTICE). Contributions must
follow the clean-room policy in [CONTRIBUTING.md](CONTRIBUTING.md).

## Acknowledgments

- The OpenLeap contributors, who first mapped the bulk streaming path.
- The Leap Motion engineers who shipped LeapUVC and documented the control
  multiplexing and calibration layout before the company wound down.
- The linuxhw/LsUSB corpus for descriptor dumps, and onsemi's MT9V024
  datasheet for sensor facts.
- The `nusb` authors for a clean cross-platform USB stack.
