# macOS setup

**Current reality: live capture on macOS requires root.** Run live-device
commands under `sudo`:

```sh
sudo fleap list
sudo fleap stream --stats --seconds 5
sudo fleap record -o clip.flr --seconds 5
```

Everything that doesn't touch the device — `fleap play`, `fleap depth`,
`freeleap-viewer --replay clip.flr`, all tests — works without root.

## Why root?

Since **macOS 12.3**, Apple moved UVC camera handling into a system daemon:
`UVCService` (part of the CoreMediaIO / CMIO camera stack) opens every UVC
device **exclusively** at the system level as soon as it's plugged in.
Because the LMC enumerates as a UVC camera, `UVCService` grabs it, and a
libusb-style userspace driver (like freeleap's nusb backend) can't obtain the
exclusive access it needs to claim the streaming interface — unless it runs
as root, which can preempt the service's claim.

Two common misconceptions, addressed:

- **The TCC camera permission does not help.** The "allow this app to access
  the camera" prompt governs the AVFoundation/CMIO *capture* APIs, not raw
  USB access. Granting fleap camera permission changes nothing; denying it
  breaks nothing. Raw USB simply isn't part of that permission system.
- **This is not architecture-specific.** Apple Silicon and Intel Macs behave
  the same way on macOS ≥ 12.3.

There is no supported way to make `UVCService` release a device short of
running as root, so `sudo` is the honest instruction for now.

## The plan: AVFoundation cooperative backend

The roadmap fix is to stop fighting the system and use it: an
**AVFoundation/CMIO cooperative backend** that opens the LMC as the camera
macOS believes it is, receives the "YUY2" frames the system delivers, and
reinterprets them as interleaved stereo grayscale (which is what they really
are — see `PROTOCOL.md` §2.1). That path would deliver frames **without
root** and with normal TCC camera permissions.

The catch, and why it's not done yet: vendor controls (exposure, gain, LEDs,
calibration readout) are multiplexed onto UVC controls that AVFoundation
does not expose, so the cooperative backend needs a separate story for
controls and calibration. The skeleton exists behind the off-by-default
`avf` cargo feature in the core crate (`backend::avf`) and currently returns
`Unsupported` with a pointer here.

## Quick test (no hardware, no root)

```sh
fleap play fixtures/tiny.flr --stats
fleap depth --replay fixtures/tiny.flr -o /tmp/cloud.ply
freeleap-viewer --replay fixtures/tiny.flr
```

## Troubleshooting

- **`fleap list` (without sudo) sees the device but open/streaming fails** —
  expected; enumeration doesn't need exclusive access, streaming does. Use
  `sudo`.
- **Still failing under sudo** — check the cable and that the device shows in
  `system_profiler SPUSBDataType`; then see [docs/firmware.md](firmware.md)
  for firmware requirements.
