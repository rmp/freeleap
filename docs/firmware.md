# Firmware

## The requirement

freeleap can stream from a Leap Motion Controller running:

- **firmware ≥ 1.7.1** — the "LeapUVC-unlocked" firmware, or
- the stock tracking firmware **"CyPeripheral" v1.7.0**.

**Older firmware is not supported.** Before 1.7.0-era firmware, the device
required an undocumented authentication handshake before it would stream
(this is the era the OpenLeap project reverse engineered). That handshake is
not documented in `PROTOCOL.md` and freeleap does not implement it. If your
device negotiates probe/commit but never produces bulk payloads, old firmware
is the most likely cause.

## History: LeapUVC and the unlock

In December 2018 Leap Motion released **LeapUVC**: a firmware update plus
documentation that turned the controller into a (mostly) standard UVC 1.0
camera, exposing exposure, gain, LED control, and factory calibration through
standard UVC controls (the scheme described in `PROTOCOL.md` §4–§5).

The firmware updater and unlock tools were **proprietary Windows binaries**
published under the Leap Motion/Ultraleap SDK Agreement. They historically
lived in the `leapmotion/leapuvc` GitHub repository. **They cannot be
redistributed in this repository** — the license forbids it — so freeleap
does not and will not ship them. If you need to unlock a device, obtain the
tools from the original vendor sources while they still exist. Archiving
them privately for your own hardware is your call; distributing them here is
not an option.

The stock tracking firmware 1.7.0 (installed by the later official software,
e.g. the Orion/V4 and Gemini/V5 era installers) also streams fine with
freeleap; the LeapUVC unlock mainly matters for pre-1.7.0 devices.

## Checking what firmware you have

1. **USB descriptors.** Check `bcdDevice` and the product string:

   ```sh
   # Linux
   lsusb -v -d f182:0003 | grep -E "bcdDevice|iProduct"
   ```

   On macOS use `system_profiler SPUSBDataType`; on Windows check the device
   in USB Device Tree Viewer or Zadig. LeapUVC-unlocked firmware reports
   `iProduct` "Leap Dev Kit". `bcdDevice` reflects the firmware revision.

2. **Behavior.** `fleap info` prints the descriptors and mode table freeleap
   sees. Then try `fleap stream --stats --seconds 5`: if probe/commit
   succeeds but no frames ever arrive, suspect pre-1.7.0 firmware (or, on
   your platform, a driver-claiming problem — see the platform guides).

## Bricked device? (Cypress FX3 bootloader)

The LMC's USB bridge is a Cypress EZ-USB **FX3**. If a firmware update is
interrupted or the firmware image is invalid, the device falls back to the
FX3 bootloader and re-enumerates as:

- `04b4:00f3` or `04b4:4720` — Cypress bootloader / DFU state.

This is a **recoverable** state, not a dead device: the FX3 bootloader
accepts a firmware image over USB using Cypress's standard tools (the FX3
SDK's `cyusb`/control-center utilities, or `fxload`-style open-source
loaders). You still need a valid firmware image from vendor sources — which,
again, we cannot ship. freeleap's udev rules cover these IDs so the
bootloader device is at least accessible without root on Linux, and
`fleap list` will show it as an unsupported model rather than nothing at all.

## Why this document exists

Ultraleap wound down through 2024–2025 (hand-tracking operations to ROLI,
patents to SIM IP). Gemini V5 was the last SDK supporting the original
controller, and the official downloads — including anything firmware-related
— have no guaranteed future. Record what you know, keep your devices on
supported firmware while the tools are still downloadable, and contribute
any verified firmware facts to `PROTOCOL.md` (with sources, per
[CONTRIBUTING.md](../CONTRIBUTING.md)).
