# Windows setup

On Windows, freeleap's direct-USB backend talks to the device through
**WinUSB**. Out of the box, Windows binds its UVC camera driver
(`usbvideo.sys`) to the LMC, which blocks raw access — so a one-time driver
rebind with **Zadig** is required.

## Trade-off, up front

While WinUSB is bound, **the LMC stops being a camera for every other
application** — the official Leap software, OBS, browsers, anything using
Media Foundation/DirectShow will no longer see it. freeleap gets the device;
everyone else loses it. The rebind is easy to revert (below). A cooperative
backend that shares the standard camera driver is on the roadmap.

## Bind WinUSB with Zadig

1. Download [Zadig](https://zadig.akeo.ie/) (no install needed) and run it.
2. Menu **Options → List All Devices**.
3. Select the Leap Motion Controller in the dropdown — verify the USB IDs
   read **F182 0003**. (Do not touch any other device: rebinding the wrong
   entry can knock out your keyboard/webcam until you revert it.)
4. Set the target driver (the box to the right of the arrows) to **WinUSB**.
5. Click **Replace Driver** and confirm. This binds WinUSB to the **whole
   device**, which is what freeleap needs.

Then check:

```powershell
fleap list
fleap stream --stats --seconds 5
```

## Reverting (make it a camera again)

1. Open **Device Manager**.
2. Find the device under "Universal Serial Bus devices" (its WinUSB
   identity).
3. Right-click → **Uninstall device**, and check **"Delete the driver
   software for this device"** / "Attempt to remove the driver" if offered.
4. Unplug and replug the controller (or Action → Scan for hardware changes).
   Windows re-detects it as a UVC camera and rebinds `usbvideo.sys`.

## The plan: cooperative Media Foundation backend

The roadmap alternative to Zadig is a backend that leaves `usbvideo.sys`
bound and captures through **Media Foundation**, reinterpreting the "YUY2"
frames as the interleaved stereo grayscale they really are (`PROTOCOL.md`
§2.1). Same open question as the macOS AVFoundation backend: the vendor
controls and calibration readout are multiplexed onto UVC controls the
high-level capture APIs don't fully expose. Until that lands, WinUSB is the
supported path.

## Troubleshooting

- **`fleap list` shows nothing** — Zadig step not done, or done against a
  different port/device instance. Re-run Zadig with the device plugged into
  the port you'll actually use.
- **Open fails with a USB error right after rebinding** — replug the device
  so the new driver binding takes effect cleanly.
- **Probe/commit succeeds, no frames** — see
  [docs/firmware.md](firmware.md) (firmware ≥ 1.7.1 or stock 1.7.0
  required).
- **Device shows as `04b4:00f3` / `04b4:4720`** — Cypress bootloader
  (recoverable bricked state); see [docs/firmware.md](firmware.md).
