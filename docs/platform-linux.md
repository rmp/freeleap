# Linux setup

Linux is the best-supported platform: streaming works out of the box once a
udev rule grants your user access to the device.

## How it works

The LMC enumerates as a UVC camera, so the kernel's `uvcvideo` driver claims
it immediately (it shows up as a `/dev/video*` node that renders green/magenta
garbage in normal camera apps, because the "YUY2" stream is really interleaved
stereo grayscale). freeleap's nusb backend handles this transparently: it
uses `detach_and_claim_interface`, which detaches `uvcvideo` from the
interface, claims it, and lets the kernel driver re-attach when freeleap
closes the device. **No driver blacklisting is needed.**

What *is* needed is permission to open the USB device node — that's the udev
rule.

## Install the udev rule

```sh
sudo cp platform/linux/70-freeleap.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Then unplug and replug the controller. Verify:

```sh
fleap list
```

### Why `70-` and why `uaccess`

The rule uses `TAG+="uaccess"`, the modern systemd mechanism that grants
access to the user with the **active local seat** via an ACL — no group
membership required (the old `plugdev` group approach is deprecated). The
`uaccess` tag is processed by systemd's `73-seat-late.rules`, so our file
must sort **before** it; hence the `70-` prefix. Renaming the file to sort
later than 73 silently breaks it.

`uaccess` requires a logind session (any normal desktop login). On a
**headless** machine with no seat, `uaccess` grants nothing — add a
`MODE`/`GROUP` line for your setup instead, e.g.
`SUBSYSTEM=="usb", ATTRS{idVendor}=="f182", ATTRS{idProduct}=="0003", MODE="0660", GROUP="yourgroup"`.

### What the rule covers

| IDs | Device |
|---|---|
| `f182:0003` | Leap Motion Controller (original) — full support |
| `04b4:00f3`, `04b4:4720` | Cypress FX3 bootloader — the LMC in a recoverable bricked state ([docs/firmware.md](firmware.md)) |
| `2936:1102/1201/1202/1203/1204/1206` | Ultraleap Dragonfly / Nightcrawler / Rigel / SIR170 / 3Di / LMC2 — enumerate-only |

## Quick test

```sh
fleap list
fleap stream --stats --seconds 5
fleap record -o clip.flr --seconds 5
freeleap-viewer            # or: freeleap-viewer --replay clip.flr
```

## Troubleshooting

- **`fleap list` shows nothing** — check the cable/port (`lsusb -d f182:0003`
  should list the device; it's USB 2.0 high-speed, bus-powered 500 mA — avoid
  unpowered hubs).
- **Permission denied / device found but open fails** — the udev rule isn't
  installed or didn't apply. Re-run the install commands, replug, and confirm
  you're logged in at the machine's seat (see headless note above).
- **Probe/commit succeeds, no frames** — likely old firmware; see
  [docs/firmware.md](firmware.md).
- **Frame drops under load** — the stream is ~288 Mbit/s continuous bulk
  traffic. Avoid sharing the USB controller with other high-bandwidth
  devices; `fleap stream --stats` reports drops and payload errors.
