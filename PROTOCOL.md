# Leap Motion Controller — USB Protocol Specification (clean-room)

This document is a clean-room specification of the USB protocol of the original
Leap Motion Controller ("LMC", also sold as the HP Bundled Leap Motion
Peripheral). It was assembled from publicly observable facts: USB descriptor
dumps of real hardware, the vendor's published *LeapUVC* documentation
(protocol facts only — no code is derived from vendor sources), and
community reverse-engineering notes (OpenLeap, wtfuzz/leapuvc). Facts are not
copyrightable; no vendor code appears in this repository.

**Scope**: original peripheral (VID `0xf182`, PID `0x0003`) running firmware
≥ 1.7.1 (LeapUVC-unlocked) or the stock tracking firmware "CyPeripheral"
v1.7.0. Older firmware requires an undocumented authentication handshake
before streaming and is out of scope (see `docs/firmware.md`).

## 1. Identity and enumeration

| Device | VID:PID | Notes |
|---|---|---|
| Leap Motion Controller (original) | `f182:0003` | iProduct "Leap Dev Kit" on unlocked fw. USB 2.0 High Speed, bus powered 500 mA |
| Cypress FX3 bootloader (bricked/DFU state) | `04b4:00f3`, `04b4:4720` | The LMC's Cypress EZ-USB FX3 bridge in bootloader mode |
| Ultraleap Dragonfly | `2936:1102` | later devices, different protocol — enumerate-only support |
| Ultraleap Nightcrawler | `2936:1201` | ″ |
| Ultraleap Rigel | `2936:1202` | ″ |
| Ultraleap SIR170 | `2936:1203` | ″ (same interleaved-stereo pixel format per tinyrigel) |
| Ultraleap 3Di | `2936:1204` | ″ |
| Leap Motion Controller 2 | `2936:1206` | USB 3.0; raw access requires vendor "Direct Camera Access" firmware; out of scope for v0 |

The LMC enumerates as a genuine **UVC 1.0** camera:

- `bDeviceClass` 239 (Miscellaneous, Interface Association Descriptor)
- IAD groups **Interface 0** (VideoControl) and **Interface 1** (VideoStreaming)
- VideoControl: interrupt IN endpoint `0x82` (64 bytes)
  - Input (Camera) Terminal `bTerminalID = 2`, `bmControls = 0x000228`
    (Exposure Time Absolute, Focus Absolute, Zoom Absolute)
  - Processing Unit `bUnitID = 5`, `bmControls = 0x00027B`
    (Brightness, Contrast, Saturation, Sharpness, Gamma, White Balance
    Temperature, Gain)
  - Extension Unit `bUnitID = 6`, GUID `{B820502C-BEAD-0239-C5CB-32758B4C18FF}`,
    but `bNumControls = 0` and empty `bmControls` — **the XU is not used**.
    All vendor functionality is multiplexed onto standard CT/PU controls (§4).
  - Output Terminal `bTerminalID = 3` (USB Streaming)
- VideoStreaming: **BULK** IN endpoint `0x83` (`wMaxPacketSize` 512, a single
  alt-setting) — this is bulk-mode UVC, *not* isochronous.

## 2. Video formats

One `FORMAT_UNCOMPRESSED` format (`bFormatIndex = 1`), `bBitsPerPixel = 16`,
`guidFormat = {8EF9C08B-31CA-CE52-FAB3-2086E54AD191}` (vendor-specific GUID;
host OSes typically fall back to treating the stream as YUY2, which is why
naive consumers render green/magenta garbage).

Six fixed frame descriptors (each advertises exactly one `dwFrameInterval`,
in 100 ns units):

| bFrameIndex | Width | Height | dwFrameInterval | ≈ fps | dwMaxVideoFrameBufferSize |
|---|---|---|---|---|---|
| 1 | 640 | 480 | 173913 | 57.5 | 614400 |
| 2 | 640 | 240 |  86956 | 115  | 307200 |
| 3 | 640 | 120 |  46728 | 214  | 153600 |
| 4 | 752 | 480 | 200000 |  50  | 721920 (default) |
| 5 | 752 | 240 | 100000 | 100  | 360960 |
| 6 | 752 | 120 |  52631 | 190  | 180480 |

Sensor: 2× Aptina/onsemi MT9V024 (1/3″ wide-VGA, global shutter, mono NIR,
native 752×480, 6 µm pixels). 640-wide modes are horizontal crops; 240/120-line
modes are vertical binning. Illumination: 3× 850 nm LEDs gated with sensor
exposure.

### 2.1 Pixel layout (interleaved stereo)

Each "pixel" of the advertised 16 bpp stream is one byte from each camera.
For a mode of width `W`, each row is `2*W` bytes:

```
row_byte[2*x]     = LEFT  camera, column x   (even bytes → left)
row_byte[2*x + 1] = RIGHT camera, column x   (odd bytes  → right)
```

Deinterleaving a `H`-row frame yields two `W×H` 8-bit grayscale images.

### 2.2 Embedded metadata line

The **last 12 bytes** of the raw interleaved frame (i.e. the tail of the last
row) carry per-frame metadata. With `b[0..12]` = those bytes:

```
label1             = (b[6] >> 4) & 0x1
label2             = ((b[2] & 0xF) << 4) | (b[4] & 0xF)
dark_frame_label   = max(label1, label2) & 0x7F     // counts frames within the dark-frame cycle
exposure           = (((b[6] & 0xF) << 5) | (b[8] & 0x1F))   // wraps every 512
gain               = b[10] & 0x1F                    // wraps every 32
```

These bytes overwrite image content; consumers should treat the affected
pixels as invalid.

## 3. Streaming

Standard UVC 1.0 bulk streaming. Sequence:

1. `SET_CUR(VS_PROBE_CONTROL)` on interface 1 with a 26-byte UVC 1.0
   Probe/Commit block requesting `bFormatIndex=1`, the desired `bFrameIndex`,
   and its `dwFrameInterval`.
2. `GET_CUR(VS_PROBE_CONTROL)` to read back the negotiated block
   (check `dwMaxVideoFrameSize` / `dwMaxPayloadTransferSize`).
3. `SET_CUR(VS_COMMIT_CONTROL)` with the negotiated block.
4. Read continuously from bulk endpoint `0x83`.

Control-transfer addressing for VS interface controls: `bmRequestType = 0x21`
(SET) / `0xA1` (GET), `bRequest = SET_CUR(0x01)/GET_CUR(0x81)`,
`wValue = (control_selector << 8)`, `wIndex = interface number (1)`.

Payloads carry a standard 12-byte UVC payload header:
`bHeaderLength (12)`, `bmHeaderInfo` (bit0 FID toggles per frame, bit1 EOF
marks final payload of a frame, bit2 PTS present, bit3 SCR present, bit6 ERR),
then `dwPresentationTime` (4 bytes) and `scrSourceClock` (6 bytes) when
flagged. Frame reassembly: accumulate payload data (bytes after the header)
until EOF (and/or FID toggle); a completed frame should equal `2*W*H` bytes.
Short/oversized frames and payloads with ERR set are dropped.

## 4. Controls (vendor functions multiplexed onto standard UVC controls)

Control-transfer addressing for VC-interface unit/terminal controls:
`wValue = (control_selector << 8)`, `wIndex = (unit_or_terminal_id << 8) | 0`
(interface 0). Camera Terminal id = **2**; Processing Unit id = **5**.

| UVC control (selector) | Unit | Actual function | Range / encoding |
|---|---|---|---|
| CT `CT_ZOOM_ABSOLUTE_CONTROL` (0x0B), 2 bytes | CT 2 | **Exposure**, microseconds | 10 … 65535 (clamp low to 10) |
| PU `PU_GAIN_CONTROL` (0x04), 2 bytes | PU 5 | **Analog gain** | 16 … 63, units of 1/16× (write raw value; a packed selector scheme `(0x4000\|gain)`, `(0x8000\|fps‰)`, `(0xC000\|dark-frame-interval)` existed in older firmware and is deprecated) |
| PU `PU_BRIGHTNESS_CONTROL` (0x02), 2 bytes | PU 5 | **Digital gain** | 0 … 16, units of 1/4× |
| PU `PU_GAMMA_CONTROL` (0x09), 2 bytes | PU 5 | **Gamma enable** | 0 = linear, nonzero = ≈√ response |
| PU `PU_WHITE_BALANCE_TEMPERATURE_CONTROL` (0x0A), 2 bytes | PU 5 | **Dark-frame interval** N | 0 = never dark, 1 = always dark, N ≥ 2 = one LED-off frame every N frames |
| PU `PU_CONTRAST_CONTROL` (0x03), 2 bytes | PU 5 | **Packed selector** (§4.1) | `(selector & 0x3F) \| (value << 6)` |
| PU `PU_SHARPNESS_CONTROL` (0x08), 2 bytes | PU 5 | **Calibration address** (write) | §5 |
| PU `PU_SATURATION_CONTROL` (0x07), 2 bytes | PU 5 | **Calibration data byte** (read) | §5 |

Setting any control not listed here is undefined behavior on this firmware.

### 4.1 Contrast packed selectors

`value_written = (selector & 0x3F) | (payload << 6)`:

| selector | function | payload |
|---|---|---|
| 0 | HDR enable | 0/1 |
| 1 | 180° image rotation (calibration does **not** flip) | 0/1 |
| 2 | Left LED | 0/1 |
| 3 | Center LED | 0/1 |
| 4 | Right LED | 0/1 |
| 5 | Vertical center adjust | value, **0 … 1023** (10 bits; larger values would shift into / wrap over the selector bits of the 16-bit control — implementations must clamp or reject) |
| 6 | Vertical zoom — **crashes current firmware; device requires replug. Never send.** | — |

Reading Contrast returns the last value written (not per-selector state).

## 5. Calibration readout ("property knocking")

The factory stereo calibration is stored on-device and read one byte at a
time through the Sharpness (address) / Saturation (data) controls:

```
for addr in 100..=255 {
    SET_CUR(PU_SHARPNESS, addr)      // select byte address
    sleep(≥ 4 ms)                     // firmware needs settling time
    byte[addr-100] = GET_CUR(PU_SATURATION) & 0xFF
}
```

This yields **156 bytes**, little-endian, laid out as
`u8 u8 u8 u8, u32, f32 × 36, u32`:

| offset | type | field |
|---|---|---|
| 0 | u8 | signature byte 0 |
| 1 | u8 | signature byte 1 |
| 2 | u8 | version |
| 3 | u8 | score (calibration quality) |
| 4 | u32 | timestamp |
| 8 | f32 | baseline (mm, camera separation ≈ 40) |
| 12 | f32 | undocumented (labelled `q2_init` in code purely to cross-reference the community-observed field name; its meaning is unknown and it is not used) |
| 16 | f32×17 | left camera block |
| 84 | f32×17 | right camera block |
| 152 | u32 | checksum (algorithm unknown; store, don't verify) |

Per-camera 17-float block:

| idx | field |
|---|---|
| 0 | focal length (px, referenced to 640×480) |
| 1,2 | principal-point offset (x, y) relative to (320, 240) |
| 3,4 | tangential distortion p1, p2 |
| 5–10 | radial distortion k1…k6 (**inverse** of the OpenCV rational model — see §5.2) |
| 11 | focal length (deprecated duplicate) |
| 12,13 | center x0, y0 (deprecated) |
| 14–16 | extrinsic rotation, Cayley/skew parameters r1, r2, r3 |

### 5.1 Camera matrix reconstruction

Calibration is referenced to 640×480. For a capture resolution `(W, H)` with
`aspect = H / 480`:

```
fx = focal
fy = focal * aspect
cx = 320 + offset.x
cy = (240 + offset.y) * aspect
```

This formula is **normative for all widths**, including 752-wide modes: the
reference implementation applies `cx = 320 + offset.x` with no
width-dependent shift even when capturing at the default 752×480, and its
rectification is correct on hardware with that convention. (A hypothesis
that the 640-wide modes are a centered crop — which would imply adding
(752−640)/2 = 56 px to `cx` at 752 — is unverified; do **not** implement it.
It may be revisited only as an opt-in flag after hardware verification.)

### 5.2 Radial distortion direction

The stored k1…k6 express the **undistort** direction of the OpenCV rational
model

```
kr(r²) = (1 + k1·r² + k2·r⁴ + k3·r⁶) / (1 + k4·r² + k5·r⁴ + k6·r⁶)
```

equivalently, in Horner form with `s = r²`:

```
kr(s) = (1 + s·(k1 + s·(k2 + s·k3))) / (1 + s·(k4 + s·(k5 + s·k6)))
```

To obtain coefficients usable in a forward (distorting) rectification map,
fit the inverse numerically: sample the monotonic warp
`f(x) = x · kr(x)³` (fallback `x · kr(x)²` if the fit diverges) over
`x = 1/t² − 1, t ∈ [−0.99, −0.35]` (33 samples) and least-squares fit the same
model shape to the swapped (y, x) data. Tangential p1, p2 pass through
unchanged. Final 8-element distortion vector (OpenCV ordering):
`[k1', k2', p1, p2, k3', k4', k5', k6']`.

Note the `x · kr(x)³` form above is **only the fitting target** for the
numeric inversion. When *applying* the fitted forward coefficients (e.g. in
a rectification map), use the standard OpenCV convention: for a normalized
point `(x, y)` with `r² = x² + y²`,
`x' = x·kr(r²) + 2·p1·x·y + p2·(r² + 2·x²)` and
`y' = y·kr(r²) + p1·(r² + 2·y²) + 2·p2·x·y`.

### 5.3 Extrinsic rotation (Cayley transform)

Each camera's rotation matrix is obtained from the **negated** stored vector
`p = −(r1, r2, r3)` via Cayley's skew-parameter formula:

```
d  = 1 + p·p
R  = (1/d) · [ 1+x²−y²−z²   2xy−2z       2zx+2y
               2xy+2z       1−x²+y²−z²   2yz−2x
               2zx−2y       2yz+2x       1−x²−y²+z² ]
```

Applying each camera's R as the rectification rotation (with its own K and
distortion) row-aligns the stereo pair; depth then follows from
`Z = fx · baseline / disparity`.

**Rotation direction when building a dst→src rectify map**: `R` here is the
rectification rotation in the `cv2.initUndistortRectifyMap` sense, and
OpenCV applies **R⁻¹** to each destination ray when constructing the map.
An implementation building the map directly must therefore rotate each
destination ray by `R⁻¹ = Rᵀ` (R is orthonormal) — equivalently by
`Cayley(+(r1, r2, r3))`, since `Cayley(−p) = Cayley(p)⁻¹` — before
distorting and projecting back through K.

## 6. Sources

- USB descriptor dump of `f182:0003` (linuxhw/LsUSB corpus) — descriptors, endpoints, frame tables
- LeapUVC announcement & manual (protocol facts: control multiplexing, calibration layout, metadata line)
- OpenLeap (elinalijouvni/OpenLeap) — bulk-endpoint streaming, frame delimiting (GPL-3; consulted as documentation only)
- wtfuzz/leapuvc — pre-official UVC init observations
- Ultraleap udev rules — VID/PID matrix
- MT9V024 datasheet — sensor characteristics
