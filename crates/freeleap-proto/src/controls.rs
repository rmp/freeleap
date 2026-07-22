//! Typed encoding of the vendor control functions (PROTOCOL.md §4).
//!
//! The LMC exposes no usable extension unit; instead the vendor multiplexes
//! its functions onto standard UVC camera-terminal / processing-unit
//! controls. This module turns intent ("set exposure to 2500 µs") into the
//! exact 16-bit control write the firmware expects.
//!
//! The packed-contrast selector **6** (vertical zoom) crashes current
//! firmware and requires a replug. It is unrepresentable here by
//! construction: no [`Control`] variant encodes it.

use crate::uvc::{selector, CAMERA_TERMINAL_ID, PROCESSING_UNIT_ID};

/// A vendor control function, expressed with its natural value type and
/// range. [`Control::encode`] clamps out-of-range values and produces the
/// wire-level [`ControlWrite`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Control {
    /// Sensor exposure in microseconds (10..=65535). Multiplexed onto the
    /// camera terminal's zoom-absolute control; values below 10 are clamped
    /// up to 10.
    ExposureUs(u16),
    /// Analog gain in 1/16× units (16..=63). Multiplexed onto PU gain;
    /// clamped into range.
    AnalogGain(u8),
    /// Digital gain in 1/4× units (0..=16). Multiplexed onto PU brightness;
    /// clamped to 16.
    DigitalGain(u8),
    /// Gamma enable: `false` = linear response, `true` ≈ √ response.
    /// Multiplexed onto PU gamma.
    GammaEnabled(bool),
    /// Dark-frame interval N: 0 = never dark, 1 = always dark, N ≥ 2 = one
    /// LED-off frame every N frames. Multiplexed onto PU white-balance
    /// temperature.
    DarkFrameInterval(u16),
    /// HDR enable (packed contrast selector 0).
    Hdr(bool),
    /// 180° image rotation (packed contrast selector 1). The calibration
    /// does **not** flip with the image.
    Rotate180(bool),
    /// Left illumination LED (packed contrast selector 2).
    LedLeft(bool),
    /// Center illumination LED (packed contrast selector 3).
    LedCenter(bool),
    /// Right illumination LED (packed contrast selector 4).
    LedRight(bool),
    /// Vertical center adjust (packed contrast selector 5). The payload is
    /// 10-bit: values above 1023 are clamped so they cannot shift into the
    /// selector bits (PROTOCOL.md §4.1).
    VerticalCenter(u16),
}

/// One wire-level control write: 16-bit little-endian `value` sent with
/// `SET_CUR` to `(unit_id << 8)` on the VideoControl interface, control
/// selector in the high byte of `wValue`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ControlWrite {
    /// Terminal/unit id (camera terminal 2 or processing unit 5).
    pub unit_id: u8,
    /// UVC control selector within that unit.
    pub selector: u8,
    /// The 16-bit value to write.
    pub value: u16,
}

/// Pack a contrast selector + payload: `(selector & 0x3F) | (payload << 6)`
/// (PROTOCOL.md §4.1). `payload` must already be ≤ 10 bits.
fn pack_contrast(packed_selector: u8, payload: u16) -> u16 {
    u16::from(packed_selector & 0x3F) | (payload << 6)
}

fn contrast_write(packed_selector: u8, payload: u16) -> ControlWrite {
    ControlWrite {
        unit_id: PROCESSING_UNIT_ID,
        selector: selector::PU_CONTRAST,
        value: pack_contrast(packed_selector, payload),
    }
}

fn pu_write(sel: u8, value: u16) -> ControlWrite {
    ControlWrite {
        unit_id: PROCESSING_UNIT_ID,
        selector: sel,
        value,
    }
}

impl Control {
    /// Encode into the exact control write the firmware expects, clamping
    /// out-of-range values into their documented ranges.
    pub fn encode(&self) -> ControlWrite {
        match *self {
            Control::ExposureUs(us) => ControlWrite {
                unit_id: CAMERA_TERMINAL_ID,
                selector: selector::CT_ZOOM_ABSOLUTE,
                value: us.max(10),
            },
            Control::AnalogGain(g) => pu_write(selector::PU_GAIN, u16::from(g.clamp(16, 63))),
            Control::DigitalGain(g) => pu_write(selector::PU_BRIGHTNESS, u16::from(g.min(16))),
            Control::GammaEnabled(on) => pu_write(selector::PU_GAMMA, u16::from(on)),
            Control::DarkFrameInterval(n) => pu_write(selector::PU_WHITE_BALANCE_TEMPERATURE, n),
            Control::Hdr(on) => contrast_write(0, u16::from(on)),
            Control::Rotate180(on) => contrast_write(1, u16::from(on)),
            Control::LedLeft(on) => contrast_write(2, u16::from(on)),
            Control::LedCenter(on) => contrast_write(3, u16::from(on)),
            Control::LedRight(on) => contrast_write(4, u16::from(on)),
            Control::VerticalCenter(v) => contrast_write(5, v.min(1023)),
        }
    }
}

/// Calibration readout "property knocking" (PROTOCOL.md §5): the 156-byte
/// factory calibration is read one byte at a time by writing an address to
/// the PU sharpness control, waiting ≥ 4 ms, then reading the PU saturation
/// control.
pub mod calib_knock {
    use crate::uvc::{selector, PROCESSING_UNIT_ID};

    /// First byte address of the calibration blob.
    pub const START_ADDR: u16 = 100;
    /// Blob length in bytes (addresses `START_ADDR .. START_ADDR + LEN`).
    pub const LEN: usize = 156;

    /// The control write selecting calibration byte address `addr`
    /// (processing unit 5, sharpness selector 0x08).
    pub fn address_write(addr: u16) -> super::ControlWrite {
        super::ControlWrite {
            unit_id: PROCESSING_UNIT_ID,
            selector: selector::PU_SHARPNESS,
            value: addr,
        }
    }

    /// The `(unit_id, selector)` to `GET_CUR` for the selected data byte
    /// (processing unit 5, saturation selector 0x07).
    pub fn data_read_selector() -> (u8, u8) {
        (PROCESSING_UNIT_ID, selector::PU_SATURATION)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every variant, hand-computed wire values.
    #[test]
    fn encode_every_variant_hand_computed() {
        let cases: [(Control, (u8, u8, u16)); 13] = [
            (Control::ExposureUs(2500), (2, 0x0B, 2500)),
            (Control::AnalogGain(40), (5, 0x04, 40)),
            (Control::DigitalGain(5), (5, 0x02, 5)),
            (Control::GammaEnabled(true), (5, 0x09, 1)),
            (Control::GammaEnabled(false), (5, 0x09, 0)),
            (Control::DarkFrameInterval(7), (5, 0x0A, 7)),
            // Packed contrast: (selector & 0x3F) | (payload << 6).
            (Control::Hdr(true), (5, 0x03, 64)),
            (Control::Hdr(false), (5, 0x03, 0)),
            (Control::Rotate180(true), (5, 0x03, 65)),
            (Control::LedLeft(true), (5, 0x03, 66)),
            (Control::LedCenter(true), (5, 0x03, 67)),
            (Control::LedRight(true), (5, 0x03, 68)),
            // 5 | (300 << 6) = 5 + 19200.
            (Control::VerticalCenter(300), (5, 0x03, 19205)),
        ];
        for (c, (unit, sel, val)) in cases {
            let w = c.encode();
            assert_eq!(
                (w.unit_id, w.selector, w.value),
                (unit, sel, val),
                "wrong encoding for {c:?}"
            );
        }
    }

    #[test]
    fn exposure_clamps_low_to_10() {
        assert_eq!(Control::ExposureUs(0).encode().value, 10);
        assert_eq!(Control::ExposureUs(9).encode().value, 10);
        assert_eq!(Control::ExposureUs(10).encode().value, 10);
        assert_eq!(Control::ExposureUs(11).encode().value, 11);
        assert_eq!(Control::ExposureUs(u16::MAX).encode().value, u16::MAX);
    }

    #[test]
    fn analog_gain_clamps_16_to_63() {
        assert_eq!(Control::AnalogGain(0).encode().value, 16);
        assert_eq!(Control::AnalogGain(16).encode().value, 16);
        assert_eq!(Control::AnalogGain(63).encode().value, 63);
        assert_eq!(Control::AnalogGain(255).encode().value, 63);
    }

    #[test]
    fn digital_gain_clamps_to_16() {
        assert_eq!(Control::DigitalGain(0).encode().value, 0);
        assert_eq!(Control::DigitalGain(16).encode().value, 16);
        assert_eq!(Control::DigitalGain(200).encode().value, 16);
    }

    #[test]
    fn vertical_center_payload_is_10_bit() {
        // In range: passes through.
        let w = Control::VerticalCenter(1023).encode();
        assert_eq!(w.value, 5 | (1023 << 6));
        assert_eq!(w.value & 0x3F, 5);
        // Clamped: u16::MAX must not wrap into the selector bits — the
        // encoded low 6 bits must still be 5.
        let w = Control::VerticalCenter(u16::MAX).encode();
        assert_eq!(w.value, 65477); // 5 | (1023 << 6)
        assert_eq!(w.value & 0x3F, 5);
        let w = Control::VerticalCenter(1024).encode();
        assert_eq!(w.value & 0x3F, 5);
        assert_eq!(w.value >> 6, 1023);
    }

    /// The vertical-zoom crash selector (contrast packed selector 6) must be
    /// unrepresentable: no variant, at any value, may emit a contrast write
    /// whose low 6 bits are 6.
    #[test]
    fn crash_selector_6_is_unrepresentable() {
        let mut all: Vec<Control> = Vec::new();
        for v in [0u16, 1, 5, 6, 63, 64, 1023, 1024, u16::MAX] {
            all.push(Control::ExposureUs(v));
            all.push(Control::DarkFrameInterval(v));
            all.push(Control::VerticalCenter(v));
        }
        for v in [0u8, 1, 6, 16, 63, 255] {
            all.push(Control::AnalogGain(v));
            all.push(Control::DigitalGain(v));
        }
        for on in [false, true] {
            all.push(Control::GammaEnabled(on));
            all.push(Control::Hdr(on));
            all.push(Control::Rotate180(on));
            all.push(Control::LedLeft(on));
            all.push(Control::LedCenter(on));
            all.push(Control::LedRight(on));
        }
        for c in all {
            let w = c.encode();
            if w.unit_id == 5 && w.selector == 0x03 {
                assert_ne!(w.value & 0x3F, 6, "{c:?} encoded the crash selector");
            }
        }
    }

    #[test]
    fn calib_knock_addressing() {
        assert_eq!(calib_knock::START_ADDR, 100);
        assert_eq!(calib_knock::LEN, 156);
        let w = calib_knock::address_write(100);
        assert_eq!((w.unit_id, w.selector, w.value), (5, 0x08, 100));
        let w = calib_knock::address_write(255);
        assert_eq!((w.unit_id, w.selector, w.value), (5, 0x08, 255));
        assert_eq!(calib_knock::data_read_selector(), (5, 0x07));
    }
}
