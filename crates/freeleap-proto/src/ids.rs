//! USB identity: vendor/product IDs and device-model classification.

/// Vendor ID of the original Leap Motion Controller.
pub const VID_LEAP: u16 = 0xf182;
/// Product ID of the original Leap Motion Controller.
pub const PID_LMC: u16 = 0x0003;
/// Vendor ID used by later Ultraleap devices.
pub const VID_ULTRALEAP: u16 = 0x2936;

/// A hand-tracking camera model, identified from its USB VID/PID.
///
/// Only [`DeviceModel::Lmc`] (the original peripheral, `f182:0003`) is
/// supported for streaming; the Ultraleap models are recognised for
/// enumeration/diagnostics only.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum DeviceModel {
    /// Leap Motion Controller (original peripheral), `f182:0003`.
    Lmc,
    /// Ultraleap Dragonfly, `2936:1102`.
    Dragonfly,
    /// Ultraleap Nightcrawler, `2936:1201`.
    Nightcrawler,
    /// Ultraleap Rigel, `2936:1202`.
    Rigel,
    /// Ultraleap SIR170, `2936:1203`.
    Sir170,
    /// Ultraleap 3Di, `2936:1204`.
    ThreeDi,
    /// Leap Motion Controller 2, `2936:1206`.
    Lmc2,
    /// Anything else (stores the raw VID and PID).
    Unknown(u16, u16),
}

impl DeviceModel {
    /// Classify a device from its USB vendor and product IDs.
    pub fn from_ids(vid: u16, pid: u16) -> Self {
        match (vid, pid) {
            (VID_LEAP, PID_LMC) => DeviceModel::Lmc,
            (VID_ULTRALEAP, 0x1102) => DeviceModel::Dragonfly,
            (VID_ULTRALEAP, 0x1201) => DeviceModel::Nightcrawler,
            (VID_ULTRALEAP, 0x1202) => DeviceModel::Rigel,
            (VID_ULTRALEAP, 0x1203) => DeviceModel::Sir170,
            (VID_ULTRALEAP, 0x1204) => DeviceModel::ThreeDi,
            (VID_ULTRALEAP, 0x1206) => DeviceModel::Lmc2,
            (v, p) => DeviceModel::Unknown(v, p),
        }
    }

    /// `true` only for the original Leap Motion Controller — the one model
    /// this driver can stream from.
    pub fn is_supported(&self) -> bool {
        matches!(self, DeviceModel::Lmc)
    }

    /// Human-readable model name.
    pub fn name(&self) -> &'static str {
        match self {
            DeviceModel::Lmc => "Leap Motion Controller",
            DeviceModel::Dragonfly => "Ultraleap Dragonfly",
            DeviceModel::Nightcrawler => "Ultraleap Nightcrawler",
            DeviceModel::Rigel => "Ultraleap Rigel",
            DeviceModel::Sir170 => "Ultraleap SIR170",
            DeviceModel::ThreeDi => "Ultraleap 3Di",
            DeviceModel::Lmc2 => "Leap Motion Controller 2",
            DeviceModel::Unknown(..) => "Unknown device",
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classifies_known_ids() {
        assert_eq!(DeviceModel::from_ids(0xf182, 0x0003), DeviceModel::Lmc);
        assert_eq!(
            DeviceModel::from_ids(0x2936, 0x1102),
            DeviceModel::Dragonfly
        );
        assert_eq!(
            DeviceModel::from_ids(0x2936, 0x1201),
            DeviceModel::Nightcrawler
        );
        assert_eq!(DeviceModel::from_ids(0x2936, 0x1202), DeviceModel::Rigel);
        assert_eq!(DeviceModel::from_ids(0x2936, 0x1203), DeviceModel::Sir170);
        assert_eq!(DeviceModel::from_ids(0x2936, 0x1204), DeviceModel::ThreeDi);
        assert_eq!(DeviceModel::from_ids(0x2936, 0x1206), DeviceModel::Lmc2);
        assert_eq!(
            DeviceModel::from_ids(0x04b4, 0x00f3),
            DeviceModel::Unknown(0x04b4, 0x00f3)
        );
    }

    #[test]
    fn only_lmc_is_supported() {
        assert!(DeviceModel::Lmc.is_supported());
        for m in [
            DeviceModel::Dragonfly,
            DeviceModel::Nightcrawler,
            DeviceModel::Rigel,
            DeviceModel::Sir170,
            DeviceModel::ThreeDi,
            DeviceModel::Lmc2,
            DeviceModel::Unknown(1, 2),
        ] {
            assert!(!m.is_supported(), "{} must be unsupported", m.name());
        }
    }

    #[test]
    fn names_are_nonempty() {
        assert_eq!(DeviceModel::Lmc.name(), "Leap Motion Controller");
        assert!(!DeviceModel::Unknown(0, 0).name().is_empty());
    }
}
