//! The six fixed video modes of the LMC (PROTOCOL.md §2).

/// One fixed video mode as advertised by a UVC frame descriptor.
///
/// Each descriptor advertises exactly one `dwFrameInterval` (in 100 ns
/// units), so a mode fully determines the frame rate.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct VideoMode {
    /// UVC `bFrameIndex` (1-based).
    pub frame_index: u8,
    /// Frame width in pixels (per camera).
    pub width: u32,
    /// Frame height in pixels (per camera).
    pub height: u32,
    /// `dwFrameInterval` in 100 ns units.
    pub frame_interval_100ns: u32,
}

impl VideoMode {
    /// Frames per second implied by the frame interval.
    pub fn fps(&self) -> f64 {
        1e7 / self.frame_interval_100ns as f64
    }

    /// Byte length of one raw interleaved frame: `2 * width * height`
    /// (one byte per camera per pixel, PROTOCOL.md §2.1).
    ///
    /// Computed with fully checked `u64` arithmetic and saturated so
    /// untrusted dimensions can never overflow-panic (`2 * u32::MAX²`
    /// exceeds even `u64::MAX`); a caller handed absurd dimensions gets
    /// `usize::MAX`, which then fails a downstream size check cleanly rather
    /// than aborting the process.
    pub fn interleaved_frame_len(&self) -> usize {
        let bytes = u64::from(self.width)
            .checked_mul(u64::from(self.height))
            .and_then(|p| p.checked_mul(2))
            .and_then(|b| usize::try_from(b).ok());
        bytes.unwrap_or(usize::MAX)
    }
}

/// The complete fixed mode table (PROTOCOL.md §2).
pub const MODES: [VideoMode; 6] = [
    VideoMode {
        frame_index: 1,
        width: 640,
        height: 480,
        frame_interval_100ns: 173913,
    },
    VideoMode {
        frame_index: 2,
        width: 640,
        height: 240,
        frame_interval_100ns: 86956,
    },
    VideoMode {
        frame_index: 3,
        width: 640,
        height: 120,
        frame_interval_100ns: 46728,
    },
    VideoMode {
        frame_index: 4,
        width: 752,
        height: 480,
        frame_interval_100ns: 200000,
    },
    VideoMode {
        frame_index: 5,
        width: 752,
        height: 240,
        frame_interval_100ns: 100000,
    },
    VideoMode {
        frame_index: 6,
        width: 752,
        height: 120,
        frame_interval_100ns: 52631,
    },
];

/// The device default mode: 752×480 @ 50 fps (`bFrameIndex` 4).
pub const DEFAULT_MODE: VideoMode = MODES[3];

/// Look up a mode by resolution. Returns `None` if the LMC does not offer it.
pub fn mode_by_resolution(w: u32, h: u32) -> Option<VideoMode> {
    MODES
        .iter()
        .copied()
        .find(|m| m.width == w && m.height == h)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mode_table_matches_protocol() {
        let expect = [
            (1u8, 640u32, 480u32, 173913u32),
            (2, 640, 240, 86956),
            (3, 640, 120, 46728),
            (4, 752, 480, 200000),
            (5, 752, 240, 100000),
            (6, 752, 120, 52631),
        ];
        assert_eq!(MODES.len(), expect.len());
        for (m, (fi, w, h, iv)) in MODES.iter().zip(expect) {
            assert_eq!(m.frame_index, fi);
            assert_eq!(m.width, w);
            assert_eq!(m.height, h);
            assert_eq!(m.frame_interval_100ns, iv);
        }
    }

    #[test]
    fn fps_values() {
        assert_eq!(DEFAULT_MODE.fps(), 50.0);
        assert!((MODES[0].fps() - 57.5).abs() < 0.01);
        assert!((MODES[1].fps() - 115.0).abs() < 0.1);
        assert!((MODES[2].fps() - 214.0).abs() < 0.1);
        assert!((MODES[4].fps() - 100.0).abs() < 1e-9);
        assert!((MODES[5].fps() - 190.0).abs() < 0.1);
    }

    #[test]
    fn interleaved_frame_len_is_2wh() {
        assert_eq!(DEFAULT_MODE.interleaved_frame_len(), 721920);
        assert_eq!(MODES[0].interleaved_frame_len(), 614400);
        assert_eq!(MODES[2].interleaved_frame_len(), 153600);
    }

    #[test]
    fn default_mode_is_752x480() {
        assert_eq!(DEFAULT_MODE.width, 752);
        assert_eq!(DEFAULT_MODE.height, 480);
        assert_eq!(DEFAULT_MODE.frame_index, 4);
    }

    #[test]
    fn lookup_by_resolution() {
        let m = mode_by_resolution(640, 120);
        assert_eq!(m, Some(MODES[2]));
        assert_eq!(mode_by_resolution(752, 480), Some(DEFAULT_MODE));
        assert_eq!(mode_by_resolution(1280, 720), None);
        assert_eq!(mode_by_resolution(640, 0), None);
    }
}
