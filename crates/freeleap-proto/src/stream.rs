//! UVC bulk payload parsing and frame reassembly (PROTOCOL.md §3).
//!
//! In bulk-mode UVC each bulk *transfer* carries exactly one payload: a
//! header of `bHeaderLength` bytes (nominally 12) followed by image data.
//! Frames are delimited by the EOF bit and/or the FID bit toggling between
//! frames. Payloads with the ERR bit set poison their frame; frames whose
//! reassembled size differs from `2*width*height` are dropped and counted.

use crate::modes::VideoMode;

/// Bit 0 of `bmHeaderInfo`: frame identifier, toggles once per frame.
const HDR_FID: u8 = 0x01;
/// Bit 1: end of frame — this payload is the final one of its frame.
const HDR_EOF: u8 = 0x02;
/// Bit 2: `dwPresentationTime` field present.
const HDR_PTS: u8 = 0x04;
/// Bit 6: error — the frame this payload belongs to is damaged.
const HDR_ERR: u8 = 0x40;

/// One reassembled raw frame: interleaved stereo bytes plus stream metadata.
#[derive(Clone, Debug)]
pub struct RawFrame {
    /// Interleaved image data, exactly `2 * width * height` bytes.
    pub data: Vec<u8>,
    /// `dwPresentationTime` from the frame's first payload, if present.
    pub pts: Option<u32>,
    /// The frame's FID bit.
    pub fid: bool,
}

/// Running stream health counters.
#[derive(Default, Clone, Copy, Debug)]
pub struct StreamStats {
    /// Frames reassembled at the exact expected size.
    pub frames_ok: u64,
    /// Frames abandoned (ERR bit, wrong final size, overrun, resync).
    pub frames_dropped: u64,
    /// Payloads rejected outright (malformed header or ERR bit).
    pub payload_errors: u64,
}

/// Incremental reassembler: feed it bulk transfers, it emits complete frames.
pub struct PayloadParser {
    expected_len: usize,
    buf: Vec<u8>,
    /// FID bit of the frame currently being accumulated (`None` = idle).
    cur_fid: Option<bool>,
    /// PTS captured from the first payload of the current frame.
    pts: Option<u32>,
    /// When set, ignore payloads carrying this FID (a poisoned frame) until
    /// the FID toggles.
    skip_fid: Option<bool>,
    stats: StreamStats,
}

impl PayloadParser {
    /// Create a parser expecting frames of `mode`'s interleaved size.
    pub fn new(mode: &VideoMode) -> Self {
        PayloadParser {
            expected_len: mode.interleaved_frame_len(),
            buf: Vec::new(),
            cur_fid: None,
            pts: None,
            skip_fid: None,
            stats: StreamStats::default(),
        }
    }

    /// Feed one bulk transfer's bytes. May emit 0..n completed frames via
    /// `out` (n > 1 cannot happen with one payload per transfer, but the
    /// callback contract allows it).
    pub fn push(&mut self, transfer: &[u8], out: &mut dyn FnMut(RawFrame)) {
        if transfer.is_empty() {
            // Zero-length bulk transfer (ZLP): ignore.
            return;
        }
        let hlen = transfer[0] as usize;
        if transfer.len() < 2 || hlen < 2 || hlen > transfer.len() {
            // Garbage: count it, abandon anything in flight, resync on the
            // next well-formed payload.
            self.stats.payload_errors += 1;
            self.abandon_current();
            self.skip_fid = None;
            return;
        }
        let info = transfer[1];
        let fid = info & HDR_FID != 0;
        let eof = info & HDR_EOF != 0;
        let err = info & HDR_ERR != 0;

        if let Some(sf) = self.skip_fid {
            if fid == sf {
                // Still inside a frame we already dropped.
                return;
            }
            self.skip_fid = None;
        }

        // FID toggle without EOF terminates the previous frame.
        if let Some(cf) = self.cur_fid {
            if fid != cf {
                self.finish_frame(cf, out);
            }
        }

        if err {
            self.stats.payload_errors += 1;
            self.stats.frames_dropped += 1;
            self.reset_frame();
            self.skip_fid = Some(fid);
            return;
        }

        if self.cur_fid.is_none() {
            self.cur_fid = Some(fid);
            if info & HDR_PTS != 0 && hlen >= 6 {
                self.pts = Some(u32::from_le_bytes([
                    transfer[2],
                    transfer[3],
                    transfer[4],
                    transfer[5],
                ]));
            }
        }
        self.buf.extend_from_slice(&transfer[hlen..]);

        if self.buf.len() > self.expected_len {
            // Overrun: the device never delimited — drop and skip the rest.
            self.stats.frames_dropped += 1;
            self.reset_frame();
            self.skip_fid = Some(fid);
            return;
        }

        if eof {
            self.finish_frame(fid, out);
        }
    }

    /// Current counters.
    pub fn stats(&self) -> StreamStats {
        self.stats
    }

    /// Terminate the frame in flight: emit it if it is exactly the expected
    /// size, otherwise count a drop.
    fn finish_frame(&mut self, fid: bool, out: &mut dyn FnMut(RawFrame)) {
        if self.buf.len() == self.expected_len {
            self.stats.frames_ok += 1;
            out(RawFrame {
                data: std::mem::take(&mut self.buf),
                pts: self.pts.take(),
                fid,
            });
        } else {
            self.stats.frames_dropped += 1;
        }
        self.reset_frame();
    }

    fn abandon_current(&mut self) {
        if self.cur_fid.is_some() {
            self.stats.frames_dropped += 1;
        }
        self.reset_frame();
    }

    fn reset_frame(&mut self) {
        self.buf.clear();
        self.pts = None;
        self.cur_fid = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testgen;

    /// A tiny synthetic mode so payloads can be hand-built: 4x2 = 16 bytes.
    fn tiny_mode() -> VideoMode {
        VideoMode {
            frame_index: 99,
            width: 4,
            height: 2,
            frame_interval_100ns: 100000,
        }
    }

    fn collect(parser: &mut PayloadParser, transfers: &[Vec<u8>]) -> Vec<RawFrame> {
        let mut frames = Vec::new();
        for t in transfers {
            parser.push(t, &mut |f| frames.push(f));
        }
        frames
    }

    #[test]
    fn hand_built_single_payload_frame() {
        // 12-byte header (FID=1, EOF, PTS) + 16 data bytes.
        let mode = tiny_mode();
        let mut transfer = vec![
            12u8, // bHeaderLength
            0x07, // FID | EOF | PTS
            0x78, 0x56, 0x34, 0x12, // dwPresentationTime = 0x12345678
            0, 0, 0, 0, 0, 0, // scr area (declared but unflagged)
        ];
        transfer.extend((0u8..16).collect::<Vec<u8>>());
        let mut p = PayloadParser::new(&mode);
        let frames = collect(&mut p, &[transfer]);
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].data, (0u8..16).collect::<Vec<u8>>());
        assert_eq!(frames[0].pts, Some(0x12345678));
        assert!(frames[0].fid);
        assert_eq!(p.stats().frames_ok, 1);
        assert_eq!(p.stats().frames_dropped, 0);
        assert_eq!(p.stats().payload_errors, 0);
    }

    #[test]
    fn split_payloads_reassemble() {
        // Frame split into 3 payloads: 6 + 6 + 4 data bytes, EOF on last.
        let mode = tiny_mode();
        let data: Vec<u8> = (10u8..26).collect();
        let t1 = testgen::payload(false, false, Some(7), &data[0..6]);
        let t2 = testgen::payload(false, false, None, &data[6..12]);
        let t3 = testgen::payload(false, true, None, &data[12..16]);
        let mut p = PayloadParser::new(&mode);
        let frames = collect(&mut p, &[t1, t2, t3]);
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].data, data);
        assert_eq!(frames[0].pts, Some(7));
        assert!(!frames[0].fid);
        assert_eq!(p.stats().frames_ok, 1);
    }

    #[test]
    fn happy_path_generated_stream() {
        let mode = crate::modes::MODES[2]; // 640x120
        let f0 = testgen::interleaved_frame(&mode, 0);
        let f1 = testgen::interleaved_frame(&mode, 1);
        let f2 = testgen::interleaved_frame(&mode, 2);
        let frames_in = [f0.clone(), f1.clone(), f2.clone()];
        let transfers = testgen::uvc_stream(&mode, &frames_in, 16384);
        let mut p = PayloadParser::new(&mode);
        let frames = collect(&mut p, &transfers);
        assert_eq!(frames.len(), 3);
        assert_eq!(frames[0].data, f0);
        assert_eq!(frames[1].data, f1);
        assert_eq!(frames[2].data, f2);
        // testgen stamps the frame index as PTS and toggles FID per frame.
        assert_eq!(frames[0].pts, Some(0));
        assert_eq!(frames[2].pts, Some(2));
        assert_ne!(frames[0].fid, frames[1].fid);
        assert_ne!(frames[1].fid, frames[2].fid);
        let s = p.stats();
        assert_eq!(s.frames_ok, 3);
        assert_eq!(s.frames_dropped, 0);
        assert_eq!(s.payload_errors, 0);
    }

    #[test]
    fn err_bit_drops_frame_and_rest_of_it() {
        let mode = tiny_mode();
        let data: Vec<u8> = (0u8..16).collect();
        // Frame A ok, frame B has ERR mid-frame, frame C ok.
        let mut transfers = vec![
            testgen::payload(false, true, None, &data), // A complete
            testgen::payload(true, false, None, &data[0..8]), // B first half
        ];
        let mut err_payload = testgen::payload(true, false, None, &data[8..16]);
        err_payload[1] |= HDR_ERR;
        transfers.push(err_payload);
        // Trailing payload of poisoned frame B must be ignored.
        transfers.push(testgen::payload(true, true, None, &data[8..16]));
        transfers.push(testgen::payload(false, true, None, &data)); // C
        let mut p = PayloadParser::new(&mode);
        let frames = collect(&mut p, &transfers);
        assert_eq!(frames.len(), 2);
        assert_eq!(frames[0].data, data);
        assert_eq!(frames[1].data, data);
        let s = p.stats();
        assert_eq!(s.frames_ok, 2);
        assert_eq!(s.frames_dropped, 1);
        assert_eq!(s.payload_errors, 1);
    }

    #[test]
    fn short_frame_dropped() {
        let mode = tiny_mode();
        let mut p = PayloadParser::new(&mode);
        // EOF after only 8 of 16 bytes.
        let t = testgen::payload(false, true, None, &[0u8; 8]);
        let frames = collect(&mut p, &[t]);
        assert!(frames.is_empty());
        assert_eq!(p.stats().frames_dropped, 1);
        assert_eq!(p.stats().frames_ok, 0);
        // Parser recovers: a good frame afterwards still comes through.
        let good = testgen::payload(true, true, None, &(0u8..16).collect::<Vec<u8>>());
        let frames = collect(&mut p, &[good]);
        assert_eq!(frames.len(), 1);
        assert_eq!(p.stats().frames_ok, 1);
    }

    #[test]
    fn oversized_frame_dropped() {
        let mode = tiny_mode();
        let mut p = PayloadParser::new(&mode);
        let transfers = vec![
            testgen::payload(false, false, None, &[1u8; 12]),
            testgen::payload(false, false, None, &[2u8; 12]), // 24 > 16
            testgen::payload(false, true, None, &[3u8; 4]),   // ignored (skip)
            testgen::payload(true, true, None, &(0u8..16).collect::<Vec<u8>>()),
        ];
        let frames = collect(&mut p, &transfers);
        assert_eq!(frames.len(), 1);
        assert_eq!(p.stats().frames_dropped, 1);
        assert_eq!(p.stats().frames_ok, 1);
    }

    #[test]
    fn fid_only_delimiting() {
        // No EOF bits at all: frames delimited purely by FID toggles.
        let mode = tiny_mode();
        let a: Vec<u8> = (0u8..16).collect();
        let b: Vec<u8> = (100u8..116).collect();
        let c: Vec<u8> = (200u8..216).collect();
        let transfers = vec![
            testgen::payload(false, false, None, &a[0..8]),
            testgen::payload(false, false, None, &a[8..16]),
            testgen::payload(true, false, None, &b), // toggles → emits A
            testgen::payload(false, false, None, &c), // toggles → emits B
        ];
        let mut p = PayloadParser::new(&mode);
        let frames = collect(&mut p, &transfers);
        assert_eq!(frames.len(), 2);
        assert_eq!(frames[0].data, a);
        assert!(!frames[0].fid);
        assert_eq!(frames[1].data, b);
        assert!(frames[1].fid);
        // C is still buffered; one more toggle flushes it.
        let frames = collect(&mut p, &[testgen::payload(true, false, None, &a[0..4])]);
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].data, c);
        assert_eq!(p.stats().frames_ok, 3);
        assert_eq!(p.stats().frames_dropped, 0);
    }

    #[test]
    fn garbage_resync() {
        let mode = tiny_mode();
        let data: Vec<u8> = (0u8..16).collect();
        let mut p = PayloadParser::new(&mode);
        // Good frame, then garbage mid-frame, then a good frame again.
        let transfers = vec![
            testgen::payload(false, true, None, &data),
            testgen::payload(true, false, None, &data[0..8]), // frame starts...
            vec![0xFFu8, 0xFF, 0xDE, 0xAD],                   // hlen 255 > len: garbage
            vec![0x00u8],                                     // hlen 0: garbage
            testgen::payload(false, true, None, &data),
        ];
        let frames = collect(&mut p, &transfers);
        assert_eq!(frames.len(), 2);
        assert_eq!(frames[0].data, data);
        assert_eq!(frames[1].data, data);
        let s = p.stats();
        assert_eq!(s.frames_ok, 2);
        assert_eq!(s.payload_errors, 2);
        assert_eq!(s.frames_dropped, 1); // the interrupted frame
    }

    #[test]
    fn header_only_eof_payload() {
        // Data payloads without EOF, then a bare 12-byte EOF marker.
        let mode = tiny_mode();
        let data: Vec<u8> = (0u8..16).collect();
        let transfers = vec![
            testgen::payload(false, false, None, &data),
            testgen::payload(false, true, None, &[]),
        ];
        let mut p = PayloadParser::new(&mode);
        let frames = collect(&mut p, &transfers);
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].data, data);
    }
}
