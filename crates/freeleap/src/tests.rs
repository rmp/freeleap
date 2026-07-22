//! Core integration tests: recording round-trip, grabber drop-oldest,
//! stream lifecycle, and control/calibration plumbing via the mock backend.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;
use std::time::Duration;

use crate::backend::replay::{Recorder, ReplayBackend};
use crate::mock::MockBackend;
use crate::proto::controls::{calib_knock, Control};
use crate::proto::frame::{deinterleave, StereoFrame};
use crate::proto::modes::mode_by_resolution;
use crate::proto::stream::RawFrame;
use crate::proto::testgen;
use crate::proto::uvc::{selector, PROCESSING_UNIT_ID};
use crate::{Context, Error, FrameListener, SyncFrameGrabber};

fn small_mode() -> crate::proto::modes::VideoMode {
    mode_by_resolution(640, 120).expect("640x120 is a valid mode")
}

fn stereo(i: u32) -> StereoFrame {
    let mode = small_mode();
    let raw = RawFrame {
        data: testgen::interleaved_frame(&mode, i),
        pts: Some(i),
        fid: i % 2 == 1,
    };
    deinterleave(&raw, &mode).expect("deinterleave synthetic frame")
}

#[test]
fn recording_round_trip_preserves_frames_and_calibration() {
    let mode = small_mode();
    let blob = testgen::calibration_blob(&testgen::sample_calibration());
    let dir = std::env::temp_dir();
    let path = dir.join("freeleap-rt-test.flr");

    let mut rec = Recorder::create(&path, &mode, Some(&blob)).unwrap();
    let originals: Vec<RawFrame> = (0..4)
        .map(|i| RawFrame {
            data: testgen::interleaved_frame(&mode, i),
            pts: Some(i),
            fid: false,
        })
        .collect();
    for f in &originals {
        rec.write_frame(f).unwrap();
    }
    rec.finish().unwrap();

    let backend = ReplayBackend::open(&path).unwrap();
    assert_eq!(backend.mode().width, 640);
    let ctx = Context::with_backend(Box::new(backend));
    let mut dev = ctx.open_first().unwrap();

    // Calibration reads back byte-identically through the knock protocol.
    let calib = dev.read_calibration().unwrap();
    let sample = testgen::sample_calibration();
    assert_eq!(calib.baseline_mm.to_bits(), sample.baseline_mm.to_bits());
    assert_eq!(calib.left.focal.to_bits(), sample.left.focal.to_bits());

    // Streamed frames match the originals (deinterleaved).
    let (listener, grabber) = SyncFrameGrabber::pair(8);
    let handle = dev.start(mode, listener).unwrap();
    for orig in &originals {
        let got = grabber.next_frame(Duration::from_secs(5)).unwrap();
        let expected = deinterleave(orig, &mode).unwrap();
        assert_eq!(got.width, expected.width);
        assert_eq!(got.left, expected.left);
        assert_eq!(got.right, expected.right);
    }
    handle.stop();
    let _ = std::fs::remove_file(&path);
}

#[test]
fn grabber_drops_oldest_when_consumer_falls_behind() {
    let (mut listener, grabber) = SyncFrameGrabber::pair(2);
    for i in 0..5 {
        listener.on_frame(stereo(i));
    }
    // Capacity 2, pushed 5 → 3 dropped, the two most recent survive.
    assert_eq!(grabber.dropped(), 3);
    let a = grabber.next_frame(Duration::from_millis(50)).unwrap();
    let b = grabber.next_frame(Duration::from_millis(50)).unwrap();
    assert_eq!(a.pts, Some(3));
    assert_eq!(b.pts, Some(4));
    // Nothing left; a bounded wait times out (retryable).
    assert!(matches!(
        grabber.next_frame(Duration::from_millis(20)),
        Err(Error::Timeout)
    ));
}

#[test]
fn grabber_reports_disconnected_after_stream_ends() {
    let (mut listener, grabber) = SyncFrameGrabber::pair(4);
    listener.on_frame(stereo(0));
    listener.on_error(&Error::Disconnected);
    // Buffered frame drains first, then the end is reported.
    assert!(grabber.next_frame(Duration::from_millis(50)).is_ok());
    assert!(matches!(
        grabber.next_frame(Duration::from_millis(50)),
        Err(Error::Disconnected)
    ));
}

#[test]
fn stream_starts_stops_and_restarts_cleanly() {
    let mock = MockBackend::new(small_mode(), 3);
    let ctx = Context::with_backend(Box::new(mock));
    let mut dev = ctx.open_first().unwrap();

    for _ in 0..2 {
        let (listener, grabber) = SyncFrameGrabber::pair(4);
        let handle = dev.start(small_mode(), listener).unwrap();
        let frame = grabber.next_frame(Duration::from_secs(5)).unwrap();
        assert_eq!((frame.width, frame.height), (640, 120));
        let stats = handle.stats();
        handle.stop(); // joins the thread; parks the stream path back
        assert!(stats.payload_errors == 0);
    }
}

#[test]
fn double_start_is_rejected() {
    let mock = MockBackend::new(small_mode(), 2);
    let ctx = Context::with_backend(Box::new(mock));
    let mut dev = ctx.open_first().unwrap();
    let (l1, _g1) = SyncFrameGrabber::pair(2);
    let _h1 = dev.start(small_mode(), l1).unwrap();
    let (l2, _g2) = SyncFrameGrabber::pair(2);
    assert!(matches!(
        dev.start(small_mode(), l2),
        Err(Error::Unsupported(_))
    ));
}

#[test]
fn controls_are_encoded_and_sent_verbatim() {
    let mock = MockBackend::new(small_mode(), 1);
    let log = mock.log();
    let ctx = Context::with_backend(Box::new(mock));
    let mut dev = ctx.open_first().unwrap();

    dev.set_control(Control::ExposureUs(5)).unwrap(); // clamps to 10
    dev.set_control(Control::AnalogGain(200)).unwrap(); // clamps to 63
    dev.set_control(Control::LedCenter(true)).unwrap();

    let writes = log.lock().unwrap().clone();
    assert_eq!(writes.len(), 3);
    assert_eq!(writes[0], Control::ExposureUs(5).encode());
    assert_eq!(writes[0].value, 10);
    assert_eq!(writes[1].value, 63);
    // LedCenter is contrast selector 3, payload 1 → (3 & 0x3F) | (1 << 6).
    assert_eq!(writes[2].selector, selector::PU_CONTRAST);
    assert_eq!(writes[2].value, 3 | (1 << 6));
}

#[test]
fn calibration_knock_walks_every_address_with_settle() {
    let mock = MockBackend::new(small_mode(), 1);
    let log = mock.log();
    let ctx = Context::with_backend(Box::new(mock));
    let mut dev = ctx.open_first().unwrap();

    // Count settle sleeps instead of actually waiting 156 × 4 ms.
    let sleeps = Arc::new(AtomicUsize::new(0));
    let counter = Arc::clone(&sleeps);
    dev.set_sleeper(Box::new(move |_d| {
        counter.fetch_add(1, Ordering::Relaxed);
    }));

    let calib = dev.read_calibration().unwrap();
    assert!(calib.baseline_mm.is_finite());

    // One settle per address; 156 addresses.
    assert_eq!(sleeps.load(Ordering::Relaxed), calib_knock::LEN);

    // The log holds exactly the 156 sharpness address writes, in order.
    let addrs: Vec<u16> = log
        .lock()
        .unwrap()
        .iter()
        .filter(|w| w.unit_id == PROCESSING_UNIT_ID && w.selector == selector::PU_SHARPNESS)
        .map(|w| w.value)
        .collect();
    assert_eq!(addrs.len(), calib_knock::LEN);
    assert_eq!(addrs[0], calib_knock::START_ADDR);
    assert_eq!(
        addrs[calib_knock::LEN - 1],
        calib_knock::START_ADDR + (calib_knock::LEN as u16 - 1)
    );
    assert!(addrs.windows(2).all(|w| w[1] == w[0] + 1));
}

#[test]
fn open_first_errors_when_no_device_present() {
    let ctx = Context::with_backend(Box::new(MockBackend::empty()));
    assert!(ctx.devices().unwrap().is_empty());
    assert!(matches!(ctx.open_first(), Err(Error::NoDevice)));
}

#[test]
fn set_control_works_mid_stream_without_stalling_frames() {
    // The split control/stream-path design exists so controls (exposure,
    // gain, LEDs) can be changed live. Start a stream, then issue a control
    // while frames flow, and assert it lands without stopping delivery.
    let mock = MockBackend::new(small_mode(), 3);
    let log = mock.log();
    let ctx = Context::with_backend(Box::new(mock));
    let mut dev = ctx.open_first().unwrap();

    let (listener, grabber) = SyncFrameGrabber::pair(4);
    let handle = dev.start(small_mode(), listener).unwrap();

    // A frame arrives before the control write.
    grabber.next_frame(Duration::from_secs(5)).unwrap();

    dev.set_control(Control::ExposureUs(1234)).unwrap();

    // Frames keep arriving after the control write.
    grabber.next_frame(Duration::from_secs(5)).unwrap();

    // The exact control write reached the control path.
    let sent = log.lock().unwrap().clone();
    assert!(
        sent.contains(&Control::ExposureUs(1234).encode()),
        "control write did not reach the mock control path"
    );
    handle.stop();
}

struct CountingListener {
    count: Arc<AtomicUsize>,
}
impl FrameListener for CountingListener {
    fn on_frame(&mut self, _f: StereoFrame) {
        self.count.fetch_add(1, Ordering::Relaxed);
    }
}

#[test]
fn listener_callback_receives_frames() {
    let mock = MockBackend::new(small_mode(), 2);
    let ctx = Context::with_backend(Box::new(mock));
    let mut dev = ctx.open_first().unwrap();
    let count = Arc::new(AtomicUsize::new(0));
    let listener = Box::new(CountingListener {
        count: Arc::clone(&count),
    });
    let handle = dev.start(small_mode(), listener).unwrap();
    // Spin briefly for frames to flow.
    let mut waited = 0;
    while count.load(Ordering::Relaxed) < 2 && waited < 200 {
        std::thread::sleep(Duration::from_millis(5));
        waited += 1;
    }
    handle.stop();
    assert!(count.load(Ordering::Relaxed) >= 2);
}
