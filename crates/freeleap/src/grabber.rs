//! [`SyncFrameGrabber`]: a polling adapter over the callback-based
//! [`FrameListener`](crate::FrameListener) API.
//!
//! The stream thread pushes frames into a bounded, **drop-oldest** buffer;
//! a consumer thread pulls them with [`SyncFrameGrabber::next_frame`]. When
//! the consumer falls behind, the oldest queued frame is discarded so the
//! grabber always yields recent data rather than blocking the stream thread
//! or growing without bound.

use std::collections::VecDeque;
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

use crate::proto::frame::StereoFrame;
use crate::{Error, FrameListener};

/// Shared state between the listener half and the grabber half.
struct Shared {
    /// `capacity` most-recent frames, oldest at the front.
    queue: Mutex<Queue>,
    /// Signalled whenever a frame is pushed or the stream ends.
    cv: Condvar,
    /// Maximum queued frames before drop-oldest kicks in (≥ 1).
    capacity: usize,
}

struct Queue {
    frames: VecDeque<StereoFrame>,
    /// Set once the stream thread reports a fatal error or ends.
    ended: bool,
    /// Number of frames dropped because the consumer fell behind.
    dropped: u64,
}

/// The [`FrameListener`] half handed to [`Device::start`](crate::Device::start).
struct GrabberListener {
    shared: Arc<Shared>,
}

impl FrameListener for GrabberListener {
    fn on_frame(&mut self, frame: StereoFrame) {
        let mut q = lock(&self.shared.queue);
        while q.frames.len() >= self.shared.capacity {
            q.frames.pop_front();
            q.dropped += 1;
        }
        q.frames.push_back(frame);
        drop(q);
        self.shared.cv.notify_one();
    }

    fn on_error(&mut self, err: &Error) {
        // Timeout is retryable and never surfaced here; anything else ends
        // the stream, so wake a blocked consumer.
        if !matches!(err, Error::Timeout) {
            let mut q = lock(&self.shared.queue);
            q.ended = true;
            drop(q);
            self.shared.cv.notify_all();
        }
    }
}

/// Polling consumer of stereo frames. Create with
/// [`SyncFrameGrabber::pair`], hand the returned listener to
/// [`Device::start`](crate::Device::start), then call
/// [`SyncFrameGrabber::next_frame`].
pub struct SyncFrameGrabber {
    shared: Arc<Shared>,
}

impl SyncFrameGrabber {
    /// Build a `(listener, grabber)` pair sharing a `capacity`-frame
    /// drop-oldest buffer (`capacity` is clamped to at least 1).
    pub fn pair(capacity: usize) -> (Box<dyn FrameListener>, SyncFrameGrabber) {
        let shared = Arc::new(Shared {
            queue: Mutex::new(Queue {
                frames: VecDeque::new(),
                ended: false,
                dropped: 0,
            }),
            cv: Condvar::new(),
            capacity: capacity.max(1),
        });
        let listener = Box::new(GrabberListener {
            shared: Arc::clone(&shared),
        });
        (listener, SyncFrameGrabber { shared })
    }

    /// Wait up to `timeout` for the next frame.
    ///
    /// Returns [`Error::Timeout`] if none arrived in time (retryable), or
    /// [`Error::Disconnected`] once the stream has ended and the buffer is
    /// drained.
    pub fn next_frame(&self, timeout: Duration) -> Result<StereoFrame, Error> {
        let deadline = Instant::now().checked_add(timeout);
        let mut q = lock(&self.shared.queue);
        loop {
            if let Some(frame) = q.frames.pop_front() {
                return Ok(frame);
            }
            if q.ended {
                return Err(Error::Disconnected);
            }
            let remaining = match deadline {
                Some(d) => d.checked_duration_since(Instant::now()),
                None => Some(timeout),
            };
            let Some(remaining) = remaining else {
                return Err(Error::Timeout);
            };
            let (guard, wait) = self
                .shared
                .cv
                .wait_timeout(q, remaining)
                .unwrap_or_else(|e| e.into_inner());
            q = guard;
            if wait.timed_out() && q.frames.is_empty() && !q.ended {
                return Err(Error::Timeout);
            }
        }
    }

    /// Number of frames dropped so far because the consumer fell behind.
    pub fn dropped(&self) -> u64 {
        lock(&self.shared.queue).dropped
    }
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}
