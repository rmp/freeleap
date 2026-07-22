//! Hotplug watching (`hotplug` feature).
//!
//! `nusb`'s native hotplug support varies across its pre-1.0 releases and
//! platforms, so this watcher takes the portable route used by
//! `Context::watch`: a background thread re-enumerates the backend on a
//! fixed interval and diffs the set of `backend_id`s, emitting
//! [`HotplugEvent`]s for devices that appeared or disappeared. It works on
//! every backend (including replay) and every platform at the cost of up to
//! one interval of latency.

use std::collections::HashSet;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError};
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::Duration;

use crate::backend::Backend;
use crate::{Context, DeviceInfo};

/// A device arrival or departure.
#[derive(Clone, Debug)]
pub enum HotplugEvent {
    /// A device became available.
    Arrived(DeviceInfo),
    /// The device with this `backend_id` went away.
    Left(String),
}

/// A running hotplug watcher. Dropping it stops the polling thread.
pub struct HotplugWatch {
    rx: Receiver<HotplugEvent>,
    stop: Arc<std::sync::atomic::AtomicBool>,
    join: Option<JoinHandle<()>>,
}

impl HotplugWatch {
    /// The default poll interval (250 ms).
    pub const DEFAULT_INTERVAL: Duration = Duration::from_millis(250);

    pub(crate) fn spawn(backend: Arc<dyn Backend>, interval: Duration) -> Self {
        let (tx, rx) = mpsc::channel();
        let stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let thread_stop = Arc::clone(&stop);
        let join = std::thread::Builder::new()
            .name("freeleap-hotplug".to_owned())
            .spawn(move || {
                let mut known: HashSet<String> = HashSet::new();
                // Seed with the currently-present devices, emitting arrivals
                // so a subscriber sees devices that were already attached.
                let mut first = true;
                while !thread_stop.load(std::sync::atomic::Ordering::Relaxed) {
                    if let Ok(devices) = backend.enumerate() {
                        let current: HashSet<String> =
                            devices.iter().map(|d| d.backend_id.clone()).collect();
                        for d in &devices {
                            if !known.contains(&d.backend_id)
                                && tx.send(HotplugEvent::Arrived(d.clone())).is_err()
                            {
                                return; // receiver dropped
                            }
                        }
                        for gone in known.difference(&current) {
                            if tx.send(HotplugEvent::Left(gone.clone())).is_err() {
                                return;
                            }
                        }
                        known = current;
                    }
                    let _ = first;
                    first = false;
                    std::thread::sleep(interval);
                }
            })
            .expect("spawn hotplug thread");
        HotplugWatch {
            rx,
            stop,
            join: Some(join),
        }
    }

    /// Block up to `timeout` for the next event.
    pub fn next_event(&self, timeout: Duration) -> Option<HotplugEvent> {
        match self.rx.recv_timeout(timeout) {
            Ok(ev) => Some(ev),
            Err(RecvTimeoutError::Timeout) | Err(RecvTimeoutError::Disconnected) => None,
        }
    }

    /// Non-blocking borrow of the underlying event receiver, for callers
    /// that want to `select!` or drain it themselves.
    pub fn receiver(&self) -> &Receiver<HotplugEvent> {
        &self.rx
    }
}

impl Drop for HotplugWatch {
    fn drop(&mut self) {
        self.stop.store(true, std::sync::atomic::Ordering::Relaxed);
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}

impl Context {
    /// Start watching for device arrivals/departures at the default
    /// interval ([`HotplugWatch::DEFAULT_INTERVAL`]).
    pub fn watch(&self) -> HotplugWatch {
        self.watch_every(HotplugWatch::DEFAULT_INTERVAL)
    }

    /// Start watching with an explicit poll interval.
    pub fn watch_every(&self, interval: Duration) -> HotplugWatch {
        HotplugWatch::spawn(self.backend_arc(), interval)
    }
}
