// SPDX-FileCopyrightText: 2026 Toyota Connected North America
// SPDX-License-Identifier: Apache-2.0

//! The source: one worker thread that subscribes to each signal on its own, so
//! that one the vehicle does not have costs the others nothing.

use std::cell::RefCell;
use std::ffi::c_void;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering::Relaxed};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::JoinHandle;
use std::time::Duration;

use tokio::sync::oneshot;
use tokio::time::{sleep, sleep_until, timeout, Instant};
use tonic::transport::Channel;
use tonic::{Code, Request, Streaming};

use crate::config::Config;
use crate::ihs::{monotonic_ns, Measurement, SinkFn};
use crate::kuksa::{val_client::ValClient, SubscribeRequest, SubscribeResponse};
use crate::log;
use crate::signal::{number, Kind, Vehicle, KINDS};

/// The most often one signal is passed on.
const MIN_INTERVAL: Duration = Duration::from_millis(20);
const ANSWER_TIMEOUT: Duration = Duration::from_secs(5);
const BACKOFF_FIRST: Duration = Duration::from_millis(500);
const BACKOFF_MAX: Duration = Duration::from_secs(10);
/// For a signal the databroker does not have or does not give us: neither
/// changes often.
const BACKOFF_REFUSED: Duration = Duration::from_secs(60);
/// One reading of three signals; anything larger is not for us.
const MAX_MESSAGE: usize = 64 * 1024;

/// Where a signal stands. The values are the C API's.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum State {
    Off = 0,
    Connecting = 1,
    Waiting = 2,
    Live = 3,
    Missing = 4,
    Denied = 5,
}

#[derive(Debug, Default)]
pub struct Status {
    pub running: AtomicBool,
    pub states: [AtomicU32; 3],
    pub samples: [AtomicU64; 3],
    pub rejected: AtomicU64,
    /// An f64's bits, rad/s.
    pub yaw_bias: AtomicU64,
}

impl Status {
    fn set(&self, kind: Kind, s: State) -> bool {
        self.states[kind as usize].swap(s as u32, Relaxed) != s as u32
    }
}

struct Sink {
    call: SinkFn,
    user_data: *mut c_void,
}

// SAFETY: the location service takes measurements from any one thread; the
// sink is used by the worker alone, which stop() joins.
unsafe impl Send for Sink {}

impl Sink {
    fn push(&self, m: &Measurement) {
        // SAFETY: the service keeps the sink valid until stop() has returned,
        // and stop() returns only once this thread has ended.
        unsafe { (self.call)(self.user_data, m) }
    }
}

struct Running {
    stop: oneshot::Sender<()>,
    worker: JoinHandle<()>,
}

pub struct Source {
    config: Arc<Config>,
    pub status: Arc<Status>,
    running: Mutex<Option<Running>>,
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

impl Source {
    pub fn new(config: Config) -> Self {
        Self {
            config: Arc::new(config),
            status: Arc::default(),
            running: Mutex::new(None),
        }
    }

    /// Starts the worker; whether there is a databroker shows later. False
    /// when a service already runs this source: stop() does not say whose sink
    /// it is for, so there can be only one.
    pub fn start(&self, call: SinkFn, user_data: *mut c_void) -> bool {
        let mut running = lock(&self.running);
        if running.is_some() {
            log!("{} is already in use by another service", self.config.key);
            return false;
        }
        let sink = Sink { call, user_data };
        let (stop, stopped) = oneshot::channel();
        let config = self.config.clone();
        let status = self.status.clone();
        let worker = std::thread::Builder::new()
            .name("ihs-vss-loc".into())
            .spawn(move || work(&config, &status, &sink, stopped));
        match worker {
            Ok(worker) => {
                self.status.running.store(true, Relaxed);
                *running = Some(Running { stop, worker });
                true
            }
            Err(e) => {
                log!("no worker thread: {}", e.kind());
                false
            }
        }
    }

    /// Stops the worker. The sink is not called once this returns.
    pub fn stop(&self) {
        let mut running = lock(&self.running);
        if let Some(r) = running.take() {
            let _ = r.stop.send(());
            let _ = r.worker.join();
            self.status.running.store(false, Relaxed);
        }
    }
}

fn work(config: &Config, status: &Status, sink: &Sink, stopped: oneshot::Receiver<()>) {
    let rt = match tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
    {
        Ok(rt) => rt,
        Err(e) => {
            log!("no runtime: {}", e.kind());
            return;
        }
    };
    rt.block_on(async {
        let worker = Worker {
            config,
            status,
            sink,
            // Connects on first use and again whenever it has to.
            client: ValClient::new(config.endpoint.connect_lazy())
                .max_decoding_message_size(MAX_MESSAGE),
            vehicle: RefCell::new(Vehicle::new(config.speed_scale, config.yaw_rate_scale)),
        };
        let [speed, yaw, gear] = KINDS.map(|kind| worker.follow(kind));
        tokio::select! {
            _ = stopped => {}
            _ = async { tokio::join!(speed, yaw, gear) } => {}
        }
    });
    for kind in KINDS {
        status.set(kind, State::Off);
    }
    // A name lookup may still be running; do not wait for it.
    rt.shutdown_background();
}

enum End {
    Missing,
    Denied,
    /// Worth another try soon. Whether anything had arrived.
    Lost(bool),
}

struct Worker<'a> {
    config: &'a Config,
    status: &'a Status,
    sink: &'a Sink,
    client: ValClient<Channel>,
    vehicle: RefCell<Vehicle>,
}

impl Worker<'_> {
    /// Keeps one signal subscribed for as long as the source runs.
    async fn follow(&self, kind: Kind) {
        let Some(path) = self.config.path(kind) else {
            return;
        };
        let mut backoff = BACKOFF_FIRST;
        self.status.set(kind, State::Connecting);
        loop {
            let end = self.subscribe(kind, path).await;
            match kind {
                Kind::Speed => self.vehicle.borrow_mut().speed_lost(),
                Kind::Gear => self.vehicle.borrow_mut().gear_lost(),
                Kind::YawRate => {}
            }
            let wait = match end {
                End::Missing => {
                    if self.status.set(kind, State::Missing) {
                        log!("the databroker has no {path}; going on without it");
                    }
                    BACKOFF_REFUSED
                }
                End::Denied => {
                    if self.status.set(kind, State::Denied) {
                        log!("the databroker does not allow reading {path}");
                    }
                    BACKOFF_REFUSED
                }
                End::Lost(heard) => {
                    if self.status.set(kind, State::Connecting) && heard {
                        log!("lost {path}; trying again");
                    }
                    if heard {
                        backoff = BACKOFF_FIRST;
                    }
                    let now = backoff;
                    backoff = (backoff * 2).min(BACKOFF_MAX);
                    now
                }
            };
            sleep(wait).await;
        }
    }

    async fn subscribe(&self, kind: Kind, path: &str) -> End {
        let mut request = Request::new(SubscribeRequest {
            signal_paths: vec![path.to_owned()],
            buffer_size: 0,
        });
        match self.config.token() {
            Ok(Some(token)) => {
                request.metadata_mut().insert("authorization", token);
            }
            Ok(None) => {}
            Err(e) => {
                if self.status.set(kind, State::Denied) {
                    log!("{e}");
                }
                return End::Denied;
            }
        }
        let mut client = self.client.clone();
        let answer = match timeout(ANSWER_TIMEOUT, client.subscribe(request)).await {
            Ok(Ok(answer)) => answer.into_inner(),
            Ok(Err(e)) => return end(e.code(), false),
            Err(_) => return End::Lost(false),
        };
        self.receive(kind, path, answer).await
    }

    async fn receive(
        &self,
        kind: Kind,
        path: &str,
        mut stream: Streaming<SubscribeResponse>,
    ) -> End {
        // The databroker first sends the value it holds, however old: a speed
        // from before it lost its feeder must not move a parked car. A gear
        // holds until it changes, so that one counts.
        let mut retained = kind != Kind::Gear;
        let mut heard = false;
        let mut last: Option<Instant> = None;
        let mut held: Option<Measurement> = None;
        loop {
            let due = last.map_or_else(Instant::now, |t| t + MIN_INTERVAL);
            let message = tokio::select! {
                biased;
                () = sleep_until(due), if held.is_some() => {
                    if let Some(m) = held.take() {
                        self.send(kind, &m);
                        last = Some(Instant::now());
                    }
                    continue;
                }
                message = stream.message() => message,
            };
            let response = match message {
                Ok(Some(r)) => r,
                Ok(None) => return End::Lost(heard),
                Err(e) => return end(e.code(), heard),
            };
            let t_ns = monotonic_ns();
            if !heard {
                heard = true;
                self.status.set(kind, State::Waiting);
            }
            if std::mem::take(&mut retained) {
                continue;
            }
            let Some(raw) = response.entries.get(path).and_then(number) else {
                continue;
            };
            let taken = self.vehicle.borrow_mut().take(kind, raw, t_ns);
            match taken {
                Ok(Some(m)) if last.is_none_or(|t| t.elapsed() >= MIN_INTERVAL) => {
                    held = None;
                    self.send(kind, &m);
                    last = Some(Instant::now());
                }
                // Too soon: the newest waits its turn, so the last value before
                // a pause is never the one lost.
                Ok(Some(m)) => held = Some(m),
                Ok(None) => self.live(kind),
                Err(()) => {
                    self.status.rejected.fetch_add(1, Relaxed);
                }
            }
        }
    }

    fn live(&self, kind: Kind) {
        self.status.set(kind, State::Live);
        self.status.samples[kind as usize].fetch_add(1, Relaxed);
    }

    fn send(&self, kind: Kind, m: &Measurement) {
        self.sink.push(m);
        self.live(kind);
        if kind == Kind::YawRate {
            let bias = self.vehicle.borrow().yaw_bias();
            self.status.yaw_bias.store(bias.to_bits(), Relaxed);
        }
    }
}

fn end(code: Code, heard: bool) -> End {
    match code {
        Code::NotFound | Code::InvalidArgument | Code::Unimplemented => End::Missing,
        // An expired token ends a running stream this way; the file may hold
        // a new one by now.
        Code::Unauthenticated | Code::PermissionDenied if heard => End::Lost(true),
        Code::Unauthenticated | Code::PermissionDenied => End::Denied,
        _ => End::Lost(heard),
    }
}
