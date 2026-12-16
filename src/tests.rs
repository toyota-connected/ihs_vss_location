// SPDX-FileCopyrightText: 2026 Toyota Connected North America
// SPDX-License-Identifier: Apache-2.0

#[test]
fn bindings_match_the_proto() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let set = protox::compile(["kuksa/val/v2/val.proto"], [root.join("proto")]).unwrap();
    let out = tempfile::tempdir().unwrap();
    tonic_prost_build::configure()
        .server_mod_attribute(".", "#[cfg(test)]")
        .out_dir(out.path())
        .compile_fds(set)
        .unwrap();
    let new = std::fs::read_to_string(out.path().join("kuksa.val.v2.rs")).unwrap();
    let path = root.join("src/kuksa.val.v2.rs");
    if std::env::var_os("UPDATE_BINDINGS").is_some() {
        std::fs::write(&path, new).unwrap();
    } else {
        assert!(
            new == std::fs::read_to_string(&path).unwrap(),
            "stale; run UPDATE_BINDINGS=1 cargo test bindings_match_the_proto"
        );
    }
}

use std::collections::HashMap;
use std::ffi::{c_char, c_int, c_void, CStr, CString};
use std::io::Write;
use std::net::SocketAddr;
use std::os::unix::fs::PermissionsExt;
use std::pin::Pin;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use tokio::sync::{broadcast, oneshot};
use tokio_stream::{Stream, StreamExt};
use tonic::{Request, Response, Status as GrpcStatus};

use crate::config::{Config, Options, DEFAULT_GEAR, DEFAULT_SPEED, DEFAULT_YAW_RATE};
use crate::ihs::{Measurement, SourceOps, MEAS_SPEED, MEAS_YAW_RATE};
use crate::kuksa::val_server::{Val, ValServer};
use crate::kuksa::{value::TypedValue, Datapoint, SubscribeRequest, SubscribeResponse, Value};
use crate::signal::{Kind, Vehicle};
use crate::source::{Source, State};

const S: u64 = 1_000_000_000;

// ---- values -----------------------------------------------------------------

fn vehicle() -> Vehicle {
    Vehicle::new(1.0 / 3.6, std::f64::consts::PI / 180.0)
}

fn value(v: &mut Vehicle, kind: Kind, raw: f64, t_ns: u64) -> f64 {
    v.take(kind, raw, t_ns).unwrap().unwrap().value[0]
}

#[test]
fn converts_vss_units() {
    let mut v = vehicle();
    let m = v.take(Kind::Speed, 72.0, 5).unwrap().unwrap();
    assert_eq!(
        (m.kind, m.t_monotonic_ns, m.value_count),
        (MEAS_SPEED, 5, 1)
    );
    assert!((m.value[0] - 20.0).abs() < 1e-9);
    assert!(m.variance[0] > 0.0);
    let m = v.take(Kind::YawRate, 90.0, 6).unwrap().unwrap();
    assert_eq!(m.kind, MEAS_YAW_RATE);
    assert!((m.value[0] - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
}

#[test]
fn reverse_turns_the_speed_around() {
    let mut v = vehicle();
    assert!(v.take(Kind::Gear, -1.0, 0).unwrap().is_none());
    assert!((value(&mut v, Kind::Speed, 3.6, 1) + 1.0).abs() < 1e-9);
    // A vehicle that signs its speed already.
    assert!((value(&mut v, Kind::Speed, -3.6, 2) + 1.0).abs() < 1e-9);
    v.take(Kind::Gear, 1.0, 3).unwrap();
    assert!((value(&mut v, Kind::Speed, 3.6, 4) - 1.0).abs() < 1e-9);
    v.take(Kind::Gear, -1.0, 5).unwrap();
    v.gear_lost();
    assert!((value(&mut v, Kind::Speed, 3.6, 6) - 1.0).abs() < 1e-9);
}

#[test]
fn refuses_what_no_vehicle_does() {
    let mut v = vehicle();
    for raw in [400.0, -400.0, f64::NAN, f64::INFINITY] {
        assert!(v.take(Kind::Speed, raw, 0).is_err(), "{raw}");
        assert!(v.take(Kind::YawRate, raw, 0).is_err(), "{raw}");
    }
}

#[test]
fn learns_the_yaw_bias_only_at_a_standstill() {
    let mut v = vehicle();
    value(&mut v, Kind::Speed, 50.0, 0);
    for i in 1..100 {
        value(&mut v, Kind::YawRate, 1.0, i * S / 10);
    }
    assert_eq!(v.yaw_bias(), 0.0);
    value(&mut v, Kind::Speed, 0.0, 10 * S);
    value(&mut v, Kind::YawRate, 2.0, 10 * S + S / 2); // still rocking
    assert_eq!(v.yaw_bias(), 0.0);
    for i in 0..50 {
        value(&mut v, Kind::YawRate, 1.0, 11 * S + i * S / 10);
    }
    let one_degree = std::f64::consts::PI / 180.0;
    assert!((v.yaw_bias() - one_degree).abs() < 1e-9);
    // A turntable.
    value(&mut v, Kind::YawRate, 30.0, 17 * S);
    assert!((v.yaw_bias() - one_degree).abs() < 1e-9);
    value(&mut v, Kind::Speed, 50.0, 18 * S);
    assert!((value(&mut v, Kind::YawRate, 11.0, 19 * S) - 10.0 * one_degree).abs() < 1e-9);
    // Without a speed, standing is not known.
    value(&mut v, Kind::Speed, 0.0, 20 * S);
    v.speed_lost();
    value(&mut v, Kind::YawRate, 2.0, 30 * S);
    assert!((v.yaw_bias() - one_degree).abs() < 1e-9);
}

// ---- options ----------------------------------------------------------------

fn refused(o: Options) -> String {
    Config::new(o).expect_err("accepted")
}

fn file(text: &str, mode: u32) -> tempfile::NamedTempFile {
    let mut f = tempfile::NamedTempFile::new().unwrap();
    f.write_all(text.as_bytes()).unwrap();
    f.as_file()
        .set_permissions(std::fs::Permissions::from_mode(mode))
        .unwrap();
    f
}

fn address(a: &str) -> Options {
    Options {
        address: Some(a.into()),
        ..Options::default()
    }
}

#[test]
fn plain_text_stays_on_this_machine() {
    Config::new(Options::default()).unwrap();
    for a in ["http://localhost:1", "http://127.1.2.3:1", "http://[::1]:1"] {
        Config::new(address(a)).unwrap_or_else(|e| panic!("{a}: {e}"));
    }
    for a in [
        "http://10.0.0.2:55555",
        "http://broker:55555",
        "http://127.0.0.1.example.com:1",
        "http://localhost.example.com:1",
    ] {
        assert!(refused(address(a)).contains("https"), "{a}");
    }
    assert!(refused(address("https://broker:55555")).contains("CA file"));
    for a in [
        "",
        "broker",
        "ftp://127.0.0.1:1",
        "http://127.0.0.1",
        "http://127.0.0.1:1/x",
    ] {
        refused(address(a));
    }
}

#[test]
fn a_token_must_be_private() {
    let with = |f: &tempfile::NamedTempFile| Options {
        token_file: Some(f.path().into()),
        ..Options::default()
    };
    let good = file("secret-token\n", 0o600);
    let c = Config::new(with(&good)).unwrap();
    let value = c.token().unwrap().unwrap();
    assert_eq!(value.to_str().unwrap(), "Bearer secret-token");
    assert!(!format!("{value:?} {c:?}").contains("secret-token"));
    for mode in [0o640, 0o604] {
        let e = refused(with(&file("secret-token", mode)));
        assert!(
            e.contains("group or others") && !e.contains("secret"),
            "{e}"
        );
    }
    refused(with(&file("  \n", 0o600)));
    refused(with(&file("two\nlines", 0o600)));
    refused(with(&file(&"x".repeat(70_000), 0o600)));
    refused(Options {
        token_file: Some("/dev/null".into()),
        ..Options::default()
    });
}

#[test]
fn refuses_unusable_options() {
    for scale in [0.0, f64::NAN, f64::INFINITY] {
        refused(Options {
            speed_scale: Some(scale),
            ..Options::default()
        });
    }
    let none = Some(String::new());
    refused(Options {
        speed_path: none.clone(),
        yaw_rate_path: none.clone(),
        ..Options::default()
    });
    Config::new(Options {
        yaw_rate_path: none,
        ..Options::default()
    })
    .unwrap();
}

// ---- a databroker -----------------------------------------------------------

#[derive(Clone)]
struct Broker {
    values: Arc<Mutex<HashMap<String, Option<f64>>>>,
    updates: broadcast::Sender<(String, f64)>,
    token: Arc<Mutex<Option<String>>>,
    mute: bool,
}

impl Broker {
    fn new(signals: &[(&str, Option<f64>)]) -> Self {
        Self {
            values: Arc::new(Mutex::new(
                signals.iter().map(|(p, v)| ((*p).into(), *v)).collect(),
            )),
            updates: broadcast::channel(1024).0,
            token: Arc::default(),
            mute: false,
        }
    }
    fn publish(&self, path: &str, v: f64) {
        self.values.lock().unwrap().insert(path.into(), Some(v));
        let _ = self.updates.send((path.into(), v));
    }
    fn subscribers(&self) -> usize {
        self.updates.receiver_count()
    }
}

fn response(path: &str, v: Option<f64>) -> SubscribeResponse {
    let value = v.map(|v| Value {
        typed_value: Some(TypedValue::Float(v as f32)),
    });
    SubscribeResponse {
        entries: HashMap::from([(path.to_owned(), Datapoint { value })]),
    }
}

#[tonic::async_trait]
impl Val for Broker {
    type SubscribeStream =
        Pin<Box<dyn Stream<Item = Result<SubscribeResponse, GrpcStatus>> + Send>>;

    async fn subscribe(
        &self,
        request: Request<SubscribeRequest>,
    ) -> Result<Response<Self::SubscribeStream>, GrpcStatus> {
        if self.mute {
            std::future::pending::<()>().await;
        }
        if let Some(want) = self.token.lock().unwrap().as_ref() {
            let given = request.metadata().get("authorization");
            if given.and_then(|v| v.to_str().ok()) != Some(&format!("Bearer {want}")) {
                return Err(GrpcStatus::unauthenticated("no"));
            }
        }
        let path = request.into_inner().signal_paths.remove(0);
        let updates = self.updates.subscribe();
        let Some(now) = self.values.lock().unwrap().get(&path).copied() else {
            return Err(GrpcStatus::not_found("no such signal"));
        };
        let first = tokio_stream::once(Ok(response(&path, now)));
        let rest = tokio_stream::wrappers::BroadcastStream::new(updates).filter_map(move |u| {
            let (p, v) = u.ok()?;
            (p == path).then(|| Ok(response(&p, Some(v))))
        });
        Ok(Response::new(Box::pin(first.chain(rest))))
    }
}

/// A served Broker. Dropping it cuts every connection.
struct Served {
    address: SocketAddr,
    stop: Option<oneshot::Sender<()>>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Served {
    fn new(broker: &Broker) -> Self {
        Self::at(broker, "127.0.0.1:0".parse().unwrap(), None)
    }
    fn at(
        broker: &Broker,
        address: SocketAddr,
        identity: Option<tonic::transport::Identity>,
    ) -> Self {
        let (stop, stopped) = oneshot::channel();
        let (bound, address_of) = std::sync::mpsc::channel();
        let broker = broker.clone();
        let thread = std::thread::spawn(move || {
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()
                .unwrap();
            rt.block_on(async {
                let listener = tokio::net::TcpListener::bind(address).await.unwrap();
                bound.send(listener.local_addr().unwrap()).unwrap();
                let incoming = tokio_stream::wrappers::TcpListenerStream::new(listener);
                let mut server = tonic::transport::Server::builder();
                if let Some(id) = identity {
                    let tls = tonic::transport::ServerTlsConfig::new().identity(id);
                    server = server.tls_config(tls).unwrap();
                }
                let serve = server
                    .add_service(ValServer::new(broker))
                    .serve_with_incoming(incoming);
                tokio::select! { _ = serve => {} _ = stopped => {} }
            });
        });
        Self {
            address: address_of.recv().unwrap(),
            stop: Some(stop),
            thread: Some(thread),
        }
    }
    fn options(&self) -> Options {
        address(&format!("http://{}", self.address))
    }
}

impl Drop for Served {
    fn drop(&mut self) {
        drop(self.stop.take());
        let _ = self.thread.take().unwrap().join();
    }
}

// ---- the source -------------------------------------------------------------

#[derive(Default)]
struct Taken(Mutex<Vec<Measurement>>);

impl Taken {
    unsafe extern "C" fn sink(user_data: *mut c_void, m: *const Measurement) {
        // SAFETY: user_data is a Taken that outlives the source's run.
        let (me, m) = unsafe { (&*user_data.cast::<Self>(), *m) };
        me.0.lock().unwrap().push(m);
    }
    fn of(&self, kind: u32) -> Vec<f64> {
        let all = self.0.lock().unwrap();
        all.iter()
            .filter(|m| m.kind == kind)
            .map(|m| m.value[0])
            .collect()
    }
    fn start(&self, s: &Source) -> bool {
        s.start(Self::sink, std::ptr::from_ref(self).cast_mut().cast())
    }
}

#[track_caller]
fn until(what: &str, mut done: impl FnMut() -> bool) {
    let end = Instant::now() + Duration::from_secs(10);
    while !done() {
        assert!(Instant::now() < end, "timed out: {what}");
        std::thread::sleep(Duration::from_millis(2));
    }
}

fn state(s: &Source, kind: Kind) -> u32 {
    s.status.states[kind as usize].load(std::sync::atomic::Ordering::Relaxed)
}

fn source(o: Options) -> Source {
    Source::new(Config::new(o).unwrap())
}

const ALL: [(&str, Option<f64>); 3] = [
    (DEFAULT_SPEED, Some(80.0)),
    (DEFAULT_YAW_RATE, Some(9.0)),
    (DEFAULT_GEAR, Some(1.0)),
];

fn ready(s: &Source, kinds: &[Kind]) {
    until("subscribed", || {
        kinds
            .iter()
            .all(|k| [State::Waiting as u32, State::Live as u32].contains(&state(s, *k)))
    });
}

#[test]
fn passes_on_new_values_but_not_retained_ones() {
    let broker = Broker::new(&ALL);
    let served = Served::new(&broker);
    let (s, got) = (source(served.options()), Taken::default());
    assert!(got.start(&s));
    ready(&s, &[Kind::Speed, Kind::YawRate, Kind::Gear]);
    broker.publish(DEFAULT_SPEED, 36.0);
    broker.publish(DEFAULT_YAW_RATE, 0.0);
    until("both", || got.0.lock().unwrap().len() == 2);
    assert!((got.of(MEAS_SPEED)[0] - 10.0).abs() < 1e-5);
    assert_eq!(got.of(MEAS_YAW_RATE), [0.0]);
    s.stop();
    assert_eq!(state(&s, Kind::Speed), State::Off as u32);
}

#[test]
fn a_vehicle_without_yaw_rate_or_gear_still_gives_speed() {
    let broker = Broker::new(&ALL[..1]);
    let served = Served::new(&broker);
    let (s, got) = (source(served.options()), Taken::default());
    assert!(got.start(&s));
    ready(&s, &[Kind::Speed]);
    until("yaw missing", || {
        state(&s, Kind::YawRate) == State::Missing as u32
    });
    broker.publish(DEFAULT_SPEED, 36.0);
    until("speed", || got.of(MEAS_SPEED).len() == 1);
    assert_eq!(state(&s, Kind::Gear), State::Missing as u32);
    assert_eq!(state(&s, Kind::Speed), State::Live as u32);
    s.stop();
}

#[test]
fn a_vehicle_with_only_yaw_rate_gives_that() {
    let broker = Broker::new(&ALL[1..2]);
    let served = Served::new(&broker);
    let (s, got) = (source(served.options()), Taken::default());
    assert!(got.start(&s));
    ready(&s, &[Kind::YawRate]);
    broker.publish(DEFAULT_YAW_RATE, 10.0);
    until("yaw", || got.of(MEAS_YAW_RATE).len() == 1);
    s.stop();
}

#[test]
fn the_retained_gear_counts() {
    let broker = Broker::new(&[(DEFAULT_SPEED, None), (DEFAULT_GEAR, Some(-1.0))]);
    let served = Served::new(&broker);
    let (s, got) = (source(served.options()), Taken::default());
    assert!(got.start(&s));
    ready(&s, &[Kind::Speed]);
    until("gear", || state(&s, Kind::Gear) == State::Live as u32);
    broker.publish(DEFAULT_SPEED, 3.6);
    until("speed", || got.of(MEAS_SPEED).len() == 1);
    assert!((got.of(MEAS_SPEED)[0] + 1.0).abs() < 1e-5);
    s.stop();
}

#[test]
fn comes_back_after_the_databroker_does() {
    let broker = Broker::new(&ALL);
    let served = Served::new(&broker);
    let address = served.address;
    let options = served.options();
    drop(served);
    let (s, got) = (source(options), Taken::default());
    assert!(got.start(&s)); // nobody there yet
    std::thread::sleep(Duration::from_millis(100));
    assert_eq!(state(&s, Kind::Speed), State::Connecting as u32);
    for round in 1..=2 {
        let served = Served::at(&broker, address, None);
        ready(&s, &[Kind::Speed]);
        broker.publish(DEFAULT_SPEED, 36.0);
        until("speed", || got.of(MEAS_SPEED).len() == round);
        drop(served);
        until("lost", || {
            state(&s, Kind::Speed) == State::Connecting as u32
        });
    }
    s.stop();
}

#[test]
fn limits_the_rate_and_keeps_the_last_value() {
    let broker = Broker::new(&ALL);
    let served = Served::new(&broker);
    let (s, got) = (source(served.options()), Taken::default());
    assert!(got.start(&s));
    ready(&s, &[Kind::Speed]);
    let begin = Instant::now();
    for i in (0..200).rev() {
        broker.publish(DEFAULT_SPEED, f64::from(i) * 0.36);
        std::thread::sleep(Duration::from_millis(1));
    }
    until("the stop", || got.of(MEAS_SPEED).last() == Some(&0.0));
    let most = begin.elapsed().as_millis() / 20 + 2;
    let n = got.of(MEAS_SPEED).len() as u128;
    assert!(n > 3 && n <= most, "{n} of at most {most}");
    s.stop();
}

#[test]
fn drops_nonsense_and_carries_on() {
    let broker = Broker::new(&ALL);
    let served = Served::new(&broker);
    let (s, got) = (source(served.options()), Taken::default());
    assert!(got.start(&s));
    ready(&s, &[Kind::Speed]);
    broker.publish(DEFAULT_SPEED, f64::NAN);
    broker.publish(DEFAULT_SPEED, 9999.0);
    broker.publish(DEFAULT_SPEED, 36.0);
    until("speed", || got.of(MEAS_SPEED).len() == 1);
    assert_eq!(
        s.status.rejected.load(std::sync::atomic::Ordering::Relaxed),
        1
    );
    s.stop();
}

#[test]
fn stops_at_once_and_is_quiet_after() {
    let broker = Broker::new(&ALL);
    let served = Served::new(&broker);
    let (s, got) = (source(served.options()), Taken::default());
    for _ in 0..3 {
        assert!(got.start(&s));
        assert!(!got.start(&s)); // one service at a time
        ready(&s, &[Kind::Speed]);
        broker.publish(DEFAULT_SPEED, 36.0);
        broker.publish(DEFAULT_SPEED, 72.0);
        let begin = Instant::now();
        s.stop();
        assert!(begin.elapsed() < Duration::from_millis(500));
        let n = got.0.lock().unwrap().len();
        broker.publish(DEFAULT_SPEED, 1.0);
        std::thread::sleep(Duration::from_millis(60));
        assert_eq!(got.0.lock().unwrap().len(), n);
    }
    s.stop(); // again: nothing to do

    // Nor does a databroker that never answers hold it up.
    let mut mute = Broker::new(&ALL);
    mute.mute = true;
    let served = Served::new(&mute);
    let s = source(served.options());
    assert!(got.start(&s));
    std::thread::sleep(Duration::from_millis(100));
    let begin = Instant::now();
    s.stop();
    assert!(begin.elapsed() < Duration::from_millis(500));
}

#[test]
fn sends_the_token() {
    let broker = Broker::new(&ALL);
    *broker.token.lock().unwrap() = Some("right".into());
    let served = Served::new(&broker);
    for (token, want) in [("right", State::Waiting), ("wrong", State::Denied)] {
        let f = file(token, 0o600);
        let mut o = served.options();
        o.token_file = Some(f.path().into());
        let (s, got) = (source(o), Taken::default());
        assert!(got.start(&s));
        until(token, || state(&s, Kind::Speed) == want as u32);
        s.stop();
    }
}

#[test]
fn checks_the_databrokers_certificate() {
    let made = || rcgen::generate_simple_self_signed(["localhost".into()]).unwrap();
    let (ours, other) = (made(), made());
    let identity =
        tonic::transport::Identity::from_pem(ours.cert.pem(), ours.signing_key.serialize_pem());
    let broker = Broker::new(&ALL);
    let served = Served::at(&broker, "127.0.0.1:0".parse().unwrap(), Some(identity));
    let run = |pem: String| {
        let ca = file(&pem, 0o644);
        let mut o = address(&format!("https://localhost:{}", served.address.port()));
        o.ca_file = Some(ca.path().into());
        source(o)
    };
    let got = Taken::default();
    let s = run(ours.cert.pem());
    assert!(got.start(&s));
    ready(&s, &[Kind::Speed]);
    s.stop();
    let s = run(other.cert.pem());
    assert!(got.start(&s));
    std::thread::sleep(Duration::from_millis(800));
    assert_eq!(state(&s, Kind::Speed), State::Connecting as u32);
    s.stop();
    assert_eq!(broker.subscribers(), 0);
}

// ---- the C API --------------------------------------------------------------

type Registered = (CString, SourceOps, usize);
static REGISTERED: Mutex<Vec<Registered>> = Mutex::new(Vec::new());

unsafe extern "C" fn registrar(
    key: *const c_char,
    ops: *const SourceOps,
    user_data: *mut c_void,
) -> c_int {
    // SAFETY: called by register_with alone, with valid arguments.
    let (key, ops) = unsafe { (CStr::from_ptr(key).to_owned(), &*ops) };
    let copy = SourceOps {
        struct_size: ops.struct_size,
        start: ops.start,
        stop: ops.stop,
    };
    REGISTERED
        .lock()
        .unwrap()
        .push((key, copy, user_data as usize));
    1
}

#[test]
fn registers_and_runs_through_c() {
    let broker = Broker::new(&ALL);
    let served = Served::new(&broker);
    let config = Config::new(served.options()).unwrap();
    assert_eq!(
        crate::ffi::register_with(registrar, config),
        crate::IHS_VSS_OK
    );
    let (key, ops, user_data) = REGISTERED.lock().unwrap().pop().unwrap();
    assert_eq!(key.as_c_str(), c"vss.kuksa");
    let got = Taken::default();
    let status = || {
        let mut st: crate::IhsVssLocationStatus = unsafe { std::mem::zeroed() };
        st.struct_size = size_of_val(&st);
        // SAFETY: st is valid and says how large it is.
        let rc = unsafe { crate::ihs_vss_location_status(std::ptr::null(), &mut st) };
        assert_eq!(rc, crate::IHS_VSS_OK);
        st
    };
    assert_eq!(status().running, 0);
    let ud = user_data as *mut c_void;
    // SAFETY: as the location service does it.
    unsafe {
        assert_eq!((ops.start)(ud, None, std::ptr::null_mut()), 0);
        let sink = std::ptr::from_ref(&got).cast_mut().cast();
        assert_eq!((ops.start)(ud, Some(Taken::sink), sink), 1);
    }
    until("subscribed", || {
        status().speed_state == crate::IHS_VSS_SIGNAL_WAITING
    });
    broker.publish(DEFAULT_SPEED, 36.0);
    until("speed", || status().speed_samples == 1);
    assert_eq!(status().running, 1);
    // SAFETY: as the location service does it.
    unsafe { (ops.stop)(ud) };
    assert_eq!(status().running, 0);
}

#[test]
fn c_calls_refuse_bad_arguments() {
    use crate::{ihs_vss_location_last_error, ihs_vss_location_register, ihs_vss_location_status};
    let error = || {
        // SAFETY: never NULL, valid until the next call.
        unsafe { CStr::from_ptr(ihs_vss_location_last_error()) }
            .to_str()
            .unwrap()
            .to_owned()
    };
    // SAFETY: the structs are valid for the sizes they give.
    unsafe {
        // No shell in this process.
        assert_eq!(
            ihs_vss_location_register(std::ptr::null()),
            crate::IHS_VSS_ERR_UNSUPPORTED
        );
        let mut o: crate::IhsVssLocationOptions = std::mem::zeroed();
        assert_eq!(ihs_vss_location_register(&o), crate::IHS_VSS_ERR_INVALID);
        o.struct_size = size_of_val(&o);
        o.address = c"http://10.0.0.1:55555".as_ptr();
        assert_eq!(ihs_vss_location_register(&o), crate::IHS_VSS_ERR_INVALID);
        assert!(error().contains("https"), "{}", error());
        o.address = c"\xff".as_ptr();
        assert_eq!(ihs_vss_location_register(&o), crate::IHS_VSS_ERR_INVALID);
        let mut st: crate::IhsVssLocationStatus = std::mem::zeroed();
        st.struct_size = size_of_val(&st);
        assert_eq!(
            ihs_vss_location_status(c"nobody".as_ptr(), &mut st),
            crate::IHS_VSS_ERR_INVALID
        );
        assert_eq!(
            ihs_vss_location_status(std::ptr::null(), std::ptr::null_mut()),
            crate::IHS_VSS_ERR_INVALID
        );
    }
}
