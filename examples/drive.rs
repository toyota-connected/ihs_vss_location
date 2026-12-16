// SPDX-FileCopyrightText: 2026 Toyota Connected North America
// SPDX-License-Identifier: Apache-2.0

//! A simulated drive through a real databroker and a real libihs_shared: how
//! far is the fused position from the truth, with and without this source?
//!
//!   drive <libihs_shared.so> <none|speed|both> [http://127.0.0.1:55555 [noise seed]]
//!
//! Stands 4 s, drives off, turns left at 6 deg/s from 20 s on, and has no GNSS
//! from 30 s to 40 s. Runs in real time, 50 s. The yaw sensor reads 0.5 deg/s
//! too much. With "speed", only the speed is published.

use std::ffi::{c_char, c_int, c_void, CString};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use tonic::client::Grpc;
use tonic::codegen::http::uri::PathAndQuery;
use tonic::transport::Endpoint;
use tonic::Request;
use tonic_prost::ProstCodec;

#[derive(Clone, PartialEq, prost::Message)]
struct SignalId {
    #[prost(string, tag = "2")]
    path: String,
}
#[derive(Clone, PartialEq, prost::Message)]
struct Value {
    #[prost(float, optional, tag = "17")]
    float: Option<f32>,
}
#[derive(Clone, PartialEq, prost::Message)]
struct Datapoint {
    #[prost(message, optional, tag = "2")]
    value: Option<Value>,
}
#[derive(Clone, PartialEq, prost::Message)]
struct Publish {
    #[prost(message, optional, tag = "1")]
    signal_id: Option<SignalId>,
    #[prost(message, optional, tag = "2")]
    data_point: Option<Datapoint>,
}
#[derive(Clone, PartialEq, prost::Message)]
struct Published {}

#[repr(C)]
struct Measurement {
    struct_size: usize,
    kind: u32,
    t: u64,
    count: u32,
    value: [f64; 6],
    variance: [f64; 6],
    flags: u32,
}
type Sink = unsafe extern "C" fn(*mut c_void, *const Measurement);
#[repr(C)]
struct Ops {
    struct_size: usize,
    start: unsafe extern "C" fn(*mut c_void, Sink, *mut c_void) -> c_int,
    stop: unsafe extern "C" fn(*mut c_void),
}
#[repr(C)]
struct Start {
    struct_size: usize,
    source: u32,
    source_config: *const c_char,
    keys: *const *const c_char,
    key_count: usize,
    filter: *const c_char,
    filter_config: *const c_char,
}
#[repr(C)]
#[derive(Default)]
struct Position {
    lat: f64,
    lon: f64,
    bearing: f64,
    speed: f64,
    mode: i32,
    has_bearing: i32,
    t: u64,
    sigma_e: f64,
    sigma_n: f64,
    sigma_v: f64,
}

static GNSS: Mutex<Option<(Sink, usize)>> = Mutex::new(None);
unsafe extern "C" fn gnss_start(_: *mut c_void, sink: Sink, ud: *mut c_void) -> c_int {
    *GNSS.lock().unwrap() = Some((sink, ud as usize));
    1
}
unsafe extern "C" fn gnss_stop(_: *mut c_void) {
    *GNSS.lock().unwrap() = None;
}

fn monotonic_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: ts is valid.
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
    ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64
}

/// splitmix64 and Box-Muller: the same noise every run.
struct Noise(u64);
impl Noise {
    fn uniform(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }
    fn gaussian(&mut self) -> f64 {
        let r = (-2.0 * (1.0 - self.uniform()).ln()).sqrt();
        r * (std::f64::consts::TAU * self.uniform()).cos()
    }
}

const LAT: f64 = 37.0;
const LON: f64 = -122.0;
const M_LAT: f64 = 111_320.0;

fn speed_at(t: f64) -> f64 {
    ((t - 4.0) * 2.0).clamp(0.0, 12.0)
}
fn yaw_at(t: f64) -> f64 {
    if t < 20.0 {
        0.0
    } else {
        6f64.to_radians()
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();
    let [_, lib, mode, rest @ ..] = args.as_slice() else {
        return Err(
            "usage: drive <libihs_shared.so> <none|speed|both> [address [noise seed]]".into(),
        );
    };
    let address = rest
        .first()
        .map_or("http://127.0.0.1:55555", |a| a.as_str());
    let m_lon = M_LAT * LAT.to_radians().cos();

    // SAFETY: loads the named library and calls it as ihs/location.h says.
    let (latest, service, stop) = unsafe {
        let lib = CString::new(lib.as_str())?;
        let h = libc::dlopen(lib.as_ptr(), libc::RTLD_NOW | libc::RTLD_GLOBAL);
        if h.is_null() {
            return Err("cannot load libihs_shared".into());
        }
        let sym = |n: &std::ffi::CStr| {
            let p = libc::dlsym(h, n.as_ptr());
            assert!(!p.is_null(), "{n:?} is missing");
            p
        };
        let register: unsafe extern "C" fn(*const c_char, *const Ops, *mut c_void) -> c_int =
            std::mem::transmute(sym(c"ihs_location_register_source"));
        let start: unsafe extern "C" fn(*const Start) -> *mut c_void =
            std::mem::transmute(sym(c"ihs_location_start_options"));
        let latest: unsafe extern "C" fn(*mut c_void, *mut Position, usize) -> c_int =
            std::mem::transmute(sym(c"ihs_location_latest2"));
        let stop: unsafe extern "C" fn(*mut c_void) =
            std::mem::transmute(sym(c"ihs_location_stop"));
        let ops = Ops {
            struct_size: size_of::<Ops>(),
            start: gnss_start,
            stop: gnss_stop,
        };
        assert_eq!(
            register(c"gnss.sim".as_ptr(), &ops, std::ptr::null_mut()),
            1
        );

        let a = CString::new(address)?;
        let mut o: ihs_vss_location::IhsVssLocationOptions = std::mem::zeroed();
        o.struct_size = size_of_val(&o);
        o.address = a.as_ptr();
        assert_eq!(ihs_vss_location::ihs_vss_location_register(&o), 0);

        let keys = [c"gnss.sim".as_ptr(), c"vss.kuksa".as_ptr()];
        let service = start(&Start {
            struct_size: size_of::<Start>(),
            source: 4,
            source_config: std::ptr::null(),
            keys: keys.as_ptr(),
            key_count: if mode == "none" { 1 } else { 2 },
            filter: c"kalman.ctrv".as_ptr(),
            filter_config: std::ptr::null(),
        });
        assert!(!service.is_null());
        (latest, service, stop)
    };

    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()?;
    let mut broker = rt.block_on(async {
        Ok::<_, tonic::transport::Error>(Grpc::new(
            Endpoint::from_shared(address.to_owned())?.connect().await?,
        ))
    })?;
    let mut publish = |path: &str, v: f64| {
        let request = Request::new(Publish {
            signal_id: Some(SignalId { path: path.into() }),
            data_point: Some(Datapoint {
                value: Some(Value {
                    float: Some(v as f32),
                }),
            }),
        });
        rt.block_on(async {
            broker.ready().await.map_err(|e| e.to_string())?;
            let path = PathAndQuery::from_static("/kuksa.val.v2.VAL/PublishValue");
            let codec: ProstCodec<Publish, Published> = ProstCodec::default();
            broker
                .unary(request, path, codec)
                .await
                .map_err(|e| e.to_string())
        })
    };

    let mut noise = Noise(rest.get(1).map_or(Ok(7), |s| s.parse())?);
    let (mut e, mut n, mut psi) = (0.0, 0.0, 135f64.to_radians());
    let (mut sum, mut count) = ([0.0; 2], [0u32; 2]);
    let (mut worst, mut sigma) = (0.0f64, 0.0);
    const DT: f64 = 0.05;
    let begin = Instant::now();
    for i in 0..1000 {
        let t = f64::from(i) * DT;
        std::thread::sleep(Duration::from_secs_f64(t).saturating_sub(begin.elapsed()));
        let gap = (30.0..40.0).contains(&t);
        if i % 20 == 0 && !gap {
            let m = Measurement {
                struct_size: size_of::<Measurement>(),
                kind: 0,
                t: monotonic_ns(),
                count: 2,
                value: [
                    LAT + (n + 3.0 * noise.gaussian()) / M_LAT,
                    LON + (e + 3.0 * noise.gaussian()) / m_lon,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                ],
                variance: [9.0, 9.0, -1.0, -1.0, -1.0, -1.0],
                flags: 0,
            };
            // Then the speed and the course, as the service does for gpsd.
            let speed = Measurement {
                struct_size: size_of::<Measurement>(),
                kind: 2,
                t: m.t,
                count: 1,
                value: [
                    (speed_at(t) + 0.1 * noise.gaussian()).max(0.0),
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                ],
                variance: [0.04, -1.0, -1.0, -1.0, -1.0, -1.0],
                flags: 0,
            };
            let track = 90.0 - psi.to_degrees() + noise.gaussian();
            let course = Measurement {
                struct_size: size_of::<Measurement>(),
                kind: 3,
                t: m.t,
                count: 1,
                value: [track.rem_euclid(360.0), 0.0, 0.0, 0.0, 0.0, 0.0],
                variance: [-1.0; 6],
                flags: 0,
            };
            if let Some((sink, ud)) = *GNSS.lock().unwrap() {
                // SAFETY: the service runs until after this loop.
                unsafe {
                    sink(ud as *mut c_void, &m);
                    sink(ud as *mut c_void, &speed);
                    sink(ud as *mut c_void, &course);
                }
            }
        }
        if mode != "none" {
            publish(
                "Vehicle.Speed",
                (speed_at(t) * 3.6 * (1.0 + 0.002 * noise.gaussian())).max(0.0),
            )?;
        }
        if mode == "both" {
            let w = yaw_at(t).to_degrees() + 0.5 + 0.2 * noise.gaussian();
            publish("Vehicle.AngularVelocity.Yaw", w)?;
        }
        let mut p = Position::default();
        // SAFETY: p is valid for its size.
        if unsafe { latest(service, &mut p, size_of::<Position>()) } == 1 {
            let d = ((p.lat - LAT) * M_LAT - n).hypot((p.lon - LON) * m_lon - e);
            if (20.0..30.0).contains(&t) {
                sum[0] += d * d;
                count[0] += 1;
            } else if gap {
                sum[1] += d * d;
                count[1] += 1;
                worst = worst.max(d);
                sigma = p.sigma_e.max(p.sigma_n);
            }
        }
        let (v, w) = (speed_at(t), yaw_at(t));
        e += v * DT * (psi + w * DT / 2.0).cos();
        n += v * DT * (psi + w * DT / 2.0).sin();
        psi += w * DT;
    }
    let rms = |i: usize| (sum[i] / f64::from(count[i].max(1))).sqrt();
    // SAFETY: st is valid and says how large it is.
    let st = unsafe {
        let mut st: ihs_vss_location::IhsVssLocationStatus = std::mem::zeroed();
        st.struct_size = size_of_val(&st);
        ihs_vss_location::ihs_vss_location_status(std::ptr::null(), &mut st);
        stop(service);
        st
    };
    println!(
        "{mode:5}: turn {:.1} m rms; 10 s gap in the turn {:.1} m rms, {worst:.1} m worst, 1-sigma {sigma:.0} m at its end; \
         states speed {} yaw {} gear {}; samples {} and {}; bias {:.2} deg/s",
        rms(0), rms(1), st.speed_state, st.yaw_rate_state, st.gear_state,
        st.speed_samples, st.yaw_rate_samples, st.yaw_rate_bias.to_degrees()
    );
    Ok(())
}
