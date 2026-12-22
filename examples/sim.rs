// SPDX-FileCopyrightText: 2026 Toyota Connected North America
// SPDX-License-Identifier: Apache-2.0

//! A simulated vehicle for the example app, or any other: it drives a track
//! in a loop, in real time, and reports what a car would.
//!
//!   sim [--track FILE] [--gpsd 127.0.0.1:2947] [--broker http://127.0.0.1:55555]
//!       [--seed N] [--gnss-sigma 1.5]
//!
//! - GNSS as gpsd does: TPV reports once a second to every client on the gpsd
//!   port, 1.5 m 1-sigma by default, an automotive dual-band receiver.  None
//!   during the track's outage, as in a tunnel.
//! - Vehicle.Speed and Vehicle.AngularVelocity.Yaw to the databroker, 20 times
//!   a second.  The yaw sensor reads 0.5 deg/s too much, as in drive.rs; the
//!   source learns that at the track's stop, where the car stands each lap.
//!
//! The track is the example app's assets/track.json under cargo run, and
//! --track otherwise: points in meters east and
//! north of an origin, joined by a closed Catmull-Rom spline, the road's
//! width, a speed, where
//! the outage starts and how long it lasts, and where the car stops and for
//! how long.  The car keeps to the middle of the right-hand lane.  GNSS and the vehicle
//! signals come from one clock, so they cannot drift apart.

use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use tonic::client::Grpc;
use tonic::codegen::http::uri::PathAndQuery;
use tonic::transport::{Channel, Endpoint};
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

const M_LAT: f64 = 111_320.0;
const YAW_BIAS_DEG: f64 = 0.5;
const DT: f64 = 0.05;
/// From a standstill to the track's speed.
const ACCEL: f64 = 2.0;

/// The track, sampled every [`Track::STEP`] meters along the spline.
struct Track {
    origin: (f64, f64),
    /// Right of the centerline to the middle of the right-hand lane.
    lane: f64,
    speed: f64,
    outage: (f64, f64),
    /// Meters along the track, and seconds standing.
    stop: Option<(f64, f64)>,
    /// East, north, heading (rad, counterclockwise from east).
    samples: Vec<(f64, f64, f64)>,
}

impl Track {
    const STEP: f64 = 0.25;

    /// The numbers after `"key":`, up to the value's end.  The file is ours,
    /// so this is all the JSON the sim needs.
    fn numbers(text: &str, key: &str) -> Result<Vec<f64>, String> {
        let at = text
            .find(&format!("\"{key}\""))
            .ok_or(format!("track: no \"{key}\""))?;
        let rest = &text[at + key.len() + 2..];
        let rest = rest.trim_start().trim_start_matches(':').trim_start();
        let end = if rest.starts_with('[') || rest.starts_with('{') {
            let close = if rest.starts_with('[') { '[' } else { '{' };
            let (mut depth, mut end) = (0i32, rest.len());
            for (i, c) in rest.char_indices() {
                if c == close {
                    depth += 1;
                } else if c == if close == '[' { ']' } else { '}' } {
                    depth -= 1;
                    if depth == 0 {
                        end = i;
                        break;
                    }
                }
            }
            end
        } else {
            rest.find([',', '}', '\n']).unwrap_or(rest.len())
        };
        rest[..end]
            .split(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-' || c == 'e'))
            .filter(|s| !s.is_empty())
            .map(|s| s.parse().map_err(|e| format!("track: {key}: {s}: {e}")))
            .collect()
    }

    fn load(path: &str) -> Result<Track, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
        let origin = Self::numbers(&text, "origin")?;
        let speed = Self::numbers(&text, "speed_mps")?;
        let width = Self::numbers(&text, "road_width_m")?;
        let start = Self::numbers(&text, "start_m")?;
        let seconds = Self::numbers(&text, "seconds")?;
        let flat = Self::numbers(&text, "points")?;
        let stop = match (Self::numbers(&text, "at_m"), Self::numbers(&text, "wait_s")) {
            (Ok(at), Ok(wait)) if at.len() == 1 && wait.len() == 1 => Some((at[0], wait[0])),
            _ => None,
        };
        if origin.len() != 2
            || speed.len() != 1
            || width.len() != 1
            || flat.len() < 8
            || flat.len() % 2 != 0
        {
            return Err(format!("{path}: not a track"));
        }
        let points: Vec<(f64, f64)> = flat.chunks(2).map(|p| (p[0], p[1])).collect();

        // A closed uniform Catmull-Rom spline through the
        // points, sampled finely, then resampled at an even step.
        let n = points.len();
        let mut dense = Vec::new();
        for i in 0..n {
            let p0 = points[(i + n - 1) % n];
            let p1 = points[i];
            let p2 = points[(i + 1) % n];
            let p3 = points[(i + 2) % n];
            for k in 0..64 {
                let t = f64::from(k) / 64.0;
                let (t2, t3) = (t * t, t * t * t);
                let f = |a: f64, b: f64, c: f64, d: f64| {
                    0.5 * (2.0 * b
                        + (c - a) * t
                        + (2.0 * a - 5.0 * b + 4.0 * c - d) * t2
                        + (3.0 * b - a - 3.0 * c + d) * t3)
                };
                dense.push((f(p0.0, p1.0, p2.0, p3.0), f(p0.1, p1.1, p2.1, p3.1)));
            }
        }
        dense.push(dense[0]);
        let mut even = vec![dense[0]];
        let mut carried = 0.0;
        for w in dense.windows(2) {
            let (a, b) = (w[0], w[1]);
            let len = (b.0 - a.0).hypot(b.1 - a.1);
            let mut at = Self::STEP - carried;
            while at <= len {
                let f = at / len;
                even.push((a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f));
                at += Self::STEP;
            }
            carried = len - (at - Self::STEP);
        }
        let m = even.len();
        let samples = (0..m)
            .map(|i| {
                let (a, b) = (even[(i + m - 1) % m], even[(i + 1) % m]);
                (even[i].0, even[i].1, (b.1 - a.1).atan2(b.0 - a.0))
            })
            .collect();
        Ok(Track {
            origin: (origin[0], origin[1]),
            lane: width[0] / 4.0,
            speed: speed[0],
            outage: (start[0], start[0] + seconds[0] * speed[0]),
            stop,
            samples,
        })
    }

    fn length(&self) -> f64 {
        self.samples.len() as f64 * Self::STEP
    }

    /// East, north, heading and yaw rate per meter at distance `s`, in the
    /// middle of the right-hand lane.
    fn at(&self, s: f64) -> (f64, f64, f64, f64) {
        let m = self.samples.len();
        let i = (s.rem_euclid(self.length()) / Self::STEP) as usize % m;
        let (e, n, h) = self.samples[i];
        let ahead = self.samples[(i + 1) % m].2;
        let mut dh = ahead - h;
        if dh > std::f64::consts::PI {
            dh -= std::f64::consts::TAU;
        } else if dh < -std::f64::consts::PI {
            dh += std::f64::consts::TAU;
        }
        // Right of the heading (counterclockwise from east) is (sin, -cos).
        (
            e + self.lane * h.sin(),
            n - self.lane * h.cos(),
            h,
            dh / Self::STEP,
        )
    }

    fn in_outage(&self, s: f64) -> bool {
        let s = s.rem_euclid(self.length());
        (self.outage.0..self.outage.1).contains(&s)
    }
}

/// gpsd clients.  Each gets the VERSION banner, then every report.
type Clients = Arc<Mutex<Vec<TcpStream>>>;

fn serve_gpsd(listener: TcpListener, clients: Clients) {
    for stream in listener.incoming().flatten() {
        let mut stream = stream;
        let _ = stream.set_nodelay(true);
        let banner = concat!(
            r#"{"class":"VERSION","release":"3.25","rev":"ihs_vss_location sim","#,
            r#""proto_major":3,"proto_minor":15}"#,
            "\n"
        );
        if stream.write_all(banner.as_bytes()).is_err() {
            continue;
        }
        // The client's ?WATCH is read and dropped: everyone gets everything.
        if let Ok(mut reader) = stream.try_clone() {
            std::thread::spawn(move || {
                let mut buf = [0u8; 512];
                while matches!(reader.read(&mut buf), Ok(n) if n > 0) {}
            });
        }
        clients.lock().unwrap().push(stream);
    }
}

fn broadcast(clients: &Clients, line: &str) {
    clients
        .lock()
        .unwrap()
        .retain_mut(|c| c.write_all(line.as_bytes()).is_ok());
}

struct Broker {
    rt: tokio::runtime::Runtime,
    address: String,
    grpc: Option<Grpc<Channel>>,
    warned: bool,
}

impl Broker {
    /// Publishes, connecting first if need be.  A databroker that is not there
    /// yet costs the vehicle signals, not the GNSS.
    fn publish(&mut self, values: &[(&str, f64)]) {
        if self.grpc.is_none() {
            let address = self.address.clone();
            let connected = self.rt.block_on(async move {
                Endpoint::from_shared(address)?
                    .connect_timeout(Duration::from_millis(200))
                    .connect()
                    .await
            });
            match connected {
                Ok(c) => {
                    eprintln!("sim: databroker at {}", self.address);
                    self.grpc = Some(Grpc::new(c));
                    self.warned = false;
                }
                Err(e) => {
                    if !self.warned {
                        eprintln!("sim: no databroker at {}: {e}", self.address);
                        self.warned = true;
                    }
                    return;
                }
            }
        }
        let grpc = self.grpc.as_mut().unwrap();
        let failed = self.rt.block_on(async {
            for (path, v) in values {
                let request = Request::new(Publish {
                    signal_id: Some(SignalId {
                        path: (*path).into(),
                    }),
                    data_point: Some(Datapoint {
                        value: Some(Value {
                            float: Some(*v as f32),
                        }),
                    }),
                });
                grpc.ready().await.map_err(|e| e.to_string())?;
                let codec: ProstCodec<Publish, Published> = ProstCodec::default();
                let path = PathAndQuery::from_static("/kuksa.val.v2.VAL/PublishValue");
                grpc.unary(request, path, codec)
                    .await
                    .map_err(|e| e.to_string())?;
            }
            Ok::<_, String>(())
        });
        if let Err(e) = failed {
            eprintln!("sim: publish failed, reconnecting: {e}");
            self.grpc = None;
        }
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // cargo run sets CARGO_MANIFEST_DIR; read it now, not at build time, so
    // the binary carries no build path.  Elsewhere --track is needed.
    let mut track_path = std::env::var("CARGO_MANIFEST_DIR")
        .map(|dir| format!("{dir}/dart/ihs_vss_location/example/assets/track.json"))
        .ok();
    let mut gpsd = "127.0.0.1:2947".to_owned();
    let mut address = "http://127.0.0.1:55555".to_owned();
    let mut seed = 7u64;
    let mut gnss_sigma = 1.5f64;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut value = || args.next().ok_or(format!("{a} needs a value"));
        match a.as_str() {
            "--track" => track_path = Some(value()?),
            "--gpsd" => gpsd = value()?,
            "--broker" => address = value()?,
            "--seed" => seed = value()?.parse()?,
            "--gnss-sigma" => gnss_sigma = value()?.parse()?,
            _ => {
                return Err(
                    "usage: sim [--track FILE] [--gpsd HOST:PORT] [--broker URL] [--seed N] [--gnss-sigma M]".into(),
                )
            }
        }
    }

    let track_path = track_path.ok_or("--track FILE is needed outside cargo run")?;
    let track = Track::load(&track_path)?;
    let (lat0, lon0) = track.origin;
    let m_lon = M_LAT * lat0.to_radians().cos();
    eprintln!(
        "sim: {track_path}: {:.0} m at {:.0} km/h, {:.0} s a lap; no GNSS from {:.0} m to {:.0} m",
        track.length(),
        track.speed * 3.6,
        track.length() / track.speed,
        track.outage.0,
        track.outage.1
    );

    let clients: Clients = Arc::default();
    let listener = TcpListener::bind(&gpsd).map_err(|e| format!("gpsd port {gpsd}: {e}"))?;
    eprintln!("sim: gpsd on {gpsd}");
    {
        let clients = clients.clone();
        std::thread::spawn(move || serve_gpsd(listener, clients));
    }
    let mut broker = Broker {
        rt: tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()?,
        address,
        grpc: None,
        warned: false,
    };

    let mut noise = Noise(seed);
    let (mut s, mut v) = (0.0f64, 0.0f64);
    // Seconds left standing at the stop, and whether it was left this lap.
    let (mut standing, mut left) = (0.0f64, false);
    let mut lap = 0u64;
    let begin = Instant::now();
    for i in 0u64.. {
        let t = i as f64 * DT;
        std::thread::sleep(Duration::from_secs_f64(t).saturating_sub(begin.elapsed()));
        let (e, n, heading, per_m) = track.at(s);
        // The lane is longer than the centerline in a left turn and shorter
        // in a right one; the car's own speed and turn rate are the lane's.
        let stretch = 1.0 + track.lane * per_m;
        let yaw = v * per_m / stretch;

        if i % 20 == 0 {
            let line = if track.in_outage(s) {
                // What gpsd sends with no fix: mode 1 and no position.
                r#"{"class":"TPV","device":"sim","mode":1}"#.to_owned() + "\n"
            } else {
                let lat = lat0 + (n + gnss_sigma * noise.gaussian()) / M_LAT;
                let lon = lon0 + (e + gnss_sigma * noise.gaussian()) / m_lon;
                let track_deg = (90.0 - heading.to_degrees() + noise.gaussian()).rem_euclid(360.0);
                let speed = (v + 0.1 * noise.gaussian()).max(0.0);
                format!(
                    concat!(
                        r#"{{"class":"TPV","device":"sim","mode":3,"lat":{:.8},"lon":{:.8},"#,
                        r#""track":{:.1},"speed":{:.2},"epx":{:.1},"epy":{:.1},"eph":{:.1}}}"#,
                        "\n"
                    ),
                    lat,
                    lon,
                    track_deg,
                    speed,
                    gnss_sigma,
                    gnss_sigma,
                    gnss_sigma * std::f64::consts::SQRT_2
                )
            };
            broadcast(&clients, &line);
        }

        broker.publish(&[
            (
                "Vehicle.Speed",
                (v * 3.6 * (1.0 + 0.002 * noise.gaussian())).max(0.0),
            ),
            (
                "Vehicle.AngularVelocity.Yaw",
                yaw.to_degrees() + YAW_BIAS_DEG + 0.2 * noise.gaussian(),
            ),
        ]);

        if standing > 0.0 {
            standing -= DT;
            left = standing <= 0.0;
        } else {
            v = (v + ACCEL * DT).min(track.speed);
            if let Some((at, wait)) = track.stop {
                // Braking for the stop line, at the same rate.
                let ahead = (at - s).rem_euclid(track.length());
                if left && ahead > 1.0 {
                    left = false;
                }
                if !left {
                    v = v.min((2.0 * ACCEL * ahead).sqrt());
                    if ahead < 0.3 {
                        v = 0.0;
                        standing = wait;
                    }
                }
            }
            s += v * DT / stretch;
        }
        let done = (s / track.length()) as u64;
        if done > lap {
            lap = done;
            eprintln!(
                "sim: lap {lap}, {} gpsd client(s)",
                clients.lock().unwrap().len()
            );
        }
    }
    Ok(())
}
