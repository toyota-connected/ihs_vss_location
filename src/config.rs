// SPDX-FileCopyrightText: 2026 Toyota Connected North America
// SPDX-License-Identifier: Apache-2.0

//! Options, checked once when the source is registered.

use std::fs::File;
use std::io::Read;
use std::net::IpAddr;
use std::os::unix::fs::{MetadataExt, OpenOptionsExt};
use std::path::{Path, PathBuf};
use std::time::Duration;

use tonic::metadata::{Ascii, MetadataValue};
use tonic::transport::{Certificate, ClientTlsConfig, Endpoint, Uri};

use crate::signal::Kind;

pub const DEFAULT_KEY: &str = "vss.kuksa";
pub const DEFAULT_ADDRESS: &str = "http://127.0.0.1:55555";
pub const DEFAULT_SPEED: &str = "Vehicle.Speed";
pub const DEFAULT_YAW_RATE: &str = "Vehicle.AngularVelocity.Yaw";
pub const DEFAULT_GEAR: &str = "Vehicle.Powertrain.Transmission.CurrentGear";

const MAX_FILE: u64 = 64 * 1024;

/// What the caller gave; None for the default.
#[derive(Debug, Default, Clone)]
pub struct Options {
    pub key: Option<String>,
    pub address: Option<String>,
    pub token_file: Option<PathBuf>,
    pub ca_file: Option<PathBuf>,
    /// Empty: not subscribed to.
    pub speed_path: Option<String>,
    pub yaw_rate_path: Option<String>,
    pub gear_path: Option<String>,
    pub speed_scale: Option<f64>,
    pub yaw_rate_scale: Option<f64>,
}

#[derive(Debug)]
pub struct Config {
    pub key: String,
    pub endpoint: Endpoint,
    token_file: Option<PathBuf>,
    paths: [String; 3],
    pub speed_scale: f64,
    pub yaw_rate_scale: f64,
}

impl Config {
    pub fn new(o: Options) -> Result<Self, String> {
        let key = o.key.unwrap_or_else(|| DEFAULT_KEY.into());
        if key.is_empty() {
            return Err("the source key is empty".into());
        }
        let path = |given: Option<String>, default: &str| given.unwrap_or_else(|| default.into());
        let paths = [
            path(o.speed_path, DEFAULT_SPEED),
            path(o.yaw_rate_path, DEFAULT_YAW_RATE),
            path(o.gear_path, DEFAULT_GEAR),
        ];
        if paths[0].is_empty() && paths[1].is_empty() {
            return Err("neither a speed nor a yaw rate signal is named".into());
        }
        let scale = |given: Option<f64>, default: f64, name: &str| match given {
            None => Ok(default),
            Some(s) if s.is_finite() && s != 0.0 => Ok(s),
            Some(_) => Err(format!("the {name} scale is not a usable number")),
        };
        let address = o.address.unwrap_or_else(|| DEFAULT_ADDRESS.into());
        let config = Self {
            key,
            endpoint: endpoint(&address, o.ca_file.as_deref())?,
            token_file: o.token_file,
            paths,
            // VSS: km/h and degrees/s.
            speed_scale: scale(o.speed_scale, 1.0 / 3.6, "speed")?,
            yaw_rate_scale: scale(o.yaw_rate_scale, std::f64::consts::PI / 180.0, "yaw rate")?,
        };
        config.token()?;
        Ok(config)
    }

    /// The signal's path, or None when it is not wanted.
    pub fn path(&self, kind: Kind) -> Option<&str> {
        Some(self.paths[kind as usize].as_str()).filter(|p| !p.is_empty())
    }

    /// The authorization header, read anew each time so that a renewed token
    /// is picked up.
    pub fn token(&self) -> Result<Option<MetadataValue<Ascii>>, String> {
        let Some(path) = &self.token_file else {
            return Ok(None);
        };
        let token = read_file(path, "token file", true)?;
        let mut value: MetadataValue<Ascii> = format!("Bearer {}", token.trim())
            .parse()
            .map_err(|_| "the token file does not hold a token".to_string())?;
        if token.trim().is_empty() {
            return Err("the token file is empty".into());
        }
        value.set_sensitive(true); // keeps it out of debug output
        Ok(Some(value))
    }
}

fn read_file(path: &Path, what: &str, secret: bool) -> Result<String, String> {
    let fail = |e: std::io::Error| format!("the {what} cannot be read: {}", e.kind());
    // Nonblocking, so that a FIFO in its place cannot hold up the caller.
    let file = File::options()
        .read(true)
        .custom_flags(libc::O_NONBLOCK | libc::O_CLOEXEC)
        .open(path)
        .map_err(fail)?;
    let meta = file.metadata().map_err(fail)?;
    if !meta.is_file() {
        return Err(format!("the {what} is not a regular file"));
    }
    if secret && meta.mode() & 0o077 != 0 {
        return Err(format!("the {what} is open to its group or others"));
    }
    let mut text = String::new();
    file.take(MAX_FILE + 1)
        .read_to_string(&mut text)
        .map_err(fail)?;
    if text.len() as u64 > MAX_FILE {
        return Err(format!("the {what} is too large"));
    }
    Ok(text)
}

fn endpoint(address: &str, ca_file: Option<&Path>) -> Result<Endpoint, String> {
    let bad = || "the address is not http://host:port or https://host:port".to_string();
    let uri: Uri = address.parse().map_err(|_| bad())?;
    let host = uri.host().ok_or_else(bad)?;
    let tls = match uri.scheme_str() {
        Some("https") => true,
        Some("http") => false,
        _ => return Err(bad()),
    };
    if uri.port_u16().is_none() || !uri.path().trim_matches('/').is_empty() {
        return Err(bad());
    }
    if !tls && !is_loopback(host) {
        return Err("a databroker on another machine needs https".into());
    }
    let mut endpoint = Endpoint::from(uri)
        .connect_timeout(Duration::from_secs(3))
        .http2_keep_alive_interval(Duration::from_secs(10))
        .keep_alive_timeout(Duration::from_secs(5))
        .keep_alive_while_idle(true)
        .tcp_nodelay(true);
    if tls {
        let ca = ca_file.ok_or("https needs a CA file")?;
        let pem = read_file(ca, "CA file", false)?;
        if !pem.contains("-----BEGIN CERTIFICATE-----") {
            return Err("the CA file holds no PEM certificate".into());
        }
        endpoint = endpoint
            .tls_config(ClientTlsConfig::new().ca_certificate(Certificate::from_pem(pem)))
            .map_err(|_| "the CA file cannot be used".to_string())?;
    } else if ca_file.is_some() {
        return Err("a CA file is given but the address is not https".into());
    }
    Ok(endpoint)
}

/// An address that is loopback by itself. A name other than localhost could
/// resolve to anywhere.
fn is_loopback(host: &str) -> bool {
    host.eq_ignore_ascii_case("localhost")
        || host
            .trim_start_matches('[')
            .trim_end_matches(']')
            .parse::<IpAddr>()
            .is_ok_and(|ip| ip.is_loopback())
}
