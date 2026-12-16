// SPDX-FileCopyrightText: 2026 Toyota Connected North America
// SPDX-License-Identifier: Apache-2.0

//! From what the databroker sends to what the filter takes. No I/O here.

use std::time::Duration;

use crate::ihs::{Measurement, MEAS_SPEED, MEAS_YAW_RATE};
use crate::kuksa::{value::TypedValue, Datapoint};

/// Faster than any road vehicle or turn: such a value is a fault.
const MAX_SPEED_MPS: f64 = 100.0;
const MAX_YAW_RATE: f64 = 2.0; // rad/s

// 1-sigma: a floor for resolution and delay, and a share for scale error
// (tire wear, sensor gain).
const SPEED_SIGMA_FLOOR: f64 = 0.15; // m/s
const YAW_SIGMA_FLOOR: f64 = 0.01; // rad/s
const SCALE_SIGMA: f64 = 0.02;

/// Slower than this is standing.
const STANDING_SPEED: f64 = 0.05; // m/s
/// Standing for this long before the yaw sensor's reading counts as its bias.
const STANDING: Duration = Duration::from_secs(1);
/// A larger reading at a standstill is a turntable or a ferry, not a bias.
const MAX_BIAS: f64 = 0.05; // rad/s, about 3 deg/s
/// Share of each new reading in the bias once it has settled.
const BIAS_GAIN: f64 = 0.02;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Speed,
    YawRate,
    Gear,
}

pub const KINDS: [Kind; 3] = [Kind::Speed, Kind::YawRate, Kind::Gear];

/// The number in a datapoint, whatever numeric type the databroker gives it.
pub fn number(d: &Datapoint) -> Option<f64> {
    let v = match d.value.as_ref()?.typed_value.as_ref()? {
        TypedValue::Int32(v) => f64::from(*v),
        TypedValue::Int64(v) => *v as f64,
        TypedValue::Uint32(v) => f64::from(*v),
        TypedValue::Uint64(v) => *v as f64,
        TypedValue::Float(v) => f64::from(*v),
        TypedValue::Double(v) => *v,
    };
    v.is_finite().then_some(v)
}

/// What the signals say together: the gear signs the speed, and standing still
/// shows the yaw sensor's bias.
#[derive(Debug)]
pub struct Vehicle {
    speed_scale: f64,
    yaw_scale: f64,
    reverse: bool,
    standing_since_ns: Option<u64>,
    bias: f64,
    bias_readings: u32,
}

impl Vehicle {
    pub fn new(speed_scale: f64, yaw_scale: f64) -> Self {
        Self {
            speed_scale,
            yaw_scale,
            reverse: false,
            standing_since_ns: None,
            bias: 0.0,
            bias_readings: 0,
        }
    }

    pub fn yaw_bias(&self) -> f64 {
        self.bias
    }

    /// The speed signal is gone: whether the vehicle stands is not known.
    pub fn speed_lost(&mut self) {
        self.standing_since_ns = None;
    }

    /// The gear signal is gone: take the speed as it comes.
    pub fn gear_lost(&mut self) {
        self.reverse = false;
    }

    /// Err for a value no vehicle has. Ok(None) when there is nothing to send.
    pub fn take(&mut self, kind: Kind, raw: f64, t_ns: u64) -> Result<Option<Measurement>, ()> {
        match kind {
            Kind::Gear => {
                self.reverse = raw < 0.0;
                Ok(None)
            }
            Kind::Speed => {
                let mut v = raw * self.speed_scale;
                if !v.is_finite() || v.abs() > MAX_SPEED_MPS {
                    return Err(());
                }
                if self.reverse {
                    v = -v.abs();
                }
                if v.abs() < STANDING_SPEED {
                    self.standing_since_ns.get_or_insert(t_ns);
                } else {
                    self.standing_since_ns = None;
                }
                Ok(Some(Measurement::scalar(
                    MEAS_SPEED,
                    t_ns,
                    v,
                    variance(SPEED_SIGMA_FLOOR, v),
                )))
            }
            Kind::YawRate => {
                let w = raw * self.yaw_scale;
                if !w.is_finite() || w.abs() > MAX_YAW_RATE {
                    return Err(());
                }
                self.learn_bias(w, t_ns);
                let w = w - self.bias;
                Ok(Some(Measurement::scalar(
                    MEAS_YAW_RATE,
                    t_ns,
                    w,
                    variance(YAW_SIGMA_FLOOR, w),
                )))
            }
        }
    }

    fn learn_bias(&mut self, w: f64, t_ns: u64) {
        let standing = self
            .standing_since_ns
            .is_some_and(|s| t_ns.saturating_sub(s) >= STANDING.as_nanos() as u64);
        if !standing || w.abs() > MAX_BIAS {
            return;
        }
        // The plain mean at first, then a slow follower.
        self.bias_readings = self.bias_readings.saturating_add(1);
        let gain = (1.0 / f64::from(self.bias_readings)).max(BIAS_GAIN);
        self.bias += gain * (w - self.bias);
    }
}

fn variance(floor: f64, value: f64) -> f64 {
    let scale = SCALE_SIGMA * value;
    floor * floor + scale * scale
}
