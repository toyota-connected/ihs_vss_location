// SPDX-FileCopyrightText: 2026 Toyota Connected North America
// SPDX-License-Identifier: Apache-2.0

//! The slice of `ihs/location.h` this library uses, resolved at run time from
//! the shell's process, so nothing of the shell is needed to build.

use std::ffi::{c_char, c_int, c_void};
use std::mem::transmute;

pub const MEAS_SPEED: u32 = 2;
pub const MEAS_YAW_RATE: u32 = 4;

/// `IhsMeasurement`.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Measurement {
    pub struct_size: usize,
    pub kind: u32,
    pub t_monotonic_ns: u64,
    pub value_count: u32,
    pub value: [f64; 6],
    pub variance: [f64; 6],
    pub flags: u32,
}

impl Measurement {
    pub fn scalar(kind: u32, t_monotonic_ns: u64, value: f64, variance: f64) -> Self {
        Self {
            struct_size: size_of::<Self>(),
            kind,
            t_monotonic_ns,
            value_count: 1,
            value: [value, 0.0, 0.0, 0.0, 0.0, 0.0],
            variance: [variance, -1.0, -1.0, -1.0, -1.0, -1.0],
            flags: 0,
        }
    }
}

/// `IhsMeasSink`.
pub type SinkFn = unsafe extern "C" fn(*mut c_void, *const Measurement);

/// `IhsLocationSourceOps`.
#[repr(C)]
pub struct SourceOps {
    pub struct_size: usize,
    pub start: unsafe extern "C" fn(*mut c_void, Option<SinkFn>, *mut c_void) -> c_int,
    pub stop: unsafe extern "C" fn(*mut c_void),
}

pub type RegisterFn = unsafe extern "C" fn(*const c_char, *const SourceOps, *mut c_void) -> c_int;

/// `ihs_location_register_source` in the process, or None in a shell without
/// the location service.
pub fn register_source() -> Option<RegisterFn> {
    const NAME: &std::ffi::CStr = c"ihs_location_register_source";
    // SAFETY: plain dlopen/dlsym calls on constant strings. RTLD_NOLOAD finds
    // the shell's copy and never loads a second one. The handle is kept: the
    // library lives as long as the process.
    unsafe {
        let mut sym = libc::dlsym(libc::RTLD_DEFAULT, NAME.as_ptr());
        if sym.is_null() {
            let lib = libc::dlopen(
                c"libihs_shared.so.1".as_ptr(),
                libc::RTLD_NOW | libc::RTLD_NOLOAD,
            );
            if lib.is_null() {
                return None;
            }
            sym = libc::dlsym(lib, NAME.as_ptr());
        }
        if sym.is_null() {
            None
        } else {
            Some(transmute::<*mut c_void, RegisterFn>(sym))
        }
    }
}

/// CLOCK_MONOTONIC, the clock measurements are stamped on.
pub fn monotonic_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: ts is a valid timespec; CLOCK_MONOTONIC always exists on Linux.
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
    #[allow(clippy::unnecessary_cast)] // narrower on 32-bit targets
    let (s, ns) = (ts.tv_sec as u64, ts.tv_nsec as u64);
    s * 1_000_000_000 + ns
}

// The 64-bit layout of ihs/location.h.
#[cfg(target_pointer_width = "64")]
const _: () = {
    assert!(size_of::<Measurement>() == 136);
    assert!(std::mem::offset_of!(Measurement, t_monotonic_ns) == 16);
    assert!(std::mem::offset_of!(Measurement, value) == 32);
    assert!(std::mem::offset_of!(Measurement, variance) == 80);
    assert!(std::mem::offset_of!(Measurement, flags) == 128);
    assert!(size_of::<SourceOps>() == 24);
};
