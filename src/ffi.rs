// SPDX-FileCopyrightText: 2026 Toyota Connected North America
// SPDX-License-Identifier: Apache-2.0

//! The C API. Functions may be called from any thread; none of them panics or
//! waits for the databroker.

use std::cell::RefCell;
use std::collections::HashMap;
use std::ffi::{c_char, c_int, c_void, CStr, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::Ordering::Relaxed;
use std::sync::{Mutex, PoisonError};

use crate::config::{Config, Options, DEFAULT_KEY};
use crate::ihs::{register_source, SinkFn, SourceOps};
use crate::log;
use crate::signal::Kind;
use crate::source::Source;

/// The source is registered.
pub const IHS_VSS_OK: i32 = 0;
/// An option is not usable; see ihs_vss_location_last_error().
pub const IHS_VSS_ERR_INVALID: i32 = -1;
/// The process has no ivi-homescreen location service to register with.
pub const IHS_VSS_ERR_UNSUPPORTED: i32 = -2;
/// Something failed inside the library.
pub const IHS_VSS_ERR_INTERNAL: i32 = -3;

/// Not subscribed to: no path, or no service runs the source.
pub const IHS_VSS_SIGNAL_OFF: u32 = 0;
/// No databroker yet, or lost and being tried again.
pub const IHS_VSS_SIGNAL_CONNECTING: u32 = 1;
/// Subscribed; nothing new has come yet.
pub const IHS_VSS_SIGNAL_WAITING: u32 = 2;
/// Values are arriving.
pub const IHS_VSS_SIGNAL_LIVE: u32 = 3;
/// The databroker does not know the signal. Tried again once a minute.
pub const IHS_VSS_SIGNAL_MISSING: u32 = 4;
/// The token is missing, or the databroker refuses it.
pub const IHS_VSS_SIGNAL_DENIED: u32 = 5;

/// How to reach the databroker and what to read. Zero it, set struct_size,
/// then what differs from the defaults. Strings are UTF-8 and copied. Fields
/// are only ever appended.
#[repr(C)]
pub struct IhsVssLocationOptions {
    /// sizeof(IhsVssLocationOptions).
    pub struct_size: usize,
    /// The source key to register under. NULL: "vss.kuksa".
    pub key: *const c_char,
    /// http://host:port or https://host:port. NULL: http://127.0.0.1:55555.
    /// http only for this machine.
    pub address: *const c_char,
    /// A file holding the access token; NULL for none. Must not be open to its
    /// group or others. Read again for each subscription.
    pub token_file: *const c_char,
    /// The PEM certificate https is checked against. Needed for https.
    pub ca_file: *const c_char,
    /// The speed signal. NULL: Vehicle.Speed. "": none.
    pub speed_path: *const c_char,
    /// The yaw rate signal. NULL: Vehicle.AngularVelocity.Yaw. "": none.
    pub yaw_rate_path: *const c_char,
    /// The gear signal, below 0 in reverse. NULL:
    /// Vehicle.Powertrain.Transmission.CurrentGear. "": none.
    pub gear_path: *const c_char,
    /// To m/s. 0: from km/h, as VSS has it.
    pub speed_scale: f64,
    /// To rad/s, left turns positive. 0: from degrees/s, left positive, as VSS
    /// has it. Use a negative scale for a vehicle that counts right turns
    /// positive.
    pub yaw_rate_scale: f64,
}

/// What the source is doing, for diagnostics. Fields are only ever appended.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct IhsVssLocationStatus {
    /// sizeof(IhsVssLocationStatus); set by the caller.
    pub struct_size: usize,
    /// 1 while a location service runs the source.
    pub running: u32,
    /// IHS_VSS_SIGNAL_* for each signal.
    pub speed_state: u32,
    pub yaw_rate_state: u32,
    pub gear_state: u32,
    /// Measurements given to the service.
    pub speed_samples: u64,
    pub yaw_rate_samples: u64,
    /// Values dropped because no vehicle moves like that.
    pub rejected: u64,
    /// The yaw sensor's reading at a standstill, rad/s, taken off each value.
    pub yaw_rate_bias: f64,
}

thread_local! {
    static LAST_ERROR: RefCell<CString> = RefCell::default();
}

/// Registered sources by key. Never freed: the service keeps pointers to them
/// and cannot be told to let go.
static SOURCES: Mutex<Option<HashMap<String, &'static Source>>> = Mutex::new(None);

fn fail(code: i32, message: &str) -> i32 {
    LAST_ERROR
        .with_borrow_mut(|e| *e = CString::new(message.replace('\0', " ")).unwrap_or_default());
    code
}

/// # Safety
/// p is NULL or a NUL-terminated string.
unsafe fn text(p: *const c_char, what: &str) -> Result<Option<String>, String> {
    if p.is_null() {
        return Ok(None);
    }
    // SAFETY: the caller's promise.
    match unsafe { CStr::from_ptr(p) }.to_str() {
        Ok(s) => Ok(Some(s.to_owned())),
        Err(_) => Err(format!("the {what} is not UTF-8")),
    }
}

/// # Safety
/// o's strings are NULL or NUL-terminated.
unsafe fn read_options(o: &IhsVssLocationOptions) -> Result<Options, String> {
    // SAFETY: the caller's promise, for each string.
    unsafe {
        Ok(Options {
            key: text(o.key, "key")?,
            address: text(o.address, "address")?,
            token_file: text(o.token_file, "token file")?.map(Into::into),
            ca_file: text(o.ca_file, "CA file")?.map(Into::into),
            speed_path: text(o.speed_path, "speed path")?,
            yaw_rate_path: text(o.yaw_rate_path, "yaw rate path")?,
            gear_path: text(o.gear_path, "gear path")?,
            speed_scale: Some(o.speed_scale).filter(|s| *s != 0.0),
            yaw_rate_scale: Some(o.yaw_rate_scale).filter(|s| *s != 0.0),
        })
    }
}

/// Registers the source with ivi-homescreen's location service. Do this before
/// starting a service that names its key. options may be NULL for the defaults.
///
/// Returns IHS_VSS_OK without waiting for the databroker, which may come and go
/// later. Registering a key again replaces it for services started from then
/// on. One service at a time can run a source; register a second key for a
/// second service.
///
/// # Safety
/// options is NULL or points to struct_size readable bytes whose strings are
/// NULL or NUL-terminated.
#[no_mangle]
pub unsafe extern "C" fn ihs_vss_location_register(options: *const IhsVssLocationOptions) -> i32 {
    let done = catch_unwind(AssertUnwindSafe(|| {
        let given = if options.is_null() {
            Options::default()
        } else {
            // SAFETY: at least struct_size is readable.
            let size = unsafe { std::ptr::addr_of!((*options).struct_size).read() };
            if size < size_of::<IhsVssLocationOptions>() {
                return fail(IHS_VSS_ERR_INVALID, "struct_size is too small");
            }
            // SAFETY: struct_size covers all of this version's fields.
            match unsafe { read_options(&*options) } {
                Ok(o) => o,
                Err(e) => return fail(IHS_VSS_ERR_INVALID, &e),
            }
        };
        let config = match Config::new(given) {
            Ok(c) => c,
            Err(e) => return fail(IHS_VSS_ERR_INVALID, &e),
        };
        let Some(register) = register_source() else {
            return fail(
                IHS_VSS_ERR_UNSUPPORTED,
                "no ivi-homescreen location service",
            );
        };
        register_with(register, config)
    }));
    done.unwrap_or_else(|_| fail(IHS_VSS_ERR_INTERNAL, "internal error"))
}

pub(crate) fn register_with(register: crate::ihs::RegisterFn, config: Config) -> i32 {
    let key = config.key.clone();
    let Ok(c_key) = CString::new(key.as_str()) else {
        return fail(IHS_VSS_ERR_INVALID, "the key holds a NUL");
    };
    let source: &'static Source = Box::leak(Box::new(Source::new(config)));
    let ops = SourceOps {
        struct_size: size_of::<SourceOps>(),
        start,
        stop,
    };
    let mut sources = SOURCES.lock().unwrap_or_else(PoisonError::into_inner);
    // SAFETY: the service copies key and ops; source lives forever.
    let ok = unsafe {
        register(
            c_key.as_ptr(),
            &ops,
            std::ptr::from_ref(source).cast_mut().cast(),
        )
    };
    if ok != 1 {
        return fail(
            IHS_VSS_ERR_INTERNAL,
            "the location service refused the source",
        );
    }
    sources.get_or_insert_default().insert(key, source);
    IHS_VSS_OK
}

unsafe extern "C" fn start(
    user_data: *mut c_void,
    sink: Option<SinkFn>,
    sink_user_data: *mut c_void,
) -> c_int {
    let Some(sink) = sink else { return 0 };
    // SAFETY: user_data is the leaked Source it was registered with.
    let source = unsafe { &*user_data.cast::<Source>() };
    let started = catch_unwind(AssertUnwindSafe(|| source.start(sink, sink_user_data)));
    c_int::from(started.unwrap_or(false))
}

unsafe extern "C" fn stop(user_data: *mut c_void) {
    // SAFETY: user_data is the leaked Source it was registered with.
    let source = unsafe { &*user_data.cast::<Source>() };
    if catch_unwind(AssertUnwindSafe(|| source.stop())).is_err() {
        log!("internal error while stopping");
    }
}

/// Copies the state of the source last registered under key (NULL:
/// "vss.kuksa") to out, at most out->struct_size bytes. Returns IHS_VSS_OK, or
/// IHS_VSS_ERR_INVALID for a key that is not registered.
///
/// # Safety
/// key is NULL or NUL-terminated; out points to out->struct_size writable
/// bytes.
#[no_mangle]
pub unsafe extern "C" fn ihs_vss_location_status(
    key: *const c_char,
    out: *mut IhsVssLocationStatus,
) -> i32 {
    if out.is_null() {
        return fail(IHS_VSS_ERR_INVALID, "out is NULL");
    }
    let done = catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: the caller's promise.
        let key = match unsafe { text(key, "key") } {
            Ok(k) => k.unwrap_or_else(|| DEFAULT_KEY.into()),
            Err(e) => return fail(IHS_VSS_ERR_INVALID, &e),
        };
        let sources = SOURCES.lock().unwrap_or_else(PoisonError::into_inner);
        let Some(source) = sources.as_ref().and_then(|s| s.get(&key)) else {
            return fail(IHS_VSS_ERR_INVALID, "no source has that key");
        };
        let s = &source.status;
        let state = |k: Kind| s.states[k as usize].load(Relaxed);
        // SAFETY: at least struct_size is readable.
        let size = unsafe { std::ptr::addr_of!((*out).struct_size).read() };
        let full = IhsVssLocationStatus {
            struct_size: size,
            running: u32::from(s.running.load(Relaxed)),
            speed_state: state(Kind::Speed),
            yaw_rate_state: state(Kind::YawRate),
            gear_state: state(Kind::Gear),
            speed_samples: s.samples[Kind::Speed as usize].load(Relaxed),
            yaw_rate_samples: s.samples[Kind::YawRate as usize].load(Relaxed),
            rejected: s.rejected.load(Relaxed),
            yaw_rate_bias: f64::from_bits(s.yaw_bias.load(Relaxed)),
        };
        if size < size_of::<usize>() {
            return fail(IHS_VSS_ERR_INVALID, "struct_size is too small");
        }
        // SAFETY: both sides hold at least the smaller of the two sizes.
        unsafe {
            std::ptr::copy_nonoverlapping(
                std::ptr::from_ref(&full).cast::<u8>(),
                out.cast::<u8>(),
                size.min(size_of::<IhsVssLocationStatus>()),
            );
        }
        IHS_VSS_OK
    }));
    done.unwrap_or_else(|_| fail(IHS_VSS_ERR_INTERNAL, "internal error"))
}

/// Why the last call on this thread failed. Valid until the next call on this
/// thread; never NULL.
#[no_mangle]
pub extern "C" fn ihs_vss_location_last_error() -> *const c_char {
    LAST_ERROR.with_borrow(|e| e.as_ptr())
}
