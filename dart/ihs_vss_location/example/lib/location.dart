// SPDX-FileCopyrightText: 2026 Toyota Connected North America
// SPDX-License-Identifier: Apache-2.0

// ivi-homescreen's location service, ihs/location.h, from the shell's own
// libihs_shared: the calls this example uses.

import 'dart:ffi';

import 'package:ffi/ffi.dart';

final class _Position extends Struct {
  @Double()
  external double latitude;
  @Double()
  external double longitude;
  @Double()
  external double bearingDeg;
  @Double()
  external double speedMps;
  @Int32()
  external int mode;
  @Int32()
  external int hasBearing;
  @Uint64()
  external int tMonotonicNs;
  @Double()
  external double sigmaE;
  @Double()
  external double sigmaN;
  @Double()
  external double sigmaV;
}

final class _StartOptions extends Struct {
  @Size()
  external int structSize;
  @Uint32()
  external int source;
  external Pointer<Utf8> sourceConfig;
  external Pointer<Pointer<Utf8>> sourceKeys;
  @Size()
  external int sourceKeyCount;
  external Pointer<Utf8> filterKey;
  external Pointer<Utf8> filterConfig;
}

typedef _StartFn = Pointer<Void> Function(Pointer<_StartOptions>);
typedef _LatestC = Int32 Function(Pointer<Void>, Pointer<_Position>, Size);
typedef _LatestFn = int Function(Pointer<Void>, Pointer<_Position>, int);
typedef _GenerationC = Uint64 Function(Pointer<Void>);
typedef _GenerationFn = int Function(Pointer<Void>);
typedef _StopC = Void Function(Pointer<Void>);
typedef _StopFn = void Function(Pointer<Void>);

/// A position in degrees, with its 1-sigma error in meters when known.
class Fix {
  const Fix(this.latitude, this.longitude, this.sigma);
  final double latitude;
  final double longitude;
  final double? sigma;
}

class _Api {
  _Api(DynamicLibrary lib)
    : start = lib.lookupFunction<_StartFn, _StartFn>(
        'ihs_location_start_options',
      ),
      latest = lib.lookupFunction<_LatestC, _LatestFn>('ihs_location_latest2'),
      generation = lib.lookupFunction<_GenerationC, _GenerationFn>(
        'ihs_location_generation',
      ),
      stop = lib.lookupFunction<_StopC, _StopFn>('ihs_location_stop');

  final _StartFn start;
  final _LatestFn latest;
  final _GenerationFn generation;
  final _StopFn stop;

  static _Api? _instance;

  /// Null outside a shell with the location service (ABI 1.7).
  static _Api? get instance {
    if (_instance != null) return _instance;
    try {
      return _instance = _Api(DynamicLibrary.process());
    } on ArgumentError {
      return null;
    }
  }
}

/// One running location service.
class LocationService {
  LocationService._(this._api, this._handle);

  final _Api _api;
  Pointer<Void> _handle;
  final Pointer<_Position> _out = calloc<_Position>();

  /// Whether this process is a shell with the location service.
  static bool get available => _Api.instance != null;

  /// A service on gpsd at [gpsd] ("host:port", null for gpsd's own), with the
  /// registered sources [keys] and the filter [filter], null for none.
  static LocationService start({
    String? gpsd,
    List<String> keys = const [],
    String? filter,
  }) {
    final api = _Api.instance;
    if (api == null) {
      throw StateError('no location service in this process');
    }
    return using((arena) {
      Pointer<Utf8> text(String? s) =>
          s == null ? nullptr : s.toNativeUtf8(allocator: arena);
      final keyArray = arena<Pointer<Utf8>>(keys.isEmpty ? 1 : keys.length);
      for (var i = 0; i < keys.length; i++) {
        keyArray[i] = text(keys[i]);
      }
      final o = arena<_StartOptions>();
      o.ref
        ..structSize = sizeOf<_StartOptions>()
        ..source =
            0 // IHS_LOCATION_GPSD
        ..sourceConfig = text(gpsd)
        ..sourceKeys = keys.isEmpty ? nullptr : keyArray
        ..sourceKeyCount = keys.length
        ..filterKey = text(filter)
        ..filterConfig = nullptr;
      final handle = api.start(o);
      if (handle == nullptr) {
        throw StateError('the location service did not start');
      }
      return LocationService._(api, handle);
    });
  }

  /// Bumped on each new fix.
  int get generation => _api.generation(_handle);

  /// The latest fix; a filtered service predicts it for now.
  Fix? latest() {
    if (_api.latest(_handle, _out, sizeOf<_Position>()) != 1) return null;
    final p = _out.ref;
    final e = p.sigmaE, n = p.sigmaN;
    return Fix(
      p.latitude,
      p.longitude,
      e >= 0 && n >= 0 ? (e > n ? e : n) : null,
    );
  }

  void stop() {
    if (_handle == nullptr) return;
    _api.stop(_handle);
    _handle = nullptr;
    calloc.free(_out);
  }
}
