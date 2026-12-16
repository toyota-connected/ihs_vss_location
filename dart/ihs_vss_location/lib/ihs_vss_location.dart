// SPDX-FileCopyrightText: 2026 Toyota Connected North America
// SPDX-License-Identifier: Apache-2.0

/// A KUKSA databroker's vehicle speed and yaw rate, as a source for
/// ivi-homescreen's location service.
library;

import 'dart:ffi';

import 'package:ffi/ffi.dart';

import 'src/bindings.dart' as c;

/// Registration failed.
class VssLocationException implements Exception {
  VssLocationException(this.code, this.message);

  /// IHS_VSS_ERR_* of the C API.
  final int code;
  final String message;

  /// The app does not run in a shell with the location service.
  bool get isUnsupported => code == -2;

  @override
  String toString() => 'VssLocationException($code): $message';
}

/// Where a signal stands.
enum VssSignalState {
  /// Not subscribed to: turned off, or no service runs the source.
  off,

  /// No databroker yet, or lost and being tried again.
  connecting,

  /// Subscribed; nothing new has come yet.
  waiting,

  /// Values are arriving.
  live,

  /// The databroker does not know the signal.
  missing,

  /// The token is missing, or the databroker refuses it.
  denied,
}

/// What the source is doing, for diagnostics.
class VssLocationStatus {
  const VssLocationStatus({
    required this.running,
    required this.speed,
    required this.yawRate,
    required this.gear,
    required this.speedSamples,
    required this.yawRateSamples,
    required this.rejected,
    required this.yawRateBias,
  });

  /// Whether a location service runs the source.
  final bool running;
  final VssSignalState speed;
  final VssSignalState yawRate;
  final VssSignalState gear;

  /// Measurements given to the service.
  final int speedSamples;
  final int yawRateSamples;

  /// Values dropped because no vehicle moves like that.
  final int rejected;

  /// The yaw sensor's reading at a standstill, rad/s.
  final double yawRateBias;
}

abstract final class VssLocation {
  static const defaultKey = 'vss.kuksa';

  /// Registers the source under [key]. Do this before starting a location
  /// service that names it.
  ///
  /// Every signal is optional: one the databroker does not have is left out,
  /// and an empty path is not asked for. [address] is `http://` for this
  /// machine only, else `https://` with [caFile]. [tokenFile] must not be open
  /// to its group or others.
  ///
  /// The scales take a value to m/s and to rad/s with left turns positive;
  /// null is for VSS's own km/h and degrees/s.
  ///
  /// Returns without waiting for the databroker. Throws a
  /// [VssLocationException] when an option is not usable, or when there is no
  /// location service to register with.
  static void register({
    String key = defaultKey,
    String? address,
    String? tokenFile,
    String? caFile,
    String? speedPath,
    String? yawRatePath,
    String? gearPath,
    double? speedScale,
    double? yawRateScale,
  }) {
    if (speedScale == 0 || yawRateScale == 0) {
      throw ArgumentError('a scale of 0 leaves nothing');
    }
    using((arena) {
      Pointer<Utf8> text(String? s) =>
          s == null ? nullptr : s.toNativeUtf8(allocator: arena);
      final o = arena<c.VssOptions>();
      o.ref
        ..structSize = sizeOf<c.VssOptions>()
        ..key = text(key)
        ..address = text(address)
        ..tokenFile = text(tokenFile)
        ..caFile = text(caFile)
        ..speedPath = text(speedPath)
        ..yawRatePath = text(yawRatePath)
        ..gearPath = text(gearPath)
        ..speedScale = speedScale ?? 0
        ..yawRateScale = yawRateScale ?? 0;
      final rc = c.register(o);
      if (rc != 0) {
        throw VssLocationException(rc, c.lastError().toDartString());
      }
    });
  }

  /// The state of the source last registered under [key], or null when there
  /// is none.
  static VssLocationStatus? status([String key = defaultKey]) => using((arena) {
    final s = arena<c.VssStatus>();
    s.ref.structSize = sizeOf<c.VssStatus>();
    if (c.status(key.toNativeUtf8(allocator: arena), s) != 0) return null;
    VssSignalState state(int v) => v < VssSignalState.values.length
        ? VssSignalState.values[v]
        : VssSignalState.off;
    return VssLocationStatus(
      running: s.ref.running != 0,
      speed: state(s.ref.speedState),
      yawRate: state(s.ref.yawRateState),
      gear: state(s.ref.gearState),
      speedSamples: s.ref.speedSamples,
      yawRateSamples: s.ref.yawRateSamples,
      rejected: s.ref.rejected,
      yawRateBias: s.ref.yawRateBias,
    );
  });
}
