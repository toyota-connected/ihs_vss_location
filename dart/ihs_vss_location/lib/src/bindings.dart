// SPDX-FileCopyrightText: 2026 Toyota Connected North America
// SPDX-License-Identifier: Apache-2.0

// include/ihs_vss_location.h by hand: three functions and two structs.
@DefaultAsset('package:ihs_vss_location/src/bindings.dart')
library;

import 'dart:ffi';

import 'package:ffi/ffi.dart';

final class VssOptions extends Struct {
  @Size()
  external int structSize;
  external Pointer<Utf8> key;
  external Pointer<Utf8> address;
  external Pointer<Utf8> tokenFile;
  external Pointer<Utf8> caFile;
  external Pointer<Utf8> speedPath;
  external Pointer<Utf8> yawRatePath;
  external Pointer<Utf8> gearPath;
  @Double()
  external double speedScale;
  @Double()
  external double yawRateScale;
}

final class VssStatus extends Struct {
  @Size()
  external int structSize;
  @Uint32()
  external int running;
  @Uint32()
  external int speedState;
  @Uint32()
  external int yawRateState;
  @Uint32()
  external int gearState;
  @Uint64()
  external int speedSamples;
  @Uint64()
  external int yawRateSamples;
  @Uint64()
  external int rejected;
  @Double()
  external double yawRateBias;
}

@Native<Int32 Function(Pointer<VssOptions>)>(
  symbol: 'ihs_vss_location_register',
)
external int register(Pointer<VssOptions> options);

@Native<Int32 Function(Pointer<Utf8>, Pointer<VssStatus>)>(
  symbol: 'ihs_vss_location_status',
)
external int status(Pointer<Utf8> key, Pointer<VssStatus> out);

@Native<Pointer<Utf8> Function()>(symbol: 'ihs_vss_location_last_error')
external Pointer<Utf8> lastError();
