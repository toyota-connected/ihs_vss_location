// SPDX-FileCopyrightText: 2026 Toyota Connected North America
// SPDX-License-Identifier: Apache-2.0

import 'dart:ffi';

import 'package:ihs_vss_location/ihs_vss_location.dart';
import 'package:ihs_vss_location/src/bindings.dart';
import 'package:test/test.dart';

void main() {
  test('the structs have the header\'s 64-bit layout', () {
    expect(sizeOf<VssOptions>(), 80);
    expect(sizeOf<VssStatus>(), 56);
  }, skip: sizeOf<Pointer>() != 8);

  test('without a shell, registering says it is unsupported', () {
    expect(
      VssLocation.register,
      throwsA(
        isA<VssLocationException>().having(
          (e) => e.isUnsupported,
          'isUnsupported',
          true,
        ),
      ),
    );
    expect(VssLocation.status(), isNull);
  });

  test('the reason for a refusal comes through', () {
    expect(
      () => VssLocation.register(address: 'http://10.0.0.1:55555'),
      throwsA(
        isA<VssLocationException>()
            .having((e) => e.message, 'message', contains('https'))
            .having((e) => e.isUnsupported, 'isUnsupported', false),
      ),
    );
    expect(() => VssLocation.register(speedScale: 0), throwsArgumentError);
  });
}
