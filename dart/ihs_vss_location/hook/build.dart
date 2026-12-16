// SPDX-FileCopyrightText: 2026 Toyota Connected North America
// SPDX-License-Identifier: Apache-2.0

// Builds libihs_vss_location.so from the crate at the repository root with
// cargo and bundles it as this package's code asset.
//
// Hooks run with a filtered environment: PATH and HOME pass, most of CARGO_*
// does not. A cross build either has the Rust target installed and its linker
// named in a cargo config, or puts a `cargo` wrapper first on PATH.
//
// A library installed by the system is used instead with, in the app's pubspec:
//
//   hooks:
//     user_defines:
//       ihs_vss_location:
//         system_library: true

import 'dart:convert';
import 'dart:io';

import 'package:code_assets/code_assets.dart';
import 'package:hooks/hooks.dart';

const _crate = 'ihs_vss_location';

void main(List<String> args) async {
  await build(args, (input, output) async {
    if (!input.config.buildCodeAssets) return;
    final code = input.config.code;
    if (code.targetOS != OS.linux) {
      throw UnsupportedError('$_crate is Linux only, not ${code.targetOS}');
    }
    if (_flag(input.userDefines['system_library'], 'system_library')) {
      output.assets.code.add(
        CodeAsset(
          package: input.packageName,
          name: 'src/bindings.dart',
          linkMode: DynamicLoadingSystem(Uri.file('lib$_crate.so')),
        ),
      );
      return;
    }

    final crateDir = input.packageRoot.resolve('../../');
    final manifest = File.fromUri(crateDir.resolve('Cargo.toml'));
    final env = <String, String>{};
    if (!Platform.environment.containsKey('CARGO_TARGET_DIR')) {
      env['CARGO_TARGET_DIR'] = input.outputDirectoryShared
          .resolve('target/')
          .toFilePath();
    }

    final cargoArgs = [
      'build',
      '--release',
      '--lib',
      '--locked',
      '--message-format=json-render-diagnostics',
      '--manifest-path',
      manifest.path,
      if (!Platform.environment.containsKey('CARGO_BUILD_TARGET')) ...[
        '--target',
        _triple(code.targetArchitecture),
      ],
    ];

    final process = await Process.start(
      'cargo',
      cargoArgs,
      environment: env,
      workingDirectory: crateDir.toFilePath(),
    );
    process.stderr.listen(stderr.add);

    // The artifact's path depends on the target and the target dir; take it
    // from cargo rather than guessing.
    Uri? library;
    await for (final line
        in process.stdout
            .transform(utf8.decoder)
            .transform(const LineSplitter())) {
      if (!line.startsWith('{')) continue;
      final msg = jsonDecode(line) as Map<String, dynamic>;
      if (msg['reason'] != 'compiler-artifact') continue;
      final target = msg['target'] as Map<String, dynamic>;
      if (target['name'] != _crate) continue;
      for (final f in (msg['filenames'] as List).cast<String>()) {
        if (f.endsWith('.so')) library = Uri.file(f);
      }
    }
    final rc = await process.exitCode;
    if (rc != 0) {
      throw ProcessException('cargo', cargoArgs, 'exit code $rc', rc);
    }
    if (library == null) {
      throw StateError('cargo built no lib$_crate.so');
    }

    output.assets.code.add(
      CodeAsset(
        package: input.packageName,
        name: 'src/bindings.dart',
        linkMode: DynamicLoadingBundled(),
        file: library,
      ),
    );

    output.dependencies.addAll([
      manifest.uri,
      crateDir.resolve('Cargo.lock'),
      crateDir.resolve('build.rs'),
      crateDir.resolve('rust-toolchain.toml'),
      for (final dir in ['src/'])
        ...Directory.fromUri(
          crateDir.resolve(dir),
        ).listSync(recursive: true).whereType<File>().map((f) => f.uri),
    ]);
  });
}

String _triple(Architecture arch) => switch (arch) {
  Architecture.arm64 => 'aarch64-unknown-linux-gnu',
  Architecture.x64 => 'x86_64-unknown-linux-gnu',
  Architecture.arm => 'armv7-unknown-linux-gnueabihf',
  Architecture.riscv64 => 'riscv64gc-unknown-linux-gnu',
  _ => throw UnsupportedError('no Rust target for $arch'),
};

/// A boolean user-define: absent is false.
bool _flag(Object? value, String name) => switch (value) {
  null => false,
  bool b => b,
  _ => throw ArgumentError.value(value, name, 'expected true or false'),
};
