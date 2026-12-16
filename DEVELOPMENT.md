# Development

## Build

```sh
cargo build --release   # target/release/libihs_vss_location.so
```

This needs Rust and a C compiler for the target, nothing of ivi-homescreen or
KUKSA. `rust-toolchain.toml` pins the Rust version, and rustup installs it. The
TLS and gRPC code is linked in; the library needs only libc and libgcc.

## The Dart package

[`dart/ihs_vss_location`](dart/ihs_vss_location) builds the library through its
build hook, with cargo, whenever an app that depends on it is built.

To use a library the system already has instead, such as one from an image
recipe, put this in the app's `pubspec.yaml`:

```yaml
hooks:
  user_defines:
    ihs_vss_location:
      system_library: true
```

## Cross-build

Install the Rust target, in the repository for its pinned toolchain:

```sh
rustup target add aarch64-unknown-linux-gnu
```

Then name the compiler and linker in a cargo config, such as
`~/.cargo/config.toml`. Environment variables work for `cargo` itself, but most
do not reach the Dart package's build hook. With clang, lld and a sysroot:

```toml
[target.aarch64-unknown-linux-gnu]
linker = "clang"
rustflags = [
  "-Clink-arg=--target=aarch64-linux-gnu",
  "-Clink-arg=--sysroot=/path/to/sysroot",
  "-Clink-arg=-fuse-ld=lld",
]

[env]
CC_aarch64_unknown_linux_gnu = "clang"
AR_aarch64_unknown_linux_gnu = "llvm-ar"
CFLAGS_aarch64_unknown_linux_gnu = "--target=aarch64-linux-gnu --sysroot=/path/to/sysroot"
```

```sh
cargo build --release --lib --target aarch64-unknown-linux-gnu
```

## Test

```sh
cargo fmt --check
cargo clippy --locked --all-targets -- -D warnings
cargo test --locked
cargo deny check                             # cargo install cargo-deny

cd dart/ihs_vss_location
dart pub get && dart format . && dart analyze --fatal-infos && dart test
```

The tests bring their own databroker and location service. CI runs all of this
and the drive below.

## The simulated drive

`examples/drive.rs` runs the real databroker and the real location service, and
measures how far the position is from the truth. It is where the README's
results come from.

Start a databroker:

```sh
podman run --rm -p 127.0.0.1:55555:55555 \
  ghcr.io/eclipse-kuksa/kuksa-databroker:0.7.2 --insecure
```

Build ivi-homescreen's shared library:

```sh
git clone -b v3.0 https://github.com/toyota-connected/ivi-homescreen.git
cmake -S ivi-homescreen/shared -B ihs-build -G Ninja -DENABLE_DLT=OFF
cmake --build ihs-build
```

Then drive, 50 s each:

```sh
cargo run --release --example drive -- ihs-build/libihs_shared.so.1 both
```

`none` is GNSS alone, `speed` adds the speed, `both` the speed and yaw rate. An
address and a noise seed may follow. One seed says little: the README has the
mean of seeds 1 to 8. Drives at the same time need a databroker each.

## Generated files

Both are checked in, and CI or a test fails when they are stale.

- `include/ihs_vss_location.h`, from `src/ffi.rs`:
  `cbindgen --config cbindgen.toml --output include/ihs_vss_location.h`
- `src/kuksa.val.v2.rs`, from `proto/`:
  `UPDATE_BINDINGS=1 cargo test bindings_match_the_proto`
