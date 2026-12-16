# ihs_vss_location

Vehicle speed and yaw rate from a [KUKSA](https://eclipse-kuksa.github.io/kuksa-website/)
databroker, as a source for the location service of
[ivi-homescreen](https://github.com/toyota-connected/ivi-homescreen). The
service's `kalman.ctrv` filter fuses them with GNSS, so the position follows
turns more closely and carries on through short GNSS gaps, given a yaw rate.
Everything that reads the location service gains, with no KUKSA code of its own.

| Signal | Default VSS path | |
|---|---|---|
| Yaw rate | `Vehicle.AngularVelocity.Yaw` | Optional. Helps the most. |
| Speed | `Vehicle.Speed` | Optional. No help without a yaw rate; the yaw sensor's bias is learned with it. |
| Gear | `Vehicle.Powertrain.Transmission.CurrentGear` | Optional. Tells reverse. |

Each signal is subscribed to on its own. One the vehicle does not publish is
left out and the others carry on; with none, the service works as it does
without this source.

## Results

`examples/drive.rs`: a simulated drive in real time through KUKSA databroker
0.7.2 and the location service, with GNSS position (3 m 1-sigma), speed and
course once a second, and a yaw sensor that reads 0.5 deg/s too much. RMS
distance from the truth, mean of eight noise seeds:

| | Turning at 6 deg/s | 10 s without GNSS in that turn |
|---|---|---|
| GNSS alone | 1.9 m | 34 m |
| with speed | 3.1 m | 35 m |
| with speed and yaw rate | 1.3 m | 2.6 m |

The yaw rate is what helps. Speed alone does not: GNSS reports one already, and
in this drive the turn gets worse with a second.

Not measured in a vehicle yet.

## Use

Needs ivi-homescreen's `libihs_shared` with `ihs_location_start_options`
(ABI 1.7) and the `kalman.ctrv` of v3.0 at c6b9ea4c or later, which the results
are from. From 5ca7fb69 on it works, but does not use the course GNSS reports.
Earlier ones lose the course on many drives when they are given a speed.

Register the source, then start the location service with its key.

```dart
import 'package:ihs_vss_location/ihs_vss_location.dart';

VssLocation.register(); // http://127.0.0.1:55555, key "vss.kuksa"
```

```c
#include "ihs_vss_location.h"

IhsVssLocationOptions o = {0};
o.struct_size = sizeof(o);
ihs_vss_location_register(&o);

const char* keys[] = {"vss.kuksa"};
IhsLocationStartOptions s = {0};
s.struct_size = sizeof(s);
s.source = IHS_LOCATION_GPSD; /* position from here */
s.source_keys = keys;
s.source_key_count = 1;
s.filter_key = "kalman.ctrv";
IhsLocationService* service = ihs_location_start_options(&s);
```

[`include/ihs_vss_location.h`](include/ihs_vss_location.h) documents every
option. `ihs_vss_location_status()` tells what each signal is doing.

## Behavior

- **Databroker not there, or gone:** registering and starting do not wait for
  it. It is tried again after 0.5 s, then at growing intervals up to 10 s. GNSS
  is not affected.
- **Old values:** the databroker first sends the last value it holds, however
  old. For speed and yaw rate that one is dropped. A gear counts until it
  changes.
- **Yaw sensor bias:** learned while the speed has been 0 for a second, and
  taken off.
- **Yaw direction:** VSS counts left turns positive. A vehicle that does not
  makes the position *worse*: give it a negative `yaw_rate_scale`. Nothing
  detects this by itself.
- **Reverse:** a negative gear makes the speed negative.
- **Limits:** values that are not finite, above 100 m/s or above 2 rad/s are
  dropped. Each signal passes at most 50 values a second.
- **One service at a time** can run a source. Register a second key for a second
  service.
- **No position:** it comes from the service's own sources.

## Security

- Plain `http` only to this machine. `https` needs a CA file, and the
  databroker's certificate is checked against it.
- The token is read from a file that its group and others cannot open, read
  again for each subscription, and never logged. Reading the signals above is
  all it has to allow. A token that does not cover a signal: databroker 0.7.2
  gives no error and no values, so the signal's state stays "waiting".
- Logs hold signal paths and states, never values or text from the databroker.

## Build

```sh
cargo build --release   # target/release/libihs_vss_location.so
cargo test
```

Nothing of ivi-homescreen or KUKSA is needed to build, only Rust and a C
compiler for the target. The TLS and gRPC code is
linked in; the library needs only libc and libgcc. The Dart package in
[`dart/ihs_vss_location`](dart/ihs_vss_location) builds it through its hook.

To run the drive, with a databroker started by
`podman run --rm -p 127.0.0.1:55555:55555 ghcr.io/eclipse-kuksa/kuksa-databroker:0.7.2 --insecure`:

```sh
cargo run --release --example drive -- /path/to/libihs_shared.so.1 both
```

`src/kuksa.val.v2.rs` is generated from `proto/` by
`UPDATE_BINDINGS=1 cargo test bindings_match_the_proto`.

## License

Apache-2.0. `proto/` is cut from
[kuksa-databroker](https://github.com/eclipse-kuksa/kuksa-databroker),
Apache-2.0, Contributors to the Eclipse Foundation.
