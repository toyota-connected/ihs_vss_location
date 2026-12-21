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
| GNSS alone | 2.6 m | 34 m |
| with speed | 3.1 m | 35 m |
| with speed and yaw rate | 1.1 m | 1.3 m |

The yaw rate is what helps. Speed alone does not: GNSS reports one already, and
in this drive the turn gets worse with a second.

On arm64 hardware the results agree with these. The whole test, with the filter
and publishing 40 values a second, takes 3% of one core there, or 4.5% with TLS
and a token, and at most 11 MB.

It also ran in ivi-homescreen on arm64 hardware, with an app drawing the position
on a map full screen, on the `drm-kms-egl` and `drm-kms-vulkan` backends, plain
and with TLS and a token. The error of the drawn position in the gap was 63 m
with GNSS as received, 30 m with the filter alone, and 2.4 m with speed and yaw
rate, at 60 frames a second. That is one drive per setting, so compare these with
each other and not with the table.

Not run in a vehicle yet.

## See it

[`dart/ihs_vss_location/example`](dart/ihs_vss_location/example) is a Flutter
app that runs three location services side by side on one drive: GNSS fixes as
received, the `kalman.ctrv` filter on GNSS alone, and the filter with this
source. It draws them on the road with how far each is from the car's lane.
[`examples/sim.rs`](examples/sim.rs) is the car: it drives the example's track
in a loop, as gpsd for the position and into the databroker for speed and yaw
rate, from one clock. Fixes are 1.5 m 1-sigma, as from an automotive receiver;
`--gnss-sigma` changes that. Each lap it stops, where the yaw sensor's bias is
learned, and loses GNSS for 10 s in a turn.

![The example through a GNSS outage](docs/example.png)

In that outage GNSS alone ran 58 m off its lane; with speed and yaw rate the
worst was 1.6 m.

```sh
podman run --rm -p 127.0.0.1:55555:55555 \
  ghcr.io/eclipse-kuksa/kuksa-databroker:0.7.2 --insecure
cargo run --release --example sim     # gpsd on 127.0.0.1:2947
```

Then run the example in ivi-homescreen v3.0. With gpsd already on port 2947,
give the sim `--gpsd 127.0.0.1:12947` and the app `IHS_GPSD=127.0.0.1:12947`.
The track, `example/assets/track.json`, is plain data: points, road width,
speed, the outage and the stop.

## Run it with ivi-homescreen

**What you need**

- ivi-homescreen v3.0 at 79127ec7 or later, which the results are from. Its
  location service and `kalman.ctrv` filter are always built in and need no
  build option or setting. v3.0 from 5ca7fb69 on works too, with larger errors
  through a GNSS gap. Earlier ones lose the course on many drives when they are
  given a speed.
- A KUKSA databroker, 0.7.1 or 0.7.2, and something that publishes the
  vehicle's signals to it, such as
  [kuksa-can-provider](https://github.com/eclipse-kuksa/kuksa-can-provider).
- A position, from gpsd or geoclue. This library has none.
- An app or plugin that registers this source and starts the location service.
  The shell does not start the service by itself.

**1. Start a databroker.** To try it on one machine, without security:

```sh
podman run --rm -p 127.0.0.1:55555:55555 \
  ghcr.io/eclipse-kuksa/kuksa-databroker:0.7.2 --insecure
```

**2. Register the source** before the location service starts. The service
leaves out a source it does not know, without an error.

From a Flutter app, add the package. It builds the library and puts it in the
app's bundle, for which it needs [Rust and a C compiler](DEVELOPMENT.md):

```yaml
dependencies:
  ihs_vss_location:
    git:
      url: https://github.com/toyota-connected/ihs_vss_location
      path: dart/ihs_vss_location
```

```dart
import 'package:ihs_vss_location/ihs_vss_location.dart';

VssLocation.register(); // http://127.0.0.1:55555, key "vss.kuksa"
```

From C, link `libihs_vss_location` and see the next step.

**3. Start the location service** with the source's key and the filter. What
shows the position does this, with `ihs_location_start_options` (ABI 1.7) from
C or through `dart:ffi`:

```c
#include <ihs/location.h>
#include "ihs_vss_location.h"

IhsVssLocationOptions o = {0};
o.struct_size = sizeof(o);
if (ihs_vss_location_register(&o) != IHS_VSS_OK) {
  fprintf(stderr, "%s\n", ihs_vss_location_last_error());
}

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
option.

**4. Check the signals** with `VssLocation.status()` or
`ihs_vss_location_status()`:

| State | Meaning | What to do |
|---|---|---|
| live | Values are arriving. | |
| waiting | Subscribed, nothing new yet. | See that something publishes the signal, and that the token covers it. |
| connecting | No databroker yet, or lost. | Check the address, and for `https` the CA file. |
| missing | The databroker does not know the signal. | Check the path. It is tried again once a minute. |
| denied | No token, or one the databroker refuses. | Check the token file, and that the token has not expired. |
| off | Not subscribed to. | The path is empty, or no service runs the source: was it registered before the service started? |

### With TLS and tokens, as on AGL

AGL master has databroker 0.7.1 with both turned on. Its demo maps CAN signals
to the default speed and yaw rate paths.

```dart
VssLocation.register(
  address: 'https://localhost:55555',
  caFile: '/etc/kuksa-val/CA.pem',
  tokenFile: '/path/to/location.token',
);
```

The token has to be signed with the key the databroker checks against, and
needs the scope `read:Vehicle.Speed read:Vehicle.AngularVelocity.Yaw
read:Vehicle.Powertrain.Transmission.CurrentGear`. Only the user the shell runs
as may read the file (mode 0600).

Tested with that databroker version and AGL's demo certificates, not on an AGL
image.

### A yaw sensor that counts right turns positive

```dart
import 'dart:math' as math;

VssLocation.register(yawRateScale: -math.pi / 180); // from degrees/s
```

In C, `yaw_rate_scale`. To check the direction, turn left: the yaw rate in the
databroker must be above 0.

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
  all it has to allow. A token that does not cover a signal: databrokers 0.7.1
  and 0.7.2 give no error and no values, so the signal's state stays "waiting".
- Logs hold signal paths and states, never values or text from the databroker.

## Development

[`DEVELOPMENT.md`](DEVELOPMENT.md): building, cross-building, tests and the
simulated drive.

## License

Apache-2.0. `proto/` is cut from
[kuksa-databroker](https://github.com/eclipse-kuksa/kuksa-databroker),
Apache-2.0, Contributors to the Eclipse Foundation.
