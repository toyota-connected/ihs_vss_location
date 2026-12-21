// SPDX-FileCopyrightText: 2026 Toyota Connected North America
// SPDX-License-Identifier: Apache-2.0

// GNSS alone against GNSS with the vehicle's speed and yaw rate, side by
// side on one drive.  Run it in ivi-homescreen with the simulator:
//
//   cargo run --release --example sim
//
// IHS_GPSD (host:port) and IHS_KUKSA (URL) point elsewhere than gpsd's port
// and http://127.0.0.1:55555.

import 'dart:async';
import 'dart:io';
import 'dart:math';

import 'package:flutter/scheduler.dart';
import 'package:flutter/services.dart';
import 'package:flutter/widgets.dart';
import 'package:ihs_vss_location/ihs_vss_location.dart';

import 'location.dart';
import 'track.dart';

const _ground = Color(0xFF14181B);
const _asphalt = Color(0xFF3A4046);
const _paint = Color(0xFFD9DEE2);
const _fixColor = Color(0xFFF2B134);
const _gnssColor = Color(0xFFFF6B5A);
const _fusedColor = Color(0xFF3DD6C6);
const _muted = Color(0xFF8C969E);

/// A plain face most Linux images have.  Named outright: left to itself the
/// engine takes the desktop's UI font.
const _font = 'DejaVu Sans';
const _fallback = ['Liberation Sans', 'Noto Sans'];

void main() => runApp(const ExampleApp());

class ExampleApp extends StatelessWidget {
  const ExampleApp({super.key});

  @override
  Widget build(BuildContext context) => WidgetsApp(
    title: 'ihs_vss_location',
    color: _fusedColor,
    debugShowCheckedModeBanner: false,
    textStyle: const TextStyle(
      fontFamily: _font,
      fontFamilyFallback: _fallback,
      color: _paint,
      fontSize: 15,
    ),
    builder: (context, _) =>
        const ColoredBox(color: _ground, child: DriveScreen()),
  );
}

/// One estimate's trail and how far off the road it is.
class _Trail {
  /// Points 0.5 m apart, capped at [lap] meters of them.
  _Trail(double lap) : _max = (lap / _step).floor();

  static const _step = 0.5;
  final int _max;
  final points = <Offset>[];
  Offset? head;
  double offLane = 0;
  double worstInOutage = 0;
  double? lastOutageWorst;

  void add(Offset p) {
    head = p;
    if (points.isEmpty || (points.last - p).distance > _step) points.add(p);
    if (points.length > _max) points.removeRange(0, points.length - _max);
  }
}

class DriveScreen extends StatefulWidget {
  const DriveScreen({super.key});

  @override
  State<DriveScreen> createState() => _DriveScreenState();
}

class _DriveScreenState extends State<DriveScreen>
    with SingleTickerProviderStateMixin {
  Track? _track;
  String? _error;
  LocationService? _raw, _gnss, _fused;
  late final Ticker _ticker = createTicker(_tick);
  Timer? _statusTimer;
  VssLocationStatus? _status;

  final _fixes = <Offset>[];
  double? _fixSigma;
  late _Trail _gnssTrail, _fusedTrail;
  int _lastGeneration = 0;
  DateTime _lastFixAt = DateTime.now();
  bool _outage = false;

  @override
  void initState() {
    super.initState();
    _start();
  }

  Future<void> _start() async {
    try {
      final track = Track.parse(
        await rootBundle.loadString('assets/track.json'),
      );
      if (!LocationService.available) {
        throw StateError(
          'This needs ivi-homescreen v3.0 or later, whose location service '
          'it uses. Run it in the shell, not as a desktop app.',
        );
      }
      final env = Platform.environment;
      final gpsd = env['IHS_GPSD'];
      // Before the service that names it starts.
      VssLocation.register(address: env['IHS_KUKSA']);
      _raw = LocationService.start(gpsd: gpsd);
      _gnss = LocationService.start(gpsd: gpsd, filter: 'kalman.ctrv');
      _fused = LocationService.start(
        gpsd: gpsd,
        keys: [VssLocation.defaultKey],
        filter: 'kalman.ctrv',
      );
      setState(() {
        _track = track;
        _gnssTrail = _Trail(track.lapLength);
        _fusedTrail = _Trail(track.lapLength);
      });
      _ticker.start();
      _statusTimer = Timer.periodic(
        const Duration(milliseconds: 500),
        (_) => setState(() => _status = VssLocation.status()),
      );
    } catch (e) {
      setState(() => _error = '$e');
    }
  }

  void _tick(Duration _) {
    final track = _track!;
    final generation = _raw!.generation;
    if (generation != _lastGeneration) {
      _lastGeneration = generation;
      final f = _raw!.latest();
      if (f != null) {
        _fixes.add(track.toLocal(f.latitude, f.longitude));
        _fixSigma = f.sigma;
        if (_fixes.length > 120) _fixes.removeAt(0);
        _lastFixAt = DateTime.now();
      }
    }
    final outage =
        _fixes.isNotEmpty &&
        DateTime.now().difference(_lastFixAt) >
            const Duration(milliseconds: 1600);
    for (final (service, trail) in [
      (_gnss!, _gnssTrail),
      (_fused!, _fusedTrail),
    ]) {
      final f = service.latest();
      if (f == null) continue;
      final p = track.toLocal(f.latitude, f.longitude);
      trail.add(p);
      trail.offLane = track.offLane(p);
      if (outage) {
        trail.worstInOutage = max(trail.worstInOutage, trail.offLane);
      } else if (_outage) {
        trail.lastOutageWorst = trail.worstInOutage;
        trail.worstInOutage = 0;
      }
    }
    _outage = outage;
    setState(() {});
  }

  @override
  void dispose() {
    _ticker.dispose();
    _statusTimer?.cancel();
    for (final s in [_raw, _gnss, _fused]) {
      s?.stop();
    }
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    final track = _track;
    return SafeArea(
      child: _error != null
          ? _Message(_error!)
          : track == null
          ? const SizedBox.shrink()
          : Row(
              children: [
                Expanded(
                  child: Padding(
                    padding: const EdgeInsets.all(24),
                    child: CustomPaint(
                      painter: _DrivePainter(
                        track,
                        _fixes,
                        _gnssTrail,
                        _fusedTrail,
                        _outage,
                      ),
                      size: Size.infinite,
                    ),
                  ),
                ),
                SizedBox(
                  width: 380,
                  child: _Panel(
                    gnss: _gnssTrail,
                    fused: _fusedTrail,
                    outage: _outage,
                    status: _status,
                    fixSigma: _fixSigma,
                  ),
                ),
              ],
            ),
    );
  }
}

class _Message extends StatelessWidget {
  const _Message(this.text);
  final String text;

  @override
  Widget build(BuildContext context) => Center(
    child: ConstrainedBox(
      constraints: const BoxConstraints(maxWidth: 560),
      child: Text(text, style: const TextStyle(fontSize: 18, color: _paint)),
    ),
  );
}

class _Panel extends StatelessWidget {
  const _Panel({
    required this.gnss,
    required this.fused,
    required this.outage,
    required this.status,
    required this.fixSigma,
  });

  final _Trail gnss, fused;
  final bool outage;
  final VssLocationStatus? status;

  /// The 1-sigma error the fixes report, meters.
  final double? fixSigma;

  @override
  Widget build(BuildContext context) {
    final s = status;
    final sigma = fixSigma;
    return Padding(
      padding: const EdgeInsets.fromLTRB(0, 24, 24, 24),
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.stretch,
        children: [
          const Text(
            'Through a GNSS outage',
            style: TextStyle(fontSize: 22, fontWeight: FontWeight.w600),
          ),
          const SizedBox(height: 6),
          Text(
            outage ? 'No GNSS now' : 'GNSS fix once a second',
            style: TextStyle(color: outage ? _gnssColor : _muted, fontSize: 15),
          ),
          const SizedBox(height: 20),
          _Estimate(
            color: _fusedColor,
            label: 'GNSS, speed and yaw rate',
            trail: fused,
          ),
          const SizedBox(height: 12),
          _Estimate(color: _gnssColor, label: 'GNSS alone', trail: gnss),
          const SizedBox(height: 12),
          Row(
            children: [
              const _Dot(_fixColor),
              const SizedBox(width: 10),
              Text(
                sigma == null
                    ? 'GNSS fixes'
                    : 'GNSS fixes, ${sigma.toStringAsFixed(1)} m 1-sigma',
                style: const TextStyle(color: _muted),
              ),
            ],
          ),
          const Spacer(),
          const Text(
            'Databroker',
            style: TextStyle(fontSize: 15, fontWeight: FontWeight.w600),
          ),
          const SizedBox(height: 8),
          Wrap(
            spacing: 8,
            runSpacing: 8,
            children: [_Chip('Speed', s?.speed), _Chip('Yaw rate', s?.yawRate)],
          ),
          const SizedBox(height: 10),
          Text(
            s == null
                ? 'Source not registered'
                : 'Yaw bias, learned at the stop: '
                      '${(s.yawRateBias * 180 / pi).toStringAsFixed(2)} deg/s',
            style: const TextStyle(
              color: _muted,
              fontFeatures: [FontFeature.tabularFigures()],
            ),
          ),
        ],
      ),
    );
  }
}

class _Estimate extends StatelessWidget {
  const _Estimate({
    required this.color,
    required this.label,
    required this.trail,
  });

  final Color color;
  final String label;
  final _Trail trail;

  @override
  Widget build(BuildContext context) {
    const figures = [FontFeature.tabularFigures()];
    final worst = trail.lastOutageWorst;
    return Container(
      padding: const EdgeInsets.all(16),
      decoration: BoxDecoration(
        color: const Color(0xFF1C2226),
        border: Border(left: BorderSide(color: color, width: 4)),
      ),
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          Text(label, style: TextStyle(color: color, fontSize: 15)),
          const SizedBox(height: 6),
          Text(
            '${trail.offLane.toStringAsFixed(1)} m off its lane',
            style: const TextStyle(
              fontSize: 28,
              fontWeight: FontWeight.w600,
              fontFeatures: figures,
            ),
          ),
          Text(
            worst == null
                ? 'Worst in the last outage: waiting for one'
                : 'Worst in the last outage: ${worst.toStringAsFixed(1)} m',
            style: const TextStyle(color: _muted, fontFeatures: figures),
          ),
        ],
      ),
    );
  }
}

class _Dot extends StatelessWidget {
  const _Dot(this.color);
  final Color color;

  @override
  Widget build(BuildContext context) => Container(
    width: 10,
    height: 10,
    decoration: BoxDecoration(color: color, shape: BoxShape.circle),
  );
}

class _Chip extends StatelessWidget {
  const _Chip(this.label, this.state);
  final String label;
  final VssSignalState? state;

  @override
  Widget build(BuildContext context) {
    final live = state == VssSignalState.live;
    return Container(
      padding: const EdgeInsets.symmetric(horizontal: 10, vertical: 6),
      decoration: BoxDecoration(
        border: Border.all(color: live ? _fusedColor : _muted),
        borderRadius: BorderRadius.circular(4),
      ),
      child: Text(
        '$label: ${state?.name ?? 'off'}',
        style: TextStyle(color: live ? _fusedColor : _muted),
      ),
    );
  }
}

class _DrivePainter extends CustomPainter {
  _DrivePainter(this.track, this.fixes, this.gnss, this.fused, this.outage);

  final Track track;
  final List<Offset> fixes;
  final _Trail gnss, fused;
  final bool outage;

  @override
  void paint(Canvas canvas, Size size) {
    final b = track.bounds.inflate(40);
    final scale = min(size.width / b.width, size.height / b.height);
    final origin = Offset(
      (size.width - b.width * scale) / 2,
      (size.height - b.height * scale) / 2,
    );
    // North up: y grows south on screen.
    Offset map(Offset p) =>
        origin + Offset((p.dx - b.left) * scale, (b.bottom - p.dy) * scale);
    Path path(List<Offset> pts) {
      final out = Path();
      if (pts.isEmpty) return out;
      out.moveTo(map(pts.first).dx, map(pts.first).dy);
      for (final p in pts.skip(1)) {
        out.lineTo(map(p).dx, map(p).dy);
      }
      return out;
    }

    final road = path(track.road);
    canvas.drawPath(
      road,
      Paint()
        ..color = _asphalt
        ..style = PaintingStyle.stroke
        ..strokeWidth = max(track.width * scale, 6)
        ..strokeJoin = StrokeJoin.round,
    );

    // The outage: a tunnel over the road.
    canvas.drawPath(
      path(track.stretch(track.outageFrom, track.outageTo)),
      Paint()
        ..color = outage ? const Color(0x55FF6B5A) : const Color(0x33FFFFFF)
        ..style = PaintingStyle.stroke
        ..strokeWidth = max(track.width * scale, 6) * 3
        ..strokeCap = StrokeCap.butt,
    );
    if (track.outageTo > track.outageFrom) {
      // Inside the turn, away from where an estimate runs off.
      final (p, dir) = track.pointAt((track.outageFrom + track.outageTo) / 2);
      final at = map(p + Offset(-dir.dy, dir.dx) * (track.width * 3));
      final tp = TextPainter(
        text: const TextSpan(
          text: 'NO GNSS',
          style: TextStyle(
            fontFamily: _font,
            fontFamilyFallback: _fallback,
            color: _paint,
            fontSize: 13,
            letterSpacing: 1.5,
            fontWeight: FontWeight.w600,
          ),
        ),
        textDirection: TextDirection.ltr,
      )..layout();
      tp.paint(canvas, at - Offset(tp.width / 2, tp.height / 2));
    }

    // The stop line, across the road.
    final stopAt = track.stopAt;
    if (stopAt != null) {
      final (p, dir) = track.pointAt(stopAt);
      // Across the right-hand lane only: centerline to edge.
      final right = Offset(dir.dy, -dir.dx) * (track.width / 2);
      canvas.drawLine(
        map(p),
        map(p + right),
        Paint()
          ..color = _paint
          ..strokeWidth = 3,
      );
      final tp = TextPainter(
        text: const TextSpan(
          text: 'STOP',
          style: TextStyle(
            fontFamily: _font,
            fontFamilyFallback: _fallback,
            color: _paint,
            fontSize: 13,
            letterSpacing: 1.5,
            fontWeight: FontWeight.w600,
          ),
        ),
        textDirection: TextDirection.ltr,
      )..layout();
      tp.paint(canvas, map(p) + Offset(-tp.width / 2, 14));
    }

    // Center line, dashed, between the two lanes.
    final dash = Paint()
      ..color = _paint.withValues(alpha: 0.6)
      ..strokeWidth = 1.5;
    for (var i = 0; i + 1 < track.road.length; i += 4) {
      canvas.drawLine(map(track.road[i]), map(track.road[i + 1]), dash);
    }

    final dot = Paint()..color = _fixColor;
    for (var i = 0; i < fixes.length; i++) {
      dot.color = _fixColor.withValues(alpha: 0.25 + 0.75 * i / fixes.length);
      canvas.drawCircle(map(fixes[i]), 3, dot);
    }

    for (final (trail, color) in [(gnss, _gnssColor), (fused, _fusedColor)]) {
      canvas.drawPath(
        path(trail.points),
        Paint()
          ..color = color.withValues(alpha: 0.85)
          ..style = PaintingStyle.stroke
          ..strokeWidth = 2.5
          ..strokeJoin = StrokeJoin.round,
      );
      final head = trail.head;
      if (head != null) {
        canvas.drawCircle(map(head), 8, Paint()..color = color);
        canvas.drawCircle(
          map(head),
          8,
          Paint()
            ..color = _ground
            ..style = PaintingStyle.stroke
            ..strokeWidth = 2,
        );
      }
    }
  }

  @override
  bool shouldRepaint(covariant CustomPainter oldDelegate) => true;
}
