// SPDX-FileCopyrightText: 2026 Toyota Connected North America
// SPDX-License-Identifier: Apache-2.0

import 'dart:convert';
import 'dart:math';
import 'dart:ui';

/// The road the simulator drives, from assets/track.json: points in meters
/// east and north of an origin, joined by the closed Catmull-Rom spline the
/// simulator uses.
class Track {
  Track._(
    this.name,
    this.origin,
    this.road,
    this.width,
    this.lane,
    this.outageFrom,
    this.outageTo,
    this.stopAt,
  );

  factory Track.parse(String text) {
    final j = jsonDecode(text) as Map<String, dynamic>;
    final origin = (j['origin'] as List).cast<num>();
    final points = [
      for (final p in j['points'] as List)
        Offset((p[0] as num).toDouble(), (p[1] as num).toDouble()),
    ];
    final outage = j['outage'] as Map<String, dynamic>;
    final from = (outage['start_m'] as num).toDouble();
    final to =
        from +
        (outage['seconds'] as num).toDouble() *
            (j['speed_mps'] as num).toDouble();

    final stop = j['stop'] as Map<String, dynamic>?;

    final n = points.length;
    final road = <Offset>[];
    for (var i = 0; i < n; i++) {
      final p0 = points[(i + n - 1) % n], p1 = points[i];
      final p2 = points[(i + 1) % n], p3 = points[(i + 2) % n];
      for (var k = 0; k < 16; k++) {
        final t = k / 16, t2 = t * t, t3 = t2 * t;
        double f(double a, double b, double c, double d) =>
            0.5 *
            (2 * b +
                (c - a) * t +
                (2 * a - 5 * b + 4 * c - d) * t2 +
                (3 * b - a - 3 * c + d) * t3);
        road.add(
          Offset(f(p0.dx, p1.dx, p2.dx, p3.dx), f(p0.dy, p1.dy, p2.dy, p3.dy)),
        );
      }
    }
    road.add(road.first);

    // The middle of the right-hand lane, a quarter of the width right of the
    // centerline, where the simulator drives.
    final width = (j['road_width_m'] as num).toDouble();
    final lane = [
      for (var i = 0; i < road.length; i++)
        () {
          final d =
              road[(i + 1) % road.length] -
              road[(i - 1 + road.length) % road.length];
          final unit = d / d.distance;
          return road[i] + Offset(unit.dy, -unit.dx) * (width / 4);
        }(),
    ];
    lane[lane.length - 1] = lane.first;
    return Track._(
      j['name'] as String? ?? 'track',
      ((origin[0]).toDouble(), (origin[1]).toDouble()),
      road,
      width,
      lane,
      from,
      to,
      (stop?['at_m'] as num?)?.toDouble(),
    );
  }

  final String name;
  final (double, double) origin;

  /// The centerline, closed: the last point is the first.
  final List<Offset> road;

  /// The road's width, meters: two lanes.
  final double width;

  /// The middle of the right-hand lane, as [road].
  final List<Offset> lane;

  /// Where GNSS is lost, in meters along the road.
  final double outageFrom, outageTo;

  /// Where the car stops each lap, in meters along the road, if it does.
  final double? stopAt;

  /// The lane's length, meters: one lap.
  late final double lapLength = [
    for (var i = 0; i + 1 < lane.length; i++) (lane[i + 1] - lane[i]).distance,
  ].fold(0.0, (a, b) => a + b);

  static const _mLat = 111320.0;

  /// Meters east and north of the origin.
  Offset toLocal(double latitude, double longitude) {
    final (lat0, lon0) = origin;
    return Offset(
      (longitude - lon0) * _mLat * cos(lat0 * pi / 180),
      (latitude - lat0) * _mLat,
    );
  }

  /// The centerline from [from] to [to] meters along it.
  List<Offset> stretch(double from, double to) {
    final out = <Offset>[];
    var s = 0.0;
    for (var i = 0; i + 1 < road.length; i++) {
      final len = (road[i + 1] - road[i]).distance;
      if (s + len >= from && s <= to) out.add(road[i]);
      s += len;
    }
    return out;
  }

  /// The point [at] meters along the road, and the road's direction there.
  (Offset, Offset) pointAt(double at) {
    var s = 0.0;
    for (var i = 0; i + 1 < road.length; i++) {
      final d = road[i + 1] - road[i];
      if (s + d.distance >= at) {
        final f = d.distance == 0 ? 0.0 : (at - s) / d.distance;
        return (road[i] + d * f, d / d.distance);
      }
      s += d.distance;
    }
    return (road.last, const Offset(1, 0));
  }

  /// How far [p] is from the middle of the right-hand lane, in meters.
  double offLane(Offset p) {
    var best = double.infinity;
    for (var i = 0; i + 1 < lane.length; i++) {
      final a = lane[i], ab = lane[i + 1] - a;
      final len2 = ab.dx * ab.dx + ab.dy * ab.dy;
      final t = len2 == 0
          ? 0.0
          : (((p - a).dx * ab.dx + (p - a).dy * ab.dy) / len2).clamp(0.0, 1.0);
      final d = (p - (a + ab * t)).distance;
      if (d < best) best = d;
    }
    return best;
  }

  Rect get bounds {
    var r = Rect.fromPoints(road.first, road.first);
    for (final p in road) {
      r = r.expandToInclude(Rect.fromPoints(p, p));
    }
    return r;
  }
}
