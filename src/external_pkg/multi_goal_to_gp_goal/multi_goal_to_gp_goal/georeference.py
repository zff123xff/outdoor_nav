"""Fit planar rigid GPS/PCD alignment from geographic control points."""
import math
import statistics
from .coordinates import lla_to_enu, enu_to_lla

def xyz(value):
    if len(value) != 3 or not all(math.isfinite(float(v)) for v in value):
        raise ValueError('Expected three finite coordinates')
    return tuple(map(float, value))


def lla(value):
    p = xyz(value)
    if abs(p[0]) > 90 or abs(p[1]) > 180:
        raise ValueError('Invalid GPS latitude/longitude')
    return p


def center(points):
    return tuple(statistics.mean(v) for v in zip(*points))


def fit(points, enu):
    """Find theta,t such that ENU = R(theta) map + t (unit scale)."""
    mx, my, _ = center(points)
    ex, ey, _ = center(enu)
    a = b = 0.
    for p, q in zip(points, enu):
        x, y = p[0]-mx, p[1]-my
        u, v = q[0]-ex, q[1]-ey
        a += x*u+y*v
        b += x*v-y*u
    if math.hypot(a, b) < 1e-9:
        raise ValueError('Degenerate control points')
    angle = math.atan2(b, a)
    c, s = math.cos(angle), math.sin(angle)
    tx, ty = ex-c*mx+s*my, ey-s*mx-c*my
    tz = statistics.median(q[2]-p[2] for p, q in zip(points, enu))
    return angle, (tx, ty, tz)


def solve(samples, min_baseline=10., max_rms=.5, min_points=3):
    if len(samples) < min_points:
        raise ValueError(f'Collect at least {min_points} distinct control points')
    points = [xyz(s['map_xyz']) for s in samples]
    fixes = [lla(s['lla']) for s in samples]
    baseline = max(math.dist(a[:2], b[:2]) for a in points for b in points)
    if baseline <= 1e-6 or baseline < min_baseline:
        raise ValueError(f'Control point baseline {baseline:.2f} m < {min_baseline:.2f} m')
    # Change the tangent reference to the inferred map origin, then refit the
    # yaw in that ENU frame (important when the initial reference differs).
    origin = fixes[0]
    for _ in range(5):
        projected = [lla_to_enu(*p, *origin) for p in fixes]
        _, t = fit(points, projected)
        origin = enu_to_lla(*t, *origin)
        if math.hypot(*t[:2]) < 1e-5 and abs(t[2]) < 1e-5:
            break
    projected = [lla_to_enu(*p, *origin) for p in fixes]
    angle, t = fit(points, projected)
    if math.hypot(*t[:2]) > .01 or abs(t[2]) > .01:
        raise ValueError('Origin refinement did not converge')
    c, s = math.cos(angle), math.sin(angle)
    # Final residual uses zero translation: the exported GPS point is the map origin.
    errors = [math.hypot(q[0]-(c*p[0]-s*p[1]), q[1]-(s*p[0]+c*p[1]))
              for p, q in zip(points, projected)]
    vertical = [q[2]-p[2] for p, q in zip(points, projected)]
    rms = math.sqrt(statistics.mean(e*e for e in errors))
    if max_rms is not None and (rms > max_rms or max(errors) > 2*max_rms):
        raise ValueError(f'Calibration residual too high: RMS {rms:.3f} m, max {max(errors):.3f} m')
    return {'reference_origin': dict(zip(('latitude','longitude','altitude'), origin)),
            'map_yaw_deg': math.degrees(angle),
            'calibration': {'sample_count': len(points), 'baseline_m': baseline,
                            'horizontal_rms_m': rms, 'horizontal_max_m': max(errors),
                            'vertical_rms_m': math.sqrt(statistics.mean(v*v for v in vertical)),
                            'residuals_m': errors,
                            'yaw_convention': 'ENU_xy = R(map_yaw_deg) * map_xy'}}


