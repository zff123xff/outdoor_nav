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




def reference_frame(samples):
    """First LLA is the ENU origin; preserve the existing map coordinates."""
    if len(samples) < 2:
        raise ValueError('GPS road navigation requires at least two reference nodes')
    points = [xyz(s['map_xyz']) for s in samples]
    fixes = [lla(s['lla']) for s in samples]
    origin = fixes[0]
    enu = [lla_to_enu(*p, *origin) for p in fixes]
    # Constrain ENU (0,0,0) to the first reference node exactly. The
    # remaining references jointly solve the least-squares planar yaw.
    x0, y0, z0 = points[0]
    a = b = 0.
    for p, q in zip(points, enu):
        x, y = p[0]-x0, p[1]-y0
        a += x*q[0]+y*q[1]
        b += x*q[1]-y*q[0]
    if math.hypot(a, b) < 1e-9:
        raise ValueError('Degenerate control points')
    angle = math.atan2(b, a)
    c, s = math.cos(angle), math.sin(angle)
    errors = [math.hypot(q[0]-(c*(p[0]-x0)-s*(p[1]-y0)),
                         q[1]-(s*(p[0]-x0)+c*(p[1]-y0)))
              for p, q in zip(points, enu)]
    return dict(origin=origin, map_from_enu=(x0, y0, z0, -angle),
                yaw_deg=math.degrees(angle), rms=math.sqrt(statistics.mean(e*e for e in errors)),
                max_error=max(errors), count=len(samples))


def road_reference_frame(text):
    """Read ordered control points from the road graph's section format."""
    sections = {}
    section = None
    for line in text.splitlines():
        line = line.strip()
        if not line:
            continue
        if line.endswith(':'):
            section = line[:-1]
            if section in sections:
                raise ValueError('Duplicate net.yaml section: ' + section)
            sections[section] = []
        elif section is None:
            raise ValueError('Invalid net.yaml section')
        else:
            sections[section].append(line.split())
    nodes = {}
    for row in sections.get('node', []):
        if len(row) != 9 or int(row[0]) in nodes:
            raise ValueError('Invalid net.yaml node')
        nodes[int(row[0])] = xyz(row[3:6])
    samples, seen = [], set()
    for row in sections.get('gps_reference', []):
        if len(row) != 4:
            raise ValueError('Invalid GPS reference row')
        i = int(row[0])
        if i not in nodes or i in seen:
            raise ValueError('Unknown or duplicate GPS reference node')
        seen.add(i)
        samples.append(dict(map_xyz=nodes[i], lla=lla(row[1:])))
    result = reference_frame(samples)
    result["first_node_id"] = int(sections["gps_reference"][0][0])
    return result


def transform_point(transform, point):
    """Apply a planar rigid map-from-preview/ENU transform to a position."""
    x, y, z, yaw = transform
    px, py, pz = point
    c, s = math.cos(yaw), math.sin(yaw)
    return x+c*px-s*py, y+s*px+c*py, z+pz
