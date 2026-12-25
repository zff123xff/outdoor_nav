#!/usr/bin/env python3
"""Offline robust, unit-scale GPS reference optimization for road graphs."""
import argparse
import json
import math
import os
from pathlib import Path
import statistics
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/external_pkg/multi_goal_to_gp_goal'))
sys.path.insert(0, str(ROOT / 'src/outdoor_operator/scripts'))
from multi_goal_to_gp_goal.coordinates import enu_to_lla, lla_to_enu
from multi_goal_to_gp_goal.georeference import reference_frame, road_reference_frame
from road_network_io import from_json, parse_net


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError('must be finite and positive')
    return number


def baseline(points):
    return max((math.dist(p[:2], q[:2]) for i, p in enumerate(points)
                for q in points[:i]), default=0.)


def rotate(point, angle):
    x, y = point[:2]
    c, s = math.cos(angle), math.sin(angle)
    return c*x-s*y, s*x+c*y


def weighted_fit(points, obs, weights):
    """Exact weighted planar Procrustes update; no scale or reflection."""
    total = sum(weights)
    mx, my = (sum(w*p[k] for w, p in zip(weights, points))/total for k in (0, 1))
    ex, ey = (sum(w*q[k] for w, q in zip(weights, obs))/total for k in (0, 1))
    a = b = 0.
    for p, q, w in zip(points, obs, weights):
        x, y = p[0]-mx, p[1]-my
        u, v = q[0]-ex, q[1]-ey
        a += w*(x*u+y*v)
        b += w*(x*v-y*u)
    if math.hypot(a, b) < 1e-9:
        raise ValueError('Degenerate horizontal GPS/map alignment')
    theta = math.atan2(b, a)
    rx, ry = rotate((mx, my), theta)
    return theta, (ex-rx, ey-ry)


def huber_weight(error, delta):
    return min(1., delta/max(delta, abs(error)))


def horizontal_fit(points, obs, delta):
    """Huber on each node's radial XY residual via IRLS (not per axis)."""
    weights = [1.] * len(points)
    for _ in range(500):
        theta, t = weighted_fit(points, obs, weights)
        residuals = [math.hypot(q[0]-r[0]-t[0], q[1]-r[1]-t[1])
                     for p, q in zip(points, obs) for r in [rotate(p, theta)]]
        updated = [huber_weight(e, delta) for e in residuals]
        if max(abs(a-b) for a, b in zip(updated, weights)) < 1e-10:
            return theta, t
        weights = updated
    raise ValueError('Horizontal robust fit did not converge; inspect the anchors')


def vertical_fit(points, obs, delta):
    """Minimize independent scalar Huber loss by solving its monotone derivative."""
    offsets = [q[2]-p[2] for p, q in zip(points, obs)]
    lo, hi = min(offsets), max(offsets)
    for _ in range(100):
        mid = (lo+hi)/2
        gradient = sum(max(-delta, min(delta, mid-v)) for v in offsets)
        if abs(gradient) < 1e-10 or hi-lo < 1e-9:
            return mid
        if gradient > 0:
            hi = mid
        else:
            lo = mid
    return (lo+hi)/2


def rms(values):
    return math.sqrt(statistics.mean(v*v for v in values))


def runtime_residuals(points, fixes, alignment):
    """Residuals versus the original measurements in the runtime ENU frame."""
    theta = math.radians(alignment['yaw_deg'])
    origin = alignment['origin']
    return [(math.hypot(q[0]-r[0], q[1]-r[1]), q[2]-p[2])
            for p, fix in zip(points, fixes)
            for q in [lla_to_enu(*fix, *origin)] for r in [rotate(p, theta)]]


def summary(errors):
    return dict(horizontal_rms_m=rms([e[0] for e in errors]),
                horizontal_max_m=max(e[0] for e in errors),
                vertical_rms_m=rms([e[1] for e in errors]),
                vertical_max_m=max(abs(e[1]) for e in errors))


def optimize(graph, horizontal_delta=.5, vertical_delta=1., min_baseline=5.):
    """Return corrected LLA rows and a diagnostic report; do not mutate graph."""
    graph.validate()
    ids = list(graph.gps_references)
    if len(ids) < 3:
        raise ValueError('At least three GPS reference nodes are required')
    if any(not math.isfinite(v) or v <= 0 for v in
           (horizontal_delta, vertical_delta, min_baseline)):
        raise ValueError('Fit thresholds must be positive and finite')
    xyz = [tuple(map(float, graph.nodes[i][3:6])) for i in ids]
    fixes = [tuple(map(float, graph.gps_references[i][1:])) for i in ids]
    if len(set(p[:2] for p in xyz)) < 3:
        raise ValueError('At least three distinct horizontal map locations are required')
    span = baseline(xyz)
    if span < min_baseline:
        raise ValueError(f'Map baseline {span:.3f} m is below {min_baseline:.3f} m')
    # Fit relative to the first map node, but do NOT pin its observed LLA.
    points = [tuple(a-b for a, b in zip(p, xyz[0])) for p in xyz]
    origin = fixes[0]
    before = reference_frame([dict(map_xyz=p, lla=f) for p, f in zip(xyz, fixes)])
    # The project uses a spherical ENU projection centered at the runtime
    # origin. Recenter on the fitted first node to avoid tangent-frame mismatch.
    for _ in range(20):
        obs = [lla_to_enu(*f, *origin) for f in fixes]
        theta, xy = horizontal_fit(points, obs, horizontal_delta)
        z = vertical_fit(points, obs, vertical_delta)
        shift = (*xy, z)
        if math.hypot(*xy) < 1e-5 and abs(z) < 1e-5:
            break
        origin = enu_to_lla(*shift, *origin)
    else:
        raise ValueError('Optimized ENU origin did not converge')

    corrected = [enu_to_lla(*rotate(p, theta), p[2], *origin) for p in points]
    after = reference_frame([dict(map_xyz=p, lla=f) for p, f in zip(xyz, corrected)])
    raw_errors = runtime_residuals(points, fixes, before)
    fit_errors = runtime_residuals(points, fixes, after)
    consistency = runtime_residuals(points, corrected, after)
    if max(math.hypot(*e) for e in consistency) > .001:
        raise ValueError('Corrected references failed runtime ENU round-trip (1 mm)')
    rows = []
    inliers = []
    for i, p, f, new, raw, fit in zip(ids, xyz, fixes, corrected, raw_errors, fit_errors):
        correction = lla_to_enu(*new, *f)
        horizontal_outlier = fit[0] > 3*horizontal_delta
        vertical_outlier = abs(fit[1]) > 3*vertical_delta
        if not horizontal_outlier:
            inliers.append(p)
        rows.append(dict(node_id=i, map_xyz=p, original_lla=f, optimized_lla=new,
                         correction_enu_m=correction,
                         before_horizontal_residual_m=raw[0], before_vertical_residual_m=raw[1],
                         horizontal_residual_m=fit[0], vertical_residual_m=fit[1],
                         horizontal_weight=huber_weight(fit[0], horizontal_delta),
                         vertical_weight=huber_weight(fit[1], vertical_delta),
                         horizontal_outlier=horizontal_outlier, vertical_outlier=vertical_outlier))
    warnings = []
    if len(inliers) < 3 or len(inliers)*2 <= len(points) or baseline(inliers) < min_baseline:
        warnings.append('Weak horizontal inlier support; do not deploy without additional checks')
    if any(row['horizontal_outlier'] or row['vertical_outlier'] for row in rows):
        warnings.append('Large residuals detected; inspect raw measurements and map correspondences')
    if not graph.edges:
        warnings.append('Graph has no roads; GPS-road launch will reject it')
    angle = math.radians(after['yaw_deg'])
    rx, ry = rotate(xyz[0], angle)
    report = dict(reference_count=len(ids), first_node_id=ids[0], map_baseline_m=span,
                  horizontal_inlier_count=len(inliers), horizontal_inlier_baseline_m=baseline(inliers),
                  horizontal_huber_delta_m=horizontal_delta, vertical_huber_delta_m=vertical_delta,
                  scale=1., original_origin_lla=before['origin'], optimized_origin_lla=after['origin'],
                  original_yaw_deg=before['yaw_deg'], optimized_yaw_deg=after['yaw_deg'],
                  map_from_enu=after['map_from_enu'],
                  enu_from_map=(-rx, -ry, -xyz[0][2], angle),
                  original_observation_fit=summary(raw_errors),
                  optimized_observation_fit=summary(fit_errors),
                  optimized_reference_consistency=summary(consistency),
                  warnings=warnings, references=rows)
    return dict(zip(ids, corrected)), report


def rewrite_net(raw, corrected):
    """Only replace GPS reference rows; preserve all other bytes/row order."""
    section = None
    lines = []
    for line in raw.splitlines(keepends=True):
        stripped = line.strip()
        if stripped.endswith(':'):
            section = stripped[:-1]
        elif stripped and section == 'gps_reference':
            node = int(stripped.split()[0])
            end = line[len(line.rstrip('\r\n')):]
            line = f'{node} ' + ' '.join(repr(v) for v in corrected[node]) + end
        lines.append(line)
    return ''.join(lines)


def optimize_document(raw, suffix, **options):
    if suffix == '.json':
        doc = json.loads(raw)
        graph = from_json(doc)
    else:
        graph = parse_net(raw)
    corrected, report = optimize(graph, **options)
    if suffix == '.json':
        # from_json maps legacy nonnumeric IDs to numeric IDs in reference order.
        for row, new, diagnostic in zip(doc['net_meta']['gps_reference'],
                                        corrected.values(), report['references']):
            diagnostic['source_node_id'] = str(row[0])
            row[1:] = [repr(v) for v in new]
        output = json.dumps(doc, ensure_ascii=False, indent=2, allow_nan=False) + '\n'
        checked = from_json(json.loads(output))
        runtime_text = checked.to_text()
    else:
        output = rewrite_net(raw, corrected)
        checked = parse_net(output)
        runtime_text = output
    if (checked.nodes != graph.nodes or checked.edges != graph.edges or
            checked.map_rows != graph.map_rows or checked.lla_rows != graph.lla_rows or
            list(checked.gps_references) != list(graph.gps_references)):
        raise ValueError('Output changed road geometry, metadata, or reference order')
    runtime = road_reference_frame(runtime_text)
    if runtime['max_error'] > .001 or runtime['first_node_id'] != report['first_node_id']:
        raise ValueError('Serialized output failed GPS-road runtime alignment check')
    return output, report


def write_new(path, data):
    """Publish a complete new file atomically, never overwrite even on a race."""
    temp = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', newline='',
                                         dir=path.parent, delete=False) as f:
            temp = Path(f.name)
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        os.link(temp, path)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, help='Default: <input stem>_optimized.<ext>')
    parser.add_argument('--report', type=Path, help='Default: <output stem>_report.json')
    parser.add_argument('--horizontal-delta', type=positive, default=.5, help='Huber threshold in metres')
    parser.add_argument('--vertical-delta', type=positive, default=1., help='Huber threshold in metres')
    parser.add_argument('--min-baseline', type=positive, default=5., help='Minimum map baseline in metres')
    args = parser.parse_args()
    source = args.input
    output = args.output or source.with_name(source.stem + '_optimized' + source.suffix)
    report = args.report or output.with_name(output.stem + '_report.json')
    try:
        if source.suffix not in ('.yaml', '.yml', '.json') or output.suffix != source.suffix:
            raise ValueError('Input/output must have the same .yaml, .yml or .json extension')
        if len({p.resolve() for p in (source, output, report)}) != 3:
            raise ValueError('Input, output and report must be separate files')
        if any(p.exists() or p.is_symlink() for p in (output, report)):
            raise ValueError('Output/report already exists; choose new filenames')
        with source.open(encoding='utf-8', newline='') as f:
            data = f.read()
        result, diagnostics = optimize_document(
            data, source.suffix, horizontal_delta=args.horizontal_delta,
            vertical_delta=args.vertical_delta, min_baseline=args.min_baseline)
        rendered_report = json.dumps(diagnostics, indent=2, ensure_ascii=False, allow_nan=False)+'\n'
        write_new(report, rendered_report)
        write_new(output, result)
        print(rendered_report)
        print(f'Optimized graph: {output}\nReport: {report}\nInput left unchanged: {source}')
    except (OSError, ValueError, TypeError, KeyError, OverflowError) as e:
        parser.exit(2, f'GPS reference optimization failed: {e}\n')


if __name__ == '__main__':
    main()
