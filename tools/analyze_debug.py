#!/usr/bin/python3
"""Analyze a Task 8 debug session CSV directory.

Reads the five CSVs written by ``slam_debug_recorder`` and prints the
statistics needed by the Task 5 calibration report without pandas:

    python3 tools/analyze_debug.py ~/slam_debug_data/YYYYMMDD_HHMMSS/csv
    python3 tools/analyze_debug.py .../csv --json /tmp/report.json

Missing files or columns are reported, never fabricated. Rotated files
(``degeneracy.0001.csv``...) are concatenated in order.
"""

from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os
import sys


TRUTHY = {'1', 'true', 'True', 'TRUE', 'yes'}
FALSY = {'0', 'false', 'False', 'FALSE', 'no'}


def find_files(directory, name):
    """Return the base CSV plus rotated chunks in order."""
    files = []
    base = os.path.join(directory, name + '.csv')
    if os.path.isfile(base):
        files.append(base)
    files.extend(sorted(glob.glob(os.path.join(directory, name + '.[0-9][0-9][0-9][0-9].csv'))))
    return files


def load_rows(directory, name):
    rows = []
    for path in find_files(directory, name):
        try:
            with open(path, encoding='utf-8', newline='') as stream:
                rows.extend(csv.DictReader(stream))
        except OSError as exc:
            print('warning: cannot read %s: %s' % (path, exc), file=sys.stderr)
    return rows


def number(row, key):
    raw = row.get(key)
    if raw is None:
        return None
    raw = raw.strip()
    if not raw:
        return None
    try:
        value = float(raw)
    except ValueError:
        return None
    return value if math.isfinite(value) else None


def flag(row, key):
    raw = (row.get(key) or '').strip()
    if raw in TRUTHY:
        return True
    if raw in FALSY:
        return False
    value = number(row, key)
    return bool(value) if value is not None else None


def values(rows, key):
    return [value for value in (number(row, key) for row in rows) if value is not None]


def percentile(sorted_values, fraction):
    if not sorted_values:
        return None
    if len(sorted_values) == 1:
        return sorted_values[0]
    position = (len(sorted_values) - 1) * fraction
    low = int(math.floor(position))
    high = int(math.ceil(position))
    if low == high:
        return sorted_values[low]
    weight = position - low
    return sorted_values[low] * (1.0 - weight) + sorted_values[high] * weight


def distribution(items, scale=1.0, digits=6):
    if not items:
        return {'count': 0}
    ordered = sorted(items)
    return {
        'count': len(ordered),
        'min': round(ordered[0] * scale, digits),
        'p10': round(percentile(ordered, 0.10) * scale, digits),
        'p50': round(percentile(ordered, 0.50) * scale, digits),
        'p90': round(percentile(ordered, 0.90) * scale, digits),
        'p99': round(percentile(ordered, 0.99) * scale, digits),
        'max': round(ordered[-1] * scale, digits),
        'mean': round(sum(ordered) / len(ordered) * scale, digits),
    }


def count_values(rows, key):
    counts = {}
    for row in rows:
        value = (row.get(key) or '').strip()
        if not value:
            continue
        counts[value] = counts.get(value, 0) + 1
    return dict(sorted(counts.items()))


def analyze_degeneracy(rows):
    result = {'rows': len(rows)}
    if not rows:
        return result
    valid = [flag(row, 'valid') for row in rows]
    result['valid_rows'] = sum(1 for value in valid if value)
    result['invalid_rows'] = sum(1 for value in valid if value is False)
    result['valid_ratio'] = round(result['valid_rows'] / len(rows), 4)
    result['levels'] = count_values(rows, 'level')
    result['ground_dominant_ratio'] = round(
        sum(1 for row in rows if flag(row, 'ground_dominant')) / len(rows), 4)
    result['residual_mean'] = distribution(values(rows, 'residual_mean'))
    result['lambda_ratio'] = distribution(values(rows, 'lambda_ratio'))
    result['confidence'] = distribution(values(rows, 'confidence'))
    result['effective_points'] = distribution(values(rows, 'effective_points'))
    return result


def analyze_time_sync(rows):
    result = {'rows': len(rows)}
    if not rows:
        return result
    deltas = values(rows, 'header_minus_received')
    result['sport_header_minus_received_ms'] = distribution(
        [abs(value) * 1000.0 for value in deltas], digits=3)
    result['sport_header_minus_received_signed_ms'] = distribution(
        [value * 1000.0 for value in deltas], digits=3)
    timeouts = [flag(row, 'timeout') for row in rows]
    result['timeout_rows'] = sum(1 for value in timeouts if value)
    result['timeout_ratio'] = round(result['timeout_rows'] / len(rows), 4)
    result['query_diff_ms'] = distribution(
        [abs(value) * 1000.0 for value in values(rows, 'query_diff')], digits=3)
    result['rows_with_sport'] = sum(
        1 for row in rows if number(row, 'sport_received_stamp') is not None)
    return result


def analyze_zupt(rows):
    result = {'rows': len(rows)}
    if not rows:
        return result
    active = [flag(row, 'zupt_active') for row in rows]
    result['zupt_active_rows'] = sum(1 for value in active if value)
    result['zupt_active_ratio'] = round(result['zupt_active_rows'] / len(rows), 4)
    result['v_body_norm'] = distribution(values(rows, 'v_body_norm'))
    result['yaw_speed'] = distribution(values(rows, 'yaw_speed'))
    return result


def analyze_gating(rows):
    result = {'rows': len(rows)}
    if not rows:
        return result
    result['source_counts'] = count_values(rows, 'source')
    result['gate_result_counts'] = count_values(rows, 'gate_result')
    result['innov_norm'] = distribution(values(rows, 'innov_norm'))
    result['cov_used_xx'] = distribution(values(rows, 'cov_used_xx'))
    result['p_vel_x'] = distribution(values(rows, 'p_vel_x'))
    result['c_pvel'] = distribution(values(rows, 'c_pvel'))
    for index in range(3):
        result['w_lidar_%d' % index] = distribution(
            values(rows, 'w_lidar_%d' % index))
        result['w_sport_%d' % index] = distribution(
            values(rows, 'w_sport_%d' % index))

    # Proxy for velocity-observation drift when both velocities exist on the
    # same gating row: |sport_vel_b - lio_vel_b|.
    errors = []
    for row in rows:
        sport = [number(row, 'sport_vel_b_%s' % axis) for axis in 'xyz']
        lio = [number(row, 'lio_vel_b_%s' % axis) for axis in 'xyz']
        if any(value is None for value in sport + lio):
            continue
        errors.append(math.sqrt(sum((s - l) ** 2 for s, l in zip(sport, lio))))
    result['velocity_observation_error'] = distribution(errors)
    return result


def analyze_odom(rows):
    result = {'rows': len(rows)}
    if not rows:
        return result
    stamps = [number(row, 'stamp') for row in rows]
    stamps = [value for value in stamps if value is not None]
    if stamps:
        result['duration_s'] = round(max(stamps) - min(stamps), 3)
        result['stamp_first'] = round(min(stamps), 6)
        result['stamp_last'] = round(max(stamps), 6)

    positions = []
    for row in rows:
        position = [number(row, 'pos_%s' % axis) for axis in 'xyz']
        if any(value is None for value in position):
            continue
        positions.append(position)
    if positions:
        path_length = sum(
            math.dist(positions[i - 1], positions[i])
            for i in range(1, len(positions)))
        displacement = math.dist(positions[0], positions[-1])
        result['path_length_m'] = round(path_length, 3)
        result['displacement_m'] = round(displacement, 3)
        result['straightness'] = (round(displacement / path_length, 4)
                                  if path_length > 1e-9 else None)
        result['final_position_m'] = [round(value, 3) for value in positions[-1]]

    speeds = []
    for row in rows:
        velocity = [number(row, 'vel_%s' % axis) for axis in 'xyz']
        if any(value is None for value in velocity):
            continue
        speeds.append(math.sqrt(sum(value * value for value in velocity)))
    result['speed_mps'] = distribution(speeds)
    result['p_vel_xx'] = distribution(values(rows, 'p_vel_xx'))
    result['p_vel_yy'] = distribution(values(rows, 'p_vel_yy'))
    result['p_vel_zz'] = distribution(values(rows, 'p_vel_zz'))
    return result


def analyze(directory):
    report = {'directory': os.path.abspath(directory), 'files': {}, 'missing': []}
    readers = {
        'degeneracy': analyze_degeneracy,
        'time_sync': analyze_time_sync,
        'zupt': analyze_zupt,
        'gating': analyze_gating,
        'odom': analyze_odom,
    }
    for name, reader in readers.items():
        files = find_files(directory, name)
        rows = load_rows(directory, name)
        report['files'][name] = [os.path.basename(path) for path in files]
        if not files:
            report['missing'].append(name)
        report[name] = reader(rows)
    return report


def _fmt(value, digits=3):
    if value is None:
        return 'n/a'
    if isinstance(value, float):
        return ('%.' + str(digits) + 'f') % value
    return str(value)


def _print_distribution(title, stats, unit='', digits=3):
    if not stats or not stats.get('count'):
        print('  %-34s n/a' % title)
        return
    print('  %-34s p50=%-10s p90=%-10s p99=%-10s max=%-10s n=%d%s' % (
        title, _fmt(stats.get('p50'), digits), _fmt(stats.get('p90'), digits),
        _fmt(stats.get('p99'), digits), _fmt(stats.get('max'), digits),
        stats['count'], (' ' + unit) if unit else ''))


def print_report(report):
    print('debug session: %s' % report['directory'])
    if report['missing']:
        print('missing CSV: %s' % ', '.join(report['missing']))
    print()

    degeneracy = report['degeneracy']
    print('[degeneracy]')
    print('  rows=%d valid=%d (%.1f%%) invalid=%d ground_dominant=%.1f%%' % (
        degeneracy.get('rows', 0), degeneracy.get('valid_rows', 0),
        degeneracy.get('valid_ratio', 0.0) * 100.0,
        degeneracy.get('invalid_rows', 0),
        degeneracy.get('ground_dominant_ratio', 0.0) * 100.0))
    print('  levels: %s' % degeneracy.get('levels', {}))
    _print_distribution('residual_mean', degeneracy.get('residual_mean'))
    _print_distribution('lambda_ratio', degeneracy.get('lambda_ratio'))
    _print_distribution('effective_points', degeneracy.get('effective_points'), digits=1)
    print()

    time_sync = report['time_sync']
    print('[time_sync]')
    print('  rows=%d timeout=%d (%.1f%%) rows_with_sport=%d' % (
        time_sync.get('rows', 0), time_sync.get('timeout_rows', 0),
        time_sync.get('timeout_ratio', 0.0) * 100.0,
        time_sync.get('rows_with_sport', 0)))
    _print_distribution('|header-received| [ms]',
                        time_sync.get('sport_header_minus_received_ms'))
    _print_distribution('query_diff [ms]', time_sync.get('query_diff_ms'))
    print()

    zupt = report['zupt']
    print('[zupt]')
    print('  rows=%d active=%d (%.1f%%)' % (
        zupt.get('rows', 0), zupt.get('zupt_active_rows', 0),
        zupt.get('zupt_active_ratio', 0.0) * 100.0))
    _print_distribution('v_body_norm [m/s]', zupt.get('v_body_norm'))
    print()

    gating = report['gating']
    print('[gating]')
    print('  rows=%d' % gating.get('rows', 0))
    print('  source: %s' % gating.get('source_counts', {}))
    _print_distribution('innov_norm [m/s]', gating.get('innov_norm'))
    _print_distribution('c_pvel', gating.get('c_pvel'))
    for index in range(3):
        _print_distribution('w_lidar_%d' % index, gating.get('w_lidar_%d' % index))
        _print_distribution('w_sport_%d' % index, gating.get('w_sport_%d' % index))
    _print_distribution('|sport_vel - lio_vel| [m/s]',
                        gating.get('velocity_observation_error'))
    print()

    odom = report['odom']
    print('[odom]')
    print('  rows=%d duration=%ss path=%.3fm displacement=%.3fm straightness=%s' % (
        odom.get('rows', 0), _fmt(odom.get('duration_s'), 1),
        odom.get('path_length_m', 0.0) or 0.0,
        odom.get('displacement_m', 0.0) or 0.0,
        _fmt(odom.get('straightness'), 3)))
    print('  final_position=%s' % odom.get('final_position_m'))
    _print_distribution('speed [m/s]', odom.get('speed_mps'))
    _print_distribution('P_vel_xx', odom.get('p_vel_xx'), digits=6)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv_dir', help='session csv/ directory')
    parser.add_argument('--json', metavar='PATH', help='write the full report as JSON')
    args = parser.parse_args(argv)

    if not os.path.isdir(args.csv_dir):
        print('not a directory: %s' % args.csv_dir, file=sys.stderr)
        return 2

    report = analyze(args.csv_dir)
    print_report(report)
    if args.json:
        with open(args.json, 'w', encoding='utf-8') as stream:
            json.dump(report, stream, indent=2, sort_keys=True, ensure_ascii=False)
        print('\nJSON report: %s' % args.json)
    return 0


if __name__ == '__main__':
    sys.exit(main())
