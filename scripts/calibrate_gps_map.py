#!/usr/bin/env python3
"""Read-only GPS/PCD calibration: record stationary paired points, then solve SE(2)."""
import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time

try:
    from multi_goal_to_gp_goal.coordinates import lla_to_enu, enu_to_lla
    from multi_goal_to_gp_goal.georeference import xyz, lla, center, fit, solve
except ImportError:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] /
                          'src/external_pkg/multi_goal_to_gp_goal'))
    from multi_goal_to_gp_goal.coordinates import lla_to_enu, enu_to_lla
    from multi_goal_to_gp_goal.georeference import xyz, lla, center, fit, solve


def spread(points):
    c = center(points)
    return max(math.hypot(p[0]-c[0], p[1]-c[1]) for p in points)


def rotate_offset(q, offset):
    """Rotate measured body FLU lever arm into map using normalized quaternion."""
    x, y, z, w = xyz((q.x,q.y,q.z)) + (float(q.w),)
    n = math.sqrt(x*x+y*y+z*z+w*w)
    if not math.isfinite(n) or n < 1e-9:
        raise ValueError('Invalid transform quaternion')
    x,y,z,w = (v/n for v in (x,y,z,w))
    a,b,c = offset
    tx,ty,tz = 2*(y*c-z*b),2*(z*a-x*c),2*(x*b-y*a)
    return (a+w*tx+y*tz-z*ty, b+w*ty+z*tx-x*tz, c+w*tz+x*ty-y*tx)


def capture(args):
    # Imports only here so solve and unit tests work without a ROS installation.
    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import NavSatFix
    from std_msgs.msg import Bool, String
    from tf2_ros import Buffer, TransformListener, TransformException

    namespace = args.namespace.strip('/')
    map_frame, base_frame = namespace+'/map', namespace+'/base_link'
    topic = args.gps_topic or '/'+namespace+'/mavros/global_position/global'
    offset = xyz(args.gps_offset)
    pending = deque(maxlen=100)
    collected = []
    ready = [False, 0.]
    backend = ['']
    rclpy.init()
    node = Node('gps_map_calibration', namespace='/'+namespace)
    buffer = Buffer()
    listener = TransformListener(buffer, node)

    def on_ready(msg):
        ready[:] = [msg.data, time.monotonic()]

    def on_backend(msg):
        backend[0] = msg.data

    def on_fix(msg):
        if msg.status.status < 0:
            return
        try:
            lla((msg.latitude,msg.longitude,msg.altitude))
        except ValueError:
            return
        if msg.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN:
            if not args.allow_unknown_covariance:
                return
        else:
            cov = (msg.position_covariance[0],msg.position_covariance[4])
            if (not all(math.isfinite(v) and v >= 0 for v in cov)
                    or math.sqrt(max(cov)) > args.max_gps_std):
                return
        stamp = Time.from_msg(msg.header.stamp)
        if stamp.nanoseconds:
            pending.append((stamp, msg))

    node.create_subscription(Bool, 'navigation/localization_ready', on_ready,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(String, 'backend_status', on_backend,
                             QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(NavSatFix, topic, on_fix, qos_profile_sensor_data)
    start = time.monotonic()
    first = None
    seen = set()
    try:
        while rclpy.ok() and time.monotonic()-start < args.timeout:
            rclpy.spin_once(node, timeout_sec=.05)
            now = time.monotonic()
            if (not ready[0] or now-ready[1] > 2. or
                    backend[0] != 'localization_committed'):
                pending.clear()
                collected.clear()
                first = None
                continue
            for stamp, msg in list(pending):
                age = (node.get_clock().now().nanoseconds-stamp.nanoseconds)/1e9
                if age > 1. or age < -.2 or stamp.nanoseconds in seen:
                    pending.remove((stamp,msg))
                    continue
                try:
                    tf = buffer.lookup_transform(map_frame, base_frame, stamp)
                except TransformException:
                    continue
                p = tf.transform.translation
                off = rotate_offset(tf.transform.rotation, offset)
                collected.append(((p.x+off[0],p.y+off[1],p.z+off[2]),
                                  (msg.latitude,msg.longitude,msg.altitude)))
                seen.add(stamp.nanoseconds)
                pending.remove((stamp,msg))
                if first is None:
                    first = now
            if first is not None and now-first >= args.duration and len(collected) >= 5:
                break
        if first is None or time.monotonic()-first < args.duration or len(collected) < 5:
            raise ValueError('Insufficient fresh GPS/TF pairs; check PCD localization_committed, localization readiness, covariance and timestamps')
        maps, fixes = zip(*collected)
        origin = fixes[0]
        enu = [lla_to_enu(*p,*origin) for p in fixes]
        sm, sg = spread(maps), spread(enu)
        if max(sm,sg) > args.max_spread:
            raise ValueError(f'Robot moved or localization/GPS unstable: map {sm:.3f} m, GPS {sg:.3f} m')
        return {'map_xyz': list(center(maps)), 'lla': list(enu_to_lla(*center(enu),*origin)),
                'pair_count': len(collected), 'map_spread_m':sm, 'gps_spread_m':sg}
    finally:
        node.destroy_node()
        rclpy.shutdown()


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def atomic_json(path, data):
    if path.is_symlink():
        raise ValueError('Refusing to write a symlink')
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                         prefix='.calibration-', delete=False) as f:
            temp = Path(f.name)
            json.dump(data,f,ensure_ascii=False,indent=2,allow_nan=False)
            f.write('\n')
        os.replace(temp,path)
    finally:
        if temp is not None and temp.exists():
            temp.unlink()


def positive(value):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError('must be positive and finite')
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command',required=True)
    c = sub.add_parser('capture',help='Record one stationary control point (repeat at different spots)')
    c.add_argument('--samples',type=Path,required=True)
    c.add_argument('--map-id',required=True,help='Same exact selected PCD path/name for every sample')
    c.add_argument('--namespace',default='robot_1')
    c.add_argument('--gps-topic',default='')
    c.add_argument('--gps-offset',type=float,nargs=3,default=(0.,0.,0.),metavar=('X','Y','Z'),
                   help='GPS position reference relative to base_link, FLU metres')
    c.add_argument('--duration',type=positive,default=4.)
    c.add_argument('--timeout',type=positive,default=25.)
    c.add_argument('--max-spread',type=positive,default=.35)
    c.add_argument('--max-gps-std',type=positive,default=.5)
    c.add_argument('--allow-unknown-covariance',action='store_true')
    s = sub.add_parser('solve',help='Fit calibration offline; write a separate result JSON')
    s.add_argument('--samples',type=Path,required=True)
    s.add_argument('--output',type=Path,required=True)
    s.add_argument('--min-baseline',type=positive,default=10.)
    s.add_argument('--max-rms',type=positive,default=.5)
    args = parser.parse_args()
    try:
        if args.command == 'capture':
            contract = {'version':1,'map_id':args.map_id,'namespace':args.namespace.strip('/'),
                        'gps_topic':args.gps_topic or '/'+args.namespace.strip('/')+'/mavros/global_position/global',
                        'gps_offset':list(xyz(args.gps_offset))}
            data = read_json(args.samples) if args.samples.exists() else dict(contract,samples=[])
            if any(data.get(k)!=v for k,v in contract.items()) or not isinstance(data.get('samples'),list):
                raise ValueError('Sample file belongs to a different map, topic, namespace or lever arm')
            sample = capture(args)
            data['samples'].append(sample)
            atomic_json(args.samples,data)
            print(json.dumps(dict(sample_number=len(data['samples']),**sample),indent=2))
        else:
            if args.samples.resolve() == args.output.resolve() or args.output.exists():
                raise ValueError('Choose a new, separate output JSON (existing files are not overwritten)')
            data = read_json(args.samples)
            result = solve(data['samples'],args.min_baseline,args.max_rms)
            result['calibration']['map_id'] = data['map_id']
            result['calibration']['gps_offset'] = data['gps_offset']
            result['calibration']['gps_topic'] = data['gps_topic']
            atomic_json(args.output,result)
            print(json.dumps(result,indent=2))
    except (OSError, ValueError, TypeError, KeyError) as e:
        parser.exit(2,f'Calibration failed: {e}\n')


if __name__ == '__main__':
    main()
