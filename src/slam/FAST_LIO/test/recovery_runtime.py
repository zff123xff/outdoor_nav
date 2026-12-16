#!/usr/bin/env python3
"""Synthetic ROS transport test of the actual mapping executable; no hardware."""
import json
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2, PointField
from nav_msgs.msg import Odometry
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parents[4]
LOG = Path('/tmp/recovery7_runtime.log')
# Use inherited DDS domain/config; only uniquely named synthetic topics are used.
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(('127.0.0.1', 0))
sock.close()
rclpy.init()
node = rclpy.create_node('recovery7_synthetic_source')
prefix = '/recovery7_test'
imu_pub = node.create_publisher(Imu, prefix+'/imu', 500)
cloud_pub = node.create_publisher(PointCloud2, prefix+'/lidar', qos_profile_sensor_data)
odometry = []
diagnostics = []
node.create_subscription(Odometry, prefix+'/odom', lambda m: odometry.append(m), 100)
node.create_subscription(String, prefix+'/diagnostics', lambda m: diagnostics.append(json.loads(m.data)), 100)
cmd = [str(WORKSPACE/'build/fast_lio/fastlio_mapping'), '--ros-args',
       '--params-file', str(ROOT/'config/mid360.yaml'),
       '-r', '__node:=recovery7_mapping', '-r', 'Odometry:='+prefix+'/odom',
       '-r', 'lio_frame_diagnostics:='+prefix+'/diagnostics',
       '-p', 'common.lid_topic:='+prefix+'/lidar', '-p', 'common.imu_topic:='+prefix+'/imu',
       '-p', 'pcd_save.pcd_save_en:=false', '-p', 'publish.map_en:=false',
       '-p', 'publish.scan_publish_en:=false', '-p', 'diagnostics_enabled:=true',
       '-p', 'point_filter_num:=1', '-p', 'filter_size_surf:=0.15',
       '-p', 'filter_size_map:=0.15', '-p', 'mapping.extrinsic_est_en:=false',
       '-p', 'mapping.extrinsic_T:=[0.0,0.0,0.0]',
        '-p', 'initialization.base_imu_T:=[0.0,0.0,0.0]',
        '-p', 'initialization.base_imu_R:=[1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0]',
       '-p', 'mapping.extrinsic_R:=[1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0]']

def spin(seconds):
    end = time.monotonic()+seconds
    while time.monotonic()<end:
        rclpy.spin_once(node, timeout_sec=min(.01, max(0.,end-time.monotonic())))

def stamp(ns):
    from builtin_interfaces.msg import Time
    return Time(sec=ns//10**9, nanosec=ns%10**9)

points = []
for axis in range(3):
    for i in range(21):
        for j in range(21):
            p = [0.,0.,0.]
            p[axis]=3.; p[(axis+1)%3]=-2.+.2*i; p[(axis+2)%3]=-2.+.2*j
            points.append(p)

def scan(begin):
    cloud = PointCloud2()
    cloud.header.stamp = stamp(begin); cloud.header.frame_id='recovery7/livox'
    cloud.height=1; cloud.width=len(points); cloud.point_step=24
    cloud.row_step=cloud.width*cloud.point_step; cloud.is_dense=True
    cloud.fields=[PointField(name=n,offset=o,datatype=t,count=1) for n,o,t in
        [('x',0,7),('y',4,7),('z',8,7),('reflectivity',12,2),('tag',13,2),('line',14,2),('timestamp',16,8)]]
    cloud.data=b''.join(struct.pack('<fffBBBx d',*p,100,0,0,float(begin+round(i*100000000/(len(points)-1)))) for i,p in enumerate(points))
    return cloud

try:
    with LOG.open('w') as log:
        proc=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT)
        spin(2.)
        assert proc.poll() is None, LOG.read_text()
        assert imu_pub.get_subscription_count()>0 and cloud_pub.get_subscription_count()>0, 'DDS discovery failed'
        epoch=1700000000000000000
        imu_time=-5000000
        def frame(number, gap=False):
            nonlocal_dummy=None
            global imu_time
            begin=epoch+number*100000000
            target=number*100000000+105000000
            if gap: imu_time=number*100000000-5000000
            while imu_time<target:
                imu_time+=5000000
                m=Imu();m.header.stamp=stamp(epoch+imu_time);m.linear_acceleration.z=9.81
                imu_pub.publish(m)
            cloud_pub.publish(scan(begin))
            spin(.11)
        for i in range(30): frame(i)
        before=len(odometry)
        assert before>10, f'No actual odometry received: {before}; {LOG.read_text()[-2000:]}'
        # 300ms timestamp hole, followed by a stationary, fully observable corner.
        for i in range(33,65): frame(i,gap=i==33)
        middle=len(odometry)
        for i in range(68,100): frame(i,gap=i==68)
        spin(.5)
        text=LOG.read_text()
        assert text.count('Recovery committed')==2, text[-6000:]
        assert middle>before+5 and len(odometry)>middle+5
        stamps=[m.header.stamp.sec*10**9+m.header.stamp.nanosec for m in odometry]
        assert all(b>a for a,b in zip(stamps,stamps[1:])), 'Repeated or reversed odometry stamp'
        positions=[(m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z) for m in odometry]
        max_step=max(sum((b-a)**2 for a,b in zip(x,y))**.5 for x,y in zip(positions,positions[1:]))
        assert max_step<.05, max_step
        result={'odometry_messages':len(odometry),'commits':2,'max_position_step_m':max_step,
                'domain':os.environ.get('ROS_DOMAIN_ID','default'), 'hardware':False,
                'tf':'FAST-LIO intentionally publishes no TF; bridge not launched'}
        Path('/tmp/recovery7_runtime_result.json').write_text(json.dumps(result,indent=2))
        print(json.dumps(result))
finally:
    if 'proc' in globals() and proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try: proc.wait(timeout=10)
        except subprocess.TimeoutExpired: proc.terminate();proc.wait(timeout=5)
    node.destroy_node();rclpy.shutdown()
