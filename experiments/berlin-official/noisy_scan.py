"""Evaluation-only lidar observation channel. Header, ray order and invalid returns are preserved."""
from array import array
import sys
import math
import numpy as np
import rclpy
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
rclpy.init()
node=rclpy.create_node('eval_lidar_noise')
rng=np.random.default_rng(int(sys.argv[1])^0x31BA82)
pub=node.create_publisher(LaserScan,'/evaluation/scan_noise',qos_profile_sensor_data)
bias=rng.normal(0.,.005)
last=None
# callback 함수는 KN_Yeon 담당 (Git 이력 기준)
def callback(scan):
    global bias,last
    stamp=scan.header.stamp.sec+scan.header.stamp.nanosec*1.e-9
    dt=.01 if last is None else max(0.,min(.2,stamp-last))
    rho=math.exp(-dt/.5)
    bias=rho*bias+.005*math.sqrt(1-rho*rho)*rng.normal()
    last=stamp
    r=np.asarray(scan.ranges,dtype=np.float32).copy()
    good=np.isfinite(r)&(r>scan.range_min)&(r<scan.range_max)
    noisy=r[good]+bias+rng.normal(0.,.015+.001*r[good])
    noisy=np.clip(noisy,scan.range_min+1e-5,scan.range_max)
    noisy[rng.random(len(noisy))<.0015]=np.nan
    r[good]=noisy
    encoded=array("f")
    encoded.frombytes(r.tobytes())
    scan.ranges=encoded
    pub.publish(scan)
node.create_subscription(LaserScan,'/scan',callback,qos_profile_sensor_data)
rclpy.spin(node)
