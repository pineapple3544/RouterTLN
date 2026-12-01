"""Outside the simulator, send one zero drive command and record sensor timestamps."""
import json
import sys
import time
from pathlib import Path

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

rclpy.init()
node = rclpy.create_node("first_drive_probe")
pub = node.create_publisher(AckermannDriveStamped, "/drive", 10)
data = {"scan": [], "odom": [], "layout": []}
def receiver(topic):
    def receive(msg):
        stamp = msg.header.stamp
        data[topic].append((time.monotonic_ns(),time.time_ns(),stamp.sec*10**9 + stamp.nanosec))
    return receive
node.create_subscription(LaserScan,"/scan",receiver("scan"),qos_profile_sensor_data)
node.create_subscription(Odometry,"/car_state/odom_GT",receiver("odom"),10)
node.create_subscription(PoseArray,"/sim/obstacles",receiver("layout"),10)
start = time.monotonic()
ready = None
while time.monotonic()-start < 100:
    rclpy.spin_once(node,timeout_sec=.02)
    if data["layout"] and data["scan"] and data["odom"] and pub.get_subscription_count():
        if ready is None:
            ready = time.monotonic()
        if time.monotonic()-ready>=3:
            break
else:
    raise RuntimeError("no ready simulator")
data["sent"] = [time.monotonic_ns(), time.time_ns()]
pub.publish(AckermannDriveStamped())
while time.monotonic_ns()-data["sent"][0]<35_000_000_000:
    rclpy.spin_once(node,timeout_sec=.02)
Path(sys.argv[1]).write_text(json.dumps(data))
node.destroy_node()
rclpy.shutdown()
