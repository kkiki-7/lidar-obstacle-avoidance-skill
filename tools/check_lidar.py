"""Read-only lidar health check (never publishes cmd_vel).

Listens 10 s and checks: /scan rate and valid points, scan stamp age,
TF base_footprint -> laser frame, and the scan_gate status if it runs.
Exit code 0 = pass. Usage: python3 check_lidar.py [--seconds 10] [--min-hz 5]
"""
import argparse
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

parser = argparse.ArgumentParser()
parser.add_argument("--seconds", type=float, default=10.0)
parser.add_argument("--min-hz", type=float, default=5.0)
parser.add_argument("--base-frame", default="base_footprint")
args = parser.parse_args()

rclpy.init()
node = Node("lidar_check")
buffer = Buffer()
TransformListener(buffer, node)
scans, ages, status = [], [], []


def on_scan(msg):
    scans.append(msg)
    ages.append((node.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9)


node.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
node.create_subscription(String, "/lidar_avoidance/status", lambda m: status.append(m.data), 10)
start = time.monotonic()
while time.monotonic() - start < args.seconds:
    rclpy.spin_once(node, timeout_sec=0.05)

result = {"scan_count": len(scans), "scan_hz": round(len(scans) / args.seconds, 2)}
passed = result["scan_hz"] >= args.min_hz
if scans:
    last = scans[-1]
    valid = [r for r in last.ranges if math.isfinite(r) and last.range_min <= r <= last.range_max]
    result.update(frame_id=last.header.frame_id, points=len(last.ranges), valid_points=len(valid),
                  stamp_age_max_s=round(max(ages), 3), stamp_age_min_s=round(min(ages), 3))
    passed &= len(valid) >= 20 and -0.1 <= min(ages) and max(ages) < 0.5
    try:
        tf = buffer.lookup_transform(args.base_frame, last.header.frame_id, Time())
        t = tf.transform.translation
        result["laser_in_base"] = [round(t.x, 3), round(t.y, 3), round(t.z, 3)]
    except TransformException as exc:
        result["tf_error"] = str(exc)
        passed = False
result["gate_status_last"] = json.loads(status[-1]) if status else None
result["passed"] = bool(passed)
print(json.dumps(result, indent=2))
node.destroy_node()
rclpy.shutdown()
raise SystemExit(0 if passed else 1)
