"""Lidar safety gate: forwards Twist commands only while /scan shows a clear path.

Simplified from fishbot_autonomy/velocity_gate.py: the Nav2/map/keepout/web
console supervision and the escape service were removed; the obstacle
envelopes, freshness checks, speed clamp and rate limit are kept.
"""
from dataclasses import asdict
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .safety import Envelope, obstacle_reason, rear_obstacle_reason, scan_points


class ScanGate(Node):
    def __init__(self):
        super().__init__("lidar_scan_gate")
        p = self.declare_parameter
        p("input_topic", "/cmd_vel_raw")
        p("output_topic", "/cmd_vel")
        p("base_frame", "base_footprint")
        p("max_linear_speed", 0.25)
        p("max_angular_speed", 0.25)
        p("linear_accel", 0.10)         # m/s^2, output rate limit
        p("angular_accel", 0.4)         # rad/s^2
        p("allow_reverse", False)
        p("scan_timeout", 0.4)          # s since last /scan callback
        p("command_timeout", 0.25)      # s since last input command
        p("min_scan_points", 20)
        p("min_obstacle_height", -1.0)  # m above base_footprint; balance car: about 0.03
        defaults = asdict(Envelope())
        for name, value in defaults.items():
            p(name, value)
        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self.env = Envelope(**{name: g(name) for name in defaults})
        self.base_frame = g("base_frame")
        self.max_vx, self.max_wz = g("max_linear_speed"), g("max_angular_speed")
        self.accel_vx, self.accel_wz = g("linear_accel"), g("angular_accel")
        self.allow_reverse = g("allow_reverse")
        self.scan_timeout, self.command_timeout = g("scan_timeout"), g("command_timeout")
        self.min_scan_points = g("min_scan_points")
        self.min_height = g("min_obstacle_height")

        self.scan, self.scan_time = None, 0.0
        self.command, self.command_time = Twist(), 0.0
        self.vx = self.wz = 0.0
        self.last_tick = self.last_status = time.monotonic()
        self.stopped_since = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(Twist, g("output_topic"), 10)
        self.status = self.create_publisher(String, "/lidar_avoidance/status", 10)
        self.create_subscription(Twist, g("input_topic"), self.on_command, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.05, self.tick)

    def on_command(self, msg):
        if all(math.isfinite(v) for v in (msg.linear.x, msg.angular.z)):
            self.command, self.command_time = msg, time.monotonic()

    def on_scan(self, msg):
        self.scan, self.scan_time = msg, time.monotonic()

    def points(self):
        scan = self.scan
        tf = self.buffer.lookup_transform(self.base_frame, scan.header.frame_id, Time())
        t, q = tf.transform.translation, tf.transform.rotation
        return scan_points(scan.ranges, scan.angle_min, scan.angle_increment,
                           scan.range_min, scan.range_max,
                           (t.x, t.y, t.z), (q.x, q.y, q.z, q.w), self.min_height)

    def stop_reason(self, now, vx, wz):
        if self.scan is None or now - self.scan_time > self.scan_timeout:
            return "scan_stale"
        age = (self.get_clock().now() - Time.from_msg(self.scan.header.stamp)).nanoseconds / 1e9
        if not -0.1 <= age < 0.5:
            return "scan_stamp_stale"
        if now - self.command_time > self.command_timeout:
            return "command_stale"
        try:
            points = self.points()
        except TransformException:
            return "laser_tf_missing"
        if len(points) < self.min_scan_points:
            return "insufficient_scan_returns"
        if vx < 0 and self.allow_reverse:
            return (rear_obstacle_reason(points, vx, min(self.vx, 0.0), self.env)
                    or obstacle_reason(points, 0.0, wz, max(self.vx, 0.0), self.wz, self.env))
        return obstacle_reason(points, vx, wz, max(self.vx, 0.0), self.wz, self.env)

    def tick(self):
        now = time.monotonic()
        dt = min(now - self.last_tick, 0.1)
        self.last_tick = now
        vx = max(-self.max_vx, min(self.max_vx, self.command.linear.x))
        wz = max(-self.max_wz, min(self.max_wz, self.command.angular.z))
        reason = self.stop_reason(now, vx, wz)
        if reason:
            self.vx = self.wz = 0.0  # obstacle or stale data: brake at once, no ramp
        else:
            self.vx += max(-self.accel_vx * dt, min(self.accel_vx * dt, vx - self.vx))
            self.wz += max(-self.accel_wz * dt, min(self.accel_wz * dt, wz - self.wz))
        # After 0.5 s of standing still stop publishing, so a teleop node can own
        # the output topic; the base controller must stop on its own cmd timeout.
        if reason:
            self.stopped_since = self.stopped_since or now
        else:
            self.stopped_since = None
        if self.stopped_since is None or now - self.stopped_since < 0.5:
            out = Twist()
            out.linear.x, out.angular.z = self.vx, self.wz
            self.publisher.publish(out)
        if now - self.last_status >= 1.0:
            self.last_status = now
            self.status.publish(String(data=json.dumps(
                {"stop_reason": reason, "vx": self.vx, "wz": self.wz})))


def main():
    rclpy.init()
    node = ScanGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publisher.publish(Twist())
        except Exception:  # noqa: BLE001 context may already be shut down
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
