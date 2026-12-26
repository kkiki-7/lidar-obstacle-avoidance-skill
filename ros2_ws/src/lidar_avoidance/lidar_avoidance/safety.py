"""Pure geometry for the lidar safety gate (metres, radians, base_footprint frame).

Ported from fishbot_autonomy/safety.py. The defaults in Envelope are the
original FishBot 4WD values (chassis 0.280 m x 0.185 m); a new vehicle must
override them through the scan_gate ROS parameters.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Envelope:
    self_box_x: float = 0.145      # |x| <= this and |y| <= self_box_y: chassis self-hit, ignored
    self_box_y: float = 0.095
    half_length: float = 0.14      # chassis front/back edge from base_footprint origin
    stop_margin: float = 0.09      # fixed clearance added beyond the chassis edge
    stop_time: float = 0.5         # extra look-ahead distance = speed * stop_time
    half_corridor: float = 0.165   # half width of the forward/backward corridor
    turn_radius: float = 0.235     # swept circle that encloses the chassis when turning
    min_hits: int = 2              # points needed inside an envelope (one stray ray is ignored)
    min_front_returns: int = 5     # returns needed in the +-45 deg sector ahead


DEFAULT = Envelope()


def _external_points(points, env):
    return [(x, y) for x, y in points
            if not (abs(x) <= env.self_box_x and abs(y) <= env.self_box_y)]


def obstacle_reason(points, vx, wz, previous_vx=0.0, previous_wz=0.0, env=DEFAULT):
    """Return a stop reason for forward/turning motion, or "" when it is safe."""
    if vx < -0.001:
        return "reverse_disabled"
    external = _external_points(points, env)
    # Output is rate limited, so the previous motion may still be active.
    vx = max(vx, previous_vx)
    if max(abs(wz), abs(previous_wz)) > 0.01:
        if sum(math.hypot(x, y) < env.turn_radius for x, y in external) >= env.min_hits:
            return "obstacle_in_turn_envelope"
    if vx > 0.001:
        stopping_x = env.half_length + env.stop_margin + vx * env.stop_time
        if sum(-env.half_length <= x <= stopping_x and abs(y) < env.half_corridor
               for x, y in external) >= env.min_hits:
            return "obstacle_in_front_envelope"
        # Missing returns may be glass, occlusion or a dead sensor: do not drive blind.
        if sum(x > env.half_length and abs(math.atan2(y, x)) < math.pi / 4
               for x, y in external) < env.min_front_returns:
            return "insufficient_front_returns"
    return ""


def rear_obstacle_reason(points, speed, previous_speed=0.0, env=DEFAULT):
    """Return a stop reason for reversing, or "" when it is safe."""
    external = _external_points(points, env)
    back_speed = max(abs(speed), abs(previous_speed))
    stopping_back_x = env.half_length + env.stop_margin + back_speed * env.stop_time
    if sum(-stopping_back_x <= x <= env.half_length and abs(y) < env.half_corridor
           for x, y in external) >= env.min_hits:
        return "obstacle_in_rear_envelope"
    if sum(x < -env.half_length and abs(math.atan2(y, -x)) < math.pi / 4
           for x, y in external) < env.min_front_returns:
        return "insufficient_rear_returns"
    return ""


def scan_points(ranges, angle_min, increment, minimum, maximum,
                translation=(0.0, 0.0, 0.0), rotation=(0.0, 0.0, 0.0, 1.0),
                min_height=-math.inf):
    """Project valid ranges into base_footprint as (x, y).

    translation/rotation is the full laser -> base_footprint transform
    (quaternion x, y, z, w). Points whose height is below min_height are
    dropped: on a balancing robot a pitched scan plane hits the floor.
    """
    tx, ty, tz = translation
    qx, qy, qz, qw = rotation
    # First two columns of the rotation matrix (the scan has z = 0 in the laser frame).
    r00, r01 = 1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw)
    r10, r11 = 2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz)
    r20, r21 = 2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw)
    points = []
    for i, distance in enumerate(ranges):
        if not (math.isfinite(distance) and minimum <= distance <= maximum):
            continue
        angle = angle_min + i * increment
        lx, ly = distance * math.cos(angle), distance * math.sin(angle)
        if tz + r20 * lx + r21 * ly < min_height:
            continue
        points.append((tx + r00 * lx + r01 * ly, ty + r10 * lx + r11 * ly))
    return points
