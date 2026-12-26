"""Lidar driver + laser TF + scan safety gate.

Default numbers are the ORIGINAL FishBot 4WD calibration (fishbot.urdf joint
base_link_to_laser_frame); re-measure them on a new vehicle.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory('lidar_avoidance')) / 'config' / 'scan_gate.yaml'
    args = [
        # Driver
        ('protocol', 'net', 'net: lidar board connects over TCP/UDP; serial: USB/UART'),
        ('socket_port', '8889', 'TCP/UDP listen port in net mode'),
        ('serial_port', '/dev/ttyUSB0', 'device in serial mode'),
        ('baudrate', '115200', 'serial baudrate'),
        ('laser_type', '2', '1=X2 2=X2K 3=X2N 5=M1C1 (0=auto detect)'),
        ('frame_id', 'laser_frame', 'LaserScan header.frame_id'),
        # TF: base_footprint -> base_link -> laser_frame (metres / radians)
        ('publish_base_tf', 'true',
         'static base_footprint->base_link; set false if the robot already publishes it'),
        ('base_z', '0.075', 'base_link height above base_footprint'),
        ('laser_x', '-0.090', 'laser x in base_link (forward)'),
        ('laser_y', '0.0', 'laser y in base_link (left)'),
        ('laser_z', '0.070', 'laser z in base_link (0.145 m above ground on the original car)'),
        ('laser_roll', '0.0', ''),
        ('laser_pitch', '0.0', ''),
        ('laser_yaw', '0.0', 'rotation of the laser 0 deg ray from vehicle forward'),
        ('start_gate', 'true', 'start the /cmd_vel safety gate'),
        ('gate_params', str(config), 'scan_gate yaml'),
    ]
    a = {name: Arg(name) for name, _, _ in args}
    return LaunchDescription([
        *[DeclareLaunchArgument(n, default_value=v, description=d) for n, v, d in args],
        Node(
            package='ydlidar', executable='ydlidar_node', name='ydlidar_node', output='screen',
            parameters=[{
                'protocol': a['protocol'],
                'socket_port': ParameterValue(a['socket_port'], value_type=int),
                'port': a['serial_port'],
                'baudrate': ParameterValue(a['baudrate'], value_type=int),
                'laser_type': ParameterValue(a['laser_type'], value_type=int),
                'frame_id': a['frame_id'],
            }],
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='base_link_static_tf', condition=IfCondition(a['publish_base_tf']),
            arguments=['--z', a['base_z'],
                       '--frame-id', 'base_footprint', '--child-frame-id', 'base_link'],
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher', name='laser_static_tf',
            arguments=['--x', a['laser_x'], '--y', a['laser_y'], '--z', a['laser_z'],
                       '--roll', a['laser_roll'], '--pitch', a['laser_pitch'],
                       '--yaw', a['laser_yaw'],
                       '--frame-id', 'base_link', '--child-frame-id', a['frame_id']],
        ),
        Node(
            package='lidar_avoidance', executable='scan_gate', name='lidar_scan_gate',
            output='screen', parameters=[a['gate_params']], condition=IfCondition(a['start_gate']),
        ),
    ])
