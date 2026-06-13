"""
launch_real.launch.py  —  Robot físico (sin Gazebo)

Cadena de arranque:
  RSP (URDF)
  → arduino_driver  (/cmd_vel → serial → Arduino → /odom)
  → kinect_only     (Kinect 360 → /kinect/points + /scan)
  → joystick        (PS4 → /cmd_vel_joy)
  → twist_mux       (/cmd_vel_joy|/cmd_vel_nav → /cmd_vel)
  → slam_toolbox    (SLAM 2D con /scan)
  → navigation      (Nav2)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('my_bot')

    # ── Argumentos ───────────────────────────────────────────
    serial_port_arg = DeclareLaunchArgument(
        'serial_port', default_value='/dev/ttyUSB0',
        description='Puerto serial del Arduino Nano')

    # ── Robot State Publisher ─────────────────────────────────
    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'rsp.launch.py')),
        launch_arguments={'use_sim_time': 'false'}.items())

    # ── Driver Arduino (motores + odometría) ──────────────────
    arduino_driver = Node(
        package='my_bot',
        executable='arduino_driver.py',
        name='arduino_driver',
        output='screen',
        parameters=[{
            'serial_port':         LaunchConfiguration('serial_port'),
            'baud_rate':           57600,
            'wheel_radius':        0.05,
            'wheel_sep':           0.35,
            'ticks_per_rev_left':  7985,
            'ticks_per_rev_right': 4639,
        }])

    # ── Kinect 360 (delay 5s para que el USB esté listo) ─────
    kinect = TimerAction(
        period=5.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg, 'launch', 'kinect_only.launch.py')))])

    # ── Joystick PS4 ──────────────────────────────────────────
    joystick = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'joystick.launch.py')),
        launch_arguments={'use_sim_time': 'false'}.items())

    # ── Twist Mux ─────────────────────────────────────────────
    twist_mux = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        parameters=[os.path.join(pkg, 'config', 'twist_mux.yaml'),
                    {'use_sim_time': False}],
        remappings=[('cmd_vel_out', '/cmd_vel')])

    # ── RTAB-Map (SLAM 2D con /scan) ──────────────────────────
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'rtabmap.launch.py')),
        launch_arguments={'use_sim_time': 'false'}.items())

    # ── Nav2 ──────────────────────────────────────────────────
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'navigation.launch.py')),
        launch_arguments={'use_sim_time': 'false'}.items())

    return LaunchDescription([
        serial_port_arg,
        rsp,
        arduino_driver,
        kinect,
        joystick,
        twist_mux,
        slam,
        navigation,
    ])
