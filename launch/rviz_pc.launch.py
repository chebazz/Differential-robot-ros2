"""
rviz_pc.launch.py  —  RViz liviano para visualización remota por WiFi

Lanzar en la PC (no en la Raspberry):
  export ROS_DOMAIN_ID=42
  export ROS_STATIC_PEERS=192.168.0.18
  source /opt/ros/jazzy/setup.bash
  source ~/dev_ws/install/setup.bash
  ros2 launch my_bot rviz_pc.launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('my_bot')
    rviz_config = os.path.join(pkg, 'config', 'rviz_pc.rviz')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        parameters=[{'use_sim_time': False}],
    )

    return LaunchDescription([rviz])
