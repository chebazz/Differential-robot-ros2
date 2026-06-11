import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    pkg_share = get_package_share_directory('my_bot')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    common = [params_file, {'use_sim_time': use_sim_time}]

    # Cadena de velocidad correcta (respeta twist_mux):
    #   controller_server  →  cmd_vel_nav_raw
    #   velocity_smoother  →  cmd_vel_nav
    #   twist_mux          →  cmd_vel  (joystick prioridad 100 > nav prioridad 10)

    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother',
    ]

    controller_server = Node(
        package='nav2_controller', executable='controller_server',
        name='controller_server', output='screen',
        parameters=common,
        remappings=[('cmd_vel', 'cmd_vel_nav_raw')])

    smoother_server = Node(
        package='nav2_smoother', executable='smoother_server',
        name='smoother_server', output='screen', parameters=common)

    planner_server = Node(
        package='nav2_planner', executable='planner_server',
        name='planner_server', output='screen', parameters=common)

    behavior_server = Node(
        package='nav2_behaviors', executable='behavior_server',
        name='behavior_server', output='screen',
        parameters=common,
        remappings=[('cmd_vel', 'cmd_vel_nav_raw')])

    bt_navigator = Node(
        package='nav2_bt_navigator', executable='bt_navigator',
        name='bt_navigator', output='screen', parameters=common)

    waypoint_follower = Node(
        package='nav2_waypoint_follower', executable='waypoint_follower',
        name='waypoint_follower', output='screen', parameters=common)

    # velocity_smoother: suaviza aceleracion antes de entrar a twist_mux
    velocity_smoother = Node(
        package='nav2_velocity_smoother', executable='velocity_smoother',
        name='velocity_smoother', output='screen',
        parameters=common,
        remappings=[
            ('cmd_vel',         'cmd_vel_nav_raw'),   # entrada: viene del controller
            ('cmd_vel_smoothed', 'cmd_vel_nav'),       # salida: va al twist_mux
        ])

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': lifecycle_nodes,
        }])

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Usar tiempo de simulacion'),
        controller_server,
        smoother_server,
        planner_server,
        behavior_server,
        bt_navigator,
        waypoint_follower,
        velocity_smoother,
        lifecycle_manager,
    ])
