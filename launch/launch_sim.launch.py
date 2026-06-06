import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from launch_ros.actions import Node


def generate_launch_description():

    package_name = 'my_bot'
    pkg_share = get_package_share_directory(package_name)

    world_arg = DeclareLaunchArgument(
        'world',
        default_value='obstacles.world',
        description='Nombre del archivo .world dentro de worlds/ (ej: empty.world, obstacles.world)'
    )

    # ---------------------------------------------------------------
    # Robot State Publisher (publica el URDF y los TF del robot)
    # ---------------------------------------------------------------
    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'rsp.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true'
        }.items()
    )

    # ---------------------------------------------------------------
    # Mundo de Gazebo (seleccionable por argumento)
    # ---------------------------------------------------------------
    world = PathJoinSubstitution([
        FindPackageShare(package_name), 'worlds', LaunchConfiguration('world')
    ])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments=[('gz_args', ['-r ', world])]
    )

    # ---------------------------------------------------------------
    # Spawn del robot dentro de Gazebo
    # ---------------------------------------------------------------
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'my_bot',
            '-z', '0.05'
        ],
        output='screen'
    )

    # ---------------------------------------------------------------
    # Bridge ROS <-> Gazebo
    #   @ = bidireccional, [ = gz->ros, ] = ros->gz
    # ---------------------------------------------------------------
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            # Reloj de simulacion (imprescindible para use_sim_time)
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            # Comando de velocidad (ROS -> Gazebo)
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            # Odometria y TF (Gazebo -> ROS)
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            # Kinect simulada (Gazebo -> ROS)
            '/kinect_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/kinect_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/kinect_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/kinect_camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        ],
        remappings=[
            # Renombrar a los mismos topics que la Kinect real (kinect_ros2)
            ('/kinect_camera/image', '/kinect/image_raw'),
            ('/kinect_camera/depth_image', '/kinect/depth/image_raw'),
            ('/kinect_camera/camera_info', '/kinect/depth/camera_info'),
            ('/kinect_camera/points', '/kinect/points'),
        ],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # ---------------------------------------------------------------
    # Voxel filter (pcl_ros) - similar a kinect_only.launch.py
    #   /kinect/points -> /kinect/points_filtered con voxel de 2 cm
    # ---------------------------------------------------------------
    voxel_filter = Node(
        package='pcl_ros',
        executable='filter_voxel_grid_node',
        name='voxel_filter',
        remappings=[
            ('input', '/kinect/points'),
            ('output', '/kinect/points_filtered'),
        ],
        parameters=[{
            'leaf_size': 0.02,
            'filter_field_name': 'z',
            'filter_limit_min': 0.1,
            'filter_limit_max': 2.0,
            'use_sim_time': True,
        }],
        output='screen'
    )

    # ---------------------------------------------------------------
    # Depth -> LaserScan (solo para el costmap LOCAL de Nav2)
    # RTAB-Map genera el mapa global; el scan sirve para deteccion
    # de obstaculos en tiempo real en el costmap local.
    # ---------------------------------------------------------------
    depth_to_laser = Node(
        package='depthimage_to_laserscan',
        executable='depthimage_to_laserscan_node',
        name='depth_to_laserscan',
        remappings=[
            ('depth', '/kinect/depth/image_raw'),
            ('depth_camera_info', '/kinect/depth/camera_info'),
            ('scan', '/scan'),
        ],
        parameters=[{
            'scan_height': 20,
            'scan_time': 0.1,
            'range_min': 0.4,
            'range_max': 8.0,
            'output_frame': 'base_link',
            'use_sim_time': True,
        }],
        output='screen'
    )

    # ---------------------------------------------------------------
    # Twist Mux (arbitra joystick vs navegacion -> /cmd_vel)
    # ---------------------------------------------------------------
    twist_mux_params = os.path.join(pkg_share, 'config', 'twist_mux.yaml')
    twist_mux = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        parameters=[twist_mux_params, {'use_sim_time': True}],
        remappings=[('/cmd_vel_out', '/cmd_vel')],
        output='screen'
    )

    return LaunchDescription([
        world_arg,
        rsp,
        gazebo,
        spawn_entity,
        bridge,
        voxel_filter,
        depth_to_laser,
        twist_mux,
    ])
