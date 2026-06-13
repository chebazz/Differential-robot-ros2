import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time')

    rtabmap = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,

            # --- Suscripciones RGB+Depth ---
            'subscribe_depth': True,
            'subscribe_rgb': True,
            'subscribe_stereo': False,
            'subscribe_scan': False,
            'subscribe_odom_info': False,

            # --- QoS: kinect_ros2 publica con sensor QoS (BEST_EFFORT) ---
            'qos': 2,
            'qos_image': 2,
            'qos_camera_info': 2,

            # --- Frames ---
            'frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'map_frame_id': 'map',
            'publish_tf': True,

            # --- Sincronizacion aproximada (RGB ~10 Hz, Depth ~28 Hz) ---
            'approx_sync': True,
            'approx_sync_max_interval': 0.5,

            # --- Modo 2D ---
            'Reg/Force3DoF': 'true',

            # --- Loop closure ---
            'Vis/MinInliers': '10',
            'RGBD/OptimizeMaxError': '3.0',
            'RGBD/OptimizeFromGraphEnd': 'false',

            # --- Actualizar mapa solo cuando el robot se mueve ---
            'RGBD/LinearUpdate': '0.1',
            'RGBD/AngularUpdate': '0.1',

            # --- Nube de puntos 3D ---
            'cloud_output_voxel_size': 0.05,
            'cloud_max_depth': 4.0,
            'cloud_min_depth': 0.4,
            'cloud_voxel_size': 0.05,

            # --- Grid 2D para Nav2 ---
            'Grid/RayTracing': 'true',
            'Grid/3D': 'false',
            'Grid/RangeMax': '4.0',
            'Grid/RangeMin': '0.4',
            'Grid/CellSize': '0.05',
            'Grid/MaxGroundHeight': '0.1',
            'Grid/MaxObstacleHeight': '1.5',

            # --- Features visuales ---
            'Kp/MaxDepth': '4.0',
            'Kp/MaxFeatures': '400',
            'Kp/DetectorStrategy': '6',  # GFTT

            # --- Memoria ---
            'Mem/IncrementalMemory': 'true',
            'Mem/InitWMWithAllNodes': 'false',

            # --- Base de datos ---
            'database_path': '~/.ros/rtabmap.db',
        }],
        remappings=[
            ('rgb/image',       '/kinect/image_relay'),
            ('rgb/camera_info', '/kinect/depth/camera_info_relay'),
            ('depth/image',     '/kinect/depth/image_relay'),
            ('odom',            '/odom'),
            ('map',             '/map'),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Usar tiempo de simulacion'),
        rtabmap,
    ])
