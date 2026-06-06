import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time')

    # ---------------------------------------------------------------
    # RTAB-Map — SLAM RGBD para Kinect 360
    #
    # Consume directamente la imagen RGB + depth de la Kinect.
    # Publica:
    #   /map                    → grid 2D para Nav2
    #   /rtabmap/cloud_map      → nube de puntos 3D acumulada
    #   /tf: map → odom         → transformada de localizacion
    # ---------------------------------------------------------------
    rtabmap = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,

            # --- Suscripciones ---
            'subscribe_depth': True,
            'subscribe_rgb': True,
            'subscribe_stereo': False,
            'subscribe_scan': False,
            'subscribe_odom_info': False,

            # --- Frames ---
            'frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'map_frame_id': 'map',
            'publish_tf': True,

            # --- Sincronizacion aproximada (RGB y depth no tienen mismo stamp exacto) ---
            'approx_sync': True,
            'approx_sync_max_interval': 0.1,

            # --- Modo 2D: robot diferencial en plano (x, y, yaw) ---
            # Esto reduce carga de CPU y es suficiente para navegacion 2D
            'Reg/Force3DoF': 'true',

            # --- Grid de ocupacion 2D para Nav2 ---
            'Grid/RayTracing': 'true',
            'Grid/3D': 'false',
            'Grid/RangeMax': '8.0',
            'Grid/RangeMin': '0.4',
            'Grid/CellSize': '0.05',

            # --- Actualizacion del mapa ---
            'RGBD/LinearUpdate': '0.1',
            'RGBD/AngularUpdate': '0.1',
            'RGBD/OptimizeFromGraphEnd': 'false',
            'RGBD/NeighborLinkRefining': 'false',  # true usa mas CPU
            'RGBD/ProximityBySpace': 'true',

            # --- Rango util de la Kinect 360 ---
            'Kp/MaxDepth': '4.0',
            'Kp/MaxFeatures': '400',
            'Kp/DetectorStrategy': '6',  # GFTT - rapido y robusto

            # --- Cierre de bucle ---
            'Mem/IncrementalMemory': 'true',
            'Mem/InitWMWithAllNodes': 'false',
            'Mem/RehearsalSimilarity': '0.45',

            # --- Base de datos (guarda el mapa entre sesiones) ---
            'database_path': '~/.ros/rtabmap.db',
        }],
        remappings=[
            # Entrada: imagen RGB de la Kinect
            ('rgb/image',       '/kinect/image_raw'),
            ('rgb/camera_info', '/kinect/depth/camera_info'),
            # Entrada: imagen de profundidad
            ('depth/image',     '/kinect/depth/image_raw'),
            # Entrada: odometria de las ruedas
            ('odom',            '/odom'),
            # Salida: grid 2D para Nav2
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
