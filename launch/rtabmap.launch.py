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

            # --- Sincronizacion aproximada ---
            'approx_sync': True,
            'approx_sync_max_interval': 0.2,

            # --- Modo 2D: robot diferencial en plano x,y,yaw ---
            'Reg/Force3DoF': 'true',

            # --- Confiar en la odometria de ruedas (Gazebo es perfecta) ---
            # RTAB-Map usara vision solo para cierre de bucle, no para corregir odom
            'Vis/MinInliers': '15',           # exige mas inliers para aceptar loop closure
            'RGBD/OptimizeMaxError': '3.0',   # rechaza correcciones muy grandes
            'RGBD/OptimizeFromGraphEnd': 'false',

            # --- Actualizacion del mapa (solo mueve el robot, no con el robot quieto) ---
            'RGBD/LinearUpdate': '0.1',
            'RGBD/AngularUpdate': '0.1',

            # --- Nube de puntos 3D: activar publicacion ---
            'cloud_output_voxel_size': '0.05',  # resolucion 5 cm
            'cloud_max_depth': '4.0',
            'cloud_min_depth': '0.4',
            'cloud_voxel_size': '0.05',

            # --- Grid 2D para Nav2 ---
            'Grid/RayTracing': 'true',
            'Grid/3D': 'false',
            'Grid/RangeMax': '8.0',
            'Grid/RangeMin': '0.4',
            'Grid/CellSize': '0.05',
            'Grid/MaxGroundHeight': '0.1',
            'Grid/MaxObstacleHeight': '1.5',

            # --- Features visuales (Kinect tiene FOV limitado) ---
            'Kp/MaxDepth': '4.0',
            'Kp/MaxFeatures': '400',
            'Kp/DetectorStrategy': '6',  # GFTT - rapido

            # --- Memoria ---
            'Mem/IncrementalMemory': 'true',
            'Mem/InitWMWithAllNodes': 'false',

            # --- Base de datos ---
            'database_path': '~/.ros/rtabmap.db',
        }],
        remappings=[
            ('rgb/image',       '/kinect/image_raw'),
            ('rgb/camera_info', '/kinect/depth/camera_info'),
            ('depth/image',     '/kinect/depth/image_raw'),
            ('odom',            '/odom'),
            ('map',             '/map'),
        ],
    )

    # Nodo de nube de puntos: convierte la base de datos de RTAB-Map
    # en un PointCloud2 publicado en /rtabmap/cloud_map
    rtabmap_viz_cloud = Node(
        package='rtabmap_util',
        executable='point_cloud_xyz',
        name='rtabmap_point_cloud',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'decimation': 4,       # toma 1 de cada 4 pixels (menos carga)
            'max_depth': 4.0,
            'min_depth': 0.4,
            'voxel_size': 0.05,
        }],
        remappings=[
            ('depth/image',     '/kinect/depth/image_raw'),
            ('depth/camera_info', '/kinect/depth/camera_info'),
            ('cloud',           '/kinect/points_xyz'),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Usar tiempo de simulacion'),
        rtabmap,
        rtabmap_viz_cloud,
    ])
