from launch_ros.actions.node import Node
from launch.launch_description import LaunchDescription
from launch_ros.actions import Node as RosNode

def generate_launch_description():
    return LaunchDescription(
        [
            # Nodo principal Kinect
            Node(
                package="kinect_ros2",
                executable="kinect_ros2_node",
                name="kinect_ros2",
                namespace="kinect",
                output="screen",
            ),
            # Relay: republica imagenes con QoS RELIABLE para RTAB-Map
            RosNode(
                package="topic_tools",
                executable="relay",
                name="relay_rgb",
                arguments=["/kinect/image_raw", "/kinect/image_relay"],
                parameters=[{"reliability": "reliable"}],
            ),
            RosNode(
                package="topic_tools",
                executable="relay",
                name="relay_depth",
                arguments=["/kinect/depth/image_raw", "/kinect/depth/image_relay"],
                parameters=[{"reliability": "reliable"}],
            ),
            RosNode(
                package="topic_tools",
                executable="relay",
                name="relay_camera_info",
                arguments=["/kinect/depth/camera_info", "/kinect/depth/camera_info_relay"],
                parameters=[{"reliability": "reliable"}],
            ),
            # TF frames
            RosNode(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="kinect_base_tf",
                arguments=["0", "0", "0", "0", "0", "0", "base_link", "kinect_link"],
            ),
            RosNode(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="kinect_depth_tf",
                arguments=["0", "0", "0", "0", "0", "0", "kinect_link", "kinect_depth"],
            ),
            RosNode(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="kinect_depth_optical_tf",
                arguments=["0", "0", "0", "-1.5707963", "0", "-1.5707963", "kinect_depth", "kinect_depth_optical_frame"],
            ),
            # Voxel filter - reduce point cloud
            RosNode(
                package="pcl_ros",
                executable="filter_voxel_grid_node",
                name="voxel_filter",
                remappings=[
                    ("input", "/kinect/points"),
                    ("output", "/kinect/points_filtered"),
                ],
                parameters=[{
                    "leaf_size": 0.03,
                    "filter_field_name": "z",
                    "filter_limit_min": 0.5,
                    "filter_limit_max": 2.0,
                }],
            ),
            # Throttle point cloud
            RosNode(
                package="topic_tools",
                executable="throttle",
                name="pointcloud_throttle",
                arguments=["messages", "/kinect/points_filtered", "5.0", "/kinect/points_throttled"],
            ),
            # Depth to LaserScan
            RosNode(
                package="depthimage_to_laserscan",
                executable="depthimage_to_laserscan_node",
                name="depth_to_laser",
                remappings=[
                    ("depth", "/kinect/depth/image_raw"),
                    ("depth_camera_info", "/kinect/depth/camera_info"),
                    ("scan", "/scan"),
                ],
                parameters=[{
                    "scan_height": 10,
                    "scan_time": 0.033,
                    "range_min": 0.45,
                    "range_max": 4.5,
                    "output_frame": "kinect_depth",
                }],
            ),
        ]
    )
