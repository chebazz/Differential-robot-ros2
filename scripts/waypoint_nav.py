#!/usr/bin/env python3
"""
Navegacion por waypoints multiples para my_bot.

Uso:
  ros2 run my_bot waypoint_nav.py

Define los waypoints en la lista WAYPOINTS al final del archivo.
Cada waypoint es (x, y, yaw_grados) en el frame 'map'.
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration

from nav2_msgs.action import FollowWaypoints
from geometry_msgs.msg import PoseStamped
from tf_transformations import quaternion_from_euler
import math
import sys


def make_pose(x: float, y: float, yaw_deg: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = 0.0
    yaw_rad = math.radians(yaw_deg)
    q = quaternion_from_euler(0.0, 0.0, yaw_rad)
    pose.pose.orientation.x = q[0]
    pose.pose.orientation.y = q[1]
    pose.pose.orientation.z = q[2]
    pose.pose.orientation.w = q[3]
    return pose


class WaypointNavigator(Node):
    def __init__(self):
        super().__init__('waypoint_navigator')
        self._client = ActionClient(self, FollowWaypoints, '/follow_waypoints')

    def send_waypoints(self, waypoints: list):
        self.get_logger().info(f'Esperando al servidor /follow_waypoints...')
        self._client.wait_for_server()

        goal = FollowWaypoints.Goal()
        goal.poses = waypoints

        self.get_logger().info(f'Enviando {len(waypoints)} waypoints...')
        for i, wp in enumerate(waypoints):
            self.get_logger().info(
                f'  [{i+1}] x={wp.pose.position.x:.2f}  y={wp.pose.position.y:.2f}')

        future = self._client.send_goal_async(goal, feedback_callback=self._feedback)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rechazado por el servidor')
            return

        self.get_logger().info('Goal aceptado, navegando...')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result().result
        missed = result.missed_waypoints
        if missed:
            self.get_logger().warn(f'Waypoints no alcanzados: {list(missed)}')
        else:
            self.get_logger().info('Todos los waypoints alcanzados.')

    def _feedback(self, feedback_msg):
        fb = feedback_msg.feedback
        self.get_logger().info(
            f'  -> Waypoint actual: {fb.current_waypoint + 1}')


# ---------------------------------------------------------------
# DEFINE TUS WAYPOINTS AQUI: (x, y, orientacion_en_grados)
# Las coordenadas son en metros en el frame 'map'.
# Puedes leer las coordenadas desde RViz: usa "Publish Point"
# y haz click en el mapa para ver las coordenadas en el terminal.
# ---------------------------------------------------------------
WAYPOINTS = [
    (1.0,  0.0,   0.0),   # Waypoint 1
    (1.0,  1.5,  90.0),   # Waypoint 2
    (0.0,  1.5, 180.0),   # Waypoint 3
    (0.0,  0.0, -90.0),   # Waypoint 4 (regreso al origen)
]


def main():
    rclpy.init()
    navigator = WaypointNavigator()

    poses = [make_pose(x, y, yaw) for x, y, yaw in WAYPOINTS]

    # Añadir timestamp actual a cada pose
    now = navigator.get_clock().now().to_msg()
    for p in poses:
        p.header.stamp = now

    try:
        navigator.send_waypoints(poses)
    except KeyboardInterrupt:
        navigator.get_logger().info('Cancelado por el usuario.')
    finally:
        navigator.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
