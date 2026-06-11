#!/usr/bin/env python3
"""
Navegacion por waypoints multiples para my_bot.

Uso:
  ros2 run my_bot waypoint_nav.py

Define los waypoints en la lista WAYPOINTS al final del archivo.
Cada waypoint es (x, y, yaw_grados) en el frame 'map'.
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import FollowWaypoints
from geometry_msgs.msg import PoseStamped


def yaw_to_quaternion(yaw_rad: float):
    """Convierte yaw (radianes) a quaternion (x, y, z, w)."""
    return (0.0, 0.0, math.sin(yaw_rad / 2.0), math.cos(yaw_rad / 2.0))


def make_pose(x: float, y: float, yaw_deg: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0
    qx, qy, qz, qw = yaw_to_quaternion(math.radians(yaw_deg))
    pose.pose.orientation.x = qx
    pose.pose.orientation.y = qy
    pose.pose.orientation.z = qz
    pose.pose.orientation.w = qw
    return pose


class WaypointNavigator(Node):
    def __init__(self):
        super().__init__('waypoint_navigator')
        self._client = ActionClient(self, FollowWaypoints, '/follow_waypoints')

    def send_waypoints(self, waypoints: list):
        self.get_logger().info('Esperando al servidor /follow_waypoints...')
        self._client.wait_for_server()

        goal = FollowWaypoints.Goal()
        goal.poses = waypoints

        self.get_logger().info(f'Enviando {len(waypoints)} waypoints:')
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

        missed = result_future.result().result.missed_waypoints
        if missed:
            self.get_logger().warn(f'Waypoints no alcanzados: {list(missed)}')
        else:
            self.get_logger().info('Todos los waypoints alcanzados.')

    def _feedback(self, feedback_msg):
        idx = feedback_msg.feedback.current_waypoint
        self.get_logger().info(f'  -> Dirigiendose al waypoint {idx + 1}')


# ---------------------------------------------------------------
# DEFINE TUS WAYPOINTS AQUI: (x, y, orientacion_en_grados)
# Las coordenadas son en metros en el frame 'map'.
# Para obtener coordenadas: activa "Publish Point" en RViz y haz
# click en el mapa — las coordenadas aparecen en el terminal.
# ---------------------------------------------------------------
WAYPOINTS = [
    (1.0,  0.0,   0.0),
    (1.0,  1.5,  90.0),
    (0.0,  1.5, 180.0),
    (0.0,  0.0, -90.0),
]


def main():
    rclpy.init()
    navigator = WaypointNavigator()

    now = navigator.get_clock().now().to_msg()
    poses = []
    for x, y, yaw in WAYPOINTS:
        p = make_pose(x, y, yaw)
        p.header.stamp = now
        poses.append(p)

    try:
        navigator.send_waypoints(poses)
    except KeyboardInterrupt:
        navigator.get_logger().info('Cancelado por el usuario.')
    finally:
        navigator.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
