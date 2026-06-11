#!/usr/bin/env python3
"""
Navegacion interactiva por waypoints desde RViz.

Uso:
  ros2 run my_bot waypoint_interactive.py

1. Corre este script en un terminal
2. En RViz selecciona el SEGUNDO "2D Goal Pose" (topic /waypoint_pose)
   en el panel "Tool Properties"
   -> Cada click se agrega a la lista sin mover el robot
3. Cuando hayas marcado todos los puntos, presiona ENTER en el terminal
4. El robot navegara hacia cada punto en orden
5. Presiona Ctrl+C para cancelar en cualquier momento
"""

import threading
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import FollowWaypoints
from geometry_msgs.msg import PoseStamped


class InteractiveWaypointNavigator(Node):
    def __init__(self):
        super().__init__('interactive_waypoint_navigator')
        self._client = ActionClient(self, FollowWaypoints, '/follow_waypoints')
        self._waypoints = []
        self._lock = threading.Lock()

        self._sub = self.create_subscription(
            PoseStamped,
            '/waypoint_pose',
            self._goal_callback,
            10)

        self.get_logger().info('===========================================')
        self.get_logger().info('  Navegacion interactiva por waypoints')
        self.get_logger().info('===========================================')
        self.get_logger().info('En RViz: usa el 2do "2D Goal Pose" (topic /waypoint_pose)')
        self.get_logger().info('Presiona ENTER en este terminal para navegar')
        self.get_logger().info('Presiona Ctrl+C para salir')
        self.get_logger().info('-------------------------------------------')

    def _goal_callback(self, msg: PoseStamped):
        with self._lock:
            self._waypoints.append(msg)
            n = len(self._waypoints)
            x = msg.pose.position.x
            y = msg.pose.position.y
            self.get_logger().info(f'[+] Waypoint {n} agregado: x={x:.2f} y={y:.2f}')

    def send_waypoints(self):
        with self._lock:
            waypoints = list(self._waypoints)

        if not waypoints:
            self.get_logger().warn('No hay waypoints. Haz click en el mapa primero.')
            return

        self.get_logger().info(f'Enviando {len(waypoints)} waypoints al robot...')
        self._client.wait_for_server()

        goal = FollowWaypoints.Goal()
        goal.poses = waypoints

        future = self._client.send_goal_async(goal, feedback_callback=self._feedback)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rechazado')
            return

        self.get_logger().info('Navegando...')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        missed = result_future.result().result.missed_waypoints
        if missed:
            indices = [m.index + 1 for m in missed]
            self.get_logger().warn(f'Waypoints no alcanzados: {indices}')
        else:
            self.get_logger().info('Ruta completada.')

        # Limpiar lista para la proxima ruta
        with self._lock:
            self._waypoints.clear()
        self.get_logger().info('Lista limpiada. Puedes agregar nuevos waypoints.')

    def _feedback(self, feedback_msg):
        pass  # silencioso durante la navegacion


def input_thread(navigator: InteractiveWaypointNavigator, stop_event: threading.Event):
    """Hilo separado que espera ENTER del usuario."""
    while not stop_event.is_set():
        try:
            input()  # Espera ENTER
            if not stop_event.is_set():
                navigator.send_waypoints()
        except EOFError:
            break


def main():
    rclpy.init()
    navigator = InteractiveWaypointNavigator()

    stop_event = threading.Event()
    t = threading.Thread(target=input_thread, args=(navigator, stop_event), daemon=True)
    t.start()

    try:
        rclpy.spin(navigator)
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        navigator.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
