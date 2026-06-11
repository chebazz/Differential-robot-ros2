#!/usr/bin/env python3
"""
Driver ROS2 para el Arduino Nano con L298N y encoders JGA25-370.

Protocolo serial:
  TX → Arduino : "m <izq> <der>\n"   (PWM -255..255)
  RX ← Arduino : "e <izq> <der>\n"   (ticks acumulados)

Parámetros (ros2 param o launch):
  serial_port        : /dev/ttyUSB0
  baud_rate          : 57600
  wheel_radius       : 0.05   [m]   -- del URDF
  wheel_sep          : 0.35   [m]   -- separacion entre ruedas (URDF: 0.175*2)
  ticks_per_rev_left : 7985         -- medido: 87836 ticks / 11 vueltas
  ticks_per_rev_right: 4639         -- medido: 51029 ticks / 11 vueltas
  max_pwm            : 255
"""

import math
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class ArduinoDriver(Node):
    def __init__(self):
        super().__init__('arduino_driver')

        # Parámetros configurables
        self.declare_parameter('serial_port',         '/dev/ttyUSB0')
        self.declare_parameter('baud_rate',           57600)
        self.declare_parameter('wheel_radius',        0.05)
        self.declare_parameter('wheel_sep',           0.35)
        self.declare_parameter('ticks_per_rev_left',  7985)
        self.declare_parameter('ticks_per_rev_right', 4639)
        self.declare_parameter('max_pwm',             255)

        port  = self.get_parameter('serial_port').value
        baud  = self.get_parameter('baud_rate').value
        self.r       = self.get_parameter('wheel_radius').value
        self.d       = self.get_parameter('wheel_sep').value
        self.tpr_l   = self.get_parameter('ticks_per_rev_left').value
        self.tpr_r   = self.get_parameter('ticks_per_rev_right').value
        self.max_pwm = self.get_parameter('max_pwm').value

        # Estado odometría
        self.x   = 0.0
        self.y   = 0.0
        self.yaw = 0.0
        self.prev_left  = None
        self.prev_right = None

        # Serial
        try:
            self.ser = serial.Serial(port, baud, timeout=0.1)
            self.get_logger().info(f'Puerto serial abierto: {port} @ {baud}')
        except serial.SerialException as e:
            self.get_logger().fatal(f'No se pudo abrir {port}: {e}')
            raise

        # ROS
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_br    = TransformBroadcaster(self)
        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 10)

        # Timer principal a 20 Hz
        self.create_timer(0.05, self._loop)

    # ── Comando de velocidad ──────────────────────────────────
    def _cmd_cb(self, msg: Twist):
        vl = msg.linear.x - msg.angular.z * self.d / 2.0
        vr = msg.linear.x + msg.angular.z * self.d / 2.0

        # Velocidad máxima teórica = max_pwm/255 * v_max_hardware
        # Usamos normalización simple: escala a PWM
        v_max = 0.26  # m/s (coincide con nav2_params max_vel_x)
        l_pwm = int(vl / v_max * self.max_pwm)
        r_pwm = int(vr / v_max * self.max_pwm)
        l_pwm = max(-self.max_pwm, min(self.max_pwm, l_pwm))
        r_pwm = max(-self.max_pwm, min(self.max_pwm, r_pwm))

        try:
            self.ser.write(f'm {l_pwm} {r_pwm}\n'.encode())
        except serial.SerialException as e:
            self.get_logger().error(f'Error serial write: {e}')

    # ── Loop principal: leer encoder y publicar odom ──────────
    def _loop(self):
        try:
            line = self.ser.readline().decode('ascii', errors='ignore').strip()
        except serial.SerialException as e:
            self.get_logger().error(f'Error serial read: {e}')
            return

        if not line.startswith('e '):
            return

        parts = line.split()
        if len(parts) != 3:
            return

        try:
            left_ticks  = int(parts[1])
            right_ticks = int(parts[2])
        except ValueError:
            return

        if self.prev_left is None:
            self.prev_left  = left_ticks
            self.prev_right = right_ticks
            return

        # Distancia recorrida por cada rueda
        dl = (left_ticks  - self.prev_left)  / self.tpr_l * 2 * math.pi * self.r
        dr = (right_ticks - self.prev_right) / self.tpr_r * 2 * math.pi * self.r
        self.prev_left  = left_ticks
        self.prev_right = right_ticks

        dc    = (dl + dr) / 2.0
        dyaw  = (dr - dl) / self.d

        self.x   += dc * math.cos(self.yaw + dyaw / 2.0)
        self.y   += dc * math.sin(self.yaw + dyaw / 2.0)
        self.yaw += dyaw

        now = self.get_clock().now().to_msg()
        self._publish_odom(now, dc, dyaw)
        self._publish_tf(now)

    def _publish_odom(self, stamp, dc, dyaw):
        dt = 0.05  # período del timer
        vx = dc   / dt
        wz = dyaw / dt

        qz = math.sin(self.yaw / 2.0)
        qw = math.cos(self.yaw / 2.0)

        msg = Odometry()
        msg.header.stamp    = stamp
        msg.header.frame_id = 'odom'
        msg.child_frame_id  = 'base_link'
        msg.pose.pose.position.x  = self.x
        msg.pose.pose.position.y  = self.y
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.twist.twist.linear.x  = vx
        msg.twist.twist.angular.z = wz
        self.odom_pub.publish(msg)

    def _publish_tf(self, stamp):
        t = TransformStamped()
        t.header.stamp    = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id  = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z    = math.sin(self.yaw / 2.0)
        t.transform.rotation.w    = math.cos(self.yaw / 2.0)
        self.tf_br.sendTransform(t)

    def destroy_node(self):
        try:
            self.ser.write(b'm 0 0\n')
            self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = ArduinoDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
