"""
Nodo ROS2 Humble — Publicador SIMULADO del encoder AS5047P.
No requiere hardware SPI. Usa as5047p_sim_driver.py.

Topics publicados:
  /as5047p/angle          [std_msgs/Float32]  grados 0.0-360.0
  /as5047p/target_reached [std_msgs/Bool]     True cuando alcanza objetivo

Parametros ROS2:
  publish_rate      (float, default=50.0)   Hz de publicacion
  sim_speed         (float, default=45.0)   Velocidad simulada en deg/s
  target_angle      (float, default=-1.0)   Angulo objetivo (-1 = desactivado)
  angle_tol         (float, default=1.0)    Tolerancia en grados
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool

from as5047p_encoder.as5047p_sim_driver import AS5047PSim


class AS5047PSimNode(Node):

    def __init__(self):
        super().__init__('as5047p_sim_node')

        # ── Parametros ────────────────────────────────────────────────────
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('sim_speed',    45.0)
        self.declare_parameter('target_angle', -1.0)
        self.declare_parameter('angle_tol',    1.0)

        rate_hz = self.get_parameter('publish_rate').value
        speed   = self.get_parameter('sim_speed').value

        # ── Driver simulado ───────────────────────────────────────────────
        self._encoder = AS5047PSim(speed_deg_per_sec=speed)
        self.get_logger().info(
            f'[SIMULACION] AS5047P iniciado a {speed} deg/s | '
            f'publicando a {rate_hz} Hz'
        )

        # ── Publishers ────────────────────────────────────────────────────
        self._pub_angle   = self.create_publisher(Float32, '/as5047p/angle', 10)
        self._pub_reached = self.create_publisher(Bool,    '/as5047p/target_reached', 10)

        # ── Timer ─────────────────────────────────────────────────────────
        self._timer = self.create_timer(1.0 / rate_hz, self._timer_callback)

    def _timer_callback(self):
        angle = self._encoder.read_angle_degrees()

        # Publicar angulo
        msg = Float32()
        msg.data = float(angle)
        self._pub_angle.publish(msg)

        # Verificar objetivo
        target = self.get_parameter('target_angle').value
        tol    = self.get_parameter('angle_tol').value

        if target >= 0.0:
            diff    = abs(angle - target)
            diff    = min(diff, 360.0 - diff)
            reached = diff <= tol

            msg_r      = Bool()
            msg_r.data = reached
            self._pub_reached.publish(msg_r)

            if reached:
                self.get_logger().info(
                    f'[SIM] Objetivo alcanzado: {angle:.2f} deg '
                    f'(target={target}, tol=+-{tol})',
                    throttle_duration_sec=1.0
                )

        self.get_logger().debug(
            f'[SIM] Angulo: {angle:.2f} deg',
            throttle_duration_sec=0.5
        )

    def destroy_node(self):
        self._encoder.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AS5047PSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
