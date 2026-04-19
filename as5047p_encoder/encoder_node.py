"""
Nodo ROS2 Humble — Publicador de angulo del encoder AS5047P.

Topics publicados:
  /as5047p/angle          [std_msgs/Float32]  grados 0.0-360.0
  /as5047p/target_reached [std_msgs/Bool]     True cuando alcanza el objetivo

Parametros:
  spi_bus, spi_device, spi_speed_hz, publish_rate, target_angle, angle_tol
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool

from as5047p_encoder.as5047p_driver import AS5047P


class AS5047PNode(Node):

    def __init__(self):
        super().__init__('as5047p_encoder_node')

        self.declare_parameter('spi_bus',      0)
        self.declare_parameter('spi_device',   0)
        self.declare_parameter('spi_speed_hz', 1_000_000)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('target_angle', -1.0)
        self.declare_parameter('angle_tol',    1.0)

        bus     = self.get_parameter('spi_bus').value
        device  = self.get_parameter('spi_device').value
        speed   = self.get_parameter('spi_speed_hz').value
        rate_hz = self.get_parameter('publish_rate').value

        try:
            self._encoder = AS5047P(bus=bus, device=device, max_speed_hz=speed)
            self.get_logger().info(
                f'AS5047P inicializado en /dev/spidev{bus}.{device} @ {speed/1e6:.1f} MHz'
            )
        except Exception as e:
            self.get_logger().fatal(f'Error al abrir SPI: {e}')
            raise

        self._pub_angle   = self.create_publisher(Float32, '/as5047p/angle', 10)
        self._pub_reached = self.create_publisher(Bool,    '/as5047p/target_reached', 10)
        self._timer       = self.create_timer(1.0 / rate_hz, self._timer_callback)

        self.get_logger().info(f'Publicando en /as5047p/angle a {rate_hz} Hz')

    def _timer_callback(self):
        try:
            angle = self._encoder.read_angle_degrees()
        except Exception as e:
            self.get_logger().error(f'Error leyendo SPI: {e}')
            return

        msg = Float32()
        msg.data = float(angle)
        self._pub_angle.publish(msg)

        target = self.get_parameter('target_angle').value
        tol    = self.get_parameter('angle_tol').value

        if target >= 0.0:
            diff    = abs(angle - target)
            diff    = min(diff, 360.0 - diff)
            reached = diff <= tol
            msg_r   = Bool()
            msg_r.data = reached
            self._pub_reached.publish(msg_r)
            if reached:
                self.get_logger().info(
                    f'Objetivo alcanzado: {angle:.2f} grados (target={target}, tol={tol})',
                    throttle_duration_sec=1.0
                )

        self.get_logger().debug(f'Angulo: {angle:.2f} grados', throttle_duration_sec=0.5)

    def destroy_node(self):
        self._encoder.close()
        self.get_logger().info('AS5047P: conexion SPI cerrada.')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AS5047PNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
