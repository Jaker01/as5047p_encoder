#!/bin/bash
# =============================================================================
#  Agrega nodo SIMULADO separado al paquete as5047p_encoder
#  NO toca el driver SPI real ni el encoder_node original.
#  Crea:
#    - as5047p_encoder/as5047p_sim_driver.py   (driver simulado)
#    - as5047p_encoder/encoder_sim_node.py     (nodo ROS2 simulado)
#    - launch/encoder_sim.launch.py            (launch file simulado)
#  Uso: chmod +x agregar_simulacion.sh && ./agregar_simulacion.sh
# =============================================================================

set -e

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
BOLD='\033[1m'
NC='\033[0m'

log()    { echo -e "${CYAN}[INFO]${NC}  $1"; }
ok()     { echo -e "${GREEN}[OK]${NC}    $1"; }
header() { echo -e "\n${BOLD}${CYAN}══════════════════════════════════════════${NC}";
           echo -e "${BOLD}${CYAN}  $1${NC}";
           echo -e "${BOLD}${CYAN}══════════════════════════════════════════${NC}\n"; }

PKG="as5047p_encoder"
PKG_DIR="${HOME}/ros2_ws/src/${PKG}"
WS="${HOME}/ros2_ws"

# =============================================================================
header "Agregando nodo simulado separado"
# =============================================================================

# ── 1. Driver simulado ────────────────────────────────────────────────────────
log "Creando as5047p_sim_driver.py..."

cat > "${PKG_DIR}/${PKG}/as5047p_sim_driver.py" << 'EOF'
"""
Driver AS5047P — MODO SIMULACION.
No requiere hardware SPI. Simula un angulo girando continuamente.
El driver SPI real esta en as5047p_driver.py (no modificado).
"""

import time
import math

RESOLUTION             = 16384
SIM_SPEED_DEG_PER_SEC  = 45.0   # grados por segundo de simulacion


class AS5047PSim:
    """
    Simulacion del encoder magnetico AS5047P.
    Genera un angulo que aumenta a SIM_SPEED_DEG_PER_SEC deg/s
    y hace wrap-around en 360 grados.
    """

    def __init__(self, speed_deg_per_sec: float = SIM_SPEED_DEG_PER_SEC):
        self._start  = time.time()
        self._speed  = speed_deg_per_sec
        print(f"[AS5047P-SIM] Simulacion iniciada a {speed_deg_per_sec} deg/s")

    def read_angle_degrees(self) -> float:
        elapsed = time.time() - self._start
        return (elapsed * self._speed) % 360.0

    def read_angle_radians(self) -> float:
        return self.read_angle_degrees() * (math.pi / 180.0)

    def read_raw_angle(self) -> int:
        return int((self.read_angle_degrees() / 360.0) * RESOLUTION)

    def read_errors(self) -> dict:
        return {'framing_error': False, 'command_invalid': False, 'parity_error': False}

    def close(self):
        print("[AS5047P-SIM] Cerrado.")

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
EOF

ok "as5047p_sim_driver.py creado."

# ── 2. Nodo simulado ──────────────────────────────────────────────────────────
log "Creando encoder_sim_node.py..."

cat > "${PKG_DIR}/${PKG}/encoder_sim_node.py" << 'EOF'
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
EOF

ok "encoder_sim_node.py creado."

# ── 3. Launch file simulado ───────────────────────────────────────────────────
log "Creando encoder_sim.launch.py..."

cat > "${PKG_DIR}/launch/encoder_sim.launch.py" << 'EOF'
"""
Launch file para el nodo SIMULADO del AS5047P.

Uso:
  ros2 launch as5047p_encoder encoder_sim.launch.py
  ros2 launch as5047p_encoder encoder_sim.launch.py sim_speed:=90.0
  ros2 launch as5047p_encoder encoder_sim.launch.py target_angle:=180.0 angle_tol:=1.0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('publish_rate', default_value='50.0',  description='Hz de publicacion'),
        DeclareLaunchArgument('sim_speed',    default_value='45.0',  description='Velocidad simulada deg/s'),
        DeclareLaunchArgument('target_angle', default_value='-1.0',  description='Angulo objetivo (-1=off)'),
        DeclareLaunchArgument('angle_tol',    default_value='1.0',   description='Tolerancia en grados'),
    ]

    node = Node(
        package='as5047p_encoder',
        executable='encoder_sim_node',
        name='as5047p_sim_node',
        output='screen',
        parameters=[{
            'publish_rate': LaunchConfiguration('publish_rate'),
            'sim_speed':    LaunchConfiguration('sim_speed'),
            'target_angle': LaunchConfiguration('target_angle'),
            'angle_tol':    LaunchConfiguration('angle_tol'),
        }],
    )

    return LaunchDescription(args + [node])
EOF

ok "encoder_sim.launch.py creado."

# ── 4. Agregar encoder_sim_node al setup.py ───────────────────────────────────
log "Actualizando setup.py con el nuevo ejecutable..."

cat > "${PKG_DIR}/setup.py" << 'EOF'
from setuptools import find_packages, setup

package_name = 'as5047p_encoder'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/encoder.launch.py',
            'launch/encoder_sim.launch.py',
        ]),
    ],
    install_requires=['setuptools', 'spidev'],
    zip_safe=True,
    maintainer='tu_nombre',
    maintainer_email='tu@email.com',
    description='Nodo ROS2 Humble para encoder magnetico AS5047P via SPI',
    license='MIT',
    entry_points={
        'console_scripts': [
            # Nodo real (requiere hardware SPI)
            'encoder_node     = as5047p_encoder.encoder_node:main',
            # Nodo simulado (sin hardware)
            'encoder_sim_node = as5047p_encoder.encoder_sim_node:main',
        ],
    },
)
EOF

ok "setup.py actualizado."

# ── 5. Recompilar ─────────────────────────────────────────────────────────────
header "Compilando workspace"

source /opt/ros/humble/setup.bash
cd "${WS}"
colcon build --packages-select "${PKG}" --symlink-install
source "${WS}/install/setup.bash"

ok "Compilacion exitosa."

# ── 6. Resumen ────────────────────────────────────────────────────────────────
header "Listo"

echo -e "${GREEN}Archivos nuevos agregados (sin tocar los originales):${NC}"
echo -e "  ${CYAN}src/${PKG}/${PKG}/as5047p_sim_driver.py${NC}"
echo -e "  ${CYAN}src/${PKG}/${PKG}/encoder_sim_node.py${NC}"
echo -e "  ${CYAN}src/${PKG}/launch/encoder_sim.launch.py${NC}"
echo ""
echo -e "${BOLD}Terminal 1 — Lanzar nodo SIMULADO:${NC}"
echo -e "  ${CYAN}source ~/ros2_ws/install/setup.bash${NC}"
echo -e "  ${CYAN}ros2 launch as5047p_encoder encoder_sim.launch.py${NC}"
echo ""
echo -e "${BOLD}Terminal 2 — Ver angulo en tiempo real:${NC}"
echo -e "  ${CYAN}source ~/ros2_ws/install/setup.bash${NC}"
echo -e "  ${CYAN}ros2 topic echo /as5047p/angle${NC}"
echo ""
echo -e "${BOLD}Con angulo objetivo (llegar a 90 grados):${NC}"
echo -e "  ${CYAN}ros2 launch as5047p_encoder encoder_sim.launch.py target_angle:=90.0 angle_tol:=1.0${NC}"
echo ""
echo -e "${BOLD}Nodo REAL (cuando tengas el hardware SPI):${NC}"
echo -e "  ${CYAN}ros2 launch as5047p_encoder encoder.launch.py${NC}"
echo ""
