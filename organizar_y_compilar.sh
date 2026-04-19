#!/bin/bash
# =============================================================================
#  Organizador y compilador — as5047p_encoder (ROS2 Humble)
#  Uso: chmod +x organizar_y_compilar.sh && ./organizar_y_compilar.sh
# =============================================================================

set -e

# ── Colores ───────────────────────────────────────────────────────────────────
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
BOLD='\033[1m'
NC='\033[0m'

log()    { echo -e "${CYAN}[INFO]${NC}  $1"; }
ok()     { echo -e "${GREEN}[OK]${NC}    $1"; }
warn()   { echo -e "${YELLOW}[WARN]${NC}  $1"; }
error()  { echo -e "${RED}[ERROR]${NC} $1"; exit 1; }
header() { echo -e "\n${BOLD}${CYAN}══════════════════════════════════════════${NC}";
           echo -e "${BOLD}${CYAN}  $1${NC}";
           echo -e "${BOLD}${CYAN}══════════════════════════════════════════${NC}\n"; }

PKG="as5047p_encoder"
PKG_DIR="${HOME}/ros2_ws/src/${PKG}"
WS="${HOME}/ros2_ws"

# =============================================================================
header "Organizando paquete ${PKG}"
# =============================================================================

# ── 1. Limpiar y recrear estructura ──────────────────────────────────────────
log "Limpiando carpeta existente..."
rm -rf "${PKG_DIR}"
mkdir -p "${PKG_DIR}/${PKG}"
mkdir -p "${PKG_DIR}/launch"
mkdir -p "${PKG_DIR}/resource"
ok "Estructura creada en ${PKG_DIR}"

# ── 2. Escribir todos los archivos ────────────────────────────────────────────
header "Escribiendo archivos del paquete"

# ---------- __init__.py ----------
cat > "${PKG_DIR}/${PKG}/__init__.py" << 'EOF'
EOF
ok "__init__.py"

# ---------- as5047p_driver.py ----------
cat > "${PKG_DIR}/${PKG}/as5047p_driver.py" << 'EOF'
"""
Driver SPI para el encoder AS5047P.
Protocolo: SPI Modo 1 (CPOL=0, CPHA=1), 16 bits por frame.
"""

import spidev
import time

REG_ANGLECOM = 0x3FFF
REG_ERRFL    = 0x0001
READ_FLAG    = 0x4000
DATA_MASK    = 0x3FFF
RESOLUTION   = 16384


def _parity(word: int) -> int:
    word ^= word >> 8
    word ^= word >> 4
    word ^= word >> 2
    word ^= word >> 1
    return word & 1


def _build_frame(register: int) -> list:
    frame = READ_FLAG | (register & DATA_MASK)
    if _parity(frame):
        frame |= 0x8000
    return [(frame >> 8) & 0xFF, frame & 0xFF]


class AS5047P:
    def __init__(self, bus: int = 0, device: int = 0, max_speed_hz: int = 1_000_000):
        self._spi = spidev.SpiDev()
        self._spi.open(bus, device)
        self._spi.max_speed_hz = max_speed_hz
        self._spi.mode = 0b01
        self._spi.bits_per_word = 8
        self._spi.lsbfirst = False
        time.sleep(0.01)

    def read_raw_angle(self) -> int:
        self._transfer(_build_frame(REG_ANGLECOM))
        response = self._transfer(_build_frame(REG_ANGLECOM))
        return ((response[0] << 8) | response[1]) & DATA_MASK

    def read_angle_degrees(self) -> float:
        return (self.read_raw_angle() / RESOLUTION) * 360.0

    def read_angle_radians(self) -> float:
        import math
        return self.read_angle_degrees() * (math.pi / 180.0)

    def read_errors(self) -> dict:
        self._transfer(_build_frame(REG_ERRFL))
        response = self._transfer(_build_frame(REG_ERRFL))
        raw = ((response[0] << 8) | response[1]) & DATA_MASK
        return {
            'framing_error':   bool(raw & (1 << 0)),
            'command_invalid': bool(raw & (1 << 1)),
            'parity_error':    bool(raw & (1 << 2)),
        }

    def close(self):
        self._spi.close()

    def _transfer(self, frame: list) -> list:
        return self._spi.xfer2(frame)

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
EOF
ok "as5047p_driver.py"

# ---------- encoder_node.py ----------
cat > "${PKG_DIR}/${PKG}/encoder_node.py" << 'EOF'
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
EOF
ok "encoder_node.py"

# ---------- encoder.launch.py ----------
cat > "${PKG_DIR}/launch/encoder.launch.py" << 'EOF'
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('spi_bus',      default_value='0',       description='Bus SPI'),
        DeclareLaunchArgument('spi_device',   default_value='0',       description='Chip Select'),
        DeclareLaunchArgument('spi_speed_hz', default_value='1000000', description='Frecuencia SPI Hz'),
        DeclareLaunchArgument('publish_rate', default_value='50.0',    description='Hz de publicacion'),
        DeclareLaunchArgument('target_angle', default_value='-1.0',    description='Angulo objetivo (-1=off)'),
        DeclareLaunchArgument('angle_tol',    default_value='1.0',     description='Tolerancia en grados'),
    ]

    node = Node(
        package='as5047p_encoder',
        executable='encoder_node',
        name='as5047p_encoder_node',
        output='screen',
        parameters=[{
            'spi_bus':      LaunchConfiguration('spi_bus'),
            'spi_device':   LaunchConfiguration('spi_device'),
            'spi_speed_hz': LaunchConfiguration('spi_speed_hz'),
            'publish_rate': LaunchConfiguration('publish_rate'),
            'target_angle': LaunchConfiguration('target_angle'),
            'angle_tol':    LaunchConfiguration('angle_tol'),
        }],
    )

    return LaunchDescription(args + [node])
EOF
ok "encoder.launch.py"

# ---------- package.xml ----------
cat > "${PKG_DIR}/package.xml" << 'EOF'
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>as5047p_encoder</name>
  <version>1.0.0</version>
  <description>Nodo ROS2 Humble para encoder magnetico AS5047P via SPI</description>
  <maintainer email="tu@email.com">tu_nombre</maintainer>
  <license>MIT</license>
  <exec_depend>rclpy</exec_depend>
  <exec_depend>std_msgs</exec_depend>
  <buildtool_depend>ament_python</buildtool_depend>
  <test_depend>ament_copyright</test_depend>
  <test_depend>ament_flake8</test_depend>
  <test_depend>ament_pep257</test_depend>
  <test_depend>python3-pytest</test_depend>
  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
EOF
ok "package.xml"

# ---------- setup.py ----------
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
        ('share/' + package_name + '/launch', ['launch/encoder.launch.py']),
    ],
    install_requires=['setuptools', 'spidev'],
    zip_safe=True,
    maintainer='tu_nombre',
    maintainer_email='tu@email.com',
    description='Nodo ROS2 Humble para encoder magnetico AS5047P via SPI',
    license='MIT',
    entry_points={
        'console_scripts': [
            'encoder_node = as5047p_encoder.encoder_node:main',
        ],
    },
)
EOF
ok "setup.py"

# ---------- setup.cfg ----------
cat > "${PKG_DIR}/setup.cfg" << 'EOF'
[develop]
script_dir=$base/lib/as5047p_encoder

[install]
install_scripts=$base/lib/as5047p_encoder
EOF
ok "setup.cfg"

# ---------- resource marker ----------
touch "${PKG_DIR}/resource/${PKG}"
ok "resource/${PKG}"

# ── 3. Verificar estructura ───────────────────────────────────────────────────
header "Estructura del paquete"
find "${PKG_DIR}" -type f | sort
echo ""

# ── 4. Instalar spidev ───────────────────────────────────────────────────────
header "Dependencias Python"
log "Instalando spidev..."
pip install spidev --break-system-packages 2>/dev/null || pip install spidev
ok "spidev listo."

# ── 5. Compilar ───────────────────────────────────────────────────────────────
header "Compilando workspace"

source /opt/ros/humble/setup.bash

cd "${WS}"
log "Ejecutando colcon build..."
colcon build --packages-select "${PKG}" --symlink-install

ok "Compilacion exitosa."

# ── 6. Source en .bashrc ──────────────────────────────────────────────────────
header "Configurando entorno"

SETUP_LINE="source ${WS}/install/setup.bash"
if grep -qF "${SETUP_LINE}" "${HOME}/.bashrc"; then
    ok "Workspace ya en .bashrc"
else
    echo "" >> "${HOME}/.bashrc"
    echo "# ROS2 workspace as5047p_encoder" >> "${HOME}/.bashrc"
    echo "${SETUP_LINE}" >> "${HOME}/.bashrc"
    ok "Source añadido a .bashrc"
fi

source "${WS}/install/setup.bash"

# ── 7. Permisos SPI ───────────────────────────────────────────────────────────
header "Permisos SPI"
if [ -e "/dev/spidev0.0" ]; then
    sudo chmod a+rw /dev/spidev0.0 && ok "/dev/spidev0.0 accesible." || warn "No se pudo chmod SPI"
else
    warn "/dev/spidev0.0 no encontrado. Verifica que SPI este habilitado."
fi

# ── 8. Resumen ────────────────────────────────────────────────────────────────
header "Listo para usar"

echo -e "${GREEN}Paquete compilado correctamente.${NC}"
echo ""
echo -e "${BOLD}Comandos:${NC}"
echo ""
echo -e "  ${CYAN}# Terminal 1 — lanzar nodo${NC}"
echo -e "  source ~/ros2_ws/install/setup.bash"
echo -e "  ros2 launch as5047p_encoder encoder.launch.py"
echo ""
echo -e "  ${CYAN}# Terminal 2 — ver angulo en tiempo real${NC}"
echo -e "  source ~/ros2_ws/install/setup.bash"
echo -e "  ros2 topic echo /as5047p/angle"
echo ""
echo -e "  ${CYAN}# Con angulo objetivo de 90 grados${NC}"
echo -e "  ros2 launch as5047p_encoder encoder.launch.py target_angle:=90.0 angle_tol:=1.0"
echo ""
