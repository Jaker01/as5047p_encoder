# as5047p_encoder — ROS2 Humble

Paquete ROS2 Humble para leer el encoder magnético **AS5047P** via SPI y publicar el ángulo absoluto (0–360°).

## Estructura

```
as5047p_encoder/
├── as5047p_encoder/
│   ├── as5047p_driver.py       # Driver SPI real (hardware)
│   ├── as5047p_sim_driver.py   # Driver simulado (sin hardware)
│   ├── encoder_node.py         # Nodo ROS2 — hardware real
│   └── encoder_sim_node.py     # Nodo ROS2 — simulacion
├── launch/
│   ├── encoder.launch.py       # Launch real
│   └── encoder_sim.launch.py   # Launch simulado
├── package.xml
├── setup.py
└── setup.cfg
```

## Topics publicados

| Topic | Tipo | Descripción |
|---|---|---|
| `/as5047p/angle` | `std_msgs/Float32` | Ángulo actual 0.0–360.0° |
| `/as5047p/target_reached` | `std_msgs/Bool` | `true` cuando alcanza el objetivo |

## Instalación

```bash
# Clonar en el workspace
cd ~/ros2_ws/src
git clone https://github.com/TU_USUARIO/as5047p_encoder.git

# Instalar dependencia SPI
sudo apt-get install python3-spidev -y

# Compilar
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select as5047p_encoder --symlink-install
source install/setup.bash
```

## Uso

### Nodo simulado (sin hardware)
```bash
ros2 launch as5047p_encoder encoder_sim.launch.py
# Con angulo objetivo:
ros2 launch as5047p_encoder encoder_sim.launch.py target_angle:=90.0 angle_tol:=1.0
```

### Nodo real (con hardware AS5047P via SPI)
```bash
ros2 launch as5047p_encoder encoder.launch.py
# Parametros personalizados:
ros2 launch as5047p_encoder encoder.launch.py spi_bus:=0 spi_device:=0 publish_rate:=100.0
```

### Monitorear en tiempo real
```bash
ros2 topic echo /as5047p/angle
ros2 topic echo /as5047p/target_reached
```

## Parámetros

| Parámetro | Default | Descripción |
|---|---|---|
| `spi_bus` | `0` | Bus SPI (`/dev/spidev<bus>.<device>`) |
| `spi_device` | `0` | Chip Select |
| `spi_speed_hz` | `1000000` | Frecuencia SPI en Hz |
| `publish_rate` | `50.0` | Hz de publicación |
| `target_angle` | `-1.0` | Ángulo objetivo en grados (-1 = desactivado) |
| `angle_tol` | `1.0` | Tolerancia del ángulo objetivo en grados |
| `sim_speed` | `45.0` | Velocidad simulada en deg/s (solo nodo sim) |

## Hardware

- Encoder: **AS5047P** (AMS)
- Interfaz: **SPI Modo 1** (CPOL=0, CPHA=1), 16 bits/frame
- Velocidad SPI: hasta 10 MHz
- Resolución: 14 bits (16384 pasos por vuelta)

## Dependencias

- ROS2 Humble
- `python3-spidev`
