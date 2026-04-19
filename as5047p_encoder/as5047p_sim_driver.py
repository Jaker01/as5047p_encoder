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
