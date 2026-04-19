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
