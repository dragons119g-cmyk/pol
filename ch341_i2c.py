"""
CH341T USB-I2C 브리지 통신 래퍼

- 우선 `i2cpy` 라이브러리(driver="ch341")로 실제 하드웨어와 통신한다.
- i2cpy 또는 CH341 드라이버(DLL)가 없는 환경에서는 자동으로 시뮬레이션
  모드로 전환되어, 하드웨어 없이도 GUI 개발/테스트를 계속할 수 있다.

설치:
    pip install i2cpy

Windows 준비:
    WCH 공식 CH341 드라이버를 설치하면 CH341DLL.DLL / CH341DLLA64.DLL이
    자동으로 System32/SysWOW64에 설치된다. 수동 배치 시에는 실행 파일과
    같은 폴더에 두거나 PATH에 등록한다.
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Optional, Tuple

try:
    from i2cpy import I2C as _I2C
    _HAS_I2CPY = True
except Exception:
    _HAS_I2CPY = False




# CH341 CH341SetStream 모드에 대응하는 실제 클럭 주파수
SPEED_OPTIONS = [
    ("20 kHz (저속)", 20000),
    ("100 kHz (표준)", 100000),
    ("400 kHz (고속)", 400000),
    ("750 kHz (초고속)", 750000),
]


@dataclass
class I2CResult:
    ok: bool
    message: str


class CH341I2C:
    """CH341T I2C 마스터 래퍼. GUI는 이 클래스만 통해 하드웨어에 접근한다."""

    def __init__(self):
        self._i2c = None
        self.connected = False
        self.simulated = not _HAS_I2CPY
        self.freq = 100000

    def connect(self, freq_hz: int = 100000) -> I2CResult:
        self.freq = freq_hz

        if not _HAS_I2CPY:
            self.simulated = True
            self.connected = True
            return I2CResult(True, "i2cpy 미설치 - 시뮬레이션 모드로 연결됨")

        try:
            self._i2c = _I2C(driver="ch341", freq=freq_hz)
            self.connected = True
            self.simulated = False
            return I2CResult(True, f"CH341 연결 성공 ({freq_hz} Hz)")
        except Exception as exc:
            self._i2c = None
            self.simulated = True
            self.connected = True
            return I2CResult(False, f"CH341 연결 실패({exc}) - 시뮬레이션 모드로 전환")

    def disconnect(self) -> None:
        if self._i2c is not None:
            try:
                self._i2c.close()
            except Exception:
                pass
        self._i2c = None
        self.connected = False

    def write_reg(self, addr: int, reg: int, data: int) -> I2CResult:
        if not self.connected:
            return I2CResult(False, "장치가 연결되어 있지 않음")

        if self.simulated:
            time.sleep(0.001)
            return I2CResult(True, "SIM ACK")

        try:
            self._i2c.writeto_mem(addr, reg, bytes([data & 0xFF]))
            return I2CResult(True, "ACK")
        except Exception as exc:
            return I2CResult(False, f"NACK/오류: {exc}")

    def read_reg(self, addr: int, reg: int) -> Tuple[I2CResult, Optional[int]]:
        if not self.connected:
            return I2CResult(False, "장치가 연결되어 있지 않음"), None

        if self.simulated:
            time.sleep(0.001)
            return I2CResult(True, "SIM ACK"), 0x00

        try:
            data = self._i2c.readfrom_mem(addr, reg, 1)
            return I2CResult(True, "ACK"), data[0]
        except Exception as exc:
            return I2CResult(False, f"NACK/오류: {exc}"), None
