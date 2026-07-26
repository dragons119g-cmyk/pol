"""
PC(GUI) <-> ESP32 CH341 I2C 통신 래퍼

PC는 CH341T USB-I2C 브리지를 통해 I2C 마스터로 동작하고, ESP32는 고정된
슬레이브 주소로 응답하는 I2C 슬레이브로 동작한다 (펌웨어의 Wire.begin(addr)
+ onReceive/onRequest). ESP32는 이 커맨드 채널과는 별도의 I2C 버스(Wire1)를
마스터로 사용해 실제 EC로 I2C 이벤트를 전송한다.

프로토콜 (개행으로 구분된 ASCII 라인, 콤마 구분) - 기존과 동일하며 전송 매체만
USB Serial에서 I2C write/read 트랜잭션으로 바뀌었다:

  PC -> ESP32 (I2C write, 라인 1개 = write 트랜잭션 1회)
    PING                                    상태 확인
    CFG,<port>,<gpio>,<IN|OUT>              포트-GPIO 매핑 등록 (I2C_SDA/I2C_SCL은
                                             Wire1.begin(sda,scl)에 사용, EC용 버스)
    SEQ_BEGIN,<count>                       이벤트 업로드 시작
    SEQ,<t_ms>,<port>,<0|1>                 GPIO 이벤트
    SEQ,<t_ms>,<port>,I2C_W,<addr>,<b1>,<b2>,...  I2C 쓰기 이벤트 (hex, 가변 길이 payload)
    SEQ_END                                 업로드 종료
    RUN,<0|1>                               시퀀스 실행 시작 (인자=반복 여부)
    STOP                                    실행 중단

  ESP32 -> PC (I2C read, PC가 주기적으로 폴링해서 꺼내온다)
    PONG,<fw_version>
    ACK,CFG,<port> / ACK,SEQ,<index> / SEQ_OK,<count>
    RUNNING / EVT,<t_ms>,<port>,...   / DONE / STOPPED / ERR,<message>

실제 ms 단위 타이밍은 ESP32가 자체 millis() 스케줄러로 수행하므로,
I2C 폴링 주기는 실행 정확도에 영향을 주지 않는다 (GUI는 편집/업로드/모니터링만 담당).

i2cpy/CH341 드라이버가 없는 환경에서는 자동으로 시뮬레이션 모드로 전환되어
하드웨어 없이도 GUI 개발/테스트를 계속할 수 있다.
"""
from __future__ import annotations

from typing import List, Optional, Tuple

try:
    from i2cpy import I2C as _I2C
    _HAS_I2CPY = True
except Exception:
    _HAS_I2CPY = False


# CH341SetStream 모드에 대응하는 실제 클럭 주파수 (ch341_i2c.py와 동일)
SPEED_OPTIONS = [
    ("20 kHz (저속)", 20000),
    ("100 kHz (표준)", 100000),
    ("400 kHz (고속)", 400000),
]

DEFAULT_SLAVE_ADDR = 0x42
MAX_LINE_LEN = 96     # ESP32 Wire 슬레이브 수신 버퍼(I2C_BUFFER_LENGTH) 여유치
READ_CHUNK = 32        # 폴링 1회당 읽어올 바이트 수 (펌웨어 onI2CRequest와 일치)


class ESP32Link:
    def __init__(self):
        self._i2c = None
        self.connected = False
        self.simulated = not _HAS_I2CPY
        self.addr = DEFAULT_SLAVE_ADDR
        self._rx_buf = b""

    def connect(self, addr: int, freq_hz: int = 100000) -> Tuple[bool, str]:
        self.addr = addr

        if not _HAS_I2CPY:
            self.simulated = True
            self.connected = True
            return True, "i2cpy 미설치 - 시뮬레이션 모드로 연결됨"

        try:
            self._i2c = _I2C(driver="ch341", freq=freq_hz)
            self.connected = True
            self.simulated = False
            self._rx_buf = b""
            return True, f"CH341 연결됨, ESP32 slave 0x{addr:02X} ({freq_hz} Hz)"
        except Exception as exc:
            self._i2c = None
            self.simulated = True
            self.connected = True
            return False, f"CH341 연결 실패({exc}) - 시뮬레이션 모드로 전환"

    def disconnect(self):
        if self._i2c is not None:
            try:
                self._i2c.deinit()
            except Exception:
                pass
        self._i2c = None
        self.connected = False

    def send_line(self, text: str) -> Tuple[bool, str]:
        if not self.connected:
            return False, "연결 안 됨"
        line = (text + "\n").encode("ascii", errors="replace")
        if len(line) > MAX_LINE_LEN:
            return False, f"라인 길이 초과 ({len(line)} > {MAX_LINE_LEN})"
        if self.simulated:
            return True, "(SIM)"
        try:
            self._i2c.writeto(self.addr, line)
            return True, "OK"
        except Exception as exc:
            return False, f"I2C write 실패: {exc}"

    def poll_lines(self) -> List[str]:
        """ESP32 응답 큐를 I2C read로 폴링해 완성된 라인을 모두 꺼내 반환한다."""
        if not self.connected or self.simulated:
            return []
        try:
            data = self._i2c.readfrom(self.addr, READ_CHUNK)
        except Exception:
            return []
        if not data:
            return []
        data = data.replace(b"\x00", b"")  # 응답이 없을 때 채워 보내는 패딩 제거
        if not data:
            return []
        self._rx_buf += data
        lines = []
        while b"\n" in self._rx_buf:
            line, self._rx_buf = self._rx_buf.split(b"\n", 1)
            text = line.decode("ascii", errors="replace").strip()
            if text:
                lines.append(text)
        return lines

    # ---- 상위 프로토콜 헬퍼 ----
    # 반환값 (line, ok, info): ok/info는 실제 I2C write 성공 여부와 사유를 그대로
    # 드러낸다 - 이전에는 실패해도 항상 "[TX] line"으로만 로그가 남아 실제로
    # 하드웨어에 아무것도 안 나가도 성공한 것처럼 보이는 문제가 있었다.
    def cfg_port(self, name: str, gpio: Optional[int], direction: str) -> Tuple[str, bool, str]:
        line = f"CFG,{name},{gpio if gpio is not None else -1},{direction}"
        ok, info = self.send_line(line)
        return line, ok, info

    def seq_begin(self, count: int) -> Tuple[str, bool, str]:
        line = f"SEQ_BEGIN,{count}"
        ok, info = self.send_line(line)
        return line, ok, info

    def seq_gpio(self, t_ms: int, port: str, value: int) -> Tuple[str, bool, str]:
        line = f"SEQ,{t_ms},{port},{value}"
        ok, info = self.send_line(line)
        return line, ok, info

    def seq_i2c_write(self, t_ms: int, port: str, addr: int, data_bytes: List[int]) -> Tuple[str, bool, str]:
        payload = ",".join(f"{b:02X}" for b in data_bytes)
        line = f"SEQ,{t_ms},{port},I2C_W,{addr:02X}" + ("," + payload if payload else "")
        ok, info = self.send_line(line)
        return line, ok, info

    def seq_end(self) -> Tuple[str, bool, str]:
        line = "SEQ_END"
        ok, info = self.send_line(line)
        return line, ok, info

    def raw_write(self, addr7: int, data_bytes: List[int]) -> Tuple[bool, str]:
        """ESP32 커맨드 채널(ASCII 프로토콜)을 거치지 않고, CH341이 물려 있는 같은
        I2C 버스 상의 임의 주소(addr7, 7bit)로 데이터를 즉시 write한다.
        ESP32/펌웨어 없이 CH341 <-> 실제 EC 칩 직결 벤치 테스트용."""
        hex_str = " ".join(f"{b:02X}" for b in data_bytes)
        if not self.connected:
            return False, "연결 안 됨"
        if self.simulated:
            return True, f"(SIM) I2C write 0x{addr7:02X}: {hex_str}"
        try:
            self._i2c.writeto(addr7, bytes(data_bytes))
            return True, f"I2C write 0x{addr7:02X}: {hex_str}"
        except Exception as exc:
            return False, f"I2C write 0x{addr7:02X} 실패 ({exc}): {hex_str}"

    def run(self, loop: bool) -> Tuple[str, bool, str]:
        line = f"RUN,{1 if loop else 0}"
        ok, info = self.send_line(line)
        return line, ok, info

    def stop(self) -> Tuple[str, bool, str]:
        line = "STOP"
        ok, info = self.send_line(line)
        return line, ok, info
