"""
PC(GUI) <-> ESP32-S3 USB(CDC 가상 COM포트) 통신 래퍼

ESP32-S3는 네이티브 USB(TinyUSB CDC-ACM)를 통해 PC에 가상 COM포트로 열거되며,
PC는 pyserial로 그 포트를 열어 커맨드 채널로 사용한다. CH341 등 별도의
USB-I2C 브리지는 더 이상 필요 없다 - PC는 I2C 마스터가 아니며, EC(TCON)로의
실제 I2C 트랜잭션은 항상 ESP32-S3가 자신의 I2C 버스(Wire1)로 수행한다.

프로토콜 (개행으로 구분된 ASCII 라인, 콤마 구분) - USB CDC는 순수 바이트
스트림이므로 CH341 I2C 폴링 시절의 32바이트 청크/0x00 패딩 제거 로직이 필요 없다:

  PC -> ESP32-S3 (USB write, 라인 1개)
    PING                                    상태 확인
    CFG,<port>,<gpio>,<IN|OUT>              포트-GPIO 매핑 등록 (I2C_SDA/I2C_SCL은
                                             Wire1.begin(sda,scl)에 사용, EC용 버스)
    SEQ_BEGIN,<count> / SEQ,<t_ms>,<port>,<0|1|I2C_W,...> / SEQ_END
                                             무조건(ungated) 그룹 업로드 - RUN을 받는
                                             즉시(t=0) 시작되는 절대 타임라인. VCC 인가가
                                             여기 속한다.
    GSEQ_BEGIN,<count> / GSEQ,<t_ms>,<port>,<0|1|I2C_W,...> / GSEQ_END
                                             게이트(gated) 그룹 업로드 - HPD가 High인 상태에서
                                             I2C_INT가 로우액티브로 떨어졌다가 다시 High로
                                             돌아오는 순간(펄스 종료) + Ta 시점을 t=0으로 삼는
                                             절대 타임라인. EC_CMD(Start/End 전부), BL_EN,
                                             BL_PWM, VCC Off/재인가가 여기 속한다.
    TA_MS,<value>                           I2C_INT rising edge(펄스 종료) 이후 게이트 그룹
                                             t=0까지 추가로 대기할 시간(ms)
    RUN,<0|1>                               실행 시작 - 무조건 그룹은 즉시 시작하고, 게이트
                                             그룹은 트리거 대기 상태로 무장한다 (인자=반복
                                             여부, 반복 시 게이트 그룹만 매 사이클마다 다시
                                             트리거를 기다린다)
    STOP                                    실행/대기 중단
    RAW_I2C,<addr>,<b1>,<b2>,...            시퀀스와 무관하게 즉시 Wire1로 1건 write
                                             (CH341 직결 벤치 테스트를 대체하는 경로)
    DUMP                                     지금 저장된 SEQ/GSEQ 이벤트를 READ,... 라인으로
                                             되읽어 보고 (업로드 검증용)
    HPD_MODE,<0|1>                          HPD 입력 모드 (0=외부/실제 GPIO, 1=내부/PC 시뮬레이션)
    HPD_SET,<0|1>                           내부 모드일 때 HPD 시뮬레이션 값 설정 (1=High 유지)
    I2CINT_MODE,<0|1>                       I2C_INT 입력 모드 (0=외부/실제 GPIO, 1=내부/PC 시뮬레이션)
    I2CINT_PULSE                            내부 모드일 때 I2C_INT를 평소 High에서 10ms 동안
                                             Low(active)로 펄스시켰다가 자동 복귀 (로우액티브)

  ESP32-S3 -> PC (USB read, PC가 주기적으로 폴링)
    BOOT,<fw_name>,<fw_version>
    PONG,<fw_version>
    ACK,CFG,<port> / ACK,SEQ_BEGIN / ACK,SEQ,<index> / SEQ_OK,<count>
    ACK,GSEQ_BEGIN / ACK,GSEQ,<index> / GSEQ_OK,<count> / ACK,TA_MS,<value>
    READ,SEQ,<index>,<t_ms>,... / READ,DUMP_END,<seq_count>
    READ,GSEQ,<index>,<t_ms>,... / READ,GDUMP_END,<gseq_count>
                                             DUMP 요청에 대한 되읽기 응답
    ACK,HPD_MODE,<0|1> / ACK,HPD_SET,<0|1> / ACK,I2CINT_MODE,<0|1> / ACK,I2CINT_PULSE
    WAITING_TRIGGER                         RUN 수신, 게이트 그룹 HPD+I2C_INT 트리거 대기 시작
    TRIGGERED,<offset_ms>                   트리거(rising edge)+Ta 경과 후 게이트 그룹 시작
                                             (RUN 이후 offset_ms 경과) - 이 순간이 게이트 그룹의 t=0
    RUNNING / EVT,<t_ms>,<port>,... / LOOP_RESTART / DONE / STOPPED / ERR,<message>
    EVT,<t_ms>,HPD,<0|1>                    HPD 입력 상태 변화 보고 (참고/트리거 조건용)
    EVT,<t_ms>,I2C_INT,<0|1>                I2C_INT 입력 상태 변화 보고 (참고/트리거 조건용,
                                             0=로우액티브 펄스 중, 1=평소 상태)
    RAW_I2C_OK / RAW_I2C_ERR,<message>      RAW_I2C 트랜잭션 결과(비동기)

HPD/I2C_INT는 TCON DUT가 ESP32-S3로 보내는 입력 신호다 (CFG로 IN 방향 등록,
외부/내부 모드 선택 가능). I2C_INT는 로우액티브다 (평소 High, 활성 구간만 Low).
RUN을 받으면 무조건(ungated) 그룹(SEQ, 예: VCC 인가)은 즉시 t=0부터 시작하고,
게이트(gated) 그룹(GSEQ, EC_CMD/BL_EN/BL_PWM/VCC Off·재인가)은 "HPD High + I2C_INT
로우액티브 펄스가 끝나는 rising edge" 트리거를 기다리는 무장 상태로 들어간다 -
그 rising edge로부터 Ta ms가 더 지난 시점이 게이트 그룹의 t=0이 된다. 실제 ms
단위 타이밍은 ESP32-S3가 자체 millis() 스케줄러로 수행하므로, USB 폴링 주기는
실행 정확도에 영향을 주지 않는다 (GUI는 편집/업로드/모니터링만 담당).

pyserial 또는 지정 포트가 없는 환경에서는 자동으로 시뮬레이션 모드로 전환되어
하드웨어 없이도 GUI 개발/테스트를 계속할 수 있다.
"""
from __future__ import annotations

from typing import List, Optional, Tuple

try:
    import serial as _serial
    from serial.tools import list_ports as _list_ports
    _HAS_PYSERIAL = True
except Exception:
    _HAS_PYSERIAL = False


BAUD_OPTIONS = [
    ("9600", 9600),
    ("115200 (기본)", 115200),
    ("230400", 230400),
    ("921600", 921600),
]

DEFAULT_EC_ADDR = 0xC4  # TCON(EC) I2C 타깃 기본 주소 (8bit 버스 바이트, R/W 비트 포함)
MAX_LINE_LEN = 160       # 펌웨어 라인버퍼(LINE_BUF_MAX)와 일치, MAX_I2C_BYTES=24 payload 여유치


class ESP32USBLink:
    def __init__(self):
        self._ser = None
        self.connected = False
        self.simulated = not _HAS_PYSERIAL
        self.port = ""
        self._rx_buf = b""

    @staticmethod
    def list_ports() -> List[Tuple[str, str]]:
        """(device, description) 목록. pyserial 미설치 시 빈 목록."""
        if not _HAS_PYSERIAL:
            return []
        try:
            return [(p.device, p.description) for p in _list_ports.comports()]
        except Exception:
            return []

    def connect(self, port: str, baud: int = 115200) -> Tuple[bool, str]:
        self.port = port

        if not _HAS_PYSERIAL:
            self.simulated = True
            self.connected = True
            return True, "pyserial 미설치 - 시뮬레이션 모드로 연결됨"

        try:
            self._ser = _serial.Serial(port, baud, timeout=0)
            self.connected = True
            self.simulated = False
            self._rx_buf = b""
            return True, f"ESP32-S3 USB 연결됨 ({port} @ {baud})"
        except Exception as exc:
            self._ser = None
            self.simulated = True
            self.connected = True
            return False, f"USB 연결 실패({exc}) - 시뮬레이션 모드로 전환"

    def disconnect(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
        self._ser = None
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
            self._ser.write(line)
            return True, "OK"
        except Exception as exc:
            return False, f"USB write 실패: {exc}"

    def poll_lines(self) -> List[str]:
        """ESP32-S3가 보낸 완성된 라인을 모두 꺼내 반환한다 (non-blocking)."""
        if not self.connected or self.simulated:
            return []
        try:
            n = self._ser.in_waiting
            data = self._ser.read(n) if n else b""
        except Exception:
            return []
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
    # 반환값 (line, ok, info): ok/info는 실제 USB write 성공 여부와 사유를 그대로 드러낸다.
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

    def gseq_begin(self, count: int) -> Tuple[str, bool, str]:
        line = f"GSEQ_BEGIN,{count}"
        ok, info = self.send_line(line)
        return line, ok, info

    def gseq_gpio(self, t_ms: int, port: str, value: int) -> Tuple[str, bool, str]:
        line = f"GSEQ,{t_ms},{port},{value}"
        ok, info = self.send_line(line)
        return line, ok, info

    def gseq_i2c_write(self, t_ms: int, port: str, addr: int, data_bytes: List[int]) -> Tuple[str, bool, str]:
        payload = ",".join(f"{b:02X}" for b in data_bytes)
        line = f"GSEQ,{t_ms},{port},I2C_W,{addr:02X}" + ("," + payload if payload else "")
        ok, info = self.send_line(line)
        return line, ok, info

    def gseq_end(self) -> Tuple[str, bool, str]:
        line = "GSEQ_END"
        ok, info = self.send_line(line)
        return line, ok, info

    def ta_ms(self, value: int) -> Tuple[str, bool, str]:
        """I2C_INT rising edge(로우액티브 펄스 종료) 이후 게이트 그룹 t=0까지
        추가로 대기할 시간(ms)을 ESP32-S3에 설정한다."""
        line = f"TA_MS,{value}"
        ok, info = self.send_line(line)
        return line, ok, info

    def raw_i2c(self, addr7: int, data_bytes: List[int]) -> Tuple[str, bool, str]:
        """시퀀스를 거치지 않고, ESP32-S3가 그 자리에서 Wire1로 addr7(7bit)에 즉시
        write하도록 요청한다. 이 반환값은 "라인이 USB로 전송됐는지"만 나타내며,
        실제 I2C 트랜잭션 성공 여부는 이후 RAW_I2C_OK/RAW_I2C_ERR 응답으로 비동기 도착한다."""
        payload = ",".join(f"{b:02X}" for b in data_bytes)
        line = f"RAW_I2C,{addr7:02X}" + ("," + payload if payload else "")
        ok, info = self.send_line(line)
        return line, ok, info

    def dump(self) -> Tuple[str, bool, str]:
        """지금 ESP32-S3에 실제로 저장된 SEQ/GSEQ 이벤트를 READ,... 라인으로
        되읽어 보고하도록 요청한다 (업로드가 실제로 다 반영됐는지 검증용)."""
        line = "DUMP"
        ok, info = self.send_line(line)
        return line, ok, info

    def run(self, loop: bool) -> Tuple[str, bool, str]:
        line = f"RUN,{1 if loop else 0}"
        ok, info = self.send_line(line)
        return line, ok, info

    def stop(self) -> Tuple[str, bool, str]:
        line = "STOP"
        ok, info = self.send_line(line)
        return line, ok, info

    def hpd_mode(self, internal: bool) -> Tuple[str, bool, str]:
        line = f"HPD_MODE,{1 if internal else 0}"
        ok, info = self.send_line(line)
        return line, ok, info

    def hpd_set(self, high: bool) -> Tuple[str, bool, str]:
        """내부 입력 모드일 때 HPD 시뮬레이션 값을 설정한다 (High 유지)."""
        line = f"HPD_SET,{1 if high else 0}"
        ok, info = self.send_line(line)
        return line, ok, info

    def i2c_int_mode(self, internal: bool) -> Tuple[str, bool, str]:
        line = f"I2CINT_MODE,{1 if internal else 0}"
        ok, info = self.send_line(line)
        return line, ok, info

    def i2c_int_pulse(self) -> Tuple[str, bool, str]:
        """내부 입력 모드일 때 I2C_INT를 평소 High에서 10ms 동안 Low(active)로
        펄스시킨다 (로우액티브, 자동으로 High 복귀)."""
        line = "I2CINT_PULSE"
        ok, info = self.send_line(line)
        return line, ok, info
