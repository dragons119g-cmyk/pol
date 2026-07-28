"""
POL_TX_Emulator 컨트롤 GUI (ESP32 연동, eSOL Gen3 Boot Logo 타이밍)

PPT("eSOL(Gen3) H/W Requirement" / "Timing Sequence Requirement")를 근거로:
  - POL_TX_Emulator 출력 포트(VCC, I2C_SCL/SDA, I2C_INT, BL_EN, BL_PWM, X)와
    입력 포트(HPD)를 ESP32 GPIO에 매핑
  - Boot Logo 시퀀스 타이밍 파라미터(Ta1, Ta2, Ta, Tb, Tc, Td1 ...)로부터
    절대시각(ms) 이벤트 시퀀스를 자동 생성
  - PC의 CH341T USB-I2C 브리지가 I2C 마스터, ESP32가 고정 슬레이브 주소로
    응답하는 커맨드 채널을 통해 포트 설정 + 이벤트 시퀀스를 업로드하고
    실행을 트리거한다 (USB Serial/COM 포트 사용 안 함)
  - 실제 ms 단위 출력/타이밍은 ESP32 펌웨어(pol_tx_emulator_firmware.ino)가 수행하며,
    GUI는 편집 · 업로드 · 실행 트리거 · 진행 상황 모니터링만 담당한다
  - ESP32는 PC와의 커맨드 채널(Wire, 슬레이브)과는 별도의 I2C 버스(Wire1, 마스터)로
    실제 EC에 I2C 이벤트를 전송한다

실행:
    pip install -r requirements.txt
    python pol_tx_emulator_gui.py
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, List, Optional, Tuple

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton, QComboBox,
    QHBoxLayout, QVBoxLayout, QGridLayout, QGroupBox, QTableWidget,
    QTableWidgetItem, QHeaderView, QCheckBox, QProgressBar, QPlainTextEdit,
    QSplitter, QLineEdit, QMessageBox, QAbstractItemView, QSizePolicy,
    QTabWidget,
)

from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure

from esp32_link import ESP32Link, SPEED_OPTIONS, DEFAULT_SLAVE_ADDR


# ---------------------------------------------------------------------------
# 데이터 모델 (PPT 슬라이드 1: 포트 다이어그램 / 슬라이드 3: 타이밍 파라미터 표)
# ---------------------------------------------------------------------------

@dataclass
class Port:
    name: str
    direction: str  # "IN" or "OUT"
    gpio: Optional[int]


# 주의: PPT의 "VCC(GPIO_0)", "I2C_INT(GPIO_1)" 등은 POL_TX_Emulator 자체의
# 논리적 핀 번호이며 ESP32의 물리적 GPIO 번호가 아니다. 아래 기본값은 ESP32
# UART0(GPIO1/3, USB 시리얼과 충돌), strapping 핀(0/2/5/12/15), flash 핀(6~11)을
# 피해서 고른 예시이며 실제 보드/배선에 맞게 포트 매핑 테이블에서 조정한다.
# GPIO21/22는 PC(CH341) <-> ESP32 커맨드 채널(Wire, 슬레이브)의 기본 핀으로
# 예약되어 있으므로, 여기 I2C_SCL/I2C_SDA(EC용 Wire1, 마스터)에는 사용하지 않는다.
DEFAULT_PORTS: List[Port] = [
    Port("HPD", "IN", 34),
    Port("VCC", "OUT", 16),
    Port("I2C_SCL", "OUT", 26),
    Port("I2C_SDA", "OUT", 25),
    Port("I2C_INT", "OUT", 17),
    Port("BL_EN", "OUT", 18),
    Port("BL_PWM", "OUT", 19),
    Port("X", "OUT", 23),
]


@dataclass
class TimingParam:
    name: str
    desc: str
    min_ms: Optional[int]
    max_ms: Optional[int]
    value_ms: int
    drives_event: bool = True


def default_params() -> List[TimingParam]:
    return [
        TimingParam("Ta1", "LCD VCC rising -> I2C_INT falling edge 지연", None, 30, 25),
        TimingParam("Ta2", "I2C_INT Low pulse width", 0, 6000, 100),
        TimingParam("Ta", "I2C_INT rising edge -> EC CMD(Logo) 시작 지연 "
                          "(Main link Link Training / Display Black Video 시작)", 150, 6000, 150),
        TimingParam("Tb", "EC CMD(Logo) 수행 시간 (Main link Link Training 구간)", 120, 150, 130),
        TimingParam("Tc", "Flash -> TCON 로고 업로드 시간 (Display: Black Video -> Dell logo)",
                    None, 50, 40),
        TimingParam("Td1", "LCD VCC -> BL_EN High 지연 (2bit color)", 460, 480, 470),
        TimingParam("Te", "BL_EN rising -> Main link Available video data 시작 지연", 0, 35, 20),
        TimingParam("Tg", "Available video data 유지 시간 (EC CMD(End) 전송까지, "
                          "테스트 파라미터 - PPT 스펙 값 아님)", 0, None, 300),
        TimingParam("Tf", "EC CMD(End) 종료 -> Display Available video data 시작 지연", None, 35, 30),
        TimingParam("T12", "Power-off time (VCC Low 유지 시간)", 0, None, 40),
    ]


@dataclass
class SeqEvent:
    t_ms: int
    port: str
    action: str  # "GPIO" or "I2C_WRITE"
    value: object  # int for GPIO, (addr, b1, b2, ...) tuple for I2C_WRITE
    desc: str = ""
    duration_ms: int = 0  # I2C_WRITE 이벤트를 다이어그램에 블록으로 그릴 때의 폭


def find_param(params: List[TimingParam], name: str) -> TimingParam:
    return next(p for p in params if p.name == name)


EC_END_BLOCK_MS = 15  # 다이어그램 표시 폭 (스펙값 아님, 시각화용 고정치) - EC CMD(End) 및 추가 CMD에 사용


@dataclass
class EcCommand:
    """POL_Command_Reference.pdf(Dell eSOL / HP Instant-On-Logo / ASUS OLED APOL) 기준
    I2C 트랜잭션 1건. bytes_hex의 첫 바이트가 7bit 슬레이브 주소, 나머지가 payload이다."""
    trigger: str  # "start" (Ta 경과 시점) 또는 "end" (Tg 경과 시점)
    label: str
    bytes_hex: str  # 공백/콤마 구분 hex, 예: "C4 F8 00 00 00"


# POL_Command_Reference.pdf 예시 커맨드 그대로 (모드별 프리셋)
EC_PRESETS: List[EcCommand] = [
    EcCommand("start", "DELL eSOL - Dell 로고 (Mode00 Idx00)", "C4 F8 00 00 00"),
    EcCommand("end", "DELL eSOL - SOL 비활성화 (Stop Image)", "C4 F8 00 FE"),
    EcCommand("start", "HP Instant-On-Logo - Handshake (IOL Enable)", "C4 FF 80 50 82 01 C3"),
    EcCommand("end", "HP Instant-On-Logo - Stop", "C4 FF 80 50 81"),
    EcCommand("start", "ASUS OLED APOL - 로고 표시 (idx 01)", "C4 FF 80 54 02 01"),
    EcCommand("end", "ASUS OLED APOL - 로고 Off", "C4 FF 80 54 88"),
]


def default_ec_commands() -> List[EcCommand]:
    return [
        EcCommand("start", "DELL eSOL - Dell 로고 (Mode00 Idx00)", "C4 F8 00 00 00"),
        EcCommand("end", "DELL eSOL - SOL 비활성화 (Stop Image)", "C4 F8 00 FE"),
    ]


def parse_bytes_hex(text: str) -> List[int]:
    tokens = text.replace(",", " ").split()
    return [int(tok, 16) & 0xFF for tok in tokens]


# ---------------------------------------------------------------------------
# EC CMD 빌더 - KEN_POL_CMD_.xlsx ("빌더"/"Data" 시트)의 제조사/모드/파라미터
# 정의와 HEX 조립 수식을 그대로 옮긴 것. 시트의 Z/AA열 수식과 1:1로 대응한다.
# ---------------------------------------------------------------------------

@dataclass
class ModeParamSpec:
    label: str
    hint: str


@dataclass
class ModeSpec:
    code: int
    vendor: str
    mode_name: str
    i2c_info: str
    description: str
    params: List[ModeParamSpec]
    builder: Optional[Callable[[List[str]], List[int]]]  # None = 읽기 전용(입력/추가 불가)

    @property
    def readonly(self) -> bool:
        return self.builder is None


def _split16(v: int) -> Tuple[int, int]:
    v &= 0xFFFF
    return (v >> 8) & 0xFF, v & 0xFF


def _hexdigit_glyph(ch: str) -> int:
    """DELL Mode02 에러 코드 1글자(0-9/A-F) -> PPT 스펙 hex-glyph 테이블 값(0x0B~0x1A)."""
    return 0x0B + int(ch, 16)


def _ascii_hex_bytes(text: str) -> List[int]:
    return [ord(c) & 0xFF for c in text]


def _build_dell_mode03(p: List[str]) -> List[int]:
    fmt = int(p[0])
    font = int(p[1])
    outmode = int(p[2])
    scale = int(p[3])
    length = int(p[4])
    x = int(p[5])
    y = int(p[6])
    inf = (font & 0xFF) + (outmode * 4) + (fmt * 8) + (scale * 32)
    xh, xl = _split16(x)
    yh, yl = _split16(y)
    tail = _ascii_hex_bytes(p[7]) if fmt == 0 else parse_bytes_hex(p[7])
    return [0xC4, 0xF8, 0x00, 0x03, length & 0xFF, inf & 0xFF, xh, xl, yh, yl] + tail


MODE_SPECS: List[ModeSpec] = [
    ModeSpec(11, "DELL", "Mode 00 - 로고만 표시", "Slave 0xC4 · Reg 0xF8 0x00",
             "Dell 로고, Sign of Life, 블랭크 화면 중 하나를 표시합니다.",
             [ModeParamSpec("Index (표시 이미지)", "00=Dell 로고 / 01=Sign of Life / FF=화면 지움 (2자리 HEX)")],
             lambda p: [0xC4, 0xF8, 0x00, 0x00, int(p[0], 16)]),

    ModeSpec(12, "DELL", "Mode 01 - 부팅 메시지", "Slave 0xC4 · Reg 0xF8 0x00",
             "기본 화면(Mode00) 위에 부팅 메시지를 겹쳐 표시합니다.",
             [ModeParamSpec("Mode00-Index (기본화면)", "00, 01, 02 중 입력"),
              ModeParamSpec("Index (메시지 번호)", "00=부팅 지연 메시지 / 01~07=예약 / FF=화면 지움")],
             lambda p: [0xC4, 0xF8, 0x00, 0x00, int(p[0], 16), 0x01, int(p[1], 16)]),

    ModeSpec(13, "DELL", "Mode 02 - 시스템 에러 코드", "Slave 0xC4 · Reg 0xF8 0x00",
             "기본 화면 위에 2자리 16진수 에러 코드를 표시합니다.",
             [ModeParamSpec("Mode00-Index (기본화면)", "00, 01, 02 중 입력"),
              ModeParamSpec("에러 코드 1번째 자리", "0-9 또는 A-F 중 1글자"),
              ModeParamSpec("에러 코드 2번째 자리", "0-9 또는 A-F 중 1글자")],
             lambda p: [0xC4, 0xF8, 0x00, 0x00, int(p[0], 16), 0x02, 0x00,
                        _hexdigit_glyph(p[1]), _hexdigit_glyph(p[2])]),

    ModeSpec(14, "DELL", "Mode 03 - 텍스트/패턴 프린트", "Slave 0xC4 · Reg 0xF8 0x00",
             "지정 좌표에 텍스트 또는 패턴을 출력합니다.",
             [ModeParamSpec("출력 형식", "0=텍스트 / 1=패턴"),
              ModeParamSpec("폰트 선택", "0-3 (기본 0, 텍스트 전용)"),
              ModeParamSpec("출력 모드", "0=Print / 1=Clean"),
              ModeParamSpec("패턴 배율", "0=x1 / 1=x2 / 2=x3 / 3=x4 (패턴 전용)"),
              ModeParamSpec("Len (길이)", "문자 수 또는 패턴 코드 개수, 십진수 (최대 255)"),
              ModeParamSpec("X 좌표", "0~4095, 픽셀 단위 (십진수)"),
              ModeParamSpec("Y 좌표", "0~4095, 라인 단위 (십진수)"),
              ModeParamSpec("텍스트 또는 패턴 코드",
                            "텍스트 모드: 문자 그대로 입력 (예: DELL CORP) / "
                            "패턴 모드: HEX 바이트 직접 입력 (예: 9E 0A)")],
             _build_dell_mode03),

    ModeSpec(15, "DELL", "Mode 04 - 로고/QR 표시", "Slave 0xC4 · Reg 0xF8 0x00",
             "지정 좌표에 로고 또는 QR코드를 표시합니다.",
             [ModeParamSpec("로고 Index", "00=Dell / 01=QR코드 / 04=AW 로고 (2자리 HEX)"),
              ModeParamSpec("배율 (Z)", "00=x1 / 01=x2 / 02=x3 / 03=x4 (QR 전용)"),
              ModeParamSpec("X 좌표", "픽셀 단위, 십진수"),
              ModeParamSpec("Y 좌표", "라인 단위, 십진수")],
             lambda p: [0xC4, 0xF8, 0x00, 0x04, int(p[0], 16), int(p[1], 16),
                        *_split16(int(p[2])), *_split16(int(p[3]))]),

    ModeSpec(16, "DELL", "Mode 05 - 애니메이션(밝기 전환)", "Slave 0xC4 · Reg 0xF8 0x00",
             "밝기 페이드 인/아웃 애니메이션을 설정합니다.",
             [ModeParamSpec("SCM (Single Cycle Mode)", "00=반복 / 01=1회, HEX(00-FF)"),
              ModeParamSpec("FCT (Fade Cycle Time)", "HEX(00-FF), 0.5s 단위"),
              ModeParamSpec("IHT (Image Hold Time)", "HEX(00-0F), 0.05s 단위, 기본 02"),
              ModeParamSpec("CHT1 (Conversion Hold1)", "HEX(00-0A), 10%×Tfc 단위"),
              ModeParamSpec("CHT2 (Conversion Hold2)", "HEX(00-0A), 10%×Tfc 단위"),
              ModeParamSpec("RST (Rising Time)", "HEX(00-0A), 10%×Tfc 단위"),
              ModeParamSpec("FAT (Falling Time)", "HEX(00-0A), 10%×Tfc 단위"),
              ModeParamSpec("LVBS (시작 밝기)", "HEX 00(L0)~FF(L255)"),
              ModeParamSpec("LVBC (전환 밝기)", "HEX 00(L0)~FF(L255)")],
             lambda p: [0xC4, 0xF8, 0x00, 0x05] + [int(x, 16) for x in p]),

    ModeSpec(17, "DELL", "Mode 06 - 화면 영역 지우기", "Slave 0xC4 · Reg 0xF8 0x00",
             "지정 좌표 영역의 로고/QR/패턴을 지웁니다.",
             [ModeParamSpec("X1 (시작 X좌표)", "픽셀, 십진수"),
              ModeParamSpec("Y1 (시작 Y좌표)", "라인, 십진수"),
              ModeParamSpec("X2 (종료 X좌표)", "픽셀, 십진수"),
              ModeParamSpec("Y2 (종료 Y좌표)", "라인, 십진수")],
             lambda p: [0xC4, 0xF8, 0x00, 0x06,
                        *_split16(int(p[0])), *_split16(int(p[1])),
                        *_split16(int(p[2])), *_split16(int(p[3]))]),

    ModeSpec(18, "DELL", "Mode 07 - 패널 정보 읽기", "Slave 0xC4 · Reg 0xF8 0x00",
             "eSOL 버전 및 패널 해상도 정보를 읽어옵니다 (읽기 전용 - write 시퀀스에는 추가할 수 없습니다).",
             [], None),

    ModeSpec(19, "DELL", "Mode 10(0x0A) - 장치 식별", "Slave 0xC4 · Reg 0xF8 0x00",
             "I2C_INT가 TCON에 의해 발생했는지 식별합니다 (읽기 전용 - write 시퀀스에는 추가할 수 없습니다).",
             [], None),

    ModeSpec(21, "HP", "Handshake - IOL Enable 요청", "Slave 0xC4 · Reg 0xFF 0x80 0x50",
             "시스템 펌웨어와 TCON 간 핸드셰이크입니다 (고정 명령, 입력 항목 없음).",
             [], lambda p: [0xC4, 0xFF, 0x80, 0x50, 0x82, 0x01, 0xC3]),

    ModeSpec(22, "HP", "로고/메시지 표시", "Slave 0xC4 · Reg 0xFF 0x80 0x50",
             "로고 이미지와 시스템 메시지를 표시합니다 (브리딩 효과 지원).",
             [ModeParamSpec("로고 이미지 Index (XX)", "HEX 값 입력 (예: 01)"),
              ModeParamSpec("메시지 Index (YY)",
                            "00=메시지 없음 / 01=BIOS·FW 업데이트 / 02=설정변경 / 03=전원버튼 알림 / 04=시스템 에러")],
             lambda p: [0xC4, 0xFF, 0x80, 0x50, 0x03, int(p[0], 16), int(p[1], 16)]),

    ModeSpec(23, "HP", "기능 정지(Stop)", "Slave 0xC4 · Reg 0xFF 0x80 0x50",
             "Instant-On-Logo 기능을 정지합니다 (고정 명령, 입력 항목 없음).",
             [], lambda p: [0xC4, 0xFF, 0x80, 0x50, 0x81]),

    ModeSpec(24, "HP", "기능 정보 읽기", "Slave 0xC4 · Reg 0xFF 0x80 0x50",
             "버전 및 TCON 펌웨어 정보를 읽어옵니다 (읽기 전용 - write 시퀀스에는 추가할 수 없습니다).",
             [], None),

    ModeSpec(25, "HP", "로고 위치 설정", "Slave 0xC4 · Reg 0xFF 0x80 0x50",
             "로고 표시 기본 위치 인덱스를 설정합니다.",
             [ModeParamSpec("위치 Index (ZZ)", "0은 무효값, 1 이상 HEX 입력 (예: 01, 02)")],
             lambda p: [0xC4, 0xFF, 0x80, 0x50, 0x09, 0x02, int(p[0], 16)]),

    ModeSpec(31, "ASUS", "로고 표시", "Slave 0xC4 · Reg 0xFF 0x80 0x54",
             "ASUS / White ROG / ProArt 로고를 표시합니다.",
             [ModeParamSpec("로고 Index", "01=ASUS / 04=White ROG / 05=ProArt")],
             lambda p: [0xC4, 0xFF, 0x80, 0x54, 0x02, int(p[0], 16)]),

    ModeSpec(32, "ASUS", "로고 끄기(Off)", "Slave 0xC4 · Reg 0xFF 0x80 0x54",
             "Power-On Logo 표시를 끕니다 (고정 명령, 입력 항목 없음).",
             [], lambda p: [0xC4, 0xFF, 0x80, 0x54, 0x88]),
]

MODE_VENDORS: List[str] = ["DELL", "HP", "ASUS"]


def bus_byte_to_addr7(bus_byte: int) -> int:
    """POL_Command_Reference.pdf의 "S C4 ..." 같은 예시는 R/W 비트까지 포함된
    8bit 버스 바이트다. Wire.beginTransmission()/i2cpy.writeto()는 7bit 주소를
    받으므로 여기서 우측으로 1비트 시프트해 변환한다 (0xC4 -> 0x62)."""
    return (bus_byte >> 1) & 0x7F


def generate_sequence(params: List[TimingParam], ec_commands: List[EcCommand]) -> List[SeqEvent]:
    """Boot Logo -> 정상 영상 -> Power-off 시나리오에 따라 t=0(LCD VCC on) 기준 절대시각
    이벤트를 만든다 (구성도/타이밍도 근거). EC CMD는 trigger("start"/"end")별로 여러 건을
    등록할 수 있으며, 같은 trigger의 커맨드는 순서대로 이어서(back-to-back) 전송된다."""
    ta1 = find_param(params, "Ta1").value_ms
    ta2 = find_param(params, "Ta2").value_ms
    ta = find_param(params, "Ta").value_ms
    tb = find_param(params, "Tb").value_ms
    td1 = find_param(params, "Td1").value_ms
    te = find_param(params, "Te").value_ms
    tg = find_param(params, "Tg").value_ms
    tf = find_param(params, "Tf").value_ms
    t12 = find_param(params, "T12").value_ms

    events = [
        SeqEvent(0, "VCC", "GPIO", 1, "LCD 전원 인가 (t=0 기준)"),
        SeqEvent(0, "I2C_INT", "GPIO", 1, "t=0 초기값 - I2C_INT High (Ta1 동안 유지)"),
    ]

    t = ta1
    events.append(SeqEvent(t, "I2C_INT", "GPIO", 0, "Ta1 경과 - I2C_INT falling"))

    t += ta2
    events.append(SeqEvent(t, "I2C_INT", "GPIO", 1, "Ta2 경과 - I2C_INT rising"))

    t += ta
    i2c_start = t

    def emit_chain(cmds: List[EcCommand], t_start: int, first_duration: int, desc_prefix: str):
        t_cursor = t_start
        for i, cmd in enumerate(cmds):
            data = parse_bytes_hex(cmd.bytes_hex)
            if not data:
                continue
            dur = first_duration if i == 0 else EC_END_BLOCK_MS
            desc = (f"{desc_prefix} - {cmd.label} 시작, {dur}ms 동안 수행" if i == 0
                    else f"{cmd.label}")
            events.append(SeqEvent(t_cursor, "I2C", "I2C_WRITE", tuple(data), desc, duration_ms=dur))
            t_cursor += dur

    start_cmds = [c for c in ec_commands if c.trigger == "start"]
    emit_chain(start_cmds, i2c_start, tb, "Ta 경과")

    events.append(SeqEvent(td1, "BL_EN", "GPIO", 1, "Td1 경과 - Backlight On"))

    t_video_start = td1 + te
    events.append(SeqEvent(
        t_video_start, "BL_PWM", "GPIO", 1,
        "Te 경과 - Backlight PWM On (Main link Available video data 시작)"
    ))

    t_ec_end = t_video_start + tg
    end_cmds = [c for c in ec_commands if c.trigger == "end"]
    emit_chain(end_cmds, t_ec_end, EC_END_BLOCK_MS, "Tg 경과")

    t_off = t_ec_end + tf
    events.append(SeqEvent(t_off, "BL_EN", "GPIO", 0, "Tf 경과 - Backlight Off"))
    events.append(SeqEvent(t_off, "BL_PWM", "GPIO", 0, "Tf 경과 - Backlight PWM Off"))
    events.append(SeqEvent(t_off, "VCC", "GPIO", 0, "Tf 경과 - LCD 전원 차단 시작 (T12 동안 유지)"))

    events.append(SeqEvent(t_off + t12, "VCC", "GPIO", 1, "T12 경과 - LCD 전원 재인가"))

    events.sort(key=lambda e: e.t_ms)
    return events


# ---------------------------------------------------------------------------
# 멀티채널 타이밍 다이어그램
# ---------------------------------------------------------------------------

class MultiChannelDiagram(FigureCanvas):
    """
    타이밍도(스펙 원본)의 6개 레인 + POL_TX_Emulator가 실제 구동하는 BL_PWM을 더해
    7개 레인으로 그린다.

    "Main link"(eDP 링크 학습 상태)와 "Display"(TCON 내부 로고/영상 상태)는
    구성도(포트 다이어그램) 상 POL_TX_Emulator -> WS101A 배선에 대응하는 물리
    핀이 없다 - eDP 링크/TCON 내부 상태이므로, 여기서는 GPIO 스텝 신호가 아니라
    참고용 색상 밴드로만 표시한다 (포트 매핑 테이블에도 추가하지 않는다).
    """

    LANES = ["VCC", "I2C_INT", "Main link", "Display", "I2C", "BL_EN", "BL_PWM"]
    BAND_LANES = {"Main link", "Display"}
    LANE_H = 1.0
    LANE_GAP = 0.45

    COLOR_GRAY = "#5b5b5b"
    COLOR_GREEN = "#7cb342"
    COLOR_ORANGE = "#f2b134"

    def __init__(self):
        self.fig = Figure(figsize=(9.0, 6.4), constrained_layout=True)
        super().__init__(self.fig)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMinimumSize(560, 380)
        self.ax = self.fig.add_subplot(111)
        self.plot(events=[], params=[], cursor_ms=None)

    def _lane_bottom(self, name: str) -> float:
        row_from_bottom = len(self.LANES) - 1 - self.LANES.index(name)
        return row_from_bottom * (self.LANE_H + self.LANE_GAP)

    def plot(self, events: List[SeqEvent], params: List[TimingParam], cursor_ms: Optional[float] = None):
        self.ax.clear()
        self.ax.set_xlabel("t (ms)")
        self.ax.set_yticks([self._lane_bottom(name) + self.LANE_H / 2 for name in self.LANES])
        self.ax.set_yticklabels(self.LANES)
        self.ax.grid(True, axis="x", linewidth=0.3)

        step_lanes = [n for n in self.LANES if n not in self.BAND_LANES and n != "I2C"]
        gpio_events = {name: [] for name in step_lanes}
        i2c_blocks: List[Tuple[int, int]] = []
        end_t = 10
        for e in events:
            end_t = max(end_t, e.t_ms)
            if e.action == "GPIO" and e.port in gpio_events:
                gpio_events[e.port].append((e.t_ms, e.value))
            elif e.action == "I2C_WRITE":
                i2c_blocks.append((e.t_ms, max(e.duration_ms, 1)))
        for t0, w in i2c_blocks:
            end_t = max(end_t, t0 + w)
        end_t += 80

        for name, pts in gpio_events.items():
            base = self._lane_bottom(name)
            pts = sorted(pts)
            xs, ys = [0], [0]
            level = 0
            for t_ms, val in pts:
                xs += [t_ms, t_ms]
                ys += [level, val]
                level = val
            xs.append(end_t)
            ys.append(level)
            ys_scaled = [base + 0.15 + v * (self.LANE_H - 0.3) for v in ys]
            self.ax.step(xs, ys_scaled, where="post", linewidth=1.3)

        if i2c_blocks:
            base = self._lane_bottom("I2C")
            self.ax.broken_barh(i2c_blocks, (base + 0.2, self.LANE_H - 0.4),
                                 facecolor=self.COLOR_GRAY)

        if cursor_ms is not None:
            self.ax.axvline(cursor_ms, linestyle="--", linewidth=1, color="gray")

        top_y = self._lane_bottom(self.LANES[0]) + self.LANE_H + 0.9
        bottom_y = -0.9
        self.ax.set_ylim(bottom_y - 0.7, top_y + 0.5)
        self.ax.set_xlim(0, end_t)

        if params and i2c_blocks:
            self._plot_bands(params, i2c_blocks, end_t)
            self._annotate(params, i2c_blocks, top_y, bottom_y)

        self.draw_idle()

    # ---------------- Main link / Display 상태 밴드 ----------------
    def _plot_bands(self, params: List[TimingParam], i2c_blocks: List[Tuple[int, int]], end_t: float):
        i2c_start, tb = i2c_blocks[0]
        tc = find_param(params, "Tc").value_ms
        td1 = find_param(params, "Td1").value_ms
        te = find_param(params, "Te").value_ms
        tg = find_param(params, "Tg").value_ms
        tf = find_param(params, "Tf").value_ms

        t_video_start = td1 + te
        end_block = next((b for b in i2c_blocks if b[0] >= t_video_start), None)
        t_ec_end = end_block[0] if end_block else t_video_start + tg
        t_off = t_ec_end + tf

        G, GR, OR = self.COLOR_GRAY, self.COLOR_GREEN, self.COLOR_ORANGE
        main_link = [
            (i2c_start, tb, "Link\nTraining", G),
            (i2c_start + tb, max(t_video_start - (i2c_start + tb), 0), "Idle", GR),
            (t_video_start, max(t_off - t_video_start, 0), "Available\nvideo data", OR),
            (t_off, max(end_t - t_off, 0), "Idle or off", GR),
        ]
        display = [
            (i2c_start, tb + tc, "Black Video\n(TCON gen)", G),
            (i2c_start + tb + tc, max(t_ec_end - (i2c_start + tb + tc), 0), "Dell logo\n(TCON gen)", GR),
            (t_ec_end, max(t_off - t_ec_end, 0), "Available\nvideo data", OR),
            (t_off, max(end_t - t_off, 0), "Automatic\nBlack Video", GR),
        ]
        self._draw_band("Main link", main_link)
        self._draw_band("Display", display)

    def _draw_band(self, lane_name: str, segments):
        base = self._lane_bottom(lane_name)
        for t0, w, label, color in segments:
            if w <= 0:
                continue
            self.ax.broken_barh([(t0, w)], (base + 0.1, self.LANE_H - 0.2),
                                 facecolor=color, edgecolor="white", linewidth=0.6)
            self.ax.text(t0 + w / 2, base + self.LANE_H / 2, label,
                         ha="center", va="center", fontsize=6.5, color="white")

    # ---------------- 파라미터 주석 (상단: Ta1/Ta2/Ta/Tb/Tc 체인, 하단: Td1/Te/Tg/Tf/T12 체인) ----------------
    def _annotate(self, params: List[TimingParam], i2c_blocks: List[Tuple[int, int]],
                  top_y: float, bottom_y: float):
        ta1 = find_param(params, "Ta1").value_ms
        ta2 = find_param(params, "Ta2").value_ms
        ta = find_param(params, "Ta").value_ms
        tc = find_param(params, "Tc").value_ms
        td1 = find_param(params, "Td1").value_ms
        te = find_param(params, "Te").value_ms
        tg = find_param(params, "Tg").value_ms
        tf = find_param(params, "Tf").value_ms
        t12 = find_param(params, "T12").value_ms

        i2c_start, tb = i2c_blocks[0]

        chain_top = [(0, ta1, "Ta1"), (ta1, ta2, "Ta2"),
                     (ta1 + ta2, ta, "Ta"), (i2c_start, tb, "Tb"),
                     (i2c_start + tb, tc, "Tc")]
        for x0, w, label in chain_top:
            self._span(x0, x0 + w, top_y, label)

        t_video_start = td1 + te
        end_block = next((b for b in i2c_blocks if b[0] >= t_video_start), None)
        t_ec_end = end_block[0] if end_block else t_video_start + tg
        chain_bottom = [(0, td1, "Td1"), (td1, te, "Te"),
                         (t_video_start, tg, "Tg"),
                         (t_ec_end, tf, "Tf"),
                         (t_ec_end + tf, t12, "T12")]
        for x0, w, label in chain_bottom:
            self._span(x0, x0 + w, bottom_y, label)

        if end_block is not None:
            ec_end_t0, ec_end_w = end_block
            self.ax.text(ec_end_t0 + ec_end_w / 2, self._lane_bottom("I2C") + self.LANE_H + 0.08,
                         "EC End", ha="center", va="bottom", fontsize=7, color="#c0392b")

    def _span(self, x0: float, x1: float, y: float, label: str):
        if x1 <= x0:
            return
        self.ax.annotate(
            "", xy=(x1, y), xytext=(x0, y),
            arrowprops=dict(arrowstyle="<->", color="#2c3e50", linewidth=0.8),
        )
        self.ax.text((x0 + x1) / 2, y - 0.12, label, ha="center", va="top",
                     fontsize=7.5, color="#2c3e50")


# ---------------------------------------------------------------------------
# 행을 마우스 드래그로 재정렬할 수 있는 QTableWidget
# ---------------------------------------------------------------------------

class ReorderableTableWidget(QTableWidget):
    """QTableWidget의 기본 InternalMove 드래그는 셀 데이터를 안정적으로 옮기지
    못하고(빈 행이 생기는 등) 값이 유실될 수 있어, 드롭 시 원본 행의 텍스트/데이터를
    직접 스냅샷 떠서 재구성한다."""

    def dropEvent(self, event):
        if event.source() is not self:
            event.ignore()
            return

        src_row = self.currentRow()
        target_index = self.indexAt(event.pos())
        dst_row = target_index.row() if target_index.isValid() else self.rowCount() - 1
        if src_row < 0 or dst_row < 0 or src_row == dst_row:
            event.ignore()
            return

        if self.visualRect(target_index).center().y() < event.pos().y():
            dst_row += 1

        snapshot = []
        for col in range(self.columnCount()):
            item = self.item(src_row, col)
            snapshot.append((item.text() if item else "",
                              item.data(Qt.UserRole) if item else None,
                              item.flags() if item else Qt.ItemIsEnabled | Qt.ItemIsSelectable))

        self.removeRow(src_row)
        if dst_row > src_row:
            dst_row -= 1
        self.insertRow(dst_row)
        for col, (text, user_data, flags) in enumerate(snapshot):
            new_item = QTableWidgetItem(text)
            new_item.setFlags(flags)
            new_item.setData(Qt.UserRole, user_data)
            self.setItem(dst_row, col, new_item)

        self.selectRow(dst_row)
        # 우리가 이미 행을 직접 옮겼으므로, Qt가 InternalMove 드래그 종료 후
        # "원본 선택 행"을 한 번 더 지우는 기본 동작(clearOrRemove)이 실행되지
        # 않도록 액션을 MoveAction이 아닌 값으로 남겨 둔다 - 그렇지 않으면
        # 방금 채운 대상 행이 다시 삭제되어 값이 사라진다.
        event.setDropAction(Qt.CopyAction)
        event.accept()


# ---------------------------------------------------------------------------
# 메인 윈도우
# ---------------------------------------------------------------------------

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("POL_TX_Emulator Controller (ESP32)")
        self.resize(1200, 820)

        self.link = ESP32Link()
        self.ports: List[Port] = list(DEFAULT_PORTS)
        self.params: List[TimingParam] = default_params()
        self.events: List[SeqEvent] = []
        self.total_ms = 0
        self.loop_enabled = False

        self.poll_timer = QTimer(self)
        self.poll_timer.setInterval(30)
        self.poll_timer.timeout.connect(self._poll_serial)

        self._build_ui()
        self._refresh_sequence(rebuild_diagram_only=False)

    # ---------------- UI 구성 ----------------
    def _build_ui(self):
        self.tabs = QTabWidget()
        self.setCentralWidget(self.tabs)

        main_tab = QWidget()
        root = QVBoxLayout(main_tab)

        root.addWidget(self._build_conn_panel())

        top_split = QSplitter(Qt.Horizontal)
        top_split.addWidget(self._build_port_panel())
        top_split.addWidget(self._build_diagram_panel())
        top_split.setSizes([420, 780])
        top_split.setStretchFactor(0, 0)
        top_split.setStretchFactor(1, 1)
        root.addWidget(top_split, 2)

        root.addWidget(self._build_timing_param_panel(), 1)
        root.addWidget(self._build_control_panel())
        root.addWidget(self._build_log_panel())

        self.tabs.addTab(main_tab, "실행")
        self.tabs.addTab(self._build_param_tab(), "EC CMD Setting")

    def _build_conn_panel(self) -> QGroupBox:
        box = QGroupBox("ESP32 연결 (CH341 I2C)")
        layout = QHBoxLayout(box)

        layout.addWidget(QLabel("Slave Addr(hex):"))
        self.addr_edit = QLineEdit(f"{DEFAULT_SLAVE_ADDR:02X}")
        self.addr_edit.setFixedWidth(50)
        layout.addWidget(self.addr_edit)

        self.freq_combo = QComboBox()
        self.freq_combo.addItems([label for label, _ in SPEED_OPTIONS])
        self.freq_combo.setCurrentIndex(1)  # 100 kHz(표준)
        layout.addWidget(QLabel("Speed:"))
        layout.addWidget(self.freq_combo)

        self.connect_btn = QPushButton("연결")
        self.connect_btn.clicked.connect(self._on_connect_clicked)
        layout.addWidget(self.connect_btn)

        self.status_label = QLabel("● 연결 안 됨")
        self.status_label.setStyleSheet("color: #a32d2d; font-weight: 600;")
        layout.addWidget(self.status_label)

        layout.addStretch(1)

        direct_send_btn = QPushButton("EC CMD 직접 I2C 전송(테스트)")
        direct_send_btn.setToolTip(
            "ESP32 펌웨어/타이밍 시퀀스를 거치지 않고, 연결된 CH341로 EC CMD 리스트의\n"
            "각 커맨드를 그 자리에서 바로 I2C write한다 (CH341-EC 직결 벤치 테스트용)."
        )
        direct_send_btn.clicked.connect(self._on_direct_ec_send_clicked)
        layout.addWidget(direct_send_btn)

        return box

    def _build_port_panel(self) -> QGroupBox:
        box = QGroupBox("포트 매핑 (POL_TX_Emulator -> ESP32 GPIO)")
        layout = QVBoxLayout(box)

        self.port_table = QTableWidget(len(self.ports), 3)
        self.port_table.setHorizontalHeaderLabels(["포트", "방향", "GPIO"])
        self.port_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self._compact_table(self.port_table)
        for row, p in enumerate(self.ports):
            name_item = QTableWidgetItem(p.name)
            name_item.setFlags(name_item.flags() & ~Qt.ItemIsEditable)
            dir_item = QTableWidgetItem(p.direction)
            dir_item.setFlags(dir_item.flags() & ~Qt.ItemIsEditable)
            gpio_item = QTableWidgetItem("-" if p.gpio is None else str(p.gpio))
            self.port_table.setItem(row, 0, name_item)
            self.port_table.setItem(row, 1, dir_item)
            self.port_table.setItem(row, 2, gpio_item)
        layout.addWidget(self.port_table)
        return box

    def _build_diagram_panel(self) -> QGroupBox:
        box = QGroupBox("타이밍 다이어그램 (멀티채널)")
        layout = QVBoxLayout(box)
        self.diagram = MultiChannelDiagram()
        layout.addWidget(self.diagram)
        return box

    def _build_timing_param_panel(self) -> QGroupBox:
        box = QGroupBox("타이밍 파라미터 (Ta1/Ta2/Ta/Tb/Tc/Td1/Te/Tg/Tf/T12)")
        layout = QVBoxLayout(box)

        self.param_table = QTableWidget(len(self.params), 4)
        self.param_table.setHorizontalHeaderLabels(["파라미터", "Min(ms)", "Max(ms)", "설정(ms)"])
        self.param_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self._compact_table(self.param_table)
        self._fill_param_table()
        layout.addWidget(self.param_table, 1)

        apply_btn = QPushButton("적용 (시퀀스 재생성 + 그래프 갱신)")
        apply_btn.clicked.connect(lambda: self._refresh_sequence(rebuild_diagram_only=False))
        layout.addWidget(apply_btn)

        return box

    def _build_param_tab(self) -> QWidget:
        tab = QWidget()
        layout = QVBoxLayout(tab)

        layout.addWidget(self._build_ec_builder_group())

        layout.addWidget(QLabel("<b>EC CMD 리스트</b> (Start/End 트리거별로 여러 건, 행을 드래그해서 순서 변경)"))
        self.ec_table = ReorderableTableWidget(0, 3)
        self.ec_table.setHorizontalHeaderLabels(["트리거(더블클릭으로 전환)", "라벨", "Bytes(hex, 공백/콤마 구분)"])
        self.ec_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self._compact_table(self.ec_table)
        # 행을 마우스로 끌어서 순서(같은 트리거 내 전송 순서)를 바꿀 수 있게 한다.
        self.ec_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.ec_table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.ec_table.setDragEnabled(True)
        self.ec_table.setAcceptDrops(True)
        self.ec_table.setDropIndicatorShown(True)
        self.ec_table.setDragDropMode(QAbstractItemView.InternalMove)
        self.ec_table.setDragDropOverwriteMode(False)
        self.ec_table.itemDoubleClicked.connect(self._on_ec_item_double_clicked)
        self._fill_ec_table(default_ec_commands())
        layout.addWidget(self.ec_table, 1)

        ec_btn_row = QHBoxLayout()
        preset_combo = QComboBox()
        preset_combo.addItems([p.label for p in EC_PRESETS])
        ec_btn_row.addWidget(preset_combo, 1)
        preset_add_btn = QPushButton("프리셋 추가")
        preset_add_btn.clicked.connect(lambda: self._on_ec_preset_add_clicked(preset_combo))
        ec_btn_row.addWidget(preset_add_btn)
        add_row_btn = QPushButton("+ 빈 행 추가")
        add_row_btn.clicked.connect(self._on_ec_add_row_clicked)
        ec_btn_row.addWidget(add_row_btn)
        remove_row_btn = QPushButton("- 선택 행 삭제")
        remove_row_btn.clicked.connect(self._on_ec_remove_row_clicked)
        ec_btn_row.addWidget(remove_row_btn)
        layout.addLayout(ec_btn_row)

        apply_btn = QPushButton("적용 (시퀀스 재생성 + 그래프 갱신)")
        apply_btn.clicked.connect(lambda: self._refresh_sequence(rebuild_diagram_only=False))
        layout.addWidget(apply_btn)

        return tab

    # ---------------- EC CMD 빌더 (KEN_POL_CMD_.xlsx 기준) ----------------
    def _build_ec_builder_group(self) -> QGroupBox:
        box = QGroupBox("EC CMD 빌더 (KEN_POL_CMD_.xlsx 기준 - 제조사/모드 선택 시 HEX 자동 생성)")
        outer = QVBoxLayout(box)

        top_row = QHBoxLayout()
        top_row.addWidget(QLabel("제조사:"))
        self.builder_vendor_combo = QComboBox()
        self.builder_vendor_combo.addItems(MODE_VENDORS)
        self.builder_vendor_combo.currentIndexChanged.connect(self._on_builder_vendor_changed)
        top_row.addWidget(self.builder_vendor_combo)

        top_row.addWidget(QLabel("모드:"))
        self.builder_mode_combo = QComboBox()
        self.builder_mode_combo.currentIndexChanged.connect(self._on_builder_mode_changed)
        top_row.addWidget(self.builder_mode_combo, 1)
        outer.addLayout(top_row)

        self.builder_info_label = QLabel()
        self.builder_info_label.setWordWrap(True)
        outer.addWidget(self.builder_info_label)

        self.builder_param_area = QGridLayout()
        outer.addLayout(self.builder_param_area)
        self.builder_param_edits: List[QLineEdit] = []

        self.builder_preview_label = QLabel()
        self.builder_preview_label.setWordWrap(True)
        self.builder_preview_label.setStyleSheet("font-family: Consolas, monospace; color: #2c3e50;")
        outer.addWidget(self.builder_preview_label)

        bottom_row = QHBoxLayout()
        bottom_row.addWidget(QLabel("추가할 트리거:"))
        self.builder_trigger_combo = QComboBox()
        self.builder_trigger_combo.addItems(["Start (Ta 경과)", "End (Tg 경과)"])
        bottom_row.addWidget(self.builder_trigger_combo)
        self.builder_add_btn = QPushButton("EC CMD 리스트에 추가")
        self.builder_add_btn.clicked.connect(self._on_builder_add_clicked)
        bottom_row.addWidget(self.builder_add_btn)
        bottom_row.addStretch(1)
        outer.addLayout(bottom_row)

        self._on_builder_vendor_changed()
        return box

    def _current_mode_spec(self) -> ModeSpec:
        vendor = self.builder_vendor_combo.currentText()
        modes = [m for m in MODE_SPECS if m.vendor == vendor]
        idx = self.builder_mode_combo.currentIndex()
        if idx < 0 or idx >= len(modes):
            idx = 0
        return modes[idx]

    def _on_builder_vendor_changed(self):
        vendor = self.builder_vendor_combo.currentText()
        self.builder_mode_combo.blockSignals(True)
        self.builder_mode_combo.clear()
        self.builder_mode_combo.addItems([m.mode_name for m in MODE_SPECS if m.vendor == vendor])
        self.builder_mode_combo.blockSignals(False)
        self._on_builder_mode_changed()

    def _on_builder_mode_changed(self):
        spec = self._current_mode_spec()
        self.builder_info_label.setText(f"{spec.i2c_info}\n{spec.description}")

        while self.builder_param_area.count():
            item = self.builder_param_area.takeAt(0)
            w = item.widget()
            if w:
                w.deleteLater()
        self.builder_param_edits = []

        for row, param in enumerate(spec.params):
            label = QLabel(param.label)
            label.setStyleSheet("font-weight: 600;")
            edit = QLineEdit()
            edit.setPlaceholderText(param.hint)
            edit.setToolTip(param.hint)
            edit.textChanged.connect(self._update_builder_preview)
            self.builder_param_area.addWidget(label, row, 0)
            self.builder_param_area.addWidget(edit, row, 1)
            self.builder_param_edits.append(edit)

        self.builder_add_btn.setEnabled(not spec.readonly)
        self._update_builder_preview()

    def _update_builder_preview(self):
        spec = self._current_mode_spec()
        if spec.readonly:
            self.builder_preview_label.setText("(읽기 전용 커맨드 - EC CMD 리스트에는 추가할 수 없습니다)")
            return
        values = [e.text().strip() for e in self.builder_param_edits]
        try:
            data = spec.builder(values)
            hex_str = " ".join(f"{b:02X}" for b in data)
            self.builder_preview_label.setText("생성된 HEX: " + hex_str)
        except Exception as exc:
            self.builder_preview_label.setText(f"입력값을 확인하세요 ({exc})")

    def _on_builder_add_clicked(self):
        spec = self._current_mode_spec()
        if spec.readonly:
            return
        values = [e.text().strip() for e in self.builder_param_edits]
        try:
            data = spec.builder(values)
        except Exception as exc:
            QMessageBox.warning(self, "알림", f"입력값을 확인하세요: {exc}")
            return
        bytes_hex = " ".join(f"{b:02X}" for b in data)
        trigger = "start" if self.builder_trigger_combo.currentIndex() == 0 else "end"
        label = f"{spec.vendor} - {spec.mode_name}"
        self._add_ec_row(EcCommand(trigger, label, bytes_hex))

    def _fill_param_table(self):
        self.param_table.setRowCount(len(self.params))
        for row, p in enumerate(self.params):
            name_item = QTableWidgetItem(p.name)
            name_item.setFlags(name_item.flags() & ~Qt.ItemIsEditable)
            name_item.setToolTip(p.desc)
            min_item = QTableWidgetItem("--" if p.min_ms is None else str(p.min_ms))
            min_item.setFlags(min_item.flags() & ~Qt.ItemIsEditable)
            max_item = QTableWidgetItem("--" if p.max_ms is None else str(p.max_ms))
            max_item.setFlags(max_item.flags() & ~Qt.ItemIsEditable)
            val_item = QTableWidgetItem(str(p.value_ms))
            if not p.drives_event:
                val_item.setFlags(val_item.flags() & ~Qt.ItemIsEditable)
            self.param_table.setItem(row, 0, name_item)
            self.param_table.setItem(row, 1, min_item)
            self.param_table.setItem(row, 2, max_item)
            self.param_table.setItem(row, 3, val_item)

    # ---------------- EC CMD (멀티, Start/End 트리거) ----------------
    def _fill_ec_table(self, commands: List[EcCommand]):
        self.ec_table.setRowCount(0)
        for cmd in commands:
            self._add_ec_row(cmd)

    _TRIGGER_TEXT = {"start": "Start (Ta 경과)", "end": "End (Tg 경과)"}

    def _add_ec_row(self, cmd: EcCommand):
        row = self.ec_table.rowCount()
        self.ec_table.insertRow(row)
        trig_item = QTableWidgetItem(self._TRIGGER_TEXT[cmd.trigger])
        trig_item.setFlags(trig_item.flags() & ~Qt.ItemIsEditable)
        trig_item.setData(Qt.UserRole, cmd.trigger)
        self.ec_table.setItem(row, 0, trig_item)
        self.ec_table.setItem(row, 1, QTableWidgetItem(cmd.label))
        self.ec_table.setItem(row, 2, QTableWidgetItem(cmd.bytes_hex))

    def _on_ec_item_double_clicked(self, item: QTableWidgetItem):
        if item.column() != 0:
            return
        trigger = "end" if item.data(Qt.UserRole) == "start" else "start"
        item.setData(Qt.UserRole, trigger)
        item.setText(self._TRIGGER_TEXT[trigger])

    def _read_ec_commands_from_table(self) -> List[EcCommand]:
        commands = []
        for row in range(self.ec_table.rowCount()):
            trig_item = self.ec_table.item(row, 0)
            label_item = self.ec_table.item(row, 1)
            bytes_item = self.ec_table.item(row, 2)
            trigger = trig_item.data(Qt.UserRole) if trig_item else "start"
            label = label_item.text().strip() if label_item else ""
            bytes_hex = bytes_item.text().strip() if bytes_item else ""
            if bytes_hex:
                commands.append(EcCommand(trigger, label, bytes_hex))
        return commands

    def _on_ec_add_row_clicked(self):
        self._add_ec_row(EcCommand("start", "", ""))

    def _on_ec_remove_row_clicked(self):
        rows = sorted({idx.row() for idx in self.ec_table.selectedIndexes()}, reverse=True)
        for row in rows:
            self.ec_table.removeRow(row)

    def _on_ec_preset_add_clicked(self, preset_combo: QComboBox):
        preset = EC_PRESETS[preset_combo.currentIndex()]
        self._add_ec_row(EcCommand(preset.trigger, preset.label, preset.bytes_hex))

    @staticmethod
    def _compact_table(table: QTableWidget):
        """줄간격을 촘촘히 해서 한 화면에 더 많은 행이 보이도록 한다."""
        table.verticalHeader().setDefaultSectionSize(20)
        table.verticalHeader().setVisible(False)
        table.horizontalHeader().setFixedHeight(22)
        table.setStyleSheet(
            "QTableWidget { font-size: 9pt; }"
            "QTableWidget::item { padding: 1px 4px; }"
            "QHeaderView::section { padding: 2px 4px; font-size: 9pt; }"
        )

    def _build_control_panel(self) -> QGroupBox:
        box = QGroupBox("실행 제어")
        layout = QHBoxLayout(box)

        upload_btn = QPushButton("ESP32로 전송")
        upload_btn.clicked.connect(self._on_upload_clicked)
        layout.addWidget(upload_btn)

        self.start_btn = QPushButton("▶ 시작")
        self.start_btn.clicked.connect(self._on_start_clicked)
        layout.addWidget(self.start_btn)

        self.stop_btn = QPushButton("⏹ 정지")
        self.stop_btn.clicked.connect(self._on_stop_clicked)
        self.stop_btn.setEnabled(False)
        layout.addWidget(self.stop_btn)

        self.loop_check = QCheckBox("반복")
        self.loop_check.stateChanged.connect(lambda v: setattr(self, "loop_enabled", bool(v)))
        layout.addWidget(self.loop_check)

        self.progress = QProgressBar()
        self.progress.setRange(0, 1000)
        layout.addWidget(self.progress, 1)

        self.time_label = QLabel("0 / 0 ms")
        layout.addWidget(self.time_label)

        return box

    def _build_log_panel(self) -> QGroupBox:
        box = QGroupBox("로그")
        layout = QVBoxLayout(box)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(3000)
        self.log_view.setFixedHeight(150)
        layout.addWidget(self.log_view)
        return box

    # ---------------- 포트/파라미터 읽기 ----------------
    def _read_ports_from_table(self) -> List[Port]:
        ports = []
        for row, base in enumerate(self.ports):
            gpio_text = self.port_table.item(row, 2).text().strip()
            gpio = None if gpio_text in ("-", "") else int(gpio_text)
            ports.append(Port(base.name, base.direction, gpio))
        return ports

    def _read_params_from_table(self) -> List[TimingParam]:
        params = []
        for row, base in enumerate(self.params):
            val_text = self.param_table.item(row, 3).text().strip()
            try:
                val = int(val_text)
            except ValueError:
                val = base.value_ms
            if base.min_ms is not None and val < base.min_ms:
                val = base.min_ms
            if base.max_ms is not None and val > base.max_ms:
                val = base.max_ms
            params.append(TimingParam(base.name, base.desc, base.min_ms, base.max_ms, val, base.drives_event))
        return params

    # ---------------- 시퀀스 생성/표시 ----------------
    def _refresh_sequence(self, rebuild_diagram_only: bool):
        self.ports = self._read_ports_from_table()
        self.params = self._read_params_from_table()
        ec_commands = self._read_ec_commands_from_table()
        self.events = generate_sequence(self.params, ec_commands)
        self.total_ms = max((e.t_ms for e in self.events), default=0)

        self.diagram.plot(self.events, self.params)
        self.progress.setValue(0)
        self.time_label.setText(f"0 / {self.total_ms} ms")
        if not rebuild_diagram_only:
            self._log("시퀀스 생성 완료 (" + str(len(self.events)) + "건, 총 " + str(self.total_ms) + " ms)")

    # ---------------- 연결 ----------------
    def _on_connect_clicked(self):
        if self.link.connected:
            self.link.disconnect()
            self.poll_timer.stop()
            self.connect_btn.setText("연결")
            self.status_label.setText("● 연결 안 됨")
            self.status_label.setStyleSheet("color: #a32d2d; font-weight: 600;")
            self._log("ESP32 I2C 연결 해제")
            return

        try:
            addr = int(self.addr_edit.text().strip(), 16)
        except ValueError:
            QMessageBox.warning(self, "알림", "Slave Addr는 16진수로 입력하세요 (예: 42)")
            return
        freq = SPEED_OPTIONS[self.freq_combo.currentIndex()][1]

        ok, msg = self.link.connect(addr, freq)
        self._log(msg)
        if ok:
            sim_suffix = " (SIM)" if self.link.simulated else ""
            self.status_label.setText("● 연결됨" + sim_suffix)
            self.status_label.setStyleSheet("color: #0f6e56; font-weight: 600;")
            self.connect_btn.setText("연결 해제")
            self.poll_timer.start()
            ok_ping, info_ping = self.link.send_line("PING")
            self._log_tx("PING", ok_ping, info_ping)

    def _on_direct_ec_send_clicked(self):
        if not self.link.connected:
            QMessageBox.warning(self, "알림", "먼저 I2C에 연결하세요.")
            return

        ec_commands = self._read_ec_commands_from_table()
        if not ec_commands:
            QMessageBox.information(self, "알림", "EC CMD 리스트가 비어 있습니다 (타이밍 파라미터 편집에서 추가하세요).")
            return

        for cmd in ec_commands:
            data = parse_bytes_hex(cmd.bytes_hex)
            if not data:
                continue
            addr7, payload = bus_byte_to_addr7(data[0]), data[1:]
            ok, msg = self.link.raw_write(addr7, payload)
            tag = "OK" if ok else "FAIL"
            self._log(f"[I2C 직접 전송][{tag}] {cmd.label or '(라벨 없음)'} - {msg}")

    # ---------------- 업로드 / 실행 ----------------
    def _on_upload_clicked(self):
        if not self.link.connected:
            QMessageBox.warning(self, "알림", "먼저 ESP32에 연결하세요.")
            return

        self._refresh_sequence(rebuild_diagram_only=False)

        for p in self.ports:
            self._log_tx(*self.link.cfg_port(p.name, p.gpio, p.direction))

        self._log_tx(*self.link.seq_begin(len(self.events)))
        for e in self.events:
            if e.action == "I2C_WRITE":
                addr7, payload = bus_byte_to_addr7(e.value[0]), list(e.value[1:])
                self._log_tx(*self.link.seq_i2c_write(e.t_ms, "I2C", addr7, payload))
            else:
                self._log_tx(*self.link.seq_gpio(e.t_ms, e.port, int(e.value)))
        self._log_tx(*self.link.seq_end())

    def _on_start_clicked(self):
        if not self.link.connected:
            QMessageBox.warning(self, "알림", "먼저 ESP32에 연결하세요.")
            return
        self._log_tx(*self.link.run(self.loop_enabled))
        self.start_btn.setEnabled(False)
        self.stop_btn.setEnabled(True)
        self.progress.setValue(0)

    def _on_stop_clicked(self):
        self._log_tx(*self.link.stop())
        self.start_btn.setEnabled(True)
        self.stop_btn.setEnabled(False)

    # ---------------- 시리얼 수신 폴링 ----------------
    def _poll_serial(self):
        for line in self.link.poll_lines():
            self._log("[RX] " + line)
            self._handle_rx_line(line)

    def _handle_rx_line(self, line: str):
        parts = line.split(",")
        tag = parts[0]

        if tag == "EVT" and len(parts) >= 2:
            try:
                t_ms = float(parts[1])
            except ValueError:
                return
            total = max(self.total_ms, 1)
            self.progress.setValue(int(min(t_ms, total) / total * 1000))
            self.time_label.setText(f"{int(min(t_ms, total))} / {total} ms")
            self.diagram.plot(self.events, self.params, cursor_ms=t_ms)

        elif tag in ("DONE", "STOPPED"):
            self.start_btn.setEnabled(True)
            self.stop_btn.setEnabled(False)

    def _log(self, text: str):
        self.log_view.appendPlainText(text)

    def _log_tx(self, line: str, ok: bool, info: str):
        """실제 I2C write 성공/실패를 그대로 로그에 남긴다 - 이전에는 하드웨어
        write가 실패해도 항상 "[TX] line"으로만 표시되어 실패를 알 수 없었다."""
        tag = "OK" if ok else "FAIL"
        self._log(f"[TX][{tag}] {line}" + ("" if ok else f"  <- {info}"))


def main():
    import sys
    app = QApplication(sys.argv)
    win = MainWindow()
    win.showMaximized()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
