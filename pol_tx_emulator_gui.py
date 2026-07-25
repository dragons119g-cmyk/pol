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
from typing import List, Optional, Tuple

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton, QComboBox,
    QHBoxLayout, QVBoxLayout, QGridLayout, QGroupBox, QTableWidget,
    QTableWidgetItem, QHeaderView, QCheckBox, QProgressBar, QPlainTextEdit,
    QSplitter, QLineEdit, QMessageBox, QAbstractItemView,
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
    value: object  # int for GPIO, (addr,reg,data) tuple for I2C_WRITE
    desc: str = ""
    duration_ms: int = 0  # I2C_WRITE 이벤트를 다이어그램에 블록으로 그릴 때의 폭


def find_param(params: List[TimingParam], name: str) -> TimingParam:
    return next(p for p in params if p.name == name)


EC_END_BLOCK_MS = 15  # EC CMD(End) 트랜잭션의 다이어그램 표시 폭 (스펙값 아님, 시각화용 고정치)


def generate_sequence(params: List[TimingParam], ec_addr: int, ec_reg: int, ec_data: int,
                       ec_end_reg: int, ec_end_data: int) -> List[SeqEvent]:
    """Boot Logo -> 정상 영상 -> Power-off 시나리오에 따라 t=0(LCD VCC on) 기준 절대시각
    이벤트를 만든다 (구성도/타이밍도 근거)."""
    ta1 = find_param(params, "Ta1").value_ms
    ta2 = find_param(params, "Ta2").value_ms
    ta = find_param(params, "Ta").value_ms
    tb = find_param(params, "Tb").value_ms
    td1 = find_param(params, "Td1").value_ms
    te = find_param(params, "Te").value_ms
    tg = find_param(params, "Tg").value_ms
    tf = find_param(params, "Tf").value_ms
    t12 = find_param(params, "T12").value_ms

    events = [SeqEvent(0, "VCC", "GPIO", 1, "LCD 전원 인가 (t=0 기준)")]

    t = ta1
    events.append(SeqEvent(t, "I2C_INT", "GPIO", 0, "Ta1 경과 - I2C_INT falling"))

    t += ta2
    events.append(SeqEvent(t, "I2C_INT", "GPIO", 1, "Ta2 경과 - I2C_INT rising"))

    t += ta
    i2c_start = t
    events.append(SeqEvent(
        i2c_start, "I2C", "I2C_WRITE", (ec_addr, ec_reg, ec_data),
        f"Ta 경과 - EC CMD(Logo) 시작, Tb={tb}ms 동안 수행", duration_ms=tb
    ))

    events.append(SeqEvent(td1, "BL_EN", "GPIO", 1, "Td1 경과 - Backlight On"))

    t_video_start = td1 + te
    events.append(SeqEvent(
        t_video_start, "BL_PWM", "GPIO", 1,
        "Te 경과 - Backlight PWM On (Main link Available video data 시작)"
    ))

    t_ec_end = t_video_start + tg
    events.append(SeqEvent(
        t_ec_end, "I2C", "I2C_WRITE", (ec_addr, ec_end_reg, ec_end_data),
        "Tg 경과 - EC CMD(End) 전송 (로고 표시 종료 지시)", duration_ms=EC_END_BLOCK_MS
    ))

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
        self.fig = Figure(figsize=(7.5, 5.6), tight_layout=True)
        super().__init__(self.fig)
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
        t_ec_end = i2c_blocks[1][0] if len(i2c_blocks) > 1 else t_video_start + tg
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
        t_ec_end = i2c_blocks[1][0] if len(i2c_blocks) > 1 else t_video_start + tg
        chain_bottom = [(0, td1, "Td1"), (td1, te, "Te"),
                         (t_video_start, tg, "Tg"),
                         (t_ec_end, tf, "Tf"),
                         (t_ec_end + tf, t12, "T12")]
        for x0, w, label in chain_bottom:
            self._span(x0, x0 + w, bottom_y, label)

        if len(i2c_blocks) > 1:
            ec_end_t0, ec_end_w = i2c_blocks[1]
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
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)

        root.addWidget(self._build_conn_panel())

        top_split = QSplitter(Qt.Horizontal)
        top_split.addWidget(self._build_port_panel())
        top_split.addWidget(self._build_diagram_panel())
        top_split.setSizes([420, 780])
        root.addWidget(top_split, 1)

        bottom_split = QSplitter(Qt.Horizontal)
        bottom_split.addWidget(self._build_param_panel())
        bottom_split.addWidget(self._build_sequence_panel())
        bottom_split.setSizes([420, 780])
        root.addWidget(bottom_split, 1)

        root.addWidget(self._build_control_panel())
        root.addWidget(self._build_log_panel())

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
        return box

    def _build_port_panel(self) -> QGroupBox:
        box = QGroupBox("포트 매핑 (POL_TX_Emulator -> ESP32 GPIO)")
        layout = QVBoxLayout(box)

        self.port_table = QTableWidget(len(self.ports), 3)
        self.port_table.setHorizontalHeaderLabels(["포트", "방향", "GPIO"])
        self.port_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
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

    def _build_param_panel(self) -> QGroupBox:
        box = QGroupBox("타이밍 파라미터")
        layout = QVBoxLayout(box)

        self.param_table = QTableWidget(len(self.params), 4)
        self.param_table.setHorizontalHeaderLabels(["파라미터", "Min(ms)", "Max(ms)", "설정(ms)"])
        self.param_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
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
        self.param_table.itemChanged.connect(self._on_param_item_changed)
        layout.addWidget(self.param_table)

        ec_row = QGridLayout()
        ec_row.addWidget(QLabel("EC CMD(Logo) I2C  Addr(hex)"), 0, 0)
        self.ec_addr_edit = QLineEdit("50")
        ec_row.addWidget(self.ec_addr_edit, 0, 1)
        ec_row.addWidget(QLabel("Reg(hex)"), 0, 2)
        self.ec_reg_edit = QLineEdit("00")
        ec_row.addWidget(self.ec_reg_edit, 0, 3)
        ec_row.addWidget(QLabel("Data(hex)"), 0, 4)
        self.ec_data_edit = QLineEdit("01")
        ec_row.addWidget(self.ec_data_edit, 0, 5)

        ec_row.addWidget(QLabel("EC CMD(End) I2C  Addr = 위와 동일, Reg(hex)"), 1, 0)
        self.ec_end_reg_edit = QLineEdit("00")
        ec_row.addWidget(self.ec_end_reg_edit, 1, 3)
        ec_row.addWidget(QLabel("Data(hex)"), 1, 4)
        self.ec_end_data_edit = QLineEdit("00")
        ec_row.addWidget(self.ec_end_data_edit, 1, 5)
        layout.addLayout(ec_row)

        gen_btn = QPushButton("시퀀스 생성 (파라미터 -> 이벤트)")
        gen_btn.clicked.connect(lambda: self._refresh_sequence(rebuild_diagram_only=False))
        layout.addWidget(gen_btn)

        return box

    def _build_sequence_panel(self) -> QGroupBox:
        box = QGroupBox("이벤트 시퀀스 미리보기 (ESP32 전송용, 자동 생성)")
        layout = QVBoxLayout(box)
        self.seq_table = QTableWidget(0, 4)
        self.seq_table.setHorizontalHeaderLabels(["t (ms)", "포트", "값", "설명"])
        self.seq_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.seq_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        layout.addWidget(self.seq_table)
        return box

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

    def _read_ec_cmd(self) -> Tuple[int, int, int, int, int]:
        def h(text, default):
            try:
                return int(text.strip(), 16)
            except Exception:
                return default
        return (
            h(self.ec_addr_edit.text(), 0x50),
            h(self.ec_reg_edit.text(), 0x00),
            h(self.ec_data_edit.text(), 0x01),
            h(self.ec_end_reg_edit.text(), 0x00),
            h(self.ec_end_data_edit.text(), 0x00),
        )

    # ---------------- 시퀀스 생성/표시 ----------------
    def _on_param_item_changed(self, item: QTableWidgetItem):
        if item.column() != 3:  # "설정(ms)" 열만 반응
            return
        self._refresh_sequence(rebuild_diagram_only=True)

    def _refresh_sequence(self, rebuild_diagram_only: bool):
        self.ports = self._read_ports_from_table()
        self.params = self._read_params_from_table()
        addr, reg, data, end_reg, end_data = self._read_ec_cmd()
        self.events = generate_sequence(self.params, addr, reg, data, end_reg, end_data)
        self.total_ms = max((e.t_ms for e in self.events), default=0)

        self.seq_table.setRowCount(0)
        for e in self.events:
            row = self.seq_table.rowCount()
            self.seq_table.insertRow(row)
            if e.action == "I2C_WRITE":
                a, r, d = e.value
                val_text = f"I2C_W 0x{a:02X}/0x{r:02X}/0x{d:02X}"
                port_text = "I2C"
            else:
                val_text = str(e.value)
                port_text = e.port
            for col, text in enumerate([str(e.t_ms), port_text, val_text, e.desc]):
                item = QTableWidgetItem(text)
                item.setFlags(item.flags() & ~Qt.ItemIsEditable)
                self.seq_table.setItem(row, col, item)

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
            self.link.send_line("PING")

    # ---------------- 업로드 / 실행 ----------------
    def _on_upload_clicked(self):
        if not self.link.connected:
            QMessageBox.warning(self, "알림", "먼저 ESP32에 연결하세요.")
            return

        self._refresh_sequence(rebuild_diagram_only=False)

        for p in self.ports:
            line = self.link.cfg_port(p.name, p.gpio, p.direction)
            self._log("[TX] " + line)

        self._log("[TX] " + self.link.seq_begin(len(self.events)))
        for e in self.events:
            if e.action == "I2C_WRITE":
                a, r, d = e.value
                line = self.link.seq_i2c_write(e.t_ms, "I2C", a, r, d)
            else:
                line = self.link.seq_gpio(e.t_ms, e.port, int(e.value))
            self._log("[TX] " + line)
        self._log("[TX] " + self.link.seq_end())

    def _on_start_clicked(self):
        if not self.link.connected:
            QMessageBox.warning(self, "알림", "먼저 ESP32에 연결하세요.")
            return
        line = self.link.run(self.loop_enabled)
        self._log("[TX] " + line)
        self.start_btn.setEnabled(False)
        self.stop_btn.setEnabled(True)
        self.progress.setValue(0)

    def _on_stop_clicked(self):
        line = self.link.stop()
        self._log("[TX] " + line)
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


def main():
    import sys
    app = QApplication(sys.argv)
    win = MainWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
