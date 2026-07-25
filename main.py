"""
I2C 타이밍 시퀀스 전송 GUI (CH341T)

타이밍도에서 뽑아낸 (t[ms], 슬레이브 주소, 레지스터, 값) 시퀀스를
CH341T USB-I2C 브리지를 통해 지정된 시각(ms)에 정확히 전송한다.

실행:
    pip install -r requirements.txt
    python main.py

CH341 드라이버/i2cpy가 없어도 실행되며, 이 경우 시뮬레이션 모드로
동작해 GUI와 시퀀스 편집을 미리 확인할 수 있다.
"""
from __future__ import annotations

import csv
import sys
import time
from dataclasses import dataclass
from typing import List, Optional

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton, QComboBox,
    QHBoxLayout, QVBoxLayout, QGroupBox, QTableWidget, QTableWidgetItem,
    QHeaderView, QCheckBox, QProgressBar, QPlainTextEdit, QSplitter,
    QFileDialog, QMessageBox, QAbstractItemView,
)

from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure

from ch341_i2c import CH341I2C, SPEED_OPTIONS


COLUMNS = ["No", "t (ms)", "Addr (hex)", "Reg (hex)", "Data (hex)", "R/W"]


@dataclass
class SeqRow:
    t_ms: int
    addr: int
    reg: int
    data: int
    rw: str  # "W" or "R"
    enabled: bool = True


def parse_hex(text: str, default: int = 0) -> int:
    text = text.strip()
    if not text:
        return default
    try:
        return int(text, 16)
    except ValueError:
        return default


class TimingDiagramCanvas(FigureCanvas):
    """시퀀스를 ms 타임라인 위 스텝 다이어그램으로 그리고, 재생 커서를 표시한다."""

    def __init__(self):
        self.fig = Figure(figsize=(4, 3), tight_layout=True)
        super().__init__(self.fig)
        self.ax = self.fig.add_subplot(111)
        self.cursor_line = None
        self.plot_sequence([])

    def plot_sequence(self, rows: List[SeqRow], cursor_ms: Optional[float] = None):
        self.ax.clear()
        self.ax.set_xlabel("t (ms)")
        self.ax.set_ylabel("event #")
        self.ax.grid(True, linewidth=0.3)

        enabled_rows = [r for r in rows if r.enabled]
        if enabled_rows:
            xs, ys = [], []
            for i, r in enumerate(enabled_rows):
                xs += [r.t_ms, r.t_ms]
                ys += [0, i + 1]
            self.ax.step(xs, ys, where="post")
            self.ax.set_xlim(0, max(r.t_ms for r in enabled_rows) * 1.1 + 1)
            self.ax.set_ylim(0, len(enabled_rows) + 1)

        if cursor_ms is not None:
            self.ax.axvline(cursor_ms, linestyle="--", linewidth=1)

        self.draw_idle()


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("I2C 타이밍 시퀀스 전송 GUI (CH341T)")
        self.resize(1000, 700)

        self.i2c = CH341I2C()
        self.rows: List[SeqRow] = []

        self.play_timer = QTimer(self)
        self.play_timer.setInterval(5)
        self.play_timer.timeout.connect(self._on_tick)
        self.play_start_perf_ms = 0.0
        self.play_index = 0
        self.play_sorted_rows: List[SeqRow] = []
        self.loop_enabled = False

        self._build_ui()
        self._load_demo_rows()

    # ---------- UI 구성 ----------
    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)

        root.addWidget(self._build_device_panel())

        splitter = QSplitter(Qt.Horizontal)
        splitter.addWidget(self._build_sequence_panel())
        splitter.addWidget(self._build_diagram_panel())
        splitter.setSizes([520, 480])
        root.addWidget(splitter, 1)

        root.addWidget(self._build_control_panel())
        root.addWidget(self._build_log_panel())

    def _build_device_panel(self) -> QGroupBox:
        box = QGroupBox("장치")
        layout = QHBoxLayout(box)

        self.device_combo = QComboBox()
        self.device_combo.addItems(["CH341 #0", "CH341 #1"])
        layout.addWidget(QLabel("장치:"))
        layout.addWidget(self.device_combo)

        self.speed_combo = QComboBox()
        self.speed_combo.addItems([label for label, _ in SPEED_OPTIONS])
        self.speed_combo.setCurrentIndex(1)  # 100 kHz
        layout.addWidget(QLabel("속도:"))
        layout.addWidget(self.speed_combo)

        self.connect_btn = QPushButton("연결")
        self.connect_btn.clicked.connect(self._on_connect_clicked)
        layout.addWidget(self.connect_btn)

        self.status_label = QLabel("● 연결 안 됨")
        self.status_label.setStyleSheet("color: #a32d2d; font-weight: 600;")
        layout.addWidget(self.status_label)

        layout.addStretch(1)
        return box

    def _build_sequence_panel(self) -> QGroupBox:
        box = QGroupBox("타이밍 시퀀스")
        layout = QVBoxLayout(box)

        self.table = QTableWidget(0, len(COLUMNS) + 1)  # +1 for Enable checkbox
        self.table.setHorizontalHeaderLabels(COLUMNS + ["Enable"])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.itemChanged.connect(lambda _=None: self._refresh_diagram())
        layout.addWidget(self.table)

        btn_row = QHBoxLayout()
        add_btn = QPushButton("추가")
        add_btn.clicked.connect(self._add_row)
        del_btn = QPushButton("삭제")
        del_btn.clicked.connect(self._delete_selected_row)
        import_btn = QPushButton("CSV 가져오기")
        import_btn.clicked.connect(self._import_csv)
        export_btn = QPushButton("CSV 내보내기")
        export_btn.clicked.connect(self._export_csv)
        for b in (add_btn, del_btn, import_btn, export_btn):
            btn_row.addWidget(b)
        layout.addLayout(btn_row)

        return box

    def _build_diagram_panel(self) -> QGroupBox:
        box = QGroupBox("타이밍 다이어그램 미리보기")
        layout = QVBoxLayout(box)
        self.diagram = TimingDiagramCanvas()
        layout.addWidget(self.diagram)
        return box

    def _build_control_panel(self) -> QGroupBox:
        box = QGroupBox("실행 제어")
        layout = QHBoxLayout(box)

        self.start_btn = QPushButton("▶ 시작")
        self.start_btn.clicked.connect(self._on_start_clicked)
        self.stop_btn = QPushButton("⏹ 정지")
        self.stop_btn.clicked.connect(self._on_stop_clicked)
        self.stop_btn.setEnabled(False)
        self.loop_check = QCheckBox("반복")
        self.loop_check.stateChanged.connect(
            lambda v: setattr(self, "loop_enabled", bool(v))
        )

        for w in (self.start_btn, self.stop_btn, self.loop_check):
            layout.addWidget(w)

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
        self.log_view.setMaximumBlockCount(2000)
        self.log_view.setFixedHeight(140)
        layout.addWidget(self.log_view)
        return box

    # ---------- 데이터 <-> 테이블 동기화 ----------
    def _load_demo_rows(self):
        self.rows = [
            SeqRow(0, 0x50, 0x00, 0x01, "W"),
            SeqRow(20, 0x50, 0x01, 0x05, "W"),
            SeqRow(45, 0x50, 0x02, 0xFF, "W"),
        ]
        self._rebuild_table()

    def _rebuild_table(self):
        self.table.blockSignals(True)
        self.table.setRowCount(0)
        for r in self.rows:
            self._append_table_row(r)
        self.table.blockSignals(False)
        self._refresh_diagram()

    def _append_table_row(self, r: SeqRow):
        row_idx = self.table.rowCount()
        self.table.insertRow(row_idx)
        values = [
            str(row_idx + 1),
            str(r.t_ms),
            f"0x{r.addr:02X}",
            f"0x{r.reg:02X}",
            f"0x{r.data:02X}",
            r.rw,
        ]
        for col, val in enumerate(values):
            item = QTableWidgetItem(val)
            if col == 0:
                item.setFlags(item.flags() & ~Qt.ItemIsEditable)
            self.table.setItem(row_idx, col, item)

        chk = QTableWidgetItem()
        chk.setFlags(chk.flags() | Qt.ItemIsUserCheckable)
        chk.setCheckState(Qt.Checked if r.enabled else Qt.Unchecked)
        self.table.setItem(row_idx, len(COLUMNS), chk)

    def _read_rows_from_table(self) -> List[SeqRow]:
        rows = []
        for row_idx in range(self.table.rowCount()):
            def cell(col):
                item = self.table.item(row_idx, col)
                return item.text() if item else ""

            t_ms = int(cell(1) or 0)
            addr = parse_hex(cell(2))
            reg = parse_hex(cell(3))
            data = parse_hex(cell(4))
            rw = (cell(5) or "W").strip().upper()[:1] or "W"
            chk_item = self.table.item(row_idx, len(COLUMNS))
            enabled = chk_item.checkState() == Qt.Checked if chk_item else True
            rows.append(SeqRow(t_ms, addr, reg, data, rw, enabled))
        return rows

    def _add_row(self):
        self.rows = self._read_rows_from_table()
        self.rows.append(SeqRow(0, 0x50, 0x00, 0x00, "W"))
        self._rebuild_table()

    def _delete_selected_row(self):
        sel = self.table.currentRow()
        if sel < 0:
            return
        self.rows = self._read_rows_from_table()
        del self.rows[sel]
        self._rebuild_table()

    def _refresh_diagram(self):
        self.rows = self._read_rows_from_table()
        self.diagram.plot_sequence(self.rows)

    # ---------- CSV ----------
    def _import_csv(self):
        path, _ = QFileDialog.getOpenFileName(self, "CSV 가져오기", "", "CSV (*.csv)")
        if not path:
            return
        rows = []
        try:
            with open(path, newline="", encoding="utf-8") as f:
                reader = csv.DictReader(f)
                for rec in reader:
                    rows.append(SeqRow(
                        int(rec.get("t_ms", 0)),
                        parse_hex(rec.get("addr", "0x00")),
                        parse_hex(rec.get("reg", "0x00")),
                        parse_hex(rec.get("data", "0x00")),
                        (rec.get("rw", "W") or "W").strip().upper()[:1],
                        str(rec.get("enabled", "1")) not in ("0", "False", "false"),
                    ))
        except Exception as exc:
            QMessageBox.warning(self, "가져오기 실패", str(exc))
            return
        self.rows = rows
        self._rebuild_table()

    def _export_csv(self):
        path, _ = QFileDialog.getSaveFileName(self, "CSV 내보내기", "sequence.csv", "CSV (*.csv)")
        if not path:
            return
        rows = self._read_rows_from_table()
        try:
            with open(path, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(["t_ms", "addr", "reg", "data", "rw", "enabled"])
                for r in rows:
                    writer.writerow([r.t_ms, hex(r.addr), hex(r.reg), hex(r.data), r.rw, int(r.enabled)])
        except Exception as exc:
            QMessageBox.warning(self, "내보내기 실패", str(exc))

    # ---------- 연결 ----------
    def _on_connect_clicked(self):
        if self.i2c.connected:
            self.i2c.disconnect()
            self.connect_btn.setText("연결")
            self.status_label.setText("● 연결 안 됨")
            self.status_label.setStyleSheet("color: #a32d2d; font-weight: 600;")
            self._log("장치 연결 해제")
            return

        freq = SPEED_OPTIONS[self.speed_combo.currentIndex()][1]
        result = self.i2c.connect(freq)
        suffix = " (시뮬레이션)" if self.i2c.simulated else ""
        self.status_label.setText(f"● 연결됨{suffix}")
        self.status_label.setStyleSheet("color: #0f6e56; font-weight: 600;")
        self.connect_btn.setText("연결 해제")
        self._log(result.message)

    # ---------- 재생 엔진 ----------
    def _on_start_clicked(self):
        self.rows = self._read_rows_from_table()
        self.play_sorted_rows = sorted([r for r in self.rows if r.enabled], key=lambda r: r.t_ms)
        if not self.play_sorted_rows:
            QMessageBox.information(self, "알림", "활성화된 시퀀스 행이 없습니다.")
            return
        if not self.i2c.connected:
            self._log("장치가 연결되어 있지 않아 시뮬레이션으로 진행합니다.")

        self.play_index = 0
        self.play_start_perf_ms = time.perf_counter() * 1000.0
        self.total_ms = self.play_sorted_rows[-1].t_ms
        self.start_btn.setEnabled(False)
        self.stop_btn.setEnabled(True)
        self._log(f"시퀀스 시작 (총 {self.total_ms} ms, {len(self.play_sorted_rows)}건)")
        self.play_timer.start()

    def _on_stop_clicked(self):
        self.play_timer.stop()
        self.start_btn.setEnabled(True)
        self.stop_btn.setEnabled(False)
        self._log("시퀀스 정지")
        self.diagram.plot_sequence(self.rows)

    def _on_tick(self):
        elapsed = time.perf_counter() * 1000.0 - self.play_start_perf_ms

        while (self.play_index < len(self.play_sorted_rows)
               and self.play_sorted_rows[self.play_index].t_ms <= elapsed):
            r = self.play_sorted_rows[self.play_index]
            self._send_row(r, elapsed)
            self.play_index += 1

        total = max(self.total_ms, 1)
        self.progress.setValue(int(min(elapsed, total) / total * 1000))
        self.time_label.setText(f"{int(min(elapsed, total))} / {total} ms")
        self.diagram.plot_sequence(self.rows, cursor_ms=elapsed)

        if elapsed >= self.total_ms:
            if self.loop_enabled:
                self.play_index = 0
                self.play_start_perf_ms = time.perf_counter() * 1000.0
                self._log("반복 재생")
            else:
                self.play_timer.stop()
                self.start_btn.setEnabled(True)
                self.stop_btn.setEnabled(False)
                self._log("시퀀스 완료")

    def _send_row(self, r: SeqRow, elapsed_ms: float):
        if r.rw == "W":
            result = self.i2c.write_reg(r.addr, r.reg, r.data)
            self._log(
                f"t={elapsed_ms:8.1f}ms  TX  addr=0x{r.addr:02X} reg=0x{r.reg:02X} "
                f"data=0x{r.data:02X}  {result.message}"
            )
        else:
            result, value = self.i2c.read_reg(r.addr, r.reg)
            val_str = f"0x{value:02X}" if value is not None else "-"
            self._log(
                f"t={elapsed_ms:8.1f}ms  RX  addr=0x{r.addr:02X} reg=0x{r.reg:02X} "
                f"data={val_str}  {result.message}"
            )

    def _log(self, text: str):
        ts = time.strftime("%H:%M:%S")
        self.log_view.appendPlainText(f"[{ts}] {text}")


def main():
    app = QApplication(sys.argv)
    win = MainWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
