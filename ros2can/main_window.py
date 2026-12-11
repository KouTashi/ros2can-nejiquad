"""NejiQuad 専用のメインウィンドウ。

本家 ros2can の汎用画面(CANノード分配・プロファイル・ファーム生成・エンコーダ初期化等)は
2026-12-11 に削除し、NejiQuad(サーボ 12 本 + IMU)を操作する画面だけにした。

- 「関節」タブ: 関節ごとに角度 [deg] で動かす(キャリブレーションで µs に直して送る)
- 「キャリブレーション」タブ: パルス幅 [µs] で直接動かし、中立・向き・範囲を決めて保存する
- 「Raw」タブ: 送受信している 24 スロットそのもの

操作元は「ROS(ros2_control 等)」と「この画面」の二択にしている。同じ serial_tx に
複数の送信元があると後から書いた方が勝ち、片方の指令が実質無効になるため
(AGENTS.md「同じ指令トピックに複数の送信元があると、後から書いた方が勝つ」)。
"""

from __future__ import annotations

import math
import os
import time
from typing import Dict, List, Optional

from PyQt5.QtCore import Qt, QTimer, QSettings
from PyQt5.QtWidgets import (
    QMainWindow, QToolBar, QAction, QLabel, QMessageBox, QWidget, QSizePolicy,
    QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox, QTabWidget, QSlider,
    QDoubleSpinBox, QSpinBox, QComboBox, QPushButton, QCheckBox, QRadioButton,
    QButtonGroup, QFileDialog, QTableWidget, QTableWidgetItem, QHeaderView, QScrollArea,
)

from . import nejiquad_model as nq
from .about_dialog import AboutDialog
from .app_info import package_version
from .log_dialog import LogDialog
from .ros_backend import RosBackend, DeviceChannel, MODE_HARDWARE, MODE_SIMULATOR
from .settings_dialog import SettingsDialog

UI_REFRESH_MS = 50     # 画面の更新と、この画面が操作元のときの指令の組み立て
TOPIC_RESCAN_MS = 1000

SOURCE_NONE = "none"   # E-STOP 後: どこからも送らない
SOURCE_ROS = "ros"     # serial_tx_[ID] を通す(ros2_control 等)
SOURCE_GUI = "gui"     # この画面から送る

_SLIDER_SCALE = 10     # 角度スライダーは 0.1 度刻み


def _lamp(color: str) -> str:
    return f"<span style='color:{color}; font-size:14pt;'>●</span>"


class JointAngleRow(QWidget):
    """関節 1 つぶんの角度スライダー + 数値入力 + 出力パルス表示。"""

    def __init__(self, joint: nq.JointInfo, on_change, parent=None):
        super().__init__(parent)
        self.joint = joint
        self._on_change = on_change
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        name = QLabel(joint.label)
        name.setMinimumWidth(64)
        layout.addWidget(name)

        self.slider = QSlider(Qt.Horizontal)
        self.slider.setMinimumWidth(180)
        layout.addWidget(self.slider, 1)

        self.spin = QDoubleSpinBox()
        self.spin.setDecimals(1)
        self.spin.setSingleStep(1.0)
        self.spin.setSuffix(" °")
        self.spin.setKeyboardTracking(False)  # 打ち込み途中の値で動かさない
        layout.addWidget(self.spin)

        zero = QPushButton("0°")
        zero.setFixedWidth(40)
        zero.clicked.connect(lambda: self.set_value(0.0, notify=True))
        layout.addWidget(zero)

        self.pulse_label = QLabel("---- µs")
        self.pulse_label.setMinimumWidth(70)
        self.pulse_label.setStyleSheet("color:#5f6368;")
        layout.addWidget(self.pulse_label)

        self.slider.valueChanged.connect(self._on_slider)
        self.spin.valueChanged.connect(self._on_spin)
        self.set_limits(True, notify=False)

    def set_limits(self, enforce: bool, notify: bool = True) -> None:
        lo, hi = ((self.joint.lower_deg, self.joint.upper_deg) if enforce
                  else (-nq.UNLIMITED_DEG, nq.UNLIMITED_DEG))
        value = self.spin.value()
        for w in (self.slider, self.spin):
            w.blockSignals(True)
        self.slider.setRange(int(lo * _SLIDER_SCALE), int(hi * _SLIDER_SCALE))
        self.spin.setRange(lo, hi)
        for w in (self.slider, self.spin):
            w.blockSignals(False)
        # 範囲が狭まったら値も範囲内へ(ウィジェットが丸めた値を指令にも使う)
        self.set_value(min(max(value, lo), hi), notify=notify)

    def value(self) -> float:
        return self.spin.value()

    def set_value(self, deg: float, notify: bool = False) -> None:
        for w in (self.slider, self.spin):
            w.blockSignals(True)
        self.spin.setValue(deg)
        self.slider.setValue(int(round(self.spin.value() * _SLIDER_SCALE)))
        for w in (self.slider, self.spin):
            w.blockSignals(False)
        if notify:
            self._on_change()

    def set_pulse(self, pulse: int) -> None:
        self.pulse_label.setText(f"{pulse} µs")

    def _on_slider(self, v: int) -> None:
        self.spin.blockSignals(True)
        self.spin.setValue(v / _SLIDER_SCALE)
        self.spin.blockSignals(False)
        self._on_change()

    def _on_spin(self, v: float) -> None:
        self.slider.blockSignals(True)
        self.slider.setValue(int(round(v * _SLIDER_SCALE)))
        self.slider.blockSignals(False)
        self._on_change()


class CalibrationRow:
    """キャリブレーション表の 1 行(関節 1 つ)。ウィジェットは親のグリッドに並べる。"""

    def __init__(self, joint: nq.JointInfo, grid: QGridLayout, row: int, on_pulse, on_cal):
        self.joint = joint
        grid.addWidget(QLabel(f"{joint.leg} {joint.label}"), row, 0)

        self.channel = QSpinBox()
        self.channel.setRange(0, nq.SERVO_COUNT - 1)
        grid.addWidget(self.channel, row, 1)

        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(nq.PULSE_ABS_MIN_US, nq.PULSE_ABS_MAX_US)
        self.slider.setMinimumWidth(160)
        grid.addWidget(self.slider, row, 2)

        self.pulse = QSpinBox()
        self.pulse.setRange(nq.PULSE_ABS_MIN_US, nq.PULSE_ABS_MAX_US)
        self.pulse.setSingleStep(5)
        self.pulse.setSuffix(" µs")
        self.pulse.setKeyboardTracking(False)
        grid.addWidget(self.pulse, row, 3)

        self.set_neutral_btn = QPushButton("ここを中立に")
        self.set_neutral_btn.setToolTip("今のパルス幅を neutral_us(関節角度 0°)にします")
        grid.addWidget(self.set_neutral_btn, row, 4)

        self.neutral = QSpinBox()
        self.neutral.setRange(nq.PULSE_ABS_MIN_US, nq.PULSE_ABS_MAX_US)
        grid.addWidget(self.neutral, row, 5)

        self.direction = QComboBox()
        self.direction.addItem("+1", 1)
        self.direction.addItem("−1", -1)
        grid.addWidget(self.direction, row, 6)

        self.us_per_rad = QDoubleSpinBox()
        # 0 以下にすると向きが逆になる/割れない。負のゲインで機構を壊した事例がある
        self.us_per_rad.setRange(100.0, 1000.0)
        self.us_per_rad.setDecimals(1)
        grid.addWidget(self.us_per_rad, row, 7)

        self.min_us = QSpinBox()
        self.min_us.setRange(nq.PULSE_ABS_MIN_US, nq.PULSE_ABS_MAX_US)
        grid.addWidget(self.min_us, row, 8)
        self.max_us = QSpinBox()
        self.max_us.setRange(nq.PULSE_ABS_MIN_US, nq.PULSE_ABS_MAX_US)
        grid.addWidget(self.max_us, row, 9)

        self.angle_label = QLabel("")
        self.angle_label.setMinimumWidth(60)
        self.angle_label.setStyleSheet("color:#5f6368;")
        grid.addWidget(self.angle_label, row, 10)

        self.slider.valueChanged.connect(lambda v: self._sync(self.pulse, v, on_pulse))
        self.pulse.valueChanged.connect(lambda v: self._sync(self.slider, v, on_pulse))
        self.set_neutral_btn.clicked.connect(lambda: (self.neutral.setValue(self.pulse.value())))
        for w in (self.channel, self.neutral, self.min_us, self.max_us):
            w.valueChanged.connect(lambda _v: on_cal())
        self.us_per_rad.valueChanged.connect(lambda _v: on_cal())
        self.direction.currentIndexChanged.connect(lambda _i: on_cal())

    @staticmethod
    def _sync(other, v: int, callback) -> None:
        other.blockSignals(True)
        other.setValue(v)
        other.blockSignals(False)
        callback()

    def load(self, c: nq.JointCalibration) -> None:
        widgets = (self.channel, self.neutral, self.min_us, self.max_us, self.us_per_rad, self.direction)
        for w in widgets:
            w.blockSignals(True)
        self.channel.setValue(c.channel)
        self.neutral.setValue(int(round(c.neutral_us)))
        self.min_us.setValue(int(round(c.min_us)))
        self.max_us.setValue(int(round(c.max_us)))
        self.us_per_rad.setValue(c.us_per_rad)
        self.direction.setCurrentIndex(0 if c.direction >= 0 else 1)
        for w in widgets:
            w.blockSignals(False)

    def read(self) -> nq.JointCalibration:
        return nq.JointCalibration(
            channel=self.channel.value(),
            neutral_us=float(self.neutral.value()),
            us_per_rad=self.us_per_rad.value(),
            direction=int(self.direction.currentData()),
            min_us=float(self.min_us.value()),
            max_us=float(self.max_us.value()),
        )

    def set_pulse(self, pulse: int) -> None:
        for w in (self.slider, self.pulse):
            w.blockSignals(True)
        self.pulse.setValue(pulse)
        self.slider.setValue(pulse)
        for w in (self.slider, self.pulse):
            w.blockSignals(False)


class MainWindow(QMainWindow):
    def __init__(self, backend: RosBackend, parent=None):
        super().__init__(parent)
        self.backend = backend
        self.device_id = backend.target_device_id

        self.source = SOURCE_ROS
        self.requested_mode = nq.MODE_DISABLE
        self.enforce_limits = True
        self.calibration: Dict[str, nq.JointCalibration] = nq.default_calibration()
        self.calibration_path: Optional[str] = None
        self.calibration_dirty = False

        self.log_dialog = LogDialog(self)
        self.backend.logMessage.connect(self.log_dialog.append_message)
        self.backend.logMessage.connect(self._on_log_message)

        self.setWindowTitle(f"NejiQuad コントローラ - v{package_version()}")
        self._settings = QSettings("ros2can-nejiquad", "MainWindow")
        geometry = self._settings.value("geometry")
        if geometry is not None:
            self.restoreGeometry(geometry)
        else:
            self.resize(1180, 760)

        self._build_toolbar()

        central = QWidget()
        outer = QVBoxLayout(central)
        outer.addWidget(self._build_status_box())
        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_joint_tab(), "関節(角度)")
        self.tabs.addTab(self._build_calibration_tab(), "キャリブレーション(µs)")
        self.tabs.addTab(self._build_raw_tab(), "Raw")
        self.tabs.currentChanged.connect(self._on_tab_changed)
        outer.addWidget(self.tabs, 1)
        self.setCentralWidget(central)

        self.log_status_label = QLabel()
        self.log_status_label.setStyleSheet("color: #5f6368; font-size: 9pt; padding: 0 6px;")
        self.statusBar().addPermanentWidget(self.log_status_label)
        self._on_log_message("起動しました")

        self._load_initial_calibration()
        self._set_source(SOURCE_ROS)

        self.ui_timer = QTimer(self)
        self.ui_timer.timeout.connect(self._tick)
        self.ui_timer.start(UI_REFRESH_MS)

        self.rescan_timer = QTimer(self)
        self.rescan_timer.timeout.connect(self.backend.rescan_topics)
        self.rescan_timer.start(TOPIC_RESCAN_MS)
        self.backend.rescan_topics()

    # ---------------- 画面の組み立て ----------------

    def _build_toolbar(self) -> None:
        toolbar = QToolBar("main")
        toolbar.setMovable(False)
        toolbar.setMinimumHeight(44)
        self.addToolBar(toolbar)

        rescan = QAction("再スキャン", self)
        rescan.triggered.connect(self.backend.rescan_topics)
        toolbar.addAction(rescan)

        debug = QAction("仮想デバイス(実機なし)", self)
        debug.setToolTip("マイコンが無くても画面を試せる仮想の NejiQuad を追加します。\n"
                         "ファームと同じ停止とラッチの決まりで状態を返します。")
        debug.triggered.connect(self._on_add_debug_device)
        toolbar.addAction(debug)

        log_action = QAction("通信ログ", self)
        log_action.triggered.connect(self._on_open_log)
        toolbar.addAction(log_action)

        settings_action = QAction("設定", self)
        settings_action.setToolTip("除外ポートやタイムアウトなどのスキャン設定")
        settings_action.triggered.connect(
            lambda: SettingsDialog(self.backend.hardware.config, self).exec_())
        toolbar.addAction(settings_action)

        about = QAction("Info", self)
        about.triggered.connect(lambda: AboutDialog(self).exec_())
        toolbar.addAction(about)

        spacer = QWidget()
        spacer.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        toolbar.addWidget(spacer)

        estop = QPushButton("■ E-STOP(全サーボ脱力・送信停止)")
        estop.setStyleSheet("background:#d93025; color:white; font-weight:bold; padding:6px 14px;")
        estop.clicked.connect(self._on_estop)
        toolbar.addWidget(estop)

    def _build_status_box(self) -> QWidget:
        box = QGroupBox(f"NejiQuad(DEVICE_ID {self.device_id})")
        grid = QGridLayout(box)

        self.conn_label = QLabel("未接続")
        grid.addWidget(self.conn_label, 0, 0, 1, 3)

        self.flag_label = QLabel("")
        self.flag_label.setTextFormat(Qt.RichText)
        self.flag_label.setWordWrap(True)  # 幅が狭いと右端のランプが見切れるので折り返す
        self.flag_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        grid.addWidget(self.flag_label, 1, 0, 1, 3)

        self.imu_label = QLabel("")
        grid.addWidget(self.imu_label, 2, 0, 1, 3)

        source_box = QGroupBox("操作元")
        sl = QHBoxLayout(source_box)
        self.source_ros = QRadioButton("ROS(ros2_control 等)")
        self.source_ros.setToolTip("serial_tx_%d の指令をそのままマイコンへ送ります。" % self.device_id)
        self.source_gui = QRadioButton("この画面")
        self.source_gui.setToolTip("ROS からの指令は無視し、この画面の値を 20Hz で送ります。\n"
                                   "切り替えた直後は脱力から始まります。")
        self._source_group = QButtonGroup(self)
        self._source_group.addButton(self.source_ros)
        self._source_group.addButton(self.source_gui)
        self.source_ros.clicked.connect(lambda: self._set_source(SOURCE_ROS))
        self.source_gui.clicked.connect(lambda: self._set_source(SOURCE_GUI))
        sl.addWidget(self.source_ros)
        sl.addWidget(self.source_gui)
        grid.addWidget(source_box, 3, 0)

        power_box = QGroupBox("サーボ")
        pl = QVBoxLayout(power_box)
        btn_row = QHBoxLayout()
        self.enable_btn = QPushButton("有効にする(今の値へ動く)")
        self.enable_btn.setStyleSheet("font-weight:bold; padding:6px;")
        self.enable_btn.clicked.connect(self._on_enable)
        self.disable_btn = QPushButton("脱力")
        self.disable_btn.setStyleSheet("padding:6px;")
        self.disable_btn.clicked.connect(self._on_disable)
        self.mode_label = QLabel("")
        self.mode_label.setWordWrap(True)
        btn_row.addWidget(self.enable_btn)
        btn_row.addWidget(self.disable_btn)
        pl.addLayout(btn_row)
        pl.addWidget(self.mode_label)
        grid.addWidget(power_box, 3, 1)

        joy_box = QGroupBox("ジョイスティック")
        jl = QVBoxLayout(joy_box)
        self.joy_check = QCheckBox("cmd_vel / body_pose を送る")
        self.joy_check.setChecked(True)
        self.joy_check.setToolTip(
            "joy トピック(joy_node)を受けて、歩行指令 cmd_vel と胴体姿勢 body_pose を出します。\n"
            "LB を押しながら: 左スティック=前後左右、右スティック左右=旋回\n"
            "RB を押しながら: 左スティック=ロール/ピッチ、右スティック=ヨー/高さ\n"
            "B: E-STOP(このチェックに関係なく効きます)\n"
            "歩行ノードが動かすので、操作元は「ROS」にしておきます。")
        self.joy_check.toggled.connect(self._on_joy_toggled)
        self.joy_label = QLabel("")
        self.joy_label.setStyleSheet("color:#5f6368;")
        self.joy_label.setWordWrap(True)
        jl.addWidget(self.joy_check)
        jl.addWidget(self.joy_label)
        grid.addWidget(joy_box, 3, 2)
        for c in range(3):
            grid.setColumnStretch(c, 1)
        return box

    def _build_joint_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)

        top = QHBoxLayout()
        self.ignore_limits = QCheckBox("可動域制限を無視する")
        self.ignore_limits.setToolTip(
            "関節の可動範囲(URDF と同じ)とキャリブレーションの min/max を使わず、\n"
            "サーボの端(500〜2500µs)まで動かせるようにします。部品同士がぶつかることがあります。")
        self.ignore_limits.toggled.connect(self._on_ignore_limits)
        top.addWidget(self.ignore_limits)
        top.addStretch(1)
        all_zero = QPushButton("全関節 0°")
        all_zero.clicked.connect(self._on_all_zero)
        top.addWidget(all_zero)
        layout.addLayout(top)

        self.joint_rows: Dict[str, JointAngleRow] = {}
        legs = QGridLayout()
        for i, leg in enumerate(("FL", "FR", "RL", "RR")):
            box = QGroupBox(f"{leg}({nq.LEG_NAMES[leg]})")
            bl = QVBoxLayout(box)
            for j in nq.JOINTS:
                if j.leg == leg:
                    row = JointAngleRow(j, self._on_joint_changed)
                    self.joint_rows[j.name] = row
                    bl.addWidget(row)
            legs.addWidget(box, i // 2, i % 2)
        layout.addLayout(legs)

        note = QLabel("角度 0° = 組み立てたときの中立姿勢。右脚の向きの反転などはキャリブレーションで合わせます。")
        note.setStyleSheet("color:#5f6368;")
        layout.addWidget(note)
        layout.addStretch(1)
        return page

    def _build_calibration_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)

        file_row = QHBoxLayout()
        self.cal_path_label = QLabel("")
        self.cal_path_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        file_row.addWidget(self.cal_path_label, 1)
        for text, slot in (("開く…", self._on_open_calibration),
                           ("保存", self._on_save_calibration),
                           ("名前を付けて保存…", self._on_save_calibration_as),
                           ("読み直す", self._on_reload_calibration)):
            btn = QPushButton(text)
            btn.clicked.connect(slot)
            file_row.addWidget(btn)
        layout.addLayout(file_row)

        help_text = QLabel(
            "このタブを開いている間は、各サーボへパルス幅 [µs] をそのまま送ります"
            "(「可動域制限を無視」が OFF なら min/max に丸めます)。\n"
            "手順: 脚を中立姿勢にしたい位置までスライダーで動かす →「ここを中立に」→ "
            "関節タブで + 方向に動かして向きが逆なら direction を切り替える → 保存。\n"
            "保存した値を ros2_control(nejiquad_hardware)で使うには、ros2_control を起動し直してください。")
        help_text.setWordWrap(True)
        help_text.setStyleSheet("color:#5f6368;")
        layout.addWidget(help_text)

        self.cal_error_label = QLabel("")
        self.cal_error_label.setStyleSheet("color:#d93025; font-weight:bold;")
        layout.addWidget(self.cal_error_label)

        grid_host = QWidget()
        grid = QGridLayout(grid_host)
        headers = ["関節", "ch", "パルス幅", "", "", "neutral_us", "direction",
                   "us_per_rad", "min_us", "max_us", "角度"]
        for c, h in enumerate(headers):
            label = QLabel(f"<b>{h}</b>")
            grid.addWidget(label, 0, c)
        self.cal_rows: Dict[str, CalibrationRow] = {}
        for r, j in enumerate(nq.JOINTS, start=1):
            self.cal_rows[j.name] = CalibrationRow(
                j, grid, r, self._on_cal_pulse_changed, self._on_cal_edited)
        grid.setColumnStretch(2, 1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(grid_host)
        layout.addWidget(scroll, 1)
        return page

    def _build_raw_tab(self) -> QWidget:
        page = QWidget()
        layout = QHBoxLayout(page)
        self.raw_tables: List[QTableWidget] = []
        for title in ("TX(PC → マイコン)", "RX(マイコン → PC)"):
            box = QVBoxLayout()
            box.addWidget(QLabel(title))
            table = QTableWidget(nq.SLOT_COUNT, 1)
            table.setHorizontalHeaderLabels(["値"])
            table.horizontalHeader().setSectionResizeMode(0, QHeaderView.Stretch)
            table.setEditTriggers(QTableWidget.NoEditTriggers)
            for i in range(nq.SLOT_COUNT):
                table.setItem(i, 0, QTableWidgetItem("0"))
            box.addWidget(table)
            layout.addLayout(box)
            self.raw_tables.append(table)
        return page

    # ---------------- デバイス ----------------

    def _channel(self) -> Optional[DeviceChannel]:
        return self.backend.devices.get(self.device_id)

    def _on_add_debug_device(self) -> None:
        if self._channel() is not None:
            QMessageBox.information(self, "仮想デバイス",
                                    f"DEVICE_ID {self.device_id} は既にあります。")
            return
        self.backend.add_simulated_device(self.device_id)
        self._set_source(self.source)

    # ---------------- 操作元・有効/脱力 ----------------

    def _set_source(self, source: str) -> None:
        self.source = source
        if source == SOURCE_GUI:
            # 切り替えた直後は脱力から(スライダー位置へいきなり動かさない)
            self.requested_mode = nq.MODE_DISABLE
        ch = self._channel()
        if ch is not None:
            ch.topic_passthrough = source == SOURCE_ROS
            ch.direct_tx = source == SOURCE_GUI
            if source == SOURCE_GUI:
                ch.tx_data = self._build_tx()
        for btn, s in ((self.source_ros, SOURCE_ROS), (self.source_gui, SOURCE_GUI)):
            btn.blockSignals(True)
            btn.setChecked(source == s)
            btn.blockSignals(False)
        if source == SOURCE_NONE:
            self._source_group.setExclusive(False)
            self.source_ros.setChecked(False)
            self.source_gui.setChecked(False)
            self._source_group.setExclusive(True)

    def _on_enable(self) -> None:
        if self.source != SOURCE_GUI:
            QMessageBox.information(self, "有効にする",
                                    "操作元を「この画面」にしてから有効にしてください。")
            return
        ch = self._channel()
        if ch is None:
            return
        try:
            nq.validate_calibration(self.calibration)
        except nq.CalibrationError as e:
            QMessageBox.warning(self, "有効にする", f"キャリブレーションが不正です: {e}")
            return
        fb = nq.parse_feedback(ch.rx_data)
        if fb.flags & nq.FLAG_LATCHED:
            # マイコンは途絶や起動のあと、mode 0 を一度受けるまで動かない。人が押したときだけ、
            # ここで 0 を 1 回送って解除する(通信が戻っただけで勝手に動き出さない決まりは守られる)。
            ch.tx_data = nq.build_tx([0] * nq.SERVO_COUNT, nq.MODE_DISABLE)
            self.backend.publish_tx(self.device_id)
        self.requested_mode = nq.MODE_ENABLE
        ch.tx_data = self._build_tx()
        self.backend.publish_tx(self.device_id)

    def _on_disable(self) -> None:
        self.requested_mode = nq.MODE_DISABLE
        ch = self._channel()
        if ch is not None and self.source == SOURCE_GUI:
            ch.tx_data = self._build_tx()
            self.backend.publish_tx(self.device_id)

    def _on_estop(self) -> None:
        self.backend.emergency_stop_all()
        self._after_estop()
        QMessageBox.information(
            self, "E-STOP",
            "全サーボを脱力させ、送信を止めました。\n再開するには操作元を選び直してください。")

    def _after_estop(self) -> None:
        self.requested_mode = nq.MODE_DISABLE
        self._set_source(SOURCE_NONE)

    def _on_joy_toggled(self, checked: bool) -> None:
        self.backend.joy_enabled = checked

    def _service_joy(self) -> None:
        out = self.backend.service_joy()
        if out.estop:
            self._after_estop()
            self._on_log_message("ジョイスティックの E-STOP で全サーボを脱力しました")
        if not self.backend.joy_teleop.connected(time.monotonic()):
            self.joy_label.setText("joy なし(joy_node を起動)")
            return
        c = out.command
        if out.active == "walk":
            text = f"歩行 x {c.linear_x:+.2f} y {c.linear_y:+.2f} m/s  旋回 {c.angular_z:+.2f} rad/s"
        elif out.active == "pose":
            text = (f"姿勢 R {c.roll_deg:+.0f}° P {c.pitch_deg:+.0f}° Y {c.yaw_deg:+.0f}°  "
                    f"高さ {c.height * 1000:+.0f} mm")
        else:
            text = "接続中(LB: 歩行 / RB: 姿勢 / B: E-STOP)"
        self.joy_label.setText(text)

    # ---------------- 指令の組み立て ----------------

    def _in_calibration_tab(self) -> bool:
        return self.tabs.currentIndex() == 1

    def _calibration_pulses(self) -> List[int]:
        pulses = [0] * nq.SERVO_COUNT
        for j in nq.JOINTS:
            row = self.cal_rows[j.name]
            c = self.calibration[j.name]
            p = row.pulse.value()
            if self.enforce_limits:
                p = int(min(max(p, c.min_us), c.max_us))
            pulses[c.channel] = p
        return pulses

    def _angles(self) -> Dict[str, float]:
        return {name: row.value() for name, row in self.joint_rows.items()}

    def _build_tx(self) -> List[int]:
        if self.requested_mode != nq.MODE_ENABLE:
            return nq.build_tx([0] * nq.SERVO_COUNT, nq.MODE_DISABLE)
        if self._in_calibration_tab():
            pulses = self._calibration_pulses()
        else:
            pulses = nq.pulses_from_angles(self._angles(), self.calibration, self.enforce_limits)
        return nq.build_tx(pulses, nq.MODE_ENABLE)

    def _on_joint_changed(self) -> None:
        self._update_joint_pulse_labels()

    def _update_joint_pulse_labels(self) -> None:
        pulses = nq.pulses_from_angles(self._angles(), self.calibration, self.enforce_limits)
        for j in nq.JOINTS:
            self.joint_rows[j.name].set_pulse(pulses[self.calibration[j.name].channel])

    def _on_cal_pulse_changed(self) -> None:
        self._update_cal_angle_labels()

    def _update_cal_angle_labels(self) -> None:
        for j in nq.JOINTS:
            row = self.cal_rows[j.name]
            try:
                deg = math.degrees(self.calibration[j.name].to_angle(row.pulse.value()))
                if abs(deg) < 0.05:
                    deg = 0.0  # "-0.0°" と出さない
                row.angle_label.setText(f"{deg:+.1f}°")
            except ZeroDivisionError:
                row.angle_label.setText("--")

    def _on_tab_changed(self, index: int) -> None:
        # 角度 ⇔ µs を切り替えても、サーボが跳ばないよう今の位置を引き継ぐ
        if index == 1:
            pulses = nq.pulses_from_angles(self._angles(), self.calibration, self.enforce_limits)
            for j in nq.JOINTS:
                self.cal_rows[j.name].set_pulse(pulses[self.calibration[j.name].channel])
            self._update_cal_angle_labels()
        elif index == 0:
            for j in nq.JOINTS:
                c = self.calibration[j.name]
                deg = math.degrees(c.to_angle(self.cal_rows[j.name].pulse.value()))
                self.joint_rows[j.name].set_value(deg)  # 範囲外ならウィジェットの範囲に丸まる
            self._update_joint_pulse_labels()

    def _on_ignore_limits(self, checked: bool) -> None:
        if checked:
            answer = QMessageBox.warning(
                self, "可動域制限を無視",
                "関節の可動範囲とキャリブレーションの min/max を使わずに動かします。\n"
                "部品同士がぶつかって壊れることがあります。よろしいですか?\n"
                "(この設定は保存されず、起動し直すと制限ありに戻ります)",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if answer != QMessageBox.Yes:
                self.ignore_limits.blockSignals(True)
                self.ignore_limits.setChecked(False)
                self.ignore_limits.blockSignals(False)
                return
        self.enforce_limits = not checked
        for row in self.joint_rows.values():
            row.set_limits(self.enforce_limits)
        self._update_joint_pulse_labels()

    def _on_all_zero(self) -> None:
        for row in self.joint_rows.values():
            row.set_value(0.0)
        self._update_joint_pulse_labels()

    # ---------------- キャリブレーション ----------------

    def _load_initial_calibration(self) -> None:
        path = self.backend.calibration_file or self._settings.value("calibration_path", "")
        if path and os.path.exists(path):
            self._load_calibration_from(path, quiet=True)
        else:
            self._apply_calibration(nq.default_calibration(), None)
            self._on_log_message("キャリブレーションは既定値です(ファイル未読込)")

    def _apply_calibration(self, cal: Dict[str, nq.JointCalibration], path: Optional[str]) -> None:
        self.calibration = cal
        self.calibration_path = path
        self.calibration_dirty = False
        for j in nq.JOINTS:
            self.cal_rows[j.name].load(cal[j.name])
            self.cal_rows[j.name].set_pulse(int(round(cal[j.name].neutral_us)))
        self.cal_error_label.setText("")
        self._update_cal_path_label()
        self._update_joint_pulse_labels()
        self._update_cal_angle_labels()

    def _update_cal_path_label(self) -> None:
        path = self.calibration_path or "(未保存の既定値)"
        mark = " *変更あり" if self.calibration_dirty else ""
        self.cal_path_label.setText(f"ファイル: {path}{mark}")

    def _load_calibration_from(self, path: str, quiet: bool = False) -> None:
        try:
            cal = nq.load_calibration(path)
        except (OSError, nq.CalibrationError) as e:
            if not quiet:
                QMessageBox.warning(self, "キャリブレーション", f"読めませんでした: {e}")
            self._on_log_message(f"キャリブレーションを読めませんでした: {e}")
            if self.calibration_path is None:
                self._apply_calibration(nq.default_calibration(), None)
            return
        self._apply_calibration(cal, path)
        self._settings.setValue("calibration_path", path)
        self._on_log_message(f"キャリブレーションを読み込みました: {path}")

    def _on_cal_edited(self) -> None:
        cal = {name: row.read() for name, row in self.cal_rows.items()}
        try:
            nq.validate_calibration(cal)
        except nq.CalibrationError as e:
            # 不正な値は指令に使わない(直前の正しい値のまま動かす)
            self.cal_error_label.setText(f"⚠ {e}(この値はまだ使っていません)")
            return
        self.cal_error_label.setText("")
        self.calibration = cal
        self.calibration_dirty = True
        self._update_cal_path_label()
        self._update_cal_angle_labels()
        self._update_joint_pulse_labels()

    def _on_open_calibration(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self, "キャリブレーションを開く", self.calibration_path or "", "YAML (*.yaml *.yml)")
        if path:
            self._load_calibration_from(path)

    def _on_save_calibration(self) -> None:
        if self.calibration_path is None:
            self._on_save_calibration_as()
            return
        self._save_calibration_to(self.calibration_path)

    def _on_save_calibration_as(self) -> None:
        path, _ = QFileDialog.getSaveFileName(
            self, "キャリブレーションを保存", self.calibration_path or "calibration.yaml",
            "YAML (*.yaml *.yml)")
        if path:
            self._save_calibration_to(path)

    def _save_calibration_to(self, path: str) -> None:
        if "/install/" in path:
            answer = QMessageBox.question(
                self, "保存",
                "install/ 以下に保存しようとしています。colcon build をやり直すと上書きされます。\n"
                "src/ 側の nejiquad_bringup/config/calibration.yaml に保存するか、\n"
                "colcon build --symlink-install を使ってください。このまま保存しますか?")
            if answer != QMessageBox.Yes:
                return
        try:
            nq.save_calibration(path, self.calibration)
        except (OSError, nq.CalibrationError) as e:
            QMessageBox.warning(self, "保存", f"保存できませんでした: {e}")
            return
        self.calibration_path = path
        self.calibration_dirty = False
        self._settings.setValue("calibration_path", path)
        self._update_cal_path_label()
        self._on_log_message(f"キャリブレーションを保存しました: {path}")

    def _on_reload_calibration(self) -> None:
        if self.calibration_path:
            self._load_calibration_from(self.calibration_path)

    # ---------------- 定期更新 ----------------

    def _tick(self) -> None:
        self._service_joy()
        ch = self._channel()
        if ch is not None and self.source == SOURCE_GUI:
            # direct_tx が有効なので、main.py の周期送信(20Hz)がこれを送る
            ch.tx_data = self._build_tx()
            ch.topic_passthrough = False
            ch.direct_tx = True
        self._refresh_status(ch)

    def _refresh_status(self, ch: Optional[DeviceChannel]) -> None:
        others = sorted(d for d in self.backend.devices if d != self.device_id)
        other_text = f"(他に ID {', '.join(map(str, others))} が見えています)" if others else ""
        if ch is None:
            self.conn_label.setText(
                f"{_lamp('#9aa0a6')} DEVICE_ID {self.device_id} が見つかりません。"
                f"マイコンを USB で接続してください。{other_text}")
            self.flag_label.setText("")
            self.imu_label.setText("")
            self.mode_label.setText("")
            self.enable_btn.setEnabled(False)
            self.disable_btn.setEnabled(False)
            return

        self.enable_btn.setEnabled(self.source == SOURCE_GUI)
        self.disable_btn.setEnabled(self.source == SOURCE_GUI)
        if ch.mode == MODE_HARDWARE:
            where = f"USB {ch.port}"
        elif ch.mode == MODE_SIMULATOR:
            where = "仮想デバイス(実機なし)"
        else:
            where = "トピック経由(別の ros2can に相乗り)"
        state = _lamp("#1e8e3e") + " 受信中" if ch.connected else _lamp("#d93025") + " 帰還なし"
        self.conn_label.setText(f"{state}  {where}  {ch.rx_hz:.0f} Hz {other_text}")

        fb = nq.parse_feedback(ch.rx_data)
        parts = []
        for bit, text in nq.FLAG_LABELS:
            on = bool(fb.flags & bit)
            if bit == nq.FLAG_ENABLED:
                color = "#1e8e3e" if on else "#9aa0a6"
            else:
                color = "#d93025" if on else "#c9cbce"
            parts.append(f"{_lamp(color)} {text}")
        self.flag_label.setText("&nbsp;&nbsp;".join(parts))
        r, p, y = fb.rpy_deg
        self.imu_label.setText(
            f"姿勢 ロール {r:+.1f}°  ピッチ {p:+.1f}°  ヨー {y:+.1f}°    "
            f"サーボ電源 {fb.vservo:.2f} V")

        if self.source == SOURCE_ROS:
            self.mode_label.setText("ROS の指令をそのまま送っています")
        elif self.source == SOURCE_NONE:
            self.mode_label.setText("E-STOP 中(操作元を選ぶと再開)")
        else:
            want = "有効" if self.requested_mode == nq.MODE_ENABLE else "脱力"
            self.mode_label.setText(f"この画面から送信中: {want}")

        for table, data in zip(self.raw_tables, (ch.tx_data, ch.rx_data)):
            for i, v in enumerate(data[:nq.SLOT_COUNT]):
                table.item(i, 0).setText(str(v))

    # ---------------- ログ・終了 ----------------

    def _on_open_log(self) -> None:
        self.log_dialog.show()
        self.log_dialog.raise_()
        self.log_dialog.activateWindow()

    def _on_log_message(self, text: str) -> None:
        self.log_status_label.setText(f"[{time.strftime('%H:%M:%S')}] {text}")

    def closeEvent(self, event) -> None:
        if self.calibration_dirty:
            answer = QMessageBox.question(
                self, "終了", "キャリブレーションの変更が保存されていません。破棄して終了しますか?")
            if answer != QMessageBox.Yes:
                event.ignore()
                return
        self._settings.setValue("geometry", self.saveGeometry())
        self.backend.emergency_stop_all()
        super().closeEvent(event)
