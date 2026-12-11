"""rclpy と PyQt5 をつなぐバックエンド。

GUI は単一スレッドで動作させる。QTimer から `spin_once()` を高頻度に呼び出すことで
ROS のコールバック(サブスクライバ受信)を GUI スレッド上で直接処理し、スレッド間排他を持ち込まずに Qt シグナルを発行できるようにしている。

デバイスは2つのモードのどちらかで管理される。

- "hardware" : ros2can 自身が `HardwareManager` 経由でシリアルポートを直接専有し、
  serial_bridge プロトコルで直接送受信する(スタンドアローン動作)。
  ROS的には自分自身が bridge_node の役割を担うため、他ノードとの互換のために
  `serial_rx_[ID]` を Publish (センサ値の提供)、`serial_tx_[ID]` を Subscribe
  (外部ノードからの指令受け付け) する。
- "topic_client" : 既に起動している serial_bridge (または他の ros2can インスタンス)
  が Publish/Subscribe している既存のトピックにこちらが相乗りするだけのモード。
  `serial_tx_[ID]` を Publish (指令送信)、`serial_rx_[ID]` を Subscribe (センサ受信)
  する、通常のクライアントの役割。
- "simulator" : 実機のマイコンが無くても UI の動作確認ができる仮想デバイス。
  NejiQuad のファームの停止とラッチの決まりをまねて帰還を返す(nejiquad_model.SimulatedMcu)。
  ROSトピックの Publish/Subscribe の役割は "hardware" と同じ(自分が bridge_node の
  代わりを担う)にしてあるため、他のROSノードや rqt からも実機と区別なく確認できる。

NejiQuad 専用版(ros2can-nejiquad)では、本家にあったデバイスプロファイル・エンコーダの
連続化(unwrap)・原点セットは使わないので削除した。
"""

from __future__ import annotations

import re
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import rclpy
from rclpy.executors import ShutdownException, SingleThreadedExecutor, TimeoutException
from rclpy.node import Node
from rclpy.exceptions import ParameterUninitializedException
from rclpy.parameter import Parameter
from geometry_msgs.msg import Pose, Twist
from sensor_msgs.msg import Joy
from std_msgs.msg import Int16MultiArray

from PyQt5.QtCore import QObject, pyqtSignal

from .hardware_manager import HardwareConfig, HardwareManager
from .joy_teleop import JoyTeleop, TeleopLimits, TeleopOutput, rpy_deg_to_quat
from .nejiquad_model import SLOT_COUNT, SimulatedMcu
from .settings_store import load_settings
from .tx_watchdog import TxWatchdog, validate_timeout_sec

TOPIC_RE = re.compile(r"^/?(serial_tx|serial_rx)_(\d+)$")

# この時間 [s] 以上 RX が無ければ「オフライン」とみなす (表示用のヒューリスティック)
STALE_TIMEOUT_SEC = 1.5

# 1回の spin_once() で処理するコールバック数の上限。GUIスレッドを長く止めないため。
# 通常は数個で空になる(10ms周期に対して 50Hz の指令と帰還程度)。
SPIN_MAX_CALLBACKS_PER_TICK = 64

# serial_tx_[ID] の購読キュー深さ。実機へ送る意味があるのは最新の指令だけで、溜まった
# 古い指令を順に書くと遅れになる(AGENTS.mdの2026-09-12の実測: 遅れ最大約190ms)。
TX_COMMAND_QOS_DEPTH = 1

MODE_HARDWARE = "hardware"
MODE_TOPIC_CLIENT = "topic_client"
MODE_SIMULATOR = "simulator"


@dataclass
class DeviceChannel:
    device_id: int
    mode: str = MODE_TOPIC_CLIENT
    port: Optional[str] = None
    tx_data: List[int] = field(default_factory=lambda: [0] * SLOT_COUNT)
    rx_data: List[int] = field(default_factory=lambda: [0] * SLOT_COUNT)
    topic_passthrough: bool = True
    direct_tx: bool = False
    manual: bool = False
    last_rx_time: Optional[float] = None
    rx_frame_count: int = 0
    tx_frame_count: int = 0
    _rx_times: List[float] = field(default_factory=list)
    publisher = None
    subscription = None
    # MODE_SIMULATOR 限定の仮想マイコン
    sim_mcu: Optional[SimulatedMcu] = None
    # serial_tx_[ID] の途絶監視(MODE_HARDWARE/MODE_SIMULATORのみ、tx_watchdog.py参照)。
    tx_watchdog: TxWatchdog = field(default_factory=TxWatchdog)

    @property
    def connected(self) -> bool:
        if self.last_rx_time is None:
            return False
        return (time.monotonic() - self.last_rx_time) < STALE_TIMEOUT_SEC

    @property
    def rx_hz(self) -> float:
        now = time.monotonic()
        self._rx_times = [t for t in self._rx_times if now - t < 2.0]
        if len(self._rx_times) < 2:
            return 0.0
        span = self._rx_times[-1] - self._rx_times[0]
        if span <= 0:
            return 0.0
        return (len(self._rx_times) - 1) / span

    def note_rx(self) -> None:
        now = time.monotonic()
        self.last_rx_time = now
        self.rx_frame_count += 1
        self._rx_times.append(now)


class RosBackend(QObject):
    deviceListChanged = pyqtSignal()
    rxUpdated = pyqtSignal(int)
    logMessage = pyqtSignal(str)  # 通信ログ(接続/切断/エラー/デバイス増減)。log_dialog.py が購読する

    def __init__(self, node_name: str = "ros2can_gui",
                 hardware_config: Optional[HardwareConfig] = None):
        super().__init__()
        self.node: Node = rclpy.create_node(node_name)
        # rclpy.spin_once(node) はグローバルexecutorへ毎回 add_node/remove_node するうえ
        # コールバックを1つしか処理しない。専用のexecutorを持って spin_once() で空にする。
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self.devices: Dict[int, DeviceChannel] = {}
        # GUI が操作する NejiQuad の DEVICE_ID と、キャリブレーションファイル(空なら GUI で選ぶ)
        defaults = load_settings()
        self.node.declare_parameter("device_id", int(defaults["device_id"]))
        self.target_device_id: int = int(self.node.get_parameter("device_id").value)
        self.node.declare_parameter("calibration_file", str(defaults["calibration_file"]))
        self.calibration_file: str = str(self.node.get_parameter("calibration_file").value)

        if hardware_config is None:
            hardware_config = self._load_hardware_config_from_params()

        self.tx_watchdog_sec: float = self._load_tx_watchdog_sec_from_params()

        self.hardware = HardwareManager(hardware_config)
        self.hardware.deviceClaimed.connect(self._on_hardware_claimed)
        self.hardware.frameReceived.connect(self._on_hardware_frame)
        self.hardware.linkStateChanged.connect(self._on_hardware_link_state)
        self.hardware.logMessage.connect(self.logMessage)

        self._setup_joy_teleop()

    def _declare_string_array_parameter(self, name: str, default: List) -> List[str]:
        """文字列配列のパラメータを宣言して値を返す。未設定なら default を返す。

        既定値をそのまま declare_parameter に渡すと launch が起動しなかった:
        - yaml(--params-file)の `[]` は「未設定」として渡され、get_parameter が例外になる
        - 既定値が `[]` だと型がBYTE_ARRAYと推定され、文字列の配列を渡すと型エラーになる
        そのため型だけを宣言し、値が渡されなかった場合は既定値へ戻す。
        """
        self.node.declare_parameter(name, Parameter.Type.STRING_ARRAY)
        try:
            return list(self.node.get_parameter(name).value)
        except ParameterUninitializedException:
            values = [str(v) for v in default]
            # 未設定のままだと ros2 param get で実際の値を確認できない
            self.node.set_parameters([Parameter(name, Parameter.Type.STRING_ARRAY, values)])
            return values

    def _load_tx_watchdog_sec_from_params(self) -> float:
        """serial_tx_[ID] の途絶タイムアウト[s]。0で無効(既定)。

        NejiQuad では全スロット0 = 全サーボ脱力なので有効にしてよい(nejiquad_bringup の
        ros2can.yaml では 0.2 秒)。ただし変化時だけ指令を送るノードとは併用できない。
        """
        defaults = load_settings()
        self.node.declare_parameter("tx_watchdog_sec", float(defaults["tx_watchdog_sec"]))
        return validate_timeout_sec(self.node.get_parameter("tx_watchdog_sec").value)

    def _load_hardware_config_from_params(self) -> HardwareConfig:
        """serial_bridge.yaml と同名のパラメータでハードウェア直結の挙動を設定する。

        declare_parameter の default には settings_store.load_settings() (=
        config/ros2can.yaml に GUI の「設定」ダイアログでのローカル上書きを
        重ねたもの) を渡す。--ros-args -p や launch の parameters=[...] で
        明示的に値が渡された場合は、通常のROSパラメータの優先順位どおり
        そちらが勝つ。"""
        defaults = load_settings()
        excluded = set(self._declare_string_array_parameter(
            "excluded_ports", defaults["excluded_ports"]))
        self.node.declare_parameter("rx_timeout_sec", float(defaults["rx_timeout_sec"]))
        self.node.declare_parameter(
            "reconnect_interval_sec", float(defaults["reconnect_interval_sec"]))
        self.node.declare_parameter("scan_interval_ms", int(defaults["scan_interval_ms"]))
        self.node.declare_parameter("probe_timeout_sec", float(defaults["probe_timeout_sec"]))
        self.node.declare_parameter("probe_settle_sec", float(defaults["probe_settle_sec"]))

        return HardwareConfig(
            excluded_ports=excluded,
            scan_interval_sec=self.node.get_parameter("scan_interval_ms").value / 1000.0,
            probe_timeout_sec=self.node.get_parameter("probe_timeout_sec").value,
            probe_settle_sec=self.node.get_parameter("probe_settle_sec").value,
            rx_timeout_sec=self.node.get_parameter("rx_timeout_sec").value,
            reconnect_interval_sec=self.node.get_parameter("reconnect_interval_sec").value,
        )

    # ---------------- ジョイスティック(joy_teleop.py 参照) ----------------

    def _setup_joy_teleop(self) -> None:
        """joy(joy_node)を受け、cmd_vel と body_pose を出す。GUI が service_joy() を周期で呼ぶ。"""
        defaults = load_settings()
        limits = TeleopLimits()
        for name in ("max_linear", "max_lateral", "max_angular", "max_tilt_deg",
                     "max_yaw_deg", "max_height"):
            param = f"joy_{name}"
            self.node.declare_parameter(param, float(defaults.get(param, getattr(limits, name))))
            setattr(limits, name, float(self.node.get_parameter(param).value))
        try:
            limits.validate()
        except ValueError as e:
            # yaml/launch の初期値はウィジェットを通らないので、ここでも検証する
            self.node.get_logger().error(f"{e}。ジョイスティックの上限は既定値を使います")
            limits = TeleopLimits()
        self.joy_teleop = JoyTeleop(limits=limits)
        self.joy_enabled = True
        self.node.create_subscription(Joy, "joy", self._on_joy, 10)
        self._cmd_vel_pub = self.node.create_publisher(Twist, "cmd_vel", 10)
        self._body_pose_pub = self.node.create_publisher(Pose, "body_pose", 10)

    def _on_joy(self, msg: Joy) -> None:
        self.joy_teleop.on_joy(msg.axes, msg.buttons, time.monotonic())

    def service_joy(self) -> TeleopOutput:
        """ジョイスティックの状態を 1 周期進め、必要なら cmd_vel / body_pose を出す。

        E-STOP ボタンは joy_enabled に関係なく効く(止める操作は常に通す)。
        """
        out = self.joy_teleop.update(time.monotonic())
        if out.estop:
            self.emergency_stop_all()
        if self.joy_enabled and out.publish:
            c = out.command
            twist = Twist()
            twist.linear.x = c.linear_x
            twist.linear.y = c.linear_y
            twist.angular.z = c.angular_z
            self._cmd_vel_pub.publish(twist)
            pose = Pose()
            pose.position.z = c.height
            x, y, z, w = rpy_deg_to_quat(c.roll_deg, c.pitch_deg, c.yaw_deg)
            pose.orientation.x, pose.orientation.y = x, y
            pose.orientation.z, pose.orientation.w = z, w
            self._body_pose_pub.publish(pose)
        return out

    def start_hardware_scanning(self) -> None:
        self.hardware.start()

    def service_hardware(self) -> None:
        self.hardware.service()

    # ---------------- topic discovery (topic_client) ----------------

    def rescan_topics(self) -> None:
        found_ids = set()
        try:
            topics = self.node.get_topic_names_and_types()
        except Exception:
            return

        for name, _types in topics:
            m = TOPIC_RE.match(name)
            if m:
                found_ids.add(int(m.group(2)))

        changed = False
        for device_id in sorted(found_ids):
            if device_id not in self.devices:
                self.add_device(device_id, manual=False)
                changed = True

        if changed:
            self.deviceListChanged.emit()

    # ---------------- device management: topic_client ----------------

    def add_device(self, device_id: int, manual: bool = True) -> DeviceChannel:
        """既存の serial_tx_[ID]/serial_rx_[ID] トピックに相乗りするクライアントとして追加する。"""
        if device_id in self.devices:
            return self.devices[device_id]

        ch = DeviceChannel(
            device_id=device_id, mode=MODE_TOPIC_CLIENT, manual=manual)
        ch.publisher = self.node.create_publisher(
            Int16MultiArray, f"serial_tx_{device_id}", 10)
        ch.subscription = self.node.create_subscription(
            Int16MultiArray, f"serial_rx_{device_id}",
            lambda msg, did=device_id: self._on_topic_rx(did, msg), 10)
        self.devices[device_id] = ch
        self.deviceListChanged.emit()
        via = "手動追加" if manual else "トピック自動検出"
        self.logMessage.emit(f"[TOPIC] id={device_id} を追加しました({via}、既存トピックへ相乗り)")
        return ch

    def _on_topic_rx(self, device_id: int, msg: Int16MultiArray) -> None:
        ch = self.devices.get(device_id)
        if ch is None or ch.mode != MODE_TOPIC_CLIENT:
            return
        self._apply_rx_data(ch, list(msg.data))
        self.rxUpdated.emit(device_id)

    # ---------------- device management: hardware ----------------

    def _attach_hardware_pubsub(self, ch: DeviceChannel, device_id: int) -> None:
        """自分自身が bridge_node の役割を担うため、他ノードとの互換のため役割は
        topic_client と逆になる: serial_rx を Publish、serial_tx を Subscribe する。"""
        ch.publisher = self.node.create_publisher(
            Int16MultiArray, f"serial_rx_{device_id}", 10)
        ch.subscription = self.node.create_subscription(
            Int16MultiArray, f"serial_tx_{device_id}",
            lambda msg, did=device_id: self._on_hardware_tx_command(did, msg),
            TX_COMMAND_QOS_DEPTH)

    def _on_hardware_claimed(self, device_id: int, port: str) -> None:
        ch = self.devices.get(device_id)
        if ch is not None:
            ch.port = port
            if ch.mode != MODE_HARDWARE:
                # 既存デバイス(topic_client 等)がハードウェア直結に切り替わった場合、
                # 役割が逆転する(serial_rx をPublish/serial_txをSubscribeに変わる)ため、
                # 古いモード向けの publisher/subscription を破棄してから作り直す。
                # (これをせず mode だけ書き換えると、RXフレームが古い publisher=
                # serial_tx_[ID] にそのまま publish されてしまう)
                if ch.publisher is not None:
                    self.node.destroy_publisher(ch.publisher)
                if ch.subscription is not None:
                    self.node.destroy_subscription(ch.subscription)
                ch.mode = MODE_HARDWARE
                self._attach_hardware_pubsub(ch, device_id)
                self.deviceListChanged.emit()
            return

        ch = DeviceChannel(
            device_id=device_id, mode=MODE_HARDWARE, port=port, manual=False)
        self._attach_hardware_pubsub(ch, device_id)
        self.devices[device_id] = ch
        self.deviceListChanged.emit()

    def _on_hardware_tx_command(self, device_id: int, msg: Int16MultiArray) -> None:
        """外部ROSノードから serial_tx_[ID] へ送られてきた指令値を反映する。

        トピック通過(topic_passthrough)がOFFの場合、外部ノードからの指令は
        無視され tx_data にも反映されない。ONの場合は tx_data に反映した上で
        即座にマイコンへ書き込む(direct_tx は見ない)。

        ダイレクト送信(direct_tx)は、GUIで手動編集した tx_data を
        publish_all_direct() が周期送信するための別モードであり、GUI
        (device_panel.py)側では topic_passthrough と相互排他にしている
        (「外部ノードの指令を反映する」か「GUIから直接送信する」かの二択)。
        ただしこのフラグの組み合わせ自体に制約は無く、--nogui
        (serial_bridge互換ブリッジ) は direct_tx も常時ONにして、周期送信による
        heartbeat 送信を兼ねる(main.py参照)。
        """
        ch = self.devices.get(device_id)
        if ch is None or ch.mode != MODE_HARDWARE:
            return
        if not ch.topic_passthrough:
            return
        data = list(msg.data[:SLOT_COUNT])
        if len(data) < SLOT_COUNT:
            data += [0] * (SLOT_COUNT - len(data))
        ch.tx_data = data
        self._note_tx_command(device_id, ch)
        self.hardware.write(device_id, ch.tx_data)
        ch.tx_frame_count += 1

    def _on_hardware_frame(self, device_id: int, values: List[int]) -> None:
        ch = self.devices.get(device_id)
        if ch is None or ch.mode != MODE_HARDWARE:
            return
        self._apply_rx_data(ch, values)
        if ch.publisher is not None:
            msg = Int16MultiArray()
            msg.data = [int(v) for v in ch.rx_data]
            ch.publisher.publish(msg)
        self.rxUpdated.emit(device_id)

    def _on_hardware_link_state(self, device_id: int, _connected: bool) -> None:
        # デバイス一覧への反映(ポート情報等)のトリガーとして使う
        if device_id in self.devices:
            self.deviceListChanged.emit()

    def _apply_rx_data(self, ch: DeviceChannel, data: List[int]) -> None:
        if len(data) < SLOT_COUNT:
            data = list(data) + [0] * (SLOT_COUNT - len(data))
        ch.rx_data = data[:SLOT_COUNT]
        ch.note_rx()

    # ---------------- device management: simulator (debug mode, 実機不要) ----------------

    def add_simulated_device(self, device_id: int) -> DeviceChannel:
        """実機マイコン無しでUIの動作確認ができる仮想デバイスを追加する。

        NejiQuad のファームと同じ停止とラッチの決まりで帰還を返す(nejiquad_model.SimulatedMcu)。
        ROSの役割は "hardware" と同じ (serial_rx_[ID] を Publish / serial_tx_[ID]
        を Subscribe) にしてあるため、他ノードから見ても実機接続時と同様に扱える。
        """
        if device_id in self.devices:
            return self.devices[device_id]

        ch = DeviceChannel(
            device_id=device_id, mode=MODE_SIMULATOR, manual=True,
            sim_mcu=SimulatedMcu())
        ch.publisher = self.node.create_publisher(
            Int16MultiArray, f"serial_rx_{device_id}", 10)
        ch.subscription = self.node.create_subscription(
            Int16MultiArray, f"serial_tx_{device_id}",
            lambda msg, did=device_id: self._on_simulator_tx_command(did, msg),
            TX_COMMAND_QOS_DEPTH)
        self.devices[device_id] = ch
        self.deviceListChanged.emit()
        self.logMessage.emit(f"[SIM] id={device_id} をデバッグ(仮想)デバイスとして追加しました")
        return ch

    def _on_simulator_tx_command(self, device_id: int, msg: Int16MultiArray) -> None:
        """外部ROSノードから serial_tx_[ID] へ送られてきた指令値を反映する。

        仮想デバイスは実機を書き換えないため direct_tx は見ないが、
        トピック通過(topic_passthrough)がOFFの場合は外部ノードからの
        指令を無視する(GUIでの動作確認用途に使う場合など)。
        """
        ch = self.devices.get(device_id)
        if ch is None or ch.mode != MODE_SIMULATOR:
            return
        if not ch.topic_passthrough:
            return
        data = list(msg.data[:SLOT_COUNT])
        if len(data) < SLOT_COUNT:
            data += [0] * (SLOT_COUNT - len(data))
        ch.tx_data = data
        self._note_tx_command(device_id, ch)
        ch.sim_mcu.command(ch.tx_data, time.monotonic())

    def service_simulators(self) -> None:
        """全シミュレータデバイスの帰還を1ステップ進める(実機が帰還を送り続けるのをまねる)。"""
        now = time.monotonic()
        for device_id, ch in self.devices.items():
            if ch.mode != MODE_SIMULATOR or ch.sim_mcu is None:
                continue
            self._apply_rx_data(ch, ch.sim_mcu.feedback(now))
            if ch.publisher is not None:
                msg = Int16MultiArray()
                msg.data = [int(v) for v in ch.rx_data]
                ch.publisher.publish(msg)
            self.rxUpdated.emit(device_id)

    # ---------------- device management: common ----------------

    def remove_device(self, device_id: int) -> None:
        ch = self.devices.pop(device_id, None)
        if ch is None:
            return
        if ch.publisher is not None:
            self.node.destroy_publisher(ch.publisher)
        if ch.subscription is not None:
            self.node.destroy_subscription(ch.subscription)
        if ch.mode == MODE_HARDWARE:
            self.hardware.release(device_id)
        self.deviceListChanged.emit()
        self.logMessage.emit(f"[DEV] id={device_id} を削除しました")

    # ---------------- tx ----------------

    def publish_tx(self, device_id: int) -> None:
        """現在の tx_data を実際に送信する(モードに応じて経路を切替)。呼び出し側でゲートすること。"""
        ch = self.devices.get(device_id)
        if ch is None:
            return
        if ch.mode == MODE_HARDWARE:
            self.hardware.write(device_id, ch.tx_data)
            ch.tx_frame_count += 1
        elif ch.mode == MODE_SIMULATOR:
            # 帰還は service_simulators() が作る。
            # (ch.publisher は serial_rx_[ID] 用なので tx_data を流してはいけない)
            if ch.sim_mcu is not None:
                ch.sim_mcu.command(ch.tx_data, time.monotonic())
            ch.tx_frame_count += 1
        else:
            if ch.publisher is None:
                return
            msg = Int16MultiArray()
            msg.data = [int(v) for v in ch.tx_data]
            ch.publisher.publish(msg)
            ch.tx_frame_count += 1

    def publish_all_direct(self) -> None:
        """ダイレクト送信(direct_tx)が有効なデバイスへ現在の tx_data を周期送信する。

        GUIから直接操作するモード用の経路(トピック経由の指令は
        _on_hardware_tx_command が即時に書き込むため、ここでは扱わない)。
        """
        for device_id, ch in self.devices.items():
            if ch.direct_tx:
                self.publish_tx(device_id)

    def zero_and_send(self, device_id: int) -> None:
        ch = self.devices.get(device_id)
        if ch is None:
            return
        ch.tx_data = [0] * SLOT_COUNT
        self.publish_tx(device_id)

    def emergency_stop_all(self) -> None:
        """全デバイスへゼロ指令を送信し、以後の自動送信経路を両方とも止める。

        direct_tx だけでなく topic_passthrough もOFFにする: OFFにしないと
        外部ノードが指令を送り続けている場合に _on_hardware_tx_command が
        即座に非ゼロ値を書き込み直してしまい、E-STOPの意味がなくなる。
        """
        self.logMessage.emit("[E-STOP] 全デバイスへゼロ指令を送信し、送信経路を停止しました")
        for device_id, ch in self.devices.items():
            ch.direct_tx = False
            ch.topic_passthrough = False
            ch.tx_data = [0] * SLOT_COUNT
            self.publish_tx(device_id)

    # ---------------- serial_tx_[ID] の途絶監視 (tx_watchdog.py参照) ----------------

    def _note_tx_command(self, device_id: int, ch: DeviceChannel) -> None:
        if ch.tx_watchdog.note_command(time.monotonic()):
            self._log_tx_watchdog(f"id={device_id} の serial_tx 指令が再開しました")

    def _log_tx_watchdog(self, message: str) -> None:
        # logMessage はGUIの通信ログにしか出ない。--nogui でも原因を追えるよう
        # ROSログ(/rosout, ~/.ros/log)にも残す。
        self.logMessage.emit(f"[TX-WD] {message}")
        self.node.get_logger().warning(message)

    def _service_tx_watchdogs(self) -> None:
        now = time.monotonic()
        for device_id, ch in self.devices.items():
            if ch.mode == MODE_TOPIC_CLIENT:
                continue  # 実機へ書くのは相乗り先のブリッジなので、ここでは見張らない
            if not ch.topic_passthrough:
                # GUIのダイレクト送信へ切り替えた後は人が操作しているので0で上書きしない。
                ch.tx_watchdog.disarm()
                continue
            if ch.tx_watchdog.poll(now, self.tx_watchdog_sec):
                self._log_tx_watchdog(
                    f"id={device_id} の serial_tx が{self.tx_watchdog_sec:.3f}秒途絶えたため"
                    "ゼロ指令を送信しました")
                self.zero_and_send(device_id)

    # ---------------- lifecycle ----------------

    def spin_once(self) -> None:
        """受信済みのROSコールバックを処理し、そのあとで途絶を判定する。"""
        for _ in range(SPIN_MAX_CALLBACKS_PER_TICK):
            try:
                handler, _entity, _node = self._executor.wait_for_ready_callbacks(timeout_sec=0)
            except (TimeoutException, ShutdownException):
                break
            handler()
            handler.result()  # コールバック内の例外を握りつぶさない
        else:
            # まだ受信待ちが残っている。この状態で途絶を判定すると、イベントループが
            # 詰まっただけなのに届いている指令を見ずに0を送ってしまう。
            return
        self._service_tx_watchdogs()

    def shutdown(self) -> None:
        self.hardware.stop()
        for device_id in list(self.devices.keys()):
            self.remove_device(device_id)
        self._executor.shutdown()
        self.node.destroy_node()
