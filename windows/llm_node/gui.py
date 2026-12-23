"""명령 입력, 생성된 코드, 로봇·그리퍼 상태, 카메라 영상을 한 창에 보여 준다.

코드는 DRFL 생성기(generate_doosan.py)가 만든다: 두산 DRFL 함수를 그대로 쓴 C++ 이고, 제어PC 실행기가 규칙을 확인하며 실행한다.
--pack <묶음 이름> 을 주면 그 로봇 묶음(robots/<이름>)의 값과 생성기(generate_fairino.py)를 쓴다. 조그는 두산에서만 된다.

코드 만들기는 로봇을 움직이지 않는다. 로봇은 "로봇 실행", 조그, "관찰 자세로 이동" 을 누를 때만 움직인다 (robot_link.py).

사용: gui.bat 을 더블클릭하거나, pixi_ws 에서 pixi run .\\ros2env.bat python ..\\windows\\llm_node\\gui.py [--pack <묶음 이름>]
"""
import json
import math
import os
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

# pixi 는 이 경로를 현재 폴더 기준으로 잡으므로 어디서 띄워도 되게 다시 정한다
os.environ["QT_QPA_PLATFORM_PLUGIN_PATH"] = str(Path(sys.prefix) / "Library" / "plugins" / "platforms")

import numpy as np
import wired  # noqa: F401  ROS2 를 유선 주소에 묶음. rclpy 보다 먼저
import rclpy
from PyQt5.QtCore import QByteArray, QEvent, QRectF, QSettings, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QImage, QPainter
from PyQt5.QtWidgets import (QApplication, QComboBox, QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit,
                             QPlainTextEdit, QProgressBar, QPushButton, QSizePolicy, QSpinBox, QVBoxLayout, QWidget)
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float64MultiArray

ROBOTS = Path(__file__).resolve().parents[2] / "robots"
sys.path.insert(0, str(ROBOTS / "doosan_m1013"))  # 두산의 생성기
import generate_doosan  # noqa: E402
import frames  # noqa: E402
import robot_link  # noqa: E402
from robot_link import GRIPPER_CLOSED, RobotLink, tip_height  # noqa: E402

# 로봇 묶음. 주지 않으면 두산 (지금까지의 값)
PACK = None
if "--pack" in sys.argv:
    sys.path.insert(0, str(ROBOTS / sys.argv[sys.argv.index("--pack") + 1]))  # 그 로봇의 생성기
    import generate_fairino
    import pack_fairino
    PACK = pack_fairino.load(sys.argv[sys.argv.index("--pack") + 1])
    robot_link.GRIPPER_TOPIC = f"/{PACK.robot['ns']}/mj/{PACK.robot['sim']['gripper']['command']}/commands"
NS = PACK.robot["ns"] if PACK else "dsr01"
ARM_JOINTS = PACK.robot["joints"] if PACK else [f"joint_{i}" for i in range(1, 7)]
ROBOT_NAME = PACK.robot["model"] if PACK else "M1013"
CODE_NAME = PACK.cls if PACK else "DRFL"
GRIPPER_TOPIC = robot_link.GRIPPER_TOPIC

WRIST_CAMERA = "/camera/camera/color/image_raw"  # 거꾸로 달려 있어 화면에만 180도 돌려 보여 준다
CAMERAS = {"전체 뷰 (로봇)": f"/{NS}/mj/d435/overview/color", "손목 카메라 (D435)": WRIST_CAMERA,
           "고정 카메라": "/fixed_camera/color/image_raw"}
ARM_TOPIC = f"/{NS}/joint_states"
SIM_TOPIC = f"/{NS}/mj/joint_states"  # 팔과 그리퍼 관절이 함께 들어 있다
GRIPPER_JOINT = PACK.robot["sim"]["gripper"]["joint"] if PACK else "left_driver_joint"
GRIPPER_WIDTH = 85    # mm, 2F-85 최대 폭
WINDOW_FILE = Path(__file__).resolve().parent / "gui_window.ini"  # 마지막 창 크기와 위치
OBSERVE_SPEED = 30    # 관찰 자세로 갈 때의 관절 속도 [deg/s]
JOG_MAX = 30          # 조그 속도 상한 [%]
# 조그 기준 → (축 이름, 두산 Jog 서비스의 jog_axis 시작 번호, move_reference)
JOG_MODES = {"관절": (["J1", "J2", "J3", "J4", "J5", "J6"], 0, 0),
             "직선 (베이스 기준)": (["X", "Y", "Z", "RX", "RY", "RZ"], 6, 0),
             "직선 (툴 기준)": (["X", "Y", "Z", "RX", "RY", "RZ"], 6, 1)}
STALE = 2.0           # 이 시간 [s] 동안 안 들어오면 끊긴 것으로 표시


class Receiver:
    """ROS2 토픽을 별도 스레드에서 받아 마지막 값만 둔다."""

    def __init__(self):
        rclpy.init()
        self.latest = {}  # 토픽 → (메시지, 받은 시각)
        self.node = rclpy.create_node("llm_gui")
        for topic in CAMERAS.values():
            self._subscribe(Image, topic)
        self._subscribe(JointState, ARM_TOPIC)
        self._subscribe(JointState, SIM_TOPIC)
        self._subscribe(Float64MultiArray, GRIPPER_TOPIC)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _subscribe(self, kind, topic):
        def receive(msg):
            self.latest[topic] = (msg, time.monotonic())
        self.node.create_subscription(kind, topic, receive, qos_profile_sensor_data)

    def _spin(self):
        try:
            rclpy.spin(self.node)
        except ExternalShutdownException:
            pass

    def get(self, topic):
        """(메시지, 지난 시간 [s]). 받은 적이 없으면 (None, None)."""
        msg, t = self.latest.get(topic, (None, None))
        return msg, None if t is None else time.monotonic() - t

    def close(self):
        rclpy.try_shutdown()
        self.thread.join(timeout=2)


def to_qimage(msg):
    if msg.encoding not in ("rgb8", "bgr8"):
        return None
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
    img = img.reshape(msg.height, msg.width, 3)
    if msg.encoding == "bgr8":
        img = img[:, :, ::-1]
    return QImage(img.tobytes(), msg.width, msg.height, msg.width * 3, QImage.Format_RGB888).copy()


class CameraView(QWidget):
    def __init__(self, turned=False):
        super().__init__()
        self.turned = turned  # 180도 돌려 보여 준다
        self.setMinimumSize(400, 300)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.msg = self.image = None
        self.note = ""

    def show_message(self, msg, age):
        if msg is not self.msg:
            self.msg, self.image = msg, to_qimage(msg)
            if self.image and self.turned:
                self.image = self.image.mirrored(True, True)
        if msg is None:
            self.note = "영상 기다리는 중"
        elif self.image is None:
            self.note = f"지원하지 않는 영상 형식: {msg.encoding}"
        else:
            self.note = f"{age:.0f}초째 영상 없음" if age > STALE else ""
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#1c1f24"))
        if self.image:
            size = self.image.size().scaled(self.size(), Qt.KeepAspectRatio)
            p.setRenderHint(QPainter.SmoothPixmapTransform)
            p.drawImage(QRectF((self.width() - size.width()) / 2, (self.height() - size.height()) / 2,
                               size.width(), size.height()), self.image)
        if self.note:
            bar = QRectF(0, self.height() / 2 - 18, self.width(), 36)
            p.fillRect(bar, QColor(0, 0, 0, 170))
            p.setPen(QColor("#ffd166"))
            p.drawText(bar, Qt.AlignCenter, self.note)


class GripperView(QWidget):
    """두 손가락 사이 폭을 그린다."""

    def __init__(self):
        super().__init__()
        self.setFixedHeight(80)
        self.ratio = None  # 0: 닫힘, 1: 열림

    def set_ratio(self, ratio):
        self.ratio = ratio
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        known = self.ratio is not None
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#37628f" if known else "#b8bcc2"))
        gap = 110 * (self.ratio if known else 1)
        mid = self.width() / 2
        p.drawRect(QRectF(mid - 80, 4, 160, 14))
        p.drawRect(QRectF(mid - gap / 2 - 16, 18, 16, 54))
        p.drawRect(QRectF(mid + gap / 2, 18, 16, 54))


class JogPanel(QGroupBox):
    """조그 모드. 제목의 체크를 켜야 버튼이 눌린다. 누르는 동안 움직이고, 떼면 멈춘다."""
    command = pyqtSignal(int, int, float)  # jog_axis, move_reference, 속도 [%] (0 이면 정지)
    gripper = pyqtSignal(float)            # 속도 [%]. + 닫기, - 열기, 0 정지

    def __init__(self):
        super().__init__("조그 모드")
        self.setCheckable(True)
        self.setChecked(False)
        self.active = None  # 움직이는 중인 (jog_axis, move_reference), 그리퍼면 "gripper"
        self.mode, self.speed, self.note = QComboBox(), QSpinBox(), QLabel("누르는 동안 움직이고, 떼면 멈춥니다.\n높이 제한이 없으니 테이블에 주의하세요.")
        self.mode.addItems(JOG_MODES)
        self.speed.setRange(1, JOG_MAX)
        self.speed.setValue(10)
        self.speed.setSuffix(" %")
        self.note.setWordWrap(True)
        self.note.setMinimumHeight(50)
        grid = QGridLayout(self)
        grid.addWidget(self.mode, 0, 0, 1, 3)
        grid.addWidget(QLabel("속도"), 1, 0)
        grid.addWidget(self.speed, 1, 1, 1, 2)
        self.names, self.buttons = [], []
        for i in range(6):
            self.names.append(QLabel())
            grid.addWidget(self.names[i], i + 2, 0)
            for col, (text, sign) in enumerate((("−", -1), ("+", 1)), start=1):
                b = QPushButton(text)
                b.setFocusPolicy(Qt.NoFocus)  # 키보드로는 눌리지 않게
                b.pressed.connect(lambda i=i, sign=sign: self.begin(i, sign))
                b.released.connect(self.stop)
                grid.addWidget(b, i + 2, col)
                self.buttons.append(b)
        grid.addWidget(QLabel("그리퍼"), 8, 0)
        for col, (text, sign) in enumerate((("열기", -1), ("닫기", 1)), start=1):
            b = QPushButton(text)
            b.setFocusPolicy(Qt.NoFocus)
            b.pressed.connect(lambda sign=sign: self.begin_gripper(sign))
            b.released.connect(self.stop)
            grid.addWidget(b, 8, col)
            self.buttons.append(b)
        grid.addWidget(self.note, 9, 0, 1, 3)
        grid.setRowStretch(10, 1)
        self.mode.currentTextChanged.connect(self.change_mode)
        self.toggled.connect(self.stop)
        self.change_mode()

    def change_mode(self):
        self.stop()
        for label, name in zip(self.names, JOG_MODES[self.mode.currentText()][0]):
            label.setText(name)

    def begin(self, index, sign):
        self.stop()
        _, first, reference = JOG_MODES[self.mode.currentText()]
        self.active = (first + index, reference)
        self.command.emit(*self.active, float(sign * self.speed.value()))

    def begin_gripper(self, sign):
        self.stop()
        self.active = "gripper"
        self.gripper.emit(float(sign * self.speed.value()))

    def stop(self):
        active, self.active = self.active, None
        if active == "gripper":
            self.gripper.emit(0.0)
        elif active:
            self.command.emit(*active, 0.0)

    def check_held(self):
        """버튼 밖으로 끌어낸 뒤 떼면 released 신호가 오지 않을 수 있어, 눌린 버튼이 없으면 멈춘다."""
        if self.active and not any(b.isDown() for b in self.buttons):
            self.stop()


def step_text(step):
    """모의 실행의 호출 하나를 한 줄로. 기본값(0)으로 둔 시간·반경·열거형 인자는 빼고, 숫자는 짧게 적는다.
    묶음의 코드는 인자가 많아 0 과 0 뿐인 묶음 값을 모두 뺀다."""
    if len(step) != 2 or not step[1].startswith("{"):
        return " ".join(step)

    def short(v):
        return "[" + ", ".join(short(x) for x in v) + "]" if isinstance(v, list) else f"{v + 0.0:g}" if isinstance(v, float) else str(v)
    def zero(v):
        return all(zero(x) for x in v) if isinstance(v, list) else v == 0
    args = [f"{k}={short(v)}" for k, v in json.loads(step[1]).items()
            if not (zero(v) if PACK else v == 0 and (k in ("fTargetTime", "fBlendingRadius") or k.startswith("e")))]
    return f"{step[0]}({', '.join(args)})"


class Window(QWidget):
    generated = pyqtSignal(dict)

    def __init__(self, receiver):
        super().__init__()
        self.receiver = receiver
        self.started = None
        self.result = None        # 마지막으로 만든 코드
        self.live_scene = False   # 제어PC 의 물체 목록으로 만든 코드인지
        self.link = RobotLink(receiver.node)
        self.setWindowTitle("LLM to Robot")
        self.resize(1400, 900)

        cameras = QHBoxLayout()
        self.cameras = {}
        for title, topic in CAMERAS.items():
            self.cameras[topic] = CameraView(turned=topic == WRIST_CAMERA)
            cameras.addWidget(self._group(title, self.cameras[topic]), 1)

        self.joints, grid = [], QGridLayout()
        for i in range(6):
            bar, value = QProgressBar(), QLabel("-")
            bar.setRange(-360, 360)
            bar.setValue(0)
            bar.setTextVisible(False)
            bar.setFixedHeight(12)
            value.setMinimumWidth(70)
            value.setAlignment(Qt.AlignRight)
            grid.addWidget(QLabel(f"J{i + 1}"), i, 0)
            grid.addWidget(bar, i, 1)
            grid.addWidget(value, i, 2)
            self.joints.append((bar, value))
        self.robot_note = QLabel()
        grid.addWidget(self.robot_note, 6, 0, 1, 3)
        self.observe = QPushButton("관찰 자세로 지정")
        self.observe.setToolTip("지금 로봇의 자세를 제어PC 실행기의 관찰 자세로 저장합니다")
        self.observe.setEnabled(False)
        self.observe.clicked.connect(self.link.change_observe)
        self.observe_note = QLabel()
        self.observe_note.setWordWrap(True)
        self.observe_note.setMinimumHeight(64)
        self.observe_note.setToolTip("로봇이 관찰 자세에 있을 때 갱신됩니다. 여기에 없는 물체는 지시할 수 없습니다")
        self.go_observe = QPushButton("관찰 자세로 이동")
        self.go_observe.clicked.connect(self.move_to_observe_pose)
        buttons = QHBoxLayout()
        buttons.addWidget(self.observe)
        buttons.addWidget(self.go_observe)
        grid.addLayout(buttons, 7, 0, 1, 3)
        grid.addWidget(self.observe_note, 8, 0, 1, 3)
        self.arm_deg = None  # 지금 수신 중인 관절각 [deg]
        robot = QGroupBox(f"로봇 관절 ({ROBOT_NAME})")
        robot.setLayout(grid)

        self.gripper_view, self.gripper_note = GripperView(), QLabel()
        status = QVBoxLayout()
        status.addWidget(robot)
        status.addWidget(self._group("그리퍼 (2F-85)", self.gripper_view, self.gripper_note))
        status.addStretch()

        self.task = QLineEdit()
        self.task.setPlaceholderText("예: 빨간 큐브를 집어서 파란 구멍에 넣어줘")
        self.make = QPushButton("코드 만들기")
        self.run = QPushButton("로봇 실행")
        self.run.setEnabled(False)
        self.run.setToolTip("아래 코드를 제어PC 로 보내 로봇을 움직입니다")
        self.run.clicked.connect(self.execute)
        self.reset = QPushButton("리셋")
        self.reset.setToolTip("장면의 물체를 무작위 위치로 옮깁니다. 로봇은 그리퍼를 열고 관찰 자세로 갑니다")
        self.reset.clicked.connect(self.link.reset)
        self.task.returnPressed.connect(lambda: self.start())
        self.make.clicked.connect(lambda: self.start())
        self.generated.connect(self.finish)
        command = QHBoxLayout()
        self.halt = QPushButton("정지")
        self.halt.setToolTip("실행 중인 코드와 로봇 이동을 모두 멈춥니다")
        self.halt.setFocusPolicy(Qt.NoFocus)
        self.halt.setStyleSheet("QPushButton { background: #c62828; color: white; font-weight: bold; padding: 8px 22px; }"
                                "QPushButton:pressed { background: #8e1b1b; }")
        self.halt.pressed.connect(self.stop_robot)  # 떼는 순간이 아니라 누르는 순간에
        self.robot_command = QLabel()  # 로봇 명령의 진행 상황
        self.robot_command.setWordWrap(True)
        self.link_note = QLabel()      # 제어PC 연결 상태
        self.link.note.connect(self.robot_command.setText)
        self.link.finished.connect(self.executed)
        for w in (self.task, self.make, self.run, self.reset, self.halt):
            command.addWidget(w)
        self.state = QLabel("명령을 입력하세요. 코드를 만든 뒤 로봇 실행을 눌러야 로봇이 움직입니다.")
        self.state.setWordWrap(True)
        self.state.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)  # 글이 길어도 창을 넓히지 않게

        self.code, self.steps = QPlainTextEdit(), QPlainTextEdit()
        for box in (self.code, self.steps):
            box.setReadOnly(True)
            box.setFont(QFont("Consolas", 10))
        result = QHBoxLayout()
        result.addWidget(self._group(f"생성된 C++ 코드 ({CODE_NAME})", self.code), 3)
        result.addWidget(self._group("모의 실행", self.steps), 2)
        bottom = QHBoxLayout()
        bottom.addLayout(result, 1)
        self.jog = JogPanel()
        self.jog.setFixedWidth(200)
        self.jog.command.connect(self.send_jog)
        self.jog.gripper.connect(self.link.jog_gripper)
        if PACK:  # 조그는 두산 실행기에만 있다
            self.jog.setCheckable(False)
            self.jog.setTitle("조그 모드 (이 로봇에서는 없음)")
        bottom.addWidget(self.jog)
        side = QWidget()
        side.setLayout(status)
        side.setFixedWidth(330)
        bottom.addWidget(side)

        root = QVBoxLayout(self)
        root.addLayout(cameras, 1)
        root.addLayout(command)
        lines = QHBoxLayout()
        lines.addWidget(self.state, 1)
        lines.addWidget(self.link_note)
        root.addLayout(lines)
        root.addWidget(self.robot_command)
        root.addLayout(bottom, 1)

        # 저장된 것이 없거나 깨졌으면 위에서 정한 기본 크기로 뜬다
        self.restoreGeometry(QSettings(str(WINDOW_FILE), QSettings.IniFormat).value("geometry", QByteArray(), type=QByteArray))

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(66)

    @staticmethod
    def _group(title, *widgets):
        box, layout = QGroupBox(title), QVBoxLayout()
        for w in widgets:
            layout.addWidget(w)
        box.setLayout(layout)
        return box

    # ---- 조그, 관찰 자세 ----

    def send_jog(self, axis, reference, speed):
        self.link.jog(axis, reference, speed)

    def stop_robot(self):
        """로봇을 멈춘다. 코드 만들기는 멈추지 않는다."""
        self.jog.stop()
        self.link.stop()

    def changeEvent(self, event):
        if event.type() == QEvent.ActivationChange and not self.isActiveWindow():
            self.jog.stop()  # 누른 채 다른 창으로 넘어가면 멈춘다
        super().changeEvent(event)

    def closeEvent(self, event):
        self.timer.stop()
        self.jog.stop()
        self.link.close()
        QSettings(str(WINDOW_FILE), QSettings.IniFormat).setValue("geometry", self.saveGeometry())
        super().closeEvent(event)

    def move_to_observe_pose(self):
        if self.link.observe:
            self.link.move_joint(self.link.observe, OBSERVE_SPEED)

    # ---- 명령 → 코드 ----

    def start(self):
        task = self.task.text().strip()
        if not task or self.started:
            return
        self.result = None
        self.run.setEnabled(False)
        self.live_scene = self.link.scene is not None
        scene = self.link.scene or (None if PACK else generate_doosan.load_scene())  # 묶음은 없으면 제 모의 장면을 쓴다
        self.started = time.monotonic()
        self.make.setEnabled(False)
        self.task.setEnabled(False)
        self.code.clear()
        self.steps.clear()
        threading.Thread(target=self._generate, args=(task, scene), daemon=True).start()

    def _generate(self, task, scene):
        try:
            if PACK:
                r = generate_fairino.generate(PACK, task, generate_fairino.DEFAULT_MODEL, scene)
            else:
                r = generate_doosan.generate(task, generate_doosan.DEFAULT_MODEL, scene)
            out = generate_doosan.OUT
            out.mkdir(exist_ok=True)
            stem = datetime.now().strftime(f"{PACK.name if PACK else 'drfl'}_%Y%m%d_%H%M%S")
            (out / f"{stem}.json").write_text(json.dumps(r, ensure_ascii=False, indent=2), encoding="utf-8")
            if r["status"] == "ok":
                (out / f"{stem}.cpp").write_text(r["code"] + "\n", encoding="utf-8")
            r["file"] = stem
        except Exception as e:  # 어떤 오류든 화면에 보여 준다
            r = {"status": "error", "reason": f"{type(e).__name__}: {e}", "attempts": [], "select": None}
        self.generated.emit(r)

    def finish(self, r):
        seconds = time.monotonic() - self.started
        self.started = None
        self.make.setEnabled(True)
        self.task.setEnabled(True)
        self.task.setFocus()
        lines = []
        if r.get("select"):
            lines.append("[함수 찾기] " + (", ".join(r["select"]["chosen"]) or "더 고른 함수 없음"))
        lines += [f"[시도 {i}] {a['error'] or '통과'}" for i, a in enumerate(r["attempts"], start=1)]
        if r["status"] == "ok":
            if r.get("unverified"):
                # 읽은 값에 따라 달라지는 코드. 모의 실행은 그 앞까지만 봤고 나머지는 실행기가 실행하면서 검사한다
                checked = f"모의 실행으로 끝까지 확인하지 못했습니다 ({r['unverified']})"
            else:
                checked = "모의 실행 통과. 집어서 놓은 것: " + (", ".join(f"{a} → {b}" for a, b in r["pairs"]) or "없음")
            self.state.setText(f"코드 생성됨, so 빌드 통과 ({seconds:.0f}초). {checked}. 저장: generated/{r['file']}.cpp")
            self.result = r
            if not self.live_scene:
                self.state.setText(self.state.text() + " 제어PC 의 물체 목록 없이 만들어 실행할 수 없습니다.")
            self.code.setPlainText(r["code"])
            lines += ["", *(step_text(s) for s in r["steps"])]
            if r["notes"]:
                lines += ["", "실행기에서만 검사하는 것:", *(f"  {n}" for n in r["notes"])]
        elif r["status"] == "refused":
            self.state.setText(f"수행 불가: {r['reason']}")
        elif r["status"] == "error":
            self.state.setText(f"오류: {r['reason']}")
        else:
            why = r.get("reason") or (r["attempts"][-1]["error"] if r["attempts"] else None)
            self.state.setText("쓸 수 있는 코드를 만들지 못했습니다" + (f": {why}" if why else ". 아래에 이유가 있습니다."))
            if r["attempts"]:
                self.code.setPlainText(r["attempts"][-1]["reply"])
        self.steps.setPlainText("\n".join(lines))

    # ---- 코드 → 로봇 ----

    def execute(self):
        if self.result and self.live_scene:  # 버튼이 꺼지기 전에 눌릴 수 있다
            self.link.execute(self.result["so"], self.result.get("expect"))

    def executed(self, kind, stage, detail):
        if kind == "reset":
            text = {"done": "물체를 다시 배치했습니다", "failed": "물체 배치가 중단됐습니다",
                    "busy": "제어PC 가 다른 작업 중이라 거부했습니다"}.get(stage, "결과를 알 수 없습니다")
            self.robot_command.setText(f"{text}: {detail}" if detail else text)
            return
        text = {"done": "실행을 마쳤습니다", "failed": "실행이 중단됐습니다", "busy": "제어PC 가 다른 코드를 실행 중이라 거부했습니다"}.get(stage, "결과를 알 수 없습니다")
        self.robot_command.setText(f"{text}: {detail}" if detail else text)

    # ---- 상태 표시 ----

    def refresh(self):
        self.jog.check_held()
        if self.started:
            self.state.setText(f"코드 만드는 중... {time.monotonic() - self.started:.0f}초")
        for topic, view in self.cameras.items():
            view.show_message(*self.receiver.get(topic))

        arm, age = self.receiver.get(ARM_TOPIC)
        live = arm is not None and age <= STALE
        self.robot_note.setText("수신 중" if live else "상태 기다리는 중" if arm is None else f"{age:.0f}초째 수신 없음")
        # 이름 순서가 joint_1..6 이 아니게 올 수 있어 정렬한다
        joints = sorted((n, p) for n, p in zip(arm.name, arm.position) if n in ARM_JOINTS) if arm else []
        self.arm_deg = [math.degrees(rad) for _, rad in joints] if live and len(joints) == 6 else None
        self.link.tick(self.arm_deg)
        if live and self.arm_deg and not PACK:  # 손끝 높이 식은 M1013 의 치수다
            self.robot_note.setText(f"손끝 높이 {tip_height(self.arm_deg):.0f} mm")
        idle = self.link.idle()
        if self.jog.active and not idle:
            self.jog.stop()
        self.jog.setEnabled(idle and not PACK)
        pose, scene = self.link.observe, self.link.scene
        self.observe.setEnabled(idle and pose is not None)
        self.go_observe.setEnabled(idle and pose is not None)
        self.observe_note.setText("관찰 자세: " + (", ".join(f"{d:.1f}" for d in pose) if pose else "제어PC 에서 받지 못함")
                                  + "\n" + (frames.describe(scene) if scene and frames.is_frames(scene) else
                                            "찾은 물체: " + (", ".join([*scene["objects"], *scene["places"]]) if scene else "-")))
        self.task.setPlaceholderText("예: 빨간 큐브를 집어서 파란 구멍에 넣어줘" if scene and not frames.is_frames(scene)
                                     else "예: A -> B, red -> green 1개만")
        self.run.setEnabled(idle and self.link.runner_ready() and self.live_scene and self.result is not None)
        self.reset.setEnabled(self.link.can_reset())
        self.link_note.setText(self.link.describe())
        for (bar, value), (_, rad) in zip(self.joints, joints):
            bar.setEnabled(live)
            value.setEnabled(live)
            bar.setValue(round(math.degrees(rad)))
            value.setText(f"{math.degrees(rad):.1f}°")

        sim, age = self.receiver.get(SIM_TOPIC)
        command, _ = self.receiver.get(GRIPPER_TOPIC)
        lines, ratio = [], None
        if sim is None:
            lines.append("상태 기다리는 중")
        elif age > STALE:
            lines.append(f"{age:.0f}초째 수신 없음")
        else:
            fingers = {n: p for n, p in zip(sim.name, sim.position) if n not in ARM_JOINTS}
            name = GRIPPER_JOINT
            if name in fingers:
                ratio = min(max(1 - fingers[name] / GRIPPER_CLOSED, 0), 1)
                lines.append(f"{name}: {fingers[name]:.3f} rad")
                lines.append(f"열림 폭 약 {GRIPPER_WIDTH * ratio:.0f} mm (어림값)")
            else:
                lines.append("그리퍼 관절을 찾지 못함: " + (", ".join(fingers) or "팔 관절만 있음"))
        if command is not None and command.data:
            lines.append(f"마지막 명령: {command.data[0]:.2f} rad ({'닫기' if command.data[0] > 0.4 else '열기'})")
        self.link.finger = fingers.get(GRIPPER_JOINT) if ratio is not None else None
        self.link.finger_command = command.data[0] if command is not None and command.data else None
        self.gripper_view.set_ratio(ratio)
        self.gripper_note.setText("\n".join(lines))


def main():
    app = QApplication(sys.argv)
    app.setFont(QFont("Malgun Gothic", 10))
    receiver = Receiver()
    window = Window(receiver)
    window.show()
    code = app.exec_()
    receiver.close()
    return code


if __name__ == "__main__":
    sys.exit(main())
