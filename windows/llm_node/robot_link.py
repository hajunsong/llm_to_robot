"""GUI 와 제어PC 사이의 명령: 생성된 코드 실행, 정지, 조그, 관절 이동.

관찰 자세는 제어PC 실행기가 저장한다. 여기서는 바꿔 달라고 보내고 (/motion/set_observe), 지금 값을 받는다 (/motion/observe).
로봇을 움직이는 명령은 모두 제어PC 실행기로 보낸다 (/motion/*). 약속은 docs/03_DRFL_전환_계획.md 3절.
가상 로봇인지는 실행기가 /motion/robot 으로 알려 준다. 가상 로봇일 때만 움직이는 명령을 보낸다. 정지는 언제나 보낸다.
실행기가 떠 있지 않으면 관절값도 들어오지 않는다.
응답을 기다리며 화면을 막지 않는다. 시간이 걸리는 판단은 GUI 가 주기적으로 부르는 tick() 에서 한다.
"""
import json
import math
import threading
import time
from collections import deque
from datetime import datetime

from PyQt5.QtCore import QObject, pyqtSignal
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray, String

import cross_build
from llm_node import ACCEPT_TIMEOUT, FINAL, RUN_TIMEOUT

VIRTUAL = 1           # system 값: 0 실제, 1 가상
STEADY = 0.2          # 이 시간 [s] 동안 관절이 그대로면 멈춘 것으로 본다
REPLY_TIMEOUT = 3.0   # 정지와 관찰 자세 변경의 회신을 기다리는 시간 [s]
MOVE_ACCEPT = 5.0     # 관절 이동을 보낸 뒤 첫 응답까지 [s]
ROBOT_STALE = 2.0     # /motion/robot 이 이 시간 [s] 동안 안 오면 실행기가 끊긴 것으로 본다
STATE_GRACE = 0.7     # 내가 시킨 일이 끝난 뒤 이 시간 [s] 동안은 실행기의 state 가 늦게 바뀌어도 기다린다
JOG_PERIOD = 0.03     # 조그 명령을 되풀이해 보내는 간격 [s]. 200 ms 동안 끊기면 실행기가 로봇을 멈춘다
JOG_RELEASE = 0.15    # 뗀 뒤 이 시간 [s] 동안 속도 0 을 되풀이해 보낸다 (best_effort 라 하나쯤 사라질 수 있다)
GRIPPER_TOPIC = "/dsr01/mj/left_knuckle_position_controller/commands"
GRIPPER_CLOSED = 0.8  # 다 닫은 값 [rad]. 0 이면 다 연 것
GRIPPER_RATE = 1.6    # 조그 속도 100 % 일 때 [rad/s]


def tip_height(deg):
    """관절각 [deg] → 로봇 베이스 기준 손끝 높이 [mm]. M1013 치수와 플랜지~손끝 156.3 mm."""
    _, j2, j3, j4, j5, _ = map(math.radians, deg)
    tool_z = math.cos(j2 + j3) * math.cos(j5) - math.sin(j2 + j3) * math.cos(j4) * math.sin(j5)
    return 152.5 + 620 * math.cos(j2) + 559 * math.cos(j2 + j3) + (121 + 156.3) * tool_z


def new_id():
    return datetime.now().strftime("%Y%m%d_%H%M%S_%f")


class RobotLink(QObject):
    note = pyqtSignal(str)            # 화면에 보여 줄 문구
    finished = pyqtSignal(str, str, str)  # 제어PC 작업이 끝남: kind, stage, detail
    _status = pyqtSignal(str)         # 아래 넷은 ROS 스레드 → 화면 스레드
    _stop_replied = pyqtSignal(str)
    _observed = pyqtSignal(str)

    def __init__(self, node):
        super().__init__()
        self.scene = None         # 제어PC 가 알려 준 물체·위치·제한
        self.observe = None       # 실행기가 쓰는 관찰 자세, 관절각 [deg]
        self.setting = None       # 관찰 자세 변경 요청 (id, 보낸 시각)
        self.robot = None         # 실행기가 /motion/robot 으로 알려 준 것 (내용, 받은 시각)
        self.system = None        # 0 실제, 1 가상, None 모름 (실행기가 없거나 끊김)
        self.connected = False    # 실행기가 명령을 처리하고 있는지
        self.state = None         # 실행기가 하는 일: idle, busy, move, jog
        self.run = None           # 제어PC 실행기에 시킨 작업 {"id", "kind": "code"/"reset"/"move", "sent", "accepted"}
        self.other = None         # 다른 프로그램이 시킨 실행 (id, 마지막 소식 시각)
        self.jogging = None       # 조그 {"id", "axis", "reference", "speed", "released"}
        self.gripping = None      # 그리퍼 조그 {"target", "rate", "at"}
        self.finger = None        # 지금 그리퍼 각도 [rad]
        self.finger_command = None  # 그리퍼에 마지막으로 간 명령 [rad] (누가 보냈든)
        self.joints = None        # 지금 관절각 [deg]
        self.changed = 0.0        # 관절이 마지막으로 움직인 시각
        self.ended = 0.0          # 내가 시킨 일이 마지막으로 끝난 시각
        self.ticked = 0.0         # 화면이 마지막으로 살아 있던 시각
        self.mine = deque(maxlen=50)  # 내가 보낸 요청의 id. 늦게 온 회신을 다른 프로그램의 것으로 보지 않게 한다
        self.stopping = None      # 회신을 기다리는 정지 (id, 보낸 시각)
        self.stopped = threading.Event()
        self.quiet = False
        self.closed = False

        # 구독하자마자 저장돼 있던 값이 올 수 있으므로 신호를 먼저 잇는다
        self._status.connect(self._on_status)
        self._observed.connect(self._on_observe)
        self._stop_replied.connect(self._on_stopped)
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, "/motion/scene", self._on_scene, latched)
        node.create_subscription(String, "/motion/status", lambda m: self._status.emit(m.data), reliable)
        node.create_subscription(String, "/motion/observe", lambda m: self._observed.emit(m.data), latched)
        self.set_observe = node.create_publisher(String, "/motion/set_observe", reliable)
        self.request = node.create_publisher(String, "/motion/request", reliable)
        self.reset_request = node.create_publisher(String, "/motion/reset", reliable)
        self.halt = node.create_publisher(String, "/motion/stop", reliable)
        node.create_subscription(String, "/motion/robot", self._on_robot, reliable)
        node.create_subscription(String, "/motion/stopped", self._on_stopped_message, reliable)
        self.move_request = node.create_publisher(String, "/motion/move_joint", reliable)
        self.jog_command = node.create_publisher(
            String, "/motion/jog", QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.gripper = node.create_publisher(Float64MultiArray, GRIPPER_TOPIC, 10)
        threading.Thread(target=self._send_jog, daemon=True).start()

    # ---- 상태 ----

    def _on_scene(self, msg):
        self.scene = json.loads(msg.data)

    def _on_robot(self, msg):
        self.robot = (json.loads(msg.data), time.monotonic())  # ROS 스레드. tick() 이 읽는다

    def _elsewhere(self):
        """실행기가 내가 시키지 않은 일(시작할 때의 이동, 다른 프로그램의 조그 등)을 하는 중."""
        return self.state != "idle" and not self.jogging and time.monotonic() - self.ended > STATE_GRACE

    def runner_ready(self):
        return self.scene is not None and self.request.get_subscription_count() > 0

    def idle(self):
        """가상 로봇이고 아무 작업도 하지 않는 중. 조그는 따로 본다."""
        return (self.system == VIRTUAL and self.connected and self.joints is not None
                and not (self.run or self.other) and not self._elsewhere())

    def can_move(self):
        """움직이는 명령을 새로 보내도 되는 상태인지."""
        return self.idle() and not self.jogging and time.monotonic() - self.changed > STEADY

    def describe(self):
        if self.system is None:
            return "제어PC 실행기 연결 안 됨 (실행기가 떠 있어야 관절값도 들어옵니다)"
        if self.system != VIRTUAL:
            return "실제 로봇이라 움직이는 명령을 막음"
        if not self.connected:
            return "제어PC 실행기가 명령을 처리하지 못하는 중"
        if self.run or self.other:
            if self.run and self.run["kind"] == "reset":
                return "물체 다시 배치하는 중"
            if self.run and self.run["kind"] == "move":
                return "관찰 자세로 이동 중"
            return "코드 실행 중" + ("" if self.run else " (다른 프로그램이 시킨 것)")
        if self.joints is None:
            return "로봇 상태가 들어오지 않음"
        if self._elsewhere():
            return "제어PC 실행기가 로봇을 움직이는 중"
        return "제어PC 연결됨 (가상 로봇)" + ("" if self.runner_ready() else ", 코드 실행기 없음")

    def _refuse(self):
        self.note.emit("보내지 않았습니다: " + ("로봇이 아직 움직이는 중" if self.idle() else self.describe()))

    # ---- 명령 ----

    def execute(self, so, expect=None):
        """so: 생성된 코드를 빌드한 파일 경로. expect: 틀 장면에서 코드를 만들 때 본 칸의 상태."""
        if not (self.can_move() and self.runner_ready()):
            return self._refuse()
        self._send(self.request, "code", so=cross_build.encode(so), **({"expect": expect} if expect else {}))
        self.note.emit("빌드한 코드(so)를 제어PC 로 보냈습니다")

    def can_reset(self):
        return self.idle() and self.reset_request.get_subscription_count() > 0

    def reset(self):
        """제어PC 에 물체(큐브와 구멍, 또는 틀과 원기둥)를 무작위 위치로 옮겨 달라고 한다. 로봇은 그리퍼를 열고 관찰 자세로 간다."""
        if not (self.can_move() and self.can_reset()):
            return self._refuse()
        self._send(self.reset_request, "reset")
        self.note.emit("물체를 다시 배치해 달라고 제어PC 로 보냈습니다")

    def _send(self, publisher, kind, **content):
        rid = new_id()
        self.mine.append(rid)
        self.run = {"id": rid, "kind": kind, "sent": time.monotonic(), "accepted": False}
        publisher.publish(String(data=json.dumps({"id": rid, **content}, ensure_ascii=False)))

    def change_observe(self):
        """지금 자세를 실행기의 관찰 자세로 바꿔 달라고 보낸다. 로봇은 움직이지 않는다."""
        if not self.can_move():
            return self._refuse()
        if self.observe is None or not self.set_observe.get_subscription_count():
            self.note.emit("보내지 않았습니다: 제어PC 실행기가 관찰 자세 변경을 받지 않습니다")
            return
        rid = new_id()
        self.setting = (rid, time.monotonic())
        self.set_observe.publish(String(data=json.dumps({"id": rid, "joints": [round(j, 2) for j in self.joints]})))

    def move_joint(self, target, speed):
        """관절 이동 [deg], [deg/s]. 손끝이 낮으면 실행기가 먼저 곧게 올린 뒤 간다. 경로와 한계도 실행기가 확인한다."""
        if not self.can_move():
            return self._refuse()
        if not self.move_request.get_subscription_count():
            self.note.emit("보내지 않았습니다: 제어PC 실행기가 관절 이동을 받지 않습니다")
            return
        self._send(self.move_request, "move", joints=[round(float(j), 3) for j in target], speed=float(speed))
        self.note.emit("관찰 자세로 이동 중")

    def jog(self, axis, reference, speed):
        """speed [%], 부호가 방향. 0 이면 정지. 누르는 동안 _send_jog 가 되풀이해 보낸다."""
        if speed == 0:
            return self._end_jog()
        if not self.can_move():
            return self._refuse()
        if not self.jog_command.get_subscription_count():
            self.note.emit("보내지 않았습니다: 제어PC 실행기가 조그를 받지 않습니다")
            return
        rid = new_id()
        self.mine.append(rid)
        self.jogging = {"id": rid, "axis": int(axis), "reference": int(reference), "speed": float(speed), "released": None}

    def jog_gripper(self, speed):
        """speed [%], + 는 닫기, - 는 열기. 0 이면 지금 자리에서 멈춘다."""
        self.gripping = None
        if speed == 0:
            return
        if not self.idle() or self.jogging or self.finger is None:
            return self._refuse()
        start = self.finger
        if speed > 0 and self.finger_command is not None:
            start = max(start, self.finger_command)  # 물체를 물고 있을 때 쥐는 힘이 풀리지 않게
        self.gripping = {"target": start, "rate": speed / 100 * GRIPPER_RATE, "at": time.monotonic()}

    def _end_jog(self):
        jog = self.jogging
        if jog and not jog["released"]:
            jog["released"] = time.monotonic()  # 이때부터 속도 0 이 나간다

    def _send_jog(self):
        """화면이 멈추면 (ticked 가 오래되면) 명령도 끊겨 실행기가 로봇을 멈춘다."""
        while not self.closed:
            jog, now = self.jogging, time.monotonic()
            if jog:
                released = jog["released"]
                if released is None and now - self.ticked < 0.3:
                    speed = jog["speed"]
                elif released is not None and now - released < JOG_RELEASE:
                    speed = 0.0
                else:
                    speed = None
                if speed is not None:
                    self.jog_command.publish(String(data=json.dumps(
                        {"id": jog["id"], "axis": jog["axis"], "reference": jog["reference"], "speed": speed})))
            time.sleep(JOG_PERIOD)

    def stop(self, quiet=False):
        """실행 중인 코드와 로봇 이동을 모두 멈춘다. 상태를 가리지 않고 보낸다.
        quiet: 정지한 이유를 따로 알릴 때. "정지했습니다" 가 그 안내를 덮지 않게 한다."""
        self.quiet = quiet
        self._end_jog()
        self.gripping = None
        rid = new_id()
        self.stopped.clear()
        self.stopping = (rid, time.monotonic())
        # 실행기는 id 와 상관없이, 쉬는 중이어도 로봇을 멈춘다
        self.halt.publish(String(data=json.dumps({"id": rid})))
        if not self.halt.get_subscription_count():
            self.note.emit("경고: 정지를 받을 제어PC 실행기가 없습니다. 로봇이 멈췄는지 영상으로 확인하세요")
        elif not quiet:
            self.note.emit("정지를 보냈습니다")

    def close(self):
        """창을 닫을 때. 내가 움직이게 한 것이 있으면 멈추고 응답을 잠시 기다린다."""
        if self.run or self.jogging:
            self.stop()
            self.stopped.wait(1.5)
        self.closed = True

    # ---- 응답 ----

    def _on_stopped_message(self, msg):
        """ROS 스레드. close() 가 화면 스레드를 막고 기다릴 수 있어 여기서 바로 표시한다."""
        stopping = self.stopping
        if stopping and json.loads(msg.data).get("id") == stopping[0]:
            self.stopped.set()
        self._stop_replied.emit(msg.data)

    def _on_stopped(self, data):
        s = json.loads(data)
        if not self.stopping or s.get("id") != self.stopping[0]:
            return
        self.stopping = None
        if not s.get("ok"):
            self.note.emit("경고: 제어PC 가 정지를 처리하지 못했습니다. 로봇이 멈췄는지 영상으로 확인하세요")
        elif not self.quiet:
            self.note.emit("정지했습니다")

    def _jog_ended(self, stage, detail):
        jog, self.jogging = self.jogging, None
        self.ended = time.monotonic()
        if stage == "busy":
            self.note.emit("제어PC 가 다른 작업 중이라 조그를 거부했습니다")
        elif stage == "failed" and detail:
            self.note.emit(f"조그가 중단됐습니다: {detail}")
        elif not jog["released"]:
            self.note.emit("조그가 제어PC 쪽에서 끝났습니다 (한계에 닿았거나 신호가 끊김)")

    def _on_observe(self, data):
        s = json.loads(data)
        self.observe = [float(j) for j in s["joints"]]
        if self.setting and s.get("id") == self.setting[0]:
            self.setting = None
            self.note.emit(f"제어PC 가 관찰 자세를 바꾸지 않았습니다: {s['error']}" if s.get("error")
                           else "관찰 자세를 바꿨습니다. 제어PC 실행기도 이 자세를 씁니다")

    def _on_status(self, data):
        s = json.loads(data)
        rid, stage, detail = s.get("id"), s.get("stage", ""), s.get("detail", "")
        if self.run and rid == self.run["id"]:
            if stage in FINAL:
                self._finish(stage, detail)
            else:
                self.run["accepted"] = True
                if self.run["kind"] != "move":
                    self.note.emit(f"제어PC: {stage} {detail}")
        elif self.jogging and rid == self.jogging["id"]:
            if stage in FINAL:
                self._jog_ended(stage, detail)
        elif rid in self.mine:
            pass  # 이미 끝낸 내 요청의 늦은 회신
        elif stage not in FINAL:
            self.other = (rid, time.monotonic())
        elif self.other and rid == self.other[0]:
            self.other = None

    def _finish(self, stage, detail):
        kind, self.run = self.run["kind"], None
        self.ended = time.monotonic()
        if kind != "move":
            return self.finished.emit(kind, stage, detail)
        text = {"done": "관찰 자세에 도착했습니다", "failed": "관찰 자세로 가지 못했습니다",
                "busy": "제어PC 가 다른 작업 중이라 거부했습니다"}.get(stage, "관찰 자세로 갔는지 알 수 없습니다")
        if stage == "failed" and detail == "stopped":
            text, detail = "관찰 자세로 가던 중 정지했습니다", ""
        self.note.emit(f"{text}: {detail}" if detail else text)

    # ---- 주기 확인 ----

    def tick(self, joints):
        """joints: 지금 관절각 [deg], 수신이 없으면 None."""
        now = self.ticked = time.monotonic()
        if joints is None or self.joints is None or max(abs(a - b) for a, b in zip(joints, self.joints)) > 0.02:
            self.changed = now
            self.joints = joints

        robot = self.robot
        if robot is None or now - robot[1] > ROBOT_STALE:
            self.system, self.connected, self.state = None, False, None
        else:
            self.system = VIRTUAL if robot[0].get("virtual") is True else 0
            self.connected, self.state = robot[0].get("connected") is True, robot[0].get("state")

        if self.stopping and now - self.stopping[1] > REPLY_TIMEOUT:
            self.stopping = None
            self.note.emit("경고: 정지에 제어PC 응답이 없습니다. 로봇이 멈췄는지 영상으로 확인하세요")

        if self.setting and now - self.setting[1] > REPLY_TIMEOUT:
            self.setting = None
            self.note.emit("관찰 자세 변경에 제어PC 응답이 없습니다. 아래에 보이는 값이 지금 쓰는 자세입니다")

        if self.run:
            waited = now - self.run["sent"]
            accept = MOVE_ACCEPT if self.run["kind"] == "move" else ACCEPT_TIMEOUT
            if not self.run["accepted"] and waited > accept:
                self.stop(quiet=True)
                self._finish("no_reply", f"{accept:g}초 동안 응답이 없어 정지를 보냈습니다. 실행됐는지 알 수 없습니다")
            elif waited > RUN_TIMEOUT:
                self.stop(quiet=True)
                self._finish("no_reply", f"{RUN_TIMEOUT}초 안에 끝나지 않아 정지를 보냈습니다")
        if self.other and now - self.other[1] > RUN_TIMEOUT:
            self.other = None

        if self.gripping and not self.idle():
            self.gripping = None
        if self.gripping:
            g = self.gripping
            g["target"] = min(max(g["target"] + g["rate"] * min(now - g["at"], 0.2), 0.0), GRIPPER_CLOSED)
            g["at"] = now
            self.gripper.publish(Float64MultiArray(data=[g["target"]]))

        if self.jogging and self.jogging["released"] and now - self.jogging["released"] > 1:
            self.jogging = None
            self.ended = now
            self.stop(quiet=True)
            self.note.emit("경고: 조그를 뗐는데 제어PC 의 끝남 응답이 없어 정지를 보냈습니다")
