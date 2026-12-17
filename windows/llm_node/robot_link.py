"""GUI 와 심PC 사이의 명령: 생성된 코드 실행, 정지, 조그, 관절 이동.

관찰 자세는 심PC 실행기가 저장한다. 여기서는 바꿔 달라고 보내고 (/motion/set_observe), 지금 값을 받는다 (/motion/observe).
코드 실행은 llm_node.py 와 같은 /motion/* 토픽을 쓰고, 조그·관절 이동·정지는 두산 액션과 서비스를 부른다.
가상 로봇(robot_system=1)일 때만 움직이는 명령을 보낸다. 정지는 언제나 보낸다.
응답을 기다리며 화면을 막지 않는다. 시간이 걸리는 판단은 GUI 가 주기적으로 부르는 tick() 에서 한다.
"""
import json
import math
import threading
import time
import uuid
from datetime import datetime

from dsr_msgs2.action import JogH2r
from dsr_msgs2.srv import GetRobotSystem, MoveJoint, MoveStop
from PyQt5.QtCore import QObject, pyqtSignal
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray, String
from unique_identifier_msgs.msg import UUID

import cross_build
from llm_node import ACCEPT_TIMEOUT, FINAL, RUN_TIMEOUT

STOP_MODE = 1         # DR_QSTOP
VIRTUAL = 1           # GetRobotSystem 의 ROBOT_SYSTEM_VIRTUAL
ARRIVED = 0.5         # 이 각도 [deg] 안이면 도착
STEADY = 0.2          # 이 시간 [s] 동안 관절이 그대로면 멈춘 것으로 본다
REPLY_TIMEOUT = 3.0   # 서비스 응답을 기다리는 시간 [s]
KEEPALIVE = 0.03      # 조그 중 생존 신호 간격 [s]. 200 ms 동안 끊기면 로봇이 스스로 멈춘다
GRIPPER_TOPIC = "/dsr01/mj/left_knuckle_position_controller/commands"
GRIPPER_CLOSED = 0.8  # 다 닫은 값 [rad]. 0 이면 다 연 것
GRIPPER_RATE = 1.6    # 조그 속도 100 % 일 때 [rad/s]
TRAVEL_Z = 110        # 손끝이 이보다 낮으면 [mm] 관절 이동을 막는다 (물체를 칠 수 있다)


def tip_height(deg):
    """관절각 [deg] → 로봇 베이스 기준 손끝 높이 [mm]. M1013 치수와 플랜지~손끝 156.3 mm."""
    _, j2, j3, j4, j5, _ = map(math.radians, deg)
    tool_z = math.cos(j2 + j3) * math.cos(j5) - math.sin(j2 + j3) * math.cos(j4) * math.sin(j5)
    return 152.5 + 620 * math.cos(j2) + 559 * math.cos(j2 + j3) + (121 + 156.3) * tool_z


class RobotLink(QObject):
    note = pyqtSignal(str)            # 화면에 보여 줄 문구
    finished = pyqtSignal(str, str, str)  # 심PC 작업이 끝남: kind, stage, detail
    _status = pyqtSignal(str)         # 아래 넷은 ROS 스레드 → 화면 스레드
    _replied = pyqtSignal(str, object)
    _jog_ended = pyqtSignal(object, str)
    _observed = pyqtSignal(str)

    def __init__(self, node):
        super().__init__()
        self.scene = None         # 심PC 가 알려 준 물체·위치·제한
        self.observe = None       # 실행기가 쓰는 관찰 자세, 관절각 [deg]
        self.setting = None       # 관찰 자세 변경 요청 (id, 보낸 시각)
        self.system = None        # 0 실제, 1 가상, None 모름
        self.run = None           # 심PC 실행기에 시킨 작업 {"id", "kind": "code"/"reset", "sent", "accepted"}
        self.other = None         # 다른 프로그램이 시킨 실행 (id, 마지막 소식 시각)
        self.move = None          # 관절 이동 {"target", "until"}
        self.jogging = None       # 조그 {"id", "handle", "released"}
        self.gripping = None      # 그리퍼 조그 {"target", "rate", "at"}
        self.finger = None        # 지금 그리퍼 각도 [rad]
        self.finger_command = None  # 그리퍼에 마지막으로 간 명령 [rad] (누가 보냈든)
        self.joints = None        # 지금 관절각 [deg]
        self.changed = 0.0        # 관절이 마지막으로 움직인 시각
        self.checked = 0.0        # robot_system 을 마지막으로 물은 시각
        self.ticked = 0.0         # 화면이 마지막으로 살아 있던 시각
        self.waiting = {}         # 서비스 이름 → 보낸 시각
        self.stop_future = None
        self.quiet = False
        self.closed = False

        # 구독하자마자 저장돼 있던 값이 올 수 있으므로 신호를 먼저 잇는다
        self._status.connect(self._on_status)
        self._observed.connect(self._on_observe)
        self._replied.connect(self._on_reply)
        self._jog_ended.connect(self._on_jog_ended)
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, "/motion/scene", self._on_scene, latched)
        node.create_subscription(String, "/motion/status", lambda m: self._status.emit(m.data), reliable)
        node.create_subscription(String, "/motion/observe", lambda m: self._observed.emit(m.data), latched)
        self.set_observe = node.create_publisher(String, "/motion/set_observe", reliable)
        self.request = node.create_publisher(String, "/motion/request", reliable)
        self.reset_request = node.create_publisher(String, "/motion/reset", reliable)
        self.halt = node.create_publisher(String, "/motion/stop", reliable)
        self.services = {
            "system": node.create_client(GetRobotSystem, "/dsr01/system/get_robot_system"),
            "move": node.create_client(MoveJoint, "/dsr01/motion/move_joint"),
            "stop": node.create_client(MoveStop, "/dsr01/motion/move_stop"),
        }
        self.gripper = node.create_publisher(Float64MultiArray, GRIPPER_TOPIC, 10)
        self.jog_client = ActionClient(node, JogH2r, "/dsr01/motion/jog_h2r")
        self.keepalive = node.create_publisher(
            UUID, "/dsr01/motion/h2r_keepalive", QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        threading.Thread(target=self._keep_alive, daemon=True).start()

    # ---- 상태 ----

    def _on_scene(self, msg):
        self.scene = json.loads(msg.data)

    def runner_ready(self):
        return self.scene is not None and self.request.get_subscription_count() > 0

    def idle(self):
        """가상 로봇이고 아무 작업도 하지 않는 중. 조그는 따로 본다."""
        return self.system == VIRTUAL and self.joints is not None and not (self.run or self.other or self.move)

    def can_move(self):
        """움직이는 명령을 새로 보내도 되는 상태인지."""
        return self.idle() and not self.jogging and time.monotonic() - self.changed > STEADY

    def describe(self):
        if self.system is None:
            return "심PC 연결 안 됨"
        if self.system != VIRTUAL:
            return "실제 로봇이라 움직이는 명령을 막음"
        if self.run or self.other:
            if self.run and self.run["kind"] == "reset":
                return "물체 다시 배치하는 중"
            return "코드 실행 중" + ("" if self.run else " (다른 프로그램이 시킨 것)")
        if self.joints is None:
            return "로봇 상태가 들어오지 않음"
        return "심PC 연결됨 (가상 로봇)" + ("" if self.runner_ready() else ", 코드 실행기 없음")

    def _refuse(self):
        self.note.emit("보내지 않았습니다: " + ("로봇이 아직 움직이는 중" if self.idle() else self.describe()))

    # ---- 명령 ----

    def execute(self, so, expect=None):
        """so: 생성된 코드를 빌드한 파일 경로. expect: 틀 장면에서 코드를 만들 때 본 칸의 상태."""
        if not (self.can_move() and self.runner_ready()):
            return self._refuse()
        self._send(self.request, "code", so=cross_build.encode(so), **({"expect": expect} if expect else {}))
        self.note.emit("빌드한 코드(so)를 심PC 로 보냈습니다")

    def can_reset(self):
        return self.idle() and self.reset_request.get_subscription_count() > 0

    def reset(self):
        """심PC 에 물체(큐브와 구멍, 또는 틀과 원기둥)를 무작위 위치로 옮겨 달라고 한다. 로봇은 그리퍼를 열고 관찰 자세로 간다."""
        if not (self.can_move() and self.can_reset()):
            return self._refuse()
        self._send(self.reset_request, "reset")
        self.note.emit("물체를 다시 배치해 달라고 심PC 로 보냈습니다")

    def _send(self, publisher, kind, **content):
        rid = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.run = {"id": rid, "kind": kind, "sent": time.monotonic(), "accepted": False}
        publisher.publish(String(data=json.dumps({"id": rid, **content}, ensure_ascii=False)))

    def change_observe(self):
        """지금 자세를 실행기의 관찰 자세로 바꿔 달라고 보낸다. 로봇은 움직이지 않는다."""
        if not self.can_move():
            return self._refuse()
        if self.observe is None or not self.set_observe.get_subscription_count():
            self.note.emit("보내지 않았습니다: 심PC 실행기가 관찰 자세 변경을 받지 않습니다")
            return
        rid = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.setting = (rid, time.monotonic())
        self.set_observe.publish(String(data=json.dumps({"id": rid, "joints": [round(j, 2) for j in self.joints]})))

    def move_joint(self, target, speed):
        if not self.can_move():
            return self._refuse()
        height = tip_height(self.joints)
        travel = (self.scene or {}).get("limits", {}).get("travel_z", TRAVEL_Z)
        if height < travel:
            self.note.emit(f"보내지 않았습니다: 손끝이 낮아({height:.0f} mm) 물체를 칠 수 있습니다. "
                           f"조그 Z+ 로 {travel:g} mm 위까지 올린 뒤 누르세요")
            return
        distance = max(abs(a - b) for a, b in zip(target, self.joints))
        request = MoveJoint.Request(pos=[float(j) for j in target], vel=float(speed), acc=float(speed), sync_type=1)
        if self._call("move", request):
            self.move = {"target": list(target), "until": time.monotonic() + 2 * distance / speed + 10}
            self.note.emit("관찰 자세로 이동 중")

    def jog(self, axis, reference, speed):
        """speed [%], 부호가 방향. 0 이면 정지."""
        if speed == 0:
            return self._end_jog()
        if not self.can_move():
            return self._refuse()
        if not self.jog_client.server_is_ready():
            self.note.emit("보내지 않았습니다: 조그 기능이 심PC 에 없습니다")
            return
        jog = {"id": UUID(uuid=list(uuid.uuid4().bytes)), "handle": None, "released": None}
        self.jogging = jog  # 이때부터 생존 신호가 나간다
        future = self.jog_client.send_goal_async(
            JogH2r.Goal(jog_axis=axis, move_reference=reference, velocity=float(speed)), goal_uuid=jog["id"])

        def accepted(f):
            handle = None if f.exception() else f.result()
            if handle is None or not handle.accepted:
                self._jog_ended.emit(jog, "심PC 가 조그를 거부했습니다")
                return
            jog["handle"] = handle
            handle.get_result_async().add_done_callback(lambda _: self._jog_ended.emit(jog, ""))
            if jog["released"]:  # 받아들여지기 전에 이미 뗐다
                handle.cancel_goal_async()

        future.add_done_callback(accepted)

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
            jog["released"] = time.monotonic()  # 생존 신호도 멈춘다
            if jog["handle"]:
                jog["handle"].cancel_goal_async()

    def _keep_alive(self):
        """화면이 멈추면 (ticked 가 오래되면) 신호도 끊겨 로봇이 멈춘다."""
        while not self.closed:
            jog = self.jogging
            if jog and not jog["released"] and time.monotonic() - self.ticked < 0.3:
                self.keepalive.publish(jog["id"])
            time.sleep(KEEPALIVE)

    def stop(self, quiet=False):
        """실행 중인 코드와 로봇 이동을 모두 멈춘다. 상태를 가리지 않고 보낸다.
        quiet: 정지한 이유를 따로 알릴 때. "정지했습니다" 가 그 안내를 덮지 않게 한다."""
        self.quiet = quiet
        self._end_jog()
        self.gripping = None
        # 실행기는 일하는 중이면 id 와 상관없이 멈추고, 쉬는 중이면 무시한다
        self.halt.publish(String(data=json.dumps({"id": self.run["id"] if self.run else ""})))
        self.move = None
        if self._call("stop", MoveStop.Request(stop_mode=STOP_MODE)) and not quiet:
            self.note.emit("정지를 보냈습니다")

    def close(self):
        """창을 닫을 때. 내가 움직이게 한 것이 있으면 멈추고 응답을 잠시 기다린다."""
        if self.run or self.move or self.jogging:
            self.stop()
            until = time.monotonic() + 1.5
            while self.stop_future and not self.stop_future.done() and time.monotonic() < until:
                time.sleep(0.02)
        self.closed = True

    def _call(self, name, request):
        client = self.services[name]
        if not client.service_is_ready():
            self.note.emit("보내지 못했습니다: 심PC 연결 안 됨")
            return False
        self.waiting[name] = time.monotonic()
        future = client.call_async(request)
        if name == "stop":
            self.stop_future = future
        future.add_done_callback(lambda f: self._replied.emit(name, f.exception() or f.result()))
        return True

    # ---- 응답 ----

    def _on_reply(self, name, reply):
        self.waiting.pop(name, None)
        ok = getattr(reply, "success", False)
        if name == "system":
            self.system = reply.robot_system if ok else None
        elif not ok:
            self.note.emit(f"심PC 가 {name} 명령을 처리하지 못했습니다: {reply}")
            if name == "move":
                self.move = None
        elif name == "stop" and not self.quiet:
            self.note.emit("정지했습니다")

    def _on_jog_ended(self, jog, problem):
        if self.jogging is jog:
            self.jogging = None
            if problem:
                self.note.emit(problem)
            elif not jog["released"]:
                self.note.emit("조그가 심PC 쪽에서 끝났습니다 (한계에 닿았거나 신호가 끊김)")

    def _on_observe(self, data):
        s = json.loads(data)
        self.observe = [float(j) for j in s["joints"]]
        if self.setting and s.get("id") == self.setting[0]:
            self.setting = None
            self.note.emit(f"심PC 가 관찰 자세를 바꾸지 않았습니다: {s['error']}" if s.get("error")
                           else "관찰 자세를 바꿨습니다. 심PC 실행기도 이 자세를 씁니다")

    def _on_status(self, data):
        s = json.loads(data)
        rid, stage, detail = s.get("id"), s.get("stage", ""), s.get("detail", "")
        if self.run and rid == self.run["id"]:
            if stage in FINAL:
                self._finish(stage, detail)
            else:
                self.run["accepted"] = True
                self.note.emit(f"심PC: {stage} {detail}")
        elif stage not in FINAL:
            self.other = (rid, time.monotonic())
        elif self.other and rid == self.other[0]:
            self.other = None

    def _finish(self, stage, detail):
        kind, self.run = self.run["kind"], None
        self.finished.emit(kind, stage, detail)

    # ---- 주기 확인 ----

    def tick(self, joints):
        """joints: 지금 관절각 [deg], 수신이 없으면 None."""
        now = self.ticked = time.monotonic()
        if joints is None or self.joints is None or max(abs(a - b) for a, b in zip(joints, self.joints)) > 0.02:
            self.changed = now
            self.joints = joints

        if not self.services["system"].service_is_ready():
            self.system = None
        elif "system" not in self.waiting and now - self.checked > (1 if self.system is None else 5):
            self.checked = now
            self._call("system", GetRobotSystem.Request())
        for name, sent in list(self.waiting.items()):
            if now - sent > REPLY_TIMEOUT:
                del self.waiting[name]
                if name == "stop":
                    self.note.emit("경고: 정지에 심PC 응답이 없습니다. 로봇이 멈췄는지 영상으로 확인하세요")

        if self.setting and now - self.setting[1] > REPLY_TIMEOUT:
            self.setting = None
            self.note.emit("관찰 자세 변경에 심PC 응답이 없습니다. 아래에 보이는 값이 지금 쓰는 자세입니다")

        if self.run:
            waited = now - self.run["sent"]
            if not self.run["accepted"] and waited > ACCEPT_TIMEOUT:
                self.stop(quiet=True)
                self._finish("no_reply", f"{ACCEPT_TIMEOUT}초 동안 응답이 없어 정지를 보냈습니다. 실행됐는지 알 수 없습니다")
            elif waited > RUN_TIMEOUT:
                self.stop(quiet=True)
                self._finish("no_reply", f"{RUN_TIMEOUT}초 안에 끝나지 않아 정지를 보냈습니다")
        if self.other and now - self.other[1] > RUN_TIMEOUT:
            self.other = None

        if self.move:
            # 명령을 거부해도 success=True 가 오므로 위치로 판단한다
            if joints and max(abs(a - b) for a, b in zip(self.move["target"], joints)) < ARRIVED:
                self.move = None
                self.note.emit("관찰 자세에 도착했습니다")
            elif now > self.move["until"]:
                self.stop(quiet=True)
                self.note.emit("관찰 자세에 도착하지 못해 정지를 보냈습니다")

        if self.gripping and not self.idle():
            self.gripping = None
        if self.gripping:
            g = self.gripping
            g["target"] = min(max(g["target"] + g["rate"] * min(now - g["at"], 0.2), 0.0), GRIPPER_CLOSED)
            g["at"] = now
            self.gripper.publish(Float64MultiArray(data=[g["target"]]))

        if self.jogging and self.jogging["released"] and now - self.jogging["released"] > 1:
            self.jogging = None
            self.stop(quiet=True)
            self.note.emit("경고: 조그를 뗐는데 심PC 의 끝남 응답이 없어 정지를 보냈습니다")
