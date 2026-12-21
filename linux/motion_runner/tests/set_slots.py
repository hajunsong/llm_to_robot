"""틀 장면에서 시뮬레이션의 틀을 처음 자리에 놓고, 원기둥을 지정한 칸에 놓는다. 평가 과제의 start 상태를 만드는 시험 도구.

상태는 eval/tasks_frames.yaml 과 같이 "A B C" 순서로 틀마다 왼쪽·오른쪽 칸: b 파란 물체, w 흰 물체, - 빈 칸.
물체는 색마다 하나뿐이라 "bw b- --" 처럼 같은 색이 둘인 상태와 "??"(마커가 안 보이는 틀)는 만들 수 없다.
상태에 없는 물체는 테이블 밖 바닥에 둔다.

사용: python3 tests/set_slots.py "bw -- --"     한 번 놓고 끝난다
      python3 tests/set_slots.py --listen       /test/set_slots {"id", "state"} 를 받아 놓고 /test/set_slots_done {"id", "ok", "detail"} 로 답한다.
                                                "state" 대신 "slots": {"A": {"left": "blue", "right": null}, ...} 로 줘도 된다
로봇이 관찰 자세에서 쉬는 중일 때만 쓴다. 놓은 뒤 /motion/scene 이 그 상태가 될 때까지 기다렸다가 답한다.
"""
import json
import math
import sys
import time
from pathlib import Path

import rclpy
import yaml
from mujoco_ros2_control_msgs.msg import FreeJointState
from mujoco_ros2_control_msgs.srv import SetFreeJointState
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

CONFIG = yaml.safe_load((Path(__file__).resolve().parents[2] / "config/frames.yaml").read_text())
BODY = {"b": "blue_cylinder", "w": "white_cylinder"}
COLOR = {"b": "blue", "w": "white", "-": None}
AWAY = {"b": (-600, -600), "w": (-600, -700)}
TABLE_Z = 50.0  # 테이블 윗면 [mm]. sim/scenes/table_frames.xml


def layout(state: str) -> tuple:
    """상태 → (옮길 물체 {이름: (x, y, z, yaw)} [mm, deg], /motion/scene 에 나와야 하는 칸의 상태)"""
    parts = state.split()
    if len(parts) != 3 or any(len(p) != 2 or set(p) - set("bw-") for p in parts):
        raise ValueError(f"만들 수 없는 상태: {state!r}")
    if any(state.count(c) > 1 for c in "bw"):
        raise ValueError(f"같은 색 물체가 둘인 상태는 만들 수 없음: {state!r}")
    poses, want = {}, {}
    half = CONFIG["object"]["height"] / 2
    for name, part in zip("ABC", parts):
        x, y, yaw = CONFIG["start"]["frames"][name]
        poses[f"frame_{name}"] = (x, y, TABLE_Z, yaw)
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        want[name] = {}
        for side, letter in zip(("left", "right"), part):
            want[name][side] = COLOR[letter]
            if letter != "-":
                u, v = CONFIG["slots"][side]
                poses[BODY[letter]] = (x + c * u - s * v, y + s * u + c * v, TABLE_Z + half + 0.2, 0)
    for letter, body in BODY.items():
        if body not in poses:
            poses[body] = (*AWAY[letter], half + 0.2, 0)
    return poses, want


class Setter:
    def __init__(self, node):
        self.node, self.scene = node, {}
        self.client = node.create_client(SetFreeJointState, "/dsr01/mj/mujoco_ros2_control_node/set_free_joint_state")
        node.create_subscription(String, "/motion/scene", lambda m: self.scene.update(json.loads(m.data)),
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def slots(self) -> dict:
        return {name: dict(f["slots"]) for name, f in self.scene.get("frames", {}).items()}

    def set(self, state: str) -> tuple:
        try:
            poses, want = layout(state)
        except ValueError as e:
            return False, str(e)
        request = SetFreeJointState.Request()
        for name, (x, y, z, yaw) in poses.items():
            s = FreeJointState(name=name)
            s.pose.header.frame_id = "world"
            s.pose.pose.position.x, s.pose.pose.position.y, s.pose.pose.position.z = x / 1000, y / 1000, z / 1000
            s.pose.pose.orientation.z, s.pose.pose.orientation.w = math.sin(math.radians(yaw) / 2), math.cos(math.radians(yaw) / 2)
            request.free_joints.append(s)
        if not self.client.wait_for_service(10):
            return False, "시뮬레이션이 떠 있지 않음"
        for _ in range(5):  # 응답이 사라지는 일이 있어 다시 보낸다. 여러 번 보내도 결과는 같다
            future = self.client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=3)
            if future.done():
                break
        else:
            return False, "응답 없음"
        if not future.result().success:
            return False, future.result().message
        end, same = time.time() + 15, None
        while time.time() < end:  # 물체가 가라앉고 실행기가 새 장면을 낼 때까지. 1초 동안 그대로여야 한다
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if self.slots() != want or self.scene.get("missing"):
                same = None
            elif same is None:
                same = time.time()
            elif time.time() - same > 1:
                return True, state
        return False, f"놓았지만 /motion/scene 이 그 상태가 아님: {self.slots()} {self.scene.get('missing')}"


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("set_slots")
    setter = Setter(node)
    if sys.argv[1:] != ["--listen"]:
        ok, detail = setter.set(sys.argv[1])
        print("놓음:" if ok else "실패:", detail)
        sys.exit(not ok)
    todo = []
    done = node.create_publisher(String, "/test/set_slots_done", 10)
    node.create_subscription(String, "/test/set_slots", lambda m: todo.append(json.loads(m.data)), 10)
    print("받는 중: /test/set_slots", flush=True)
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        while todo:
            ask = todo.pop(0)
            state = ask.get("state", "")
            if "slots" in ask:  # expect 와 같은 모양: {"A": {"left": "blue", "right": None}, ...}. 적지 않은 틀은 빈 것으로 본다
                letter = {"blue": "b", "white": "w", None: "-"}
                state = " ".join("".join(letter.get(ask["slots"].get(n, {}).get(s), "?") for s in ("left", "right")) for n in "ABC")
            ok, detail = setter.set(state)
            print(ask.get("id"), "놓음:" if ok else "실패:", detail, flush=True)
            done.publish(String(data=json.dumps({"id": ask.get("id"), "ok": ok, "detail": detail}, ensure_ascii=False)))
