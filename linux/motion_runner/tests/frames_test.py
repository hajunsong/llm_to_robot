"""틀 장면 시험: 리셋하고, 물체가 든 틀을 비워 다른 틀로 옮긴 뒤, 카메라로 본 칸의 상태를 확인한다.

시뮬레이션(scene:=frames), 인식 Node 와 실행기(--scene frames)가 떠 있어야 한다.
사용: python3 tests/frames_test.py [리셋 횟수] [리셋마다 옮기는 횟수]
옮기는 방향은 여섯 방향을 차례로 돌고, 보낼 물체나 빈 칸이 없으면 다음 방향으로 넘어간다.
"""
import base64
import json
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[1]
CONFIG = yaml.safe_load((ROOT.parent / "config/frames.yaml").read_text())
DIRECTIONS = ["AB", "BC", "CA", "BA", "CB", "AC"]
MOVE = """
    from = cam.locate("%s"); to = cam.locate("%s");
    from_up = posx(from.x, from.y, from.z + 100, from.a, 180, 0);
    to_up = posx(to.x, to.y, to.z + 100, to.a, 180, 0);
    robot.movel(from_up, 150, 150);
    robot.movel(from, 50, 50);
    gripper.close();
    robot.movel(from_up, 50, 50);
    robot.movel(to_up, 150, 150);
    robot.movel(to, 50, 50);
    gripper.open();
    robot.movel(to_up, 50, 50);
"""

rclpy.init()
node = rclpy.create_node("frames_test")
scene, seen, ends = {}, {}, {}


def on_scene(m):
    scene.clear()
    scene.update(json.loads(m.data))


def on_status(m):
    s = json.loads(m.data)
    if s["stage"] != "running":
        ends[s["id"]] = (s["stage"], s["detail"])


def on_seen(m):
    s = json.loads(m.data)
    seen[s["camera"]] = s


node.create_subscription(String, "/motion/scene", on_scene, QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
node.create_subscription(String, "/motion/status", on_status, 10)
node.create_subscription(String, "/perception/frames", on_seen, 10)
request = node.create_publisher(String, "/motion/request", 10)
reset = node.create_publisher(String, "/motion/reset", 10)
while not (request.get_subscription_count() and reset.get_subscription_count() and scene):
    rclpy.spin_once(node, timeout_sec=0.1)


def call(pub, **body):
    id = f"frames_test_{time.time():.3f}"
    t = time.time()
    pub.publish(String(data=json.dumps({"id": id, **body})))
    while id not in ends and time.time() < t + 200:
        rclpy.spin_once(node, timeout_sec=0.1)
    return (*ends.get(id, ("회신 없음", "")), time.time() - t)


def build(moves):
    body = "".join(MOVE % m for m in moves)
    source = ('#include "motion.h"\nvoid motion(Robot& robot, Gripper& gripper, Cam& cam) {\n    posj home(0, 0, 90, 0, 90, 0);\n'
              f"    posx from, to, from_up, to_up;\n    robot.movej(home, 60, 60);\n    gripper.open();\n{body}    robot.movej(home, 60, 60);\n}}\n")
    with tempfile.TemporaryDirectory() as d:
        cpp = Path(d) / "motion.cpp"
        cpp.write_text(source)
        so = subprocess.run([ROOT / "build_motion.sh", cpp, d], check=True, stdout=subprocess.PIPE, text=True).stdout.strip()
        return base64.b64encode(Path(so).read_bytes()).decode()


def spin(seconds):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)


def slots():
    return {name: dict(f["slots"]) for name, f in scene["frames"].items()}


if __name__ == "__main__":
    resets = int(sys.argv[1]) if len(sys.argv) > 1 else 3
    rounds = int(sys.argv[2]) if len(sys.argv) > 2 else 2
    fails, turn, off = 0, 0, []
    for i in range(resets):
        stage, detail, took = call(reset)
        ok = stage == "done" and len(scene["frames"]) == 3
        fails += not ok
        print("PASS" if ok else "FAIL", f"리셋 {i + 1}: {stage} {took:.1f}s {detail}", flush=True)
        for _ in range(rounds if ok else 0):
            now = slots()
            for _ in DIRECTIONS:
                a, b = DIRECTIONS[turn % 6]
                turn += 1
                full = [s for s in ("left", "right") if now[a][s]]
                empty = [s for s in ("left", "right") if not now[b][s]]
                if full and len(full) <= len(empty):
                    break
            moves = [(f"{a}_{s}", f"{b}_{t}") for s, t in zip(full, empty)]
            want = {f: dict(s) for f, s in now.items()}
            for s, t in zip(full, empty):
                want[a][s], want[b][t] = None, now[a][s]
            stage, detail, took = call(request, so=build(moves), expect=now)
            spin(3)
            good = stage == "done" and slots() == want
            fails += not good
            away = []
            for s, t in zip(full, empty):
                c = seen.get("wrist", {}).get("frames", {}).get(b, {}).get("centers", {}).get(t)
                away.append(np.round(np.subtract(c, CONFIG["slots"][t]), 1).tolist() if c else None)
            off += [a for a in away if a]
            print("PASS" if good else "FAIL", f"  {a} -> {b} {moves}: {stage} {took:.1f}s {detail}, 칸 중심에서 벗어난 거리 {away}"
                  + ("" if good else f"\n       지금 {slots()} {scene['missing']}"), flush=True)
            if not good:
                break
    print(f"실패 {fails}, 놓은 자리가 칸 중심에서 벗어난 거리 최대 {max((float(np.hypot(*o)) for o in off), default=0):.1f} mm")
    sys.exit(fails > 0)
