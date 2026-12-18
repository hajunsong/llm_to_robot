"""리셋을 여러 번 보내 조건을 확인하고, 사이사이 옮긴 큐브를 옮긴 홀에 넣어 본다.

큐브 장면으로 시뮬레이션(scene:=cubes), 인식 Node 와 motion_runner(--scene cubes)가 떠 있어야 한다.
사용: python3 tests/reset_test.py [리셋 횟수] [집어 옮기기를 해 볼 횟수]
"""
import base64
import json
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[3]
EXAMPLE = (ROOT / "motion/examples/pick_red_place_blue_hole.cpp").read_text()
NAMES = ["red_cube", "green_cube", "blue_cube", "blue_hole", "yellow_hole"]
resets = int(sys.argv[1]) if len(sys.argv) > 1 else 10
picks = int(sys.argv[2]) if len(sys.argv) > 2 else 3

rclpy.init()
node = rclpy.create_node("reset_test")
scene, ends = {}, {}
node.create_subscription(String, "/motion/scene", lambda m: scene.update(json.loads(m.data)),
                         QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))


def on_status(m):
    s = json.loads(m.data)
    if s["stage"] != "running":
        ends[s["id"]] = (s["stage"], s["detail"], {**scene["objects"], **scene["places"]})


node.create_subscription(String, "/motion/status", on_status, 10)
request = node.create_publisher(String, "/motion/request", 10)
reset = node.create_publisher(String, "/motion/reset", 10)
while not (request.get_subscription_count() and reset.get_subscription_count() and scene):
    rclpy.spin_once(node, timeout_sec=0.1)


def call(pub, **body):
    id = f"reset_test_{time.time():.3f}"
    t = time.time()
    pub.publish(String(data=json.dumps({"id": id, **body})))
    while id not in ends and time.time() < t + 120:
        rclpy.spin_once(node, timeout_sec=0.1)
    return (*ends.get(id, ("회신 없음", "", {})), time.time() - t)


def build(source):
    """C++ 코드를 이 PC 에서 빌드해 base64 로 돌려준다."""
    with tempfile.TemporaryDirectory() as d:
        cpp = Path(d) / "motion.cpp"
        cpp.write_text(source)
        script = Path(__file__).resolve().parents[1] / "build_motion.sh"
        so = subprocess.run([script, cpp, d], check=True, stdout=subprocess.PIPE, text=True).stdout.strip()
        return base64.b64encode(Path(so).read_bytes()).decode()


def spin(seconds):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)


fails, errors = 0, []
for i in range(resets):
    stage, detail, seen, took = call(reset)
    where = {n: (int(x), int(y)) for n, x, y in re.findall(r"(\w+) \((-?\d+), (-?\d+)\)", detail)}
    ok = stage == "done" and sorted(where) == sorted(NAMES) == sorted(seen)  # done 을 받은 때의 /motion/scene
    for a in where if ok else ():
        half = 60 if "hole" in a else 20
        x, y = where[a]
        ok &= 350 <= x - half and x + half <= 950 and abs(y) + half <= 450 and 300 <= x <= 900
        errors.append(np.hypot(seen[a][0] - x, seen[a][1] - y))
        for b in where:
            if a != b:
                gap = max(abs(x - where[b][0]), abs(y - where[b][1]))
                ok &= gap >= (150 if "hole" in a + b else 110)
    fails += not ok
    print("PASS" if ok else "FAIL", f"리셋 {i + 1}: {stage} {took:.1f}s {detail}", flush=True)
    if i < picks and ok:
        cube, hole = NAMES[i % 3], NAMES[3 + i % 2]
        before = dict(seen)
        stage, detail, _, took = call(request, so=build(EXAMPLE.replace("red_cube", cube).replace("blue_hole", hole)))
        spin(5)
        now = {**scene["objects"], **scene["places"]}
        inside = cube in now and hole in now and max(abs(now[cube][k] - now[hole][k]) for k in (0, 1)) < 20
        moved = max((np.hypot(now[n][0] - before[n][0], now[n][1] - before[n][1]) for n in now if n != cube), default=99)
        good = stage == "done" and inside and len(now) == 5 and moved < 3
        fails += not good
        print("PASS" if good else "FAIL", f"  {cube} → {hole}: {stage} {took:.1f}s {detail}, 홀 안 {inside}, "
              f"나머지가 움직인 거리 최대 {moved:.1f} mm", flush=True)
print(f"놓은 자리와 /motion/scene 의 차이 최대 {max(errors, default=0):.1f} mm, 실패 {fails}")
sys.exit(fails > 0)
