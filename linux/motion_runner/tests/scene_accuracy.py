"""큐브를 무작위로 옮기며 /motion/scene 의 좌표를 실제 위치와 비교한다.

큐브 장면으로 시뮬레이션(scene:=cubes), 인식 Node 와 motion_runner(--scene cubes)가 떠 있고 로봇이 관찰 자세에 있어야 한다.
사용: python3 tests/scene_accuracy.py [배치 수]
"""
import json
import sys
import time

import numpy as np
import rclpy
from place_objects import place
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

FIXED = {"blue_hole": (550, 220, 115), "yellow_hole": (750, 220, 115)}
rng = np.random.default_rng(1)
rclpy.init()
node = rclpy.create_node("scene_accuracy")
scene = {}
node.create_subscription(String, "/motion/scene", lambda m: scene.update(json.loads(m.data)),
                         QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))


def layout():
    """테이블 위에서 홀, 서로와 겹치지 않는 큐브 자리 3개."""
    spots = []
    while len(spots) < 3:
        p = np.array([rng.uniform(380, 900), rng.uniform(-400, 400)])
        if all(np.abs(p - q[:2]).max() > 100 for q in FIXED.values()) and all(np.linalg.norm(p - q) > 80 for q in spots):
            spots.append(p)
    return dict(zip(("red_cube", "green_cube", "blue_cube"), [tuple(p) for p in spots]))


errors, seen, missed, wrong = [], [], [], 0
for i in range(int(sys.argv[1]) if len(sys.argv) > 1 else 20):
    where = layout()
    place(node, where)
    end = time.time() + 3
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    truth = {**{n: (*p, 62) for n, p in where.items()}, **FIXED}
    got = {**scene["objects"], **scene["places"]}
    wrong += len(set(got) - set(truth))
    for name, t in truth.items():
        if name in got:
            errors.append(np.array(got[name]) - t)
            if name in where:
                seen.append(t[:2])
        elif name in where:
            missed.append(t[:2])
e = np.array(errors)
print(f"찾은 것 {len(e)}개, 큐브 {len(seen)}/{len(seen) + len(missed)}개, 없는 이름 {wrong}개")
print("최대 오차 x, y, z [mm]:", np.abs(e).max(axis=0).round(2), " 평균:", e.mean(axis=0).round(2))
print("찾은 큐브의 x 범위", np.round([min(p[0] for p in seen), max(p[0] for p in seen)]), "y 범위",
      np.round([min(p[1] for p in seen), max(p[1] for p in seen)]))
print("못 찾은 큐브 자리:", [tuple(int(v) for v in p) for p in sorted(missed)])
place(node, {})
