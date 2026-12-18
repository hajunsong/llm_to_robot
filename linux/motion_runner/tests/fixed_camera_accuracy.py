"""큐브 장면에서 고정 카메라로 잰 큐브·홀의 위치를 실제 위치, 손목 카메라 값(/motion/scene)과 비교한다.

큐브와 홀을 리셋과 같은 범위에서 무작위로 옮겨 가며 잰다. 고정 카메라 영상은 여기서 직접 받아 인식한다.
큐브 장면으로 시뮬레이션(scene:=cubes), 인식 Node 와 motion_runner(--scene cubes)가 떠 있고 로봇이 관찰 자세에 있어야 한다.
사용: python3 tests/fixed_camera_accuracy.py [배치 수] [영상을 저장할 폴더]
"""
import json
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from place_objects import place
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "perception"))
from detect import detect  # noqa: E402
from perception_node import CameraInput, depth_mm, rgb_image  # noqa: E402

runner = yaml.safe_load((ROOT / "motion_runner/config/runner.yaml").read_text())
cam = runner["frames"]["fixed_camera"]
right, down = np.array(cam["right"], float), np.array(cam["down"], float)
right, down = right / np.linalg.norm(right), down / np.linalg.norm(down)
ROTATION = np.stack([right, down, np.cross(right, down)], axis=1)  # 카메라 광학 좌표계 → 베이스
POSITION = np.array(cam["position"], float)
reset = runner["reset"]
TOP = reset["table_z"] + reset["item_height"]  # 큐브와 홀의 윗면 높이 [mm]
TIP = runner["perception"]["tip_above_top"]    # /motion/scene 은 손끝 높이라서 윗면 높이로 되돌린다

rng = np.random.default_rng(int(time.time()))
rclpy.init()
node = rclpy.create_node("fixed_camera_accuracy")
scene = {}
node.create_subscription(String, "/motion/scene", lambda m: scene.update(json.loads(m.data)),
                         QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
fixed = CameraInput(node, "fixed")


def spin(seconds):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def layout():
    """리셋과 같은 조건의 자리: 테이블 안, 큐브끼리 cube_gap, 홀이 끼면 hole_gap 이상 (x 나 y 한쪽만)."""
    while True:
        spots = {}
        for name, item in reset["items"].items():
            edge = item["size"] / 2 + reset["table_margin"]
            for _ in range(200):
                p = np.array([rng.uniform(reset["table_x"][0] + edge, reset["table_x"][1] - edge),
                              rng.uniform(reset["table_y"][0] + edge, reset["table_y"][1] - edge)])
                if all(np.abs(p - q).max() >= (reset["hole_gap"] if "hole" in name + other else reset["cube_gap"])
                       for other, q in spots.items()):
                    spots[name] = p
                    break
        if len(spots) == len(reset["items"]):
            return spots


def see_fixed():
    """고정 카메라로 본 이름 → 윗면 중심 (베이스 기준, mm). 같은 이름이 둘 이상이면 뺀다."""
    fixed.last = None
    fixed.color.clear()
    fixed.depth.clear()
    images = None
    for _ in range(100):
        spin(0.1)
        if (images := fixed.take()) is not None:
            break
    if images is None:
        sys.exit("고정 카메라 영상이 오지 않음")
    rgb = rgb_image(images[0])
    found = detect(rgb, depth_mm(images[1]), fixed.k)
    return {n: POSITION + ROTATION @ np.array(p[0]) for n, p in found.items() if len(p) == 1}, \
           sorted(n for n, p in found.items() if len(p) > 1), rgb


count = int(sys.argv[1]) if len(sys.argv) > 1 else 20
out = Path(sys.argv[2]) if len(sys.argv) > 2 else None
spin(2)
rows = []  # (이름, 실제 x y z, 고정 x y z 또는 None, 손목 x y z 또는 None)
doubles, extra = [], []
for i in range(count):
    where = layout()
    place(node, {n: tuple(float(v) for v in p) for n, p in where.items()})
    spin(3)  # 물체가 가라앉고 실행기가 새 /motion/scene 을 낼 때까지
    seen, double, rgb = see_fixed()
    doubles += double
    extra += [n for n in seen if n not in where]
    wrist = {**scene.get("objects", {}), **scene.get("places", {})}
    for name, p in where.items():
        w = wrist.get(name)
        if w is not None:
            w = np.array(w[:3]) - [0, 0, TIP["hole" if "hole" in name else "cube"]]
        rows.append((name, np.array([*p, TOP]), seen.get(name), w))
    line = ", ".join(f"{n} ({p[0]:.0f}, {p[1]:.0f}){'' if n in seen else ' 고정X'}{'' if n in wrist else ' 손목X'}"
                     for n, p in where.items())
    print(f"배치 {i + 1}: {line}")
    if out:
        import cv2
        out.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out / f"fixed_{i + 1:02d}.png"), rgb[..., ::-1])
place(node, {})


def report(title, pairs):
    """pairs: (이름, 차이 벡터) 목록"""
    print(f"\n== {title}")
    for kind in ("cube", "hole"):
        d = np.array([v for n, v in pairs if kind in n])
        if not len(d):
            print(f"  {kind}: 없음")
            continue
        xy = np.hypot(d[:, 0], d[:, 1])
        print(f"  {kind} {len(d)}개: 수평 거리 중앙 {np.median(xy):.2f}, 90% {np.percentile(xy, 90):.2f}, 최대 {xy.max():.2f} mm | "
              f"x 평균 {d[:, 0].mean():+.2f} (최대 {np.abs(d[:, 0]).max():.2f}), y 평균 {d[:, 1].mean():+.2f} "
              f"(최대 {np.abs(d[:, 1]).max():.2f}), z 평균 {d[:, 2].mean():+.2f} (최대 {np.abs(d[:, 2]).max():.2f})")


report("고정 카메라 - 실제", [(n, f - t) for n, t, f, w in rows if f is not None])
report("손목 카메라 - 실제", [(n, w - t) for n, t, f, w in rows if w is not None])
report("고정 카메라 - 손목 카메라", [(n, f - w) for n, t, f, w in rows if f is not None and w is not None])
print("\n== 보인 수")
for kind in ("cube", "hole"):
    k = [(t, f, w) for n, t, f, w in rows if kind in n]
    print(f"  {kind}: 전체 {len(k)}, 고정 {sum(f is not None for t, f, w in k)}, 손목 {sum(w is not None for t, f, w in k)}, "
          f"둘 다 {sum(f is not None and w is not None for t, f, w in k)}")
    missed = sorted((int(t[0]), int(t[1])) for t, f, w in k if f is None)
    print(f"    고정 카메라가 못 본 자리 (x, y): {missed}")
print(f"  같은 이름이 둘 이상으로 보인 것: {doubles or '없음'}, 없는 이름: {extra or '없음'}")
rclpy.shutdown()
