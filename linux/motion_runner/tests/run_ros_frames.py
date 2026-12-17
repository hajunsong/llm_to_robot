"""가짜 로봇과 가짜 인식 결과로 틀 장면의 약속을 확인한다. 시뮬레이션은 필요 없다.

/motion/scene 의 형식, expect 비교, 두 카메라 비교, 쓸 수 없는 틀. 다른 실행기와 섞이지 않게 ROS_DOMAIN_ID 77 을 쓴다.
"""
import base64
import copy
import json
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

os.environ["ROS_DOMAIN_ID"] = "77"
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
import yaml  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import String  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
CONFIG = yaml.safe_load((ROOT / "config/runner.yaml").read_text())
FIXED = CONFIG["frames"]["fixed_camera"]
OBSERVE = np.radians(CONFIG["frames"]["observe_joints"])
TMP = Path(tempfile.mkdtemp())
END = {"done", "failed", "busy"}

# 베이스 기준의 틀: x, y, 방향, 칸. 인식 Node 대신 이것을 카메라 기준으로 바꿔 보낸다
TRUTH = {"A": (620, -230, 90, {"left": "blue", "right": "white"}), "B": (610, 5, 80, {"left": None, "right": None}),
         "C": (620, 230, 100, {"left": None, "right": "unknown"})}


def wrist_camera():
    """관찰 자세의 손목 카메라 (회전, 위치). 실행기와 따로, 두산 m1013.xml 의 링크로 계산한다."""
    links = [((0, 0, 152.5), np.eye(3)), ((0, 34.5, 0), [[0, 1, 0], [0, 0, 1], [1, 0, 0]]),
             ((620, 0, 0), [[0, -1, 0], [1, 0, 0], [0, 0, 1]]), ((0, -559, 0), [[1, 0, 0], [0, 0, -1], [0, 1, 0]]),
             ((0, 0, 0), [[1, 0, 0], [0, 0, 1], [0, -1, 0]])]
    r, p = np.eye(3), np.zeros(3)
    for (t, turn), q in zip(links, OBSERVE):
        c, s = np.cos(q), np.sin(q)
        p = p + r @ np.array(t)
        r = r @ np.array(turn) @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    axes = np.array([[0, 0, -1], [1, 0, 0], [0, -1, 0]]).T  # 영상의 오른쪽, 아래, 앞 (link_5 기준)
    return r @ axes, p + r @ np.array(CONFIG["perception"]["camera_in_link5"])


right, down = np.array(FIXED["right"], float), np.array(FIXED["down"], float)
CAMERAS = {"wrist": wrist_camera(), "fixed": (np.stack([right, down, np.cross(right, down)], axis=1), np.array(FIXED["position"], float))}

runner = subprocess.Popen([ROOT / "build/motion_runner", "--robot", "fake", "--scene", "frames", "--fake-move-time", "0.05",
                           "--observe-file", TMP / "observe.json"], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
rclpy.init()
node = rclpy.create_node("test_frames")
scene, got = [], []
node.create_subscription(String, "/motion/scene", lambda m: scene.append(json.loads(m.data)),
                         QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
node.create_subscription(String, "/motion/status", lambda m: got.append(json.loads(m.data)), 10)
request = node.create_publisher(String, "/motion/request", 10)
reset = node.create_publisher(String, "/motion/reset", 10)
joints = node.create_publisher(JointState, CONFIG["perception"]["joint_topic"], 10)
seen = node.create_publisher(String, "/perception/frames", 10)
view = {"wrist": (copy.deepcopy(TRUTH), {}), "fixed": (copy.deepcopy(TRUTH), {})}
fails, ticks = 0, [0]


def tick():
    ticks[0] += 1
    m = JointState(name=[f"joint_{i}" for i in range(1, 7)], position=list(map(float, OBSERVE)))
    m.header.stamp = node.get_clock().now().to_msg()
    joints.publish(m)
    if ticks[0] % 10:
        return
    for name, (r, p) in CAMERAS.items():
        frames, missing = view[name]
        out = {}
        for f, (x, y, yaw, slots) in frames.items():
            a = np.radians(yaw)
            out[f] = {"origin": (r.T @ (np.array([x, y, 50]) - p)).tolist(), "x": (r.T @ [np.cos(a), np.sin(a), 0]).tolist(),
                      "slots": slots, "centers": {s: [-43 if s == "left" else 43, 31.5] for s, c in slots.items() if c}}
        seen.publish(String(data=json.dumps({"stamp": m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, "camera": name,
                                             "frames": out, "missing": missing})))


node.create_timer(0.01, tick)


def spin(seconds, until=lambda: False):
    end = time.time() + seconds
    while time.time() < end and not until():
        rclpy.spin_once(node, timeout_sec=0.05)


def check(title, ok, info=""):
    global fails
    fails += not ok
    print("PASS" if ok else "FAIL", title, "|", info)


def send(id, pub=request, **body):
    pub.publish(String(data=json.dumps({"id": id, **body})))
    spin(25, lambda: any(m["id"] == id and m["stage"] in END for m in got))
    return next((m for m in got if m["id"] == id and m["stage"] in END), {"stage": "없음", "detail": ""})


def build(code):
    cpp = TMP / "motion.cpp"
    cpp.write_text('#include "motion.h"\n#include <cmath>\nvoid motion(Robot& robot, Gripper& gripper, Cam& cam) {\n' + code + "\n}\n")
    out = subprocess.run([ROOT / "build_motion.sh", cpp, TMP], check=True, capture_output=True, text=True)
    return base64.b64encode(Path(out.stdout.strip()).read_bytes()).decode()


spin(15, lambda: scene and scene[-1]["frames"] and request.get_subscription_count() and reset.get_subscription_count())
s = scene[-1]
check("장면 형식", s["kind"] == "frames" and s["objects"] == {} and s["missing"] == {} and s["limits"]["travel_z"] == 160
      and s["limits"]["home"] == [0, 0, 90, 0, 90, 0]
      and {n: (f["color"], f["slots"]) for n, f in s["frames"].items()}
      == {"A": ("blue", TRUTH["A"][3]), "B": ("red", TRUTH["B"][3]), "C": ("green", TRUTH["C"][3])}, s["frames"])


def place(frame, slot):
    x, y, yaw, _ = TRUTH[frame]
    c, si = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    u, v = -43 if slot == "left" else 43, 31.5
    return np.array([x + c * u - si * v, y + si * u + c * v, yaw - 90])


error = max(np.abs(np.array(s["places"][f"{f}_{t}"])[[0, 1, 3]] - place(f, t)).max() for f in TRUTH for t in ("left", "right"))
check("칸 좌표와 회전각", len(s["places"]) == 6 and error < 0.02, f"차이 최대 {error:.3f}, B_left {s['places']['B_left']}")

x, y, yaw = place("B", "left")
GOOD = build(f"""    posx p = cam.locate("B_left");
    if (std::abs(p.x - {x}) > 0.02 || std::abs(p.y - {y}) > 0.02 || std::abs(p.a - {yaw}) > 0.02 || p.b != 180 || p.c != 0)
        throw std::runtime_error("locate 가 다름");
    robot.movel(posx(p.x, p.y, p.z + 100, p.a, 180, 0), 100, 100);
    robot.movel(p, 50, 50);""")
expect = {n: t[3] for n, t in TRUTH.items()}
check("회전각이 있는 locate 와 movel", send("f1", so=GOOD)["stage"] == "done", send("f1", so=GOOD)["detail"])
check("expect 가 같음", send("f2", so=GOOD, expect=expect)["stage"] == "done")
for i, (title, value, want) in enumerate([
    ("물체가 없어짐", {"A": {"left": "blue", "right": "white"}, "B": {"left": "blue", "right": None}}, "B_left (그때 blue, 지금 빈 칸)"),
    ("색이 다름", {"A": {"left": "white"}}, "A_left"), ("없는 틀", {"D": {"left": None}}, "D 틀"),
    ("형식: 배열", ["A"], "형식"), ("형식: 숫자", {"A": {"left": 1}}, "형식"),
]):
    r = send(f"e{i}", so=GOOD, expect=value)
    check(f"expect 거부: {title}", r["stage"] == "failed" and want in r["detail"], r["detail"])

view["fixed"][0]["B"] = (615, 5, 80, TRUTH["B"][3])
spin(1)
r = send("c1", so=GOOD)
check("두 카메라의 위치가 다름", r["stage"] == "failed" and "mm 다름" in r["detail"], r["detail"])
view["fixed"][0]["B"] = (610, 5, 80, {"left": "blue", "right": None})
spin(1)
r = send("c2", so=GOOD)
check("두 카메라의 칸 상태가 다름", r["stage"] == "failed" and "B_left" in r["detail"], r["detail"])
del view["fixed"][0]["B"]
spin(1)
check("고정 카메라에만 안 보이는 틀은 쓴다", send("c3", so=GOOD)["stage"] == "done")
view["fixed"] = (copy.deepcopy(TRUTH), {})

del view["wrist"][0]["B"]
view["wrist"][1]["B"] = "마커 2개만 보임"
spin(5, lambda: "B" in scene[-1]["missing"])
s = scene[-1]
check("못 쓰는 틀은 빠지고 이유가 나옴", s["missing"] == {"B": "마커 2개만 보임"} and "B" not in s["frames"]
      and sorted(s["places"]) == ["A_left", "A_right", "C_left", "C_right"], s["missing"])
r = send("m1", so=GOOD)
check("못 쓰는 틀의 locate", r["stage"] == "failed" and "찾을 수 없음: B_left" in r["detail"], r["detail"])
r = send("m2", so=GOOD, expect=expect)
check("못 쓰는 틀과 expect", r["stage"] == "failed" and "마커 2개만 보임" in r["detail"], r["detail"])
view["wrist"] = (copy.deepcopy(TRUTH), {})
r = send("r1", pub=reset)
check("가짜 로봇에서 리셋 거부", r["stage"] == "failed", r["detail"])
check("실행기가 살아 있음", runner.poll() is None)

runner.terminate()
runner.wait(10)
rclpy.shutdown()
print("실패", fails)
sys.exit(fails > 0)
