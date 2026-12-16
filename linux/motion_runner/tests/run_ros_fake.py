"""가짜 로봇으로 /motion/* 토픽 약속을 확인한다. 시뮬레이션은 필요 없다.

다른 실행기와 섞이지 않게 ROS_DOMAIN_ID 77 을 쓴다.
"""
import base64
import json
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

os.environ["ROS_DOMAIN_ID"] = "77"
import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from std_msgs.msg import String  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
MOTION = ROOT.parents[1] / "motion"
GOOD = (MOTION / "examples/pick_red_place_blue_hole.cpp").read_text()
H = '#include "motion.h"\n'
END = {"build_failed", "done", "failed", "busy"}

OBSERVE_FILE = Path(tempfile.mkdtemp()) / "observe.json"
DEFAULT = [0, -22, 66, 0, 114, 90]


def start_runner():
    return subprocess.Popen([ROOT / "build/motion_runner", "--robot", "fake", "--scene", "fixed", "--fake-move-time",
                             "0.3", "--idle-timeout", "2", "--observe-file", OBSERVE_FILE],
                            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL)


runner = start_runner()
rclpy.init()
node = Node("test_client")
scene, got, observe = [], [], []
node.create_subscription(String, "/motion/scene", lambda m: scene.append(json.loads(m.data)),
                         QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
node.create_subscription(String, "/motion/observe", lambda m: observe.append(json.loads(m.data)),
                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
set_observe = node.create_publisher(String, "/motion/set_observe", 10)
node.create_subscription(String, "/motion/status", lambda m: got.append(json.loads(m.data)), 10)
request = node.create_publisher(String, "/motion/request", 10)
stop = node.create_publisher(String, "/motion/stop", 10)
fails = 0


def spin(seconds, until=lambda: False):
    end = time.time() + seconds
    while time.time() < end and not until():
        rclpy.spin_once(node, timeout_sec=0.05)


def send(id, source):
    request.publish(String(data=json.dumps({"id": id, "source": source}, ensure_ascii=False)))


def stages(id):
    return [m["stage"] for m in got if m["id"] == id]


def finish(id, seconds=20):
    spin(seconds, lambda: END & set(stages(id)))
    return next((m for m in got if m["id"] == id and m["stage"] in END), {"stage": "없음", "detail": ""})


def check(title, ok, info=""):
    global fails
    fails += not ok
    print("PASS" if ok else "FAIL", title, "|", info)


spin(10, lambda: scene and request.get_subscription_count() and stop.get_subscription_count())
check("scene", bool(scene) and scene[0]["places"]["blue_hole"] == [550, 220, 115]
      and scene[0]["objects"]["red_cube"] == [550, -200, 62] and scene[0]["limits"]["travel_z"] == 110, scene[:1])

send("a1", GOOD)
send("a1", GOOD)  # 같은 요청 두 번
spin(1.5)
send("a2", GOOD)  # 실행 중에 온 다른 요청
check("busy", finish("a2")["stage"] == "busy", finish("a2"))
end = finish("a1")
spin(1)
check("정상, 같은 id 는 한 번만", stages("a1") == ["running", "done"], stages("a1"))

send("b1", H + "void motion(Robot& robot, Gripper& gripper, Cam& cam) { robot.fly(); }")
end = finish("b1")
check("빌드 오류", stages("b1") == ["build_failed"] and "fly" in end["detail"], end["detail"][:150])
send("b2", H + '#include "/etc/passwd"\nvoid motion(Robot& robot, Gripper& gripper, Cam& cam) {}')
check("코드 검사", finish("b2")["stage"] == "build_failed", finish("b2")["detail"])
send("b3", H + "template<int N> struct A { static constexpr int v = A<N - 1>::v + A<N - 2>::v + A<N * 2>::v; };\n"
     "void motion(Robot& robot, Gripper& gripper, Cam& cam) { robot.movel(posx(A<900>::v), 100, 100); }")
check("컴파일러를 괴롭히는 코드", finish("b3", 40)["stage"] == "build_failed", finish("b3")["detail"][:80])

send("c1", (ROOT / "tests/limit_range.cpp").read_text())
check("제한 위반", finish("c1")["stage"] == "failed" and "x=950" in finish("c1")["detail"], finish("c1")["detail"])
send("c2", (ROOT / "tests/infinite_loop.cpp").read_text())
check("무한 루프", finish("c2")["stage"] == "failed", finish("c2")["detail"])
send("c3", (ROOT / "tests/segfault.cpp").read_text())
check("segfault", finish("c3")["stage"] == "failed", finish("c3")["detail"])

send("d1", GOOD)
spin(10, lambda: "running" in stages("d1"))
spin(0.5)
t = time.time()
stop.publish(String(data=json.dumps({"id": "d1"})))
end = finish("d1")
check("정지", end["stage"] == "failed" and end["detail"] == "stopped", f"{end['detail']} {time.time() - t:.2f}s")
send("d2", (ROOT / "tests/infinite_loop.cpp").read_text())
spin(10, lambda: "running" in stages("d2"))
spin(0.8)
stop.publish(String(data="{}"))
check("계산 중 정지", finish("d2")["detail"] == "stopped", finish("d2")["detail"])



def build(name):
    """이 PC 에서 빌드한 so 의 내용. 모델PC 가 만든 so 를 대신한다."""
    path = MOTION / name if name.startswith("examples/") else ROOT / "tests" / name
    out = subprocess.run([ROOT / "build_motion.sh", path, OBSERVE_FILE.parent], check=True, capture_output=True, text=True)
    return Path(out.stdout.strip()).read_bytes()


def send_so(id, data, **more):
    text = data if isinstance(data, str) else base64.b64encode(data).decode()
    request.publish(String(data=json.dumps({"id": id, "so": text, **more})))


good = build("examples/pick_red_place_blue_hole.cpp")
for i, (name, want) in enumerate([
    ("examples/pick_red_place_blue_hole.cpp", "run=0"), ("unknown_name.cpp", "run=1 "), ("limit_range.cpp", "run=1 "),
    ("segfault.cpp", "signal=11"), ("infinite_loop.cpp", "시간 초과"), ("sandbox.cpp", "run=0"),
]):
    send_so(f"s{i}", build(name))
    end = finish(f"s{i}")
    check(f"so 로 받기 {name}", stages(f"s{i}") == ["running", "done" if want == "run=0" else "failed"]
          and want in end["detail"], end["detail"])
send_so("s_big", good + bytes((4 << 20) - len(good)))  # 상한에 딱 맞는 크기. 뒤에 붙은 0 은 쓰이지 않는다
check("so 4 MB", finish("s_big")["stage"] == "done", finish("s_big")["detail"])
other = bytearray(good)
other[18] = 183  # AArch64
exe = bytearray(good)
exe[16] = 2  # ET_EXEC
for i, (title, data, want) in enumerate([
    ("4 MB 초과", good + bytes((4 << 20) + 1 - len(good)), "4 MB"), ("base64 아님", "@@@@", "base64"),
    ("길이가 안 맞는 base64", "QUJ", "base64"), ("빈 문자열", "", "base64"), ("ELF 아님", b"MZ" + bytes(200), "ELF"),
    ("다른 CPU", bytes(other), "x86-64"), ("실행 파일", bytes(exe), "공유 라이브러리"),
    ("잘린 파일", good[:len(good) // 2], "잘렸"), ("머리만 있는 파일", good[:64], "잘렸"),
]):
    send_so(f"t{i}", data)
    end = finish(f"t{i}")
    check(f"so 거부: {title}", stages(f"t{i}") == ["failed"] and want in end["detail"], end["detail"])
send_so("t_both", good, source=GOOD)
check("so 와 source 를 함께", stages("t_both") == ["failed"] or finish("t_both")["stage"] == "failed", finish("t_both")["detail"])
send_so("t_stop", build("infinite_loop.cpp"))
spin(10, lambda: "running" in stages("t_stop"))
spin(0.5)
stop.publish(String(data="{}"))
check("so 실행 중 정지", finish("t_stop")["detail"] == "stopped", finish("t_stop")["detail"])

request.publish(String(data="{깨진 json"))
request.publish(String(data='{"id": "e1"}'))
check("source 없는 요청", finish("e1")["stage"] == "failed", finish("e1")["detail"])
send("e2", GOOD)
check("그 뒤에도 정상", finish("e2")["stage"] == "done", stages("e2"))
reset = node.create_publisher(String, "/motion/reset", 10)
spin(5, lambda: reset.get_subscription_count())
reset.publish(String(data='{"id": "r1"}'))
check("고정 좌표일 때 리셋 거부", finish("r1")["stage"] == "failed", finish("r1")["detail"])
send("r2", GOOD)
spin(10, lambda: "running" in stages("r2"))
reset.publish(String(data='{"id": "r3"}'))
check("일하는 중에 온 리셋", finish("r3")["stage"] == "busy", finish("r3")["detail"])
finish("r2")
check("실행기가 살아 있음", runner.poll() is None)


def change(id, joints):
    """관찰 자세를 바꾸라고 하고 회신을 돌려준다."""
    set_observe.publish(String(data=json.dumps({"id": id, "joints": joints})))
    spin(3, lambda: observe and observe[-1]["id"] == id)
    return observe[-1] if observe else {}


def restart():
    global runner
    runner.terminate()
    runner.wait(10)
    observe.clear()
    runner = start_runner()
    spin(10, lambda: observe and set_observe.get_subscription_count())
    return observe[-1]["joints"] if observe else None


check("관찰 자세 기본값", observe[-1] == {"joints": DEFAULT, "id": "", "error": ""}, observe[-1])
NEW = [5, -10.5, 70, 0, 110, 90]
for id, joints, want in [
    ("o1", [0, 0, 90, 0, 90], "6개"),
    ("o2", [0, 0, 90, 0, 90, "90"], "6개"),
    ("o3", None, "6개"),
    ("o4", [0, 0, 170, 0, 90, 90], "관절 3"),
    ("o5", [0, 40, 90, 0, 50, 90], "손끝 높이"),
    ("o6", [0, 100, 0, 0, -100, 0], "높이"),
]:
    r = change(id, joints)
    check(f"관찰 자세 거부 {joints}", want in r["error"] and r["joints"] == DEFAULT, r["error"])
r = change("o7", NEW)
check("관찰 자세 바꾸기", r == {"joints": NEW, "id": "o7", "error": ""}, r)
send("f1", GOOD)
spin(10, lambda: "running" in stages("f1"))
r = change("o8", DEFAULT)
check("일하는 중에는 거부", "일하는 중" in r["error"] and r["joints"] == NEW, r["error"])
finish("f1")
check("다시 띄워도 유지", restart() == NEW, OBSERVE_FILE.read_text().strip())
for bad in ("깨진 파일", '{"joints": [0, 0, 200, 0, 0, 0]}'):
    OBSERVE_FILE.write_text(bad)
    check(f"저장 파일이 잘못되면 기본값: {bad}", restart() == DEFAULT)

runner.terminate()
runner.wait(10)
rclpy.shutdown()
print("실패", fails)
sys.exit(fails > 0)
