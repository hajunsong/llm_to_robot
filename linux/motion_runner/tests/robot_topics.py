"""조그·관절 이동·정지·로봇 상태 토픽의 약속을 확인한다 (docs/03_DRFL_전환_계획.md 3절).

사용: python3 tests/robot_topics.py          가짜 로봇으로. 실행기를 직접 띄운다
      python3 tests/robot_topics.py running  떠 있는 실행기로 (시뮬레이션 + motion_runner --robot drfl). 로봇이 움직인다
"""
import json
import subprocess
import sys
import time
import uuid
from pathlib import Path

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[1]
LIVE = len(sys.argv) > 1 and sys.argv[1] == "running"
runner = None
if not LIVE:
    runner = subprocess.Popen([ROOT / "build/motion_runner", "--robot", "fake", "--scene", "fixed", "--fake-move-time", "1"],
                              stdin=subprocess.PIPE, stdout=subprocess.DEVNULL)

rclpy.init()
node = rclpy.create_node("robot_topics_test")
status, stopped, robot, joints = [], [], [], []
node.create_subscription(String, "/motion/status", lambda m: status.append((time.time(), json.loads(m.data))), 10)
node.create_subscription(String, "/motion/stopped", lambda m: stopped.append((time.time(), json.loads(m.data))), 10)
node.create_subscription(String, "/motion/robot", lambda m: robot.append((time.time(), json.loads(m.data))), 10)
node.create_subscription(JointState, "/dsr01/joint_states",
                         lambda m: joints.append((time.time(), np.degrees(m.position[:6]))), 100)
pubs = {name: node.create_publisher(String, f"/motion/{name}", 10) for name in ("move_joint", "stop")}
pubs["jog"] = node.create_publisher(String, "/motion/jog", QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
failed = 0


def spin(seconds):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.005)


def send(topic, **body):
    body.setdefault("id", uuid.uuid4().hex[:8])
    pubs[topic].publish(String(data=json.dumps(body)))
    return body["id"]


def stages(id):
    return [s["stage"] for _, s in status if s["id"] == id]


def wait_end(id, timeout):
    end = time.time() + timeout
    while time.time() < end:
        spin(0.02)
        for t, s in status:
            if s["id"] == id and s["stage"] != "running":
                return t, s
    return None, {"stage": "(회신 없음)", "detail": ""}


def state():
    return robot[-1][1]["state"] if robot else None


def wait_state(want, timeout=3):
    end = time.time() + timeout
    while time.time() < end and state() != want:
        spin(0.02)
    return state() == want


def check(name, ok, detail=""):
    global failed
    failed += not ok
    print("PASS" if ok else "FAIL", name, "|", detail)


def moved_after(t0, t1=None):
    """t0 뒤(t1 까지)에 관절이 움직인 크기 [deg]"""
    h = [q for t, q in joints if t >= t0 and (t1 is None or t <= t1)]
    return float(np.abs(np.array(h) - h[0]).max()) if len(h) > 1 else 0.0


def jog(seconds, release=True, **body):
    """누르는 동안 30 ms 마다 보내고, 떼면 speed 0 을 0.15초 동안 보낸다. (id, 뗀 시각)"""
    id = uuid.uuid4().hex[:8]
    end = time.time() + seconds
    while time.time() < end:
        send("jog", id=id, **body)
        spin(0.03)
    t = time.time()
    while release and time.time() < t + 0.15:
        send("jog", id=id, **{**body, "speed": 0})
        spin(0.03)
    return id, t


spin(3)
wait_state("idle", 60)
# robot 은 실행기를 띄울 때의 --robot 값
check("로봇 상태가 온다", bool(robot) and robot[-1][1] == {"virtual": True, "connected": True, "state": "idle",
                                                     "robot": "drfl" if LIVE else "fake"},
      json.dumps(robot[-1][1]) if robot else "없음")
n = len([1 for t, _ in robot if t > time.time() - 2])
check("로봇 상태는 1초에 2번", 3 <= n <= 5, f"2초에 {n}번")
start = joints[-1][1].copy() if joints else np.zeros(6)

# 조그: 누르는 동안 움직이고, 떼면 done 을 한 번
id, t = jog(1.0, axis=0, reference=0, speed=20)
check("조그 중 state 는 jog", any(s["state"] == "jog" for _, s in robot), str(state()))
t_end, end = wait_end(id, 2)
check("조그를 떼면 done 한 번", end["stage"] == "done" and stages(id) == ["done"], f"{stages(id)} {end['detail']}")
if t_end:
    check("뗀 뒤 1초 안에 회신", t_end - t < 1, f"{t_end - t:.2f}s")
check("조그 뒤 idle", wait_state("idle"), str(state()))
if LIVE:
    check("조그로 움직였다", moved_after(t - 1.0, t) > 0.5, f"{moved_after(t - 1.0, t):.2f} deg")
    spin(1)
    check("뗀 뒤 멈춘다", moved_after(time.time() - 0.5) < 0.01, f"마지막 0.5초 {moved_after(time.time() - 0.5):.3f} deg")
late = send("jog", id=id, axis=0, reference=0, speed=20)
spin(0.5)
check("끝난 id 로 늦게 온 조그는 무시", stages(late) == ["done"] and state() == "idle", f"{stages(late)} {state()}")

# 조그 신호가 끊기면(GUI 가 죽음) 200 ms 뒤 스스로 멈춘다
id, t = jog(1.0, release=False, axis=0, reference=0, speed=-20)
t_end, end = wait_end(id, 2)
check("조그 신호가 끊기면 멈춤", end["stage"] in ("done", "failed") and t_end and 0.15 < t_end - t < 0.6,
      f"{end['stage']} {end['detail']} {t_end - t if t_end else 0:.2f}s")
if LIVE:
    spin(1)
    check("끊긴 뒤 멈춘다", moved_after(time.time() - 0.5) < 0.01, f"마지막 0.5초 {moved_after(time.time() - 0.5):.3f} deg")
wait_state("idle")

# 잘못된 조그
id = send("jog", axis=20, reference=0, speed=20)
_, end = wait_end(id, 2)
check("없는 축은 failed", end["stage"] == "failed", end["detail"])

# 쉬는 중의 정지: 회신이 오고 다음 요청에 영향이 없다
id = send("stop")
spin(1)
got = [s for _, s in stopped if s["id"] == id]
check("쉬는 중 정지의 회신", got == [{"id": id, "ok": True}], json.dumps(got))

# 관절 이동: running 뒤 done
target = [float(v) for v in start]
target[0] += 20
id = send("move_joint", joints=target, speed=30)
t0 = time.time()
spin(0.3)
check("관절 이동 중 state 는 move", state() == "move", str(state()))
busy = send("move_joint", joints=target, speed=30)
jog_busy, _ = jog(0.2, axis=0, reference=0, speed=20)
_, end = wait_end(busy, 2)
check("이동 중 다른 관절 이동은 busy", end["stage"] == "busy", end["stage"])
_, end = wait_end(jog_busy, 2)
check("이동 중 조그는 busy 한 번", stages(jog_busy) == ["busy"], str(stages(jog_busy)))
_, end = wait_end(id, 30)
check("쉬는 중 정지 뒤에도 관절 이동은 done", end["stage"] == "done" and stages(id) == ["running", "done"],
      f"{stages(id)} {end['detail']}")
if LIVE:
    spin(0.3)
    check("목표에 왔다", abs(joints[-1][1][0] - target[0]) < 1, f"j1={joints[-1][1][0]:.2f} 목표 {target[0]:.2f}")

# 관절 이동 중 정지: 새 id 로 보내고, 같은 id 로 회신이 온다
target[0] -= 20
id = send("move_joint", joints=target, speed=10 if LIVE else 30)
spin(0.5)
stop_id = send("stop")
t_stop = time.time()
_, end = wait_end(id, 5)
check("이동 중 정지하면 failed", end["stage"] == "failed", f"{end['stage']} {end['detail']}")
got = [(t, s) for t, s in stopped if s["id"] == stop_id]
check("정지의 회신이 3초 안에", len(got) == 1 and got[0][1]["ok"] is True and got[0][0] - t_stop < 3,
      f"{got[0][0] - t_stop:.2f}s" if got else "없음")
if LIVE:
    spin(1)
    check("정지 뒤 멈춘다", moved_after(time.time() - 0.5) < 0.01, f"마지막 0.5초 {moved_after(time.time() - 0.5):.3f} deg")
check("정지 뒤 idle", wait_state("idle"), str(state()))

# 제한
for name, body in (("빠른 속도", {"joints": target, "speed": 500}), ("관절 한계 밖", {"joints": [0, 0, 200, 0, 0, 0], "speed": 30}),
                   ("숫자가 모자람", {"joints": [0, 0, 0], "speed": 30})):
    id = send("move_joint", **body)
    _, end = wait_end(id, 3)
    check(f"관절 이동 거부: {name}", end["stage"] == "failed", end["detail"])

if LIVE:  # 처음 자세로
    id = send("move_joint", joints=[float(v) for v in start], speed=30)
    _, end = wait_end(id, 30)
    check("처음 자세로 돌아감", end["stage"] == "done", end["detail"])

if runner:
    # 실행기가 죽으면 로봇 상태가 끊긴다. GUI 는 2초 동안 안 오면 끊긴 것으로 본다
    runner.kill()
    runner.wait()
    spin(2.5)
    check("실행기가 죽으면 로봇 상태가 끊김", time.time() - robot[-1][0] > 2, f"{time.time() - robot[-1][0]:.1f}s 전이 마지막")
print("실패", failed)
rclpy.shutdown()
sys.exit(1 if failed else 0)
