"""시뮬레이션에서 이동 도중 실행을 끊고 로봇이 멈추는지 확인한다. 시뮬레이션이 떠 있어야 한다.

자식 강제 종료(kill -9)와 stop 명령을 각각 시험하고, 그 뒤 같은 실행기로 정상 이동이 되는지 본다.
"""
import os
import subprocess
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

ROOT = Path(__file__).resolve().parents[1]
rclpy.init()
node = Node("watch")
hist = []
node.create_subscription(JointState, "/dsr01/joint_states",
                         lambda m: hist.append((time.time(), np.degrees(m.position[:6]))), 10)
spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
spinner.start()

so = subprocess.run([ROOT / "build_motion.sh", ROOT / "tests/long_move.cpp"], check=True, capture_output=True,
                    text=True).stdout.strip()
# MOTION_ROBOT=sim 이면 예전 방식(sim/launch/m1013_mujoco.launch.py, 두산 ROS2 제어기)으로 시험한다
p = subprocess.Popen([ROOT / "build/motion_runner", "--scene", "fixed", "--robot", os.environ.get("MOTION_ROBOT", "drfl")],
                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)


def until(prefix, count=1):
    while True:
        line = p.stdout.readline()
        if not line:
            raise SystemExit("실행기가 죽었다")
        print("   ", line.strip())
        if line.startswith(prefix):
            count -= 1
            if not count:
                return time.time()


until("READY")
for how in ("kill -9 자식", "stop 명령"):
    print("==", how)
    p.stdin.write(f"run {so}\n")
    until("CALL movel", 2)
    time.sleep(3)
    t0 = time.time()
    if how.startswith("kill"):
        subprocess.run(["pkill", "-9", "-P", str(p.pid), "motion_child"], check=True)
    else:
        p.stdin.write("stop\n")
    until("RESULT")
    time.sleep(2)
    h = [(t, q) for t, q in hist if t > t0 - 0.5]
    end = h[-1][1]
    before = next(q for t, q in h if t >= t0)
    stopped = next(t for t, q in h if t >= t0 and np.abs(q - end).max() < 0.01)
    moving = np.abs(h[0][1] - before).max()
    print(f"   끊기 전 0.5초 이동 {moving:.2f} deg, 멈출 때까지 {stopped - t0:.2f}s, 그동안 이동 {np.abs(end - before).max():.2f} deg")
print("== 다시 정상 실행")
p.stdin.write(f"run {so}\nquit\n")
until("RESULT")
p.wait(5)
rclpy.shutdown()
spinner.join()
