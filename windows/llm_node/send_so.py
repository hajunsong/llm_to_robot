"""C++ 파일을 so 로 빌드해 제어PC 실행기로 보내고 결과를 출력한다. LLM 은 쓰지 않는다.

ROS_DOMAIN_ID 77 (제어PC 의 가짜 로봇 실행기)로 보낸다. --robot 을 주면 지금 도메인의 실행기로 보내고, 로봇이 움직인다.

사용 (pixi_ws 에서): pixi run ros2env.bat python ..\\windows\\llm_node\\send_so.py x.cpp [y.cpp ...] [--robot] [--stop 초]
로봇 묶음의 코드(제조사 함수를 그대로 쓴 것)는 --pack <묶음 이름> 을 준다. 예: --pack fairino_fr3
"""
import argparse
import json
import os
import sys
import tempfile
import time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("sources", nargs="+", type=Path)
ap.add_argument("--robot", action="store_true")
ap.add_argument("--stop", type=float, help="보내고 이 시간 [s] 뒤에 정지를 보낸다")
ap.add_argument("--pack", help="robots/ 아래 로봇 묶음의 이름. 그 묶음의 헤더로 빌드한다")
args = ap.parse_args()
if not args.robot:
    os.environ["ROS_DOMAIN_ID"] = "77"

import wired  # noqa: E402,F401  ROS2 를 유선 주소에 묶음. rclpy 보다 먼저
import rclpy  # noqa: E402
from std_msgs.msg import String  # noqa: E402

import cross_build  # noqa: E402

FINAL = {"done", "failed", "busy"}
sys.stdout.reconfigure(encoding="utf-8")
rclpy.init()
node = rclpy.create_node("send_so")
got = []
node.create_subscription(String, "/motion/status", lambda m: got.append(json.loads(m.data)), 10)
request = node.create_publisher(String, "/motion/request", 10)
stop = node.create_publisher(String, "/motion/stop", 10)
end = time.monotonic() + 20
while not (request.get_subscription_count() and stop.get_subscription_count() and node.count_publishers("/motion/status")):
    rclpy.spin_once(node, timeout_sec=0.1)
    if time.monotonic() > end:
        sys.exit("제어PC 실행기가 보이지 않습니다")
time.sleep(0.5)

last = None
for source in args.sources:
    with tempfile.TemporaryDirectory(prefix="send_so_") as tmp:
        so = cross_build.build(source, Path(tmp) / "motion.so", pack=args.pack)
        text = cross_build.encode(so)
        size = so.stat().st_size
    rid = f"so_{source.stem}_{time.strftime('%H%M%S')}"
    print(f"{source.name}: so {size} byte, id {rid}", flush=True)
    start, stopped, last = time.monotonic(), False, None
    request.publish(String(data=json.dumps({"id": rid, "so": text})))
    while last not in FINAL and time.monotonic() - start < 330:
        rclpy.spin_once(node, timeout_sec=0.05)
        while got:
            s = got.pop(0)
            if s["id"] == rid:
                last = s["stage"]
                print(f"  {time.monotonic() - start:6.2f}s {last} {s['detail']}", flush=True)
        if args.stop and not stopped and time.monotonic() - start > args.stop:
            stopped = True
            stop.publish(String(data=json.dumps({"id": rid})))
        if last is None and time.monotonic() - start > 30:
            break
    if last not in FINAL:
        print("  끝났다는 응답이 없습니다", flush=True)
node.destroy_node()
rclpy.shutdown()
sys.exit(last != "done")
