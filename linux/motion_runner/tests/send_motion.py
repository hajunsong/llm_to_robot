"""동작 so 를 /motion/request 로 보내고 끝날 때까지 /motion/status 를 출력한다.

사용: python3 tests/send_motion.py x.so [몇 초 뒤 정지]
x.cpp 를 주면 이 PC 에서 먼저 빌드한다.
"""
import base64
import json
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from std_msgs.msg import String

so = sys.argv[1]
if so.endswith(".cpp"):
    script = Path(__file__).resolve().parents[1] / "build_motion.sh"
    so = subprocess.run([script, so], check=True, stdout=subprocess.PIPE, text=True).stdout.strip()
data = base64.b64encode(Path(so).read_bytes()).decode()

rclpy.init()
node = rclpy.create_node("send_motion")
id = time.strftime("test_%Y%m%d_%H%M%S")
end = []
t0 = time.time()


def on_status(m):
    s = json.loads(m.data)
    if s["id"] == id:
        print(f"{time.time() - t0:6.2f}s", s["stage"], s["detail"], flush=True)
        if s["stage"] != "running":
            end.append(s["stage"])


node.create_subscription(String, "/motion/status", on_status, 10)
request = node.create_publisher(String, "/motion/request", 10)
stop = node.create_publisher(String, "/motion/stop", 10)
while not (request.get_subscription_count() and stop.get_subscription_count()):
    rclpy.spin_once(node, timeout_sec=0.1)
time.sleep(0.5)
t0 = time.time()
request.publish(String(data=json.dumps({"id": id, "so": data})))
stop_at = t0 + float(sys.argv[2]) if len(sys.argv) > 2 else None
while not end:
    rclpy.spin_once(node, timeout_sec=0.05)
    if stop_at and time.time() > stop_at:
        stop.publish(String(data=json.dumps({"id": id})))
        stop_at = None
sys.exit(end[0] != "done")
