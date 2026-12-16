"""동작 코드 파일을 /motion/request 로 보내고 끝날 때까지 /motion/status 를 출력한다.

사용: python3 tests/send_motion.py x.cpp 또는 x.so [몇 초 뒤 정지]
"""
import base64
import json
import sys
import time

import rclpy
from std_msgs.msg import String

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
data = open(sys.argv[1], "rb").read()
body = {"so": base64.b64encode(data).decode()} if sys.argv[1].endswith(".so") else {"source": data.decode()}
request.publish(String(data=json.dumps({"id": id, **body})))
stop_at = t0 + float(sys.argv[2]) if len(sys.argv) > 2 else None
while not end:
    rclpy.spin_once(node, timeout_sec=0.05)
    if stop_at and time.time() > stop_at:
        stop.publish(String(data=json.dumps({"id": id})))
        stop_at = None
sys.exit(end[0] != "done")
