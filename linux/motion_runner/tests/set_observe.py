"""관찰 자세를 바꾼다. 로봇은 다음 관찰 자세 이동 때 움직인다.

사용: python3 tests/set_observe.py j1 j2 j3 j4 j5 j6   (deg)
"""
import json
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

rclpy.init()
node = rclpy.create_node("set_observe")
id = time.strftime("set_%H%M%S")
got = []
node.create_subscription(String, "/motion/observe", lambda m: got.append(json.loads(m.data)),
                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
pub = node.create_publisher(String, "/motion/set_observe", 10)
while not (pub.get_subscription_count() and got):
    rclpy.spin_once(node, timeout_sec=0.1)
pub.publish(String(data=json.dumps({"id": id, "joints": [float(v) for v in sys.argv[1:]]})))
end = time.time() + 5
while time.time() < end and got[-1]["id"] != id:
    rclpy.spin_once(node, timeout_sec=0.1)
print(got[-1])
sys.exit(got[-1]["id"] != id or bool(got[-1]["error"]))
