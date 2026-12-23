"""토픽 주기 재기. 인자: 한 번에 잴 초 [반복 횟수]. /perception/frames 는 카메라별로 서로 다른 stamp 의 수(= 인식이 실제로 받은 새 영상)도 센다."""
import json, sys, time, rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node("rate_check3"); c = {}; stamps = {}
def cb(k): return lambda m: c.__setitem__(k, c.get(k, 0) + 1)
def on_frames(m):
    c["frames"] = c.get("frames", 0) + 1
    d = json.loads(m.data); stamps.setdefault(d.get("camera"), set()).add(d.get("stamp"))
n.create_subscription(JointState, "/dsr01/mj/joint_states", cb("mj"), 10)
n.create_subscription(String, "/perception/frames", on_frames, 10)
T = float(sys.argv[1]) if len(sys.argv) > 1 else 10
N = int(sys.argv[2]) if len(sys.argv) > 2 else 1
t0 = time.time()
while time.time() - t0 < 3: rclpy.spin_once(n, timeout_sec=0.02)
for _ in range(N):
    c.clear(); stamps.clear(); t0 = time.time()
    while time.time() - t0 < T: rclpy.spin_once(n, timeout_sec=0.02)
    cams = " ".join(f"{k}:{len(v)/T:.1f}" for k, v in sorted(stamps.items(), key=lambda x: str(x[0])))
    print(f"{time.strftime('%H:%M:%S')} frames={c.get('frames',0)/T:.1f}Hz 새영상[{cams}]Hz mj={c.get('mj',0)/T:.1f}Hz", flush=True)
