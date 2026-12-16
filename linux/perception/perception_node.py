"""손목 카메라 영상에서 물체와 놓을 위치를 찾아 /perception/objects 로 계속 낸다.

카메라 기준 좌표만 낸다. 로봇 베이스 기준 변환은 받는 쪽이 한다. 로봇이나 실행기와는 토픽으로만
연결되므로 카메라 토픽이 보이는 어느 PC 에서든 띄울 수 있다.

사용: python3 perception_node.py [--rate 5]
"""
import argparse
import json

import numpy as np
import rclpy
from detect import detect
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

COLOR = "/camera/camera/color/image_raw"
DEPTH = "/camera/camera/aligned_depth_to_color/image_raw"
INFO = "/camera/camera/color/camera_info"


def stamp(msg) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def rgb_image(m: Image) -> np.ndarray:
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, : m.width * 3].reshape(m.height, m.width, 3)
    return a[..., ::-1].copy() if m.encoding == "bgr8" else a


def depth_mm(m: Image) -> np.ndarray:
    """시뮬레이션은 32FC1 [m], 실기 드라이버는 16UC1 [mm]."""
    if m.encoding == "32FC1":
        return np.frombuffer(m.data, np.float32).reshape(m.height, -1)[:, : m.width] * 1000.0
    return np.frombuffer(m.data, np.uint16).reshape(m.height, -1)[:, : m.width].astype(np.float64)


class Perception(Node):
    def __init__(self, rate: float):
        super().__init__("perception")
        self.color, self.depth, self.k = {}, {}, None
        self.frame = ""
        self.last = None
        self.ambiguous: set[str] = set()
        self.pub = self.create_publisher(String, "/perception/objects", 10)
        qos = QoSProfile(depth=2)  # reliable. best effort 로 받으면 큰 뎁스 영상이 거의 빠진다
        self.create_subscription(Image, COLOR, lambda m: self.keep(self.color, m), qos)
        self.create_subscription(Image, DEPTH, lambda m: self.keep(self.depth, m), qos)
        self.create_subscription(CameraInfo, INFO, self.on_info, qos)
        self.create_timer(1.0 / rate, self.tick)

    @staticmethod
    def keep(store: dict, m: Image):
        store[stamp(m)] = m
        for old in list(store)[:-5]:  # 받은 순서. 시뮬레이션을 다시 띄우면 시각이 0 으로 돌아간다
            del store[old]

    def on_info(self, m: CameraInfo):
        self.k = np.array(m.k).reshape(3, 3)

    def tick(self):
        both = [t for t in self.color if t in self.depth]  # 같은 시각의 색상과 뎁스만 쓴다
        if self.k is None or not both or both[-1] == self.last:
            return
        self.last = both[-1]
        color = self.color[self.last]
        found = detect(rgb_image(color), depth_mm(self.depth[self.last]), self.k)

        # 같은 이름이 둘 이상이면 어느 것인지 알 수 없으므로 내지 않는다
        ambiguous = {name for name, points in found.items() if len(points) > 1}
        if ambiguous - self.ambiguous:
            self.get_logger().warning(f"같은 이름이 둘 이상이라 뺌: {sorted(ambiguous)}")
        self.ambiguous = ambiguous
        one = {name: points[0] for name, points in sorted(found.items()) if len(points) == 1}
        self.pub.publish(String(data=json.dumps({
            "stamp": self.last,
            "frame": color.header.frame_id,
            "objects": {n: p for n, p in one.items() if n.endswith("_cube")},
            "places": {n: p for n, p in one.items() if not n.endswith("_cube")},
        })))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rate", type=float, default=5, help="초당 인식 횟수")
    args = ap.parse_args()
    rclpy.init()
    node = Perception(args.rate)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
