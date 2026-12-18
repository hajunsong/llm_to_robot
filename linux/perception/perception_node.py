"""카메라 영상에서 물체와 놓을 위치를 계속 찾아 토픽으로 낸다.

--scene frames (기본값): 손목 카메라와 고정 카메라로 마커가 붙은 틀을 찾아 /perception/frames 로 낸다.
--scene cubes         : 손목 카메라와 고정 카메라로 큐브와 홀을 찾아 /perception/objects 로 낸다.

카메라 기준 좌표만 낸다. 로봇 베이스 기준 변환은 받는 쪽이 한다. 로봇이나 실행기와는 토픽으로만
연결되므로 카메라 토픽이 보이는 어느 PC 에서든 띄울 수 있다.

사용: python3 perception_node.py [--scene frames|cubes] [--rate 5]
"""
import argparse
import json
from pathlib import Path

import numpy as np
import rclpy
import yaml
from detect import detect
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

CAMERAS = {  # 이름 → 색상, 뎁스(색상에 맞춘 것), 카메라 정보
    "wrist": ("/camera/camera/color/image_raw", "/camera/camera/aligned_depth_to_color/image_raw",
              "/camera/camera/color/camera_info"),
    "fixed": ("/fixed_camera/color/image_raw", "/fixed_camera/aligned_depth_to_color/image_raw",
              "/fixed_camera/color/camera_info"),
}
FRAMES_CONFIG = Path(__file__).resolve().parents[1] / "config/frames.yaml"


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


class CameraInput:
    """카메라 하나의 영상을 모아 같은 시각의 색상과 뎁스를 짝짓는다."""

    def __init__(self, node: Node, name: str):
        self.color, self.depth, self.k = {}, {}, None
        self.last = None
        color, depth, info = CAMERAS[name]
        qos = QoSProfile(depth=2)  # reliable. best effort 로 받으면 큰 뎁스 영상이 거의 빠진다
        node.create_subscription(Image, color, lambda m: self.keep(self.color, m), qos)
        node.create_subscription(Image, depth, lambda m: self.keep(self.depth, m), qos)
        node.create_subscription(CameraInfo, info, self.on_info, qos)

    @staticmethod
    def keep(store: dict, m: Image):
        store[stamp(m)] = m
        for old in list(store)[:-5]:  # 받은 순서. 시뮬레이션을 다시 띄우면 시각이 0 으로 돌아간다
            del store[old]

    def on_info(self, m: CameraInfo):
        self.k = np.array(m.k).reshape(3, 3)

    def take(self):
        """아직 보지 않은 최신 (색상 메시지, 뎁스 메시지). 없으면 None."""
        both = [t for t in self.color if t in self.depth]  # 같은 시각의 색상과 뎁스만 쓴다
        if self.k is None or not both or both[-1] == self.last:
            return None
        self.last = both[-1]
        return self.color[self.last], self.depth[self.last]


class CubePerception(Node):
    def __init__(self, rate: float):
        super().__init__("perception")
        self.cameras = {name: CameraInput(self, name) for name in CAMERAS}
        self.ambiguous: dict[str, set] = {name: set() for name in CAMERAS}
        self.pub = self.create_publisher(String, "/perception/objects", 10)
        self.create_timer(1.0 / rate, self.tick)

    def tick(self):
        for name, camera in self.cameras.items():
            if (images := camera.take()) is None:
                continue
            color, depth = images
            found = detect(rgb_image(color), depth_mm(depth), camera.k)

            # 같은 이름이 둘 이상이면 어느 것인지 알 수 없으므로 내지 않는다
            ambiguous = {n for n, points in found.items() if len(points) > 1}
            if ambiguous - self.ambiguous[name]:
                self.get_logger().warning(f"{name} 카메라: 같은 이름이 둘 이상이라 뺌: {sorted(ambiguous)}")
            self.ambiguous[name] = ambiguous
            one = {n: points[0] for n, points in sorted(found.items()) if len(points) == 1}
            self.pub.publish(String(data=json.dumps({
                "stamp": stamp(color),
                "camera": name,
                "frame": color.header.frame_id,
                "objects": {n: p for n, p in one.items() if n.endswith("_cube")},
                "places": {n: p for n, p in one.items() if not n.endswith("_cube")},
            })))


class FramePerception(Node):
    def __init__(self, rate: float):
        super().__init__("perception")
        from detect_frames import FrameDetector  # 큐브 장면에서는 마커 라이브러리가 없어도 되게 여기서 읽는다

        self.detector = FrameDetector(yaml.safe_load(FRAMES_CONFIG.read_text()))
        self.cameras = {name: CameraInput(self, name) for name in CAMERAS}
        self.missing: dict[str, dict] = {}
        self.pub = self.create_publisher(String, "/perception/frames", 10)
        self.create_timer(1.0 / rate, self.tick)

    def tick(self):
        for name, camera in self.cameras.items():
            if (images := camera.take()) is None:
                continue
            color, depth = images
            good, missing = self.detector.detect(rgb_image(color), depth_mm(depth), camera.k)
            if missing != self.missing.get(name):
                self.get_logger().info(f"{name} 카메라에서 못 쓰는 틀: {missing or '없음'}")
                self.missing[name] = missing
            self.pub.publish(String(data=json.dumps({
                "stamp": stamp(color), "camera": name, "frames": good, "missing": missing}, ensure_ascii=False)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rate", type=float, default=5, help="초당 인식 횟수")
    ap.add_argument("--scene", choices=["frames", "cubes"], default="frames", help="시뮬레이션과 실행기에 준 장면과 같게")
    args = ap.parse_args()
    rclpy.init()
    node = (FramePerception if args.scene == "frames" else CubePerception)(args.rate)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
