"""심PC 가 내보내는 손목 카메라와 전체 뷰 영상을 한 창에 나란히 띄운다. 받기만 하고 아무것도 보내지 않는다.

사용 (pixi_ws 에서): pixi run ros2env.bat python ..\\windows\\llm_node\\camera_view.py      끝내기: q 또는 창 닫기
"""
import time

import cv2
import numpy as np
import wired  # noqa: F401  ROS2 를 유선 주소에 묶음. rclpy 보다 먼저
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

VIEWS = {"wrist (D435)": "/camera/camera/color/image_raw", "overview": "/dsr01/mj/d435/overview/color"}
WINDOW = "LLM_to_Robot camera"
W, H = 640, 480


def main():
    rclpy.init()
    node = rclpy.create_node("camera_view")
    latest = {}  # 이름 → (영상, 받은 시각)

    def receive(name):
        def cb(msg):
            if msg.encoding not in ("rgb8", "bgr8"):
                return
            img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
            img = img.reshape(msg.height, msg.width, 3)
            if msg.encoding == "rgb8":
                img = img[:, :, ::-1]
            img = cv2.resize(img, (W, H))
            if name.startswith("wrist"):  # 거꾸로 달려 있다
                img = cv2.rotate(img, cv2.ROTATE_180)
            latest[name] = (img, time.monotonic())
        return cb

    for name, topic in VIEWS.items():
        node.create_subscription(Image, topic, receive(name), qos_profile_sensor_data)

    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW, W * 2, H)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.03)
            tiles = []
            for name in VIEWS:
                img, t = latest.get(name, (np.zeros((H, W, 3), np.uint8), None))
                img = img.copy()
                age = None if t is None else time.monotonic() - t
                note = "waiting for images..." if age is None else f"no image for {age:.0f} s" if age > 2 else ""
                cv2.putText(img, name, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
                cv2.putText(img, note, (10, H - 16), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
                tiles.append(img)
            cv2.imshow(WINDOW, np.hstack(tiles))
            if cv2.waitKey(1) & 0xFF == ord("q") or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
