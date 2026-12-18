"""큐브 장면(scene:=cubes)에서 시뮬레이션의 큐브와 홀을 옮긴다. 이름을 주지 않은 것은 처음 자리로 되돌린다.

사용: python3 tests/place_objects.py [red_cube=550,-200] [blue_hole=550,220] [green_cube=away] ...   단위 mm
away 는 테이블 밖 바닥에 둔다 (큐브만).
"""
import sys

import rclpy
from mujoco_ros2_control_msgs.msg import FreeJointState
from mujoco_ros2_control_msgs.srv import SetFreeJointState

HOME = {"red_cube": (550, -200), "green_cube": (700, -100), "blue_cube": (450, -20),
        "blue_hole": (550, 220), "yellow_hole": (750, 220)}
AWAY = {"red_cube": (-600, -600), "green_cube": (-600, -700), "blue_cube": (-600, -800)}


def place(node, where: dict) -> None:
    """where: 이름 → (x, y) mm 또는 "away"."""
    request = SetFreeJointState.Request()
    for name, xy in {**HOME, **where}.items():
        away = xy == "away"
        x, y = AWAY[name] if away else xy
        s = FreeJointState(name=name)
        s.pose.header.frame_id = "world"
        s.pose.pose.position.x, s.pose.pose.position.y = x / 1000, y / 1000
        s.pose.pose.position.z = 0.02 if away else 0.05 if name.endswith("_hole") else 0.07
        request.free_joints.append(s)
    client = node.create_client(SetFreeJointState, "/dsr01/mj/mujoco_ros2_control_node/set_free_joint_state")
    if not client.wait_for_service(10):
        sys.exit("시뮬레이션이 떠 있지 않음")
    for _ in range(5):  # 응답이 사라지는 일이 있어 다시 보낸다. 여러 번 보내도 결과는 같다
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        if future.done():
            break
    else:
        sys.exit("응답 없음")
    if not future.result().success:
        sys.exit(future.result().message)
    node.destroy_client(client)


if __name__ == "__main__":
    where = {}
    for arg in sys.argv[1:]:
        name, xy = arg.split("=")
        where[name] = xy if xy == "away" else tuple(float(v) for v in xy.split(","))
    rclpy.init()
    place(rclpy.create_node("place_objects"), where)
    print("옮김:", {**HOME, **where})
