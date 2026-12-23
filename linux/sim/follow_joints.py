"""제어기의 관절값을 MuJoCo 의 위치 제어기에 넘긴다 (로봇과 무관, docs/05 의 4.2).

  /<ns>/joint_states (sensor_msgs/JointState, rad)  →  /<ns>/mj/arm_position_controller/commands (Float64MultiArray)

관절은 이름으로 고른다. 순서는 robot.yaml 의 joints 이고, 메시지에 그 이름이 다 없으면 버린다.
/<ns>/joint_states 가 끊겨도 마지막 명령을 1초마다 다시 낸다 (제어기가 늦게 떠도 자세를 받게).
두산의 dsr_bringup2 mujoco_bridge 가 하던 일이다. 런치(robots/fairino_fr3/sim/sim_fairino.launch.py)가 띄운다.

사용: python3 sim/follow_joints.py --ns fr --joints j1 j2 j3 j4 j5 j6
"""
import argparse

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

ARM_CONTROLLER = "arm_position_controller"
REPEAT_PERIOD = 1.0   # 입력이 없을 때 마지막 명령을 다시 내는 주기 [s]


class FollowJoints(Node):
    def __init__(self, ns: str, joints: list):
        super().__init__("follow_joints", namespace=ns)
        self.joints = joints
        self.last = None
        self.warned = False
        self.pub = self.create_publisher(Float64MultiArray, f"/{ns}/mj/{ARM_CONTROLLER}/commands", 10)
        # 보내는 쪽이 reliable 이든 best effort 든 받는다
        self.create_subscription(JointState, f"/{ns}/joint_states", self.on_state, qos_profile_sensor_data)
        self.create_timer(REPEAT_PERIOD, self.repeat)
        self.get_logger().info(f"/{ns}/joint_states {joints} → /{ns}/mj/{ARM_CONTROLLER}/commands")

    def on_state(self, msg: JointState):
        index = {name: i for i, name in enumerate(msg.name)}
        if any(name not in index or index[name] >= len(msg.position) for name in self.joints):
            if not self.warned:
                self.get_logger().warning(f"관절 이름이 맞지 않아 버림: 받은 것 {list(msg.name)}, 기다린 것 {self.joints}")
                self.warned = True
            return
        self.last = Float64MultiArray(data=[msg.position[index[name]] for name in self.joints])
        self.pub.publish(self.last)

    def repeat(self):
        if self.last is not None:
            self.pub.publish(self.last)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--ns", required=True)
    parser.add_argument("--joints", nargs="+", required=True)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = FollowJoints(args.ns, args.joints)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
