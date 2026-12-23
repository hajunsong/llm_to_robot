// 틀 장면 시험: A 틀 왼쪽 칸의 원기둥을 B 틀 왼쪽 칸으로 옮긴다. 손으로 쓴 것이고 LLM 이 만든 코드가 아니다.
// 2026-12-23 에 가상 제어기 + FR3 MuJoCo 에서 done (약 21초). 실행기는 --robot fairino_fr3 --scene frames.
//
// cam.locate 가 주는 자세는 손끝 기준이고 그대로 집거나 놓는 자세다: z 가 집는 높이, rx 180, ry 0, rz 가 칸의 회전각.
// 높이를 더하거나 빼지 않는다. 옆으로는 travel_z(160) 이상에서만 움직일 수 있어 위(여기서는 200)로 올려서 옮긴다.
#include "motion_robot.h"

static void go(FRRobot& robot, DescPose pose, float vel) {
    ExaxisPos axis{};
    DescPose offset{};
    // tool 1, user 0, 속도 vel % (1000 mm/s 의), ovl 100, blendR -1 (끝날 때까지 기다림), 나머지는 0
    robot.MoveL(&pose, 1, 0, vel, 100, 100, -1, 0, &axis, 0, 0, &offset);
}

void motion(FRRobot& robot, Gripper& gripper, Cam& cam) {
    DescPose from{}, to{};
    cam.locate("A_left", &from);
    cam.locate("B_left", &to);

    DescPose above = from;
    above.tran.z = 200;
    gripper.open();
    go(robot, above, 20);
    go(robot, from, 10);
    gripper.close();
    go(robot, above, 10);

    above = to;
    above.tran.z = 200;
    go(robot, above, 20);
    go(robot, to, 10);
    gripper.open();
    go(robot, above, 10);
}
