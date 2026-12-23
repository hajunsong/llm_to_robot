// 세로 한 줄 시험 (docs/05 의 1단계): 지금 자세를 읽어 1번 관절만 10도 돌린다.
// 모델PC 에서 so 로 빌드해 제어PC 의 실행기로 보낸다. 손으로 쓴 것이고 LLM 이 만든 코드가 아니다.
#include "motion_robot.h"

void motion(FRRobot& robot, Gripper& gripper, Cam& cam) {
    (void)gripper, (void)cam;
    JointPos joint{};
    robot.GetActualJointPosDegree(0, &joint);
    joint.jPos[0] += 10;
    ExaxisPos axis{};
    DescPose offset{};
    // tool 1 (robot.yaml 의 tool, 손끝 기준), user 0, 속도 20 %, 가속 100 %, 배율 100 %,
    // blendT -1 (끝날 때까지 기다림), 오프셋 없음
    robot.MoveJ(&joint, 1, 0, 20, 100, 100, &axis, -1, 0, &offset);
}
