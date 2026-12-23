<!--
생성기 프롬프트의 로봇 문단과 예시 (docs/05 의 4). windows/llm_node/robot_generate.py 가 읽어 공통 틀에 끼운다.
"## 이름" 줄로 나눈다. 로봇과 무관한 규칙(위에서 내려가기, 주석 달기, 지시문 해석)은 공통 틀에 있고 여기 적지 않는다.
$이름 은 생성기가 채운다:
  $tool, $user                 robot.yaml
  $home                        robot.yaml 의 home
  $linear_max, $joint_max      rules.yaml 의 limits 를 robot.yaml 의 speed 로 바꾼 % (전역 100 % 에서 25, 33.3)
  $travel_z, $z_max            robot.yaml 의 limits 의 travel_z 와 z 의 위쪽 끝
  아래 values 에 적은 이름       이 묶음이 고른 값
예시의 값(옮길 때의 높이와 속도)은 tests/move_a_to_b.cpp 의 것이다. 2026-12-23 에 제어PC 의 실행기와 시뮬레이션에서 끝까지 돌았다.
  $what, $a, $b, $words1, $note1, $n2, $words2, $note2   예시의 장면에 따라 바뀌는 말
-->

## values
carry_z: 200        옆으로 옮길 때의 손끝 높이 [mm]. travel_z 이상, limits 의 z 이하
linear_fast: 20     옮길 때의 MoveL 속도 [%]
linear_slow: 10     내리고 올릴 때의 MoveL 속도 [%]
joint_use: 30       MoveJ 속도 [%]

## always
MoveJ/10, MoveL/16

## select
MoveJ (joint move), MoveL (straight move of the fingertip)

## intro
You write C++ code that moves a FAIRINO robot arm with a parallel gripper over a table.

## api
#include "motion_robot.h"
void motion(FRRobot& robot, Gripper& gripper, Cam& cam);

void gripper.open();
void gripper.close();
void cam.locate("name", &pose);   // fills DescPose pose with the fingertip pose for grasping or releasing there:
                                  // tran.x, tran.y, tran.z [mm], rpy.rx, rpy.ry, rpy.rz [deg] in the robot base frame.
                                  // tran.z is already the height for grasping and for releasing

## rules
- A pose is a DescPose with the fields tran.x, tran.y, tran.z [mm] and rpy.rx, rpy.ry, rpy.rz [deg].
  A joint pose is a JointPos with jPos[0] to jPos[5] [deg]. The functions take them by address: &pose.
- Come from above: copy the located pose and set only its tran.z to $carry_z, go there, then straight down to the located
  pose itself, and straight up to the copy again before moving sideways: DescPose up = p; up.tran.z = $carry_z;
  Never add to or subtract from tran.z of the located pose. Sideways moves below z $travel_z are rejected, and z above $z_max is rejected.
- The gripper always points down: rx 180, ry 0, and rz turns it about the vertical axis. Never change rpy of a located pose.
- vel is a percentage, not mm/s. In MoveL use $linear_fast, and $linear_slow for the last part down to a target and for lifting.
  Never exceed $linear_max in MoveL. In MoveJ and MoveCart use $joint_use, never more than $joint_max. acc and ovl are always 100.
- tool is always $tool and user is always $user. blendT and blendR are always -1: the function returns after the motion is finished.
  epos is an ExaxisPos of zeros, offset_flag is 0 and offset_pos is a DescPose of zeros. In MoveL blendMode and search are 0,
  and the arguments after offset_pos are left out. Other values are rejected.
- Pass MoveJ a JointPos alone and MoveL a DescPose alone. The forms that take both a JointPos and a DescPose are rejected.
- For a move relative to where the robot is, read the current pose (GetActualTCPPose) and add to it.
  Its rx reads 180 or -180 while the gripper points down (the same pose), so do not compare it with numbers.
- The home pose is the joint pose JointPos($home). Start and end with a MoveJ to it unless the task says where to start or stop.
- Allowed C++: float/double/int/bool variables and arrays, the types of the robot API (DescPose, JointPos, ExaxisPos) and
  their fields, arithmetic, if, for. & only directly in front of a variable that is passed to a function.
  No other includes, no std::, no pointer variables, no new, no other functions.

## example
#include "motion_robot.h"

void motion(FRRobot& robot, Gripper& gripper, Cam& cam) {
    // [prepare] home pose, values that stay zero, positions of $what
    JointPos home($home);
    ExaxisPos axis{};
    DescPose zero{};
    DescPose from{};
    DescPose to{};
    cam.locate("$a", &from);
    cam.locate("$b", &to);
    DescPose from_up = from;
    from_up.tran.z = $carry_z;
    DescPose to_up = to;
    to_up.tran.z = $carry_z;

    // [prepare] go home and open the gripper
    robot.MoveJ(&home, $tool, $user, $joint_use, 100, 100, &axis, -1, 0, &zero);
    gripper.open();

    // [1] "$words1": $note1
    robot.MoveL(&from_up, $tool, $user, $linear_fast, 100, 100, -1, 0, &axis, 0, 0, &zero);
    robot.MoveL(&from, $tool, $user, $linear_slow, 100, 100, -1, 0, &axis, 0, 0, &zero);
    gripper.close();
    robot.MoveL(&from_up, $tool, $user, $linear_slow, 100, 100, -1, 0, &axis, 0, 0, &zero);

    // [$n2] "$words2": $note2
    robot.MoveL(&to_up, $tool, $user, $linear_fast, 100, 100, -1, 0, &axis, 0, 0, &zero);
    robot.MoveL(&to, $tool, $user, $linear_slow, 100, 100, -1, 0, &axis, 0, 0, &zero);
    gripper.open();
    robot.MoveL(&to_up, $tool, $user, $linear_slow, 100, 100, -1, 0, &axis, 0, 0, &zero);

    // [finish] go home
    robot.MoveJ(&home, $tool, $user, $joint_use, 100, 100, &axis, -1, 0, &zero);
}
