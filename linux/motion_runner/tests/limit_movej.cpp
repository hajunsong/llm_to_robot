#include "motion.h"

void motion(Robot& robot, Gripper& gripper, Cam&) {
    robot.movej(posj(30, 0, 90, 0, 90, 0), 60, 60);  // 홈 자세가 아니다
    gripper.open();              // 불리면 안 된다
}
