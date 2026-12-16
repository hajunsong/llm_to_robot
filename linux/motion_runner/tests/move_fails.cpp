#include "motion.h"

void motion(Robot& robot, Gripper& gripper, Cam&) {
    robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60);
    robot.movel(posx(500, 0, 599, 0, 180, 0), 150, 150);  // 가짜 로봇은 z = 599 면 실패를 돌려준다
    gripper.open();      // 불리면 안 된다
}
