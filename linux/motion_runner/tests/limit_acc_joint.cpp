#include "motion.h"

void motion(Robot& robot, Gripper& gripper, Cam&) {
    robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 200);  // 가속도 최대 60 deg/s^2
    gripper.open();                                   // 불리면 안 된다
}
