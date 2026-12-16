#include "motion.h"

void motion(Robot& robot, Gripper& gripper, Cam&) {
    robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60);
    volatile int* p = nullptr;
    *p = 1;
    gripper.open();
}
