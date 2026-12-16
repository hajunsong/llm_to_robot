#include "motion.h"

void motion(Robot& robot, Gripper& gripper, Cam&) {
    robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60);
    volatile int zero = 0;
    volatile int x = 10 / zero;
    (void)x;
    gripper.open();
}
