#include "motion.h"

void motion(Robot& robot, Gripper&, Cam&) {
    robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60);
    volatile int i = 0;
    while (true) i = i + 1;
}
