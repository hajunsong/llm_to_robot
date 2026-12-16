#include "motion.h"

void motion(Robot& robot, Gripper&, Cam&) {
    while (true) robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60);
}
