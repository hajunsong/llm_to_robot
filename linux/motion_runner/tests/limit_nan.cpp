#include <cmath>

#include "motion.h"

void motion(Robot& robot, Gripper& gripper, Cam&) {
    robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60);
    robot.movel(posx(NAN, 0, 300, 0, 180, 0), 150, 150);
    gripper.open();  // 불리면 안 된다
}
