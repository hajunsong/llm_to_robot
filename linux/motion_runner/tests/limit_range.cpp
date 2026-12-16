#include "motion.h"

void motion(Robot& robot, Gripper& gripper, Cam&) {
    robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60);
    robot.movel(posx(950, 0, 300, 0, 180, 0), 150, 150);  // x 최대 900
    gripper.open();      // 불리면 안 된다
}
