#include "motion.h"

void motion(Robot& robot, Gripper& gripper, Cam&) {
    robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60);
    robot.movel(posx(500, 0, 300, 0, 180, 0), 400, 400);  // 최대 250 mm/s
    gripper.open();           // 불리면 안 된다
}
