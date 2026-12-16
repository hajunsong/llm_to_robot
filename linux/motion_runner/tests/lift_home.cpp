#include "motion.h"

void motion(Robot& robot, Gripper&, Cam&) {
    robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60);
    robot.movel(posx(500, 0, 200, 0, 180, 0), 150, 150);
    robot.movel(posx(500, 0, 80, 0, 180, 0), 150, 150);
    robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60);  // 실행기가 먼저 110 mm 까지 곧게 올린 뒤 간다
}
