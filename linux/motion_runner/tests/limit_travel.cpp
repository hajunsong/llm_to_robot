#include "motion.h"

void motion(Robot& robot, Gripper& gripper, Cam&) {
    robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60);
    robot.movel(posx(500, 0, 200, 0, 180, 0), 150, 150);
    robot.movel(posx(500, 0, 80, 0, 180, 0), 150, 150);   // 아래로만 가는 것은 된다
    robot.movel(posx(500, 100, 80, 0, 180, 0), 150, 150);  // 낮은 높이에서 옆으로
    gripper.open();       // 불리면 안 된다
}
