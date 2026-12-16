#include "motion.h"

// 홈에서 먼 곳까지 천천히 간다. 도중에 자식을 죽여 로봇이 멈추는지 본다
void motion(Robot& robot, Gripper&, Cam&) {
    robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60);
    robot.movel(posx(600, -300, 400, 0, 180, 0), 50, 50);
    robot.movel(posx(600, 300, 400, 0, 180, 0), 50, 50);
}
