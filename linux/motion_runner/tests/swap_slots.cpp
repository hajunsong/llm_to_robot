// 틀 장면: A_left 와 B_left 의 물체를 서로 바꾼다 (B_right 를 거침). 좌표는 시작할 때 한 번만 묻는다
#include "motion.h"

void motion(Robot& robot, Gripper& gripper, Cam& cam) {
    posj home = posj(0, 0, 90, 0, 90, 0);
    posx a = cam.locate("A_left"), b = cam.locate("B_left"), spare = cam.locate("B_right");
    posx from[3] = {a, b, spare}, to[3] = {spare, a, b};

    robot.movej(home, 60, 60);
    gripper.open();
    for (int i = 0; i < 3; ++i) {
        posx from_up = posx(from[i].x, from[i].y, from[i].z + 100, from[i].a, 180, 0);
        posx to_up = posx(to[i].x, to[i].y, to[i].z + 100, to[i].a, 180, 0);
        robot.movel(from_up, 150, 150);
        robot.movel(from[i], 50, 50);
        gripper.close();
        robot.movel(from_up, 50, 50);
        robot.movel(to_up, 150, 150);
        robot.movel(to[i], 50, 50);
        gripper.open();
        robot.movel(to_up, 50, 50);
    }
    robot.movej(home, 60, 60);
}
