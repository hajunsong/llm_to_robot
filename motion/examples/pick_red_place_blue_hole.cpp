// 사람이 쓴 기준 예제: "pick red cube, place blue hole"
#include "motion.h"

void motion(Robot& robot, Gripper& gripper, Cam& cam) {
    posj home = posj(0, 0, 90, 0, 90, 0);
    posx cube = cam.locate("red_cube");
    posx hole = cam.locate("blue_hole");
    posx cube_up = posx(cube.x, cube.y, cube.z + 100, 0, 180, 0);
    posx hole_up = posx(hole.x, hole.y, hole.z + 100, 0, 180, 0);

    robot.movej(home, 60, 60);
    gripper.open();
    robot.movel(cube_up, 150, 150);
    robot.movel(cube, 50, 50);
    gripper.close();
    robot.movel(cube_up, 50, 50);
    robot.movel(hole_up, 150, 150);
    robot.movel(hole, 50, 50);
    gripper.open();
    robot.movel(hole_up, 50, 50);
    robot.movej(home, 60, 60);
}
