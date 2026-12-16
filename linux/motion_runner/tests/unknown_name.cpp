#include "motion.h"

void motion(Robot& robot, Gripper&, Cam& cam) {
    posx p = cam.locate("purple_cube");
    robot.movel(p, 150, 150);  // 불리면 안 된다
}
