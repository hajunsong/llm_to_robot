// 회전각 91도: 거부되어야 한다
#include "motion.h"
void motion(Robot& robot, Gripper&, Cam& cam) {
    posx c = cam.locate("red_cube");
    robot.movel(posx(c.x, c.y, 300, -90, 180, 0), 100, 100);  // 여기까지는 된다
    robot.movel(posx(c.x, c.y, 300, 91, 180, 0), 100, 100);
}
