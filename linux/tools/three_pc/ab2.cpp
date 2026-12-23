// A 의 두 칸에 있는 원기둥을 B 의 같은 쪽 칸으로 옮긴다 (DRFL 직접 호출)
#include "motion_drfl.h"
static void one(CDRFLEx& drfl, Gripper& gripper, Cam& cam, const char* from_name, const char* to_name) {
    float from[6], to[6];
    cam.locate(from_name, from);
    cam.locate(to_name, to);
    float from_up[6] = {from[0], from[1], from[2] + 100, from[3], 180, 0}, from_dn[6] = {from[0], from[1], from[2], from[3], 180, 0};
    float to_up[6] = {to[0], to[1], to[2] + 100, to[3], 180, 0}, to_dn[6] = {to[0], to[1], to[2], to[3], 180, 0};
    float fast[2] = {150, 150}, slow[2] = {50, 50};
    gripper.open();
    drfl.movel(from_up, fast, fast);
    drfl.movel(from_dn, slow, slow);
    gripper.close();
    drfl.movel(from_up, slow, slow);
    drfl.movel(to_up, fast, fast);
    drfl.movel(to_dn, slow, slow);
    gripper.open();
    drfl.movel(to_up, slow, slow);
}
void motion(CDRFLEx& drfl, Gripper& gripper, Cam& cam) {
    one(drfl, gripper, cam, "A_left", "B_left");
    one(drfl, gripper, cam, "A_right", "B_right");
}
