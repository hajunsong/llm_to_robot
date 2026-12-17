// LLM 이 쓰는 코드가 포함하는 헤더. 생성된 코드는 void motion(Robot& robot, Gripper& gripper, Cam& cam) 하나만 정의한다.
// 동작이 하나라도 실패하면 예외로 빠져나와 나머지 동작은 실행되지 않는다. 예외는 so 밖으로 나가지 않는다.
#ifndef MOTION_H
#define MOTION_H

#include <exception>
#include <stdexcept>
#include <string>

#include "motion_abi.h"

// posj, posx, movej, movel 의 이름과 인자 순서는 두산 프로그래밍 매뉴얼(V3.4.0)의 2.1.1, 2.1.2, 2.3.1, 2.3.2 를 따른다.

// 관절각 [deg]
struct posj {
    double j1, j2, j3, j4, j5, j6;
    posj(double j1 = 0, double j2 = 0, double j3 = 0, double j4 = 0, double j5 = 0, double j6 = 0)
        : j1(j1), j2(j2), j3(j3), j4(j4), j5(j5), j6(j6) {}
};

// 로봇 베이스 기준 손끝 위치 [mm] 와 방향 [deg, Euler ZYZ]. 그리퍼가 아래를 향하면 (회전각, 180, 0)
struct posx {
    double x, y, z, a, b, c;
    posx(double x = 0, double y = 0, double z = 0, double a = 0, double b = 0, double c = 0)
        : x(x), y(y), z(z), a(a), b(b), c(c) {}
};

inline void motion_check(int result, const char* what) {
    if (result != 0) throw std::runtime_error(std::string(what) + " 실패");
}

// 로봇 팔. 매뉴얼처럼 성공하면 0 을 돌려주고, 실패하면 예외가 난다
class Robot {
public:
    explicit Robot(const MotionApi* api) : api_(api) {}

    // 관절 이동. vel [deg/s], acc [deg/s^2]
    int movej(const posj& pos, double vel, double acc) {
        const double joint[6] = {pos.j1, pos.j2, pos.j3, pos.j4, pos.j5, pos.j6};
        motion_check(api_->movej(api_->ctx, joint, vel, acc), "movej");
        return 0;
    }

    // 직선 이동. vel [mm/s], acc [mm/s^2]
    int movel(const posx& pos, double vel, double acc) {
        const double pose[6] = {pos.x, pos.y, pos.z, pos.a, pos.b, pos.c};
        motion_check(api_->movel(api_->ctx, pose, vel, acc), "movel");
        return 0;
    }

private:
    const MotionApi* api_;
};

// 그리퍼. 로봇 팔과 별개의 장치다
class Gripper {
public:
    explicit Gripper(const MotionApi* api) : api_(api) {}

    void open() { motion_check(api_->gripper(api_->ctx, 0), "gripper.open"); }
    void close() { motion_check(api_->gripper(api_->ctx, 1), "gripper.close"); }

private:
    const MotionApi* api_;
};

class Cam {
public:
    explicit Cam(const MotionApi* api) : api_(api) {}

    // 물체를 집을 위치, 또는 놓을 위치 (그리퍼가 아래를 향한 방향 포함). 없는 이름이면 중단
    posx locate(const std::string& name) {
        double p[4] = {0, 0, 0, 0};
        if (api_->locate(api_->ctx, name.c_str(), p) != 0) throw std::runtime_error("찾을 수 없음: " + name);
        return posx(p[0], p[1], p[2], p[3], 180, 0);
    }

private:
    const MotionApi* api_;
};

void motion(Robot& robot, Gripper& gripper, Cam& cam);  // 생성된 코드가 정의한다

extern "C" MOTION_EXPORT int run(const MotionApi* api) {
    if (!api || api->version != MOTION_ABI_VERSION) return 2;
    try {
        Robot robot(api);
        Gripper gripper(api);
        Cam cam(api);
        motion(robot, gripper, cam);
        return 0;
    } catch (const std::exception& e) {
        api->log(api->ctx, e.what());
    } catch (...) {
        api->log(api->ctx, "알 수 없는 예외");
    }
    return 1;
}

#endif
