// LLM 이 쓴 FAIRINO 코드가 포함하는 헤더 (docs/05). 생성된 코드는 아래 motion() 하나만 정의하고,
// 로봇 팔은 FAIRINO SDK 의 FRRobot 을 매뉴얼 그대로 쓴다.
//
// so 와 그것을 읽어 들이는 프로그램(제어PC 의 자식 프로세스, 모델PC 의 모의 실행) 사이의 약속:
// 1. so 는 run_robot 하나만 내보낸다. FAIRINO 라이브러리를 링크하지 않는다.
// 2. FRRobot 의 함수(MoveJ, GetActualTCPPose ...)는 so 에서 미정의로 남고, 읽어 들이는 프로그램이 같은 이름으로
//    채운다. 그 프로그램이 실행기로 호출을 전달한다.
// 3. FRRobot 객체는 읽어 들이는 프로그램이 만들어 주소를 넘긴다. so 는 그 객체를 만들거나 없애지 않고 멤버를
//    건드리지 않는다. so(libc++)와 읽어 들이는 프로그램(libstdc++)에서 객체의 배치가 다를 수 있기 때문이다.
// 4. 인자에 std::vector, std::string 이 든 함수는 쓸 수 없다 (두 쪽의 심볼 이름이 다르다). 규칙 파일이 막는다.
// 5. 끝날 때까지 기다리는 이동은 읽어 들이는 프로그램이 동작이 끝난 뒤 돌려준다.
// 6. 규칙이 거부한 호출, 통신 오류(음수 반환), 0 이 아닌 값을 돌려준 이동 함수는 so 로 돌아오지 않는다.
//    읽어 들이는 프로그램이 거기서 실행을 끝낸다. 그래서 생성된 코드는 이동 함수의 반환값을 확인하지 않는다.
//    읽기 함수가 돌려준 양수(제어기의 오류 번호)는 so 에 그대로 돌아온다.
// 7. 그리퍼, 카메라, 기록은 motion_abi.h 의 MotionApi 로 받는다 (gripper, locate, log). movej, movel 칸은 쓰지 않는다.
#ifndef MOTION_ROBOT_H
#define MOTION_ROBOT_H

#include "robot.h"  // FAIRINO SDK. 버전은 robots/fairino_fr3/robot.yaml 의 sdk

#include <exception>
#include <stdexcept>
#include <string>

#include "motion_abi.h"

// 그리퍼. 로봇 팔과 별개의 장치다. 실패하면 예외로 빠져나와 나머지 동작은 실행되지 않는다
class Gripper {
public:
    explicit Gripper(const MotionApi* api) : api_(api) {}

    void open() { check(api_->gripper(api_->ctx, 0), "gripper.open"); }
    void close() { check(api_->gripper(api_->ctx, 1), "gripper.close"); }

private:
    static void check(int result, const char* what) {
        if (result != 0) throw std::runtime_error(std::string(what) + " 실패");
    }
    const MotionApi* api_;
};

class Cam {
public:
    explicit Cam(const MotionApi* api) : api_(api) {}

    // 이름으로 찾은 손끝 자세를 pose 에 채운다: x, y, z [mm], rx, ry, rz [deg, 고정축 XYZ]. 그리퍼가 아래를 향한
    // 자세이고, 물체면 집을 때, 놓을 위치면 놓을 때의 자세다. 없는 이름이면 중단
    void locate(const char* name, DescPose* pose) {
        double p[4] = {0, 0, 0, 0};
        if (api_->locate(api_->ctx, name, p) != 0) throw std::runtime_error(std::string("찾을 수 없음: ") + name);
        pose->tran.x = p[0], pose->tran.y = p[1], pose->tran.z = p[2];
        // 아래를 보는 자세 (robot.yaml 의 down, 2026-12-23 에 시뮬레이터에서 확인). yaw 의 부호를 두산과 맞추는 것은 재기 전
        pose->rpy.rx = 180, pose->rpy.ry = 0, pose->rpy.rz = p[3];
    }

private:
    const MotionApi* api_;
};

void motion(FRRobot& robot, Gripper& gripper, Cam& cam);  // 생성된 코드가 정의한다

// robot: 읽어 들이는 프로그램이 만든 FRRobot 객체의 주소
// 0: 끝까지 수행, 1: 그리퍼나 카메라의 실패로 중단, 2: 버전 불일치
extern "C" MOTION_EXPORT int run_robot(const MotionApi* api, void* robot) {
    if (!api || !robot || api->version != MOTION_ABI_VERSION) return 2;
    try {
        Gripper gripper(api);
        Cam cam(api);
        motion(*static_cast<FRRobot*>(robot), gripper, cam);
        return 0;
    } catch (const std::exception& e) {
        api->log(api->ctx, e.what());
    } catch (...) {
        api->log(api->ctx, "알 수 없는 예외");
    }
    return 1;
}

#endif
