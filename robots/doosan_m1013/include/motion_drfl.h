// LLM 이 쓴 DRFL 코드가 포함하는 헤더 (docs/04). 생성된 코드는 아래 motion() 하나만 정의하고,
// 로봇 팔은 두산 헤더의 CDRFLEx 를 매뉴얼 그대로 쓴다. 우리 함수(robot.movel)를 쓰는 예전 코드는 motion.h 를 쓴다.
//
// so 와 그것을 읽어 들이는 프로그램(제어PC 의 자식 프로세스, 모델PC 의 모의 실행) 사이의 약속:
// 1. so 는 run_drfl 하나만 내보낸다. 두산 라이브러리를 링크하지 않는다.
// 2. CDRFLEx 의 함수가 부르는 C 함수(_movel, _get_current_posx, _CreateRobotControl ...)는 so 에서 미정의로 남고,
//    읽어 들이는 프로그램이 같은 이름으로 채운다. 그 프로그램이 실행기로 호출을 전달한다.
// 3. 끝날 때까지 기다리는 이동(_movel 등)은 읽어 들이는 프로그램이 비동기 함수와 check_motion 으로 바꿔 보내고,
//    동작이 끝난 뒤 돌아온다.
// 4. 실행기가 거부했거나 실패한 호출은 so 로 돌아오지 않는다. 읽어 들이는 프로그램이 거기서 실행을 끝낸다.
//    (생성된 코드는 반환값을 확인하지 않는다.)
// 5. 좌표는 손끝(TCP) 기준이다. 실행기가 시작할 때 set_tcp 로 손끝 거리를 컨트롤러에 등록한다.
// 6. 그리퍼, 카메라, 기록은 motion_abi.h 의 MotionApi 로 받는다 (gripper, locate, log). movej, movel 칸은 쓰지 않는다.
#ifndef MOTION_DRFL_H
#define MOTION_DRFL_H

// Windows 의 모의 실행에서는 C 함수를 같은 실행 파일 안에서 정의한다
#if defined(_WIN32) && !defined(DRFL_EXPORTS)
#define DRFL_EXPORTS
#endif

#include "DRFLEx.h"  // 두산 API. DRCF_VERSION 은 헤더의 기본값 3

#include <exception>
#include <stdexcept>
#include <string>

#include "motion_abi.h"

using namespace DRAFramework;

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

    // 이름으로 찾은 손끝 자세를 pos 에 채운다: x, y, z [mm], a, b, c [deg, Euler ZYZ]. 그리퍼가 아래를 향한
    // 자세이고 (a = 회전각, b = 180, c = 0), 물체면 집을 때, 놓을 위치면 놓을 때의 자세다. 없는 이름이면 중단
    void locate(const char* name, float pos[6]) {
        double p[4] = {0, 0, 0, 0};
        if (api_->locate(api_->ctx, name, p) != 0) throw std::runtime_error(std::string("찾을 수 없음: ") + name);
        pos[0] = float(p[0]), pos[1] = float(p[1]), pos[2] = float(p[2]);
        pos[3] = float(p[3]), pos[4] = 180, pos[5] = 0;
    }

private:
    const MotionApi* api_;
};

void motion(CDRFLEx& drfl, Gripper& gripper, Cam& cam);  // 생성된 코드가 정의한다

// 0: 끝까지 수행, 1: 그리퍼나 카메라의 실패로 중단, 2: 버전 불일치
extern "C" MOTION_EXPORT int run_drfl(const MotionApi* api) {
    if (!api || api->version != MOTION_ABI_VERSION) return 2;
    try {
        CDRFLEx drfl;  // _CreateRobotControl 은 읽어 들이는 프로그램이 채운다. 연결은 실행기가 이미 갖고 있다
        Gripper gripper(api);
        Cam cam(api);
        motion(drfl, gripper, cam);
        return 0;
    } catch (const std::exception& e) {
        api->log(api->ctx, e.what());
    } catch (...) {
        api->log(api->ctx, "알 수 없는 예외");
    }
    return 1;
}

#endif
