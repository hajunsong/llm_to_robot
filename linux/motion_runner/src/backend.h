// 동작을 실제로 하는 쪽. main 프로세스 안에서 돈다.
#pragma once
#include <array>
#include <functional>
#include <map>
#include <memory>
#include <string>

// 실행을 계속해도 되면 true. 자식이 죽었거나 시간이 넘었거나 정지 명령이 오면 false
using KeepGoing = std::function<bool()>;

class Backend {
public:
    virtual ~Backend() = default;
    // 모두 동작이 끝난 뒤 돌아온다. 0: 성공. 실패하면 error 에 이유를 남긴다
    virtual int movej(const double* joint, double vel, double acc, const KeepGoing& ok) = 0;
    virtual int movel(const double* pose, double vel, double acc, const KeepGoing& ok) = 0;
    virtual int gripper(int close, const KeepGoing& ok) = 0;
    // 자세와 x, y 는 그대로 두고 dz [mm] 만큼 곧게 올린다
    virtual int lift(double dz, const KeepGoing& ok) = 0;
    // 지금 손끝 위치 [mm]
    virtual bool tip(double* xyz) = 0;
    // 시뮬레이션의 물체를 옮긴다. 이름 → 중심 x, y, z [mm], 방향 [deg]. 할 수 없으면 false
    virtual bool place_objects(const std::map<std::string, std::array<double, 4>>&) {
        error = "시뮬레이션에서만 됨";
        return false;
    }
    // 동작 중이면 로봇을 멈춘다
    virtual void stop() = 0;

    std::string error;
};

// 로봇 없이 호출만 찍는 가짜. move_time: 이동 하나에 걸리는 시간 [s]
std::unique_ptr<Backend> make_fake_backend(double move_time);
