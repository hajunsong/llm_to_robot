// 동작을 실제로 하는 쪽. main 프로세스 안에서 돈다.
#pragma once
#include <array>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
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
    // 로봇에 정지를 보낸다. 쉬는 중에 불러도 된다. 보냈으면 true
    virtual bool stop() = 0;
    // 지금 관절값 [deg]
    virtual bool joints(double*) { return false; }
    // 관절값 [deg] 이 주어졌을 때의 손끝 자세 x, y, z [mm], a, b, c [deg]. 로봇은 움직이지 않는다. 구할 수 없으면 false
    virtual bool tip_pose_at(const double*, double*) { return false; }
    // 조그를 시작한다. axis, reference 는 두산의 JOG_AXIS, MOVE_REFERENCE. speed [%] 의 부호가 방향.
    // 시작한 뒤 jog_keep() 을 계속 불러야 움직이고, 멈출 때는 stop() 을 부른다
    virtual bool jog_start(int, int, double) {
        error = "이 연결에서는 조그를 할 수 없음";
        return false;
    }
    virtual void jog_keep() {}
    // 로봇 컨트롤러와 연결되어 있고 제어권이 있는지, 가상 로봇인지. /motion/robot 을 내는 스레드에서도 부른다
    virtual bool connected() { return true; }
    virtual bool is_virtual() { return true; }

    // ---- 제조사 SDK 의 함수를 그대로 쓰는 코드의 실행(robots/<이름>/runner)이 쓰는 것 ----
    // SDK 객체와, 그 함수를 한 번에 하나씩 부르게 하는 잠금. 없으면 둘 다 nullptr
    struct SdkLink {
        void* object = nullptr;
        std::mutex* mutex = nullptr;
    };
    virtual SdkLink sdk() { return {}; }

    // ---- DRFL 코드 실행(pass_doosan.cpp)이 쓰는 것. DRFL 연결에서만 된다 ----
    // 컨트롤러 핸들과, DRFL 을 한 번에 하나씩 부르게 하는 잠금. 없으면 둘 다 nullptr
    struct DrflLink {
        void* handle = nullptr;
        std::mutex* mutex = nullptr;
    };
    virtual DrflLink drfl() { return {}; }
    // 손끝을 컨트롤러의 TCP 로 등록하고 지운다. 등록한 동안 DRFL 의 좌표는 손끝 기준이다
    virtual bool tool_begin() { return true; }
    virtual void tool_end() {}
    // 지금 손끝 자세 x, y, z [mm], a, b, c [deg]. tool_begin 뒤에만 손끝이다
    virtual bool pose(double*) { return false; }
    // 바로 돌아오는 이동 명령(send)을 보낸다. 끝났는지는 motion_poll 로 묻는다.
    // target: 도착했는지 볼 목표. Joint 는 관절 6개 [deg], Pose 는 손끝 자세 6개. None 이면 보지 않는다
    enum class Arrive { None, Joint, Pose };
    virtual bool motion_begin(const std::function<bool()>&, Arrive, const double*) {
        error = "이 연결에서는 DRFL 코드를 실행할 수 없음";
        return false;
    }
    // 2: 아직 움직이는 중 (MuJoCo 팔이 따라오는 중 포함), 0: 끝, -1: 실패 (error 에 이유)
    virtual int motion_poll() { return 0; }
    virtual bool motion_active() { return false; }

    std::string error;
};

// 로봇 없이 호출만 찍는 가짜. move_time: 이동 하나에 걸리는 시간 [s]
std::unique_ptr<Backend> make_fake_backend(double move_time);
