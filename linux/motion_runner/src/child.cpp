// so 하나를 읽어 run() 을 부르는 자식 프로세스. 로봇에 직접 붙지 않고, 함수 호출을 main 에 넘긴다.
// 사용: motion_child <so 경로>   (소켓은 kSocketFd 번으로 물려받는다)
#include <dlfcn.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstdio>
#include <cstring>

#include "motion_abi.h"
#include "protocol.h"
#include "sandbox.h"
#ifdef WITH_DRFL
#include <time.h>

#include <type_traits>

#include <DRFLEx.h>

#include "drfl_wire.h"

// ---- DRFL 코드(run_drfl)가 부르는 두산의 C 함수. 로봇에 붙지 않고 호출을 main 에 넘긴다 ----
namespace {
struct In : DrflBuf {};
struct Out : DrflBuf {
    explicit Out(int32_t id) {
        const Op op = Op::Drfl;
        put(&op, sizeof op);
        put(&id, sizeof id);
    }
    // 답이 올 때까지 기다린다. main 이 거부했거나 호출이 실패했으면 so 로 돌아가지 않고 여기서 끝낸다
    In call() {
        In r;
        r.b.resize(kDrflMaxMessage);
        if (send(kSocketFd, b.data(), b.size(), MSG_NOSIGNAL) != ssize_t(b.size())) _exit(12);
        const ssize_t n = recv(kSocketFd, r.b.data(), r.b.size(), 0);
        if (n < 1) _exit(12);
        r.b.resize(n);
        char status = kDrflDenied;
        r.get(&status, 1);
        if (status != kDrflOk) _exit(kExitDrflStopped);
        return r;
    }
};
void wait_motion();
}  // namespace

namespace DRAFramework {
extern "C" {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#include "drfl_stubs.inc"  // tools/gen_drfl.py 가 두산 헤더에서 만든다
#pragma GCC diagnostic pop
// 연결은 main 이 갖고 있다. so 의 CDRFLEx 는 빈 핸들을 든다
LPROBOTCONTROL _create_robot_control_udp() { return nullptr; }
void _destroy_robot_control_udp(LPROBOTCONTROL) {}
LPROBOTCONTROL _CreateRobotControl() { return nullptr; }
void _DestroyRobotControl(LPROBOTCONTROL) {}
}
}  // namespace DRAFramework

namespace {
// 이동이 끝날 때까지 묻는다. main 은 MuJoCo 팔이 다 따라오고 도착을 확인한 뒤에 0 을 준다
void wait_motion() {
    do {
        const timespec t{0, 10 * 1000000};
        nanosleep(&t, nullptr);
    } while (DRAFramework::_check_motion(nullptr) != 0);
}
}  // namespace
#endif

#ifdef WITH_FAIRINO
#include "child_fairino.inc"  // robots/fairino_fr3/runner
#endif

namespace {

Reply call(const Request& req) {
    Reply rep{};
    if (send(kSocketFd, &req, sizeof req, MSG_NOSIGNAL) != sizeof req ||
        recv(kSocketFd, &rep, sizeof rep, 0) != sizeof rep)
        _exit(12);  // main 이 사라졌다
    return rep;
}

int move(Op op, const double* p, double vel, double acc) {
    Request req{};
    req.op = op;
    std::memcpy(req.v, p, 6 * sizeof(double));
    req.v[6] = vel;
    req.v[7] = acc;
    return call(req).result;
}

int api_movej(void*, const double* joint, double vel, double acc) { return move(Op::MoveJ, joint, vel, acc); }
int api_movel(void*, const double* pose, double vel, double acc) { return move(Op::MoveL, pose, vel, acc); }

int api_gripper(void*, int close) {
    Request req{};
    req.op = Op::Gripper;
    req.arg = close;
    return call(req).result;
}

int api_locate(void*, const char* name, double* pose) {
    Request req{};
    req.op = Op::Locate;
    std::snprintf(req.text, sizeof req.text, "%s", name);
    const Reply rep = call(req);
    if (rep.result == 0) std::memcpy(pose, rep.pose, sizeof rep.pose);
    return rep.result;
}

void api_log(void*, const char* text) {
    Request req{};
    req.op = Op::Log;
    std::snprintf(req.text, sizeof req.text, "%s", text);
    call(req);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) return kExitDlopenFailed;
    prctl(PR_SET_DUMPABLE, 0);  // 코어 덤프를 만들지 않는다 (만드는 데 약 1초 걸린다)
    close_range(kSocketFd + 1, ~0u, 0);  // 실행기의 ROS2 소켓 등을 so 가 쓰지 못하게 닫는다
    if (!enter_sandbox(argv[1])) return kExitSandboxFailed;
    void* so = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
    if (!so) {
        api_log(nullptr, dlerror());
        return kExitDlopenFailed;
    }
    const MotionApi api{MOTION_ABI_VERSION, nullptr, api_movej, api_movel, api_gripper, api_locate, api_log};
    Request done{};
    done.op = Op::Done;
    // run_robot 이 있으면 제조사 SDK 의 로봇 클래스를 그대로 쓰는 코드 (docs/05)
    if (dlsym(so, "run_robot")) {
#ifdef WITH_FAIRINO
        done.arg = reinterpret_cast<RunRobotFn>(dlsym(so, "run_robot"))(&api, g_fr_object);
        std::fflush(nullptr);
        call(done);
        _exit(0);
#else
        return kExitNoDrfl;
#endif
    }
    // run_drfl 이 있으면 DRFL 함수를 그대로 쓰는 코드, 없으면 motion.h 를 쓰는 코드
    auto run = reinterpret_cast<MotionRunFn>(dlsym(so, "run_drfl"));
#ifndef WITH_DRFL
    if (run) return kExitNoDrfl;
#endif
    if (!run) run = reinterpret_cast<MotionRunFn>(dlsym(so, "run"));
    if (!run) {
        api_log(nullptr, dlerror());
        return kExitNoRunSymbol;
    }
    done.arg = run(&api);
    std::fflush(nullptr);
    call(done);
    _exit(0);  // so 의 정리 코드가 결과를 바꾸지 못하게 바로 끝낸다
}
