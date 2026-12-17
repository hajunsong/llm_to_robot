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
    auto run = reinterpret_cast<MotionRunFn>(dlsym(so, "run"));
    if (!run) {
        api_log(nullptr, dlerror());
        return kExitNoRunSymbol;
    }
    const MotionApi api{MOTION_ABI_VERSION, nullptr, api_movej, api_movel, api_gripper, api_locate, api_log};

    Request done{};
    done.op = Op::Done;
    done.arg = run(&api);
    std::fflush(nullptr);
    call(done);
    _exit(0);  // so 의 정리 코드가 결과를 바꾸지 못하게 바로 끝낸다
}
