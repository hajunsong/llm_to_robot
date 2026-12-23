// 자식 프로세스(child.cpp)에 들어가는 두산 쪽 코드. 생성된 코드(run_drfl)가 부르는 두산의 C 함수를
// 같은 이름으로 정의해, 로봇에 붙지 않고 호출을 실행기에 넘긴다. 자식은 DRFL 라이브러리를 링크하지 않는다.
#include <time.h>

#include <type_traits>

#include <DRFLEx.h>

#include "wire.h"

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
#include "stubs_doosan.inc"  // gen_doosan.py 가 두산 헤더에서 만든다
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
