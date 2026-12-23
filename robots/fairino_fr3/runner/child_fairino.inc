// 자식 프로세스(child.cpp)에 들어가는 FAIRINO 쪽 코드. 생성된 코드(run_robot)가 부르는 FRRobot 의 함수를
// 같은 이름으로 정의해, 로봇에 붙지 않고 호출을 실행기에 넘긴다. 자식은 FAIRINO 라이브러리를 링크하지 않는다.
#include <time.h>

#include <robot.h>  // FAIRINO SDK 의 헤더 (선언만 쓴다)

#include "wire_fairino.h"

namespace {
struct FrIn : DrflBuf {};
struct FrOut : DrflBuf {
    explicit FrOut(int32_t id) {
        const Op op = Op::Drfl;
        put(&op, sizeof op);
        put(&id, sizeof id);
    }
    // 답이 올 때까지 기다린다. 실행기가 거부했거나 호출이 실패했으면 so 로 돌아가지 않고 여기서 끝낸다.
    // 이동은 실행기가 "움직이는 중" 이라고 답하고, 끝났다고 할 때까지 여기서 다시 묻는다
    FrIn call() {
        const std::vector<char>* message = &b;
        FrOut* poll = nullptr;
        for (;;) {
            FrIn r;
            r.b.resize(kDrflMaxMessage);
            if (send(kSocketFd, message->data(), message->size(), MSG_NOSIGNAL) != ssize_t(message->size())) _exit(12);
            const ssize_t n = recv(kSocketFd, r.b.data(), r.b.size(), 0);
            if (n < 1) _exit(12);
            r.b.resize(n);
            char status = kFrDenied;
            r.get(&status, 1);
            if (status == kFrOk) return r;
            if (status != kFrMoving) _exit(kExitDrflStopped);
            const timespec t{0, 10 * 1000000};
            nanosleep(&t, nullptr);
            static FrOut ask(kFrPoll);
            poll = &ask;
            message = &poll->b;
        }
    }
};
}  // namespace

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#include "stubs_fairino.inc"  // gen_fairino.py 가 SDK 의 헤더에서 만든다
#pragma GCC diagnostic pop

namespace {
// so 는 받은 주소를 FRRobot 의 함수에 this 로 넘기기만 하고, 위의 함수들은 this 를 쓰지 않는다
alignas(16) char g_fr_object[64];
using RunRobotFn = int (*)(const MotionApi*, void*);
}  // namespace
