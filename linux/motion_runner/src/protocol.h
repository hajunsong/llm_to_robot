// main 과 자식 프로세스 사이의 메시지 (같은 PC 의 socketpair, SOCK_SEQPACKET)
#pragma once
#include <cstdint>

// Drfl: DRFL 함수 호출 하나. 이 메시지는 길이가 정해져 있지 않다 (drfl_wire.h)
enum class Op : int32_t { MoveJ, MoveL, Gripper, Locate, Log, Done, Drfl };

struct Request {
    Op op;
    int32_t arg;     // Gripper: close, Done: run() 이 돌려준 값
    double v[8];     // MoveJ/MoveL: 값 6개, vel, acc
    char text[512];  // Locate: 이름, Log: 내용
};

struct Reply {
    int32_t result;
    double pose[4];  // Locate: 손끝 x, y, z [mm], 회전각 [deg]
};

// so 를 읽지 못했을 때 자식의 종료 코드
constexpr int kExitDlopenFailed = 10;
constexpr int kExitNoRunSymbol = 11;
constexpr int kExitSandboxFailed = 13;
constexpr int kExitDrflStopped = 14;  // 실행기가 DRFL 호출을 거부했거나 호출이 실패해서 끝냄
constexpr int kExitNoDrfl = 15;       // DRFL 코드를 실행할 수 없게 빌드된 자식
constexpr int kSocketFd = 3;  // 자식이 물려받는 소켓 번호
