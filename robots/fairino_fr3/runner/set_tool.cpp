// 가상 제어기의 공구 좌표를 robot.yaml 의 tool, tool_offset 으로 맞추는 한 번짜리 준비 프로그램.
// 실행기는 이 값이 다르면 시작하지 않는다. 생성된 코드는 공구 좌표를 바꿀 수 없다 (rules.yaml 이 금지).
//   fr_set_tool <robot.yaml> <주소>
// 가상 제어기에만 쓴다: robot.yaml 의 connect.deny 주소와, 하드웨어 버전이 읽히는 제어기(실기)에는 쓰지 않는다.
#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>

#include <robot.h>  // FAIRINO SDK

#include "backend_fairino.h"

int main(int argc, char** argv) {
    using namespace std::chrono_literals;
    if (argc != 3) {
        std::fprintf(stderr, "사용: fr_set_tool <robot.yaml> <주소>\n");
        return 2;
    }
    try {
        const FrInfo info = load_fr_info(argv[1]);
        const std::string host = argv[2];
        for (const std::string& d : info.deny)
            if (d == host) throw std::runtime_error(host + " 는 실기의 기본 주소라서 붙지 않음");
        FRRobot* sdk = new FRRobot;  // 없애지 않는다 (backend_fairino.cpp 의 설명)
        sdk->SetLoggerLevel(1);
        if (sdk->RPC(host.c_str()) != 0) throw std::runtime_error(host + " 에 붙지 못함");
        int result = 0;
        char hw[8][128] = {{0}};
        if (sdk->GetHardwareVersion(hw[0], hw[1], hw[2], hw[3], hw[4], hw[5], hw[6], hw[7]) != 0 || std::strcmp(hw[0], "/") != 0) {
            std::fprintf(stderr, "가상 제어기의 값이 아니라서 바꾸지 않음 (하드웨어 버전 '%s')\n", hw[0]);
            result = 1;
        } else if (const std::string before = fr_tool_mismatch(sdk, info); before.empty()) {
            std::printf("이미 맞음: 공구 %d번\n", info.tool);
        } else {
            std::printf("바꾸기 전: %s\n", before.c_str());
            const auto& t = info.tool_offset;
            DescPose coord(t[0], t[1], t[2], t[3], t[4], t[5]);
            // type 0 (공구), install 0 (로봇 끝), toolID 0, loadNum 0
            const errno_t r = sdk->SetToolCoord(info.tool, &coord, 0, 0, 0, 0);
            std::this_thread::sleep_for(500ms);
            const std::string after = fr_tool_mismatch(sdk, info);
            if (r != 0 || !after.empty()) {
                std::fprintf(stderr, "맞추지 못함 (SetToolCoord %d): %s\n", int(r), after.c_str());
                result = 1;
            } else {
                std::printf("맞춤: 공구 %d번 [%g %g %g %g %g %g]\n", info.tool, t[0], t[1], t[2], t[3], t[4], t[5]);
            }
        }
        sdk->CloseRPC();
        std::this_thread::sleep_for(2s);  // SDK 의 스레드가 다 끝날 때까지
        return result;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 1;
    }
}
