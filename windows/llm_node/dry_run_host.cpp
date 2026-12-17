// 모의 실행용 프로그램. 생성된 코드와 함께 링크해, 로봇 없이 호출된 동작만 한 줄씩 찍는다.
// 인자: 이름 x y z 회전각 을 반복
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "motion_abi.h"

extern "C" int run(const MotionApi* api);

static int g_argc;
static char** g_argv;
static int g_calls = 0;
static const int MAX_CALLS = 300;

static int count() { return ++g_calls > MAX_CALLS ? 1 : 0; }
static int movej(void*, const double* j, double v, double a) {
    printf("movej %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f\n", j[0], j[1], j[2], j[3], j[4], j[5], v, a);
    return count();
}
static int movel(void*, const double* p, double v, double a) {
    printf("movel %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f\n", p[0], p[1], p[2], p[3], p[4], p[5], v, a);
    return count();
}
static int gripper(void*, int close) {
    printf("gripper %d\n", close);
    return count();
}
static int locate(void*, const char* name, double* pose) {
    for (int i = 1; i + 4 < g_argc; i += 5) {
        if (strcmp(g_argv[i], name) == 0) {
            for (int k = 0; k < 4; ++k) pose[k] = atof(g_argv[i + 1 + k]);
            return count();
        }
    }
    return 1;
}
static void log_(void*, const char* text) { printf("log %s\n", text); }

int main(int argc, char** argv) {
    g_argc = argc;
    g_argv = argv;
    const MotionApi api = {MOTION_ABI_VERSION, nullptr, movej, movel, gripper, locate, log_};
    const int ret = run(&api);
    printf("end %d %s\n", ret, g_calls > MAX_CALLS ? "too_many_calls" : "ok");
    return 0;
}
