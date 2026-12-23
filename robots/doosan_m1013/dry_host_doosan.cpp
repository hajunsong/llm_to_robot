// DRFL 코드의 모의 실행 프로그램. 생성된 코드와 함께 링크해, 로봇 없이 호출만 JSON 한 줄씩 찍는다.
// CDRFLEx 가 부르는 C 함수는 dry_run_doosan.py 가 헤더에서 만든 stubs_doosan.inc 가 채운다 (맨 아래에서 포함).
//
// 인자: 시작 관절 6, 시작 손끝 6, 홈 관절 6, 홈 손끝 6 (모르는 값은 nan), 그 뒤로 이름 x y z 회전각 을 반복
//
// 흉내 내는 상태: 손끝 자세와 관절값. 팔 치수를 모르므로 서로 바꾸지는 못한다.
// - 좌표로 가는 이동 뒤에는 손끝만 알고, 관절로 가는 이동 뒤에는 관절만 안다 (홈 자세면 손끝도 안다)
// - 모르는 값을 읽으면 nan 을 돌려주고 "unknown" 을 찍는다
#ifndef DRFL_EXPORTS
#define DRFL_EXPORTS
#endif
#include "DRFLEx.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <type_traits>

#include "motion_abi.h"

using namespace DRAFramework;

extern "C" int run_drfl(const MotionApi* api);

namespace {

int g_argc;
char** g_argv;
int g_calls = 0;
const int MAX_CALLS = 300;
const int kNames = 25;  // 이름과 좌표가 시작하는 인자 번호

struct State {
    double tip[6], joint[6];
    bool tip_known, joint_known;
} g_now, g_home;

bool known(const double* v, int n) {
    for (int i = 0; i < n; ++i)
        if (std::isnan(v[i])) return false;
    return true;
}

void value(double v) {
    if (std::isfinite(v)) printf("%.4f", v);
    else printf("null");
}

void list(const double* v, int n, bool ok) {
    if (!ok) {
        printf("null");
        return;
    }
    printf("[");
    for (int i = 0; i < n; ++i) {
        if (i) printf(",");
        value(v[i]);
    }
    printf("]");
}

void finish(int ret, const char* why) {
    printf("{\"f\":\"end\",\"result\":%d,\"why\":\"%s\"}\n", ret, why);
    fflush(stdout);
}

// 호출 하나의 시작. 부르기 전의 상태를 같이 찍는다
void begin(const char* name) {
    if (++g_calls > MAX_CALLS) {
        finish(1, "too_many_calls");
        exit(0);
    }
    printf("{\"f\":\"%s\",\"tip\":", name);
    list(g_now.tip, 6, g_now.tip_known);
    printf(",\"joint\":");
    list(g_now.joint, 6, g_now.joint_known);
}

void num(const char* key, double v) {
    printf(",\"%s\":", key);
    value(v);
}

void arr(const char* key, const float* p, int n) {
    printf(",\"%s\":[", key);
    for (int i = 0; i < n; ++i) {
        if (i) printf(",");
        value(p[i]);
    }
    printf("]");
}

void arr2(const char* key, const float* p, int rows, int cols) {
    printf(",\"%s\":[", key);
    for (int r = 0; r < rows; ++r) {
        printf(r ? ",[" : "[");
        for (int c = 0; c < cols; ++c) {
            if (c) printf(",");
            value(p[r * cols + c]);
        }
        printf("]");
    }
    printf("]");
}

void text(const char* key, const char* s) {
    printf(",\"%s\":\"", key);
    for (; s && *s; ++s)
        if (*s == '"' || *s == '\\') printf("\\%c", *s);
        else if ((unsigned char)*s >= 0x20) putchar(*s);
    printf("\"");
}

void posb(const char* key, const MOVE_POSB* p, int n) {
    printf(",\"%s\":[", key);
    for (int i = 0; i < n; ++i) {
        printf("%s{\"type\":%d,\"radius\":%.4f,\"pos\":[", i ? "," : "", int(p[i]._iBlendType), p[i]._fBlendRad);
        for (int r = 0; r < 2; ++r) {
            printf(r ? ",[" : "[");
            for (int c = 0; c < NUM_TASK; ++c) {
                if (c) printf(",");
                value(p[i]._fTargetPos[r][c]);
            }
            printf("]");
        }
        printf("]}");
    }
    printf("]");
}

void end_() { printf("}\n"); }

// 돌려줄 값이 따로 없는 함수: bool 은 성공, 포인터는 0 으로 채운 값, 나머지는 0
template <class T>
T zero() {
    if constexpr (std::is_same_v<T, bool>) {
        return true;
    } else if constexpr (std::is_same_v<T, const char*>) {
        return "";
    } else if constexpr (std::is_pointer_v<T>) {
        static std::remove_const_t<std::remove_pointer_t<T>> empty{};
        return &empty;
    } else {
        return T{};
    }
}

// ---- 상태를 바꾸는 이동 ----
bool same(const double* a, const double* b) {
    for (int i = 0; i < 6; ++i)
        if (std::fabs(a[i] - b[i]) > 0.01) return false;
    return true;
}

void to_joint(const float* pos, int mode) {
    for (int i = 0; i < 6; ++i) g_now.joint[i] = mode == MOVE_MODE_RELATIVE ? g_now.joint[i] + pos[i] : pos[i];
    g_now.joint_known = mode != MOVE_MODE_RELATIVE || g_now.joint_known;
    g_now.tip_known = g_now.joint_known && g_home.tip_known && same(g_now.joint, g_home.joint);
    if (g_now.tip_known) memcpy(g_now.tip, g_home.tip, sizeof g_now.tip);
}

void to_tip(const float* pos, int mode, int reference) {
    const bool was = g_now.tip_known;
    g_now.joint_known = false;
    g_now.tip_known = reference == MOVE_REFERENCE_BASE && (mode == MOVE_MODE_ABSOLUTE || was);
    for (int i = 0; i < 6; ++i) g_now.tip[i] = mode == MOVE_MODE_RELATIVE ? g_now.tip[i] + pos[i] : pos[i];
}

void lose_pose() { g_now.tip_known = g_now.joint_known = false; }

// ---- 상태를 읽는 함수 ----
LPROBOT_TASK_POSE task_pose() {
    static ROBOT_TASK_POSE out;
    for (int i = 0; i < 6; ++i) out._fTargetPos[i] = g_now.tip_known ? float(g_now.tip[i]) : NAN;
    out._iTargetSol = 2;
    if (!g_now.tip_known) printf(",\"unknown\":true");
    return &out;
}

LPROBOT_POSE joint_pose() {
    static ROBOT_POSE out;
    for (int i = 0; i < 6; ++i) out._fPosition[i] = g_now.joint_known ? float(g_now.joint[i]) : NAN;
    if (!g_now.joint_known) printf(",\"unknown\":true");
    return &out;
}

LPROBOT_POSE space_pose(int space) {
    static ROBOT_POSE out;
    const bool ok = space == ROBOT_SPACE_JOINT ? g_now.joint_known : g_now.tip_known;
    const double* from = space == ROBOT_SPACE_JOINT ? g_now.joint : g_now.tip;
    for (int i = 0; i < 6; ++i) out._fPosition[i] = ok ? float(from[i]) : NAN;
    if (!ok) printf(",\"unknown\":true");
    return &out;
}

// ikin: 실제 DRFL 처럼 부를 때마다 같은 버퍼를 돌려준다. 풀이는 여기서 구하지 못하므로 몇 번째 호출인지를 값으로 넣는다
// (0.001, 0.002, ...). 결과를 그때그때 복사하지 않고 나중에 한꺼번에 읽은 코드는 모두 마지막 값이 되어 구별된다
LPROBOT_POSE ikin_result() {
    static ROBOT_POSE out;
    static int count = 0;
    ++count;
    for (int i = 0; i < 6; ++i) out._fPosition[i] = 0.001f * count;
    return &out;
}

// ---- 그리퍼, 카메라 ----
int gripper(void*, int close) {
    begin("gripper");
    num("close", close);
    end_();
    return 0;
}

int locate(void*, const char* name, double* pose) {
    begin("locate");
    text("name", name);
    for (int i = kNames; i + 4 < g_argc; i += 5) {
        if (strcmp(g_argv[i], name) == 0) {
            for (int k = 0; k < 4; ++k) pose[k] = atof(g_argv[i + 1 + k]);
            end_();
            return 0;
        }
    }
    printf(",\"missing\":true");
    end_();
    return 1;
}

void log_(void*, const char* s) {
    printf("{\"f\":\"log\"");
    text("text", s);
    end_();
}

void read6(double* out, int first) {
    for (int i = 0; i < 6; ++i) out[i] = first + i < g_argc ? atof(g_argv[first + i]) : NAN;
}

}  // namespace

#include "stubs_doosan.inc"

int main(int argc, char** argv) {
    g_argc = argc;
    g_argv = argv;
    read6(g_now.joint, 1);
    read6(g_now.tip, 7);
    read6(g_home.joint, 13);
    read6(g_home.tip, 19);
    g_now.joint_known = known(g_now.joint, 6);
    g_now.tip_known = known(g_now.tip, 6);
    g_home.joint_known = known(g_home.joint, 6);
    g_home.tip_known = known(g_home.tip, 6);
    const MotionApi api = {MOTION_ABI_VERSION, nullptr, nullptr, nullptr, gripper, locate, log_};
    const int ret = run_drfl(&api);
    finish(ret, "ok");
    return 0;
}
