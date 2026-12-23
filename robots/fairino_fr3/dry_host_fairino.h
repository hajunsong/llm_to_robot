// 모의 실행 프로그램의 로봇과 무관한 부분. 로봇 묶음의 dry_host.cpp 가 포함한다 (dry_run_fairino.py 가 빌드한다).
// 생성된 코드와 함께 링크해, 로봇 없이 호출만 JSON 한 줄씩 찍는다. 제조사의 형과 함수는 여기 적지 않는다.
//
// 인자: 시작 관절 6, 시작 손끝 6, 홈 관절 6, 홈 손끝 6 (모르는 값은 nan), 그 뒤로 이름 x y z 회전각 을 반복
//
// 흉내 내는 상태: 손끝 자세 6값(그 로봇의 표현 그대로)과 관절값. 팔 치수를 모르므로 서로 바꾸지는 못한다.
// - 좌표로 가는 이동 뒤에는 손끝만 알고, 관절로 가는 이동 뒤에는 관절만 안다 (홈 자세면 손끝도 안다)
// - 모르는 값을 읽으면 nan 을 돌려주고 "unknown" 을 찍는다
#ifndef ROBOT_DRY_HOST_H
#define ROBOT_DRY_HOST_H

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "motion_abi.h"

namespace dry {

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

template <class T>
void arr(const char* key, const T* p, int n) {
    printf(",\"%s\":", key);
    if (!p) {
        printf("null");
        return;
    }
    printf("[");
    for (int i = 0; i < n; ++i) {
        if (i) printf(",");
        value(double(p[i]));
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

void unknown() { printf(",\"unknown\":true"); }

void end_() { printf("}\n"); }

bool same(const double* a, const double* b) {
    for (int i = 0; i < 6; ++i)
        if (std::fabs(a[i] - b[i]) > 0.01) return false;
    return true;
}

// ---- 상태를 바꾸는 이동. 목표를 "target_joint", "target_tip" 으로 찍어 규칙 검사가 인자 이름을 몰라도 되게 한다 ----
void to_joint(const double* q) {
    arr("target_joint", q, 6);
    memcpy(g_now.joint, q, sizeof g_now.joint);
    g_now.joint_known = known(q, 6);
    g_now.tip_known = g_now.joint_known && g_home.tip_known && g_home.joint_known && same(g_now.joint, g_home.joint);
    if (g_now.tip_known) memcpy(g_now.tip, g_home.tip, sizeof g_now.tip);
}

// line: 손끝이 곧게 가는 이동이면 true
void to_tip(const double* p, bool line) {
    arr("target_tip", p, 6);
    if (line) printf(",\"line\":true");
    memcpy(g_now.tip, p, sizeof g_now.tip);
    g_now.tip_known = known(p, 6);
    g_now.joint_known = false;
}

void lose_pose() { g_now.tip_known = g_now.joint_known = false; }

// ---- 상태를 읽는 함수. 모르면 nan 으로 채우고 "unknown" 을 찍는다 ----
void read_joint(double* out) {
    for (int i = 0; i < 6; ++i) out[i] = g_now.joint_known ? g_now.joint[i] : NAN;
    if (!g_now.joint_known) unknown();
}

void read_tip(double* out) {
    for (int i = 0; i < 6; ++i) out[i] = g_now.tip_known ? g_now.tip[i] : NAN;
    if (!g_now.tip_known) unknown();
}

// 관절값 q 의 손끝 자세. 홈 자세일 때만 안다
void tip_of(const double* q, double* out) {
    const bool ok = g_home.tip_known && g_home.joint_known && known(q, 6) && same(q, g_home.joint);
    for (int i = 0; i < 6; ++i) out[i] = ok ? g_home.tip[i] : NAN;
    if (!ok) unknown();
}

void unknown6(double* out) {
    for (int i = 0; i < 6; ++i) out[i] = NAN;
    unknown();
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

// main 에서 부른다. entry 는 생성된 코드의 시작 함수를 부르고 그 반환값을 돌려준다
template <class Entry>
int run(int argc, char** argv, Entry entry) {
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
    const int ret = entry(&api);
    finish(ret, "ok");
    return 0;
}

}  // namespace dry

#endif
