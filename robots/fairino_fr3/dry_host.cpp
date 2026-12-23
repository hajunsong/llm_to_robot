// FAIRINO 코드의 모의 실행 프로그램 (모델PC, MSVC). 생성된 코드와 함께 링크해 로봇 없이 호출만 JSON 한 줄씩 찍는다.
// FRRobot 의 함수는 dry_host.py 가 SDK 헤더에서 만든 robot_stubs.inc 가 채운다 (맨 아래에서 포함).
// 로봇과 무관한 부분(찍기, 상태, 그리퍼·카메라, 인자)은 windows/llm_node/robot_dry_host.h 에 있다.
//
// FRRobot 객체는 만들지 않는다. 생성자를 채우지 않았고, 모의 함수는 멤버를 건드리지 않는다 (motion_robot.h 의 약속 3).
#include "robot.h"

#include "robot_dry_host.h"

extern "C" int run_robot(const MotionApi* api, void* robot);

// 모의 함수는 인자 이름(num, pose ...)과 겹치지 않게 dry::, host:: 를 붙여 부른다
namespace host {

using namespace dry;

void to6(const DescPose* p, double* out) {
    out[0] = p->tran.x, out[1] = p->tran.y, out[2] = p->tran.z;
    out[3] = p->rpy.rx, out[4] = p->rpy.ry, out[5] = p->rpy.rz;
}

void from6(const double* v, DescPose* p) {
    p->tran.x = v[0], p->tran.y = v[1], p->tran.z = v[2];
    p->rpy.rx = v[3], p->rpy.ry = v[4], p->rpy.rz = v[5];
}

// ---- 인자 찍기 ----
void pose(const char* key, const DescPose* p) {
    double v[6];
    if (p) to6(p, v);
    arr(key, p ? v : nullptr, 6);
}

void joint(const char* key, const JointPos* p) { arr(key, p ? p->jPos : nullptr, 6); }

void axis(const char* key, const ExaxisPos* p) { arr(key, p ? p->ePos : nullptr, 4); }

// ---- 이동 ----
void move_joint(const JointPos* q) {
    if (q) to_joint(q->jPos);
    else lose_pose();
}

void move_tip(const DescPose* p, bool line) {
    double v[6];
    if (!p) return lose_pose();
    to6(p, v);
    to_tip(v, line);
}

// ---- 읽기 ----
void now_joint(JointPos* out) {
    if (out) read_joint(out->jPos);
}

void now_tip(DescPose* out) {
    double v[6];
    read_tip(v);
    if (out) from6(v, out);
}

// 정기구학: 팔 치수로 계산하지 않는다. 홈 자세일 때만 안다
void forward(const JointPos* q, DescPose* out) {
    double v[6];
    if (q) tip_of(q->jPos, v);
    else unknown6(v);
    if (out) from6(v, out);
}

void unknown_pose(DescPose* out) {
    double v[6];
    unknown6(v);
    if (out) from6(v, out);
}

void unknown_joint(JointPos* out) {
    double v[6];
    unknown6(v);
    if (out) memcpy(out->jPos, v, sizeof v);
}

template <class T, class U>
void fill(T* out, const U* from, int n) {
    for (int i = 0; out && i < n; ++i) out[i] = T(from[i]);
}

template <class T>
void set(T* out, double v) {
    if (out) *out = T(v);
}

}  // namespace host

#include "robot_stubs.inc"

int main(int argc, char** argv) {
    alignas(FRRobot) static unsigned char robot[sizeof(FRRobot)];
    return dry::run(argc, argv, [](const MotionApi* api) { return run_robot(api, robot); });
}
