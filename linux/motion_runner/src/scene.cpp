#include "scene.h"

#include <algorithm>
#include <cmath>

namespace {

constexpr double kStillTime = 0.5;                  // 멈췄다고 보기까지의 시간 [s]
constexpr double kStillAngle = 0.1 * M_PI / 180;    // 그동안 이보다 적게 움직였으면 정지 [rad]
constexpr double kAtPose = 2 * M_PI / 180;          // 관찰 자세에 있다고 보는 차이 [rad]

using Mat = double[3][3];

void multiply(const Mat& a, const Mat& b, Mat& out) {
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
}

bool same_names(const Positions& a, const Positions& b) {
    return a.size() == b.size() &&
           std::equal(a.begin(), a.end(), b.begin(), [](const auto& x, const auto& y) { return x.first == y.first; });
}

bool moved(const Positions& a, const Positions& b) {
    for (const auto& [name, p] : a) {
        const auto& q = b.at(name);
        if (std::hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]) > 2) return true;
    }
    return false;
}

}  // namespace

Poses Scene::poses() const {
    Poses out;
    for (const auto* group : {&objects, &places})
        for (const auto& [name, p] : *group) out.insert({name, {p[0], p[1], p[2], 0}});
    return out;
}

std::array<double, 3> ArmPose::at(const std::array<double, 3>& v) const {
    std::array<double, 3> p = wrist;
    for (int i = 0; i < 3; ++i) p[i] += rot[i][0] * v[0] + rot[i][1] * v[1] + rot[i][2] * v[2];
    return p;
}

ArmPose arm_pose(const std::array<double, 6>& rad) {
    // M1013 링크: 앞 링크 기준 위치 [mm] 와 회전. 각 관절은 자기 z 축으로 돈다 (두산 m1013.xml 과 같은 값)
    static const struct {
        double t[3];
        Mat r;
    } links[5] = {
        {{0, 0, 152.5}, {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}},
        {{0, 34.5, 0}, {{0, 1, 0}, {0, 0, 1}, {1, 0, 0}}},
        {{620, 0, 0}, {{0, -1, 0}, {1, 0, 0}, {0, 0, 1}}},
        {{0, -559, 0}, {{1, 0, 0}, {0, 0, -1}, {0, 1, 0}}},
        {{0, 0, 0}, {{1, 0, 0}, {0, 0, 1}, {0, -1, 0}}},
    };
    ArmPose out{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {}, {}};
    Mat& r = out.rot;
    std::array<double, 3>& p = out.wrist;
    for (int k = 0; k < 5; ++k) {
        const double* t = links[k].t;
        for (int i = 0; i < 3; ++i) p[i] += r[i][0] * t[0] + r[i][1] * t[1] + r[i][2] * t[2];
        if (k == 2) out.elbow = p;
        const double c = std::cos(rad[k]), s = std::sin(rad[k]);
        const Mat joint = {{c, -s, 0}, {s, c, 0}, {0, 0, 1}};
        Mat tmp, next;
        multiply(r, links[k].r, tmp);
        multiply(tmp, joint, next);
        std::copy(&next[0][0], &next[0][0] + 9, &r[0][0]);
    }
    return out;
}

std::string check_joint_path(const Config& cfg, const std::array<double, 6>& from, const std::array<double, 6>& deg,
                             const std::string& from_name) {
    for (int i = 0; i < 6; ++i)
        if (!(deg[i] >= cfg.arm.lower[i] && deg[i] <= cfg.arm.upper[i]))
            return "관절 " + std::to_string(i + 1) + " 이 한계 " + std::to_string(int(cfg.arm.lower[i])) + "~" +
                   std::to_string(int(cfg.arm.upper[i])) + " deg 밖";
    const double min_z = cfg.limits.travel_z;
    for (int step = 0; step <= 100; ++step) {
        std::array<double, 6> rad;
        for (int i = 0; i < 6; ++i) rad[i] = (from[i] + (deg[i] - from[i]) * step / 100) * M_PI / 180;
        const ArmPose arm = cfg.arm.pose(rad);
        const std::pair<const char*, double> heights[] = {{"손끝", arm.at(cfg.arm.tip)[2]},
                                                          {"카메라", arm.at(cfg.camera_in_link5)[2]},
                                                          {"손목", arm.wrist[2]},
                                                          {"팔꿈치", arm.elbow[2]}};
        for (const auto& [name, z] : heights)
            if (!(z >= min_z))
                return (step == 100 || from_name.empty() ? "" : from_name + "에서 가는 도중 ") + name + " 높이가 " +
                       std::to_string(int(std::lround(z))) + " mm (최소 " + std::to_string(int(min_z)) + " mm)";
    }
    return "";
}

std::string check_observe(const Config& cfg, const std::array<double, 6>& deg) {
    return check_joint_path(cfg, cfg.home, deg, "홈");
}

void SceneTracker::on_joints(double stamp, const std::array<double, 6>& rad) {
    if (!joints_.empty() && stamp < joints_.back().first) {  // 시뮬레이션이 다시 시작됐다
        joints_.clear();
        scene_stamp_ = not_before_ = -1;
    }
    joints_.emplace_back(stamp, rad);
    while (joints_.front().first < stamp - 2) joints_.pop_front();
}

bool SceneTracker::still(double from, double to) const {
    if (joints_.empty() || joints_.front().first > from || joints_.back().first < to) return false;
    std::array<double, 6> lo, hi;
    lo.fill(1e9);
    hi.fill(-1e9);
    for (const auto& [t, q] : joints_)
        if (t >= from - 0.05 && t <= to + 0.05)
            for (int i = 0; i < 6; ++i) {
                lo[i] = std::min(lo[i], q[i]);
                hi[i] = std::max(hi[i], q[i]);
            }
    for (int i = 0; i < 6; ++i)
        if (!(hi[i] - lo[i] < kStillAngle)) return false;
    return true;
}

void SceneTracker::forget() {
    scene_stamp_ = -1;
    repeats_ = 0;
    if (!joints_.empty()) not_before_ = joints_.back().first;
}

std::array<double, 3> CameraPose::turn(const std::array<double, 3>& v) const {
    std::array<double, 3> out;
    for (int i = 0; i < 3; ++i) out[i] = rot[i][0] * v[0] + rot[i][1] * v[1] + rot[i][2] * v[2];
    return out;
}

std::array<double, 3> CameraPose::at(const std::array<double, 3>& v) const {
    std::array<double, 3> out = turn(v);
    for (int i = 0; i < 3; ++i) out[i] += pos[i];
    return out;
}

CameraPose wrist_camera_pose(const Config& cfg, const std::array<double, 6>& rad) {
    const ArmPose arm = cfg.arm.pose(rad);
    CameraPose out;
    out.pos = arm.at(cfg.camera_in_link5);
    // 손목 몸체 → 광학 좌표계. 세 열이 영상의 오른쪽, 아래, 앞
    const ArmModel& a = cfg.arm;
    const Mat optical = {{a.camera_right[0], a.camera_down[0], a.camera_front[0]},
                         {a.camera_right[1], a.camera_down[1], a.camera_front[1]},
                         {a.camera_right[2], a.camera_down[2], a.camera_front[2]}};
    multiply(arm.rot, optical, out.rot);
    return out;
}

CameraPose fixed_camera_pose(const std::array<double, 3>& pos, const std::array<double, 3>& right,
                             const std::array<double, 3>& down) {
    CameraPose camera;
    camera.pos = pos;
    for (int i = 0; i < 3; ++i) {
        const int j = (i + 1) % 3, k = (i + 2) % 3;
        camera.rot[i][0] = right[i];
        camera.rot[i][1] = down[i];
        camera.rot[i][2] = right[j] * down[k] - right[k] * down[j];  // 앞 = 오른쪽 x 아래
    }
    return camera;
}

std::optional<CameraPose> SceneTracker::wrist_camera(double stamp) const {
    if (stamp < not_before_) return std::nullopt;
    // 관절 값이 조금 늦게 올 수 있어, 영상 시각까지만 확인한다
    if (joints_.empty() || !still(stamp - kStillTime, std::min(stamp, joints_.back().first)) ||
        stamp > joints_.back().first + 0.2)
        return std::nullopt;
    const auto nearest = std::min_element(joints_.begin(), joints_.end(), [&](const auto& a, const auto& b) {
        return std::abs(a.first - stamp) < std::abs(b.first - stamp);
    });
    for (int i = 0; i < 6; ++i)
        if (!(std::abs(nearest->second[i] - cfg_.observe[i] * M_PI / 180) < kAtPose)) return std::nullopt;
    return wrist_camera_pose(cfg_, nearest->second);
}

void CameraScene::on_detection(double stamp, const Scene& seen) {
    const auto camera = wrist_camera(stamp);
    if (!camera) return;
    const Scene now = to_base(*camera, seen);

    repeats_ = same_names(now.objects, candidate_.objects) && same_names(now.places, candidate_.places) ? repeats_ + 1 : 1;
    candidate_ = now;
    if (repeats_ < kRepeats) return;
    scene_ = now;
    scene_stamp_ = stamp;
    if (!same_names(scene_.objects, published_.objects) || !same_names(scene_.places, published_.places) ||
        moved(scene_.objects, published_.objects) || moved(scene_.places, published_.places)) {
        published_ = scene_;
        changed_ = true;
    }
}

// 카메라 기준 윗면 중심 → 베이스 기준 손끝 좌표
Scene CameraScene::to_base(const CameraPose& camera, const Scene& seen) const {
    Scene now;
    for (const auto& [from, to] : {std::pair{&seen.objects, &now.objects}, std::pair{&seen.places, &now.places}})
        for (const auto& [name, c] : *from) {
            const auto offset = cfg_.tip_above_top.find(name.substr(name.rfind('_') + 1));
            if (offset == cfg_.tip_above_top.end()) continue;  // 다룰 줄 모르는 모양
            auto& p = (*to)[name] = camera.at(c);
            p[2] += offset->second;
            for (double& v : p) v = std::round(v * 10) / 10;
        }
    return now;
}

void CameraScene::on_fixed(double stamp, const Scene& seen) {
    if (stamp < not_before_) return;
    fixed_ = to_base(fixed_camera_pose(cfg_.fixed_pos, cfg_.fixed_x, cfg_.fixed_y), seen);
    fixed_stamp_ = stamp;
}

std::string CameraScene::why_not_ready() const {
    if (const std::string why = SceneTracker::why_not_ready(); !why.empty()) return why;
    if (fixed_stamp_ < not_before_ || !(std::abs(joints_.back().first - fixed_stamp_) < kMaxAge))
        return "고정 카메라의 인식 결과를 받지 못함";
    return "";
}

std::string CameraScene::disagreement() const {
    for (const auto& [mine, other] : {std::pair{&scene_.objects, &fixed_.objects}, std::pair{&scene_.places, &fixed_.places}})
        for (const auto& [name, p] : *mine) {
            const auto q = other->find(name);
            if (q == other->end()) continue;  // 팔에 가리는 등으로 고정 카메라에 안 보일 수 있다
            const double apart = std::hypot(p[0] - q->second[0], p[1] - q->second[1]);
            if (apart <= cfg_.agree) continue;
            char why[200];
            std::snprintf(why, sizeof why, "%s: 손목과 고정 카메라가 잰 위치가 %.1f mm 다름", name.c_str(), apart);
            return why;
        }
    return "";
}

std::string SceneTracker::why_not_ready() const {
    if (joints_.empty()) return "관절 자세를 받지 못함";
    const double now = joints_.back().first;
    if (!still(now - kStillTime, now)) return "로봇이 멈춰 있지 않음";
    if (scene_stamp_ < 0) return "인식 결과를 받지 못함";
    if (now - scene_stamp_ > kMaxAge) return "인식 결과가 오래됨";
    return "";
}

bool SceneTracker::take_changed() {
    const bool c = changed_;
    changed_ = false;
    return c;
}
