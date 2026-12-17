// 틀 장면: 두 카메라의 인식 결과를 로봇 베이스 기준으로 바꿔 들고 있고, 칸마다 손끝이 갈 자리를 계산한다
#pragma once
#include <array>
#include <map>
#include <optional>
#include <random>
#include <string>

#include "config.h"
#include "layout.h"
#include "scene.h"

using Slots = std::map<std::string, std::optional<std::string>>;  // 칸 → 든 물체의 색. 비었으면 빈 값
using SlotStates = std::map<std::string, Slots>;                  // 틀 → 칸의 상태

using Centers = std::map<std::string, std::array<double, 2>>;      // 물체가 든 칸 → 틀 기준 물체의 중심 [mm]

// 인식 Node 가 준 것 (카메라 광학 좌표계)
struct SeenFrame {
    std::array<double, 3> origin, x;  // 틀의 원점 [mm] 과 x 축 방향
    Slots slots;
    Centers centers;
};

// 로봇 베이스 기준
struct FrameState {
    std::array<double, 3> origin;  // [mm]
    double yaw;                    // [deg]
    Slots slots;
    Centers centers;
    std::array<double, 3> at(const std::array<double, 2>& in_frame) const;
};

struct Frames {
    std::map<std::string, FrameState> frames;
    std::map<std::string, std::string> missing;  // 쓸 수 없는 틀 → 이유
    Poses places(const FramesConfig& cfg) const;  // "A_left" → 손끝 자리. 칸의 중심. 물체가 치우쳐 있으면 조금 옮긴다
};

class FrameScene : public SceneTracker {
public:
    using SceneTracker::SceneTracker;
    using Seen = std::map<std::string, SeenFrame>;
    using Missing = std::map<std::string, std::string>;
    void on_wrist(double stamp, const Seen& seen, const Missing& missing);
    std::string why_not_ready() const override;  // 두 카메라의 결과가 모두 있어야 한다
    void on_fixed(double stamp, const Seen& seen);
    const Frames& latest() const { return scene_; }
    Poses poses() const override { return scene_.places(*cfg_.frames); }

    // 고정 카메라에도 보이는 틀이 손목 카메라의 결과와 맞으면 빈 문자열, 아니면 이유
    std::string disagreement() const;

private:
    Frames convert(const CameraPose& camera, const Seen& seen) const;

    Frames scene_, published_, candidate_, fixed_;
    double fixed_stamp_ = -1;
};

// 칸의 상태가 expect 와 같으면 빈 문자열, 아니면 이유
std::string check_expect(const Frames& now, const SlotStates& expect);

struct FrameLayout {
    std::map<std::string, std::array<double, 3>> frames;             // 틀 → x, y [mm], 방향 [deg]
    std::map<std::string, std::pair<std::string, std::string>> objects;  // 물체 이름 → 틀, 칸
};
// 리셋할 무작위 배치. 정해진 횟수 안에 못 찾으면 빈 값
std::optional<FrameLayout> random_frames(const Config& cfg, const CameraModel& camera, std::mt19937& rng);
