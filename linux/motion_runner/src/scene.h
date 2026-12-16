// 인식 결과(카메라 기준)를 로봇 베이스 기준 좌표로 바꿔 들고 있는다.
// 로봇이 관찰 자세에 멈춰 있을 때의 결과만 쓰고, 그 밖에는 마지막 값을 유지한다.
#pragma once
#include <array>
#include <deque>
#include <map>
#include <string>

#include "config.h"

using Positions = std::map<std::string, std::array<double, 3>>;

struct Scene {
    Positions objects, places;  // locate 가 돌려주는 손끝 좌표 [mm]
};

class CameraScene {
public:
    explicit CameraScene(const Config& cfg) : cfg_(cfg) {}

    void on_joints(double stamp, const std::array<double, 6>& rad);
    // seen: 이름 → 윗면 중심 (카메라 광학 좌표계, mm)
    void on_detection(double stamp, const Scene& seen);

    // 지금 써도 되면 빈 문자열, 아니면 이유
    std::string why_not_ready() const;
    // 지금까지의 결과를 버리고, 이 뒤에 찍은 영상의 결과만 쓰게 한다
    void forget();
    const Scene& latest() const { return scene_; }
    // 이름이 바뀌었거나 2mm 넘게 움직였으면 true. 한 번 부르면 지워진다
    bool take_changed();

private:
    bool still(double from, double to) const;  // 그 동안 관절이 움직이지 않았나

    const Config& cfg_;
    std::deque<std::pair<double, std::array<double, 6>>> joints_;  // 최근 2초 [s, rad]
    double scene_stamp_ = -1;
    double not_before_ = -1;  // 이 시각보다 먼저 찍은 영상은 버린다
    Scene scene_, published_;
    Scene candidate_;  // 이름 목록이 바뀔 때 몇 번 연속으로 같은지 센다
    int repeats_ = 0;
    bool changed_ = false;
};

// 관절 각도 [rad] → 베이스 기준 팔의 위치 [mm]
struct ArmPose {
    double rot[3][3];              // link_5 의 방향
    std::array<double, 3> elbow, wrist;
    // link_5 기준의 점을 베이스 기준으로
    std::array<double, 3> at(const std::array<double, 3>& in_link5) const;
};
ArmPose arm_pose(const std::array<double, 6>& rad);

// 관찰 자세 [deg] 로 써도 되면 빈 문자열, 아니면 이유. 홈에서 그 자세까지의 관절 경로도 본다
std::string check_observe(const Config& cfg, const std::array<double, 6>& deg);
