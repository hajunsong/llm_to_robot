// 인식 결과(카메라 기준)를 로봇 베이스 기준 좌표로 바꿔 들고 있는다.
// 로봇이 관찰 자세에 멈춰 있을 때의 결과만 쓰고, 그 밖에는 마지막 값을 유지한다.
#pragma once
#include <array>
#include <deque>
#include <map>
#include <optional>
#include <string>

#include "config.h"

using Positions = std::map<std::string, std::array<double, 3>>;

// locate 가 돌려주는 값: 이름 → 손끝 x, y, z [mm], 그리퍼의 회전각 [deg]
using Poses = std::map<std::string, std::array<double, 4>>;

struct Scene {
    Positions objects, places;  // 손끝 좌표 [mm]
    Poses poses() const;        // 둘을 합친 것. 큐브 장면의 회전각은 0
};

// 카메라 광학 좌표계(영상 오른쪽 x, 아래 y, 앞 z) → 로봇 베이스
struct CameraPose {
    double rot[3][3];
    std::array<double, 3> pos;  // [mm]
    std::array<double, 3> at(const std::array<double, 3>& in_camera) const;
    std::array<double, 3> turn(const std::array<double, 3>& direction) const;
};

// 관절 각도 [rad] → 그때 손목 카메라의 자세
CameraPose wrist_camera_pose(const Config& cfg, const std::array<double, 6>& rad);
// 고정 카메라의 자세. right, down: 영상의 오른쪽과 아래가 향하는 방향 (베이스 기준)
CameraPose fixed_camera_pose(const std::array<double, 3>& pos, const std::array<double, 3>& right,
                             const std::array<double, 3>& down);

// 로봇이 관찰 자세에 멈춰 있는지와 인식 결과의 시각을 본다. 큐브 장면과 틀 장면이 함께 쓴다
class SceneTracker {
public:
    explicit SceneTracker(const Config& cfg) : cfg_(cfg) {}
    virtual ~SceneTracker() = default;

    void on_joints(double stamp, const std::array<double, 6>& rad);
    // 지금 써도 되면 빈 문자열, 아니면 이유
    virtual std::string why_not_ready() const;
    // 지금까지의 결과를 버리고, 이 뒤에 찍은 영상의 결과만 쓰게 한다
    void forget();
    // 이름이 바뀌었거나 2mm 넘게 움직였으면 true. 한 번 부르면 지워진다
    bool take_changed();
    virtual Poses poses() const = 0;  // locate 가 돌려줄 값

protected:
    static constexpr double kMaxAge = 1.0;  // 이보다 오래된 인식 결과는 쓰지 않는다 [s]
    static constexpr int kRepeats = 3;      // 이름 목록이나 칸의 상태는 이만큼 연속으로 같을 때 바꾼다

    // 이 시각에 로봇이 관찰 자세에 멈춰 있었으면 그때 손목 카메라의 자세
    std::optional<CameraPose> wrist_camera(double stamp) const;
    bool still(double from, double to) const;  // 그 동안 관절이 움직이지 않았나

    const Config& cfg_;
    std::deque<std::pair<double, std::array<double, 6>>> joints_;  // 최근 2초 [s, rad]
    double scene_stamp_ = -1;
    double not_before_ = -1;  // 이 시각보다 먼저 찍은 영상은 버린다
    int repeats_ = 0;         // 이름 목록이 바뀔 때 몇 번 연속으로 같은지 센다
    bool changed_ = false;
};

// 큐브 장면
class CameraScene : public SceneTracker {
public:
    using SceneTracker::SceneTracker;
    // seen: 이름 → 윗면 중심 (카메라 광학 좌표계, mm). 손목 카메라의 결과. 집는 좌표는 이 값을 쓴다
    void on_detection(double stamp, const Scene& seen);
    // 고정 카메라의 결과. 손목 카메라의 값과 비교하는 데만 쓴다
    void on_fixed(double stamp, const Scene& seen);
    std::string why_not_ready() const override;
    // 두 카메라가 잰 위치가 다르면 이유. 고정 카메라에 안 보이는 물체는 비교하지 않는다
    std::string disagreement() const;
    const Scene& latest() const { return scene_; }
    Poses poses() const override { return scene_.poses(); }

private:
    Scene to_base(const CameraPose& camera, const Scene& seen) const;

    Scene scene_, published_, candidate_;
    Scene fixed_;
    double fixed_stamp_ = -1;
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
// from 에서 deg 로 관절 이동을 해도 되면 빈 문자열, 아니면 이유 [deg]. 관절 한계와, 가는 동안의 높이를 본다
std::string check_joint_path(const Config& cfg, const std::array<double, 6>& from, const std::array<double, 6>& deg,
                             const std::string& from_name);
