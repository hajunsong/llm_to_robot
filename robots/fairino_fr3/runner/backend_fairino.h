#pragma once
#include <rclcpp/rclcpp.hpp>

#include <array>
#include <string>
#include <vector>

#include <array>
#include <optional>

#include "backend.h"

// robots/fairino_fr3/robot.yaml 에서 실행기가 쓰는 값
struct FrInfo {
    std::string ns;                      // 토픽 이름공간
    std::vector<std::string> joints;     // 관절 이름 6개
    std::array<double, 6> lower, upper;  // 관절 한계 [deg]
    std::vector<std::string> deny;       // 붙지 않는 주소 (실기의 기본 주소)
    int tool = 0, user = 0;              // 생성 코드가 쓸 공구·사용자 좌표 번호
    bool follow = false;                 // 이동이 끝났는지 볼 때 MuJoCo 팔이 따라왔는지도 볼지
    // SDK 의 속도 인자는 % 다. 전역 속도(SetSpeed)가 global % 일 때, 인자 100 % 가 joint_max [deg/s], linear_max [mm/s] × global/100
    double global = 100, joint_max = 180, linear_max = 1000, ovl = 100;
    // 장면에 매인 값 (robot.yaml 의 limits). 없으면 그 값을 쓰는 검사(workspace, travel_z)는 건너뛴다
    bool has_limits = false;
    double x[2] = {}, y[2] = {}, z[2] = {}, travel_z = 0;
    std::string rules;                   // 같은 폴더의 rules.yaml
    double lift_speed = 100;             // 곧게 올릴 때의 속도 [mm/s]. rules.yaml 의 limits.lift_speed
    // 공구 좌표 tool 번의 값 [mm, deg]. 제어기에 든 값이 이것과 다르면 실행기가 시작하지 않는다 (fr_set_tool 로 넣는다)
    std::array<double, 6> tool_offset{};
    std::optional<std::array<double, 6>> observe, home;  // 관찰·홈 자세 [deg]
    std::array<double, 6> chain{};       // d1, a2, a3, d4, d5, d6 [mm]
    // 손목 카메라: 붙은 몸체(wrist2_link) 기준의 자리 [mm] 와 영상의 오른쪽·아래 방향
    std::array<double, 3> camera_position{}, camera_right{}, camera_down{};
    // 장면 (robot.yaml 의 scene). 틀 장면(--scene frames)에서 쓴다
    struct Scene {
        std::vector<std::string> frames;                    // 쓸 틀의 이름
        double table_x[2] = {}, table_y[2] = {};            // 테이블의 범위 [mm]
        double table_top = 0;                               // 테이블 윗면의 높이 [mm]
        std::array<double, 3> fixed_position{}, fixed_right{}, fixed_down{};  // 고정 카메라
        double reset_x[2] = {}, reset_y[2] = {}, reset_yaw[2] = {}, reset_gap = 0;
    };
    std::optional<Scene> scene;
    // MuJoCo 의 그리퍼 (robot.yaml 의 sim.gripper). command 가 비면 그리퍼가 없다
    struct Gripper {
        std::string command, joint;      // 명령을 받는 제어기 이름, 움직임을 볼 관절 이름
        double open = 0, close = 0;      // 명령 값
        double timeout = 15;             // 이 시간 안에 멈추지 않으면 실패 [s]
    } gripper;
    double joint_full() const { return joint_max * global / 100; }
    double linear_full() const { return linear_max * global / 100; }
};
FrInfo load_fr_info(const std::string& robot_yaml);  // 빠진 값이 있으면 예외

// FAIRINO 제어기에 SDK(FRRobot)로 붙는다. 가상인지 알려 주는 값이 없어, host 가 info.deny 에 있거나
// 붙은 뒤 읽은 하드웨어 버전이 가상의 값('/')이 아니면 예외
// 공통 설정의 두산 값을 이 로봇의 값으로 바꾼다: 팔의 치수와 손목 카메라, 관절 토픽, 이동 범위, 홈·관찰 자세,
// 틀 장면이면 쓸 틀과 고정 카메라와 리셋 범위. load_config, load_frames 뒤에 부른다
struct Config;
void apply_fr_config(const FrInfo& info, Config& cfg);

// 제어기의 지금 공구 번호와 값이 robot.yaml 과 같은지. 같으면 빈 문자열, 다르면 까닭. robot 은 FRRobot*
std::string fr_tool_mismatch(void* robot, const FrInfo& info);

std::unique_ptr<Backend> make_fairino_backend(rclcpp::Node::SharedPtr node, const FrInfo& info, const std::string& host);
