// 고정 좌표 (linux/config/objects.yaml) 와 실행기 설정 (config/runner.yaml)
#pragma once
#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "arm_model.h"

struct Range {
    double min, max;
};

struct Limits {
    Range x, y, z;        // movel 손끝 목표 범위 [mm]
    double travel_z;      // 옆으로 움직이는 movel 은 시작과 끝의 손끝 높이가 이 값 이상 [mm]
    double linear_speed;  // [mm/s]. 가속도도 같은 숫자로 제한한다
    double joint_speed;   // [deg/s]
};

// 리셋할 때 물체를 놓는 조건 [mm]
struct ResetItem {
    std::string name;
    double size, origin_z;
    bool hole() const { return name.size() > 5 && name.compare(name.size() - 5, 5, "_hole") == 0; }
};
struct ResetConfig {
    std::vector<ResetItem> items;  // 설정 파일의 순서대로 자리를 고른다 (큰 것부터)
    Range table_x, table_y;
    double item_height, table_z, table_margin, cube_gap, hole_gap, limit_margin;
};

// 틀 장면. 치수와 이름은 linux/config/frames.yaml, 나머지는 runner.yaml 의 frames
struct FrameSpec {
    std::string color;
    std::array<int, 3> markers;
};
struct FrameReset {
    Range x, y, yaw;      // 틀 중심 [mm] 과 base 기준 방향 [deg]
    double gap;           // 틀 사이의 간격 [mm]
    double frame_z, object_z;  // 테이블에 놓았을 때 씬에서 틀과 원기둥 원점의 높이
    std::map<std::string, std::string> objects;  // 씬의 물체 이름 → 색
};
struct FramesConfig {
    std::map<std::string, FrameSpec> frames;
    std::map<std::string, std::array<double, 2>> slots;  // 칸 이름 → 틀 기준 중심 [mm]
    std::array<double, 2> size;                          // 틀의 크기 [mm]
    double object_height;
    double tip_height;        // 틀 바닥에서 집거나 놓을 때의 손끝까지 [mm]
    std::array<double, 3> fixed_pos, fixed_x, fixed_y;  // 고정 카메라의 위치와 영상의 오른쪽, 아래 방향 (베이스 기준)
    double agree;             // 두 카메라가 잰 칸의 위치가 이보다 다르면 움직이지 않는다 [mm]
    FrameReset reset;
};

struct Config {
    std::string robot_name;  // 실행기를 띄울 때의 --robot 값. /motion/robot 에 그대로 낸다 (GUI 가 로봇을 안다)
    std::map<std::string, std::array<double, 3>> objects, places;  // locate 가 돌려주는 값 [mm]
    std::array<double, 6> home;                                    // [deg]
    double tcp_offset_z;                                           // 플랜지 → 손끝 [mm]
    Limits limits;
    // 카메라 인식 결과를 쓸 때
    std::array<double, 6> observe;                // 동작 전에 물체를 보는 자세 [deg]
    std::map<std::string, double> tip_above_top;  // 모양 → 윗면에서 손끝까지 [mm]
    std::array<double, 3> camera_in_link5;        // 손목 몸체 기준 카메라의 자리 [mm] (M1013 은 link_5)
    ArmModel arm;                                 // 팔의 치수. 기본은 M1013
    std::string joint_topic, info_topic;
    // 고정 카메라의 위치와 영상의 오른쪽, 아래 방향 (베이스 기준). 두 장면이 같은 카메라를 쓴다
    std::array<double, 3> fixed_pos, fixed_x, fixed_y;
    double agree;  // 큐브 장면: 두 카메라가 잰 물체의 위치가 이보다 다르면 움직이지 않는다 [mm]
    ResetConfig reset;
    std::optional<FramesConfig> frames;  // 틀 장면일 때만
};

Config load_config(const std::string& objects, const std::string& runner);  // 빠진 값이 있으면 예외
// 틀 장면으로 바꾼다: cfg.frames 를 채우고, 관찰 자세와 이동 높이를 틀 장면의 값으로 바꾼다
void load_frames(Config& cfg, const std::string& frames, const std::string& runner);

// 이동해도 되면 빈 문자열, 아니면 이유. from: 지금 손끝 위치
std::string check_movej(const Config& cfg, const double* joint, double vel, double acc);
std::string check_movel(const Config& cfg, const double* from, const double* pose, double vel, double acc);
