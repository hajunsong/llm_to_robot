// 고정 좌표 (linux/config/objects.yaml) 와 실행기 설정 (config/runner.yaml)
#pragma once
#include <array>
#include <map>
#include <string>
#include <vector>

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
    double item_height, table_z, table_margin, cube_gap, hole_gap;
};

struct Config {
    std::map<std::string, std::array<double, 3>> objects, places;  // locate 가 돌려주는 값 [mm]
    std::array<double, 6> home;                                    // [deg]
    double tcp_offset_z;                                           // 플랜지 → 손끝 [mm]
    Limits limits;
    // 카메라 인식 결과를 쓸 때
    std::array<double, 6> observe;                // 동작 전에 물체를 보는 자세 [deg]
    std::map<std::string, double> tip_above_top;  // 모양 → 윗면에서 손끝까지 [mm]
    std::array<double, 3> camera_in_link5;        // [mm]
    std::string joint_topic, info_topic;
    ResetConfig reset;
};

Config load_config(const std::string& objects, const std::string& runner);  // 빠진 값이 있으면 예외

// 이동해도 되면 빈 문자열, 아니면 이유. from: 지금 손끝 위치
std::string check_movej(const Config& cfg, const double* joint, double vel, double acc);
std::string check_movel(const Config& cfg, const double* from, const double* pose, double vel, double acc);
