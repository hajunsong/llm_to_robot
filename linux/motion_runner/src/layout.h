// 리셋: 큐브와 홀을 놓을 무작위 자리를 고른다
#pragma once
#include <array>
#include <map>
#include <optional>
#include <random>
#include <string>

#include "config.h"

struct CameraModel {
    double fx, fy, cx, cy;
    int width, height;
};

using Layout = std::map<std::string, std::array<double, 2>>;  // 이름 → x, y [mm]

// 베이스 기준의 점 [mm] 이 관찰 자세의 화면 안에 보이나
bool point_in_view(const Config& cfg, const CameraModel& camera, const std::array<double, 3>& p);
// 테이블 위 (x, y) 에 놓인 한 변 size 의 물체가 관찰 자세의 화면에 온전히 들어오나
bool in_view(const Config& cfg, const CameraModel& camera, double x, double y, double size);
// 조건(작업 범위, 테이블, 화면, 간격)에 맞는 자리. 정해진 횟수 안에 못 찾으면 빈 값
std::optional<Layout> random_layout(const Config& cfg, const CameraModel& camera, std::mt19937& rng);
