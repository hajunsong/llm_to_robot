// 팔의 치수와 손목 카메라의 자리. 관절 경로의 높이 검사와, 손목 카메라의 인식 결과를 베이스 기준으로 바꾸는 데 쓴다.
// 기본값은 두산 M1013 (config.cpp 의 load_config). 다른 로봇은 그 묶음이 Config 의 arm 을 채운다.
#pragma once
#include <array>
#include <functional>
#include <string>

// 관절 각도 [rad] → 베이스 기준 팔의 위치 [mm]
struct ArmPose {
    double rot[3][3];              // 손목 몸체(카메라가 붙은 링크)의 방향. M1013 은 link_5
    std::array<double, 3> elbow, wrist;
    // 손목 몸체 기준의 점을 베이스 기준으로
    std::array<double, 3> at(const std::array<double, 3>& in_wrist) const;
};

struct ArmModel {
    std::function<ArmPose(const std::array<double, 6>& rad)> pose;
    std::array<std::string, 6> joint_names;  // joint_states 의 이름 (1~6번)
    std::array<double, 6> lower, upper;      // 관절 한계 [deg]
    std::array<double, 3> tip;               // 손목 몸체 기준 손끝의 자리 [mm]
    // 손목 몸체 기준, 카메라 영상의 오른쪽(x), 아래(y), 앞(z)이 향하는 방향 (광학 좌표계의 세 축)
    std::array<double, 3> camera_right, camera_down, camera_front;
};
