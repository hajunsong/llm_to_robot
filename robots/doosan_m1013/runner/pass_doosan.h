// 생성된 코드가 부른 DRFL 함수를 규칙(robots/doosan_m1013/rules.yaml)과 대조한 뒤 로봇 컨트롤러에 그대로 넘긴다.
// 두산 헤더가 있을 때만 만든다 (WITH_ROS).
#pragma once
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "backend.h"
#include "config.h"
#include "robot_pass.h"

struct DrflRules;
// 읽지 못하면 예외. scene: cubes 나 frames (travel_z 를 고른다)
std::shared_ptr<const DrflRules> load_drfl_rules(const std::string& path, const std::string& scene);

class DrflPass : public RobotPass {
public:
    // lift_if_low: 손끝이 낮으면 곧게 올린다. 0 이면 성공
    DrflPass(Backend& robot, const Config& cfg, std::shared_ptr<const DrflRules> rules, KeepGoing ok,
             std::function<int()> lift_if_low);
    ~DrflPass() override;
    // 자식이 보낸 호출 하나 (함수 번호부터). reply 에 답을 채운다
    void handle(const char* data, size_t size, std::vector<char>& reply) override;
    // 마지막으로 거부했거나 실패한 이유. 없으면 빈 문자열
    const std::string& why() const override;
    // 보낸 이동이 아직 끝나지 않았는지
    bool moving() const override;

    struct Impl;

private:
    std::unique_ptr<Impl> impl_;
};
