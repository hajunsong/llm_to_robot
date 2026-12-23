// 생성된 코드가 부른 FRRobot 의 함수를 규칙과 대조한 뒤 로봇 제어기에 그대로 넘긴다.
#pragma once
#include <memory>
#include <string>
#include <vector>

#include "backend.h"
#include "backend_fairino.h"
#include "config.h"
#include "robot_pass.h"

// rules.yaml 을 읽어 본다. 못 읽거나 모르는 낱말이 있으면 예외. 실행기가 시작할 때 부른다
void check_fr_rules(const FrInfo& info);

class FairinoPass : public RobotPass {
public:
    FairinoPass(Backend& robot, const Config& cfg, const FrInfo& info, KeepGoing ok);
    ~FairinoPass() override;
    void handle(const char* data, size_t size, std::vector<char>& reply) override;
    const std::string& why() const override;
    bool moving() const override;

    struct Impl;

private:
    std::unique_ptr<Impl> impl_;
};
