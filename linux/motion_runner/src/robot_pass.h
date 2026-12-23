// 생성된 코드가 제조사 SDK 의 함수를 그대로 부를 때, 그 호출을 받아 규칙과 대조하고 로봇에 넘기는 것.
// 로봇마다 하나씩 있다 (두산: drfl_pass, 그 밖: robots/<이름>/runner).
#pragma once
#include <cstddef>
#include <string>
#include <vector>

class RobotPass {
public:
    virtual ~RobotPass() = default;
    // 자식이 보낸 호출 하나 (함수 번호부터). reply 에 답을 채운다. 답의 첫 바이트: 0 거부, 1 성공, 2 실패, 3 이동 중
    virtual void handle(const char* data, size_t size, std::vector<char>& reply) = 0;
    // 마지막으로 거부했거나 실패한 이유. 없으면 빈 문자열
    virtual const std::string& why() const = 0;
    // 보낸 이동이 아직 끝나지 않았는지
    virtual bool moving() const = 0;
};
