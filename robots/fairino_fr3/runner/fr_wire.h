// FRRobot 호출 하나를 자식과 실행기 사이에 실어 나르는 약속. 묶는 방법은 공통 코드의 drfl_wire.h (DrflBuf) 를 그대로 쓴다.
//   요청: Op::Drfl (int32), 함수 번호 (int32), 인자.   함수 번호 kFrPoll: 보낸 이동이 끝났는지 묻는다
//   답:   상태 1바이트, 반환값, 다시 복사할 인자
#pragma once
#include <cstdint>

#include "drfl_wire.h"

constexpr int32_t kFrPoll = -1;
// kFrMoving: 이동을 보냈고 아직 끝나지 않았다. 자식이 kFrPoll 로 다시 묻는다
constexpr char kFrDenied = 0, kFrOk = 1, kFrFailed = 2, kFrMoving = 3;
