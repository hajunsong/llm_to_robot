# 로봇 묶음과 FAIRINO 적용: 작업 계획

작성 2026-12-23. 상태: **0단계(가능성 확인)는 대부분 끝났고, 1단계부터는 아직 시작하지 않았다.** 작업 브랜치는 `fr10` 이다(이름만 그렇고 내용은 FAIRINO 전환). `main` 에는 푸시하지 않는다.

앞선 문서: 로봇별 코드 생성 검토는 [02](02_로봇별_코드_생성_검토.md), DRFL 전환은 [03](03_DRFL_전환_계획.md), DRFL 코드 생성은 [04](04_매뉴얼_기반_DRFL_코드_생성_계획.md).

## 1. 목표

사용자 결정 2026-12-23: 두산 M1013 을 FAIRINO 로 바꿔 본다. 공식 C++ SDK(`FRRobot`)와 Docker 기반 SimMachine 을 쓴다. **로봇 모델 자체는 중요하지 않고, 지금 구성에서 로봇 교체가 쉽게 되는지를 본다.** 시뮬레이터는 지금 설정된 FR3 V6.0 을 그대로 쓴다.

그래서 끝에 내는 것은 두 가지다.

1. **손댄 곳의 표.** 로봇을 바꾸며 고친 파일을 "로봇 묶음 안"과 "공통 코드"로 나눠 센다. 공통 코드를 고친 곳이 교체를 어렵게 하는 곳이다.
2. **두산 회귀.** 구조를 정리한 뒤 같은 시나리오("A -> B")가 두산 M1013 에서 그대로 도는지 본다.

## 2. 지금의 답 (2026-12-23 저장소 조사)

지금 구성에서는 로봇 교체가 쉽지 않다. 로봇에 매인 것이 세 PC 의 여러 파일에 흩어져 있다.

| 로봇에 매인 것 | 지금 있는 곳 |
|---|---|
| 제조사 라이브러리 연결 | `linux/motion_runner/src/backend_drfl.cpp` |
| 생성 코드의 호출 전달 | `drfl_pass.cpp`, `drfl_wire.h`, `tools/gen_drfl.py`, `child.cpp` 의 `WITH_DRFL`, `CMakeLists.txt` |
| 생성 코드가 포함하는 헤더 | `motion/include/motion_drfl.h` |
| 함수 허용·금지 규칙 | `motion/drfl_rules.yaml`, `check_drfl_rules.py`, `drfl_header.py` |
| 생성기, 매뉴얼 찾기, 검사, 모의 실행 | `windows/llm_node/drfl_*.py`, `drfl_dry_host.cpp`, `eval_drfl*.py` |
| 링크 길이와 관절 한계 | `scene.cpp`, `robot_link.py`, `drfl_dry_run.py`, `trace_drfl_sim.py` (네 곳에 같은 값) |
| 홈·관찰 자세, 작업 범위, 속도 | `runner.yaml`, `objects.yaml`, `drfl_rules.yaml`, `scene*.yaml`, 프롬프트 |
| 자세 표현 (ZYZ, b=180 이 아래) | `motion_abi.h`, `motion_drfl.h`, `config.cpp`, `drfl_pass.cpp`, `drfl_dry_run.py`, 프롬프트 |
| 토픽과 관절 이름 (`/dsr01/...`, `joint_1..6`) | `backend_drfl.cpp`, `ros_link.cpp`, `runner.yaml`, `gui.py`, `robot_link.py`, `camera_view.py`, 시험 |
| 시뮬레이션 모델과 런치 | `linux/sim/launch/m1013_drfl.launch.py`, `model_builder.py`, `pids.yaml`, 장면 XML 의 치수 |
| 설치 | `linux/scripts/install_system.sh`, `build_ws.sh` |

그대로 쓸 수 있는 것: 자식 프로세스 격리와 so 구조, `/motion/*` 과 `/perception/*` 토픽 약속, 인식 Node, 배치·틀 계산, 크로스 빌드, 유선 설정.

## 3. 0단계에서 확인한 것

| 항목 | 결과 |
|---|---|
| SimMachine | v4.0.2 가 심PC(Ubuntu 24.04)에서 `--privileged` 없이 뜬다 (`NET_ADMIN`, `SYS_NICE`, `IPC_LOCK`). 쉬는 상태 CPU 는 한 코어의 22% |
| 다른 PC 에서 붙기 | 컨테이너 포트를 심PC 유선 주소의 같은 번호로 내면 제어PC 의 SDK 가 붙는다 (TCP 80, 8080, 20003, 20005, UDP 20007) |
| SDK | 태그 `v2.4.2-robot4.0.2` 를 `cmake` 로 빌드, 의존 라이브러리 없음. `RPC()` 는 4초 걸린다 |
| 읽기 | SDK 제어가 꺼져 있어도 연결과 읽기는 된다. 상태는 8 ms 마다 온다 |
| 로봇 모델 | 시뮬레이터 기본은 FR3 V6.0. 바꾸는 화면은 비밀번호로 잠겨 있고 공식 자료에 값이 없다 |
| 전달 방식 | `FRRobot` 은 가상도 인라인도 아닌 클래스다. 모델PC 의 zig 와 제어PC 의 g++ 가 `MoveJ` 에 같은 심볼 이름을 만든다 |
| 쓸 수 없는 함수 | 인자에 `std::vector`, `std::string` 이 든 함수는 두 컴파일러의 이름이 달라 연결되지 않는다 (60개쯤) |
| 가상·실기 구분 | 제어기가 알려 주는 값이 없다. 가상에서는 하드웨어 버전이 `/`, 일련번호가 빈 값, 온도가 0 |
| 끝내기 | `CloseRPC()` 뒤 바로 프로세스를 끝내면 절반쯤 비정상 종료한다. 2초 쉬면 정상 |
| FR3 V6 의 치수 | 어깨 높이 140, 위팔 280, 아래팔 240, 손목 102·102, 플랜지까지 100 mm. 어깨에서 손목 중심까지 최대 520 mm. URDF 와 `GetForwardKin` 의 값에서 뽑았다(`GetDHAllParam` 은 시뮬레이터에서 모두 0 을 준다) |
| 생성 코드의 so | `MoveJ` 하나짜리 시험 코드(`robots/fairino_fr3/tests/movej_one.cpp`)를 모델PC 에서 so 로 빌드했다. 비워 둔 것은 `FRRobot` 의 함수 두 개뿐이고 생성자·소멸자는 참조하지 않는다 |

남은 것: SDK 제어를 켠 뒤의 움직임·멈춤·오류, 속도 %의 실제 값, 아래를 보는 자세의 표현, 그리퍼·IO.

## 4. 로봇 묶음

로봇에 매인 것을 `robots/<이름>/` 하나에 모은다. 로봇을 바꾸는 일은 묶음 하나를 더하는 일이 되어야 한다. FAIRINO 용 파일을 두산 파일 옆에 복사해 늘리지 않는다.

```
robots/
  doosan_m1013/        지금의 두산 것을 옮긴다
  fairino_fr3/         새로 만든다
    robot.yaml         값: 아래 4.1
    rules.yaml         함수 허용·금지, 인자 규칙
    include/motion_robot.h   생성 코드가 포함하는 헤더
    prompt.md          생성기 프롬프트의 로봇 문단과 예시
    manual.py          함수 이름으로 매뉴얼을 찾는 방법
    runner/            실행기에 들어가는 연결부와 전달 코드 (C++, 생성 스크립트)
    sim/               MuJoCo 모델을 만드는 방법, 제어기 설정, 게인
```

제조사가 배포한 것(SDK, 헤더, 매뉴얼 사본, URDF, 메시)은 묶음에 넣지 않는다. `robot.yaml` 에 받는 곳과 버전만 적는다.

### 4.1 robot.yaml 에 두는 값

| 값 | 뜻 |
|---|---|
| `sdk` | 받는 곳, 태그, 헤더 폴더 |
| `ns` | 토픽 이름공간 (두산 `dsr01`, FAIRINO `fr`) |
| `joints` | 시뮬레이션의 관절 이름 6개 |
| `joint_limits` | 관절 한계 [deg] |
| `chain` | 높이 검사에 쓰는 링크 길이. 네 곳에 흩어진 값을 여기 하나로 |
| `flange`, `tcp_offset_z` | 플랜지와 손끝까지의 거리 [mm] |
| `tool`, `user` | 생성 코드가 쓸 공구·사용자 좌표의 번호 (번호를 인자로 받는 로봇에서). 실행기가 그 번호의 공구 좌표를 손끝 거리로 맞춰 둔다 |
| `home`, `observe` | 홈과 관찰 자세 [deg] |
| `limits` | 작업 범위 [mm], 옆으로 움직일 때의 최저 높이, 속도 [mm/s, deg/s] |
| `down` | 두 가지: 손끝이 아래를 보는 자세를 그 로봇의 표현으로 만드는 방법, 로봇의 자세 6값에서 손끝 위치와 축 방향을 구하는 방법 |
| `speed` | 속도 인자의 단위. 두산은 mm/s, FAIRINO 는 % 이므로 바꾸는 값 |
| `connect` | 붙을 주소의 허용 목록과 포트 |
| `sim` | 가상 제어기를 띄우는 방법, 모델 파일의 출처(URDF 를 찾는 패키지와 경로), 그리퍼와 카메라를 붙이는 바디와 자리, 이동이 끝났는지 볼 때 MuJoCo 팔이 따라왔는지도 볼지(`follow`) |

### 4.2 공통 약속 (세 PC 가 같이 지킨다)

1. **토픽.** `/motion/*`, `/perception/*` 은 그대로다. 로봇 쪽 토픽은 `/<ns>/joint_states`(실행기가 냄), `/<ns>/mj/joint_states`(MuJoCo), `/<ns>/mj/arm_position_controller/commands`(팔), `/<ns>/mj/left_knuckle_position_controller/commands`(그리퍼)로 두고 `ns` 는 `robot.yaml` 에서 읽는다. 코드에 `dsr01` 을 적지 않는다. 카메라 토픽과 `/clock` 에는 `ns` 를 붙이지 않는다(로봇은 하나만 띄운다).
2. **관절 이름.** `robot.yaml` 의 `joints` 순서가 1~6번이다. 실행기가 내는 `/<ns>/joint_states` 의 `name` 은 `joints` 와 같은 문자열이고 단위는 rad 이다. 코드에서 `joint_1` 같은 이름을 적지 않는다.
3. **자세.** 공통 코드 사이에서는 손끝 위치 x, y, z [mm] 와 수직축 회전각 yaw [deg] 만 오간다(`MotionApi::locate` 가 이미 그렇다). 로봇의 자세 표현(ZYZ, 고정축 XYZ)은 묶음 안에서만 쓴다. "아래를 보는가"는 각도 값의 비교가 아니라 손끝 축이 수직에서 벗어난 각도로 본다.
4. **속도 제한.** 규칙은 mm/s 와 deg/s 로 적는다. 로봇의 인자가 다른 단위면 묶음이 바꾼다.
5. **생성 코드의 꼴.** `#include "motion_robot.h"` 와 `void motion(<로봇 클래스>& robot, Gripper& gripper, Cam& cam)` 하나. 로봇 클래스의 이름과 함수는 제조사 것을 그대로 쓴다. so 가 내보내는 함수는 `int run_robot(const MotionApi* api, void* robot)` 이고, `robot` 은 읽어 들이는 프로그램이 주는 주소다. so 는 로봇 객체를 만들거나 없애지 않고 멤버를 건드리지 않는다(두 쪽의 컴파일러가 달라 객체의 배치가 다를 수 있다).
6. **전달 함수의 출처.** 제조사 헤더를 묶음의 스크립트가 읽어 만든다. 손으로 적은 목록을 두 곳에 두지 않는다.
7. **이름이 겹치는 함수.** 규칙 파일은 함수 이름과 인자 개수로 가린다(`MoveJ/11`). FAIRINO 는 `MoveJ`, `MoveL` 을 포함해 public 함수 20개가 겹친다. 개수로도 갈리지 않는 것(`NewSplinePoint/9`, `ExtAxisSyncMoveL/11`, `NewSpiral/11`)은 스크립트가 찾아 금지 목록에 넣는다. 전달 코드 안에서는 심볼 이름을 열쇠로 쓴다.
8. **연결되지 않는 함수.** 인자에 `std::` 형이 든 함수는 묶음의 스크립트가 찾아 금지 목록에 자동으로 넣고, 생성 단계 검사에서 막는다. 자식은 so 를 `RTLD_NOW` 로 열므로 빠져나간 것은 동작 전에 실패한다.
9. **실행기 선택.** `--robot <묶음 이름>`. 가상인지 알려 주는 값이 없는 로봇은 실행기에 준 주소가 `connect` 의 허용 목록에 있을 때만 붙는다(제어기가 돌려주는 주소는 컨테이너 안의 것이라 대조에 쓸 수 없다).
10. **그리퍼와 IO.** `MotionApi` 로만 쓴다. 로봇 클래스에 그리퍼·IO 함수가 있어도 규칙에서 금지한다. 그리퍼는 로봇과 별개의 장치로 두어야 로봇을 바꿔도 그대로다.
11. **손끝.** 좌표는 손끝 기준이다. 번호로 공구 좌표를 받는 로봇은 `robot.yaml` 의 `tool`, `user` 만 쓰고 규칙이 다른 번호를 거부한다.
12. **이동이 끝났다는 판단.** 제어기가 끝났다고 함, 목표에 도착함, (`sim.follow` 가 켜져 있으면) MuJoCo 팔이 따라옴.
13. **두산 경로.** 지우지 않고 `robots/doosan_m1013/` 으로 옮긴다. 옮긴 뒤에도 그대로 돌아야 한다.

## 5. 순서

| 단계 | 내용 | 맡는 PC |
|---|---|---|
| 0 | 가능성 확인 | 세 PC (대부분 끝남) |
| 1 | 세로 한 줄: 생성 코드의 `MoveJ` 하나가 크로스 빌드 → 자식 → 실행기 → SimMachine 까지 간다. 묶음 구조는 FAIRINO 것만 먼저 만든다 | 모델PC, 제어PC |
| 2 | FR3 의 MuJoCo 모델과 런치. SimMachine 의 관절값을 MuJoCo 가 따라간다 | 심PC |
| 3 | 규칙, 프롬프트, 매뉴얼 찾기, 모의 실행을 FAIRINO 묶음으로. 장면을 FR3 에 맞춘다 | 모델PC, 심PC |
| 4 | "A -> B" 가 FAIRINO 에서 끝까지 돈다 | 세 PC |
| 5 | 두산 것을 `robots/doosan_m1013/` 으로 옮기고 같은 시나리오를 다시 돌린다 | 세 PC |
| 6 | 손댄 곳의 표를 만든다 | 모델PC |

## 6. 정하지 않은 것

- ~~장면~~ 사용자 결정 2026-12-23: 장면을 줄이고 틀은 2개(A, B)로 한다. FR3 는 M1013 보다 훨씬 짧아 지금의 작업 범위(x 300~900)와 틀 셋이 들어가지 않는다. 틀의 크기는 그대로 두고 자리와 개수만 바꾼다. 장면의 치수(테이블, 틀의 자리, 고정 카메라, 작업 범위)는 로봇에 매인 값이므로 묶음에 둔다. 실제 범위는 심PC 가 MuJoCo 에서 잰다.
- **기다리는 이동.** `MoveJ` 의 `blendT=-1` 은 SDK 안에서 기다린다. 그 동안 실행기가 정지 요청을 받을 수 있는지에 따라 전달 방식이 갈린다. 제어PC 의 움직임 시험 결과를 보고 정한다.
- **올리지 않는 것.** FAIRINO 의 SDK, SimMachine 이미지, `frcobot_ros2` 의 URDF·메시(라이선스 없음), 문서를 옮긴 글. 실기 연결은 보류 중이다.
