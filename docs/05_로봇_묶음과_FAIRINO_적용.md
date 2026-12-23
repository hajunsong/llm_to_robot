# 로봇 묶음과 FAIRINO 적용: 작업 계획

작성 2026-12-23. 상태: **5단계까지 했다. 두 로봇 모두 `robots/` 아래 묶음에 있고, 생성한 "A -> B" 가 두산과 FAIRINO 의 시뮬레이션에서 끝까지 돈다([6절](#6-진행-기록)).** 작업 브랜치는 `fr10` 이다(이름만 그렇고 내용은 FAIRINO 전환). `main` 에는 푸시하지 않는다.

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

움직임 시험 (제어PC, 2026-12-23 저녁)

| 항목 | 결과 |
|---|---|
| SDK 제어 | WebApp 에서 켜지 않아도 `MoveJ` 가 돈다 (functional safety 를 켜지 않은 기본 상태) |
| 속도 | 최고 속도 = 180 deg/s(관절) 또는 1000 mm/s(직선) × 인자 % × 전역 %. 전역 값은 제어기에서 읽을 수 없어 실행기가 시작할 때 `SetSpeed` 로 정한다. 지금 규칙(선 250 mm/s, 관절 60 deg/s)은 전역 100 % 에서 `MoveL` 25 %, `MoveJ` 33.3 % |
| 기다리지 않는 이동 | `blendT=0`, `blendR=0` 은 3 ms 에 돌아온다. 돌아온 뒤 10 ms 쯤은 상태가 아직 "끝남"이라, 움직이기 시작한 것을 본 뒤 끝을 잡아야 한다 |
| 멈춤 | `StopMotion` 은 바로 먹고, 멈춘 뒤 풀지 않아도 다음 이동이 된다. 멈춘 것과 끝까지 간 것은 반환값으로 갈리지 않는다 |
| 오류 | 관절 한계 밖은 32, 닿을 수 없는 곳은 112 를 돌려주고 움직이지 않는다. 32 뒤에는 `ResetAllError` 전까지 모든 이동이 14 로 거부된다. 오류 코드 읽기는 0 을 주므로 반환값으로만 안다 |
| 아래를 보는 자세 | rx 180(-180 과 같음), ry 0, rz 가 수직축 회전 |
| 그리퍼 | 시뮬레이터에 없다. 설정이 저장되지 않고 기다리는 이동은 오류 73 |
| 공구 좌표 | `SetToolCoord(번호, z)` 로 손끝 거리를 맞출 수 있고, 이동의 `tool` 인자가 호출마다 적용된다 |
| 동시 연결 | 한 프로그램이 명령하는 동안 다른 프로그램의 읽기는 실패가 없다 |

남은 것: 심PC 에서 컨테이너를 멈췄다 띄웠을 때 설정이 남는지.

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

## 6. 진행 기록

### 1단계와 2단계 (2026-12-23)

- **세로 한 줄 통과.** `robots/fairino_fr3/tests/movej_one.cpp` 를 모델PC 에서 so 로 빌드해 `/motion/request` 로 보냈다. 제어PC 의 실행기 기록은 `GetActualJointPosDegree/2` → `MoveJ/10` → done 이고, 1번 관절이 SimMachine 과 MuJoCo 에서 모두 10도가 됐다. 0.49초 걸렸다. so 를 열 때 못 찾은 심볼은 없었다.
- **MuJoCo 모델.** FR3 의 모델을 URDF 에서 만들어 띄웠다. 플랜지 위치가 제어기의 계산과 0.01 mm 차이다. `/fr/joint_states`(100 Hz)를 따라 멈춘 뒤 오차 0.00도, 움직이는 동안 최대 1.4도다.
- **거부와 정지.** 관절 한계 밖의 `MoveJ` 와 허용하지 않은 함수는 까닭과 함께 실패한다. 이동 중 정지로 멈춘다. 정지를 보냈는데 목표까지 간 일이 한 번 있었고 원인은 모른다. 실행기가 멈췄는지 보고 다시 보낸다.
- **연결할 때.** 실행기가 붙을 때마다 자동 모드, enable, 전역 속도 100 %, 오류 풀기를 한다.

공통 코드에서 고친 곳 (로봇을 바꾸며 묶음 밖을 손댄 곳)

| PC | 파일 | 까닭 |
|---|---|---|
| 제어PC | `robot_pass.h` (새로), `drfl_pass.h` | 전달 코드의 공통 틀을 만들고 두산 것이 그 틀을 쓰게 함 |
| 제어PC | `backend.h` | SDK 객체와 잠금을 내주는 칸 |
| 제어PC | `child.cpp` | so 에 `run_robot` 이 있으면 그쪽으로 |
| 제어PC | `main.cpp` | `--robot <묶음 이름>`, 토픽 이름공간을 `robot.yaml` 에서 |
| 제어PC | `CMakeLists.txt` | SDK 경로를 받아 묶음의 소스를 빌드 |
| 심PC | `robot_model.py`, `robot_sim.launch.py`, `follow_joints.py`, `scenes/empty.xml`, `check_robot_model.py` (모두 새로) | 두산 패키지가 주던 것(MJCF, 제어기 설정, 관절값 따라가기)을 FAIRINO 는 주지 않음 |
| 모델PC | `cross_build.py`, `send_so.py` | 묶음 이름을 받아 그 묶음의 헤더로 빌드 |

### 3단계와 4단계 (2026-12-23)

- **"A -> B" 통과.** 모델PC 의 `robot_generate.py --pack fairino_fr3 "A -> B"` 가 만든 코드(qwen4:35b-a3b, 첫 시도에 검사와 모의 실행 통과)를 실행기로 보냈다. 38.94초에 `done run=0` 으로 끝났다. 실행기 기록은 CALL 23줄(`locate` 4, `MoveJ/10` 2, `MoveL/16` 12, 그리퍼 5)이고 거부·올리기·오류는 없었다. 끝난 뒤 인식한 칸은 A 가 비고 B 의 왼쪽 파랑·오른쪽 흰색이다. 틀은 97도로 돌아간 배치였다.
- **공구 좌표.** 생성 코드와 `limits` 는 손끝(2F-85 의 집는 점) 기준이다. 제어기의 공구 1번에 z 156.3 mm 를 넣고 `robot.yaml` 에 `tool: 1`, `tool_offset` 을 둔다. 값은 묶음의 준비 프로그램(`runner/set_tool.cpp`)이 넣고, 실행기는 시작할 때 제어기의 값과 `robot.yaml` 을 견줘 다르면 시작하지 않는다. 플랜지 기준(tool 0)으로 z 80 까지 내렸을 때는 MuJoCo 팔이 따라오지 못했다.
- **팔의 가지.** j5 = +90 가지를 쓴다. j5 = -90 가지는 앞쪽에서 1번 관절 한계에 걸리는 띠가 생긴다. `MoveL`, `MoveCart` 의 config -1 이 가지를 유지했다.
- **실행기.** `rules.yaml` 의 허용·금지·인자 규칙을 읽는다. 모르는 낱말이 있으면 시작하지 않는다. 그리퍼는 정해 둔 시간을 기다리지 않고 관절이 0.5초 멈춘 것을 보고 끝낸다.
- **인식.** 손목 카메라로 틀이 나오지 않았다. FR3 는 카메라가 테이블에서 516 mm(두산 약 930 mm)라 `fit_table` 이 틀 윗면을 비스듬히 지나는 평면을 골랐다. 점이 가장 많은 평면과 법선이 2도 안쪽으로 나란한 것만 후보로 삼게 고쳤다. 두산 틀·큐브 장면을 화면 없이 그린 영상 10장에서 결과가 전과 같다.
- **그리퍼의 회전 부호.** 심PC 가 모델의 몸체 자세로 계산해 맞다고 봤다(틀 회전각 60~120도에서 손가락이 벌어지는 축이 틀의 x축과 늘 직각). 화면으로 본 것은 아니다.

공통 코드에서 더 고친 곳

| PC | 파일 | 까닭 |
|---|---|---|
| 제어PC | `arm_model.h` (새로), `config.h`, `config.cpp`, `scene.cpp`, `scene.h` | 팔의 자세 계산, 관절 이름·한계, 손끝·카메라 자리가 `scene.cpp` 에 M1013 숫자로 박혀 있었음. `Config` 의 `arm` 으로 빼고 기본값을 M1013 으로 둠 |
| 제어PC | `ros_link.cpp` | 관절 이름을 `joint_1..6` 으로 박지 않고 설정에서 찾음 |
| 제어PC | `main.cpp` | 시작할 때 묶음의 규칙 파일 검사, 묶음의 설정 적용 (한 줄씩) |
| 제어PC | `CMakeLists.txt` | 준비 프로그램의 의존 |
| 심PC | `perception/detect.py` 의 `fit_table` | 위의 인식 |
| 심PC | `robot_model.py`, `robot_sim.launch.py` | `robot.yaml` 의 `scene` 으로 틀 장면을 만듦 |
| 모델PC | `robot_generate.py`, `robot_pack.py`, `robot_check.py`, `robot_dry_run.py`, `robot_dry_host.h`, `test_robot_check.py` (모두 새로) | 두산 생성기(`drfl_generate.py` 등)가 함수 이름과 자세 꼴을 코드에 갖고 있어, 묶음을 읽는 생성 경로를 따로 만듦 |
| 모델PC | `gen_common.py` (새로), `drfl_generate.py`, `dry_run.py` | 두 생성기가 같이 쓰는 부분을 꺼냄. 두산 쪽 시험과 프롬프트 출력은 전과 같음 |

확인하지 못한 것과 남은 것

- ~~두산 시뮬레이션을 띄운 회귀는 아직 하지 않았다.~~ 5단계에서 했다(아래).
- `fit_table` 의 2도가 잡음이 있는 실기 뎁스에서도 맞는지는 모른다.
- 모의 실행은 홈·관찰 자세의 손끝 자세 값을 몰라, 손끝 자세를 읽는 코드는 그 지점부터 실행기에서만 검사한다. 경로의 높이도 실행기만 본다.
- GUI 와 `llm_node.py` 는 아직 두산 생성기만 부른다.
- 공통에 남은 두산 값: `runner.yaml` 의 `tip_above_top`, `agree`, `perception.info_topic`, 속도 한계. `tests/frames_test.py` 와 평가 파일은 틀 3개를 가정한다. 인식 Node 는 `frames.yaml` 의 틀 셋을 그대로 읽어 C 를 "마커가 보이지 않음" 으로 낸다(사용자 결정: 인식 쪽은 고치지 않음).
- 생성 경로가 둘이다(`drfl_generate.generate` 와 `robot_generate.generate`). 두산을 묶음으로 옮기려면 포인터를 돌려주는 읽기 함수(`->`), 열거형 이름의 `equals`, 원호·주기 이동의 검사를 묶음 경로에 더해야 한다.

### 5단계: 두산을 묶음으로 옮김 (2026-12-23 밤)

사용자 지시: 두산도 `robots/doosan_m1013/` 으로 옮기고, 파일 이름이 로봇별로 구분되게 규칙을 맞추고, 옮긴 뒤 동작을 확인한다.

정한 것 (사용자 결정)

- **이름 규칙.** 로봇에 매인 코드 파일은 `<역할>_<로봇>` (`generate_doosan.py`, `pass_fairino.cpp`). 값 파일(`rules.yaml`, `robot.yaml`, `prompt.md`)은 폴더로 구분한다. 실행기 옵션(`--robot drfl`)과 생성 코드가 포함하는 헤더 이름(`motion_drfl.h`, `motion_robot.h`)은 그대로 둔다. FAIRINO 묶음의 파일도 같은 규칙으로 바꿨다.
- **생성기는 로봇마다 따로 둔다.** 공용 생성기는 두지 않는다. 묶음을 읽던 `robot_generate.py` 등은 FAIRINO 전용으로 그 묶음에 넣었다. `windows/llm_node/` 에는 로봇과 무관한 도구만 남는다.
- 실행기의 구조(호출마다 검사, 로봇의 코드를 빌드해 넣음)와 GUI 는 그대로 둔다. 자리와 이름만 옮겼고 동작은 바꾸지 않았다.

옮긴 것은 파일 38개다(커밋 `6afe530`). 구성과 옮긴 뒤의 이름은 [../robots/README.md](../robots/README.md)에 있다. 내용을 고친 곳은 경로와 불러오는 이름뿐이고, 두 곳만 새로 만들었다: `child.cpp` 의 두산 부분을 `robots/doosan_m1013/runner/child_doosan.inc` 로 꺼냈고, `tests/kill_while_moving.py` 가 실행기 인자(에뮬레이터 주소)를 받게 했다. `drfl_wire.h` 는 두 로봇이 같이 써서 `src/wire.h` 로 실행기에 남겼다.

확인한 것. "전" 은 옮기기 직전(`ac66c38`)에 같은 날 잰 값이다.

| 확인 | 전 | 옮긴 뒤 |
|---|---|---|
| 모델PC: 프롬프트 출력 3개(두산 틀·큐브, FAIRINO 틀), 검사기 시험 `test_check` 43, `test_check_doosan` 53, `test_check_fairino` 59, 규칙 파일 검사 2개 | 통과 | 출력이 한 줄도 다르지 않음 |
| 모델PC: so 빌드 (두산, FAIRINO) | | 둘 다 됨 |
| 모델PC: GUI 띄우기 (두산, `--pack fairino_fr3`) | | 둘 다 오류 없이 뜸 (25초 띄워 봄. 버튼은 누르지 않음) |
| 제어PC: 새로 빌드 | | 오류·경고 0 |
| 제어PC: `layout_test`, `run_fake`, `run_ros_fake`, `run_ros_frames` | 4/4, 25/25, 39/39, 17/17 | 같음 |
| 심PC: 두산 런치 `robots/doosan_m1013/sim/sim_doosan.launch.py` | | 오류 없이 뜸. PID 설정을 묶음의 `sim/pids.yaml` 에서 읽음 |
| 두산: `kill_while_moving.py` (자식 강제 종료, 정지 명령, 다시 실행) | 돌리지 못함 (주소를 받지 않았음) | 종료 코드 0. 멈출 때까지 0.13초와 0.07초 |
| 두산: `robot_topics.py running` | 6번 중 3번 26/26, 3번 25/26 | 3번 중 2번 26/26, 1번 25/26 |
| 두산: `frames_test.py 1 2` | 3/3, 최대 2.3 mm | 3/3, 최대 2.0 mm |
| 두산: 생성한 "A -> B" (`llm_node.py`) | done, 호출 27줄 | done, 호출 27줄(같은 구성), 거부·오류 0. "C -> A" 도 done, 23줄 |
| 심PC: FAIRINO 런치 `robots/fairino_fr3/sim/sim_fairino.launch.py` | | 오류 없이 뜸 |
| FAIRINO: 생성한 "A -> B" (`generate_fairino.py` → `send_so.py --pack`) | 38.94초 done, 호출 23줄 (4단계) | 39.64초 done, 호출 23줄(같은 구성), 거부·오류 0 |

- `robot_topics.py` 에서 가끔 떨어지는 항목은 옮기기 전과 같은 "로봇 상태는 1초에 2번" 이다(2초에 1번 온 때가 있음). 원인은 보지 않았다. 가짜 로봇에서는 21/21 이다.
- 로봇을 바꿀 때마다 세 PC 에서 띄운 것을 모두 내리고 다시 띄웠다. 그 차례로 두산 → FAIRINO → 두산을 오가는 동안 걸린 곳은 없었다.
- 심PC 에만 있던 커밋 `9550177`(FAIRINO 전체 뷰 카메라를 `robot.yaml` 의 `scene.overview` 로)을 같이 합쳤다(`666d070`).

확인하지 못한 것과 남은 것

- GUI 의 버튼(코드 만들기, 실행, 조그)은 옮긴 뒤 눌러 보지 않았다. GUI 가 부르는 생성 함수는 `llm_node.py` 와 같은 것이다.
- FAIRINO 에서는 `frames_test.py`, `robot_topics.py`, `kill_while_moving.py` 를 돌리지 않았다("A -> B" 만 봄).
- 큐브 장면은 띄우지 않았다(프롬프트 출력만 견줌). 평가 도구 `eval_doosan.py`, `eval_sim_doosan.py`, `trace_sim_doosan.py` 는 불러오기만 확인했다.
- `linux/tools/three_pc/ab2.cpp` 는 빌드 명령의 include 경로만 문서에서 고쳤고 다시 빌드해 보지 않았다.
- 묶음 밖에 남은 두산의 것은 [../robots/README.md](../robots/README.md#폴더-밖에-남은-로봇의-것)에 적었다. 실행기의 기본값, 실행기 빌드에 로봇 코드가 들어가는 구조, 모의 장면, `model_builder.py`, GUI 의 조그와 손끝 높이.
- 이 문서의 2절과 6절 앞부분, [03](03_DRFL_전환_계획.md), [04](04_매뉴얼_기반_DRFL_코드_생성_계획.md)에 나오는 파일 이름은 그때의 이름이다.

## 7. 정하지 않은 것

- ~~장면~~ 사용자 결정 2026-12-23: 장면을 줄이고 틀은 2개(A, B)로 한다. FR3 는 M1013 보다 훨씬 짧아 지금의 작업 범위(x 300~900)와 틀 셋이 들어가지 않는다. 틀의 크기는 그대로 두고 자리와 개수만 바꾼다. 장면의 치수(테이블, 틀의 자리, 고정 카메라, 작업 범위)는 로봇에 매인 값이므로 묶음에 둔다. 실제 범위는 심PC 가 MuJoCo 에서 잰다.
- ~~기다리는 이동~~ 2026-12-23: 두산 경로와 같게, 실행기가 바로 돌아오는 꼴(`blendT=0`, `blendR=0`)로 바꿔 보내고 끝을 기다린다. 정지는 `StopMotion`, 도착은 관절값으로 확인한다. 이동이 0 이 아닌 값을 돌려주면 실행을 끝내고 `ResetAllError` 를 부른다.
- **올리지 않는 것.** FAIRINO 의 SDK, SimMachine 이미지, `frcobot_ros2` 의 URDF·메시(라이선스 없음), 문서를 옮긴 글. 실기 연결은 보류 중이다.
