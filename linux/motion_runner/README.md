# motion_runner: C++ 동작 코드(so) 실행기

LLM 이 쓴 C++ 동작 코드를 ROS2 로 받아 so 로 빌드하고, 계속 떠 있는 실행기가 읽어 실행합니다. 지금은 시뮬레이션에서만 씁니다. 실기에 연결되어 있으면 시작하지 않습니다.

```text
모델PC ── /motion/request ──▶ motion_runner (계속 떠 있음, 로봇 연결과 제한을 가짐)
       ◀── /motion/status ──      │  코드 검사 → so 빌드 → so 하나마다 새로 띄움
                                  └─ motion_child ── dlopen(motion_NNN.so) → run(&api)
                                         movej/movel/gripper/locate 는 소켓으로 motion_runner 에 요청
```

so 가 죽거나 끝나지 않아도 `motion_runner` 는 살아 있고, 이동 중이었다면 `move_stop` 으로 로봇을 멈춥니다.

## 빌드와 실행

```bash
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
cd linux/motion_runner
cmake -S . -B build && cmake --build build

# 로봇 없이 확인
python3 tests/run_fake.py        # so 실행, 제한, 코드 검사 (ROS 없이도 빌드되고 돈다)
python3 tests/run_ros_fake.py    # /motion/* 토픽 약속

# 시뮬레이션. 터미널을 나눠 차례로 띄운다
ros2 launch ../sim/launch/m1013_mujoco.launch.py
python3 ../perception/perception_node.py
./build/motion_runner            # --scene fixed 를 주면 인식 대신 ../config/objects.yaml 의 고정 좌표

python3 tests/send_motion.py ../../motion/examples/pick_red_place_blue_hole.cpp
python3 tests/place_cubes.py     # 큐브를 처음 자리로 (red_cube=600,-120 처럼 옮길 수도 있음)
```

## 물체 위치

1. 인식 Node([../perception/](../perception/))가 카메라 기준 좌표를 계속 냅니다.
2. 실행기는 시작할 때와 동작을 끝낸 뒤 관찰 자세(`config/runner.yaml` 의 `observe_joints`)로 가서 쉽니다. **실행기를 띄우면 로봇이 바로 움직입니다.** 이 자세에 멈춰 있을 때만 베이스 기준 손끝 좌표를 계산해 `/motion/scene` 으로 냅니다.
3. 요청을 받으면 관찰 자세에서 다시 재고, 그 값을 고정한 뒤 동작 코드를 실행합니다. `locate` 는 고정한 값만 돌려줍니다.
4. 실패했거나 정지시킨 뒤에는 그 자리에 있습니다. 다음 요청 때 관찰 자세로 갑니다. 그 사이 `/motion/scene` 은 예전 값입니다.

기본 관찰 자세에서는 테이블 전체가 보입니다. `/motion/set_observe` 로 바꿀 수 있고, 바꾼 값은 `config/observe_joints.json` 에 저장되어 다시 띄워도 남습니다. 기본값으로 돌아가려면 이 파일을 지우고 다시 띄웁니다. 관절 한계를 넘거나, 홈에서 그 자세까지 가는 동안 손끝·카메라·손목·팔꿈치가 110 mm 보다 낮아지면 거부합니다. 팔이 자기 몸이나 다른 물체에 부딪히는지는 확인하지 않습니다.

## ROS2 토픽

모두 `std_msgs/String` 이고 내용은 JSON 입니다. QoS 는 reliable, depth 10 이고 `/motion/scene` 과 `/motion/observe` 만 transient_local 입니다.

| 토픽 | 방향 | 내용 |
|---|---|---|
| `/motion/scene` | 보냄 | `{"objects", "places", "limits"}`. 좌표는 `locate` 가 돌려주는 값(mm) |
| `/motion/request` | 받음 | `{"id", "source"}`. 같은 id 는 한 번만 처리 |
| `/motion/status` | 보냄 | `{"id", "stage", "detail"}` |
| `/perception/objects` | 받음 | `{"stamp", "frame", "objects", "places"}`. 윗면 중심, 카메라 기준(mm) |
| `/motion/stop` | 받음 | `{"id"}`. id 가 달라도 실행 중이면 멈춤 |
| `/motion/set_observe` | 받음 | `{"id", "joints"}`. 관찰 자세 바꾸기(deg). 로봇은 움직이지 않고 다음 이동부터 씀 |
| `/motion/observe` | 보냄 | `{"joints", "id", "error"}`. 지금 쓰는 관찰 자세와 마지막 요청의 결과. transient_local, depth 1 |

`stage` 는 실행을 시작할 때 `running`, 끝날 때 `build_failed` / `done` / `failed` / `busy` 가운데 하나입니다.

## 표준 입력 명령

시험할 때는 빌드해 둔 so 를 직접 실행할 수 있습니다(`./build_motion.sh x.cpp` 가 so 경로를 출력).

| 명령 | 동작 |
|---|---|
| `run <so 경로>` | so 를 실행하고 `RESULT <so> <상태> <이유>` 한 줄을 출력 |
| `stop` | 실행 중인 so 와 로봇을 멈춤 |
| `quit` | 끝냄 |

상태는 `ok`(끝까지 수행), `failed`(동작 실패, 버전 불일치), `crashed`(so 가 죽음), `killed`(시간 초과, 정지 명령), `error`(so 를 읽지 못함)입니다. 함수 호출 없이 10초(`--idle-timeout`)가 지나거나 전체 300초(`--total-timeout`)를 넘으면 강제로 끝냅니다.

## 알아 둘 것

- 두산 이동 서비스는 닿지 않는 좌표나 관절 한계를 넘는 명령을 거부해도 `success=True` 를 돌려줍니다. 그래서 이동 뒤에 현재 위치를 읽어 도착했는지 확인합니다(2mm, 1도).
- 그리퍼를 움직이기 전 1.5초, 움직인 뒤 4초를 기다립니다. 손끝 → 플랜지 변환도 실행기가 합니다. 그리퍼가 아래를 향한 자세에서만 맞습니다.
- 이동 제한(범위, 높이, 속도, 가속도)은 `config/runner.yaml` 의 `limits` 이고 시뮬레이션용 값입니다. 벗어나면 움직이지 않고 실패로 끝납니다. `movej` 는 홈 자세로만, `movel` 은 그리퍼가 아래를 향한 자세(0, 180, 0)로만 갈 수 있습니다.
- 홈이나 관찰 자세로 가기 전에 손끝이 `travel_z` 보다 낮으면 먼저 곧게 올립니다. 그리퍼는 그대로 둡니다.
- 그리퍼가 물체를 실제로 잡았는지는 확인하지 않습니다. 놓쳐도 `done` 이 됩니다.
- `motion_runner` 자체가 강제 종료되면 진행 중이던 이동 하나는 끝까지 갑니다.
- 같은 네트워크의 ROS2 Node 는 누구나 `/motion/request` 로 코드를 보낼 수 있습니다. 그래서 코드는 `#include "motion.h"` 만 허용하고, so 를 돌리는 자식은 파일(`/usr` 과 so 읽기만 가능), 네트워크, 새 프로세스를 쓰지 못하게 막습니다. 로봇을 움직이는 것 자체는 막지 못합니다.

## 폴더

| 경로 | 내용 |
|---|---|
| [../../motion/](../../motion/) | 공용 헤더와 예제. 생성 코드가 쓰는 `motion.h` 와 so 의 약속 `motion_abi.h` |
| `src/` | 실행기와 자식 프로세스. `backend_sim.cpp` 가 시뮬레이션, `backend_fake.cpp` 가 호출만 찍는 가짜 |
| `config/runner.yaml` | 이동 제한, 관찰 자세, 카메라 위치. 고정 좌표는 `linux/config/objects.yaml` 을 씀 |
| `tests/` | `run_fake.py`(로봇 없이), `kill_while_moving.py`(이동 중 중단, 시뮬레이션 필요), `send_motion.py`(코드 보내기), `place_cubes.py`(큐브 옮기기), `set_observe.py`(관찰 자세 바꾸기), `scene_accuracy.py`(인식 좌표 오차), `cube_pos.py`(전경 카메라로 빨간 큐브 위치 재기) |
