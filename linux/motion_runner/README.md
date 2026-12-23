# motion_runner: C++ 동작 코드(so) 실행기

모델PC 가 빌드한 동작 so 를 ROS2 로 받아, 계속 떠 있는 실행기가 읽어 실행합니다. 빌드는 모델PC 에서 합니다. 지금은 시뮬레이션에서만 씁니다. 실기에 연결되어 있으면 시작하지 않습니다.

로봇에는 DRFL(두산 C++ 라이브러리)로 직접 연결합니다. 이동 명령과 정지를 보내고, 읽은 관절값을 `/dsr01/joint_states` 로 냅니다. 두산 ROS2 제어기(`dsr_controller2`)는 쓰지 않습니다.

```text
모델PC ── /motion/request ──▶ motion_runner (계속 떠 있음, 로봇 연결과 제한을 가짐)
       ◀── /motion/status ──      │  so 형식 확인 → so 하나마다 새로 띄움
                                  └─ motion_child ── dlopen(so) → run(&api)
                                         movej/movel/gripper/locate 는 소켓으로 motion_runner 에 요청
```

so 가 죽거나 끝나지 않아도 `motion_runner` 는 살아 있고, 이동 중이었다면 로봇을 멈춥니다.

## 빌드와 실행

```bash
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
cd linux/motion_runner
cmake -S . -B build && cmake --build build

# 로봇 없이 확인
python3 tests/run_fake.py        # so 실행, 제한 (ROS 없이도 빌드되고 돈다)
python3 tests/run_ros_fake.py    # /motion/* 토픽 약속
python3 tests/run_ros_frames.py  # 틀 장면의 약속 (expect, 두 카메라 비교, 회전각)
python3 tests/robot_topics.py    # 조그, 관절 이동, 정지, 로봇 상태 토픽

# 시뮬레이션. 터미널을 나눠 차례로 띄운다
ros2 launch ../../robots/doosan_m1013/sim/sim_doosan.launch.py   # 에뮬레이터와 MuJoCo. 두산 ROS2 제어기는 띄우지 않는다
python3 ../perception/perception_node.py
./build/motion_runner            # 고르지 않으면 틀 장면
                                 # --scene cubes: 큐브 장면 (launch 에 scene:=cubes, 인식 Node 에 --scene cubes)
                                 # --scene fixed: 큐브 장면에서 인식 대신 ../config/objects.yaml 의 고정 좌표

python3 tests/frames_test.py 3 2   # 틀 장면: 리셋하고 틀 사이로 옮기기

# 큐브 장면으로 띄웠을 때
python3 tests/send_motion.py ../../motion/examples/pick_red_place_blue_hole.cpp
python3 tests/place_objects.py     # 큐브를 처음 자리로 (red_cube=600,-120 처럼 옮길 수도 있음)
```

## 에뮬레이터와 MuJoCo 를 다른 PC 에 둘 때

에뮬레이터는 ROS 를 쓰지 않는 Docker 컨테이너이고 TCP 12345 번으로 DRFL 연결만 받습니다. 실행기만 에뮬레이터에 연결하므로 에뮬레이터는 어느 PC 에 있어도 됩니다.

```bash
# 에뮬레이터를 둘 PC (Docker 만 있으면 된다)
docker run -dit --rm --name dsr01_emulator --env ROBOT_MODEL=M1013 -p 12345:12345 doosanrobot/dsr_emulator:3.0.1

# MuJoCo 를 둘 PC. 떠 있는 에뮬레이터 컨테이너를 건드리지 않고 MuJoCo 쪽만 띄운다
ros2 launch ../robots/doosan_m1013/sim/sim_doosan.launch.py emulator:=false

# 실행기를 둘 PC
./build/motion_runner --drfl-host <에뮬레이터 PC 의 주소> --drfl-port 12345
```

- `emulator:=false` 를 주지 않으면 launch 가 같은 이름의 컨테이너를 지우고 새로 띄우며, 끌 때도 지웁니다.
- 실행기는 MuJoCo 의 팔이 따라왔는지 `/dsr01/mj/joint_states` 로 확인하므로 MuJoCo 가 없으면 값 읽기만 되고 이동은 실패합니다.
- PC 사이를 ROS2 로 오가는 것: 실행기가 내는 `/dsr01/joint_states` 와 그리퍼 명령, MuJoCo 가 내는 `/dsr01/mj/joint_states`, 물체를 옮기는 서비스(`set_free_joint_state`. 리셋, `set_slots.py`, `place_objects.py`), 카메라 영상. PC 들의 `ROS_DOMAIN_ID` 가 같아야 합니다.
- 확인한 것(2026-12-22): 에뮬레이터만 다른 PC 에 두고 MuJoCo, 인식 Node, 실행기는 한 PC 에 둔 구성에서 이동과 틀 사이 옮기기가 됩니다. MuJoCo 까지 다른 PC 에 둔 구성은 아직 확인하지 않았습니다.

## 물체 위치

1. 인식 Node([../perception/](../perception/))가 카메라 기준 좌표를 계속 냅니다.
2. 실행기는 시작할 때와 동작을 끝낸 뒤 관찰 자세(`config/runner.yaml` 의 `observe_joints`)로 가서 쉽니다. **실행기를 띄우면 로봇이 바로 움직입니다.** 이 자세에 멈춰 있을 때만 베이스 기준 손끝 좌표를 계산해 `/motion/scene` 으로 냅니다.
3. 요청을 받으면 관찰 자세에서 다시 재고, 그 값을 고정한 뒤 동작 코드를 실행합니다. `locate` 는 고정한 값만 돌려줍니다.
   큐브 장면에서는 이때 손목 카메라와 고정 카메라가 잰 물체의 수평 위치를 비교해, `config/runner.yaml` 의 `perception.agree` 보다 다르면 로봇을 움직이지 않고 `failed` 를 보냅니다. 집을 좌표는 손목 카메라의 값입니다. 고정 카메라에 안 보이는 물체는 비교하지 않습니다. 리셋 뒤의 확인에도 같은 비교가 들어갑니다. 틀 장면의 비교는 아래 [틀 장면](#틀-장면)에 있습니다.
4. 실패했거나 정지시킨 뒤에는 그 자리에 있습니다. 다음 요청 때 관찰 자세로 갑니다. 그 사이 `/motion/scene` 은 예전 값입니다.

기본 관찰 자세에서는 테이블 전체가 보입니다. `/motion/set_observe` 로 바꿀 수 있고, 바꾼 값은 `config/observe_joints.json` 에 저장되어 다시 띄워도 남습니다. 틀 장면은 따로 `config/observe_joints_frames.json` 에 저장합니다. 기본값으로 돌아가려면 이 파일을 지우고 다시 띄웁니다. 관절 한계를 넘거나, 홈에서 그 자세까지 가는 동안 손끝·카메라·손목·팔꿈치가 `travel_z`(큐브 장면 110 mm, 틀 장면 160 mm)보다 낮아지면 거부합니다. 팔이 자기 몸이나 다른 물체에 부딪히는지는 확인하지 않습니다.

## DRFL 함수를 그대로 쓰는 코드

so 가 `run` 대신 `run_drfl` 을 내보내면 두산 DRFL 함수를 그대로 쓴 코드로 보고 실행합니다(약속: [../../robots/doosan_m1013/include/motion_drfl.h](../../robots/doosan_m1013/include/motion_drfl.h)). 받는 토픽과 결과는 같습니다. 가상 로봇에서만 됩니다.

- 코드는 지금처럼 격리된 자식 프로세스에서 돕니다. `CDRFLEx` 가 부르는 두산의 C 함수는 자식이 같은 이름으로 채워, 호출을 실행기에 넘깁니다. 이 전달 코드는 빌드할 때 `robots/doosan_m1013/runner/gen_doosan.py` 가 두산 헤더에서 만듭니다(315개. 콜백을 받는 함수 등 51개는 만들지 않음).
- 실행기는 호출마다 규칙 파일 [../../robots/doosan_m1013/rules.yaml](../../robots/doosan_m1013/rules.yaml) 과 대조합니다. `allow` 에 없으면 거부하고, `args` 의 `max`·`equals`·`range` 와 이름 붙은 검사(작업 범위, 그리퍼 방향, 관절 경로 등)를 봅니다. `max` 는 0 보다 크고 그 값 이하, `range: [a, b]` 는 a 이상 b 이하입니다. `args` 의 규칙은 이동이 아닌 함수(`ikin` 등)에도 적용됩니다. 허용 목록과 `max`·`equals`·`range` 는 파일만 고치면 바뀝니다. 다른 파일은 `--drfl-rules <경로>` 로 줍니다. 파일이 없으면 DRFL 코드는 실행하지 않습니다.
- 끝난 뒤 돌아오는 이동(`movej`, `movel` 등)은 실행기가 규칙을 확인한 뒤 언제나 비동기 짝(`amovej`, `amovel` 등)으로 바꿔 보냅니다. 자식은 `check_motion` 을 0.01초마다 물으며 기다립니다. 실행기는 컨트롤러가 끝나고, MuJoCo 팔이 따라오고, 목표에 도착한 것을 확인한 뒤에 0 을 줍니다.
- 거부했거나 실패한 호출은 so 로 돌아가지 않고 자식이 거기서 끝납니다. 이유는 `movel: 제한: ...` 처럼 함수 이름을 붙여 `/motion/status` 의 `detail` 로 나갑니다.
- 좌표는 손끝 기준입니다. so 의 첫 DRFL 호출 때 손끝을 컨트롤러의 TCP 로 등록하고 실행이 끝나면 지웁니다(각 약 1초). 평소에는 등록하지 않아 조그와 `motion.h` 경로는 로봇(플랜지) 기준 그대로입니다.
- `--robot fake` 에서는 이동 함수를 규칙만 보고 통과시키고, 값을 읽는 함수는 거부합니다.

알려진 문제 (2026-12-18, 에뮬레이터):
- `movesx` 를 한 번 실행하면 그 뒤 DRFL 코드의 `movel`·`movec` 가 목표보다 z 로 1.00 mm 높게 끝납니다. 실행기를 다시 띄워도 남는 일이 있었습니다. `motion.h` 경로와 조그에는 영향이 없습니다. 원인은 모릅니다. 그래서 규칙 파일에서 막아 두었습니다(사용자 결정 2026-12-18). 다시 허용해 시험한 뒤에는 에뮬레이터를 다시 띄워 지우는 것이 안전합니다(이것으로 지워지는지는 확인하지 않았습니다).
- `move_spiral` 은 컨트롤러가 성공으로 답하지만 움직이지 않아 규칙 파일에서 막아 두었습니다.
- `moveb` 는 구간의 점들만 봅니다(원호 구간도 점만). 막아 둔 `movesx` 의 검사도 점들만 보고 점 사이의 휘어짐은 보지 않습니다.
- 허용 목록의 함수 가운데 실제로 불러 본 것은 이동 7개와 읽기·계산 12개입니다.

## ROS2 토픽

모두 `std_msgs/String` 이고 내용은 JSON 입니다. QoS 는 reliable, depth 10 이고 `/motion/scene` 과 `/motion/observe` 만 transient_local 입니다.

| 토픽 | 방향 | 내용 |
|---|---|---|
| `/motion/scene` | 보냄 | `{"objects", "places", "limits"}`. 좌표는 `locate` 가 돌려주는 값(mm). 틀 장면은 아래 [틀 장면](#틀-장면). `limits` 의 `start_joint`(deg)와 `start_tip`(손끝 x, y, z, a, b, c)은 so 가 시작될 때의 자세, 곧 관찰 자세의 값이다. 관찰 자세를 바꾸면 같이 바뀌고, 손끝 자세를 구하지 못하면(로봇 없는 시험, 고정 좌표) 둘 다 없다 |
| `/motion/request` | 받음 | `{"id", "so", "expect"}`. `so` 는 so 파일의 base64 (4 MB 까지). `expect` 는 틀 장면에서만, 없어도 됨. 같은 id 는 한 번만 처리 |
| `/motion/status` | 보냄 | `{"id", "stage", "detail"}` |
| `/perception/objects` | 받음 | 큐브 장면. `{"stamp", "camera", "frame", "objects", "places"}`. 윗면 중심, 카메라 기준(mm). `camera` 는 `wrist` 나 `fixed` |
| `/perception/frames` | 받음 | 틀 장면. 카메라마다 틀의 위치와 칸의 상태. [../perception/](../perception/) 참고 |
| `/motion/reset` | 받음 | `{"id"}`. 물체를 무작위 자리로 옮김. 회신은 `/motion/status`. 아래 [리셋](#리셋) 참고 |
| `/motion/stop` | 받음 | `{"id"}`. id 가 달라도 실행 중이면 멈춤 |
| `/motion/set_observe` | 받음 | `{"id", "joints"}`. 관찰 자세 바꾸기(deg). 로봇은 움직이지 않고 다음 이동부터 씀 |
| `/motion/observe` | 보냄 | `{"joints", "id", "error"}`. 지금 쓰는 관찰 자세와 마지막 요청의 결과. transient_local, depth 1 |

`stage` 는 실행을 시작할 때 `running`, 끝날 때 `done` / `failed` / `busy` 가운데 하나입니다.

### 로봇 상태, 조그, 관절 이동, 정지

GUI 의 조그·"관찰 자세로 이동"·정지도 실행기를 거칩니다. `/motion/jog` 만 best_effort 입니다.

| 토픽 | 방향 | 내용 |
|---|---|---|
| `/motion/robot` | 보냄 | `{"virtual", "connected", "state"}`. 0.5초마다, `state` 가 바뀌면 바로. `state` 는 `idle`, `busy`(so 실행, 리셋, 시작할 때 관찰 자세로 가는 중), `move`, `jog` |
| `/motion/move_joint` | 받음 | `{"id", "joints", "speed"}` (deg, deg/s). 회신은 `/motion/status` 의 `running` 뒤 `done` / `failed` / `busy` |
| `/motion/jog` | 받음 | `{"id", "axis", "reference", "speed"}`. 누르는 동안 같은 `id` 로 되풀이해서 보냄. `speed` [%] 의 부호가 방향 |
| `/motion/stopped` | 보냄 | `{"id", "ok"}`. `/motion/stop` 의 회신. 로봇에 정지를 보냈으면 `ok` 가 `true` |
| `/dsr01/joint_states` | 보냄 | `sensor_msgs/JointState`, `joint_1`~`joint_6`, rad. 100 Hz. GUI 와 MuJoCo 가 받음 |

- 실행기는 `/motion/robot` 의 `connected` 를, 컨트롤러와의 연결이 끊겼거나 제어권을 잃었거나 명령 처리가 2초 넘게 멈췄을 때 `false` 로 냅니다. 실행기가 죽으면 이 토픽과 관절값이 모두 끊기고 MuJoCo 의 팔은 그 자리에 멈춥니다.
- 관절 이동은 속도(`joint_speed` 이하), 관절 한계, 지금 자세에서 목표까지 가는 동안의 높이(손끝·카메라·손목·팔꿈치가 `travel_z` 이상)를 확인합니다. 손끝이 `travel_z` 보다 낮으면 먼저 곧게 올린 뒤 이동합니다.
- 조그는 `speed` 가 0 인 신호가 오거나 신호가 200 ms 끊기면 멈추고, 끝날 때 `/motion/status` 로 `done` 이나 `failed` 를 한 번 보냅니다(`running` 은 보내지 않음). 끝난 `id` 로 늦게 온 신호는 무시합니다. `axis` 는 0~11(관절 1~6, x, y, z, rx, ry, rz), `reference` 는 0(베이스)~2 입니다. 높이·범위 제한은 걸지 않습니다. 관절 한계에서 스스로 멈춘 것은 따로 알리지 않습니다.
- `/motion/stop` 은 쉬는 중에도 로봇에 정지를 보냅니다. 기억해 두지 않으므로 다음 요청에는 영향이 없습니다.
- 관절 이동과 조그는 쉬는 중일 때만 받고, 아니면 `busy` 로 답합니다.

받은 so 는 x86-64 공유 라이브러리인지, 잘리지 않았는지 확인하고 `build/so/received.so` 로 저장합니다(다음에 받으면 덮어씀). 잘못됐으면 로봇을 움직이지 않고 `failed` 를 보냅니다. so 는 glibc 2.39 이하에 맞추고, 다른 라이브러리는 `/usr` 아래 있는 것만 쓸 수 있습니다.

## 틀 장면

기본 장면입니다. 이름과 JSON 은 [계획 문서](../../docs/01_틀_옮기기_계획.md)의 "두 PC 사이의 약속"을 따릅니다.

- `/motion/scene` 의 좌표는 `A_left` 처럼 칸 이름으로 나가고, 손끝 x, y, z 에 그리퍼의 회전각이 붙습니다. 빈 칸은 칸의 중심이고, 물체가 든 칸은 잰 물체의 중심 쪽으로 최대 4 mm 옮긴 자리입니다.
- 손끝 높이는 `../config/frames.yaml` 의 마커 판 높이와 물체 지름으로 계산합니다. 2F-85 는 오므릴수록 손가락 끝이 내려가므로, 물체를 쥔 상태에서 손가락이 마커 판 위로 4 mm 지나가게 합니다.
- 움직이기 전에 관찰 자세에서 다시 재고, 아래에 해당하면 로봇을 움직이지 않고 `failed` 를 보냅니다.
  - 두 카메라가 잰 칸의 위치가 3 mm 넘게 다르거나 칸의 상태가 다를 때. 고정 카메라에 안 보이는 틀은 비교하지 않습니다.
  - 요청의 `expect` 에 적힌 칸의 상태가 지금과 다를 때.
- 리셋은 틀 셋의 자리(중심 x 560~680, y -330~330)와 방향(기준에서 ±15도), 원기둥이 든 칸을 무작위로 정합니다. 범위는 `config/runner.yaml` 의 `frames.reset` 에 있습니다.

```bash
python3 tests/frames_test.py 10 2   # 시뮬레이션. 리셋 10번, 리셋마다 틀 하나를 비워 옮기기 2번
```

## 리셋

큐브 장면의 설명입니다. 틀 장면도 순서는 같습니다.


`/motion/reset` 은 시뮬레이션에서만 됩니다(`--scene fixed` 와 로봇 없는 시험에서는 `failed`).

1. 그리퍼를 열고, 낮으면 곧게 올린 뒤 관찰 자세로 갑니다.
2. 큐브 셋과 홀 둘의 새 자리를 모두 정한 다음 한 번에 옮깁니다. 자리를 못 찾으면 아무것도 옮기지 않고 `failed` 입니다. 홀에 들어 있거나 테이블에서 떨어진 큐브도 돌아옵니다.
3. 다섯 개가 모두 새 자리에서 보이면 `/motion/scene` 을 낸 뒤 `done` 을 보냅니다. `detail` 은 새 좌표입니다.

자리는 이동 범위에서 5 mm 안쪽(`limit_margin`. 잰 좌표가 놓은 자리와 1~2 mm 달라도 범위를 넘지 않게)이면서 테이블 안이고, 지금 관찰 자세의 카메라에 전체가 보이며, 열린 그리퍼가 옆 물체에 닿지 않을 만큼 떨어져 있습니다. 간격과 물체 크기는 `config/runner.yaml` 의 `reset` 에 있습니다. 관찰 자세가 테이블을 조금만 비추면 자리를 못 찾을 수 있습니다.

리셋하는 동안 다른 요청은 `busy`, `/motion/set_observe` 는 거부됩니다. `/motion/stop` 으로 멈출 수 있습니다.

홀은 옮길 수 있도록 고정하지 않고 바닥판을 50 kg 으로 했습니다.

```bash
./build/layout_test ../config/objects.yaml config/runner.yaml  # 자리 정하기만. 로봇 없이
python3 tests/reset_test.py 10 3 # 큐브 장면의 시뮬레이션. 리셋 10번, 그 가운데 3번은 홀에 넣기까지
```

## 표준 입력 명령

시험할 때는 빌드해 둔 so 를 직접 실행할 수 있습니다(`./build_motion.sh x.cpp` 가 so 경로를 출력).

| 명령 | 동작 |
|---|---|
| `run <so 경로>` | so 를 실행하고 `RESULT <so> <상태> <이유>` 한 줄을 출력 |
| `stop` | 실행 중인 so 와 로봇을 멈춤 |
| `quit` | 끝냄 |

상태는 `ok`(끝까지 수행), `failed`(동작 실패, 버전 불일치), `crashed`(so 가 죽음), `killed`(시간 초과, 정지 명령), `error`(so 를 읽지 못함)입니다. 함수 호출 없이 10초(`--idle-timeout`)가 지나거나 전체 300초(`--total-timeout`)를 넘으면 강제로 끝냅니다.

## 알아 둘 것

- 컨트롤러는 닿지 않는 좌표나 관절 한계를 넘는 명령을 받아도 성공으로 답하고 움직이지 않습니다. 그래서 이동 뒤에 현재 위치를 읽어 도착했는지 확인합니다(2mm, 1도). 컨트롤러가 알려 준 이유는 실패 문구 뒤에 붙습니다.
- 관절값은 100 Hz 로 나가지만 에뮬레이터의 값은 약 0.1초마다 바뀝니다. MuJoCo 의 관절 제어 값은 이 주기에 맞춘 것입니다.
- MuJoCo 팔은 관절마다 초당 약 15도까지만 낼 수 있어 에뮬레이터보다 늦게 옵니다. 그래서 이동마다 MuJoCo 의 관절이 다 올 때까지 기다립니다. 1초 동안 가까워지지 않고 1도 넘게 남아 있으면 막힌 것으로 보고 실패로 끝냅니다.
- 그리퍼를 움직이기 전 0.5초, 움직인 뒤 4초를 기다립니다. 손끝 → 플랜지 변환도 실행기가 합니다. 그리퍼가 아래를 향한 자세에서만 맞습니다.
- 이동 제한(범위, 높이, 속도, 가속도)은 `config/runner.yaml` 의 `limits` 이고 시뮬레이션용 값입니다. 벗어나면 움직이지 않고 실패로 끝납니다. `movej` 는 홈 자세로만, `movel` 은 그리퍼가 아래를 향한 자세(회전각 -90~90, 180, 0)로만 갈 수 있습니다.
- 홈이나 관찰 자세로 가기 전에 손끝이 `travel_z` 보다 낮으면 먼저 곧게 올립니다. 그리퍼는 그대로 둡니다.
- 그리퍼가 물체를 실제로 잡았는지는 확인하지 않습니다. 놓쳐도 `done` 이 됩니다.
- `motion_runner` 자체가 강제 종료되면 로봇은 바로 멈추고 컨트롤러의 서보가 꺼집니다. 다시 띄우면 실행기가 서보를 켜고 제어권을 얻습니다. 조그 중이었어도 같습니다.
- 다른 프로그램이 같은 컨트롤러의 제어권을 가져가면 실행기는 움직이는 명령을 보내지 않습니다.
- 큐브 장면에서 홀에 든 큐브는 `/motion/scene` 의 `objects` 에 남고, x, y 가 홀과 같아지며(잰 차이 2 mm 이내) z 가 62 에서 72 로 바뀝니다. 같은 홀에 큐브를 하나 더 넣으면 위 큐브만 보이고(z 112) 아래 큐브는 목록에서 빠집니다. `done` 을 보낸 뒤에 `/motion/scene` 을 내므로, 결과를 볼 때는 `done` 뒤에 새로 온 값을 씁니다.
- 에뮬레이터가 어긋난 상태로 남는 일이 있습니다(2026-12-21 에 한 번). 그때는 `movel` 이 모두 목표에서 수평으로 약 3 mm 떨어진 곳에 멈춰 "목표에 도착하지 못함" 으로 실패하고, `movej`, `ikin`, `fkin` 은 정상입니다. 시뮬레이션(launch), 인식 Node, 실행기를 다시 띄우면 돌아옵니다. `moveb`(2점)와 `ikin` 세 번 + `movesj` 를 쓴 so 를 돌린 뒤에 생겼는데 어느 것이 원인인지는 가리지 못했습니다.
- 같은 네트워크의 ROS2 Node 는 누구나 `/motion/request` 로 so 를 보낼 수 있고, so 는 내용을 검사할 수 없습니다. 그래서 so 를 돌리는 자식은 so 를 읽기 전에 파일(`/usr` 과 so 읽기만 가능), 네트워크, 새 프로세스를 쓰지 못하게 막고, 실행기가 열어 둔 소켓도 닫습니다. 로봇을 움직이는 것 자체는 막지 못합니다.

## 폴더

| 경로 | 내용 |
|---|---|
| [../../motion/](../../motion/) | 공용 헤더와 예제. 생성 코드가 쓰는 `motion.h` 와 so 의 약속 `motion_abi.h` |
| `src/` | 실행기와 자식 프로세스. `backend_doosan.cpp` 가 DRFL 연결(기본값), `backend_fake.cpp` 가 호출만 찍는 가짜(`--robot fake`), `pass_doosan.cpp` 가 DRFL 코드의 호출을 규칙과 대조해 넘기는 부분 |
| [../../robots/doosan_m1013/runner/](../../robots/doosan_m1013/runner/) | 두산 묶음의 실행기 쪽: `backend_doosan.cpp`(DRFL 연결), `pass_doosan.cpp`(DRFL 코드의 호출을 규칙과 대조해 넘김), `child_doosan.inc`(자식 쪽 전달 함수), `gen_doosan.py`(두산 헤더에서 전달 코드를 만든다. 빌드할 때 돈다) |
| [../../robots/fairino_fr3/runner/](../../robots/fairino_fr3/runner/) | FAIRINO 묶음의 실행기 쪽: `backend_fairino.cpp`, `pass_fairino.cpp`, `child_fairino.inc`, `gen_fairino.py`, `set_tool_fairino.cpp`(공구 좌표를 맞추는 준비 프로그램). `-DFAIRINO_SDK=` 를 줬을 때만 빌드에 들어간다 |
| `config/runner.yaml` | 이동 제한, 관찰 자세, 카메라 위치. 고정 좌표는 `linux/config/objects.yaml` 을 씀 |
| `tests/` | `run_fake.py`, `run_ros_fake.py`, `run_ros_frames.py`(로봇 없이), `frames_test.py`(틀 장면 리셋과 옮기기, 시뮬레이션 필요), `kill_while_moving.py`(이동 중 중단, 시뮬레이션 필요), `robot_topics.py`(조그·관절 이동·정지·로봇 상태. `running` 을 주면 떠 있는 실행기로), `send_motion.py`(so 보내기. `.cpp` 를 주면 이 PC 에서 빌드해 보냄), `reset_test.py`(리셋 반복, 시뮬레이션 필요), `layout_test.cpp`(리셋 자리 정하기), `place_objects.py`(큐브와 홀 옮기기), `set_observe.py`(관찰 자세 바꾸기), `scene_accuracy.py`(인식 좌표 오차), `fixed_camera_accuracy.py`(큐브 장면에서 고정 카메라로 잰 위치를 실제 값, 손목 카메라 값과 비교), `cube_pos.py`(전경 카메라로 빨간 큐브 위치 재기) |
