# Linux: ROS2와 로봇 구동

이 폴더는 Linux 세션이 관리합니다. Ubuntu 24.04, ROS 2 Jazzy, `doosan-robot2`(jazzy 브랜치), 두산 에뮬레이터(`doosanrobot/dsr_emulator:3.0.1`), MuJoCo 를 씁니다.

아래 명령은 모두 이 `linux/` 폴더에서 실행합니다. 구성과 검증 결과는 [docs/02_환경구성.md](docs/02_환경구성.md)에 있습니다.

## 상태 (2026-12-18)
| 항목 | 상태 |
|---|---|
| ROS 2 Jazzy 설치, `doosan-robot2` 빌드 | 완료 |
| 에뮬레이터 + MuJoCo 런치, D435 카메라 토픽 | 완료 |
| 수동 집기-놓기 (`examples/pick_place_manual.py`) | 완료 |
| 모델PC 가 빌드한 동작 so 를 ROS2 로 받아 실행 ([motion_runner/](motion_runner/)) | 시뮬레이션에서 완료 |
| 손목 카메라로 물체·홀 위치 인식 ([perception/](perception/)) | 시뮬레이션에서 완료 |
| 틀 장면(기본 예제): 마커가 붙은 틀 3개, 원기둥, 고정 카메라 ([계획](../docs/01_틀_옮기기_계획.md)) | 시뮬레이션에서 완료. LLM 이 만든 코드로 여섯 방향 6/6, 무작위 배치 10/10 |
| 큐브 장면(부가 예제): 큐브와 홀을 무작위 자리로 옮기는 리셋 | 시뮬레이션에서 완료 |
| 모델 비교 | 공용 `eval/` 로 옮김 (과제 69개). 기본 모델은 `qwen4:35b-a3b` 로 확정 |
| 예전 방식: 스킬 프로그램 생성 → 검사 → 실행, 수행 불가 지시 거부(`cannot_do`) | 완료. 지금은 모델 비교에만 씀 ([eval/README.md](../eval/README.md)) |
| 실행기가 DRFL 로 에뮬레이터에 직접 연결 ([계획](../docs/03_DRFL_전환_계획.md)). 두산 ROS2 제어기 없이 이동·조그·정지·관절값 | 시뮬레이션에서 완료 |
| 실기 M1013 연결 | 보류 (사용자가 정할 때 시작) |

## 설치
```bash
bash scripts/install_system.sh   # sudo 필요: ROS 2 Jazzy, 두산 의존성, MuJoCo ros2_control, Ollama
# doosan-robot2 (jazzy 브랜치)를 ~/ros2_ws/src 에 받은 뒤
bash scripts/build_ws.sh
```

## 실행
터미널을 나눠 차례로 띄웁니다. 터미널마다 `source` 두 줄을 먼저 실행합니다.
```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
cmake -S motion_runner -B motion_runner/build && cmake --build motion_runner/build   # 처음 한 번, 코드가 바뀌었을 때

ros2 launch sim/launch/m1013_drfl.launch.py      # 터미널 1: 시뮬레이션 (에뮬레이터 자동 시작/종료)
python3 perception/perception_node.py            # 터미널 2: 물체 인식
motion_runner/build/motion_runner                # 터미널 3: 실행기. 띄우면 로봇이 바로 관찰 자세로 움직인다
```
실행기가 DRFL 로 에뮬레이터에 직접 연결해 로봇을 움직이고 관절값을 냅니다. 실행기를 띄우기 전에는 MuJoCo 의 팔이 움직이지 않고, GUI 에도 관절값이 나오지 않습니다.

### 장면 고르기
고르지 않으면 틀 장면입니다(틀 A·B·C 사이로 원기둥 옮기기). 틀과 원기둥의 치수, 마커 번호, 처음 배치는 [config/frames.yaml](config/frames.yaml) 한 곳에 있습니다. 바꾸면 세 프로그램을 다시 띄웁니다.

큐브 장면(큐브 3개를 홀 2개에 넣기)은 부가 예제입니다. 세 프로그램에 모두 같은 이름을 줍니다.
```bash
ros2 launch sim/launch/m1013_drfl.launch.py scene:=cubes
python3 perception/perception_node.py --scene cubes
motion_runner/build/motion_runner --scene cubes
```

지시문은 모델PC 의 GUI 나 LLM Node 에서 넣습니다([../windows/README.md](../windows/README.md)). 토픽과 제한은 [motion_runner/README.md](motion_runner/README.md)에 있습니다.

### 예전 방식 (스킬 프로그램)
LLM 이 스킬 호출만 나열한 Python 프로그램을 만드는 방식입니다. 지금은 로봇을 움직이는 데 쓰지 않고, 생성과 검사 부분을 모델 비교에 씁니다. 돌려 볼 때는 두산 ROS2 제어기가 들어 있는 예전 launch(`ros2 launch sim/launch/m1013_mujoco.launch.py`, 기본값이 큐브 장면)만 띄우고 실행기는 끕니다. 고정 좌표를 쓰므로 물체를 옮긴 뒤(리셋 포함)에는 맞지 않습니다.
```bash
OLLAMA_URL=http://<WINDOWS_IP>:11434 python3 llm/generate.py "빨간 큐브를 파란 홀에 넣어줘"
python3 robot/run_program.py generated/<생성된 파일>.py
```
`OLLAMA_URL` 을 주지 않으면 이 PC의 Ollama(`http://localhost:11434`)를 씁니다.

## 모델 비교
과제, 채점 스크립트, 결과는 저장소 최상위의 공용 폴더 [eval/](../eval/)에 있습니다.

## 예전 방식의 프롬프트와 검사
모델 비교(`eval/`)가 그대로 불러 씁니다. C++ 코드를 만드는 프롬프트와 검사는 [../windows/llm_node/](../windows/llm_node/)에 있습니다.
- 프롬프트: `llm/generate.py` 의 `PROMPT`. 허용 동작, 물체/위치 목록, 예시 2개(정상, 거부).
- 출력 형식 검사: `robot/program_check.py`. 스킬 호출만 허용, 이름과 pick/place 순서 확인, `cannot_do("이유")` 는 한 줄만.
- 물체/위치 이름: `config/objects.yaml`.
