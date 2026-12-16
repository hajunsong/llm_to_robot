# Linux: ROS2와 로봇 구동

이 폴더는 Linux 세션이 관리합니다. Ubuntu 24.04, ROS 2 Jazzy, `doosan-robot2`(jazzy 브랜치), 두산 에뮬레이터(`doosanrobot/dsr_emulator:3.0.1`), MuJoCo 를 씁니다.

아래 명령은 모두 이 `linux/` 폴더에서 실행합니다. 구성과 검증 결과는 [docs/02_환경구성.md](docs/02_환경구성.md)에 있습니다.

## 상태 (2026-12-16)
| 항목 | 상태 |
|---|---|
| ROS 2 Jazzy 설치, `doosan-robot2` 빌드 | 완료 |
| 에뮬레이터 + MuJoCo 런치, D435 카메라 토픽 | 완료 |
| 수동 집기-놓기 (`examples/pick_place_manual.py`) | 완료 |
| LLM 생성 → 검사 → 시뮬레이터 실행 | 완료 |
| Windows LLM 서버 호출 (`OLLAMA_URL`) | 완료 |
| 수행 불가 지시 거부 (`cannot_do`) | 완료. 바꿔치기가 남는 모델이 있음 ([eval/README.md](../eval/README.md)) |
| 모델 비교 | 공용 `eval/` 로 옮김 (과제 69개). 기본 모델은 `qwen4:35b-a3b` 로 확정 |
| C++ 동작 코드를 ROS2 로 받아 so 로 빌드·실행 ([motion_runner/](motion_runner/)) | 시뮬레이션에서 완료 |
| 손목 카메라로 물체·홀 위치 인식 ([perception/](perception/)) | 시뮬레이션에서 완료 |
| 실기 M1013 연결 | 시작 전 (사용자 허용 전에는 하지 않음) |

## 설치
```bash
bash scripts/install_system.sh   # sudo 필요: ROS 2 Jazzy, 두산 의존성, MuJoCo ros2_control, Ollama
# doosan-robot2 (jazzy 브랜치)를 ~/ros2_ws/src 에 받은 뒤
bash scripts/build_ws.sh
```

## 실행
```bash
source ~/ros2_ws/install/setup.bash

# 터미널 1: 시뮬레이션 (에뮬레이터 자동 시작/종료)
ros2 launch sim/launch/m1013_mujoco.launch.py

# 터미널 2: Windows PC의 LLM 서버로 프로그램 생성 → 검사 → 실행
OLLAMA_URL=http://<WINDOWS_IP>:11434 python3 llm/generate.py "빨간 큐브를 파란 홀에 넣어줘"
python3 robot/run_program.py generated/<생성된 파일>.py
```

### C++ 동작 코드로 실행 (모델PC 의 LLM Node, GUI 와 연결)
```bash
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
cmake -S motion_runner -B motion_runner/build && cmake --build motion_runner/build   # 처음 한 번

# 터미널을 나눠 차례로
ros2 launch sim/launch/m1013_mujoco.launch.py
python3 perception/perception_node.py
motion_runner/build/motion_runner        # 띄우면 로봇이 바로 관찰 자세로 움직인다
```

지시문은 모델PC 에서 넣습니다([../windows/llm_node/](../windows/llm_node/)). 토픽과 제한은 [motion_runner/README.md](motion_runner/README.md)에 있습니다.

위쪽 "터미널 2" 의 Python 방식에서 `OLLAMA_URL` 을 주지 않으면 이 PC의 Ollama(`http://localhost:11434`)를 씁니다.

## 모델 비교
과제, 채점 스크립트, 결과는 저장소 최상위의 공용 폴더 [eval/](../eval/)에 있습니다.

## 넘기는 것 (Windows 세션용)
- 프롬프트: `llm/generate.py` 의 `PROMPT`. 허용 동작, 물체/위치 목록, 예시 2개(정상, 거부).
- 출력 형식 검사: `robot/program_check.py`. 스킬 호출만 허용, 이름과 pick/place 순서 확인, `cannot_do("이유")` 는 한 줄만.
- 물체/위치 이름: `config/objects.yaml`.
