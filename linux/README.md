# Linux: ROS2와 로봇 구동

이 폴더는 Linux 세션이 관리합니다. Ubuntu 24.04, ROS 2 Jazzy, `doosan-robot2`(jazzy 브랜치), 두산 에뮬레이터(`doosanrobot/dsr_emulator:3.0.1`), MuJoCo 를 씁니다.

아래 명령은 모두 이 `linux/` 폴더에서 실행합니다. 구성과 검증 결과는 [docs/02_환경구성.md](docs/02_환경구성.md)에 있습니다.

## 상태 (2026-12-18)
| 항목 | 상태 |
|---|---|
| ROS 2 Jazzy 설치, `doosan-robot2` 빌드 | 완료 |
| 에뮬레이터 + MuJoCo 런치, D435 카메라 토픽 | 완료 |
| 모델PC 가 빌드한 동작 so 를 ROS2 로 받아 실행 ([motion_runner/](motion_runner/)) | 시뮬레이션에서 완료 |
| 손목 카메라로 물체·홀 위치 인식 ([perception/](perception/)) | 시뮬레이션에서 완료 |
| 틀 장면(기본 예제): 마커가 붙은 틀 3개, 원기둥, 고정 카메라 ([계획](../docs/01_틀_옮기기_계획.md)) | 시뮬레이션에서 완료. LLM 이 만든 코드로 여섯 방향 6/6, 무작위 배치 10/10 |
| 큐브 장면(부가 예제): 큐브와 홀을 무작위 자리로 옮기는 리셋 | 시뮬레이션에서 완료 |
| 모델 비교 | 공용 `eval/` 로 옮김 (과제 69개). 기본 모델은 `qwen4:35b-a3b` 로 확정 |
| 실행기가 DRFL 로 에뮬레이터에 직접 연결 ([계획](../docs/03_DRFL_전환_계획.md)). 두산 ROS2 제어기 없이 이동·조그·정지·관절값 | 시뮬레이션에서 완료 |
| LLM 이 두산 DRFL 함수를 그대로 쓴 코드 실행: 규칙 파일과 대조한 뒤 컨트롤러에 전달 ([motion_runner/README.md](motion_runner/README.md)) | 시뮬레이션에서 완료. 손으로 쓴 코드로 확인 |
| 실기 M1013 연결 | 보류 (사용자가 정할 때 시작) |

## PC 두 대 (2026-12-22 부터)

Linux PC 는 두 대이고 같은 저장소를 받아 씁니다. 모델PC 까지 세 대가 유선 랜 하나에 묶여 있습니다([전체 구성](../README.md#구성)).

| PC | 띄우는 것 | 필요한 것 |
|---|---|---|
| 심PC (Intel NUC, 내장 그래픽) | 두산 에뮬레이터, MuJoCo, 인식 Node | ROS 2 Jazzy, `doosan-robot2`, Docker, 인식용 Python 패키지 |
| 제어PC (RTX 4080 Laptop) | 실행기 | ROS 2 Jazzy, `doosan-robot2` (DRFL 헤더와 라이브러리) |

- 2026-12-22 이전에는 한 PC 가 모두 돌렸습니다. 그때의 문서에 나오는 "심PC" 는 지금의 제어PC 입니다.
- 인식 Node 는 심PC 에 둡니다(2026-12-23 결정). ROS2 토픽만 주고받아 제어PC 나 다른 PC 에서도 돕니다. 제어PC 에 두고 시험했을 때도 옮기기 시간은 같았습니다.
- 아래의 `<SIM_PC_IP>` 는 심PC 의 유선 주소입니다.

## 설치

### 제어PC
```bash
bash scripts/install_system.sh   # sudo 필요: ROS 2 Jazzy, 두산 의존성, MuJoCo ros2_control, Ollama
# doosan-robot2 (jazzy 브랜치)를 ~/ros2_ws/src 에 받은 뒤
bash scripts/build_ws.sh
```
한 PC 에서 모두 돌리던 때의 설치 그대로입니다. 실행기만 돌리는 데에는 ROS 2 Jazzy 와 `~/ros2_ws` 의 두산 패키지 빌드(`dsr_common2` 의 DRFL 헤더·라이브러리)가 필요합니다.

### 심PC
2026-12-22 에 Ubuntu 24.04.5, Intel NUC 에 설치한 순서입니다. sudo 가 비밀번호를 묻습니다.

```bash
# 1. Docker 와 에뮬레이터 이미지
sudo apt install -y docker.io docker-compose-v2 netcat-openbsd libpoco-dev
sudo systemctl enable --now docker
sudo usermod -aG docker $USER          # 다시 로그인해야 반영된다. 그 전에는 sg docker -c '...'
docker pull doosanrobot/dsr_emulator:3.0.1

# 2. 저장소와 doosan-robot2
git clone https://github.com/hajunsong/llm_to_robot.git ~/llm_to_robot
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone -b jazzy https://github.com/DoosanRobotics/doosan-robot2.git

# 3. ROS 2 Jazzy 와 의존성: scripts/install_system.sh 에서 Ollama 와 pupil-apriltags 설치를 뺀 것과 같다
sudo apt-get update && sudo apt-get install -y software-properties-common curl && sudo add-apt-repository -y universe
V=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F tag_name | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb && sudo apt-get update
sudo apt-get install -y ros-jazzy-desktop ros-dev-tools python3-colcon-common-extensions
sudo apt-get install -y libpoco-dev libyaml-cpp-dev wget ros-jazzy-control-msgs ros-jazzy-realtime-tools ros-jazzy-xacro \
  ros-jazzy-joint-state-publisher-gui ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gazebo-msgs \
  ros-jazzy-moveit-msgs dbus-x11 ros-jazzy-moveit-configs-utils ros-jazzy-moveit-ros-move-group ros-jazzy-example-interfaces
sudo apt-get install -y ros-jazzy-mujoco-ros2-control ros-jazzy-mujoco-ros2-control-plugins \
  ros-jazzy-realsense2-description ros-jazzy-cv-bridge ros-jazzy-image-transport
sudo rosdep init; rosdep update        # rosdep init 은 처음 한 번만
source /opt/ros/jazzy/setup.bash
rosdep install -r --from-paths ~/ros2_ws/src --ignore-src --rosdistro jazzy -y

# 4. 빌드
cd ~/llm_to_robot/linux && bash scripts/build_ws.sh

# 5. 인식 Node 용 Python 환경 (시스템 Python 에 넣지 않으려고 따로 만든다. rclpy, cv_bridge 는 ROS 것을 쓴다)
python3 -m venv --system-site-packages ~/ros2_ws/perception_venv
~/ros2_ws/perception_venv/bin/pip install pupil-apriltags
```

- MuJoCo 는 따로 설치하지 않습니다. `ros-jazzy-mujoco-ros2-control` 이 가져오는 것을 씁니다.
- 심PC 에는 Ollama 와 실행기 빌드가 필요 없습니다.
- 1번의 이미지 받기, 2번의 `doosan-robot2` 받기, 4번의 빌드는 친 명령의 기록이 없어, 설치된 결과(에뮬레이터 이미지, `~/ros2_ws/src/doosan-robot2` 의 jazzy 브랜치, `~/ros2_ws` 의 `build/`·`install/`)를 보고 적었습니다. 이 순서대로 새 PC 에 다시 설치해 보지는 않았습니다.
- 화면은 Intel 내장 그래픽(아무 설정 없는 기본 구성)으로 그립니다.

### 유선 설정 (두 PC 모두)
[fastdds_wired.example.xml](fastdds_wired.example.xml) 을 저장소 밖에 복사해 주소를 채우고, ROS2 프로그램을 띄우는 셸마다 그 경로를 줍니다. 까닭과 잰 값은 [../README.md](../README.md#유선-설정-세-pc-모두) 에 있습니다.
```bash
cp fastdds_wired.example.xml ~/ros2_ws/fastdds_wired.xml    # THIS_PC_IP, OTHER_PC_IP_1, OTHER_PC_IP_2 를 고친다
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/ros2_ws/fastdds_wired.xml
ss -ulnp | grep ':74'      # 프로그램을 띄운 뒤: 유선 주소, 127.0.0.1, 239.255.0.1 만 나오면 묶인 것. 0.0.0.0 이면 안 묶인 것
```
- 변수 이름은 `FASTRTPS_` 로 시작해야 합니다. `FASTDDS_DEFAULT_PROFILES_FILE` 은 오류 없이 무시됩니다.
- 시험 스크립트와 `ros2` 명령도 같은 변수를 준 셸에서 띄웁니다. `ros2 node list`, `ros2 topic list` 처럼 `--no-daemon` 을 받는 명령은 그 옵션으로 씁니다(데몬은 처음 뜬 셸의 설정으로 남습니다). `ros2 topic hz` 는 그 옵션을 받지 않습니다.
- 묶지 않은 Node 가 하나라도 영상을 구독하면 심PC 가 무선으로도 같은 양을 보내, 인식 결과가 0~1.7 Hz 로 떨어졌습니다.

## 실행
터미널을 나눠 차례로 띄웁니다. 터미널마다 아래 세 줄을 먼저 실행합니다. 순서는 심PC 의 에뮬레이터 → MuJoCo → 인식 Node, 그다음 제어PC 의 실행기입니다.
```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/ros2_ws/fastdds_wired.xml
```

### 심PC
```bash
# 터미널 1: 에뮬레이터. 떠 있으면 건너뛴다
docker run -dit --rm --name dsr01_emulator --env ROBOT_MODEL=M1013 -p 12345:12345 doosanrobot/dsr_emulator:3.0.1

# 터미널 1: 시뮬레이션. emulator:=false 를 빼면 launch 가 에뮬레이터를 지우고 다시 띄운다
ros2 launch ../robots/doosan_m1013/sim/sim_doosan.launch.py emulator:=false

# 터미널 2: 물체 인식
~/ros2_ws/perception_venv/bin/python perception/perception_node.py
```
- 에뮬레이터를 `--rm` 으로 띄우므로 재부팅하면 컨테이너가 남지 않습니다. 재부팅 뒤에는 세 가지를 모두 다시 띄웁니다.
- 에뮬레이터가 CPU 를 4 코어쯤 계속 씁니다(load average 15~17). 그 상태에서 MuJoCo 의 실시간 비율은 1.000 이었습니다.

### 제어PC
```bash
cmake -S motion_runner -B motion_runner/build && cmake --build motion_runner/build   # 처음 한 번, 코드가 바뀌었을 때

# 실행기. 띄우면 로봇이 바로 관찰 자세로 움직인다
motion_runner/build/motion_runner --robot drfl --drfl-host <SIM_PC_IP> --drfl-port 12345
```
- 심PC 의 에뮬레이터와 MuJoCo 가 먼저 떠 있어야 합니다. 기록에 "DRFL … 연결" 뒤 READY 가 나오면 준비된 것입니다.
- 실행기가 DRFL 로 에뮬레이터에 직접 연결해 로봇을 움직이고 관절값을 냅니다. 실행기를 띄우기 전에는 MuJoCo 의 팔이 움직이지 않고, GUI 에도 관절값이 나오지 않습니다.
- 심PC 의 MuJoCo 를 다시 띄운 뒤에는 실행기도 다시 띄웠습니다(다시 띄우지 않아도 되는지는 시험하지 않았습니다).

확인할 때 쓰는 명령입니다(제어PC, `motion_runner` 폴더, 같은 환경 변수를 준 셸).
```bash
python3 tests/frames_test.py 1 0                      # 리셋 1번. "PASS 리셋 1: done" 이면 통과
ros2 topic hz /dsr01/mj/joint_states                 # 약 98 Hz
ros2 topic hz /perception/frames                     # 약 10 Hz
```

### 한 PC 에서 모두 띄울 때
2026-12-22 이전의 방식입니다. PC 를 나눈 뒤로는 다시 해 보지 않았습니다.
```bash
ros2 launch ../robots/doosan_m1013/sim/sim_doosan.launch.py      # 터미널 1: 시뮬레이션 (에뮬레이터 자동 시작/종료)
python3 perception/perception_node.py            # 터미널 2: 물체 인식
motion_runner/build/motion_runner                # 터미널 3: 실행기
```

### 장면 고르기
고르지 않으면 틀 장면입니다(틀 A·B·C 사이로 원기둥 옮기기). 틀과 원기둥의 치수, 마커 번호, 처음 배치는 [config/frames.yaml](config/frames.yaml) 한 곳에 있습니다. 바꾸면 세 프로그램을 다시 띄웁니다.

큐브 장면(큐브 3개를 홀 2개에 넣기)은 부가 예제입니다. 세 프로그램에 모두 같은 이름을 줍니다.
```bash
ros2 launch ../robots/doosan_m1013/sim/sim_doosan.launch.py emulator:=false scene:=cubes                         # 심PC
~/ros2_ws/perception_venv/bin/python perception/perception_node.py --scene cubes                # 심PC
motion_runner/build/motion_runner --robot drfl --drfl-host <SIM_PC_IP> --drfl-port 12345 --scene cubes   # 제어PC
```

지시문은 모델PC 의 GUI 나 LLM Node 에서 넣습니다([../windows/README.md](../windows/README.md)). 토픽과 제한은 [motion_runner/README.md](motion_runner/README.md)에 있습니다.

## 측정과 녹화 도구
세 PC 구성의 전송량·토픽 주기를 재는 스크립트와 화면을 녹화하는 스크립트는 [tools/](tools/README.md)에 있습니다.

## 모델 비교
과제, 채점 스크립트, 결과는 저장소 최상위의 공용 폴더 [eval/](../eval/)에 있습니다.

모델 비교는 스킬 호출만 나열한 Python 프로그램을 만드는 프롬프트와 그 검사를 이 폴더에서 불러 씁니다. 이 프로그램으로 로봇을 움직이지는 않습니다. C++ 동작 코드를 만드는 프롬프트와 검사는 [../windows/llm_node/](../windows/llm_node/)에 있습니다.
- 프롬프트: `llm/generate.py` 의 `PROMPT`. 허용 동작, 물체/위치 목록, 예시 2개(정상, 거부).
- 출력 형식 검사: `robot/program_check.py`. 스킬 호출만 허용, 이름과 pick/place 순서 확인, `cannot_do("이유")` 는 한 줄만.
- 물체/위치 이름: `config/objects.yaml`.
