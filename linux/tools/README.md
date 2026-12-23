# 세 PC 시험과 녹화에 쓴 도구

2026-12-23 에 모델PC, 제어PC, 심PC 로 나눈 구성을 시험하고 시나리오 영상을 녹화할 때 제어PC 와 심PC 에서 쓴 스크립트입니다. 두 PC 에서 쓴 것을 모아 그 PC 의 경로와 장치 이름만 인자와 환경 변수로 바꿨습니다. 바꾼 판은 같은 날 두 PC 에서 다시 돌려 확인했습니다: 심PC 에서 `measure.sh` 와 `rec.sh`, 제어PC 에서 `show_log.sh`, `rec.sh`, `case.sh`. 그때 영상을 무선으로 받는 PC 가 없어, `measure.sh` 의 무선 전송량이 0 이 아닌 값으로 맞게 나오는지는 보지 못했습니다.

ROS 2 를 쓰는 도구는 [linux/README.md](../README.md) 의 유선 설정을 준 셸에서 띄웁니다.

```bash
source /opt/ros/jazzy/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/ros2_ws/fastdds_wired.xml
```

## three_pc: 측정

| 파일 | 쓴 PC | 하는 일 |
|---|---|---|
| `measure.sh` | 심PC | 유선·무선 송수신량, MuJoCo 실시간 비율, MuJoCo·인식 Node 의 CPU, load average |
| `rates.py` | 심PC | 카메라 토픽 5개와 관절 상태 토픽을 받는 속도 |
| `rates3.py` | 제어PC | 인식 결과와 관절 상태 토픽의 주기, 카메라별 새 영상 수 |
| `case.sh` | 제어PC | 구성 하나의 측정을 한 번에: 주기, 원기둥 놓기, A→B 옮기기, 주기, 리셋 |
| `ab2.cpp` | 제어PC | `case.sh` 가 쓰는 시험용 동작 코드 (A 의 두 칸을 B 의 같은 쪽 칸으로) |

### measure.sh
```bash
bash measure.sh 20        # 20초 동안 잰다 (기본 20)
```
- 영상은 구독하지 않고 `/clock` 만 받으므로, 재는 일이 값을 바꾸지 않습니다.
- 망 장치 이름은 `IF_WIRED`, `IF_WIRELESS` 로 바꿉니다. 기본값은 심PC 의 `enp86s0`, `wlo1` 입니다.
- CPU 는 `mujoco_ros2_control` 의 `ros2_control_node` 와 `perception_node.py` 를 프로세스 이름으로 찾습니다.

### rates.py
```bash
python3 rates.py 10       # 10초 동안 잰다 (기본 10). 앞의 2초는 버린다
```
영상을 직접 구독하므로 재는 동안 발행 속도가 떨어질 수 있습니다.

### rates3.py
```bash
python3 rates3.py 10      # 10초 동안 재서 한 줄. 두 번째 인자는 반복 횟수
```
`/perception/frames` 의 카메라별로 서로 다른 stamp 수를 세어, 인식 Node 가 실제로 새 영상을 받는지 봅니다. 띄울 때마다 새 참가자가 되므로 새로 띄운 프로세스가 다른 PC 의 Node 를 찾는지 확인하는 데도 썼습니다.

### case.sh
```bash
# 먼저 ab2.cpp 를 같은 폴더의 ab2.so 로 빌드한다
g++ -std=c++17 -O1 -Wall -Wno-deprecated-declarations -shared -fPIC \
    -I../../../motion/include -I../../../robots/doosan_m1013/include -isystem ~/ros2_ws/install/dsr_common2/include ab2.cpp -o ab2.so

RUNS=1 bash case.sh <실행기 기록 파일>      # RUNS 를 주지 않으면 3번
```
- 차례: 토픽 주기(15초) → [`set_slots.py` 로 원기둥을 A 의 두 칸에 놓기 → `ab2.so` 로 A→B 옮기기] × RUNS → 토픽 주기 → 리셋 1번. 옮기기 한 번에 약 79초 걸립니다.
- 칸의 상태는 실행기 기록의 마지막 `SCENE` 줄에서 읽습니다.
- 틀 장면으로 에뮬레이터, MuJoCo, 인식 Node, 실행기가 떠 있어야 합니다. `linux/motion_runner/tests/` 의 `set_slots.py`, `send_motion.py`, `frames_test.py` 와 `bc` 를 씁니다.

## record: 화면 녹화

합친 영상과 합치는 스크립트는 [docs/시나리오_영상](../../docs/시나리오_영상) 에 있습니다. 각 PC 에서 시계를 겹쳐 녹화하고, 모델PC 에서 그 시계로 맞춰 한 화면으로 합칩니다.

| 파일 | 하는 일 |
|---|---|
| `rec.sh` | 화면의 한 영역을 30 fps 로 녹화하고 왼쪽 위에 그 PC 의 시계를 겹침 |
| `serve.py` | 녹화 파일과 그 PC 의 시각을 HTTP 로 내어 줌 (ssh 가 안 될 때) |
| `show_log.sh` | 실행기 기록에서 새로 나오는 줄만 보여 줌 (녹화할 터미널 창에 띄움) |

### rec.sh
```bash
./rec.sh 0 695 2546 480 ~/rec_scenario/take1.mkv      # X Y W H OUT.mkv, W 와 H 는 짝수
```
- 시작 시각(epoch 초)을 `take1.start` 에 남깁니다. 멈출 때는 `gst-launch-1.0` 에 SIGINT 를 보냅니다.
- 영역은 `xwininfo -id <창>` 으로 잽니다. 화면에 보이는 대로 잡으므로 창이 가려지면 그대로 찍힙니다.
- 시계의 글꼴과 자리는 `CLOCK_FONT`, `CLOCK_XPAD`, `CLOCK_YPAD`, `CLOCK_AUTO_RESIZE` 로, X 화면은 `REC_DISPLAY` 로 바꿉니다. 기본값은 제어PC 에서 쓴 값이고, 심PC 에서는 `CLOCK_FONT="Monospace Bold 8" CLOCK_XPAD=8 CLOCK_YPAD=4 CLOCK_AUTO_RESIZE=true` 로 썼습니다. 시계 자리를 바꾸면 `compose.py` 의 `SPEC` 에 적힌 시계 자리도 맞춰 고칩니다.
- X11 세션과 GStreamer 의 `ximagesrc`, `clockoverlay`, `x264enc`, `matroskamux` 가 필요합니다. Ubuntu 24.04 데스크톱에는 이미 있었습니다.

### serve.py
```bash
python3 serve.py <이 PC 의 유선 주소> ~/rec_scenario      # 포트 8765
```
폴더의 파일을 내어 주고 `/time` 은 그 PC 의 현재 시각을 돌려줍니다. 인증이 없으므로 유선 주소에만 묶고, 폴더에는 넘길 파일만 두고, 받은 뒤에는 끕니다.

### show_log.sh
```bash
gnome-terminal --title="motion_runner" --zoom=1.23 --geometry=211x16+0+900 -- ./show_log.sh <실행기 기록 파일>
```
`SCENE` 줄은 빼고 보여 줍니다.
