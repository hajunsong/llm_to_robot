# FAIRINO FR3 시뮬레이션 (2단계)

MuJoCo 에 FR3 V6 + 2F-85 + 손목 카메라를 띄우고, 가상 제어기(SimMachine)의 관절값을 따라가게 한다.
모델 파일은 이 폴더에 없다. 값만 있고, 띄울 때 `linux/sim/robot_model.py` 가 제조사 URDF 에서 만들어 낸다.

## 이 폴더의 파일

| 파일 | 내용 |
|---|---|
| `model.yaml` | 모델을 만드는 데만 쓰는 값: 관절의 감쇠·전기자, 색, 팔끼리의 충돌, 제어 주기 |
| `inertia.yaml` | URDF 의 무게중심 가운데 고쳐 쓰는 값 (세 링크) |
| `pids.yaml` | MuJoCo 관절의 위치 PID |
| `run_sim.sh` | 가상 제어기 컨테이너를 띄운다 (주소를 인자로 준다) |

그리퍼를 붙이는 자리, 손목 카메라의 자리, URDF 를 찾는 곳은 `../robot.yaml` 의 `sim` 에 있다 (실행기도 읽는 값이라서).

## 준비 (MuJoCo 를 띄우는 PC 에서 한 번)

제조사 모델은 라이선스가 없어 저장소에 올리지 않는다. 받아서 설명 패키지만 빌드한다.

```bash
cd ~/ros2_ws/src
git clone https://github.com/FAIR-INNOVATION/frcobot_ros2
git -C frcobot_ros2 checkout 37a337b2cec40256389a0c342b1a7727d2c7159f   # robot.yaml 의 sim.model_commit
touch frcobot_ros2/COLCON_IGNORE     # 이름이 겹치는 fairino_hardware 패키지들이 평소 빌드에 끼지 않게
cd ~/ros2_ws
colcon build --symlink-install --base-paths src/frcobot_ros2/fairino_description
```

`mujoco_ros2_control`, `mujoco_vendor`, `dsr_description2`(2F-85 의 MJCF 가 여기에 들어 있다)는 두산 쪽과 같은 것을 쓴다.

## 띄우기

```bash
source ~/ros2_ws/install/setup.bash
cd linux
ros2 launch sim/launch/robot_sim.launch.py robot:=fairino_fr3                 # 뷰어와 함께
ros2 launch sim/launch/robot_sim.launch.py robot:=fairino_fr3 headless:=true
```

- 받는 것: `/fr/joint_states` (rad, 이름 j1..j6) → 팔, `/fr/mj/left_knuckle_position_controller/commands` → 그리퍼
- 내는 것: `/fr/mj/joint_states`, `/camera/camera/...`, `/fixed_camera/...`, `/clock`
- 가상 제어기는 런치가 띄우지 않는다. `run_sim.sh <이 PC 의 주소>` 로 따로 띄운다.

ROS 없이 모델만 확인 (python 의 mujoco 가 필요하다. `linux/sim/requirements.txt`, 이 PC 에서는 `~/ros2_ws/sim_venv`):

```bash
MUJOCO_GL=egl ~/ros2_ws/sim_venv/bin/python sim/check_robot_model.py --robot fairino_fr3 \
    --expect-flange -520 -202 38 --out /tmp/fr3
```

## 가상 제어기

FAIRINO 가 공유 링크로 나눠 주는 `FAIRINO SimMachine Docker v4.0.2` 의 `FAIRINOSimMachine.tar` 를 `docker load` 한다
(이미지 이름 `fairino_simmachine:v4.0.2`). 이미지와 압축 파일은 저장소에 올리지 않는다.
컨테이너 안의 주소는 192.168.58.2 로 정해져 있고(`fairino-net`), 밖으로는 `run_sim.sh` 에 준 주소에만 포트를 연다
(TCP 80, 8080, 20003, 20005, UDP 20007). 20010, 20011 은 컨테이너 안에서 듣지 않아 열지 않는다.

## 확인한 것 (2026-12-23, 심PC)

- 영 자세의 플랜지 자리: 모델 [-520, -202, 38] mm, 제어기의 정기구학 값과 0.01 mm 차이.
- 자세 `0 -90 90 -90 -90 0`: 손이 아래를 본다 (플랜지 축 (0, 0, -1)), 파고든 접촉 없음.
- 손으로 낸 `/fr/joint_states` (100 Hz, 이름 순서를 뒤집고 다른 관절을 섞음, 4초에 걸쳐 최대 90도) 를 따라감:
  멈춘 뒤 오차 0.00 deg, 움직이는 동안 최대 1.1 ~ 1.4 deg (약 0.03 s 늦음), RTF 1.000,
  `/fr/mj/joint_states` 96 Hz, 손목·고정 카메라 영상 각 9.7 Hz.
- 그리퍼: 명령 0.8 에 0.786 까지 닫히는 데 약 7초, 여는 데 약 7초 (2F-85 의 MJCF 와 PID 는 두산 쪽과 같은 것).

아직 안 한 것: 가상 제어기의 관절값으로 따라가기 (실행기가 `/fr/joint_states` 를 내야 한다), 물체 집기,
`inertia.yaml` 의 근거 (URDF 의 무게중심이 메시 밖에 있어 부호를 바꾸거나 옮긴 값이다. 제조사 값으로 확인하지 못했다).
