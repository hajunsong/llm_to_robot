# perception: 물체 인식 Node

장면에 따라 마커가 붙은 틀(기본값) 또는 큐브와 홀을 찾습니다. 틀 장면은 아래 [틀 장면](#틀-장면)에 있고, 여기서부터는 큐브 장면의 설명입니다.

큐브 장면에서는 손목 카메라와 고정 카메라의 색상·뎁스 영상에서 각각 색 큐브와 홀을 찾아 카메라 기준 좌표를 계속 냅니다. 로봇이나 실행기와는 토픽으로만 연결되고 파일을 공유하지 않으므로, 카메라 토픽이 보이는 다른 PC 에서도 띄울 수 있습니다.

```bash
source /opt/ros/jazzy/setup.bash
python3 perception_node.py                  # 틀 장면. --rate 5: 초당 인식 횟수
python3 perception_node.py --scene cubes    # 큐브 장면
```

필요한 것: ROS 2 Jazzy(`rclpy`, `sensor_msgs`, `std_msgs`), `numpy`, `opencv-python`. 틀 장면은 `pupil-apriltags` 도 필요합니다(`python3 -m pip install --user --break-system-packages --no-deps pupil-apriltags`).

## 토픽

| 토픽 | 방향 | 내용 |
|---|---|---|
| `/camera/camera/color/image_raw`, `/camera/camera/aligned_depth_to_color/image_raw`, `/camera/camera/color/camera_info` | 받음 | 손목 카메라. 같은 시각의 색상과 뎁스만 씀 |
| `/fixed_camera/color/image_raw`, `/fixed_camera/aligned_depth_to_color/image_raw`, `/fixed_camera/color/camera_info` | 받음 | 고정 카메라 |
| `/perception/objects` | 보냄 | `std_msgs/String`, JSON: `{"stamp": 영상 시각[s], "camera": "wrist" 또는 "fixed", "frame", "objects": {"red_cube": [x, y, z]}, "places": {"blue_hole": [x, y, z]}}`. 카메라마다 따로 냄 |

좌표는 윗면 중심이고 그 카메라의 광학 좌표계(x 오른쪽, y 아래, z 앞), 단위 mm 입니다. 지금 온전히 보이는 것만 넣습니다.

실행기는 손목 카메라의 값으로 집을 좌표를 정하고, 고정 카메라의 값은 움직이기 직전에 손목 값과 비교하는 데만 씁니다. 리셋과 같은 범위의 무작위 배치 40개(큐브 120, 홀 80. `motion_runner/tests/fixed_camera_accuracy.py`, 2026-12-18)에서 고정 카메라는 모두를 봤고, 실제 위치와의 수평 거리는 최대 1.15 mm, 손목 카메라 값과는 최대 2.80 mm 였습니다. 처음 배치에서는 3.0 mm 인 것도 있었습니다. 차이의 대부분은 손목 카메라 쪽의 일정한 치우침(x +1.45, y +0.6 mm)입니다.

## 방법

뎁스에서 테이블 평면을 찾고, 색별로 위를 향한 면을 골라 크기·높이·채워진 정도로 큐브(40mm), 홀(120mm, 가운데가 빔), 판(120mm, 높이 10mm)을 가릅니다(`detect.py`). 색과 크기는 파일 위쪽의 표에 있습니다.

- 가려지거나 화면에서 잘린 것은 크기가 맞지 않아 빠집니다.
- 같은 이름이 둘 이상 보이면 어느 것인지 알 수 없어 빠집니다.
- 물체의 회전각은 내지 않습니다.
- 시뮬레이션 영상으로만 확인했습니다. 실제 카메라에서는 색 범위와 뎁스 잡음 허용값을 다시 맞춰야 합니다.

아래 값은 2026-12-17 에 손목 카메라를 반대편으로 옮기고 관찰 자세를 바꾸기 전에 잰 것입니다. 시뮬레이션에서 테이블 전체를 보는 자세(거리 0.96~1.31 m, 22도 기울임)에서 큐브를 무작위로 옮긴 30개 배치의 큐브 90개를 모두 찾았고, 오차는 x 3.0mm, y 1.2mm, z 0.6mm 이하였습니다(`../motion_runner/tests/scene_accuracy.py`).

## 틀 장면

손목 카메라와 고정 카메라(`/fixed_camera/color/image_raw` 등)의 영상을 각각 처리해 `/perception/frames` 로 냅니다(`detect_frames.py`).

```json
{"stamp": 12.3, "camera": "wrist",
 "frames": {"A": {"origin": [x, y, z], "x": [..], "y": [..], "slots": {"left": "blue", "right": null}, "centers": {"left": [-43.1, 31.6]}}},
 "missing": {"C": "마커 2개만 보임"}}
```

`origin`(틀 바닥면 중심, mm)과 축 `x`, `y` 는 그 카메라의 광학 좌표계이고, `centers` 는 틀 기준으로 잰 물체의 중심입니다.

1. 뎁스에서 테이블 평면을 찾습니다.
2. 틀마다 마커(AprilTag `tagStandard41h12`) 3개의 모서리 12점을 테이블과 나란한 마커 면 위의 점으로 바꾸고, 도면의 배치를 한꺼번에 맞춥니다. 3개가 모두 보이지 않거나 배치가 1.5 mm 넘게 어긋나면 `missing` 에 넣습니다.
3. 칸의 자리에서 높이를 봅니다. 물체 윗면의 높이(±4 mm)면 색(`blue`, `white`, `unknown`)을, 테이블 높이면 `null` 을 냅니다. 둘 다 아니면(가려짐, 칸에 덜 들어간 물체) 그 틀은 `missing` 입니다.

무작위 배치 60개(틀 180개)로 MuJoCo 영상에서 잰 오차입니다. 실제 카메라의 잡음과 왜곡은 들어 있지 않습니다.

| | 손목 카메라 | 고정 카메라 |
|---|---|---|
| 칸 중심, 평균 / 최대 | 0.07 / 0.37 mm | 0.15 / 0.36 mm |
| 물체 중심, 최대 | 1.8 mm | 1.8 mm |
| 칸의 상태 틀림 | 0 | 0 |
