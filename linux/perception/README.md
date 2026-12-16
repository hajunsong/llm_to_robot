# perception: 물체 인식 Node

손목 카메라의 색상·뎁스 영상에서 색 큐브와 홀을 찾아 카메라 기준 좌표를 계속 냅니다. 로봇이나 실행기와는 토픽으로만 연결되고 파일을 공유하지 않으므로, 카메라 토픽이 보이는 다른 PC 에서도 띄울 수 있습니다.

```bash
source /opt/ros/jazzy/setup.bash
python3 perception_node.py            # --rate 5: 초당 인식 횟수
```

필요한 것: ROS 2 Jazzy(`rclpy`, `sensor_msgs`, `std_msgs`), `numpy`, `opencv-python`.

## 토픽

| 토픽 | 방향 | 내용 |
|---|---|---|
| `/camera/camera/color/image_raw`, `/camera/camera/aligned_depth_to_color/image_raw`, `/camera/camera/color/camera_info` | 받음 | 같은 시각의 색상과 뎁스만 씀 |
| `/perception/objects` | 보냄 | `std_msgs/String`, JSON: `{"stamp": 영상 시각[s], "frame", "objects": {"red_cube": [x, y, z]}, "places": {"blue_hole": [x, y, z]}}` |

좌표는 윗면 중심이고 카메라 광학 좌표계(x 오른쪽, y 아래, z 앞), 단위 mm 입니다. 지금 온전히 보이는 것만 넣습니다.

## 방법

뎁스에서 테이블 평면을 찾고, 색별로 위를 향한 면을 골라 크기·높이·채워진 정도로 큐브(40mm), 홀(120mm, 가운데가 빔), 판(120mm, 높이 10mm)을 가릅니다(`detect.py`). 색과 크기는 파일 위쪽의 표에 있습니다.

- 가려지거나 화면에서 잘린 것은 크기가 맞지 않아 빠집니다.
- 같은 이름이 둘 이상 보이면 어느 것인지 알 수 없어 빠집니다.
- 물체의 회전각은 내지 않습니다.
- 시뮬레이션 영상으로만 확인했습니다. 실제 카메라에서는 색 범위와 뎁스 잡음 허용값을 다시 맞춰야 합니다.

시뮬레이션에서 테이블 전체를 보는 자세(거리 0.96~1.31 m, 22도 기울임)에서 큐브를 무작위로 옮긴 30개 배치의 큐브 90개를 모두 찾았고, 오차는 x 3.0mm, y 1.2mm, z 0.6mm 이하였습니다(`../motion_runner/tests/scene_accuracy.py`).
