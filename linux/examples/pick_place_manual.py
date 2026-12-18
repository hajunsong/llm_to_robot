"""수동 동작 확인: red_cube 를 집어 blue_hole 에 놓는다 (LLM 없이).

사용:
  (터미널 1) ros2 launch sim/launch/m1013_mujoco.launch.py   # 두산 ROS2 제어기가 필요하다 (m1013_drfl 이 아님)
  (터미널 2) source ~/ros2_ws/install/setup.bash && python3 examples/pick_place_manual.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot"))
import skills  # noqa: E402

skills.init()
skills.move_home()
skills.pick("red_cube")
skills.place("blue_hole")
skills.move_home()
print("완료")
