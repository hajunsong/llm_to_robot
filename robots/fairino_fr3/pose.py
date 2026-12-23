"""FAIRINO 의 자세 표현(rx, ry, rz [deg], 고정축 XYZ)에서 손끝 축과 수직축 회전각을 구한다 (docs/05 의 4.2 의 3).

공통 코드(windows/llm_node/robot_dry_run.py)는 손끝 위치 x, y, z 와 여기서 구한 두 값만 쓴다.
rules.yaml 의 gripper_down 과 같은 계산이다: R = Rz(rz)·Ry(ry)·Rx(rx).
"""
import math

ANGLES = "rx, ry, rz"            # 오류 문구에 쓰는 자세 세 값의 이름
DOWN = "rx 180, ry 0"            # 아래를 보는 자세를 이 로봇의 값으로 (오류 문구)
YAW = "rz"                       # 수직축 회전에 해당하는 값의 이름 (오류 문구)


def axis_yaw(angles) -> tuple:
    """(손끝 축이 수직 아래에서 벗어난 각도, 수직축 둘레의 회전각) [deg]. angles 는 자세 6값의 뒤 셋.
    손끝 축은 R 의 셋째 열이고 (0, 0, -1) 과의 각도를 본다. 회전각은 R 의 첫째 열의 방향이다.
    rx 가 180 이든 -180 이든 같은 값이 나온다 (숫자가 아니라 방향으로 본다)."""
    rx, ry, rz = (math.radians(v) for v in angles)
    r22 = math.cos(ry) * math.cos(rx)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, -r22))))
    yaw = math.degrees(math.atan2(math.sin(rz) * math.cos(ry), math.cos(rz) * math.cos(ry)))
    return tilt, yaw


def down(yaw: float) -> list:
    """수직축 회전각 yaw 로 아래를 보는 자세의 세 값. include/motion_robot.h 의 Cam::locate 와 같다"""
    return [180.0, 0.0, float(yaw)]
