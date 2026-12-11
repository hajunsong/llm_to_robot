"""LLM이 쓸 수 있는 로봇 스킬 (방식 A의 동작 집합).

두산 DSR_ROBOT2(movej/movel, DRL과 같은 함수명)로 움직이고, 2F-85 그리퍼는
MuJoCo 위치 제어기 토픽으로 연다/닫는다. 물체 좌표는 config/objects.yaml.

LLM에 공개하는 함수: move_home(), pick(object_name), place(place_name),
open_gripper(), close_gripper()
"""
import time
from pathlib import Path

import yaml

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m1013"
CONFIG_PATH = Path(__file__).resolve().parents[1] / "config" / "objects.yaml"

GRIPPER_TOPIC = f"/{ROBOT_ID}/mj/left_knuckle_position_controller/commands"
GRIPPER_OPEN = 0.0
GRIPPER_CLOSE = 0.8
GRIPPER_WAIT = 4.0  # 그리퍼 동작 대기 [s]. MuJoCo 2F-85 는 40mm 큐브까지 닫는 데 약 3.5초
# MuJoCo 팔은 에뮬레이터 명령보다 늦게 따라온다 (PID + 큰 관절 감쇠). 집기/놓기 직전에 기다린다.
SETTLE_WAIT = 1.5  # [s]

_cfg = None
_node = None
_gripper_pub = None
_dsr = None  # DSR_ROBOT2 모듈 (init 후 로드)
_holding = None


def load_config(path: Path = CONFIG_PATH) -> dict:
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def init(node=None):
    """ROS 노드와 DSR_ROBOT2를 준비한다. 다른 스킬보다 먼저 한 번 호출."""
    global _cfg, _node, _gripper_pub, _dsr
    import rclpy

    _cfg = load_config()
    if node is None:
        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node("llm_skills", namespace=ROBOT_ID)
    _node = node

    import DR_init
    DR_init.__dsr__id = ROBOT_ID
    DR_init.__dsr__model = ROBOT_MODEL
    DR_init.__dsr__node = node
    import DSR_ROBOT2 as dsr
    _dsr = dsr

    from std_msgs.msg import Float64MultiArray
    _gripper_pub = node.create_publisher(Float64MultiArray, GRIPPER_TOPIC, 10)

    dsr.set_robot_mode(dsr.ROBOT_MODE_AUTONOMOUS)
    v = _cfg["velocity"]
    dsr.set_velj(v["joint"])
    dsr.set_accj(v["joint"])
    dsr.set_velx(v["linear"], 60)
    dsr.set_accx(v["linear"], 60)
    return node


def _require_init():
    if _dsr is None:
        raise RuntimeError("skills.init() 을 먼저 호출해야 합니다")


def _flange_posx(x, y, tip_z):
    """손끝(tip) 높이를 플랜지 posx 로 바꾼다."""
    a, b, c = _cfg["tool_orientation"]
    return _dsr.posx(x, y, tip_z + _cfg["tcp_offset_z"], a, b, c)


def _gripper(value):
    from std_msgs.msg import Float64MultiArray
    _gripper_pub.publish(Float64MultiArray(data=[float(value)]))
    time.sleep(GRIPPER_WAIT)


# ---------------- LLM 공개 스킬 ----------------

def move_home():
    """홈 자세로 이동한다."""
    _require_init()
    _dsr.movej(_dsr.posj(*_cfg["home_joints"]), vel=_cfg["velocity"]["joint"], acc=_cfg["velocity"]["joint"])


def open_gripper():
    """그리퍼를 연다."""
    _require_init()
    _gripper(GRIPPER_OPEN)


def close_gripper():
    """그리퍼를 닫는다."""
    _require_init()
    _gripper(GRIPPER_CLOSE)


def pick(object_name: str):
    """object_name 물체를 위에서 집는다. 이미 다른 물체를 들고 있으면 오류."""
    global _holding
    _require_init()
    objs = _cfg["objects"]
    if object_name not in objs:
        raise ValueError(f"알 수 없는 물체: {object_name} (가능: {list(objs)})")
    if _holding is not None:
        raise RuntimeError(f"이미 {_holding} 을(를) 들고 있습니다")
    o = objs[object_name]
    x, y = o["position"]
    v = _cfg["velocity"]
    above = _flange_posx(x, y, o["grasp_z"] + _cfg["approach_height"])
    grasp = _flange_posx(x, y, o["grasp_z"])

    open_gripper()
    _dsr.movel(above, vel=v["linear"], acc=v["linear"])
    _dsr.movel(grasp, vel=v["linear_slow"], acc=v["linear_slow"])
    time.sleep(SETTLE_WAIT)
    close_gripper()
    _dsr.movel(above, vel=v["linear_slow"], acc=v["linear_slow"])
    _holding = object_name


def place(place_name: str):
    """들고 있는 물체를 place_name 위치에 놓는다."""
    global _holding
    _require_init()
    places = _cfg["places"]
    if place_name not in places:
        raise ValueError(f"알 수 없는 위치: {place_name} (가능: {list(places)})")
    if _holding is None:
        raise RuntimeError("들고 있는 물체가 없습니다")
    p = places[place_name]
    x, y = p["position"]
    v = _cfg["velocity"]
    above = _flange_posx(x, y, p["release_z"] + _cfg["approach_height"])
    release = _flange_posx(x, y, p["release_z"])

    _dsr.movel(above, vel=v["linear"], acc=v["linear"])
    _dsr.movel(release, vel=v["linear_slow"], acc=v["linear_slow"])
    time.sleep(SETTLE_WAIT)
    open_gripper()
    _dsr.movel(above, vel=v["linear_slow"], acc=v["linear_slow"])
    _holding = None


SKILLS = {
    "move_home": move_home,
    "open_gripper": open_gripper,
    "close_gripper": close_gripper,
    "pick": pick,
    "place": place,
}
