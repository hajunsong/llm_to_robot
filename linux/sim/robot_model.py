"""로봇 묶음(robots/<이름>/)의 값으로 MuJoCo 모델과 ros2_control 설정을 만든다.

제조사가 MJCF 를 주지 않는 로봇(URDF 와 메시만 있는 로봇)을 위한 것이다. 로봇마다 손으로 쓴 MJCF, xacro,
제어기 yaml 을 두지 않고 아래 값에서 만들어 낸다.

  robots/<이름>/robot.yaml        ns, joints, joint_limits, sim (URDF 를 찾는 곳, 그리퍼·카메라를 붙이는 자리)
  robots/<이름>/sim/model.yaml    모델을 만드는 데만 쓰는 값 (관절의 감쇠, 색, 충돌)
  robots/<이름>/sim/inertia.yaml  URDF 의 질량·무게중심·관성 가운데 고쳐 쓰는 값
  robots/<이름>/sim/pids.yaml     관절 위치 PID

런치(robots/fairino_fr3/sim/sim_fairino.launch.py)와 단독 확인 스크립트(sim/check_robot_model.py)가 함께 쓴다.
두산 M1013 은 model_builder.py 와 robots/doosan_m1013/sim/sim_doosan.launch.py 를 쓴다.
"""
import copy
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

from model_builder import CAMERA_FOVY_DEG, CAMERA_HEIGHT, CAMERA_NAME, CAMERA_WIDTH, _merge_gripper

REPO = Path(__file__).resolve().parents[2]
ARM_CONTROLLER = "arm_position_controller"            # docs/05 의 4.2: 로봇과 무관한 이름
GRIPPER_CONTROLLER = "left_knuckle_position_controller"
GRIPPER_JOINT = "left_driver_joint"                   # 2F-85 MJCF 의 관절 이름
FLANGE_BODY = "tool_flange"                           # 그리퍼를 붙이는 자리에 만드는 바디


def load_bundle(robot: str) -> dict:
    """묶음의 값 파일을 읽는다. robot 은 묶음 이름이나 묶음 폴더의 경로."""
    root = Path(robot).expanduser()
    if not (root / "robot.yaml").exists():
        root = REPO / "robots" / robot
    if not (root / "robot.yaml").exists():
        raise FileNotFoundError(f"로봇 묶음을 찾지 못함: {robot} ({root}/robot.yaml)")
    bundle = yaml.safe_load((root / "robot.yaml").read_text())
    bundle["root"] = root
    bundle["model"] = yaml.safe_load((root / "sim/model.yaml").read_text())
    inertia = root / "sim/inertia.yaml"
    bundle["inertia"] = (yaml.safe_load(inertia.read_text()) or {}).get("links", {}) if inertia.exists() else {}
    return bundle


def urdf_path(bundle: dict) -> Path:
    """제조사 URDF 의 자리. 저장소에 올리지 않고 ROS 패키지로 설치된 것을 찾는다."""
    from ament_index_python.packages import get_package_share_directory
    src = bundle["sim"]["urdf"]
    return Path(get_package_share_directory(src["package"])) / src["path"]


def _floats(text, n=3):
    values = [float(v) for v in (text or "0 " * n).split()]
    if len(values) != n:
        raise ValueError(f"값 {n}개가 아님: {text!r}")
    return values


def _quat_from_rpy(roll, pitch, yaw):
    """URDF 의 rpy (고정축 x, y, z 순서) → MuJoCo 쿼터니언 (w x y z)."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2),
                              math.cos(yaw / 2), math.sin(yaw / 2))
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def _fmt(values):
    return " ".join(f"{v:.9g}" for v in values)


def _resolve_mesh(filename: str) -> Path:
    if filename.startswith("package://"):
        from ament_index_python.packages import get_package_share_directory
        package, _, rest = filename[len("package://"):].partition("/")
        return Path(get_package_share_directory(package)) / rest
    return Path(filename)


def build_arm_mjcf(bundle: dict, urdf: Path = None) -> ET.Element:
    """URDF 의 팔을 MJCF 로 옮긴다. 관절이 한 줄로 이어진 팔만 다룬다.

    - 바디 이름은 URDF 의 링크 이름, 관절과 구동기 이름은 URDF 의 관절 이름이다.
    - 관절 범위는 robot.yaml 의 joint_limits (제어기의 소프트 한계) 를 쓴다. URDF 의 한계와 다를 수 있다.
    - 질량·무게중심·관성은 URDF 값에 sim/inertia.yaml 을 덮어쓴다.
    - 메시는 절대 경로로 적는다 (장면의 meshdir 은 그리퍼 쪽을 가리킨다).
    """
    urdf = urdf or urdf_path(bundle)
    model = bundle["model"]
    robot = ET.parse(urdf).getroot()
    links = {link.get("name"): link for link in robot.findall("link")}
    joints = {joint.get("name"): joint for joint in robot.findall("joint")}
    names = bundle["joints"]
    missing = [name for name in names if name not in joints]
    if missing:
        raise RuntimeError(f"URDF 에 없는 관절: {missing} ({urdf})")
    for before, after in zip(names, names[1:]):
        if joints[before].find("child").get("link") != joints[after].find("parent").get("link"):
            raise RuntimeError(f"관절이 한 줄로 이어져 있지 않음: {before} → {after}")

    root = ET.Element("mujoco", model=bundle["name"])
    asset = ET.SubElement(root, "asset")
    ET.SubElement(asset, "material", name="arm", rgba=_fmt(model["color"]))
    world = ET.SubElement(root, "worldbody")
    contact = ET.SubElement(root, "contact")
    actuator = ET.SubElement(root, "actuator")

    def add_link(body: ET.Element, name: str):
        link = links[name]
        inertial = link.find("inertial")
        if inertial is not None:
            origin = inertial.find("origin")
            if origin is not None and any(_floats(origin.get("rpy"))):
                raise RuntimeError(f"{name}: 돌아간 관성 좌표계는 다루지 않음")
            tensor = inertial.find("inertia")
            values = {"mass": float(inertial.find("mass").get("value")),
                      "com": _floats(origin.get("xyz") if origin is not None else None),
                      "inertia": [float(tensor.get(k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")]}
            values.update(bundle["inertia"].get(name, {}))
            ET.SubElement(body, "inertial", pos=_fmt(values["com"]), mass=_fmt([values["mass"]]),
                          fullinertia=_fmt(values["inertia"]))
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue
            origin = visual.find("origin")
            attrs = {}
            if origin is not None and (any(_floats(origin.get("xyz"))) or any(_floats(origin.get("rpy")))):
                attrs = {"pos": _fmt(_floats(origin.get("xyz"))), "quat": _fmt(_quat_from_rpy(*_floats(origin.get("rpy"))))}
            ET.SubElement(asset, "mesh", name=name, file=str(_resolve_mesh(mesh.get("filename"))),
                          scale=_fmt([model["mesh_scale"]] * 3))
            # 두산 MJCF 와 같이 보이는 메시로 충돌도 본다 (density 0: 질량은 inertial 의 값만)
            ET.SubElement(body, "geom", type="mesh", mesh=name, material="arm", contype="1", conaffinity="1",
                          group="1", density="0", **attrs)

    base = joints[names[0]].find("parent").get("link")
    body = ET.SubElement(world, "body", name=base)   # 바디로 두어야 아래의 충돌 제외에 넣을 수 있다
    add_link(body, base)
    bodies = [base]
    lower, upper = bundle["joint_limits"]["lower"], bundle["joint_limits"]["upper"]
    for i, name in enumerate(names):
        joint = joints[name]
        if joint.get("type") not in ("revolute", "continuous"):
            raise RuntimeError(f"{name}: 회전 관절만 다룸 ({joint.get('type')})")
        origin, child = joint.find("origin"), joint.find("child").get("link")
        body = ET.SubElement(body, "body", name=child, pos=_fmt(_floats(origin.get("xyz"))),
                             quat=_fmt(_quat_from_rpy(*_floats(origin.get("rpy")))))
        add_link(body, child)
        dynamics = model["joints"][name]
        attrs = {"name": name, "pos": "0 0 0", "axis": _fmt(_floats(joint.find("axis").get("xyz"))),
                 "range": _fmt([math.radians(lower[i]), math.radians(upper[i])]),
                 "damping": _fmt([dynamics["damping"]]), "armature": _fmt([dynamics["armature"]]),
                 "frictionloss": _fmt([dynamics.get("frictionloss", 0)])}
        if model["effort_limit"] == "urdf":
            effort = float(joint.find("limit").get("effort"))
            attrs["actuatorfrcrange"] = _fmt([-effort, effort])
        # inertial 다음, geom 앞에 둔다 (MJCF 는 순서를 가리지 않지만 두산 것과 같은 꼴로)
        body.insert(1 if body.find("inertial") is not None else 0, ET.Element("joint", attrs))
        ET.SubElement(actuator, "motor", name=name, joint=name)
        bodies.append(child)
    if not model["self_collision"]:
        for i, first in enumerate(bodies):
            for second in bodies[i + 1:]:
                ET.SubElement(contact, "exclude", body1=first, body2=second)
    return root


def _add_flange(arm_root: ET.Element, bundle: dict) -> str:
    """그리퍼를 붙일 자리에 빈 바디를 만든다. 두산 MJCF 는 마지막 링크의 원점이 플랜지 면이지만 그렇지 않은 로봇도 있다."""
    flange = bundle["sim"]["flange"]
    parent = arm_root.find(f".//body[@name='{flange['body']}']")
    if parent is None:
        raise RuntimeError(f"바디 {flange['body']} 가 없음")
    half = math.radians(flange.get("yaw", 0)) / 2
    ET.SubElement(parent, "body", name=FLANGE_BODY, pos=_fmt([v / 1000 for v in flange["position"]]),
                  quat=_fmt([math.cos(half), 0, 0, math.sin(half)]))
    return FLANGE_BODY


def _add_camera(arm_root: ET.Element, bundle: dict):
    """손목 카메라(D435)와 마운트. 자리와 방향은 robot.yaml 의 sim.camera (실행기도 같은 값을 읽는다)."""
    camera = bundle["sim"]["camera"]
    link = arm_root.find(f".//body[@name='{camera['body']}']")
    if link is None:
        raise RuntimeError(f"바디 {camera['body']} 가 없음")
    # MuJoCo 카메라는 -z 를 바라보고 +y 가 영상의 위쪽이다. 광학 좌표계(오른쪽 x, 아래 y, 앞 z)와는 y, z 가 반대다
    right, down = camera["right"], camera["down"]
    xyaxes = _fmt(list(right) + [-v for v in down])
    mount = ET.SubElement(link, "body", name="d435_mount", pos=_fmt([v / 1000 for v in camera["position"]]),
                          xyaxes=xyaxes)
    # D435 외형: 90 x 25 x 25 mm (긴 쪽이 영상의 가로). 충돌은 끈다. 카메라는 앞면보다 조금 안쪽
    ET.SubElement(mount, "geom", name="d435_body", type="box", size="0.045 0.0125 0.0125", pos="0 0 0.013",
                  rgba="0.15 0.15 0.15 1", contype="0", conaffinity="0", group="1", density="0")
    # 링크의 겉면까지 잇는 받침. 방향은 body 좌표계, 카메라 몸통의 가운데에서 잰다 (sim/model.yaml 의 camera_bracket)
    bracket = bundle["model"].get("camera_bracket")
    if bracket:
        forward = [right[1] * down[2] - right[2] * down[1], right[2] * down[0] - right[0] * down[2],
                   right[0] * down[1] - right[1] * down[0]]
        toward = bracket["toward"]   # 마운트 좌표계의 축: x = right, y = -down, z = -forward
        local = [sum(a * b for a, b in zip(axis, toward)) for axis in (right, [-v for v in down], [-v for v in forward])]
        end = [c + v * bracket["length"] / 1000 for c, v in zip((0, 0, 0.013), local)]
        ET.SubElement(mount, "geom", name="d435_bracket", type="box", size="0.02", fromto=_fmt([0, 0, 0.013] + end),
                      rgba="0.15 0.15 0.15 1", contype="0", conaffinity="0", group="1", density="0")
    ET.SubElement(mount, "camera", name=CAMERA_NAME, pos="0 0 0", fovy=str(CAMERA_FOVY_DEG),
                  resolution=f"{CAMERA_WIDTH} {CAMERA_HEIGHT}")


def build_robot_xml(bundle: dict, gripper_models: Path, output_dir: Path, gripper: str = "2f85") -> Path:
    """그리퍼와 손목 카메라가 붙은 로봇 MJCF 를 output_dir 에 쓴다."""
    arm_root = build_arm_mjcf(bundle)
    flange = _add_flange(arm_root, bundle)
    if gripper and gripper.lower() != "none":
        hand_root = ET.parse(Path(gripper_models) / gripper / f"{gripper}.xml").getroot()
        _merge_gripper(arm_root, copy.deepcopy(hand_root), flange_body=flange)
    _add_camera(arm_root, bundle)
    for body in arm_root.find("worldbody").iter("body"):   # 실제 제어기처럼 중력을 보상한다 (model_builder 와 같다)
        body.set("gravcomp", "1")
    output_dir.mkdir(parents=True, exist_ok=True)
    out = output_dir / f"{bundle['name']}_{gripper}_d435.xml"
    ET.ElementTree(arm_root).write(out, encoding="utf-8", xml_declaration=True)
    return out


def build_control_urdf(bundle: dict, scene_xml: Path, headless: bool, gripper: str = "2f85") -> str:
    """ros2_control 이 읽는 URDF: 제조사 URDF 에 MuJoCo 하드웨어 설정을 더한다.

    두산은 xacro(m1013.mj_ros2_control.xacro)로 주던 것이다. 관절 이름은 robot.yaml 의 joints 에서 온다.
    """
    robot = ET.parse(urdf_path(bundle)).getroot()
    control = ET.SubElement(robot, "ros2_control", name="MujocoSystem", type="system")
    hardware = ET.SubElement(control, "hardware")
    ET.SubElement(hardware, "plugin").text = "mujoco_ros2_control/MujocoSystemInterface"
    for name, value in (("mujoco_model", str(scene_xml)), ("headless", "true" if headless else "false"),
                        ("pids_config_file", str(bundle["root"] / "sim/pids.yaml"))):
        ET.SubElement(hardware, "param", name=name).text = value
    names = list(bundle["joints"])
    if gripper and gripper.lower() != "none":
        names.append(GRIPPER_JOINT)
        # ros2_control 은 URDF 에 없는 관절을 받지 않는다. 그리퍼의 생김새는 MJCF 에만 있으므로 이름만 넣는다
        ET.SubElement(robot, "link", name="gripper_driver")
        joint = ET.SubElement(robot, "joint", name=GRIPPER_JOINT, type="revolute")
        ET.SubElement(joint, "parent", link=bundle["sim"]["flange"]["body"])
        ET.SubElement(joint, "child", link="gripper_driver")
        ET.SubElement(joint, "axis", xyz="1 0 0")
        ET.SubElement(joint, "limit", lower="0", upper="0.8", velocity="2", effort="10")
    for name in names:
        joint = ET.SubElement(control, "joint", name=name)
        ET.SubElement(joint, "command_interface", name="position")
        state = ET.SubElement(joint, "state_interface", name="position")
        ET.SubElement(state, "param", name="initial_value").text = "0.0"
        ET.SubElement(joint, "state_interface", name="velocity")
    return ET.tostring(robot, encoding="unicode")


def build_controller_yaml(bundle: dict, output_dir: Path, gripper: str = "2f85") -> Path:
    """제어기 설정. 두산은 dsr_mujoco_controller_with_2f85.yaml 로 주던 것이다."""
    forward = "forward_command_controller/ForwardCommandController"
    manager = {"update_rate": bundle["model"]["update_rate"],
               "joint_state_broadcaster": {"type": "joint_state_broadcaster/JointStateBroadcaster"},
               ARM_CONTROLLER: {"type": forward}}
    config = {"controller_manager": {"ros__parameters": manager},
              ARM_CONTROLLER: {"ros__parameters": {"joints": list(bundle["joints"]), "interface_name": "position"}}}
    if gripper and gripper.lower() != "none":
        manager[GRIPPER_CONTROLLER] = {"type": forward}
        config[GRIPPER_CONTROLLER] = {"ros__parameters": {"joints": [GRIPPER_JOINT], "interface_name": "position"}}
    output_dir.mkdir(parents=True, exist_ok=True)
    out = output_dir / f"{bundle['name']}_controllers.yaml"
    out.write_text(yaml.safe_dump({"/**": config}, sort_keys=False))
    return out


FRAMES_TEMPLATE = Path(__file__).resolve().parent / "scenes/table_frames.xml"   # 틀·마커·원기둥·테이블의 모양 (본)
FRAMES_CONFIG = Path(__file__).resolve().parents[1] / "config/frames.yaml"       # 치수, 이름, 마커 번호 (공통)


def build_frames_scene(bundle: dict, robot_xml: Path, gripper_models: Path, output_dir: Path) -> Path:
    """틀 장면. 모양은 두산 장면(table_frames.xml)을 본으로 쓰고, 이 로봇에 맞춘 것은 robot.yaml 의 scene 에서 온다.

    scene.frames 에 없는 틀은 빼고, 틀과 원기둥의 처음 자리, 테이블의 자리와 크기, 고정 카메라의 자리를 바꾼다.
    본 파일은 고치지 않는다. 두산이 같은 방식으로 만들게 하는 것은 docs/05 의 5단계.
    """
    scene, config = bundle["scene"], yaml.safe_load(FRAMES_CONFIG.read_text())
    root = ET.Element("mujoco", model=f"scene_with_{robot_xml.stem}")
    ET.SubElement(root, "include", file=str(robot_xml.resolve()))
    for child in list(ET.parse(FRAMES_TEMPLATE).getroot()):
        if child.tag == "include":
            continue
        if child.tag == "compiler":
            child.set("meshdir", str(Path(gripper_models).resolve()) + "/")
            child.set("texturedir", str(FRAMES_TEMPLATE.parent) + "/")
        root.append(child)
    world = root.find("worldbody")

    table = scene["table"]
    top = table["top"] / 1000
    (x0, x1), (y0, y1) = ([v / 1000 for v in table[axis]] for axis in ("x", "y"))
    world.find("body[@name='table']").set("pos", _fmt([(x0 + x1) / 2, (y0 + y1) / 2, top / 2]))
    world.find(".//geom[@name='table_top']").set("size", _fmt([(x1 - x0) / 2, (y1 - y0) / 2, top / 2]))

    height = config["object"]["height"] / 1000
    root.find(".//default[@class='cylinder']/geom").set("size", f"{config['object']['diameter'] / 2000} {height / 2}")
    unknown = [name for name in scene["frames"] if name not in config["frames"]]
    if unknown:
        raise RuntimeError(f"frames.yaml 에 없는 틀: {unknown}")
    for body in list(world.findall("body")):
        name = body.get("name", "")
        if name.startswith("frame_"):
            if name[len("frame_"):] not in scene["frames"]:
                world.remove(body)
                continue
            x, y, yaw = scene["start"]["frames"][name[len("frame_"):]]
            half = math.radians(yaw) / 2
            body.set("pos", _fmt([x / 1000, y / 1000, top]))
            body.set("quat", _fmt([math.cos(half), 0, 0, math.sin(half)]))
    for name, (frame, slot) in scene["start"]["objects"].items():
        x, y, yaw = scene["start"]["frames"][frame]
        sx, sy = config["slots"][slot]
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        world.find(f"body[@name='{name}']").set(
            "pos", _fmt([(x + c * sx - s * sy) / 1000, (y + s * sx + c * sy) / 1000, top + height / 2 + 0.0002]))

    # 고정 카메라와 지지대. MuJoCo 카메라의 x 는 영상의 오른쪽, y 는 위쪽이다
    fixed = scene["fixed_camera"]
    px, py, pz = (v / 1000 for v in fixed["position"])
    world.find("body[@name='fixed_camera']").set("pos", _fmt([px, py, pz]))
    world.find("body[@name='fixed_camera']").set("xyaxes", _fmt(list(fixed["right"]) + [-v for v in fixed["down"]]))
    for geom in [geom for geom in world.findall("geom") if geom.get("class") == "stand"]:
        world.remove(geom)   # 본의 지지대는 본의 카메라 자리에 서 있다. 새 자리에 다시 세운다
    # 카메라 뒤(영상이 보는 반대쪽)로 뻗은 팔, 바닥까지의 기둥, 받침
    forward = [fixed["right"][1] * fixed["down"][2] - fixed["right"][2] * fixed["down"][1],
               fixed["right"][2] * fixed["down"][0] - fixed["right"][0] * fixed["down"][2]]
    length = math.hypot(*forward) or 1.0
    bx, by = -forward[0] / length, -forward[1] / length
    pole = [px + 0.10 * bx, py + 0.10 * by]
    # 팔은 카메라 몸통(가운데가 카메라에서 13.5 mm 뒤)에서 시작한다
    back = [px - 0.0135 * (fixed["right"][1] * fixed["down"][2] - fixed["right"][2] * fixed["down"][1]),
            py - 0.0135 * forward[1], pz - 0.0135 * (fixed["right"][0] * fixed["down"][1] - fixed["right"][1] * fixed["down"][0])]
    ET.SubElement(world, "geom", {"class": "stand", "type": "capsule", "size": "0.008",
                                  "fromto": _fmt(back + [pole[0], pole[1], back[2]])})
    ET.SubElement(world, "geom", {"class": "stand", "type": "capsule", "size": "0.012",
                                  "fromto": _fmt([pole[0], pole[1], 0, pole[0], pole[1], back[2]])})
    ET.SubElement(world, "geom", {"class": "stand", "type": "cylinder", "size": "0.09 0.006",
                                  "pos": _fmt([pole[0], pole[1], 0.006])})
    # 전체 뷰 카메라 (GUI 의 첫 화면). 본의 자리는 두산 장면에 맞춘 것이라, scene.overview 가 있으면 옮긴다
    if "overview" in scene:
        view = scene["overview"]
        camera = world.find("camera[@name='overview']")
        camera.set("pos", _fmt([v / 1000 for v in view["position"]]))
        camera.set("xyaxes", _fmt(list(view["right"]) + [-v for v in view["down"]]))
    output_dir.mkdir(parents=True, exist_ok=True)
    out = output_dir / f"scene_frames_{robot_xml.stem}.xml"
    ET.ElementTree(root).write(out, encoding="utf-8", xml_declaration=True)
    return out
