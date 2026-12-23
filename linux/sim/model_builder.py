"""M1013 + 2F-85 + D435(손목) MJCF 생성.

두산 dsr_mujoco의 merge_gripper/build_scene 흐름을 따르되, 그리퍼 병합 뒤
link_5(J6 앞)에 D435 마운트와 MuJoCo 카메라를 추가한다. link_5에 붙이므로
J6 회전에는 영향을 받지 않고 J1~J5 움직임만 따라간다.

로봇 바디에는 중력 보상(gravcomp)도 건다 (_add_gravity_compensation 참고).

ROS 런치(robots/doosan_m1013/sim/sim_doosan.launch.py)와 단독 확인 스크립트가 함께 쓴다.
"""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

FRAMES_CONFIG = Path(__file__).resolve().parents[1] / "config/frames.yaml"

CAMERA_NAME = "d435_color"

# D435 color 640x480: 수직 FOV 약 42.5도 (16:9 원본 69.4x42.5에서 4:3으로 잘린 모드)
CAMERA_FOVY_DEG = 42.5
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480

# link_5 좌표계 기준 마운트 위치 [m].
# link_5에서 J6 축은 -y 방향이고 플랜지는 y=-0.121. 카메라는 J6 축에서 x로 떨어진
# 손목 하우징 옆(관찰 자세에서 로봇 반대쪽)에 두고, 그리퍼 쪽(-y)을 보게 한다.
# 자리나 방향을 바꾸면 motion_runner 의 camera_in_link5(runner.yaml)와 wrist_camera_pose(scene.cpp)도 바꾼다.
MOUNT_POS = (-0.095, -0.06, 0.0)
# J6 축 쪽으로 기울이는 각도. 0이면 J6 축과 평행하게 보며 그리퍼가 화면 가장자리에 걸린다 [deg]
CAMERA_TILT_DEG = 0.0


def _merge_gripper(arm_root: ET.Element, hand_root: ET.Element, flange_body: str = "link_6"):
    """dsr_mujoco.dsr_merge_gripper.merge_gripper 과 같은 병합 (파일 대신 트리로)."""
    for tag in ("asset", "default", "actuator", "tendon", "sensor", "equality", "contact", "option"):
        src = hand_root.find(tag)
        if src is None:
            continue
        dst = arm_root.find(tag)
        if dst is None:
            dst = ET.SubElement(arm_root, tag)
        for k, v in src.attrib.items():
            dst.set(k, v)
        for child in list(src):
            dst.append(child)
    flange = arm_root.find(f".//body[@name='{flange_body}']")
    if flange is None:
        raise RuntimeError(f"body {flange_body} not found")
    hand_world = hand_root.find("worldbody")
    for body in (hand_world if hand_world is not None else hand_root).findall("body"):
        flange.append(body)


def _add_d435(arm_root: ET.Element, mount_body: str = "link_5"):
    link = arm_root.find(f".//body[@name='{mount_body}']")
    if link is None:
        raise RuntimeError(f"body {mount_body} not found")

    t = math.radians(CAMERA_TILT_DEG)
    # MuJoCo 카메라는 -z를 바라보고 +y가 이미지 위쪽이다.
    # 시선(-z)은 link_5의 -y(J6 축 방향)에서 J6 축 쪽(+x)으로 t만큼 기울이고,
    # 이미지 위쪽(+y)은 대략 link_5 -x(J6 축 바깥쪽)로 둔다.
    cam_x = (0.0, 0.0, -1.0)
    cam_y = (-math.cos(t), -math.sin(t), 0.0)
    xyaxes = " ".join(f"{v:.6f}" for v in cam_x + cam_y)

    mount = ET.SubElement(link, "body", name="d435_mount", pos=" ".join(map(str, MOUNT_POS)))
    # D435 외형: 90 x 25 x 25 mm 박스 (시선 방향 두께 25mm). 충돌은 끈다.
    ET.SubElement(mount, "geom", name="d435_body", type="box", size="0.0125 0.0125 0.045",
                  rgba="0.15 0.15 0.15 1", contype="0", conaffinity="0", group="1", density="0")
    # 브래킷
    ET.SubElement(mount, "geom", name="d435_bracket", type="box", size="0.02 0.01 0.02",
                  pos="0.03 0.0 0.0", rgba="0.4 0.4 0.4 1", contype="0", conaffinity="0",
                  group="1", density="0")
    ET.SubElement(mount, "camera", name=CAMERA_NAME, pos="0 -0.013 0", xyaxes=xyaxes,
                  fovy=str(CAMERA_FOVY_DEG), resolution=f"{CAMERA_WIDTH} {CAMERA_HEIGHT}")
    # 뎁스는 같은 카메라로 렌더링 (RealSense align_depth_to_color 와 같은 정렬 상태)


def _add_gravity_compensation(arm_root: ET.Element):
    """로봇(팔+그리퍼+카메라) 바디에 중력 보상을 건다.

    두산 MuJoCo 설정은 관절 감쇠가 크고(1200) PID 적분 이득이 작아(10) 중력 때문에
    손끝이 약 2cm 처진 채 남는다. 실제 컨트롤러는 중력 보상을 하므로 MuJoCo의
    gravcomp 로 같은 효과를 낸다 (목표 도달 오차 < 1mm, 약 2초).
    """
    for body in arm_root.find("worldbody").iter("body"):
        body.set("gravcomp", "1")


def build_robot_xml(dsr_mujoco_models: Path, output_dir: Path, model: str = "m1013",
                    gripper: str = "2f85") -> Path:
    """그리퍼와 D435가 붙은 로봇 MJCF를 output_dir에 쓴다."""
    arm_tree = ET.parse(dsr_mujoco_models / model / f"{model}.xml")
    arm_root = arm_tree.getroot()
    if gripper and gripper.lower() != "none":
        hand_root = ET.parse(dsr_mujoco_models / gripper / f"{gripper}.xml").getroot()
        _merge_gripper(arm_root, hand_root)
    _add_d435(arm_root)
    _add_gravity_compensation(arm_root)

    output_dir.mkdir(parents=True, exist_ok=True)
    out = output_dir / f"{model}_{gripper}_d435.xml"
    arm_tree.write(out, encoding="utf-8", xml_declaration=True)
    return out


def _apply_frames_config(root: ET.Element, config: dict):
    """틀 장면의 원기둥 크기와 처음 배치를 config/frames.yaml 의 값으로 바꾼다."""
    height = config["object"]["height"] / 1000
    root.find(".//default[@class='cylinder']/geom").set(
        "size", f"{config['object']['diameter'] / 2000} {height / 2}")
    table = 0.05  # 테이블 윗면
    for name, (x, y, yaw) in config["start"]["frames"].items():
        half = math.radians(yaw) / 2
        body = root.find(f".//body[@name='frame_{name}']")
        body.set("pos", f"{x / 1000} {y / 1000} {table}")
        body.set("quat", f"{math.cos(half)} 0 0 {math.sin(half)}")
    for name, (frame, slot) in config["start"]["objects"].items():
        x, y, yaw = config["start"]["frames"][frame]
        sx, sy = config["slots"][slot]
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        root.find(f".//body[@name='{name}']").set(
            "pos", f"{(x + c * sx - s * sy) / 1000} {(y + s * sx + c * sy) / 1000} {table + height / 2 + 0.0002}")


def build_scene_xml(scene_template: Path, robot_xml: Path, dsr_mujoco_models: Path,
                    output_dir: Path) -> Path:
    """dsr_mujoco.dsr_build_scene.build_scene 과 같은 방식: 로봇 include + 씬 요소 복사.

    로봇 메시 경로(m1013/assets/...)는 두산 mujoco_models 기준이라 compiler meshdir을
    그쪽으로 맞춘다. 씬 자체 메시는 쓰지 않는다(기본 도형만 사용).
    """
    root = ET.Element("mujoco", model=f"scene_with_{robot_xml.stem}")
    ET.SubElement(root, "include", file=str(robot_xml.resolve()))
    for child in list(ET.parse(scene_template).getroot()):
        if child.tag == "include":
            continue
        if child.tag == "compiler":
            child.set("meshdir", str(dsr_mujoco_models.resolve()) + "/")
            child.set("texturedir", str(scene_template.resolve().parent) + "/")  # 마커 그림
        root.append(child)
    if scene_template.name == "table_frames.xml":
        _apply_frames_config(root, yaml.safe_load(FRAMES_CONFIG.read_text()))
    out = output_dir / f"scene_{robot_xml.stem}.xml"
    ET.ElementTree(root).write(out, encoding="utf-8", xml_declaration=True)
    return out
