"""ROS 를 띄우지 않고 로봇 묶음의 MuJoCo 모델을 확인한다 (robot_model.py 로 만든 모델).

- 모델이 컴파일되는지, 관절·구동기 이름이 robot.yaml 의 joints 와 같은지
- 영 자세에서 플랜지의 자리 (제어기의 정기구학 값과 견준다: --expect-flange)
- 영 자세에서 팔끼리, 팔과 바닥이 닿는 곳이 없는지
- 전체 모습과 손목 카메라 영상을 PNG 로 저장 (--out)

사용: source ~/ros2_ws/install/setup.bash
      MUJOCO_GL=egl ~/ros2_ws/sim_venv/bin/python sim/check_robot_model.py --robot fairino_fr3 --out /tmp/fr3
"""
import argparse
import sys
import tempfile
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from model_builder import CAMERA_HEIGHT, CAMERA_NAME, CAMERA_WIDTH, build_scene_xml  # noqa: E402
from robot_model import FLANGE_BODY, build_frames_scene, build_robot_xml, load_bundle  # noqa: E402

HERE = Path(__file__).resolve().parent


def gripper_models_dir() -> Path:
    """2F-85 의 MJCF 가 있는 곳. 지금은 두산 패키지에 든 것을 쓴다."""
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory("dsr_description2")) / "mujoco_models"


def build(robot: str, scene: Path, out_dir: Path, gripper: str = "2f85"):
    bundle = load_bundle(robot)
    models = gripper_models_dir()
    robot_xml = build_robot_xml(bundle, models, out_dir, gripper=gripper)
    if str(scene) == "frames":
        scene_xml = build_frames_scene(bundle, robot_xml, models, out_dir)
    else:
        scene_xml = build_scene_xml(scene, robot_xml, models, out_dir)
    return bundle, mujoco.MjModel.from_xml_path(str(scene_xml)), scene_xml


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", default="fairino_fr3")
    parser.add_argument("--scene", default=str(HERE / "scenes/empty.xml"), help="장면 XML 의 경로, 또는 frames (robot.yaml 의 scene 으로 만든 틀 장면)")
    parser.add_argument("--joints", type=float, nargs="*", help="확인할 관절 자세 [deg]. 기본값은 영 자세")
    parser.add_argument("--expect-flange", type=float, nargs=3, metavar=("X", "Y", "Z"),
                        help="이 자세에서 제어기가 알려 준 플랜지의 자리 [mm]")
    parser.add_argument("--out", help="PNG 를 저장할 폴더")
    args = parser.parse_args()

    with tempfile.TemporaryDirectory(prefix="llm2robot_check_") as tmp:
        bundle, model, _ = build(args.robot, Path(args.scene), Path(tmp))
    data = mujoco.MjData(model)
    names = bundle["joints"]
    ok = True
    for name in names:
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) < 0 or \
                mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name) < 0:
            print(f"실패: 관절이나 구동기 {name} 이 모델에 없음")
            ok = False
    degrees = args.joints if args.joints else [0.0] * len(names)
    for name, value in zip(names, degrees):
        data.qpos[model.joint(name).qposadr[0]] = np.radians(value)
    mujoco.mj_forward(model, data)

    flange = data.body(FLANGE_BODY)
    print(f"관절 [deg]: {degrees}")
    print(f"플랜지 [mm]: {np.round(flange.xpos * 1000, 1)}  축(z): {np.round(flange.xmat.reshape(3, 3)[:, 2], 3)}")
    pinch = data.site("pinch")
    print(f"손끝(pinch) [mm]: {np.round(pinch.xpos * 1000, 1)}  플랜지에서 {np.linalg.norm(pinch.xpos - flange.xpos) * 1000:.1f}")
    if args.expect_flange:
        error = np.linalg.norm(flange.xpos * 1000 - np.array(args.expect_flange))
        print(f"제어기 값과의 차이: {error:.2f} mm")
        ok &= error < 1.0
    total = sum(model.body_mass[i] for i in range(model.nbody))
    print(f"질량 합: {total:.2f} kg (그리퍼 포함)")
    contacts = [(model.geom(c.geom1).name or f"geom{c.geom1}", model.geom(c.geom2).name or f"geom{c.geom2}",
                 model.body(model.geom_bodyid[c.geom1]).name, model.body(model.geom_bodyid[c.geom2]).name, c.dist)
                for c in data.contact[:data.ncon] if c.dist < 0]
    print(f"파고든 접촉: {len(contacts)}")
    for g1, g2, b1, b2, dist in contacts[:10]:
        print(f"  {b1}/{g1} - {b2}/{g2}: {dist * 1000:.2f} mm")

    if args.out:
        from PIL import Image
        out = Path(args.out)
        out.mkdir(parents=True, exist_ok=True)
        renderer = mujoco.Renderer(model, CAMERA_HEIGHT, CAMERA_WIDTH)
        renderer.update_scene(data, camera=CAMERA_NAME)
        Image.fromarray(renderer.render()).save(out / "wrist_camera.png")
        renderer = mujoco.Renderer(model, 720, 960)
        camera = mujoco.MjvCamera()
        camera.lookat[:] = [0.1, 0, 0.3]
        camera.distance, camera.azimuth, camera.elevation = 1.6, 140, -20
        renderer.update_scene(data, camera=camera)
        Image.fromarray(renderer.render()).save(out / "overview.png")
        print(f"저장: {out}/wrist_camera.png, overview.png")
    print("통과" if ok else "실패")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
