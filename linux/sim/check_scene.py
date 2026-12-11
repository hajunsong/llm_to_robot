"""ROS 없이 씬과 손목 D435를 확인한다.

- 홈 자세(posj 0,0,90,0,90,0)에서 D435 RGB/뎁스와 전체 뷰를 PNG로 저장
- J6를 90도 돌려도 카메라 자세가 그대로인지 확인

사용: MUJOCO_GL=egl python sim/check_scene.py [--dsr-models ~/ros2_ws/src/doosan-robot2/dsr_description2/mujoco_models]
"""
import argparse
import sys
import tempfile
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
from model_builder import CAMERA_NAME, CAMERA_HEIGHT, CAMERA_WIDTH, build_robot_xml, build_scene_xml

HERE = Path(__file__).resolve().parent
HOME_DEG = [0, 0, 90, 0, 90, 0]


def set_arm(model, data, deg):
    for i, d in enumerate(deg, start=1):
        data.qpos[model.joint(f"joint_{i}").qposadr[0]] = np.radians(d)
    mujoco.mj_forward(model, data)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dsr-models", type=Path,
                    default=Path.home() / "ros2_ws/src/doosan-robot2/dsr_description2/mujoco_models")
    ap.add_argument("--out", type=Path, default=HERE / "out")
    args = ap.parse_args()

    tmp = Path(tempfile.mkdtemp(prefix="llm2robot_scene_"))
    robot = build_robot_xml(args.dsr_models, tmp)
    scene = build_scene_xml(HERE / "scenes/table_cubes.xml", robot, args.dsr_models, tmp)
    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)

    set_arm(model, data, HOME_DEG)
    # 물체가 테이블에 안착하도록 팔 자세를 고정한 채 잠깐 진행
    arm_adr = [model.joint(f"joint_{i}").qposadr[0] for i in range(1, 7)]
    hold = data.qpos[arm_adr].copy()
    for _ in range(500):
        mujoco.mj_step(model, data)
        data.qpos[arm_adr] = hold
        data.qvel[:6] = 0
    mujoco.mj_forward(model, data)

    args.out.mkdir(parents=True, exist_ok=True)
    r = mujoco.Renderer(model, CAMERA_HEIGHT, CAMERA_WIDTH)
    r.update_scene(data, camera=CAMERA_NAME)
    Image.fromarray(r.render()).save(args.out / "d435_rgb_home.png")
    r.enable_depth_rendering()
    r.update_scene(data, camera=CAMERA_NAME)
    depth = r.render()
    r.disable_depth_rendering()
    np.save(args.out / "d435_depth_home.npy", depth)
    vis = np.clip(depth / 1.0, 0, 1)
    Image.fromarray((255 * (1 - vis)).astype(np.uint8)).save(args.out / "d435_depth_home.png")
    r.update_scene(data, camera="overview")
    Image.fromarray(r.render()).save(args.out / "overview_home.png")

    cam = model.camera(CAMERA_NAME).id
    pos0, mat0 = data.cam_xpos[cam].copy(), data.cam_xmat[cam].copy()
    set_arm(model, data, HOME_DEG[:5] + [90])
    moved = np.abs(data.cam_xpos[cam] - pos0).max() + np.abs(data.cam_xmat[cam] - mat0).max()

    pinch = data.site("pinch").xpos
    print(f"scene: {scene}")
    print(f"camera pos (world, m): {np.round(pos0, 3)}  view dir: {np.round(-mat0.reshape(3, 3)[:, 2], 3)}")
    print(f"pinch(TCP) pos at home (m): {np.round(pinch, 3)}")
    print(f"depth range in view (m): {depth[depth > 0].min():.3f} ~ {depth.max():.3f}")
    print(f"J6 90deg rotation -> camera change: {moved:.2e} ({'OK' if moved < 1e-9 else 'MOVED'})")
    for name in ("red_cube", "green_cube", "blue_cube"):
        print(f"{name}: {np.round(data.body(name).xpos, 3)}")
    print(f"images: {args.out}")


if __name__ == "__main__":
    main()
