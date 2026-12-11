"""ROS 없이 집기/놓기 물리 확인 (config/objects.yaml 좌표 그대로).

IK로 구한 관절 목표를 ros2_control 설정(pids.yaml)과 같은 PID 토크로 따라가게 하고,
그리퍼(left_driver_joint)도 같은 PID로 제어한다. 에뮬레이터 궤적 대신 직선 보간을 쓰므로
접촉/파지/홀 크기 확인용이다.

사용: MUJOCO_GL=egl python sim/check_pick_place.py red_cube blue_hole [--video]
"""
import argparse
import sys
import tempfile
from pathlib import Path

import mujoco
import numpy as np
import yaml
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from model_builder import build_robot_xml, build_scene_xml  # noqa: E402

# dsr_description2/mujoco_models/m1013/pids.yaml 과 같은 PID
ARM_P, ARM_I, ARM_D, ARM_I_CLAMP = 2500.0, 10.0, 10.0, 1000.0
GRIP_P, GRIP_D = 120.0, 0.1
GRIP_OPEN, GRIP_CLOSE = 0.0, 0.8
SPEED = 0.15  # m/s
DOWN = np.diag([-1.0, 1.0, -1.0])  # posx(A=0, B=180, C=0) 플랜지 자세


class Sim:
    def __init__(self, dsr_models: Path, video: bool):
        tmp = Path(tempfile.mkdtemp(prefix="llm2robot_pp_"))
        robot = build_robot_xml(dsr_models, tmp)
        scene = build_scene_xml(HERE / "scenes/table_cubes.xml", robot, dsr_models, tmp)
        self.m = mujoco.MjModel.from_xml_path(str(scene))
        self.d = mujoco.MjData(self.m)
        self.arm_q = [self.m.joint(f"joint_{i}").qposadr[0] for i in range(1, 7)]
        self.arm_v = [self.m.joint(f"joint_{i}").dofadr[0] for i in range(1, 7)]
        self.arm_act = [self.m.actuator(f"joint_{i}").id for i in range(1, 7)]
        self.grip_q = self.m.joint("left_driver_joint").qposadr[0]
        self.grip_v = self.m.joint("left_driver_joint").dofadr[0]
        self.grip_act = self.m.actuator("left_driver_joint").id
        self.site = self.m.site("pinch").id
        self.grip_target = GRIP_OPEN
        self.frames = [] if video else None
        self.renderer = mujoco.Renderer(self.m, 480, 640) if video else None
        self.q = np.radians([0, 0, 90, 0, 90, 0])  # 관절 목표 (에뮬레이터가 내보내는 값에 해당)
        self.i_err = np.zeros(6)
        self.d.qpos[self.arm_q] = self.q
        mujoco.mj_forward(self.m, self.d)
        self.tip = self.d.site_xpos[self.site].copy()  # 손끝 목표

    def ik(self, pos, q0, iters=50):
        saved = self.d.qpos.copy()
        q = q0.copy()
        jp = np.zeros((3, self.m.nv))
        jr = np.zeros((3, self.m.nv))
        for _ in range(iters):
            self.d.qpos[self.arm_q] = q
            mujoco.mj_kinematics(self.m, self.d)
            mujoco.mj_comPos(self.m, self.d)
            ep = pos - self.d.site_xpos[self.site]
            R = self.d.site_xmat[self.site].reshape(3, 3)
            Re = DOWN @ R.T
            er = 0.5 * np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
            if np.linalg.norm(ep) < 1e-6 and np.linalg.norm(er) < 1e-6:
                break
            mujoco.mj_jacSite(self.m, self.d, jp, jr, self.site)
            J = np.vstack([jp[:, self.arm_v], jr[:, self.arm_v]])
            e = np.concatenate([ep, er])
            q = q + J.T @ np.linalg.solve(J @ J.T + 1e-6 * np.eye(6), e)
        self.d.qpos[:] = saved
        mujoco.mj_forward(self.m, self.d)
        return q

    def step(self, n=1):
        dt = self.m.opt.timestep
        for _ in range(n):
            # 팔: pids.yaml 과 같은 위치 PID → 모터 토크
            err = self.q - self.d.qpos[self.arm_q]
            self.i_err = np.clip(self.i_err + ARM_I * err * dt, -ARM_I_CLAMP, ARM_I_CLAMP)
            self.d.ctrl[self.arm_act] = ARM_P * err + self.i_err - ARM_D * self.d.qvel[self.arm_v]
            g = self.d.qpos[self.grip_q]
            self.d.ctrl[self.grip_act] = GRIP_P * (self.grip_target - g) - GRIP_D * self.d.qvel[self.grip_v]
            mujoco.mj_step(self.m, self.d)
            if self.frames is not None and len(self.frames) * 0.04 < self.d.time:
                self.renderer.update_scene(self.d, camera="overview")
                self.frames.append(self.renderer.render())

    def move_to(self, pos_m):
        start = self.tip.copy()
        dist = np.linalg.norm(pos_m - start)
        n = max(1, int(dist / SPEED / self.m.opt.timestep))
        for k in range(1, n + 1):
            self.q = self.ik(start + (pos_m - start) * k / n, self.q, iters=5)
            self.step()
        self.tip = pos_m.copy()
        self.wait(0.5)

    def wait(self, s):
        self.step(int(s / self.m.opt.timestep))

    def gripper(self, target, s=1.0):
        self.grip_target = target
        self.wait(s)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("object", nargs="?", default="red_cube")
    ap.add_argument("place", nargs="?", default="blue_hole")
    ap.add_argument("--dsr-models", type=Path,
                    default=Path.home() / "ros2_ws/src/doosan-robot2/dsr_description2/mujoco_models")
    ap.add_argument("--video", action="store_true", help="sim/out/pick_place.gif 저장")
    args = ap.parse_args()

    cfg = yaml.safe_load(open(HERE.parent / "config/objects.yaml", encoding="utf-8"))
    o, p = cfg["objects"][args.object], cfg["places"][args.place]
    up = cfg["approach_height"] / 1000
    sim = Sim(args.dsr_models, args.video)
    sim.wait(0.5)

    ox, oy = np.array(o["position"]) / 1000
    gz = o["grasp_z"] / 1000
    px, py = np.array(p["position"]) / 1000
    rz = p["release_z"] / 1000

    sim.gripper(GRIP_OPEN, 0.3)
    sim.move_to(np.array([ox, oy, gz + up]))
    sim.move_to(np.array([ox, oy, gz]))
    sim.gripper(GRIP_CLOSE, 4.0)
    sim.move_to(np.array([ox, oy, gz + up]))
    lifted = sim.d.body(args.object).xpos.copy()
    tip_lifted = sim.d.site_xpos[sim.site].copy()
    sim.move_to(np.array([px, py, rz + up]))
    sim.move_to(np.array([px, py, rz]))
    sim.gripper(GRIP_OPEN)
    sim.move_to(np.array([px, py, rz + up]))
    sim.wait(1.0)

    final = sim.d.body(args.object).xpos
    inside = abs(final[0] - px) < 0.038 and abs(final[1] - py) < 0.038 and final[2] < 0.09
    held = lifted[2] > 0.07 + up * 0.5
    print(f"lift: target tip z={gz + up:.3f}, actual tip z={tip_lifted[2]:.3f}, {args.object} z={lifted[2]:.3f} "
          f"({'held' if held else 'NOT HELD'})")
    print(f"final {args.object} pos (m): {np.round(final, 3)}  -> {'IN ' + args.place if inside else 'NOT IN PLACE'}")

    if sim.frames:
        out = HERE / "out" / "pick_place.gif"
        out.parent.mkdir(exist_ok=True)
        imgs = [Image.fromarray(f) for f in sim.frames[::2]]
        imgs[0].save(out, save_all=True, append_images=imgs[1:], duration=80, loop=0)
        print(f"video: {out}")
    return 0 if inside else 1


if __name__ == "__main__":
    sys.exit(main())
