"""가상 로봇에서 DRFL 코드를 실행하는 동안 관절값(/dsr01/joint_states, 100 Hz)을 기록하고 손끝 궤적으로 바꿔 본다.

새 함수 과제 3 ("세 점을 멈추지 않고 부드러운 곡선으로 지나가")이 가운데 점을 실제로 지나는지, 가는 도중 손끝이 얼마나
내려가고 기울어지는지를 확인하려고 만들었다. 심PC 와 제어PC 가 틀 장면으로 떠 있어야 한다 (eval_sim_doosan.py 와 같은 조건).

사용 (pixi_ws 에서): pixi run .\\ros2env.bat python ..\\windows\\llm_node\\trace_sim_doosan.py [과제 번호=3] [--moveb] [--code 파일.cpp]
  --moveb  LLM 이 쓴 코드 뒤에, 같은 세 점을 moveb(반경 30 mm)로 지나는 손으로 쓴 코드도 실행해 비교한다
  --code   LLM 에 묻지 않고 이 파일의 코드를 실행한다 (앞서 생성된 코드를 다시 볼 때)
결과: generated/trace_sim_doosan_<시각>.json (관절값 표본, 손끝 궤적, 요약)

손끝 위치는 실행기의 관절 경로 검사와 같은 M1013 링크 값(linux/motion_runner/src/scene.cpp 의 arm_pose)으로 계산한다.
시작할 때 /motion/scene 의 start_tip(컨트롤러 fkin 값)과 비교해 계산이 맞는지 먼저 본다.
"""
import json
import math
import sys
import time
from datetime import datetime

import yaml
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

import dry_run_doosan
import generate_doosan
from eval_doosan import NEW_START, NEW_TASKS
from eval_sim_doosan import SimLink, execute, make_state
from generate import DEFAULT_MODEL, HERE

FLANGE = 121.0  # link_5 → 플랜지 [mm] (scene.cpp 의 kFlange)
TCP = yaml.safe_load((HERE.parents[1] / "linux" / "config" / "objects.yaml").read_text(encoding="utf-8"))["tcp_offset_z"]
LINKS = [  # 앞 링크 기준 위치 [mm] 와 회전 (scene.cpp 와 같은 값)
    ((0, 0, 152.5), ((1, 0, 0), (0, 1, 0), (0, 0, 1))),
    ((0, 34.5, 0), ((0, 1, 0), (0, 0, 1), (1, 0, 0))),
    ((620, 0, 0), ((0, -1, 0), (1, 0, 0), (0, 0, 1))),
    ((0, -559, 0), ((1, 0, 0), (0, 0, -1), (0, 1, 0))),
    ((0, 0, 0), ((1, 0, 0), (0, 0, 1), (0, -1, 0))),
]
MOVEB = """#include "motion_drfl.h"

void motion(CDRFLEx& drfl, Gripper& gripper, Cam& cam) {
    float home[6] = {0, 0, 90, 0, 90, 0};
    float a[6], b[6], c[6];
    cam.locate("A_right", a);
    cam.locate("B_left", b);
    cam.locate("C_left", c);
    drfl.movej(home, 60, 60);
    float a_up[6] = {a[0], a[1], a[2] + 100, a[3], a[4], a[5]};
    float vel[2] = {100, 100};
    float acc[2] = {100, 100};
    drfl.movel(a_up, vel, acc);
    MOVE_POSB seg[2] = {};
    for (int i = 0; i < 6; i++) {
        seg[0]._fTargetPos[0][i] = b[i] + (i == 2 ? 100 : 0);
        seg[1]._fTargetPos[0][i] = c[i] + (i == 2 ? 100 : 0);
    }
    seg[0]._iBlendType = 0;
    seg[0]._fBlendRad = 30;
    seg[1]._iBlendType = 0;
    seg[1]._fBlendRad = 0;
    drfl.moveb(seg, 2, vel, acc);
    drfl.movej(home, 60, 60);
}
"""


def mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def tip(rad) -> tuple:
    """관절값 [rad] → (손끝 x, y, z [mm], 그리퍼가 수직 아래에서 기울어진 각도 [deg])"""
    r, p = [[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0.0, 0.0, 0.0]
    for (t, rot), q in zip(LINKS, rad):
        p = [p[i] + sum(r[i][k] * t[k] for k in range(3)) for i in range(3)]
        c, s = math.cos(q), math.sin(q)
        r = mul(mul(r, rot), [[c, -s, 0], [s, c, 0], [0, 0, 1]])
    out = FLANGE + TCP
    axis = [-r[i][1] for i in range(3)]  # 손목에서 손끝으로 가는 방향 (link_5 의 -y)
    return [p[i] + axis[i] * out for i in range(3)], math.degrees(math.acos(max(-1, min(1, -axis[2]))))


class Recorder:
    def __init__(self, link: SimLink):
        self.samples, self.on = [], False
        qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT)
        link.node.create_subscription(JointState, "/dsr01/joint_states", self._on_joints, qos)

    def _on_joints(self, msg):
        if self.on:
            by_name = dict(zip(msg.name, msg.position))
            self.samples.append((time.monotonic(), [by_name[f"joint_{i}"] for i in range(1, 7)]))

    def take(self) -> list:
        out, self.samples = self.samples, []
        return out


def summary(samples: list, points: list) -> dict:
    """points: 지나가야 하는 손끝 점 [[x, y, z], ...]"""
    if len(samples) < 2:
        return {"error": f"관절값 표본이 {len(samples)}개뿐"}
    t0 = samples[0][0]
    path = [(round(t - t0, 3), *tip(q)) for t, q in samples]
    near = []
    for p in points:
        i = min(range(len(path)), key=lambda k: math.dist(path[k][1], p))
        near.append({"point": p, "closest_mm": round(math.dist(path[i][1], p), 1), "t": path[i][0], "index": i,
                     "tip": [round(v, 1) for v in path[i][1]], "tilt_deg": round(path[i][2], 1),
                     # 0.1초 평균 속도 (표본 하나의 간격은 고르지 않다)
                     "speed_mm_s": round(math.dist(path[min(i + 5, len(path) - 1)][1], path[max(i - 5, 0)][1])
                                         / max(path[min(i + 5, len(path) - 1)][0] - path[max(i - 5, 0)][0], 1e-9), 1)})
    out = {"samples": len(path), "seconds": path[-1][0], "rate_hz": round(len(path) / max(path[-1][0], 1e-9), 1),
           "near": near}
    if len(near) >= 2 and near[0]["index"] < near[-1]["index"]:
        a, b = near[0]["index"], near[-1]["index"]
        part = path[a:b + 1]
        z, tilt = [s[1][2] for s in part], [s[2] for s in part]
        v = [math.dist(q[1], p[1]) / (q[0] - p[0]) for p, q in zip(part, part[10:]) if q[0] > p[0]]  # 0.1초 평균

        def off_line(s):  # 지나가야 하는 점을 이은 꺾은선에서 떨어진 거리 (전체, 수평, 높이)
            best = None
            for p, q in zip(points, points[1:]):
                d = [q[i] - p[i] for i in range(3)]
                u = max(0, min(1, sum((s[i] - p[i]) * d[i] for i in range(3)) / sum(x * x for x in d)))
                c = [p[i] + u * d[i] for i in range(3)]
                if best is None or math.dist(s, c) < best[0]:
                    best = (math.dist(s, c), math.hypot(s[0] - c[0], s[1] - c[1]), s[2] - c[2])
            return best

        off = [off_line(s[1]) for s in part]
        out["between_first_and_last"] = {
            "seconds": round(part[-1][0] - part[0][0], 2), "z_min": round(min(z), 1), "z_max": round(max(z), 1),
            "tilt_max_deg": round(max(tilt), 1), "speed_min_mm_s": round(min(v), 1) if v else None,
            "speed_max_mm_s": round(max(v), 1) if v else None, "off_line_max_mm": round(max(o[0] for o in off), 1),
            "off_line_sideways_max_mm": round(max(o[1] for o in off), 1),
            "below_line_max_mm": round(-min(o[2] for o in off), 1), "above_line_max_mm": round(max(o[2] for o in off), 1)}
    out["path"] = [[s[0], *[round(v, 1) for v in s[1]], round(s[2], 2)] for s in path[::5]]  # 20 Hz 로 줄여 저장
    return out


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    args = sys.argv[1:]
    given = args[args.index("--code") + 1] if "--code" in args else None
    n = int(next((a for a in args if not a.startswith("-") and a != given), 3))
    task = NEW_TASKS[n - 1][0]
    link = SimLink()
    rec = Recorder(link)
    out = {"n": n, "task": task, "runs": []}
    targets = []
    try:
        if not link.wait_ready():
            print("제어PC 실행기가 보이지 않습니다.")
            return 1
        link.spin(2)
        if not link.virtual():
            print(f"가상 로봇이 아니거나 연결되지 않았습니다: {link.robot}. 시작하지 않습니다.")
            return 1
        # 계산 확인: 관찰 자세의 손끝을 컨트롤러 값(start_tip)과 비교
        lim = link.scene.get("limits", {})
        if lim.get("start_joint") and lim.get("start_tip"):
            mine, _ = tip([math.radians(v) for v in lim["start_joint"]])
            out["fk_check_mm"] = round(math.dist(mine, lim["start_tip"][:3]), 2)
            print(f"손끝 계산 확인: 내 계산 {[round(v, 1) for v in mine]}, 컨트롤러 {lim['start_tip'][:3]}, "
                  f"차이 {out['fk_check_mm']} mm", flush=True)
        for label in ["llm"] + (["moveb"] if "--moveb" in args else []):
            if why := make_state(link, NEW_START):
                print(f"[{label}] 시작 상태를 만들지 못함: {why}")
                continue
            if label == "llm" and given:
                code = open(given, encoding="utf-8").read()
                done = dry_run_doosan.analyze(dry_run_doosan.trace(code, link.scene), link.scene)
                r = {"status": "ok", "code": code, "so": generate_doosan.build_so(code), **done}
                targets = [json.loads(s[1])["fSourcePos"][:3] for s in r["steps"] if s[0] == "ikin"]
            elif label == "llm":
                r = generate_doosan.generate(task, DEFAULT_MODEL, link.scene)
                if r["status"] != "ok":
                    print(f"[{label}] 생성 {r['status']} {r.get('reason', '')}")
                    out["runs"].append({"label": label, "status": r["status"], "reason": r.get("reason")})
                    continue
                # 지나가야 하는 점: 모의 실행이 적은 ikin 의 목표 (손끝 x, y, z)
                targets = [json.loads(s[1])["fSourcePos"][:3] for s in r.get("steps", []) if s[0] == "ikin"]
            else:
                done = dry_run_doosan.analyze(dry_run_doosan.trace(MOVEB, link.scene), link.scene)  # 규칙에 걸리면 여기서 멈춘다
                r = {"status": "ok", "code": MOVEB, "so": generate_doosan.build_so(MOVEB), **done}
            rec.on = True
            sim = execute(link, r)
            rec.on = False
            samples = rec.take()
            s = summary(samples, targets)
            run = {"label": label, "code": r["code"], "steps": r.get("steps"), "sim": sim, "targets": targets, **s,
                   "joints": [[round(t - samples[0][0], 3), *[round(math.degrees(v), 3) for v in q]] for t, q in samples[::5]]}
            out["runs"].append(run)
            print(f"[{label}] {sim['stage']} {sim['seconds']}초 {sim.get('detail', '')}", flush=True)
            print(json.dumps({k: v for k, v in s.items() if k != "path"}, ensure_ascii=False, indent=1), flush=True)
    finally:
        if out["runs"]:
            path = HERE / "generated" / f"trace_sim_doosan_{datetime.now():%Y%m%d_%H%M%S}.json"
            path.write_text(json.dumps(out, ensure_ascii=False), encoding="utf-8")
            print(path)
        link.node.destroy_node()
    return 0


if __name__ == "__main__":
    sys.exit(main())
