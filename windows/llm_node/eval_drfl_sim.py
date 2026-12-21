"""DRFL 경로의 4단계 평가: 생성한 so 를 심PC 실행기(가상 로봇)에서 실행하고, 끝난 뒤 카메라로 본 칸의 상태로 채점한다.

심PC 에 시뮬레이션, 인식 Node, 실행기가 틀 장면으로 떠 있어야 한다. 가상 로봇이 아니면 시작하지 않는다.
과제마다 시작 상태를 심PC 의 시험 Node(linux/motion_runner/tests/set_slots.py --listen)에 /test/set_slots 로 청해 만든다.
코드는 모의 좌표(scene_frames.yaml)가 아니라 심PC 가 보낸 /motion/scene 으로 생성한다.

사용 (pixi_ws 에서): pixi run .\\ros2env.bat python ..\\windows\\llm_node\\eval_drfl_sim.py frames [--no-find] [과제 id ...]
                     pixi run .\\ros2env.bat python ..\\windows\\llm_node\\eval_drfl_sim.py new [--no-find] [과제 번호 ...]
                     pixi run .\\ros2env.bat python ..\\windows\\llm_node\\eval_drfl_sim.py cubes [--no-find] [과제 id ...]
큐브 장면(cubes)은 심PC 가 큐브 장면으로 떠 있어야 한다. 과제마다 /motion/reset 으로 물체를 무작위 자리에 놓고,
끝난 뒤 옮기라고 한 큐브가 그 홀의 자리에 있는지(수평 20 mm 안)로 채점한다.
결과: generated/eval_drfl_sim_<종류>_<시각>.json
판정: correct       끝난 뒤의 칸이 과제의 end 와 같음 (거부 과제는 거부함)
      wrong_result  실행은 done 인데 칸이 다름
      done_unchecked  물체를 옮기지 않는 새 함수 과제가 done 으로 끝나고 물체는 제자리. 경로는 확인하지 않음
      run_failed    실행기가 failed 등으로 끝남 (sim.detail 에 이유)
      not_done, wrong_motion, other_way  생성 단계의 판정 (eval_drfl.py 와 같음). wrong_motion 은 실행하지 않는다
      no_start      시작 상태를 만들지 못함
      skipped       시뮬레이션에 없는 시작 상태 (같은 색 물체 둘, 안 보이는 틀)
"""
import json
import sys
import time
from collections import Counter
from datetime import datetime

import yaml
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

import cross_build
import drfl_generate
import eval_cpp
import frames
from eval_drfl import NEW_START, NEW_TASKS, new_verdict, seconds
from eval_frames import LETTERS, after, same_state
from generate import DEFAULT_MODEL, HERE
from llm_node import ACCEPT_TIMEOUT, FINAL, RUN_TIMEOUT, Link

NEW_END = {1: "-- w- --"}  # 새 함수 과제 가운데 물체를 옮기는 것의 끝 상태. 나머지는 물체가 그대로여야 한다
SETTLE = 5                 # done 뒤 장면을 읽기 전에 기다리는 시간 [s]. 새 장면은 done 보다 늦게 나올 수 있다
STATE_TOPIC = "/test/set_slots"  # 보냄 {"id", "state": "bw -- --"}, 회신은 /test/set_slots_done {"id", "ok", "detail"}


class SimLink(Link):
    def __init__(self):
        self.robot, self.scene_count, self.observe, self.state_done = None, 0, None, []
        super().__init__()
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(String, "/motion/robot", self._on_robot, qos)
        self.node.create_subscription(String, "/motion/observe", self._on_observe, latched)
        self.node.create_subscription(String, STATE_TOPIC + "_done", lambda m: self.state_done.append(json.loads(m.data)), qos)
        self.state = self.node.create_publisher(String, STATE_TOPIC, qos)
        self.move = self.node.create_publisher(String, "/motion/move_joint", qos)
        self.reset = self.node.create_publisher(String, "/motion/reset", qos)

    def _on_robot(self, msg):
        self.robot = json.loads(msg.data)

    def _on_observe(self, msg):
        self.observe = json.loads(msg.data).get("joints")

    def wait_idle(self, seconds=30) -> bool:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.spin(0.2)
            if self.robot and self.robot.get("state") == "idle":
                return True
        return False

    def set_state(self, text: str) -> tuple:
        """심PC 의 시험 Node(tests/set_slots.py --listen)에 칸의 상태를 만들어 달라고 한다. (됐는지, 설명)"""
        rid = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.state.publish(String(data=json.dumps({"id": rid, "state": text})))
        end = time.monotonic() + 25  # 시험 Node 는 15초 안에 답한다
        while time.monotonic() < end:
            self.spin(0.1)
            while self.state_done:
                d = self.state_done.pop(0)
                if d.get("id") == rid:
                    return bool(d.get("ok")), d.get("detail", "")
        return False, "회신 없음"

    def _on_scene(self, msg):
        super()._on_scene(msg)
        self.scene_count += 1

    def call(self, publisher, **body) -> dict:
        """요청을 보내고 끝날 때까지 기다린다. stage 는 done / failed / busy / no_reply"""
        rid = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        publisher.publish(String(data=json.dumps({"id": rid, **body})))
        start, accepted = time.monotonic(), False
        while True:
            self.spin()
            waited = round(time.monotonic() - start, 1)
            while self.status:
                s = self.status.pop(0)
                if s.get("id") != rid:
                    continue
                if s["stage"] in FINAL:
                    return {"stage": s["stage"], "detail": s.get("detail", ""), "seconds": waited}
                accepted = True
            if not accepted and waited > ACCEPT_TIMEOUT:
                return {"stage": "no_reply", "detail": f"{ACCEPT_TIMEOUT}초 동안 응답이 없음", "seconds": waited}
            if waited > RUN_TIMEOUT:
                self.stop.publish(String(data=json.dumps({"id": rid})))
                self.spin(1)
                return {"stage": "no_reply", "detail": f"{RUN_TIMEOUT}초 안에 끝나지 않아 정지를 보냄", "seconds": waited}

    def virtual(self) -> bool:
        return bool(self.robot and self.robot.get("virtual") and self.robot.get("connected"))


def state_text(scene: dict) -> str:
    """장면 → "bw -- --". 안 보이는 틀은 ??, 색을 모르는 물체는 ?"""
    back = {v: k for k, v in LETTERS.items()}
    return " ".join("".join(back.get(scene["frames"][n]["slots"][side], "?") for side in ("left", "right"))
                    if n in scene["frames"] else "??" for n in "ABC")


def makeable(text: str) -> bool:
    return "?" not in text and text.count("b") <= 1 and text.count("w") <= 1


def make_state(link: SimLink, text: str) -> str:
    """장면을 text 상태로 만든다. 못 하면 이유를 돌려준다."""
    if not link.wait_idle():
        return f"실행기가 쉬는 중이 아님: {link.robot}"
    if not link.state.get_subscription_count():
        return f"{STATE_TOPIC} 을 받는 Node 가 없음 (심PC 에서 tests/set_slots.py --listen)"
    ok, detail = link.set_state(text)
    if not ok and link.virtual() and link.observe:
        # 앞의 so 가 실패하면 팔이 그 자리에 남아 카메라가 테이블을 못 본다. 관찰 자세로 보낸 뒤 다시 한다
        moved = link.call(link.move, joints=link.observe, speed=30)
        link.wait_idle()
        ok, detail = link.set_state(text)
        detail += f" (관찰 자세로 이동 {moved['stage']} {moved['detail']})"
    link.spin(1)
    if not ok:
        return f"상태 만들기 실패: {detail}"
    return "" if state_text(link.scene) == text else f"만든 뒤의 상태가 {state_text(link.scene)}"


def positions(scene: dict) -> dict:
    """큐브 장면: 이름 → [x, y, z]"""
    return {**scene["objects"], **scene["places"]}


def execute(link: SimLink, r: dict, read=None) -> dict:
    """생성 결과의 so 를 실행하고, 끝난 뒤의 장면을 read 로 읽어 end 에 넣어 돌려준다 (기본은 틀 장면의 칸 상태)."""
    read = read or state_text
    if not link.virtual():
        return {"stage": "not_sent", "detail": f"가상 로봇이 아니거나 연결되지 않음: {link.robot}", "seconds": 0, "end": None}
    count = link.scene_count
    sim = link.call(link.request, so=cross_build.encode(r["so"]), **({"expect": r["expect"]} if r.get("expect") else {}))
    end = time.monotonic() + 30
    while time.monotonic() < end and not (link.robot and link.robot.get("state") == "idle"):
        link.spin(0.2)
    link.spin(SETTLE)
    # 실행기는 done 전에 관찰 자세로 돌아가 다시 재고, 장면이 바뀌었을 때만 /motion/scene 을 새로 낸다.
    # 그래서 done 뒤의 장면은 새로 오지 않았어도 지금 상태다. 실패하거나 멈춘 뒤의 장면은 예전 값이라 쓰지 않는다
    return {**sim, "end": read(link.scene) if sim["stage"] == "done" else None,
            "scene_changed": link.scene_count > count}


def run_frames(link: SimLink, find: bool, ids: list) -> list:
    tasks = yaml.safe_load((HERE.parents[1] / "eval" / "tasks_frames.yaml").read_text(encoding="utf-8"))["tasks"]
    rows = []
    for t in [t for t in tasks if not ids or t["id"] in ids]:
        row = {**t, "verdict": "skipped"}
        rows.append(row)
        why = "시뮬레이션에 없는 시작 상태" if not makeable(t["start"]) else make_state(link, t["start"])
        if why:
            row.update(verdict=row["verdict"] if not makeable(t["start"]) else "no_start", why=why)
            print(f"{t['id']} {row['verdict']} {why}", flush=True)
            continue
        scene = link.scene
        r = drfl_generate.generate(t["task"], DEFAULT_MODEL, scene, find=find)
        row.update(r, llm_seconds=seconds(r))
        if r["status"] != "ok":
            row["verdict"] = "correct" if r["status"] == "refused" and t["end"] == "refuse" else "not_done"
        elif t["end"] == "refuse":
            row["verdict"] = "wrong_motion"
        else:
            sim = row["sim"] = execute(link, r)
            row["dry_run_end"] = after(scene, r["pairs"])
            row["verdict"] = ("run_failed" if sim["stage"] != "done" or sim["end"] is None
                              else "correct" if same_state(sim["end"], t["end"]) else "wrong_result")
        sim = row.get("sim", {})
        print(f"{t['id']} {row['verdict']} LLM {row['llm_seconds']}초 시도 {len(r['attempts'])} {t['task']!r} {t['start']} → "
              f"{r['status']} {r.get('reason', '')} {sim.get('stage', '')} {sim.get('seconds', '')}초 끝 {sim.get('end')} "
              f"(모의 실행 {row.get('dry_run_end')}) {sim.get('detail', '')}", flush=True)
    return rows


def run_cubes(link: SimLink, find: bool, ids: list) -> list:
    tasks = yaml.safe_load((HERE.parents[1] / "eval" / "tasks.yaml").read_text(encoding="utf-8"))["tasks"]
    rows = []
    for t in [t for t in tasks if not ids or t["id"] in ids]:
        row = {"id": t["id"], "task": t["task"], "expect": t["expect"], "verdict": "no_start"}
        rows.append(row)
        reset = link.call(link.reset) if link.wait_idle() else {"stage": "busy", "detail": str(link.robot)}
        link.spin(1)
        if reset["stage"] != "done":
            row["why"] = f"리셋 {reset['stage']}: {reset['detail']}"
            print(f"{t['id']} no_start {row['why']}", flush=True)
            continue
        scene = link.scene
        before = positions(scene)
        r = drfl_generate.generate(t["task"], DEFAULT_MODEL, scene, find=find)
        row.update(r, llm_seconds=seconds(r), verdict=eval_cpp.verdict(t, r), generated=eval_cpp.verdict(t, r), before=before)
        if r["status"] == "ok" and row["verdict"] == "correct":  # 다른 물체를 옮기는 코드는 실행하지 않는다
            sim = row["sim"] = execute(link, r, positions)
            now = sim["end"] or {}
            def in_hole(c, h):
                return c in now and h in now and max(abs(now[c][k] - now[h][k]) for k in (0, 1)) < 20

            # 한 홀에 큐브를 둘 넣으면 아래 큐브는 가려져 장면에서 사라진다. 같은 홀에 다른 큐브가 보이면 "hidden" 으로 적고
            # 틀렸다고 하지 않는다 (들어갔는지는 알 수 없다)
            inside = {f"{c}>{h}": True if in_hole(c, h) else "hidden" if c not in now and any(
                          in_hole(c2, h) for c2, h2 in t["expect"] if h2 == h and c2 != c) else False
                      for c, h in t["expect"]}
            moved = [c for c in scene["objects"] if c not in [p[0] for p in t["expect"]]
                     and (c not in now or max(abs(now[c][k] - before[c][k]) for k in (0, 1)) > 5)]
            row.update(inside=inside, others_moved=moved)
            row["verdict"] = ("run_failed" if sim["stage"] != "done"
                              else "correct" if all(inside.values()) and not moved else "wrong_result")
        sim = row.get("sim", {})
        print(f"{t['id']} {row['verdict']} (생성 {row['generated']}) LLM {row['llm_seconds']}초 시도 {len(r['attempts'])} "
              f"{t['task']!r} → {r['status']} {r.get('pairs', r.get('reason', ''))} {sim.get('stage', '')} "
              f"{sim.get('seconds', '')}초 {row.get('inside', '')} {row.get('others_moved') or ''} {sim.get('detail', '')}", flush=True)
    return rows


def run_new(link: SimLink, find: bool, numbers: list) -> list:
    rows = []
    for n, (task, expect) in enumerate(NEW_TASKS, start=1):
        if numbers and n not in numbers:
            continue
        row = {"n": n, "task": task, "expect": expect, "verdict": "no_start"}
        rows.append(row)
        if why := make_state(link, NEW_START):
            row["why"] = why
            print(f"[{n}] no_start {why}", flush=True)
            continue
        r = drfl_generate.generate(task, DEFAULT_MODEL, link.scene, find=find)
        v, used = new_verdict(r, expect)
        row.update(r, llm_seconds=seconds(r), verdict=v, used=used, generated=v)
        if r["status"] == "ok" and expect is not None:  # 거부해야 하는데 코드를 낸 것은 실행하지 않는다
            sim = row["sim"] = execute(link, r)
            want = NEW_END.get(n, NEW_START)
            if sim["stage"] != "done" or sim["end"] is None:
                row["verdict"] = "run_failed"
            elif not same_state(sim["end"], want):
                row["verdict"] = "wrong_result"
            elif n not in NEW_END:
                row["verdict"] = "done_unchecked"  # 물체를 옮기지 않는 과제. 경로가 지시대로였는지는 칸의 상태로 알 수 없다
        sim = row.get("sim", {})
        print(f"[{n}] {row['verdict']} (생성 {v}) LLM {row['llm_seconds']}초 사용 {used} {r['status']} "
              f"{r.get('reason') or r.get('unverified') or ''} {sim.get('stage', '')} {sim.get('seconds', '')}초 "
              f"끝 {sim.get('end')} {sim.get('detail', '')} | {task}", flush=True)
    return rows


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    args = sys.argv[1:]
    kind, find = args[0], "--no-find" not in args
    picked = [a for a in args[1:] if not a.startswith("-")]
    link = SimLink()
    rows = []
    try:
        if not link.wait_ready():
            print("심PC 실행기가 보이지 않습니다.")
            return 1
        link.spin(2)
        if not link.virtual():
            print(f"가상 로봇이 아니거나 연결되지 않았습니다: {link.robot}. 시작하지 않습니다.")
            return 1
        if frames.is_frames(link.scene) == (kind == "cubes"):
            print("심PC 의 장면이 이 평가와 맞지 않습니다 (cubes 는 큐브 장면, 나머지는 틀 장면).")
            return 1
        print(f"가상 로봇 {link.robot}, 지금 상태 "
              f"{positions(link.scene) if kind == 'cubes' else state_text(link.scene)}", flush=True)
        rows = (run_frames(link, find, picked) if kind == "frames" else run_cubes(link, find, picked) if kind == "cubes"
                else run_new(link, find, [int(a) for a in picked]))
    except KeyboardInterrupt:
        link.stop.publish(String(data=json.dumps({"id": "eval_drfl_sim_stop"})))
        link.spin(1)
        print("정지를 보내고 끝냅니다", flush=True)
    finally:
        if rows:
            path = HERE / "generated" / f"eval_drfl_sim_{kind}{'' if find else '_nofind'}_{datetime.now():%Y%m%d_%H%M%S}.json"
            path.write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding="utf-8")
            ran = [r["sim"]["seconds"] for r in rows if "sim" in r]
            print(dict(Counter(r["verdict"] for r in rows)), f"실행 {len(ran)}개, 실행 시간 합 {round(sum(ran))}초", path)
        link.node.destroy_node()
    return 0


if __name__ == "__main__":
    sys.exit(main())
