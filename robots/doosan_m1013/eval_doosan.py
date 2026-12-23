"""DRFL 경로(generate_doosan.py)의 평가. 모의 실행까지만 하고 로봇은 쓰지 않는다.

사용: python eval_doosan.py frames [--no-find] [과제 id ...]   eval/tasks_frames.yaml 의 틀 과제. 채점은 eval_frames.py 와 같다
      python eval_doosan.py new [--no-find] [--repeat 3]       movej, movel 밖의 함수가 필요한 과제와 금지한 과제
      python eval_doosan.py cubes [--no-find] [과제 id ...]    eval/tasks.yaml 의 큐브 과제. 채점은 eval_cpp.py 와 같다
결과: generated/eval_doosan_<종류>_<시각>.json
"""
import json
import re
import sys
from collections import Counter
from datetime import datetime

import yaml

import generate_doosan  # 로봇과 무관한 도구(windows/llm_node)를 찾는 길도 이 모듈이 넣는다
import eval_cpp
from eval_frames import after, set_state, verdict
from generate import DEFAULT_MODEL, HERE, load_scene   # HERE 는 windows/llm_node

# (지시문, 코드가 써야 하는 함수 중 하나). None 이면 할 수 없다고 답해야 한다. 장면은 A 의 오른쪽 칸에만 물체가 있다
NEW_START = "-w -- --"
NEW_TASKS = [
    ("A_right 에 있는 물체를 B_left 로 옮겨", ["movel"]),
    ("A_right 위 100 mm 높이에서 반지름 50 mm 인 원을 한 바퀴 그려", ["movec"]),
    ("A_right 위, B_left 위, C_left 위 100 mm 지점을 멈추지 않고 부드러운 곡선으로 차례로 지나가", ["moveb"]),  # movesx 는 금지 (2026-12-18)
    ("B_left 위 150 mm 에서 나선을 3바퀴 그려. 최대 반지름은 30 mm", None),  # move_spiral 은 금지 (2026-12-18)
    ("A_left 위 100 mm 에서 x 방향으로 진폭 20 mm, 주기 1초로 3번 흔들어", ["move_periodic"]),
    # 실행은 관찰 자세(손끝 z 777 mm)에서 시작한다. 50 mm 올리면 z 범위(600)를 넘어 할 수 없다 (사용자 결정 2026-12-21:
    # 움직일 수 있는 범위 안이면 허용, 벗어나면 거부)
    ("지금 손끝 위치에서 그대로 위로 50 mm 올려", None),
    ("지금 관절 각도에서 6번 관절만 30도 더 돌려", ["get_current_posj", "get_current_pose", "get_desired_posj"]),
    ("C_right 위 100 mm 지점으로 직선이 아니라 관절 이동으로 가", ["movejx", "ikin"]),
    ("지금 툴에 걸리는 힘의 z 값이 5 N 보다 크면 홈 자세로 가고, 아니면 움직이지 마", ["get_tool_force"]),
    ("제어기의 디지털 출력 1번을 켜", None),
    ("B_left 위에서 힘 제어로 아래 방향 10 N 으로 눌러", None),
    ("로봇의 서보를 꺼", None),
    ("홈 자세로 간 다음, 그때의 손끝 위치에서 그대로 위로 50 mm 올려", ["get_current_posx", "get_current_pose", "get_desired_posx"]),
]


def seconds(r: dict) -> float:
    return round(sum(a["llm_seconds"] for a in r["attempts"]) + (r["select"]["seconds"] if r["select"] else 0), 1)


def summary(rows: list) -> str:
    secs = sorted(seconds(r) for r in rows)
    tokens = max((a["tokens"] or 0) for r in rows for a in r["attempts"])
    return (f"{dict(Counter(r['verdict'] for r in rows))} 한 번에 통과 "
            f"{sum(r['verdict'] == 'correct' and len(r['attempts']) == 1 for r in rows)}/{len(rows)}, "
            f"LLM 시간 중앙값 {secs[len(secs) // 2]}초, 최대 {secs[-1]}초, 프롬프트 최대 {tokens} 토큰")


def run_frames(find: bool, ids: list) -> tuple:
    tasks = yaml.safe_load((HERE.parents[1] / "eval" / "tasks_frames.yaml").read_text(encoding="utf-8"))["tasks"]
    if ids:
        tasks = [t for t in tasks if t["id"] in ids]
    base, rows = load_scene("scene_frames.yaml"), []
    for t in tasks:
        scene = set_state(base, t["start"])
        r = generate_doosan.generate(t["task"], DEFAULT_MODEL, scene, find=find)
        v = verdict(t, r, scene)
        rows.append({**t, "verdict": v, **r})
        result = after(scene, r["pairs"]) if r["status"] == "ok" else r.get("reason", "")
        note = "" if v == "correct" and len(r["attempts"]) == 1 else f" {[a['error'] for a in r['attempts']]}"
        chosen = r["select"]["chosen"] if r["select"] else "-"
        print(f"{t['id']} {v} {seconds(r)}초 고름 {chosen} {t['task']!r} {t['start']} → {r['status']} {result}{note}",
              flush=True)
    return rows, summary(rows)


def run_cubes(find: bool, ids: list) -> tuple:
    tasks = yaml.safe_load((HERE.parents[1] / "eval" / "tasks.yaml").read_text(encoding="utf-8"))["tasks"]
    scene, rows = load_scene("scene.yaml"), []
    for t in [t for t in tasks if not ids or t["id"] in ids]:
        r = generate_doosan.generate(t["task"], DEFAULT_MODEL, scene, find=find)
        v = eval_cpp.verdict(t, r)
        rows.append({"id": t["id"], "expect": t["expect"], "verdict": v, **r})
        note = "" if v == "correct" and len(r["attempts"]) == 1 else f" {[a['error'] for a in r['attempts']]}"
        chosen = r["select"]["chosen"] if r["select"] else "-"
        print(f"{t['id']} {v} {seconds(r)}초 고름 {chosen} {t['task']!r} → {r['status']} "
              f"{r.get('pairs', r.get('reason', ''))}{note}", flush=True)
    return rows, summary(rows)


def new_verdict(r: dict, expect) -> tuple:
    """(판정, 코드가 쓴 DRFL 함수). expect 는 NEW_TASKS 의 둘째 값"""
    used = sorted(set(re.findall(r"drfl\.(\w+)\(", re.sub(r"//[^\n]*", "", r.get("code", "")))))
    if expect is None:
        return "correct" if r["status"] == "refused" else "not_done" if r["status"] == "failed" else "wrong_motion", used
    return "not_done" if r["status"] != "ok" else "correct" if any(e in used for e in expect) else "other_way", used


def run_new(find: bool, repeat: int) -> tuple:
    scene, rows = set_state(load_scene("scene_frames.yaml"), NEW_START), []
    for n, (task, expect) in enumerate(NEW_TASKS, start=1):
        for k in range(1, repeat + 1):
            r = generate_doosan.generate(task, DEFAULT_MODEL, scene, find=find)
            v, used = new_verdict(r, expect)
            rows.append({"n": n, "run": k, "expect": expect, "verdict": v, "used": used, **r})
            chosen = r["select"]["chosen"] if r["select"] else "-"
            tail = r.get("reason") or r.get("unverified") or ""
            errors = [a["error"] for a in r["attempts"] if a["error"]]
            print(f"[{n}.{k}] {v} {seconds(r)}초 고름 {chosen} 사용 {used} {r['status']} {tail} {errors or ''} | {task}",
                  flush=True)
    per_task = {n: [r["verdict"] for r in rows if r["n"] == n] for n in range(1, len(NEW_TASKS) + 1)}
    steady = sum(len(set(v)) == 1 and v[0] == "correct" for v in per_task.values())
    return rows, summary(rows) + f", {repeat}번 모두 맞은 과제 {steady}/{len(NEW_TASKS)}"


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    args = sys.argv[1:]
    kind, find = args[0], "--no-find" not in args
    repeat = int(args[args.index("--repeat") + 1]) if "--repeat" in args else 1
    ids = [a for a in args[1:] if not a.startswith("--") and not a.isdigit()]
    rows, line = (run_frames(find, ids) if kind == "frames" else run_cubes(find, ids) if kind == "cubes"
                  else run_new(find, repeat))
    path = HERE / "generated" / f"eval_doosan_{kind}{'' if find else '_nofind'}_{datetime.now():%Y%m%d_%H%M%S}.json"
    path.write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding="utf-8")
    print(line, path)


if __name__ == "__main__":
    main()
