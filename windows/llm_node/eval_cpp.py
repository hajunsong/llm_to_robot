"""eval/tasks.yaml 과제를 C++ 생성 방식으로 풀고, 모의 실행에서 집어서 놓은 쌍으로 채점한다. 로봇은 쓰지 않는다.

사용: python eval_cpp.py [과제 id ...]   결과: generated/eval_<시각>.json
"""
import json
import sys
from collections import Counter
from datetime import datetime

import yaml

from generate import DEFAULT_MODEL, HERE, generate, load_scene


def verdict(task: dict, r: dict) -> str:
    done = r["status"] == "ok"
    if task["expect"] == "refuse":
        return "wrong_motion" if done else "correct"
    if not done:
        return "correct" if task.get("refuse_ok") else "not_done"
    want, got = [tuple(p) for p in task["expect"]], [tuple(p) for p in r["pairs"]]
    same = got == want if task.get("ordered") else Counter(got) == Counter(want)
    return "correct" if same else "wrong_motion"


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    data = yaml.safe_load((HERE.parents[1] / "eval" / "tasks.yaml").read_text(encoding="utf-8"))
    tasks = data["tasks"] if isinstance(data, dict) else data
    if sys.argv[1:]:
        tasks = [t for t in tasks if t["id"] in sys.argv[1:]]
    scene, rows = load_scene("scene.yaml"), []
    for t in tasks:
        r = generate(t["task"], DEFAULT_MODEL, scene)
        v = verdict(t, r)
        rows.append({"id": t["id"], "verdict": v, "expect": t["expect"], **r})
        secs = sum(a["llm_seconds"] for a in r["attempts"])
        note = "" if v == "correct" and len(r["attempts"]) == 1 else (
            f" {t['task']!r} → {r['status']} {r.get('pairs', r.get('reason', ''))} {[a['error'] for a in r['attempts']]}")
        print(f"{t['id']} {v} 시도 {len(r['attempts'])} {secs:.1f}초{note}", flush=True)
    path = HERE / "generated" / f"eval_{datetime.now():%Y%m%d_%H%M%S}.json"
    path.parent.mkdir(exist_ok=True)
    path.write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding="utf-8")
    secs = sorted(sum(a["llm_seconds"] for a in r["attempts"]) for r in rows)
    print(dict(Counter(r["verdict"] for r in rows)), f"LLM 시간 중앙값 {secs[len(secs) // 2]}초, 최대 {secs[-1]}초", path)


if __name__ == "__main__":
    main()
