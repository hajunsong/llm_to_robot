"""eval/tasks_frames.yaml 과제(틀 A·B·C)를 풀고, 모의 실행이 끝난 뒤의 칸 상태로 채점한다. 로봇은 쓰지 않는다.

사용: python eval_frames.py [과제 id ...]   결과: generated/eval_frames_<시각>.json
"""
import json
import sys
from collections import Counter
from datetime import datetime

import yaml

import frames
from generate import DEFAULT_MODEL, HERE, generate, load_scene

LETTERS = {"b": "blue", "w": "white", "-": None}


def set_state(scene: dict, text: str) -> dict:
    """ "bw -- ??" → 그 상태의 장면. ?? 는 마커가 안 보여 쓸 수 없는 틀."""
    scene = {**scene, "frames": dict(scene["frames"]), "places": dict(scene["places"]), "missing": {}}
    for name, state in zip("ABC", text.split()):
        if state == "??":
            del scene["frames"][name]
            scene["missing"][name] = "마커 2개만 보임"
            scene["places"] = {s: p for s, p in scene["places"].items() if not s.startswith(name)}
        else:
            scene["frames"][name] = {**scene["frames"][name],
                                     "slots": {"left": LETTERS[state[0]], "right": LETTERS[state[1]]}}
    return scene


def after(scene: dict, pairs) -> str:
    state = frames.slots(scene)
    for a, b in pairs:
        state[b], state[a] = state[a], None
    back = {v: k for k, v in LETTERS.items()}
    return " ".join("".join(back[state[f"{n}_{side}"]] for side in ("left", "right")) if n in scene["frames"] else "??"
                    for n in "ABC")


def same_state(got: str, want: str) -> bool:
    """한 틀에 물체가 둘이면 왼쪽과 오른쪽이 바뀌어도 같은 것으로 본다."""
    return all(g == w or ("-" not in w and sorted(g) == sorted(w)) for g, w in zip(got.split(), want.split()))


def verdict(task: dict, r: dict, scene: dict) -> str:
    if r["status"] != "ok":
        return "correct" if r["status"] == "refused" and task["end"] == "refuse" else "not_done"
    if task["end"] == "refuse":
        return "wrong_motion"
    return "correct" if same_state(after(scene, r["pairs"]), task["end"]) else "wrong_motion"


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    tasks = yaml.safe_load((HERE.parents[1] / "eval" / "tasks_frames.yaml").read_text(encoding="utf-8"))["tasks"]
    if sys.argv[1:]:
        tasks = [t for t in tasks if t["id"] in sys.argv[1:]]
    base, rows = load_scene("scene_frames.yaml"), []
    for t in tasks:
        scene = set_state(base, t["start"])
        r = generate(t["task"], DEFAULT_MODEL, scene)
        v = verdict(t, r, scene)
        rows.append({**t, "verdict": v, **r})
        secs = sum(a["llm_seconds"] for a in r["attempts"])
        result = after(scene, r["pairs"]) if r["status"] == "ok" else r.get("reason", "")
        note = "" if v == "correct" and len(r["attempts"]) == 1 else f" {[a['error'] for a in r['attempts']]}"
        print(f"{t['id']} {v} {secs:.1f}초 {t['task']!r} {t['start']} → {r['status']} {result}{note}", flush=True)
    path = HERE / "generated" / f"eval_frames_{datetime.now():%Y%m%d_%H%M%S}.json"
    path.parent.mkdir(exist_ok=True)
    path.write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding="utf-8")
    secs = sorted(sum(a["llm_seconds"] for a in r["attempts"]) for r in rows)
    print(dict(Counter(r["verdict"] for r in rows)), f"LLM 시간 중앙값 {secs[len(secs) // 2]}초, 최대 {secs[-1]}초", path)


if __name__ == "__main__":
    main()
