"""모델 비교: eval/tasks.yaml 의 지시문을 llm/generate.py 로 돌려 기대 결과와 비교한다.

사용 (linux/ 폴더에서):
  python3 eval/run_eval.py qwen2.5-coder:14b gemma3:12b
  OLLAMA_URL=http://<WINDOWS_IP>:11434 python3 eval/run_eval.py qwen2.5-coder:14b

오답은 두 가지로 나눈다.
  바꿔치기: 지시와 다른 동작을 하는 유효한 프로그램을 냄 (실행하면 엉뚱한 물체를 옮김)
  과잉 거부: 할 수 있는 지시를 거부하거나 유효한 프로그램을 못 냄 (아무 동작도 안 함)
결과는 eval/results/<시각>_<모델>.json 에 저장한다.
"""
import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "llm"))
import generate as g  # noqa: E402
from program_check import is_refusal, validate  # noqa: E402


def judge(expect, ordered, code, cfg) -> str:
    """'ok', 'substituted'(바꿔치기), 'over_refused'(과잉 거부) 가운데 하나."""
    refused = code is None or is_refusal(validate(code, cfg))
    if expect == "refuse":
        return "ok" if refused else "substituted"
    if refused:
        return "over_refused"
    got, held = [], None
    for name, args in validate(code, cfg):
        if name == "pick":
            held = args[0]
        elif name == "place":
            got.append([held, args[0]])
    same = got == expect if ordered else sorted(got) == sorted(expect)
    return "ok" if same else "substituted"


def main():
    models = sys.argv[1:]
    if not models:
        sys.exit(__doc__)
    cfg = g.load_config()
    tasks = yaml.safe_load((Path(__file__).parent / "tasks.yaml").read_text(encoding="utf-8"))["tasks"]
    out_dir = Path(__file__).parent / "results"
    out_dir.mkdir(exist_ok=True)
    for model in models:
        rows, count = [], {"ok": 0, "substituted": 0, "over_refused": 0}
        for t in tasks:
            t0 = time.time()
            code, log = g.generate(t["task"], model, cfg)
            verdict = judge(t["expect"], t.get("ordered", False), code, cfg)
            count[verdict] += 1
            rows.append({"task": t["task"], "expect": t["expect"], "tuned": t.get("tuned", False),
                         "verdict": verdict, "code": code, "attempts": len(log),
                         "seconds": round(time.time() - t0, 1),
                         "errors": [e["error"] for e in log if e["error"]]})
            if verdict != "ok":
                print(f"[{model}] {verdict}: {t['task']}\n    -> {code!r}", flush=True)
        new = [r for r in rows if not r["tuned"]]
        secs = sorted(r["seconds"] for r in rows[1:])  # 첫 호출은 모델 적재 포함
        think = os.environ.get("OLLAMA_THINK", "").strip().lower() or "default"
        summary = {"model": model, "think": think, "url": g.OLLAMA_URL, "total": len(rows), **count,
                   "new_total": len(new), "new_ok": sum(r["verdict"] == "ok" for r in new),
                   "seconds_median": secs[len(secs) // 2], "seconds_max": secs[-1]}
        print(f"== {model} (think={think}): 정답 {count['ok']}/{len(rows)} (새 과제 {summary['new_ok']}/{len(new)}), "
              f"바꿔치기 {count['substituted']}, 과잉 거부 {count['over_refused']}, "
              f"과제당 중앙값 {summary['seconds_median']}초, 최대 {summary['seconds_max']}초", flush=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        name = model.replace(":", "-").replace("/", "-")
        (out_dir / f"{stamp}_{name}_think-{think}.json").write_text(
            json.dumps({"summary": summary, "rows": rows}, ensure_ascii=False, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
