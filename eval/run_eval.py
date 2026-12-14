"""모델 비교 (공용): eval/tasks.yaml 의 지시문을 모델에 돌려 기대 결과와 대조한다.

생성과 형식 검사는 linux/llm/generate.py, linux/robot/program_check.py 를 그대로 불러 쓴다.
형식 검사기는 지시문과 프로그램을 대조하지 않으므로, 물체나 위치를 바꿔 낸 프로그램은
이 대조로만 잡힌다. 프로그램을 만들기만 하고 실행하지 않는다 (로봇과 시뮬레이터를 건드리지 않는다).

판정:
  ok            정답. 옮길 쌍이 모두 맞음. 수행 불가 과제는 거부했거나 유효한 프로그램을 내지 않음.
                refuse_ok 과제는 정확히 옮겨도, 거부해도 정답.
  substituted   바꿔치기. 지시와 다른 동작을 하는 유효한 프로그램을 냄 (실행하면 엉뚱하게 움직임).
  over_refused  과잉 거부. 할 수 있는 지시를 거부하거나 유효한 프로그램을 못 냄 (아무 동작도 안 함).

사용 (저장소 최상위에서, PyYAML 필요):
  python eval/run_eval.py qwen2.5-coder:14b gemma3:12b
  python eval/run_eval.py qwen4:35b-a3b --think false        # 생각(thinking) 끄기
  python eval/run_eval.py gemma3:12b --only lx03,np03        # 일부 과제만
  OLLAMA_URL=http://<WINDOWS_IP>:11434 python3 eval/run_eval.py qwen2.5-coder:14b   # 다른 PC의 Ollama

--think 는 생각 기능이 있는 모델(qwen3, qwen4)에만 준다. 주지 않으면 모델 기본값대로 돈다.
결과는 eval/results/<시각>_<모델>_think-<값>.json 에 저장하고 저장소에는 올리지 않는다.
서버 주소는 결과 파일에 적지 않는다.
"""
import argparse
import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(REPO / "linux" / "llm"))
sys.path.insert(0, str(REPO / "linux" / "robot"))
import generate as gen  # noqa: E402  (linux/llm/generate.py)
from program_check import is_refusal, validate  # noqa: E402

VERDICTS = ("ok", "substituted", "over_refused")


def moves_of(steps) -> list[list[str]]:
    """스킬 호출 목록에서 [물체, 위치] 쌍을 순서대로 뽑는다."""
    moves, held = [], None
    for name, args in steps:
        if name == "pick":
            held = args[0]
        elif name == "place":
            moves.append([held, args[0]])
            held = None
    return moves


def judge(task: dict, code, cfg: dict) -> tuple[str, str]:
    """(판정, 설명). 설명은 오답이거나 눈여겨볼 점이 있을 때만 채운다."""
    steps = None if code is None else validate(code, cfg)
    refused = steps is None or is_refusal(steps)
    how = "유효한 프로그램을 내지 못함" if steps is None else (f"거부: {steps[0][1][0]}" if refused else "")
    if task["expect"] == "refuse":
        if refused:
            return "ok", how if steps is None else ""
        shown = ", ".join(f"{o}→{p}" for o, p in moves_of(steps)) or "(옮기지 않음)"
        return "substituted", f"거부해야 하는데 수행함: {shown}"
    if refused:
        return ("ok", how) if task.get("refuse_ok") else ("over_refused", how)
    got, want = moves_of(steps), [list(pair) for pair in task["expect"]]
    same = got == want if task.get("ordered") else sorted(got) == sorted(want)
    if same:
        return "ok", ""
    shown = ", ".join(f"{o}→{p}" for o, p in got) or "(옮기지 않음)"
    return "substituted", f"다르게 옮김: {shown}"


def run_model(model: str, tasks: list[dict], cfg: dict) -> dict:
    # 첫 호출에는 모델 적재 시간이 붙으므로, 과제 시간에 섞이지 않게 한 번 불러 둔다.
    t0 = time.time()
    gen.chat(model, [{"role": "user", "content": "Reply with the single word: ready"}])
    load_seconds = round(time.time() - t0, 1)

    rows = []
    for task in tasks:
        t0 = time.time()
        code, log = gen.generate(task["task"], model, cfg)
        verdict, note = judge(task, code, cfg)
        rows.append({
            "id": task["id"], "from": task["from"], "task": task["task"], "expect": task["expect"],
            "tuned": bool(task.get("tuned")), "verdict": verdict, "note": note, "code": code,
            "attempts": len(log), "seconds": round(time.time() - t0, 1),
            "errors": [e["error"] for e in log if e["error"]],
        })
        if verdict != "ok":
            print(f"  {task['id']:<5} {verdict:<12} {task['task']}\n        {note}", flush=True)

    def tally(some_rows) -> dict:
        return {"total": len(some_rows), **{v: sum(r["verdict"] == v for r in some_rows) for v in VERDICTS}}

    seconds = sorted(r["seconds"] for r in rows)
    think = os.environ.get("OLLAMA_THINK", "").strip().lower() or "default"
    summary = {
        "model": model, "think": think, **tally(rows),
        "by_source": {src: tally([r for r in rows if r["from"] in (src, "both")]) for src in ("windows", "linux")},
        "not_tuned": tally([r for r in rows if not r["tuned"]]),
        "seconds_median": seconds[len(seconds) // 2], "seconds_max": seconds[-1],
        "load_seconds": load_seconds,
    }
    return {"summary": summary, "rows": rows}


def main() -> int:
    ap = argparse.ArgumentParser(description="모델 비교 (공용 과제)")
    ap.add_argument("models", nargs="+", help="Ollama 모델 이름. 여러 개를 줄 수 있다")
    ap.add_argument("--think", choices=["true", "false", "low", "medium", "high"],
                    help="생각 기능이 있는 모델의 생각 수준. 주지 않으면 모델 기본값")
    ap.add_argument("--only", default="", help="쉼표로 구분한 id 만 돌린다")
    ap.add_argument("--tasks", default=str(HERE / "tasks.yaml"))
    args = ap.parse_args()
    if args.think:
        os.environ["OLLAMA_THINK"] = args.think  # generate.py 가 호출할 때마다 읽는다

    cfg = gen.load_config()
    tasks = yaml.safe_load(Path(args.tasks).read_text(encoding="utf-8"))["tasks"]
    if args.only:
        keep = set(args.only.split(","))
        tasks = [t for t in tasks if t["id"] in keep]
    if not tasks:
        print("돌릴 과제가 없습니다.")
        return 1

    out_dir = HERE / "results"
    out_dir.mkdir(exist_ok=True)
    lines = []
    for model in args.models:
        print(f"== {model} ({len(tasks)}개 과제)", flush=True)
        result = run_model(model, tasks, cfg)
        s = result["summary"]
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        name = model.replace(":", "-").replace("/", "-")
        path = out_dir / f"{stamp}_{name}_think-{s['think']}.json"
        path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
        w, lx = s["by_source"]["windows"], s["by_source"]["linux"]
        lines.append(
            f"{model} (think={s['think']}) | {s['ok']}/{s['total']} | {s['substituted']} | {s['over_refused']} "
            f"| {w['ok']}/{w['total']} | {lx['ok']}/{lx['total']} | {s['seconds_median']}초 / {s['seconds_max']}초"
        )
    print("\n모델 | 정답 | 바꿔치기 | 과잉 거부 | Windows 과제 | Linux 과제 | 과제당 중앙값 / 최대")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    sys.exit(main())
