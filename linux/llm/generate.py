"""지시문 → 스킬 프로그램 생성 (방식 A, 로컬 Ollama).

reference/프롬프트/250207_llama_ramen.py 의 프롬프트 구조(허용 동작 + 물체 목록 + 예시)를
그대로 쓰고, 물체/위치 이름은 config/objects.yaml 에서 넣는다. 생성 결과는
robot/program_check.py 로 검사하고, 실패하면 오류를 돌려주며 다시 생성한다.
단, 없는 물체/위치 이름을 쓴 경우는 다시 생성하지 않고 바로 실패로 끝낸다
(재생성하면 모델이 지시와 다른 물체로 바꿔 내기 때문). 수행할 수 없는 지시는
모델이 cannot_do("이유") 한 줄로 답하고, 이때는 프로그램 파일을 만들지 않는다.
결과는 generated/ 에 저장만 하고 실행하지 않는다 (실행: robot/run_program.py).

사용:
  python3 llm/generate.py "pick red cube, place blue hole"
  python3 llm/generate.py "..." --model gemma3:12b
  OLLAMA_URL=http://<WINDOWS_IP>:11434 python3 llm/generate.py "..."   # 다른 PC의 Ollama 사용
  OLLAMA_THINK=false python3 llm/generate.py "..." --model qwen4:35b-a3b   # 생각(thinking) 끄기

OLLAMA_THINK 를 주지 않으면 think 값을 보내지 않아 모델 기본값대로 돈다 (qwen3, qwen4 는 생각이 켜짐).
값은 true / false / low / medium / high. 생각을 지원하지 않는 모델에 주면 Ollama 가 오류를 낸다.
"""
import argparse
import json
import os
import re
import sys
import time
import urllib.request
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "robot"))
from program_check import UnknownNameError, is_refusal, validate  # noqa: E402

import yaml  # noqa: E402

OLLAMA_URL = os.environ.get("OLLAMA_URL", "http://localhost:11434").rstrip("/") + "/api/chat"
DEFAULT_MODEL = "qwen2.5-coder:14b"
MAX_ATTEMPTS = 3


def _think_option():
    v = os.environ.get("OLLAMA_THINK", "").strip().lower()
    if not v:
        return None
    if v in ("true", "false"):
        return v == "true"
    if v in ("low", "medium", "high"):
        return v
    raise SystemExit(f"OLLAMA_THINK 값이 잘못됐습니다: {v!r} (true / false / low / medium / high)")

PROMPT = """You are assisting a robot arm with a parallel gripper to manipulate objects on a table.

The robot can only perform the following actions:
move_home()               # move to the home pose
pick(object_name)         # pick up an object from above (only one object at a time)
place(place_name)         # put the held object at a place
cannot_do(reason)         # report that the task cannot be done; must be the only line

The available objects are:
{objects}

The available places are:
{places}

When given a task, give me a program that uses only these actions to accomplish the task.
Write one action per line as a Python function call with string arguments.
Do not write anything else: no imports, variables, loops, comments or explanations.

The task may be written in any language and usually describes objects and places in plain words.
Map each description to the listed name with the same meaning (for example "red cube" or "빨간 큐브" is red_cube,
"노란 홀" is yellow_hole). In the program, write the listed names exactly.
Any object can be put at any place; colors do not have to match, and several objects can go to the same place.
Only if the task needs an object or a place that has no match in the lists, or cannot be done with these actions,
do not substitute another object or place. Output exactly one line instead: cannot_do("short reason")

For example, if the task is: "put the green cube into the yellow hole"
move_home()
pick("green_cube")
place("yellow_hole")
move_home()

For example, if the task is: "put the orange cube into the yellow hole"
cannot_do("there is no orange cube")

Now, the task is "{task}"
"""


def load_config():
    with open(ROOT / "config" / "objects.yaml", encoding="utf-8") as f:
        return yaml.safe_load(f)


def chat(model: str, messages: list[dict]) -> str:
    payload = {
        "model": model,
        "messages": messages,
        "stream": False,
        "options": {"seed": 0, "temperature": 0},
    }
    think = _think_option()
    if think is not None:
        payload["think"] = think
    body = json.dumps(payload).encode()
    req = urllib.request.Request(OLLAMA_URL, data=body, headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=600) as r:
        return json.loads(r.read())["message"]["content"]


def extract_code(text: str) -> str:
    """```python ...``` 블록이 있으면 그 안만, 없으면 전체."""
    m = re.search(r"```(?:python)?\s*\n(.*?)```", text, re.S)
    return (m.group(1) if m else text).strip()


def generate(task: str, model: str, cfg: dict):
    """(code, log) 를 돌려준다. code 가 None 이면 유효한 프로그램을 만들지 못한 것이다.
    code 가 cannot_do("이유") 한 줄이면 모델이 수행 불가로 답한 것이다."""
    prompt = PROMPT.format(objects="\n".join(cfg["objects"]), places="\n".join(cfg["places"]), task=task)
    messages = [{"role": "user", "content": prompt}]
    log = []
    for attempt in range(1, MAX_ATTEMPTS + 1):
        t0 = time.time()
        reply = chat(model, messages)
        code = extract_code(reply)
        try:
            validate(code, cfg)
            err = None
        except ValueError as e:
            err = str(e)
            unknown_name = isinstance(e, UnknownNameError)
        log.append({"attempt": attempt, "seconds": round(time.time() - t0, 1), "reply": reply, "error": err})
        if err is None:
            return code, log
        if unknown_name:
            return None, log  # 다시 시키면 다른 물체/위치로 바꿔 낸다
        messages += [
            {"role": "assistant", "content": reply},
            {"role": "user", "content": f"The program is invalid: {err}\nFix it and output only the program."},
        ]
    return None, log


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("task")
    ap.add_argument("--model", default=DEFAULT_MODEL)
    args = ap.parse_args()

    cfg = load_config()
    code, log = generate(args.task, args.model, cfg)

    out_dir = ROOT / "generated"
    out_dir.mkdir(exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    safe_model = args.model.replace(":", "-").replace("/", "-")
    meta = {"task": args.task, "model": args.model, "attempts": log}
    (out_dir / f"{stamp}_{safe_model}.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")

    for entry in log:
        status = "OK" if entry["error"] is None else f"invalid: {entry['error']}"
        print(f"[attempt {entry['attempt']}, {entry['seconds']}s] {status}")
    if code is None:
        print("유효한 프로그램을 만들지 못했습니다. 로그:", out_dir / f"{stamp}_{safe_model}.json")
        return 1
    steps = validate(code, cfg)
    if is_refusal(steps):
        print(f"수행 불가: {steps[0][1][0]}\n프로그램을 저장하지 않았습니다. 로그:", out_dir / f"{stamp}_{safe_model}.json")
        return 2
    path = out_dir / f"{stamp}_{safe_model}.py"
    path.write_text(f"# task: {args.task}\n# model: {args.model}\n{code}\n", encoding="utf-8")
    print(code)
    print(f"\n저장: {path}\n실행: python3 robot/run_program.py {path.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
