"""지시문 → 로봇 묶음(robots/<이름>)의 제조사 함수를 그대로 쓴 C++ 동작 코드 (묶음의 motion_robot.h 의 motion() 하나).
계획은 docs/05. 두산 DRFL 은 아직 generate_doosan.py 가 맡고, 흐름은 그것과 같다.

1. 함수 찾기: 허용한 함수의 한 줄 설명 목록을 보여 주고 필요한 함수를 받는다.
2. 코드 생성: 고른 함수의 설명을 넣어 코드를 받는다. 설명이 더 필요하면 LLM 이 need("이름") 으로 청한다.
3. check_fairino(허용한 문법과 함수만) → dry_run_fairino(빌드, 모의 실행, 규칙) → 제어PC 용 so 빌드. 걸리면 오류를 돌려주며 다시 만든다.

로봇에 매인 것(클래스와 함수, 규칙, 프롬프트의 로봇 문단과 예시, 자세 표현, 모의 실행 프로그램, 장면의 값)은 모두 묶음에서 읽는다.
이 파일에는 로봇의 이름·함수·숫자를 적지 않는다. 생성만으로는 로봇이 움직이지 않는다.

사용: python generate_fairino.py "A -> B"
      python generate_fairino.py --prompt "A -> B"    LLM 을 부르지 않고 코드 프롬프트를 출력
"""
import argparse
import json
import math
import re
import string
import sys
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "windows" / "llm_node"))  # 로봇과 무관한 도구
import cross_build  # noqa: E402
import frames  # noqa: E402
import gen_common  # noqa: E402
import check_fairino  # noqa: E402
import dry_run_fairino  # noqa: E402
import pack_fairino  # noqa: E402
from cpp_check import CheckError, UnknownNameError  # noqa: E402
from dry_run import BuildError, MotionError  # noqa: E402
from generate import DEFAULT_MODEL, load_scene  # noqa: E402

HERE = Path(__file__).resolve().parent
OUT = Path(__file__).resolve().parents[2] / "windows" / "llm_node" / "generated"   # 생성 결과 (저장소에 올리지 않는다)
MAX_ATTEMPTS = 3
MAX_CHOSEN = 4

SELECT_PROMPT = """You choose robot API functions for a task. The robot is a 6-axis arm with a parallel gripper over a table.
These are always available and need not be chosen: {always},
the gripper (open, close) and the camera (pose of an object or place by name).

Other functions of the robot API:
{catalog}

Task: "{task}"

Output only a JSON list with the names of the other functions that the code for this task should use, at most {most}.
Picking things up, carrying them and putting them down needs none of them: output [].
If the task asks for a shape of motion (circle, arc, curve, shaking), for a move in joint space to a pose,
or for a value of the robot (current position, force, state), include the function for it.
"""

# 묶음의 prompt.md 가 채우는 곳: intro, api, robot_rules, example. 나머지는 로봇과 무관하다.
# 위에서 내려가는 방법(얼마나 위에서, 어떤 속도로)은 로봇의 범위에 달려 있어 묶음의 규칙에 있다
CODE_PROMPT = """{intro}
{scene_intro}
Write exactly one function. Use the robot API exactly as documented below.

{api}

Robot API, from the manual of the robot. Arguments with a default value may be left out:
{details}

More functions exist. If the task needs one of them, output only this line and you will get its description:
need("name")
{others}

Rules for the code:
- z points up. The functions that move the robot return after the motion is finished. Do not check their return values.
{robot_rules}
- Call cam.locate for everything you need at the start, before the robot moves. Never write coordinates of {things} as numbers.
- Open the gripper before going down to an object.
- A task that only asks to measure or tell a value (weight, force, position) cannot be done: the code cannot give a value back.
  Reading a value to decide what to do next is fine.
- Split the task into its parts in the order they are carried out, and put a comment above the code that carries out each part:
  // [number] "words copied from the task": what this code does
  Copy the words exactly as they are in the task, and write the explanation in the language of the task.
  Code that no words ask for gets a comment starting with // [prepare] or // [finish], or // [준비] or // [마무리] for a Korean task.

Rules for understanding the task:
{task_rules}
- When it cannot be done, output only this line, with the reason in the language of the task: cannot_do("short reason")

Output only the code with these comments, without other explanations.

{example}

{state}
Task: "{task}"
"""


def _g(value: float) -> str:
    """소수 첫째 자리까지 내려서 적는다 (33.33 → 33.3, 25.0 → 25)"""
    return f"{math.floor(value * 10 + 1e-9) / 10:g}"


def prompt_values(pack, lim: dict) -> dict:
    """prompt.md 의 $이름 에 넣을 값. 속도는 규칙의 mm/s, deg/s 를 그 로봇의 속도 인자의 단위로 바꾼 것.
    묶음이 고른 값(prompt.md 의 values: 옮길 때의 높이와 속도)도 같이 넣는다"""
    linear, joint = pack.to_value("linear_speed", lim["linear_speed"]), pack.to_value("joint_speed", lim["joint_speed"])
    chosen = dict(re.findall(r"(?m)^(\w+):\s*(\S+)", pack.prompt.get("values", "")))
    return {**chosen, "tool": pack.robot.get("tool", 0), "user": pack.robot.get("user", 0),
            "home": ", ".join(f"{v:g}" for v in lim["home"]), "travel_z": f"{lim['travel_z']:g}", "z_max": f"{lim['z'][1]:g}",
            "linear_max": _g(linear), "joint_max": _g(joint)}


def always(pack) -> list:
    """설명을 언제나 넣는 함수의 열쇠 (홈으로 가는 이동과 기본 이동). 묶음의 prompt.md 가 정한다"""
    return [k for k in re.findall(r"[\w/]+", pack.prompt["always"]) if k in pack.allowed]


def select(pack, task: str, model: str) -> dict:
    """함수 찾기. chosen 은 허용한 함수의 열쇠만 남긴 목록"""
    others = sorted(pack.allowed - set(always(pack)))
    r = gen_common.chat(model, [{"role": "user", "content": SELECT_PROMPT.format(
        always=pack.prompt["select"], catalog=pack.manual.catalog(others), task=task, most=MAX_CHOSEN)}])
    m = re.search(r"\[[^\]]*\]", r["content"])
    try:
        names = json.loads(m.group()) if m else []
    except json.JSONDecodeError:
        names = []
    chosen = [k for n in names if isinstance(n, str) for k in pack.keys(n) if k in others]
    return {**r, "chosen": list(dict.fromkeys(chosen))[:MAX_CHOSEN]}


def code_prompt(pack, task: str, scene: dict, keys: list) -> str:
    """scene 의 limits 는 pack.limits() 를 거친 것"""
    part, values = pack.prompt, prompt_values(pack, scene["limits"])
    framed = frames.is_frames(scene)
    words = gen_common.EXAMPLE_FRAMES if framed else gen_common.EXAMPLE_CUBES

    def fill(text):  # prompt.md 에는 C++ 의 중괄호가 있어 format 을 쓰지 않는다
        return string.Template(text).safe_substitute(values, **{k: v for k, v in words.items() if k not in ("intro", "refusal")})

    common = dict(intro=fill(part["intro"]), api=fill(part["api"]), robot_rules=fill(part["rules"]), task=task,
                  details="\n\n".join(pack.card(k) for k in keys),
                  others=pack.manual.catalog(sorted(pack.allowed - set(keys))),
                  example=words["intro"] + "\n" + fill(part["example"]) + "\n\n" + words["refusal"])
    if framed:
        return CODE_PROMPT.format(
            **common, things="slots", task_rules=gen_common.task_rules().replace("{{", "{").replace("}}", "}"),
            state=gen_common.frames_state(task, scene),
            scene_intro="On the table are frames. Each frame has two slots, left and right, and a slot holds at most "
                        "one object (a cylinder).\nFrames can be rotated, so a located pose can be turned about the vertical axis.")
    return CODE_PROMPT.format(**common, things="objects or places", task_rules=gen_common.CUBE_RULES,
                              state=gen_common.names_state(scene),
                              scene_intro="On the table are objects and places to put them.")


def with_limits(pack, scene: dict = None) -> dict:
    """장면에 제한을 채운다. scene 이 없으면 묶음의 값으로 만든 모의 장면을 쓴다"""
    given = scene.get("limits") if scene else None
    return {**(scene or pack.scene()), "limits": pack.limits(given)}


def build_so(pack, code: str) -> str:
    """제어PC 로 보낼 so 를 generated/so_<묶음>/ 에 만들고 경로를 돌려준다.
    로봇 클래스의 함수는 so 에 정의하지 않고 남긴다. 읽어 들이는 프로그램이 채운다 (묶음의 motion_robot.h 의 약속 2)"""
    folder = OUT / f"so_{pack.name}"
    folder.mkdir(parents=True, exist_ok=True)
    source = folder / f"{datetime.now():%Y%m%d_%H%M%S_%f}.cpp"
    source.write_text(code + "\n", encoding="utf-8")
    return str(cross_build.build(source, source.with_suffix(".so"), pack=pack.name))


def generate(pack, task: str, model: str, scene: dict = None, find: bool = True) -> dict:
    """status: ok / refused / failed. ok 이면 code, so, steps, pairs, notes 가 있다 (generate_doosan.generate 와 같은 칸).
    모의 실행이 모르는 값에 달린 코드는 ok 이되 unverified 에 이유가 있고 pairs 는 비어 있다.
    scene 을 주지 않으면 묶음의 장면을 쓴다. find=False 이면 함수 찾기를 건너뛴다."""
    scene = with_limits(pack, scene)
    locatable = [*scene["objects"], *scene["places"]]
    result = {"status": "failed", "pack": pack.name, "task": task, "model": model, "attempts": [], "select": None}
    if frames.is_frames(scene):
        result["expect"] = frames.expect(scene)
    keys = always(pack)
    if find:
        result["select"] = select(pack, task, model)
        keys += result["select"]["chosen"]
    messages = [{"role": "user", "content": code_prompt(pack, task, scene, keys)}]
    asked_more = 0
    while sum(not a["error"] or not a["error"].startswith("need:") for a in result["attempts"]) < MAX_ATTEMPTS \
            and asked_more <= MAX_CHOSEN:  # 설명을 청한 것은 시도로 세지 않는다
        r = gen_common.chat(model, messages)
        reply = r["content"]
        m = re.search(r"```[a-zA-Z+]*\s*\n(.*?)```", reply, re.S)
        code = (m.group(1) if m else reply).strip()
        entry = {"llm_seconds": r["seconds"], "tokens": r["tokens"], "out_tokens": r["out_tokens"],
                 "functions": list(keys), "reply": reply, "error": None}
        result["attempts"].append(entry)
        refusal = re.fullmatch(r'cannot_do\("(.+)"\);?', code, re.S)
        if refusal:
            return {**result, "status": "refused", "reason": refusal.group(1)}
        need = re.fullmatch(r"need\(([^()]*)\);?", code)
        if need:
            asked = re.findall(r"[\w/]+", need.group(1))
            more = [k for n in asked for k in pack.keys(n) if k not in keys]
            entry["error"] = f"need: {asked}"
            asked_more += 1
            if more:  # 설명을 더해 처음부터 다시 묻는다
                keys += more
                messages = [{"role": "user", "content": code_prompt(pack, task, scene, keys)}]
                continue
            why = "; ".join(f"{n}: {pack.why_not_name(n.split('/')[0]) or 'no such function'}"
                            for n in asked if not pack.keys(n))
            messages += [{"role": "assistant", "content": reply},
                         {"role": "user", "content": "These functions cannot be used (" + (why or "already described")
                          + '). Write the code with what is described, or output cannot_do("short reason").'}]
            continue
        code = check_fairino.with_include(code)
        try:
            check_fairino.check(pack, code, locatable)
            calls = dry_run_fairino.trace(pack, code, scene)
            try:
                done = dry_run_fairino.analyze(pack, calls, scene)
            except dry_run_fairino.Unverified as e:
                return {**result, "status": "ok", "code": code, "so": build_so(pack, code), "steps": [], "pairs": [],
                        "notes": [], "unverified": str(e)}
            return {**result, "status": "ok", "code": code, "so": build_so(pack, code), **done}
        except UnknownNameError as e:
            entry["error"] = str(e)
            return result
        except (CheckError, BuildError, MotionError, cross_build.CrossBuildError) as e:
            entry["error"] = f"{type(e).__name__}: {e}"
        messages += [{"role": "assistant", "content": reply},
                     {"role": "user", "content": f"The code was rejected: {entry['error']}\nFirst look for a mistake in "
                      "your code (wrong order of calls, wrong value) and fix it; then output only the code. Only if the task "
                      'itself asks for something outside these limits, output only cannot_do("short reason") instead.'}]
    # 끝내 못 만들었으면 처음 걸린 이유를 알려 준다 (제한 밖의 지시는 첫 답이 모의 실행에 걸리고, 그 뒤의 답은 길어져 잘리곤 한다)
    first = next((a["error"] for a in result["attempts"] if a["error"] and not a["error"].startswith("need:")), None)
    return {**result, "reason": first} if first else result


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("task")
    ap.add_argument("--pack", default=HERE.name, help="로봇 묶음의 이름 (robots/ 아래의 폴더). 주지 않으면 이 폴더")
    ap.add_argument("--model", default=DEFAULT_MODEL)
    ap.add_argument("--scene", help="장면 파일. 없으면 묶음의 robot.yaml 로 만든 모의 장면")
    ap.add_argument("--no-find", action="store_true", help="함수 찾기를 건너뛴다")
    ap.add_argument("--prompt", action="store_true", help="LLM 을 부르지 않고, 언제나 넣는 함수만 넣은 코드 프롬프트를 출력")
    args = ap.parse_args()
    pack = pack_fairino.load(args.pack)
    scene = load_scene(Path(args.scene).resolve()) if args.scene else None
    if args.prompt:
        print(code_prompt(pack, args.task, with_limits(pack, scene), always(pack)))
        return 0
    r = generate(pack, args.task, args.model, scene, find=not args.no_find)

    out = OUT
    out.mkdir(exist_ok=True)
    stem = datetime.now().strftime(f"{pack.name}_%Y%m%d_%H%M%S")
    (out / f"{stem}.json").write_text(json.dumps(r, ensure_ascii=False, indent=2), encoding="utf-8")
    if r["select"]:
        print(f"[함수 찾기, LLM {r['select']['seconds']}초] {r['select']['chosen']}")
    for i, a in enumerate(r["attempts"], start=1):
        print(f"[시도 {i}, LLM {a['llm_seconds']}초, 프롬프트 {a['tokens']} 토큰] {a['error'] or '통과'}")
    if r["status"] == "refused":
        print("수행 불가:", r["reason"])
        return 2
    if r["status"] == "failed":
        print("쓸 수 있는 코드를 만들지 못했습니다.", r.get("reason", ""))
        return 1
    (out / f"{stem}.cpp").write_text(r["code"] + "\n", encoding="utf-8")
    print(r["code"])
    print("\n모의 실행:", *("  " + " ".join(s) for s in r["steps"]), sep="\n")
    if r.get("unverified"):
        print("모의 실행으로 끝까지 확인하지 못함:", r["unverified"])
    print("집어서 놓은 것:", r["pairs"], "\n실행기에서만 검사하는 것:", r["notes"], "\n저장:", out / f"{stem}.cpp",
          "\nso:", r["so"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
