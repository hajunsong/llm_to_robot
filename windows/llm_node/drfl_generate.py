"""지시문 → 두산 DRFL 함수를 그대로 쓴 C++ 동작 코드 (motion_drfl.h 의 motion() 함수 하나). 계획은 docs/04.

1. 함수 찾기: 허용한 함수의 한 줄 설명 목록을 보여 주고 필요한 함수 이름을 받는다.
2. 코드 생성: 고른 함수의 매뉴얼 설명(drfl_manual)을 넣어 코드를 받는다. 설명이 더 필요하면 LLM 이 need("이름") 으로 청한다.
3. drfl_check(허용한 문법과 함수만) → drfl_dry_run(빌드, 모의 실행, 규칙) → 제어PC 용 so 빌드. 걸리면 오류를 돌려주며 다시 만든다.

GUI(gui.py)와 터미널용 llm_node.py 가 이 생성기를 쓴다. 우리 함수(robot.movel)를 쓰는 예전 경로는 generate.py 이고, 예전 평가가 쓴다.
여기서 만든 so 는 run_drfl 을 내보내므로 DRFL 전달을 넣은 실행기에서만 돈다. 생성만으로는 로봇이 움직이지 않는다.

사용: python drfl_generate.py "A -> B"
      python drfl_generate.py --cubes "빨간 큐브를 파란 구멍에"
"""
import argparse
import json
import os
import re
import subprocess
import sys
import time
import urllib.request
from datetime import datetime
from pathlib import Path

import cross_build
import drfl_check
import drfl_dry_run
import drfl_manual
import frames
from cpp_check import CheckError, UnknownNameError
from dry_run import BuildError, MotionError
from generate import DEFAULT_MODEL, OLLAMA_URL, load_scene

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "motion"))
import drfl_header  # noqa: E402

HERE = Path(__file__).resolve().parent
MAX_ATTEMPTS = 3
MAX_CHOSEN = 4
ALWAYS = ["movej", "movel"]  # 홈으로 가는 이동과 기본 이동. 설명을 언제나 넣는다
NUM_CTX = 16384              # 함수 설명이 길어 generate.py 의 8192 로는 생각과 답이 들어갈 자리가 모자란다

SELECT_PROMPT = """You choose robot API functions for a task. The robot is a 6-axis arm with a parallel gripper over a table.
These are always available and need not be chosen: movej (joint move), movel (straight move of the fingertip),
the gripper (open, close) and the camera (pose of an object or place by name).

Other functions of the robot API:
{catalog}

Task: "{task}"

Output only a JSON list with the names of the other functions that the code for this task should use, at most {most}.
Picking things up, carrying them and putting them down needs none of them: output [].
If the task asks for a shape of motion (circle, arc, curve, shaking), for a move in joint space to a pose,
or for a value of the robot (current position, force, state), include the function for it.
"""

CODE_PROMPT = """You write C++ code that moves a Doosan robot arm with a parallel gripper over a table.
{scene_intro}
Write exactly one function. Use the robot API exactly as documented below.

#include "motion_drfl.h"
void motion(CDRFLEx& drfl, Gripper& gripper, Cam& cam);

void gripper.open();
void gripper.close();
void cam.locate("name", float pos[6]);   // fills pos with the fingertip pose for grasping or releasing there:
                                         // x, y, z [mm], a, b, c [deg, Euler ZYZ] in the robot base frame

Robot API, from the manual of the robot. Arguments with a default value may be left out:
{details}

Values of the enums (use only these names):
{enums}

More functions exist. If the task needs one of them, output only this line and you will get its description:
need("name")
{others}

Rules for the code:
- z points up. The functions that move the robot return after the motion is finished. Do not check their return values.
- A pose is float[6] = {{x, y, z, a, b, c}}, a joint pose is float[6] in deg.
- Come from above: go to 100 mm above a target, then straight down, and go straight up again before moving sideways.
- The gripper always points down. Always copy a, b, c from the located pose:
  float up[6] = {{p[0], p[1], p[2] + 100, p[3], p[4], p[5]}};
- Velocity and acceleration of a move in task space are float[2] = {{linear mm/s, angular deg/s}}. Use {{150, 60}},
  and {{50, 60}} for the last part down to a target and for lifting. Never exceed 250 for the linear value.
  Velocity and acceleration of a joint move: use 60, never more.
- Leave fTargetTime, eMoveMode, eMoveReference and fBlendingRadius at their defaults in the functions that have them;
  other values are rejected. For a move relative to where the robot is, read the current pose and add to it.
  Where the default reference is the tool (move_periodic), pass MOVE_REFERENCE_BASE.
- A pose read from the robot (get_current_posx) may be used as it is. Its a and c differ from reading to reading while
  the gripper points down (only a - c matters), so do not compare them with numbers.
- Call cam.locate for everything you need at the start, before the robot moves. Never write coordinates of {things} as numbers.
- The home pose is the joint pose {{0, 0, 90, 0, 90, 0}}. Start and end with a movej to it unless the task says where to start or stop.
- Open the gripper before going down to an object.
- A spiral cannot be done: the spiral function of the robot is not allowed here. Do not build a spiral out of other moves.
- A task that only asks to measure or tell a value (weight, force, position) cannot be done: the code cannot give a value back.
  Reading a value to decide what to do next is fine.
- Allowed C++: float/double/int/bool variables and arrays, the types of the robot API
  (LPROBOT_TASK_POSE p = drfl.get_current_posx(); then p->_fTargetPos[2]), arithmetic, if, for.
  No other includes, no std::, no * or & , no new, no other functions. The examples of the manual may use things that are not allowed here.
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

EXAMPLE = """{intro}
#include "motion_drfl.h"

void motion(CDRFLEx& drfl, Gripper& gripper, Cam& cam) {{
    // [prepare] home pose, speeds, positions of {what}
    float home[6] = {{0, 0, 90, 0, 90, 0}};
    float fast[2] = {{150, 60}};
    float slow[2] = {{50, 60}};
    float from[6];
    float to[6];
    cam.locate("{a}", from);
    cam.locate("{b}", to);
    float from_up[6] = {{from[0], from[1], from[2] + 100, from[3], from[4], from[5]}};
    float to_up[6] = {{to[0], to[1], to[2] + 100, to[3], to[4], to[5]}};

    // [prepare] go home and open the gripper
    drfl.movej(home, 60, 60);
    gripper.open();

    // [1] "{words1}": {note1}
    drfl.movel(from_up, fast, fast);
    drfl.movel(from, slow, slow);
    gripper.close();
    drfl.movel(from_up, slow, slow);

    // [{n2}] "{words2}": {note2}
    drfl.movel(to_up, fast, fast);
    drfl.movel(to, slow, slow);
    gripper.open();
    drfl.movel(to_up, slow, slow);

    // [finish] go home
    drfl.movej(home, 60, 60);
}}

{refusal}"""

CUBE_RULES = """- The task may be in any language. Match each description to the listed name with the same meaning ("빨간 큐브" and "red block" are red_cube, "파란 구멍" is blue_hole).
  Colors do not have to match, and several objects can go to the same place. The gripper holds one object at a time.
- If the task itself offers alternatives ("A or B", "A 또는 B", "A나 B"), use the first alternative that is listed and ignore the others.
  If none of them is listed, it cannot be done.
- If the task needs an object or place that is not listed, or cannot be done with this API, do not substitute anything."""


# 사용자 결정 2026-12-21: 바꾸기 지시는 같은 프롬프트로도 맞는 답, 물체가 제자리로 돌아오는 답, 실패가 섞여 나왔고,
# 틀린 답이 검사와 모의 실행을 통과해 그대로 실행됐다 (docs/04 의 11절)
SWAP_RULE = """
- Exchanging objects between two frames or two slots ("swap", "서로 바꿔", "맞바꿔") cannot be done."""


class Unbuildable(Exception):
    """제어PC 용 so 가 빌드되지 않음"""


def chat(model: str, messages: list[dict]) -> dict:
    """content (답), tokens (프롬프트 토큰 수), out_tokens (생각을 포함한 출력 토큰 수), seconds"""
    body = json.dumps({"model": model, "messages": messages, "stream": False,
                       "options": {"seed": 0, "temperature": 0, "num_ctx": NUM_CTX}}).encode()
    req = urllib.request.Request(OLLAMA_URL, data=body, headers={"Content-Type": "application/json"})
    t0 = time.time()
    with urllib.request.urlopen(req, timeout=900) as r:
        reply = json.loads(r.read())
    return {"content": reply["message"]["content"], "tokens": reply.get("prompt_eval_count"),
            "out_tokens": reply.get("eval_count"), "seconds": round(time.time() - t0, 1)}


def select(task: str, model: str) -> dict:
    """함수 찾기. chosen 은 허용한 함수 이름만 남긴 목록"""
    others = drfl_dry_run.allowed() - set(ALWAYS)
    r = chat(model, [{"role": "user", "content": SELECT_PROMPT.format(
        catalog=drfl_manual.catalog(others), task=task, most=MAX_CHOSEN)}])
    m = re.search(r"\[[^\]]*\]", r["content"])
    try:
        names = json.loads(m.group()) if m else []
    except json.JSONDecodeError:
        names = []
    chosen = [n for n in dict.fromkeys(names) if isinstance(n, str) and n in others][:MAX_CHOSEN]
    return {**r, "chosen": chosen}


def _task_rules() -> str:
    """틀 장면의 지시문 해석 규칙. frames.py 의 프롬프트에서 그대로 가져와 두 경로가 같은 규칙을 쓴다"""
    text = frames.PROMPT
    start = text.index("Rules for understanding the task:\n") + len("Rules for understanding the task:\n")
    return text[start:text.index("- When it cannot be done")].rstrip() + SWAP_RULE


def code_prompt(task: str, scene: dict, names: list) -> str:
    details = "\n\n".join(drfl_manual.card(n)["text"] for n in names)
    others = drfl_manual.catalog(drfl_dry_run.allowed() - set(names))
    common = dict(details=details, enums=drfl_manual.enum_text(details), others=others, task=task)
    if frames.is_frames(scene):
        full = frames.prompt(task, scene)  # 상태 줄은 frames.py 가 만든 것을 그대로 쓴다
        state = full[full.index("Current state:"):full.index("\nTask: ")]
        example = EXAMPLE.format(
            intro='Example state:\nA (blue): left = empty, right = white object\nB (red): left = empty, right = blue object\n'
                  'Example task: "A -> B"', what="the slots", a="A_right", b="B_left", words1="A -> B",
            note1="pick up the only object of A, in the right slot", n2=1, words2="A -> B",
            note2="release it in the left slot of B, the only empty one",
            refusal='Example task with the same state: "red A -> B"\ncannot_do("frame A is blue, not red")')
        return CODE_PROMPT.format(
            **common, things="slots", task_rules=_task_rules().replace("{{", "{").replace("}}", "}"), example=example,
            state=state.replace("Slot names for cam.locate", "Names for cam.locate"),
            scene_intro="On the table are frames. Each frame has two slots, left and right, and a slot holds at most "
                        "one object (a cylinder).\nFrames can be rotated, so a of a located pose is not always 0.")
    example = EXAMPLE.format(
        intro='Example task: "put the green cube into the yellow hole"', what="the cube and the hole", a="green_cube",
        b="yellow_hole", words1="put the green cube", note1="pick up the green cube", n2=2,
        words2="into the yellow hole", note2="carry it over the yellow hole and release it",
        refusal='Example task: "put the orange cube into the yellow hole"\ncannot_do("there is no orange cube")')
    state = (f"Names for cam.locate:\nobjects: {', '.join(scene['objects'])}\nplaces: {', '.join(scene['places'])}\n")
    return CODE_PROMPT.format(**common, things="objects or places", task_rules=CUBE_RULES, example=example, state=state,
                              scene_intro="On the table are objects and places to put them.")


def build_so(code: str) -> str:
    """제어PC 로 보낼 so 를 generated/so_drfl/ 에 만들고 경로를 돌려준다.
    두산의 C 함수(_movel 등)는 so 에 정의하지 않고 남긴다. 읽어 들이는 프로그램이 채운다 (motion_drfl.h 의 약속 2)"""
    folder = HERE / "generated" / "so_drfl"
    folder.mkdir(parents=True, exist_ok=True)
    source = folder / f"{datetime.now():%Y%m%d_%H%M%S_%f}.cpp"
    source.write_text(code + "\n", encoding="utf-8")
    so = source.with_suffix(".so")
    cache = str(cross_build.CROSS / "cache")
    r = subprocess.run(
        [str(cross_build.ZIG), "c++", "-target", cross_build.TARGET, "-std=c++17", "-O1", "-shared", "-fPIC",
         "-fvisibility=hidden", "-fno-sanitize=undefined", "-s", f"-I{cross_build.INCLUDE}",
         f"-I{drfl_header.DEFAULT_INCLUDE}", source.name, "-o", str(so)],
        cwd=folder, env={**os.environ, "ZIG_GLOBAL_CACHE_DIR": cache, "ZIG_LOCAL_CACHE_DIR": cache},
        capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=cross_build.TIMEOUT,
        creationflags=subprocess.CREATE_NO_WINDOW)
    if r.returncode != 0 or not so.exists():
        so.unlink(missing_ok=True)
        raise Unbuildable(r.stderr.strip()[:2000] or "빌드에 실패했습니다")
    return str(so)


def generate(task: str, model: str, scene: dict, find: bool = True) -> dict:
    """status: ok / refused / failed. ok 이면 code, so, steps, pairs, notes 가 있다.
    모의 실행이 모르는 값(읽은 힘 등)에 달린 코드는 ok 이되 unverified 에 이유가 있고 pairs 는 비어 있다.
    find=False 이면 함수 찾기를 건너뛰고 movej, movel 설명만으로 시작한다."""
    framed = frames.is_frames(scene)
    limits = load_scene("scene_frames.yaml" if framed else "scene.yaml")["limits"]
    scene = {**scene, "limits": {**limits, **scene["limits"]}}
    locatable = [*scene["objects"], *scene["places"]]
    result = {"status": "failed", "task": task, "model": model, "attempts": [], "select": None}
    if framed:
        result["expect"] = frames.expect(scene)
    names = list(ALWAYS)
    if find:
        result["select"] = select(task, model)
        names += result["select"]["chosen"]
    messages = [{"role": "user", "content": code_prompt(task, scene, names)}]
    asked_more = 0
    while sum(not a["error"] or not a["error"].startswith("need:") for a in result["attempts"]) < MAX_ATTEMPTS \
            and asked_more <= MAX_CHOSEN:  # 설명을 청한 것은 시도로 세지 않는다
        r = chat(model, messages)
        reply = r["content"]
        m = re.search(r"```[a-zA-Z+]*\s*\n(.*?)```", reply, re.S)
        code = (m.group(1) if m else reply).strip()
        entry = {"llm_seconds": r["seconds"], "tokens": r["tokens"], "out_tokens": r["out_tokens"],
                 "functions": list(names), "reply": reply, "error": None}
        result["attempts"].append(entry)
        refusal = re.fullmatch(r'cannot_do\("(.+)"\);?', code, re.S)
        if refusal:
            return {**result, "status": "refused", "reason": refusal.group(1)}
        need = re.fullmatch(r"need\(([^()]*)\);?", code)
        if need:
            asked = re.findall(r"\w+", need.group(1))
            more = [n for n in asked if n in drfl_dry_run.allowed() and n not in names]
            entry["error"] = f"need: {asked}"
            asked_more += 1
            if more:  # 설명을 더해 처음부터 다시 묻는다
                names += more
                messages = [{"role": "user", "content": code_prompt(task, scene, names)}]
                continue
            why = "; ".join(f"{n}: {drfl_dry_run.denied().get(n, 'no such function')}" for n in asked if n not in names)
            messages += [{"role": "assistant", "content": reply},
                         {"role": "user", "content": "These functions cannot be used (" + (why or "already described")
                          + '). Write the code with what is described, or output cannot_do("short reason").'}]
            continue
        code = drfl_check.with_include(code)
        try:
            drfl_check.check(code, locatable)
            calls = drfl_dry_run.trace(code, scene)
            try:
                done = drfl_dry_run.analyze(calls, scene)
            except drfl_dry_run.Unverified as e:
                return {**result, "status": "ok", "code": code, "so": build_so(code), "steps": [], "pairs": [],
                        "notes": [], "unverified": str(e)}
            return {**result, "status": "ok", "code": code, "so": build_so(code), **done}
        except UnknownNameError as e:
            entry["error"] = str(e)
            return result
        except (CheckError, BuildError, MotionError, Unbuildable) as e:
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
    ap.add_argument("--model", default=DEFAULT_MODEL)
    ap.add_argument("--cubes", action="store_true", help="틀 A·B·C 대신 큐브와 구멍 장면 (scene.yaml)")
    ap.add_argument("--no-find", action="store_true", help="함수 찾기를 건너뛴다")
    ap.add_argument("--prompt", action="store_true", help="LLM 을 부르지 않고 movej, movel 만 넣은 코드 프롬프트를 출력")
    args = ap.parse_args()
    scene = load_scene("scene.yaml" if args.cubes else "scene_frames.yaml")
    if args.prompt:
        print(code_prompt(args.task, scene, list(ALWAYS)))
        return 0
    r = generate(args.task, args.model, scene, find=not args.no_find)

    out = HERE / "generated"
    out.mkdir(exist_ok=True)
    stem = datetime.now().strftime("drfl_%Y%m%d_%H%M%S")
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
