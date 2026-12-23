"""지시문 → C++ 동작 코드 (motion.h 를 쓰는 motion() 함수 하나).

LLM 에는 로봇 API 설명과 이름 목록만 보낸다. 나온 코드는 cpp_check(허용한 문법만) → dry_run(빌드와 모의 실행) →
cross_build(제어PC 용 so)를 거치고, 걸리면 오류를 돌려주며 다시 만든다. 파일로 저장만 하고 로봇은 움직이지 않는다.

사용: python generate.py "pick red cube, place blue hole"
      python generate.py --frames "A -> B"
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

import yaml

import cpp_check
import cross_build
import dry_run
import frames

HERE = Path(__file__).resolve().parent
OLLAMA_URL = os.environ.get("OLLAMA_URL", "http://localhost:11434").rstrip("/") + "/api/chat"
DEFAULT_MODEL = "qwen4:35b-a3b"
MAX_ATTEMPTS = 3

PROMPT = """You write C++ code that moves a robot arm with a parallel gripper over a table.

Write exactly one function, using only this API:

#include "motion.h"
void motion(Robot& robot, Gripper& gripper, Cam& cam);

posj(double j1, double j2, double j3, double j4, double j5, double j6)  // joint angles, deg
posx(double x, double y, double z, double a, double b, double c)        // fingertip pose in the robot base frame, mm and deg (Euler ZYZ); fields x, y, z, a, b, c
int robot.movej(posj pos, double vel, double acc);   // joint move, deg/s, deg/s^2
int robot.movel(posx pos, double vel, double acc);   // straight move of the fingertip, mm/s, mm/s^2
void gripper.open();
void gripper.close();
posx cam.locate("name");                             // object: pose for grasping it; place: pose for releasing there

Names for cam.locate:
objects: {objects}
places: {places}

Rules:
- z points up. Every move is finished before the next call starts. The gripper holds one object at a time.
- Come from above: go to 100 mm above a target, then straight down, and go straight up again before moving sideways.
- Use movej with vel 60, acc 60 and movel with vel 150, acc 150. For the last part down to a target and for lifting use vel 50, acc 50.
  Never exceed vel 250, acc 250 in movel or vel 60, acc 60 in movej.
- The gripper always points down: a, b, c of every posx are 0, 180, 0.
- Call cam.locate for everything you need at the start, before the robot moves. Never write coordinates of objects or places as numbers.
- The home pose is posj(0, 0, 90, 0, 90, 0). Start and end with a movej to it unless the task says where to stop.
- Allowed C++: double/int/bool/posj/posx variables (posx p = posx(...);), arithmetic, if, for. No other includes, no std::, no arrays, no pointers, no other functions.
- Split the task into its parts in the order they are carried out, and put a comment above the code that carries out each part:
  // [number] "words copied from the task": what this code does
  Copy the words exactly as they are in the task, and write the explanation in the language of the task.
  Code that no words ask for (names and positions, going home, opening the gripper first) gets a comment starting with // [prepare] or // [finish], or // [준비] or // [마무리] for a Korean task.
- The task may be in any language. Match each description to the listed name with the same meaning ("빨간 큐브" and "red block" are red_cube, "파란 구멍" is blue_hole).
  Colors do not have to match, and several objects can go to the same place.
- If the task itself offers alternatives ("A or B", "A 또는 B", "A나 B"), use the first alternative that is listed and ignore the others.
  If none of them is listed, it cannot be done.
- If the task needs an object or place that is not listed, or cannot be done with this API, do not substitute anything.
  Output only this line: cannot_do("short reason")

Output only the code with these comments, without other explanations.

Example task: "put the green cube into the yellow hole"
#include "motion.h"

void motion(Robot& robot, Gripper& gripper, Cam& cam) {{
    // [prepare] home pose, positions of the cube and the hole
    posj home = posj(0, 0, 90, 0, 90, 0);
    posx cube = cam.locate("green_cube");
    posx hole = cam.locate("yellow_hole");
    posx cube_up = posx(cube.x, cube.y, cube.z + 100, 0, 180, 0);
    posx hole_up = posx(hole.x, hole.y, hole.z + 100, 0, 180, 0);

    // [prepare] go home and open the gripper
    robot.movej(home, 60, 60);
    gripper.open();

    // [1] "put the green cube": pick up the green cube
    robot.movel(cube_up, 150, 150);
    robot.movel(cube, 50, 50);
    gripper.close();
    robot.movel(cube_up, 50, 50);

    // [2] "into the yellow hole": carry it over the yellow hole and release it
    robot.movel(hole_up, 150, 150);
    robot.movel(hole, 50, 50);
    gripper.open();
    robot.movel(hole_up, 50, 50);

    // [finish] go home
    robot.movej(home, 60, 60);
}}

Example task: "put the orange cube into the yellow hole"
cannot_do("there is no orange cube")

Task: "{task}"
"""


def load_scene(name: str = "scene_frames.yaml") -> dict:
    """scene_frames.yaml: 틀 A·B·C (기본), scene.yaml: 큐브와 구멍"""
    return yaml.safe_load((HERE / name).read_text(encoding="utf-8"))


def chat(model: str, messages: list[dict]) -> str:
    body = json.dumps({"model": model, "messages": messages, "stream": False,
                       "options": {"seed": 0, "temperature": 0, "num_ctx": 8192}}).encode()
    req = urllib.request.Request(OLLAMA_URL, data=body, headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=600) as r:
        return json.loads(r.read())["message"]["content"]


def build_so(code: str) -> str:
    """제어PC 로 보낼 so 를 generated/so/ 에 만들고 경로를 돌려준다."""
    folder = HERE / "generated" / "so"
    folder.mkdir(parents=True, exist_ok=True)
    source = folder / f"{datetime.now():%Y%m%d_%H%M%S_%f}.cpp"
    source.write_text(code + "\n", encoding="utf-8")
    return str(cross_build.build(source, source.with_suffix(".so")))


def generate(task: str, model: str, scene: dict) -> dict:
    """status: ok / refused / failed. ok 이면 code, so(code 를 빌드한 파일 경로), steps(모의 실행 동작),
    pairs(집어서 놓은 쌍)가 있다. 틀 장면이면 expect(코드를 만들 때 본 칸의 상태)도 있다."""
    framed = frames.is_frames(scene)
    # 제어PC 가 보내지 않은 제한은 파일의 값을 쓴다
    limits = load_scene("scene_frames.yaml" if framed else "scene.yaml")["limits"]
    scene = {**scene, "limits": {**limits, **scene["limits"]}}
    names = [*scene["objects"], *scene["places"]]
    prompt = frames.prompt(task, scene) if framed else PROMPT.format(
        objects=", ".join(scene["objects"]), places=", ".join(scene["places"]), task=task)
    messages = [{"role": "user", "content": prompt}]
    result = {"status": "failed", "task": task, "model": model, "attempts": []}
    if framed:
        result["expect"] = frames.expect(scene)
    for _ in range(MAX_ATTEMPTS):
        t0 = time.time()
        reply = chat(model, messages)
        m = re.search(r"```[a-zA-Z+]*\s*\n(.*?)```", reply, re.S)
        code = (m.group(1) if m else reply).strip()
        entry = {"llm_seconds": round(time.time() - t0, 1), "reply": reply, "error": None}
        result["attempts"].append(entry)
        refusal = re.fullmatch(r'cannot_do\("(.+)"\);?', code)
        if refusal:
            return {**result, "status": "refused", "reason": refusal.group(1)}
        try:
            cpp_check.check(code, names)
            steps = dry_run.trace(code, scene)
            pairs = dry_run.analyze(steps, scene)
            return {**result, "status": "ok", "code": code, "so": build_so(code), "steps": steps, "pairs": pairs}
        except cpp_check.UnknownNameError as e:
            entry["error"] = str(e)
            return result
        except (cpp_check.CheckError, dry_run.BuildError, dry_run.MotionError, cross_build.CrossBuildError) as e:
            entry["error"] = f"{type(e).__name__}: {e}"
        messages += [{"role": "assistant", "content": reply},
                     {"role": "user", "content": f"The code was rejected: {entry['error']}\nFix it and output only the code."}]
    return result


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("task")
    ap.add_argument("--model", default=DEFAULT_MODEL)
    ap.add_argument("--cubes", action="store_true", help="틀 A·B·C 대신 큐브와 구멍 장면 (scene.yaml)")
    args = ap.parse_args()
    r = generate(args.task, args.model, load_scene("scene.yaml" if args.cubes else "scene_frames.yaml"))

    out = HERE / "generated"
    out.mkdir(exist_ok=True)
    stem = datetime.now().strftime("%Y%m%d_%H%M%S")
    (out / f"{stem}.json").write_text(json.dumps(r, ensure_ascii=False, indent=2), encoding="utf-8")
    for i, a in enumerate(r["attempts"], start=1):
        print(f"[시도 {i}, LLM {a['llm_seconds']}초] {a['error'] or '통과'}")
    if r["status"] == "refused":
        print("수행 불가:", r["reason"])
        return 2
    if r["status"] == "failed":
        print("쓸 수 있는 코드를 만들지 못했습니다.")
        return 1
    (out / f"{stem}.cpp").write_text(r["code"] + "\n", encoding="utf-8")
    print(r["code"])
    print("\n모의 실행:", *("  " + " ".join(s) for s in r["steps"]), sep="\n")
    print("집어서 놓은 것:", r["pairs"], "\n저장:", out / f"{stem}.cpp", "\nso:", r["so"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
