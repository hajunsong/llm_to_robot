"""틀 A·B·C 장면: 프롬프트와 칸의 상태. 장면의 kind 가 "frames" 일 때 generate.py 와 dry_run.py 가 쓴다.

칸의 이름은 A_left 처럼 틀_쪽 이다. 물체는 칸에 들어 있는 색(blue, white)으로만 구분한다.
"""

PROMPT = """You write C++ code that moves a robot arm with a parallel gripper over a table.
On the table are frames. Each frame has two slots, left and right, and a slot holds at most one object (a cylinder).

Write exactly one function, using only this API:

#include "motion.h"
void motion(Robot& robot, Gripper& gripper, Cam& cam);

posj(double j1, double j2, double j3, double j4, double j5, double j6)  // joint angles, deg
posx(double x, double y, double z, double a, double b, double c)        // fingertip pose in the robot base frame, mm and deg (Euler ZYZ); fields x, y, z, a, b, c
int robot.movej(posj pos, double vel, double acc);   // joint move, deg/s, deg/s^2
int robot.movel(posx pos, double vel, double acc);   // straight move of the fingertip, mm/s, mm/s^2
void gripper.open();
void gripper.close();
posx cam.locate("slot");                             // pose for grasping the object in that slot, and also for releasing one there

Rules for the code:
- z points up. Every move is finished before the next call starts. The gripper holds one object at a time.
- Come from above: go to 100 mm above a slot, then straight down, and go straight up again before moving sideways.
- Frames can be rotated. Always pass on a, b, c of the located pose: posx up = posx(p.x, p.y, p.z + 100, p.a, p.b, p.c);
- Use movej with vel 60, acc 60 and movel with vel 150, acc 150. For the last part down to a slot and for lifting use vel 50, acc 50.
  Never exceed vel 250, acc 250 in movel or vel 60, acc 60 in movej.
- Call cam.locate for every slot you need at the start, before the robot moves. Never write coordinates of slots as numbers.
- The home pose is posj(0, 0, 90, 0, 90, 0). Start and end with a movej to it unless the task says where to stop.
- Open the gripper before going down to an object.
- Allowed C++: double/int/bool/posj/posx variables (posx p = posx(...);), arithmetic, if, for. No other includes, no std::, no arrays, no pointers, no other functions.
- Split the task into its parts in the order they are carried out, and put a comment above the code that carries out each part:
  // [number] "words copied from the task": what this code does
  Copy the words exactly as they are in the task, and write the explanation in the language of the task.
  Code that no words ask for gets a comment starting with // [prepare] or // [finish], or // [준비] or // [마무리] for a Korean task.

Rules for understanding the task:
- The task may be in any language. A frame is named by its letter, by its color, or by both: "A", "blue" and "blue A" are the same frame.
  If color and letter do not belong together, it cannot be done.
- "X -> Y" means: move objects from frame X to frame Y.
- A color alone is always a frame ("red -> green" is frame to frame). It is an object only when the task says so ("blue object", "흰 물체", "파란 원기둥").
- Without a number, move ALL objects of the source frame, so that it ends up empty. Move fewer only if the task says so ("1개만", "just one", or it names one object).
- Put objects only into slots that are empty at that moment. If the task does not name a slot, take the left one first, for the source and for the target.
- If the target has fewer empty slots than objects to move, do not move anything: it cannot be done.
- If the task has several steps, keep track of the slots after each step. An object may be put down in another free slot for a while if the task needs it.
- If the source is empty, or a named frame, slot or object does not exist or is not visible, or the task cannot be done with this API, do not substitute anything.
- When it cannot be done, output only this line, with the reason in the language of the task: cannot_do("short reason")

Output only the code with these comments, without other explanations.

Example state:
A (blue): left = empty, right = white object
B (red): left = empty, right = blue object
Example task: "A -> B"
#include "motion.h"

void motion(Robot& robot, Gripper& gripper, Cam& cam) {{
    // [prepare] home pose, positions of the slots
    posj home = posj(0, 0, 90, 0, 90, 0);
    posx from = cam.locate("A_right");
    posx to = cam.locate("B_left");
    posx from_up = posx(from.x, from.y, from.z + 100, from.a, from.b, from.c);
    posx to_up = posx(to.x, to.y, to.z + 100, to.a, to.b, to.c);

    // [prepare] go home and open the gripper
    robot.movej(home, 60, 60);
    gripper.open();

    // [1] "A -> B": pick up the only object of A, in the right slot
    robot.movel(from_up, 150, 150);
    robot.movel(from, 50, 50);
    gripper.close();
    robot.movel(from_up, 50, 50);

    // [1] "A -> B": release it in the left slot of B, the only empty one
    robot.movel(to_up, 150, 150);
    robot.movel(to, 50, 50);
    gripper.open();
    robot.movel(to_up, 50, 50);

    // [finish] go home
    robot.movej(home, 60, 60);
}}

Example task with the same state: "red A -> B"
cannot_do("frame A is blue, not red")

Current state:
{state}
Slot names for cam.locate: {slots}

Task: "{task}"
"""


def is_frames(scene: dict) -> bool:
    return scene.get("kind") == "frames"


def slots(scene: dict) -> dict:
    """칸 이름 → 들어 있는 물체의 색. 비었으면 None."""
    return {f"{name}_{side}": thing for name, f in sorted(scene["frames"].items()) for side, thing in f["slots"].items()}


def expect(scene: dict) -> dict:
    """제어PC 실행기가 움직이기 직전에 견줄 칸의 상태."""
    return {name: f["slots"] for name, f in scene["frames"].items()}


def prompt(task: str, scene: dict) -> str:
    def show(thing):
        return "empty" if thing is None else "object of unknown color" if thing == "unknown" else f"{thing} object"
    lines = [f"{name} ({f['color']}): " + ", ".join(f"{side} = {show(f['slots'][side])}" for side in ("left", "right"))
             for name, f in sorted(scene["frames"].items())]
    lines += [f"{name}: not visible, cannot be used" for name in sorted(scene.get("missing", {}))]
    return PROMPT.format(state="\n".join(lines), slots=", ".join(slots(scene)), task=task)


def describe(scene: dict) -> str:
    """화면에 보여 줄 칸의 상태."""
    names = {None: "빔", "blue": "파랑", "white": "흰색", "unknown": "색 모름"}
    lines = [f"{name} ({f['color']}): 왼쪽 {names.get(f['slots']['left'], f['slots']['left'])}, "
             f"오른쪽 {names.get(f['slots']['right'], f['slots']['right'])}" for name, f in sorted(scene["frames"].items())]
    return "\n".join(lines + [f"{name}: 쓸 수 없음 ({why})" for name, why in sorted(scene.get("missing", {}).items())])
