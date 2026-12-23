"""로봇 묶음용 코드의 모의 실행: 이 PC 에서 빌드해 로봇 없이 돌려 보고, 호출이 묶음의 규칙(rules.yaml) 안인지 본다.

check_fairino.check 를 통과한 코드만 넣는다. 두산 DRFL 코드는 dry_run_doosan.py 가 맡는다.
모의 실행 프로그램은 묶음이 준다 (dry_host.py 가 제조사 헤더에서 만든 모의 함수와 dry_host.cpp). 그 프로그램이 찍는 것:
  {"f": "이름/인자 개수", "tip": 부르기 전 손끝 자세 6값 또는 null, "joint": 관절 6값 또는 null, 인자 이름: 값 ...,
   "target_tip": 손끝 목표 6값, "line": 곧게 가는 이동, "target_joint": 관절 목표 6값, "unknown": 모르는 값을 읽음}
자세 6값의 뒤 셋은 그 로봇의 표현이고, 여기서는 묶음의 pose.axis_yaw 로만 푼다 (docs/05 의 4.2 의 3).

모의 실행이 아는 것과 모르는 것 (dry_run_doosan.py 와 같다):
- 손끝 자세는 좌표로 가는 이동 뒤에만 안다. 관절로 가는 이동 뒤에는 홈 자세이고 홈의 손끝 자세(home_tip)를 알 때만 안다.
- 모르는 값을 읽는 코드는 끝까지 따라가지 못한다. 그때는 Unverified 로 알리고, 값의 검사는 실행기가 한다.
- 관절 이동의 경로 높이(joint_path)는 실행기에서만 검사한다. 여기서는 관절 한계만 본다.
"""
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "windows" / "llm_node"))  # 로봇과 무관한 도구
import cross_build  # noqa: E402
import dry_run  # noqa: E402
import frames  # noqa: E402
from dry_run import BuildError, MotionError  # noqa: E402

HERE = Path(__file__).resolve().parent
WORDS = ("checks", "before")   # rules.yaml 의 args 에서 인자 이름이 아닌 칸


class Unverified(Exception):
    """모의 실행이 모르는 값에 달린 코드라 끝까지 확인하지 못했다. 코드가 틀렸다는 뜻은 아니다."""


def start_args(lim: dict) -> list[str]:
    """모의 실행이 시작할 때의 상태. 모르는 값은 nan"""
    nan = ["nan"] * 6
    return [*map(str, lim.get("start_joint") or nan), *map(str, lim.get("start_tip") or nan),
            *map(str, lim.get("home") or nan), *map(str, lim.get("home_tip") or nan)]


def trace(pack, code: str, scene: dict) -> list[dict]:
    """빌드하고 돌려서 호출 목록을 얻는다. 마지막의 end 는 뺀다. scene 의 limits 는 pack.limits() 를 거친 것"""
    env = dry_run.msvc_env()
    coords = []
    for group in ("objects", "places"):
        for name, p in scene[group].items():
            coords += [name, *map(str, [*p, 0][:4])]
    host = pack.dry_host
    with tempfile.TemporaryDirectory(prefix="motion_robot_") as tmp:
        (Path(tmp) / "motion_gen.cpp").write_text(code, encoding="utf-8")
        (Path(tmp) / host.STUBS).write_text(host.stubs(), encoding="utf-8")
        cl = next(Path(d) / "cl.exe" for d in env.get("PATH", env.get("Path", "")).split(";")
                  if d and (Path(d) / "cl.exe").exists())
        include = [cross_build.INCLUDE, *cross_build.pack_includes(pack.name), HERE, tmp]
        r = subprocess.run([str(cl), "/nologo", "/std:c++17", "/EHsc", "/utf-8", "/W0", *(f"/I{d}" for d in include),
                            "motion_gen.cpp", str(host.SOURCE), "/Fe:dry.exe"], cwd=tmp, env=env, capture_output=True)
        if r.returncode != 0:
            try:
                out = r.stdout.decode("utf-8")
            except UnicodeDecodeError:
                out = r.stdout.decode("mbcs", errors="replace")
            errors = [ln.replace(tmp + "\\", "") for ln in out.splitlines() if "error" in ln]
            raise BuildError("\n".join(errors[:8]) or out[-500:])
        try:
            r = subprocess.run([str(Path(tmp) / "dry.exe"), *start_args(scene["limits"]), *coords], capture_output=True,
                               text=True, encoding="utf-8", errors="replace", timeout=10)
        except subprocess.TimeoutExpired:
            raise MotionError("the program does not finish (endless loop)") from None
    calls = []
    for line in r.stdout.splitlines():
        if line.startswith("{"):
            calls.append(json.loads(line))
    if not calls or calls[-1]["f"] != "end":
        raise MotionError("the program crashed")
    end = calls.pop()
    if end["result"] != 0 or end["why"] != "ok":
        logs = [c["text"] for c in calls if c["f"] == "log"]
        raise MotionError("the program stopped early: " + (end["why"] if end["why"] != "ok" else "; ".join(logs)))
    return calls


# ---- 규칙 ----
def _in_workspace(n, f, p, lim, what="target"):
    for axis, val in zip("xyz", p[:3]):
        lo, hi = lim[axis]
        if val is None or not lo <= val <= hi:
            raise MotionError(f"step {n}: {f} {what} {axis}={val} mm is outside the workspace [{lo}, {hi}]")


def yaw_down(pack, p, lim):
    """그리퍼가 아래를 향하면 수직축 둘레의 회전각 [deg], 아니면 None. 규칙 파일의 gripper_down 과 같다"""
    if any(v is None for v in p[3:6]):
        return None
    tilt, yaw = pack.pose.axis_yaw(p[3:6])
    return yaw if tilt <= lim["tilt_max"] else None


def _gripper_down(pack, n, f, p, framed, lim):
    yaw = yaw_down(pack, p, lim)
    low, high = lim["yaw"] if framed else (-0.5, 0.5)  # 큐브 장면은 돌리지 않는다
    if yaw is None:
        raise MotionError(f"step {n}: {f}: the gripper must point down ({pack.pose.DOWN})")
    if not low - 1e-6 <= yaw <= high + 1e-6:
        raise MotionError(f"step {n}: {f}: the gripper is turned {yaw:.1f} deg about the vertical axis ({pack.pose.YAW}); "
                          f"it must be within {low:g} to {high:g}")


def _check_args(pack, n: int, call: dict, lim: dict) -> None:
    f = call["f"]
    for key, rule in pack.rules.get("args", {}).get(f, {}).items():
        if key in WORDS:
            continue
        if key not in call:  # 모의 함수는 숫자 인자를 모두 찍는다. 없으면 규칙의 인자 이름과 모의 함수가 어긋난 것이다
            raise KeyError(f"rules.yaml 의 args.{f}.{key} 를 모의 실행이 찍지 않았습니다")
        v = call[key]
        if v is None or isinstance(v, list):
            raise MotionError(f"step {n}: {f} {key} is not a number")
        if "equals" in rule:
            want = pack.robot[rule["equals"]] if isinstance(rule["equals"], str) else rule["equals"]
            if v != want:
                raise MotionError(f"step {n}: {f} {key} must be {want:g}, not {v:g}")
        if "max_speed" in rule:
            name = rule["max_speed"]
            top, speed, unit, arg_unit = lim[name], pack.to_speed(name, v), pack.unit(name), pack.value_unit(name)
            if not 0 < speed <= top + 1e-6:
                most = math.floor(pack.to_value(name, top) * 10) / 10
                is_ = "" if arg_unit == unit else f" is {speed:g} {unit}"
                raise MotionError(f"step {n}: {f} {key}={v:g} {arg_unit}{is_}; it must be above 0 and at most "
                                  f"{most:g} {arg_unit}" + ("" if arg_unit == unit else f" ({top:g} {unit})"))
        if "max" in rule and not 0 < v <= rule["max"]:
            raise MotionError(f"step {n}: {f} {key}={v:g} is out of range (above 0, at most {rule['max']})")
        if "range" in rule and not rule["range"][0] <= v <= rule["range"][1]:
            raise MotionError(f"step {n}: {f} {key}={v:g} is out of range ({rule['range'][0]} to {rule['range'][1]})")


def _check_named(pack, n: int, call: dict, scene: dict, notes: list) -> None:
    f, lim, framed = call["f"], scene["limits"], frames.is_frames(scene)
    travel = lim["travel_z"]
    tip, target, joints = call.get("tip"), call.get("target_tip"), call.get("target_joint")
    for check in pack.rules.get("args", {}).get(f, {}).get("checks", []):
        if check in ("workspace", "gripper_down", "no_low_sideways") and target is None:
            raise MotionError(f"step {n}: {f} has no target pose")
        if check == "joint_path":
            if joints is not None:
                limits = pack.robot["joint_limits"]
                for i, (q, low, high) in enumerate(zip(joints, limits["lower"], limits["upper"]), start=1):
                    if q is None or not low <= q <= high:
                        raise MotionError(f"step {n}: {f} joint {i} = {q} deg is outside the limit of {low} to {high}")
            home = lim.get("home")
            if joints is None or not home or any(abs(q - h) > 0.01 for q, h in zip(joints, home)):
                notes.append(f"step {n}: {f} 의 경로 높이는 실행기에서만 검사한다")
        elif check == "workspace":
            _in_workspace(n, f, target, lim)
        elif check == "gripper_down":
            _gripper_down(pack, n, f, target, framed, lim)
        elif check == "no_low_sideways":
            if tip and math.hypot(target[0] - tip[0], target[1] - tip[1]) > 5 and min(target[2], tip[2]) < travel:
                raise MotionError(f"step {n}: sideways move at z={min(target[2], tip[2]):g} mm would hit things; "
                                  f"go up to z >= {travel} first")
        else:
            raise KeyError(f"rules.yaml 의 이름 붙은 검사 {check} 가 모의 실행에 없습니다")


def _plain(pack, p, lim) -> list:
    """예전 분석(dry_run.analyze)에 넘길 자세: x, y, z 와 수직축 회전각. 그 분석은 (회전각, 180, 0) 을 아래로 본다"""
    yaw = yaw_down(pack, p, lim)
    if yaw is None:
        return [str(v) for v in p]
    return [str(v) for v in [*p[:3], round(0.0 if abs(yaw) < 0.5 else yaw, 3) + 0.0, 180, 0]]


def _linear_speed(pack, call: dict, lim: dict) -> float:
    """곧게 가는 이동의 속도 [mm/s]. 속도 규칙(max_speed)이 걸린 인자에서 읽는다"""
    for key, rule in pack.rules.get("args", {}).get(call["f"], {}).items():
        if key not in WORDS and "max_speed" in rule and isinstance(call.get(key), (int, float)):
            return pack.to_speed(rule["max_speed"], call[key])
    return lim["linear_speed"]


def analyze(pack, calls: list[dict], scene: dict) -> dict:
    """규칙을 확인한다. 벗어나면 MotionError. 모르는 값을 읽는 코드는 Unverified.
    돌려주는 것: pairs (집어서 놓은 쌍), notes (실행기에서만 검사하는 것), steps (화면에 보일 호출)"""
    lim, notes, legacy, steps = scene["limits"], [], [], []
    home = [str(v) for v in lim["home"]]
    forget = ["movej", *home, str(lim["joint_speed"]), str(lim["joint_speed"])]  # 예전 분석에서 지금 위치를 잊게 한다
    moved = False
    for n, call in enumerate(calls, start=1):
        f = call["f"]
        if f == "log":
            continue
        if f == "locate":
            if call.get("missing"):
                raise MotionError(f"step {n}: cam.locate does not know \"{call['name']}\"")
            steps.append(["locate", call["name"]])
            continue
        if f == "gripper":
            legacy.append(["gripper", str(int(call["close"]))])
            steps.append(["gripper", "close" if call["close"] else "open"])
            moved = True
            continue
        if f not in pack.allowed:
            raise MotionError(f"step {n}: {f} is not allowed: {pack.why_not(f)}")
        shown = {k: v for k, v in call.items() if k not in ("f", "tip", "joint", "unknown", "target_tip", "target_joint",
                                                             "line")}
        steps.append([f, json.dumps(shown, ensure_ascii=False)])
        for key, v in shown.items():  # 빈 포인터(0, nullptr)와 숫자가 아닌 값
            if v is None:
                raise MotionError(f"step {n}: {f} {key} is a null pointer or not a number; pass the address of a variable")
        if call.get("unknown"):
            raise Unverified(f"{n}번째 호출 {f}: 모의 실행이 모르는 값을 읽는다. 여기부터는 실행기에서 검사한다")
        _check_args(pack, n, call, lim)
        _check_named(pack, n, call, scene, notes)
        if f not in pack.moves:
            continue
        moved = True
        target = call.get("target_tip")
        if target and call.get("line"):
            v = str(_linear_speed(pack, call, lim))
            legacy.append(["movel", *_plain(pack, target, lim), v, v])
        else:
            legacy.append(forget)
            if target:  # 좌표로 끝나는 이동은 끝점을 알려 준다
                legacy.append(["movel", *_plain(pack, target, lim), str(lim["linear_speed"]), str(lim["linear_speed"])])
    pairs = dry_run.analyze(legacy, scene, pack.pose.ANGLES) if moved else []
    return {"pairs": pairs, "notes": notes, "steps": steps}
