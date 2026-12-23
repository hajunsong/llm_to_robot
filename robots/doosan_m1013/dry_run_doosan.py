"""DRFL 코드의 모의 실행: 이 PC 에서 빌드해 로봇 없이 돌려 보고, 호출이 규칙(robots/doosan_m1013/rules.yaml) 안인지 본다.

check_doosan.check 를 통과한 코드만 넣는다. 우리 함수(robot.movel)를 쓰는 예전 코드는 dry_run.py 가 맡는다.

모의 실행이 아는 것과 모르는 것:
- 손끝 자세는 좌표로 가는 이동 뒤에만 안다. 관절로 가는 이동 뒤에는 홈 자세일 때만 안다 (팔 치수가 여기 없다).
- 모르는 자세를 읽는 코드는 끝까지 따라가지 못한다. 그때는 Unverified 로 알리고, 값의 검사는 실행기가 한다.
- 관절 이동의 경로 높이(joint_path)는 실행기에서만 검사한다. 여기서는 관절 한계만 본다.
"""
import functools
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
MOTION = HERE.parents[1] / "motion"
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "windows" / "llm_node"))  # 로봇과 무관한 도구
import dry_run  # noqa: E402
import frames  # noqa: E402
import header_doosan  # noqa: E402
from dry_run import BuildError, MotionError  # noqa: E402

JOINT_LIMIT = [360, 360, 160, 360, 360, 360]  # M1013 [deg]. 실행기의 scene.cpp 와 같다

# 상태를 바꾸거나 읽는 C 함수: (찍은 뒤 실행할 문장, 돌려줄 식). 없는 함수는 zero() 를 돌려준다
HOOKS = {
    "_movej": ("to_joint(fTargetPos, eMoveMode);", ""),
    "_movej_ex": ("to_joint(fTargetPos, eMoveMode);", ""),
    "_movel": ("to_tip(fTargetPos, eMoveMode, eMoveReference);", ""),
    "_movejx": ("to_tip(fTargetPos, eMoveMode, eMoveReference);", ""),
    "_movejx_ex": ("to_tip(fTargetPos, eMoveMode, eMoveReference);", ""),
    "_movec": ("to_tip(fTargetPos[1], eMoveMode, eMoveReference);", ""),
    "_movesj": ("if (nPosCount > 0) to_joint(fTargetPos[nPosCount - 1], eMoveMode);", ""),
    "_movesj_ex": ("if (nPosCount > 0) to_joint(fTargetPos[nPosCount - 1], eMoveMode);", ""),
    "_movesx": ("if (nPosCount > 0) to_tip(fTargetPos[nPosCount - 1], eMoveMode, eMoveReference);", ""),
    "_moveb": ("if (nPosCount > 0) to_tip(tTargetPos[nPosCount - 1]._fTargetPos[tTargetPos[nPosCount - 1]._iBlendType"
               " == 1 ? 1 : 0], eMoveMode, eMoveReference);", ""),
    "_move_spiral": ("lose_pose();", ""),
    "_move_spiral_ex": ("lose_pose();", ""),
    "_get_current_posx": ("", "task_pose()"),
    "_get_desired_posx": ("", "task_pose()"),
    "_get_current_posj": ("", "joint_pose()"),
    "_get_desired_posj": ("", "joint_pose()"),
    "_get_current_pose": ("", "space_pose(int({arg0}))"),
    "_ikin": ("", "ikin_result()"),  # 부를 때마다 같은 버퍼, 값은 호출 번호 (dry_host_doosan.cpp)
}


class Unverified(Exception):
    """모의 실행이 모르는 값에 달린 코드라 끝까지 확인하지 못했다. 코드가 틀렸다는 뜻은 아니다."""


@functools.lru_cache(maxsize=1)
def rules() -> dict:
    return yaml.safe_load((HERE / "rules.yaml").read_text(encoding="utf-8"))


@functools.lru_cache(maxsize=1)
def allowed() -> frozenset:
    return frozenset(name for group in rules()["allow"].values() for name in group["functions"])


@functools.lru_cache(maxsize=1)
def denied() -> dict:
    """금지한 함수 이름 → 이유"""
    return {name: group["reason"] for group in rules()["deny"].values() for name in group["functions"]}


@functools.lru_cache(maxsize=1)
def stubs() -> str:
    """허용한 함수가 부르는 C 함수의 모의 구현. 인자를 헤더의 이름으로 찍는다."""
    methods, cfunctions = header_doosan.methods(), header_doosan.cfunctions()
    out = ["namespace DRAFramework {", 'extern "C" {',
           "LPROBOTCONTROL _CreateRobotControl() { return (LPROBOTCONTROL)1; }",
           "void _DestroyRobotControl(LPROBOTCONTROL) {}",
           "LPROBOTCONTROL _create_robot_control_udp() { return (LPROBOTCONTROL)1; }",
           "void _destroy_robot_control_udp(LPROBOTCONTROL) {}"]
    done = set()
    for name in sorted(allowed()):
        for method in methods[name]:
            cfunc = method.cfunc
            if cfunc in done or cfunc not in cfunctions:
                continue
            done.add(cfunc)
            ret, args = cfunctions[cfunc]
            names = {a.name for a in args}
            body = [f'begin("{name}");']
            for a in args[1:]:
                pointer = "*" in a.type or a.type.startswith("LP")
                if a.type == "float" and len(a.dims) == 2:
                    rows = "nPosCount" if a.dims[0].startswith("MAX_") and "nPosCount" in names else a.dims[0]
                    body.append(f'arr2("{a.name}", &{a.name}[0][0], {rows}, {a.dims[1]});')
                elif a.type == "float" and len(a.dims) == 1:
                    body.append(f'arr("{a.name}", {a.name}, {a.dims[0]});')
                elif a.type == "MOVE_POSB" and a.dims and "nPosCount" in names:
                    body.append(f'posb("{a.name}", {a.name}, nPosCount);')
                elif "char" in a.type and pointer:
                    body.append(f'text("{a.name}", {a.name});')
                elif not a.dims and not pointer and a.name:
                    body.append(f'num("{a.name}", double({a.name}));')
            after, value = HOOKS.get(cfunc, ("", ""))
            value = value.format(arg0=args[1].name if len(args) > 1 else "0") or f"zero<{ret}>()"
            if value == "task_pose()" and ret == "LPROBOT_POSE":  # 손끝 자세를 관절과 같은 구조체로 돌려주는 함수
                value = "space_pose(ROBOT_SPACE_TASK)"
            if ret == "void":
                body += [after, "end_();"]
            else:
                body += [after, f"{ret} result_ = {value};", "end_();", "return result_;"]
            params = ", ".join(a.text() for a in args)
            out.append(f"{ret} {cfunc}({params}) {{ " + " ".join(b for b in body if b) + " }")
    return "\n".join(out + ["}", "}"]) + "\n"


def start_args(scene: dict) -> list[str]:
    """모의 실행이 시작할 때의 상태. 모르는 값은 nan"""
    lim = scene["limits"]
    nan = ["nan"] * 6
    return [*map(str, lim.get("start_joint") or nan), *map(str, lim.get("start_tip") or nan),
            *map(str, lim["home"]), *map(str, lim.get("home_tip") or nan)]


def trace(code: str, scene: dict) -> list[dict]:
    """빌드하고 돌려서 호출 목록을 얻는다. 마지막의 end 는 뺀다."""
    env = dry_run.msvc_env()
    coords = []
    for group in ("objects", "places"):
        for name, p in scene[group].items():
            coords += [name, *map(str, [*p, 0][:4])]
    with tempfile.TemporaryDirectory(prefix="motion_drfl_") as tmp:
        (Path(tmp) / "motion_gen.cpp").write_text(code, encoding="utf-8")
        (Path(tmp) / "stubs_doosan.inc").write_text(stubs(), encoding="utf-8")
        cl = next(Path(d) / "cl.exe" for d in env.get("PATH", env.get("Path", "")).split(";")
                  if d and (Path(d) / "cl.exe").exists())
        r = subprocess.run([str(cl), "/nologo", "/std:c++17", "/EHsc", "/utf-8", "/W0", f"/I{MOTION / 'include'}", f"/I{HERE / 'include'}",
                            f"/I{header_doosan.DEFAULT_INCLUDE}", f"/I{tmp}", "motion_gen.cpp",
                            str(HERE / "dry_host_doosan.cpp"), "/Fe:dry.exe"], cwd=tmp, env=env, capture_output=True)
        if r.returncode != 0:
            try:
                out = r.stdout.decode("utf-8")
            except UnicodeDecodeError:
                out = r.stdout.decode("mbcs", errors="replace")
            errors = [ln.replace(tmp + "\\", "") for ln in out.splitlines() if "error" in ln]
            raise BuildError("\n".join(errors[:8]) or out[-500:])
        try:
            r = subprocess.run([str(Path(tmp) / "dry.exe"), *start_args(scene), *coords], capture_output=True,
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
def _enum_value(name: str):
    for values in header_doosan.enums().values():
        if name in values:
            return values[name]
    raise KeyError(name)


def _in_workspace(n, f, p, lim, what="target"):
    for axis, val in zip("xyz", p[:3]):
        lo, hi = lim[axis]
        if not lo <= val <= hi:
            raise MotionError(f"step {n}: {f} {what} {axis}={val:g} mm is outside the workspace [{lo}, {hi}]")


def yaw_down(p, lim):
    """그리퍼가 아래를 향하면 수직축 둘레의 회전각 [deg], 아니면 None. 규칙 파일의 gripper_down 과 같은 계산이다.
    R = Rz(a) Ry(b) Rz(c). 손끝 축은 R 의 셋째 열, 회전각은 atan2(-R[1][0], -R[0][0]) (b 가 180 이면 a - c)"""
    a, b, c = (math.radians(v) for v in p[3:6])
    if math.degrees(math.acos(max(-1.0, min(1.0, -math.cos(b))))) > lim.get("tilt_max", rules()["limits"]["tilt_max"]):
        return None
    r00 = math.cos(a) * math.cos(b) * math.cos(c) - math.sin(a) * math.sin(c)
    r10 = math.sin(a) * math.cos(b) * math.cos(c) + math.cos(a) * math.sin(c)
    return math.degrees(math.atan2(-r10, -r00))


def _gripper_down(n, f, p, framed, lim):
    yaw = yaw_down(p, lim)
    low, high = lim.get("yaw", rules()["limits"]["yaw"]) if framed else (-0.5, 0.5)  # 큐브 장면은 돌리지 않는다
    if yaw is None:
        raise MotionError(f"step {n}: {f}: the gripper must point down (b = 180)")
    if not low - 1e-6 <= yaw <= high + 1e-6:
        raise MotionError(f"step {n}: {f}: the gripper is turned {yaw:.1f} deg about the vertical axis (a - c); "
                          f"it must be within {low:g} to {high:g}")


def _arc(start, via, end, full: bool) -> list:
    """세 점을 지나는 원 위의 점들. 한 줄 위에 있으면 세 점만 돌려준다"""
    a, b, c = (tuple(p[:3]) for p in (start, via, end))
    sub = lambda u, v: tuple(x - y for x, y in zip(u, v))  # noqa: E731
    dot = lambda u, v: sum(x * y for x, y in zip(u, v))  # noqa: E731
    cross = lambda u, v: (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])  # noqa: E731
    ab, ac = sub(b, a), sub(c, a)
    normal = cross(ab, ac)
    nn = dot(normal, normal)
    if nn < 1e-6:
        return [a, b, c]
    # 외심
    to_center = tuple((dot(ab, ab) * x - dot(ac, ac) * y) / (2 * nn)
                      for x, y in zip(cross(ac, normal), cross(ab, normal)))
    center = tuple(x + y for x, y in zip(a, to_center))
    u = sub(a, center)
    radius = math.sqrt(dot(u, u))
    scale = math.sqrt(nn)
    unit = tuple(x / scale for x in normal)
    v = cross(unit, u)  # a 에서 b 쪽으로 도는 방향

    def angle(p):
        d = sub(p, center)
        return math.atan2(dot(d, v) / radius, dot(d, u) / radius) % (2 * math.pi)

    sweep = 2 * math.pi if full else angle(c)
    if not full and angle(b) > sweep:  # 반대 방향으로 돈다
        v, sweep = tuple(-x for x in v), 2 * math.pi - sweep
    return [tuple(center[i] + math.cos(t) * u[i] + math.sin(t) * v[i] for i in range(3))
            for t in (sweep * k / 36 for k in range(37))]


def _check_call(n: int, call: dict, scene: dict, notes: list) -> None:
    f, lim, framed = call["f"], scene["limits"], frames.is_frames(scene)
    travel = lim["travel_z"]
    spec = rules().get("args", {}).get(f, {})
    for key, rule in spec.items():
        if key in ("checks", "before"):
            continue
        name, _, index = key.partition("[")
        if name not in call or call[name] is None:
            continue
        values = call[name]
        if index:
            values = [values[int(index[:-1])]] if isinstance(values, list) else [values]
        elif not isinstance(values, list):
            values = [values]
        for v in values:
            if v is None:
                raise MotionError(f"step {n}: {f} {key} is not a number")
            if "max" in rule:
                top = lim[rule["max"]] if isinstance(rule["max"], str) else rule["max"]
                if not 0 < v <= top:
                    raise MotionError(f"step {n}: {f} {key}={v:g} is out of range (above 0, at most {top})")
            if "range" in rule:
                low, high = rule["range"]
                if not low <= v <= high:
                    raise MotionError(f"step {n}: {f} {key}={v:g} is out of range ({low} to {high})")
            if "equals" in rule:
                want = _enum_value(rule["equals"]) if isinstance(rule["equals"], str) else rule["equals"]
                if v != want:
                    raise MotionError(f"step {n}: {f} {name} must be {rule['equals']}")

    tip = call.get("tip")
    for check in spec.get("checks", []):
        if check == "joint_path":
            rows = call["fTargetPos"] if f == "movesj" else [call["fTargetPos"]] if f == "movej" else []
            for row in rows:
                for i, (q, top) in enumerate(zip(row, JOINT_LIMIT), start=1):
                    if q is None or abs(q) > top:
                        raise MotionError(f"step {n}: {f} joint {i} = {q} deg is outside the limit of +-{top}")
            # 이어진 두 점이 같으면 ikin 결과를 나중에 한꺼번에 읽은 코드다 (가상 로봇에서 마지막 점으로만 갔다, 2026-12-21)
            for i, (a, b) in enumerate(zip(rows, rows[1:]), start=1):
                if a == b:
                    raise MotionError(f"step {n}: {f} points {i} and {i + 1} are the same joint pose. ikin returns a pointer "
                                      "to one buffer that the next ikin call overwrites: copy _fPosition into your own "
                                      "array right after each ikin call, before calling ikin again")
            if f != "movej" or any(abs(q - h) > 0.01 for q, h in zip(call["fTargetPos"], lim["home"])):
                notes.append(f"step {n}: {f} 의 경로 높이는 실행기에서만 검사한다")
        elif check == "workspace":
            _in_workspace(n, f, call["fTargetPos"], lim)
        elif check == "gripper_down":
            _gripper_down(n, f, call["fTargetPos"], framed, lim)
        elif check == "no_low_sideways":
            p = call["fTargetPos"]
            if tip and math.hypot(p[0] - tip[0], p[1] - tip[1]) > 5 and min(p[2], tip[2]) < travel:
                raise MotionError(f"step {n}: sideways move at z={min(p[2], tip[2]):g} mm would hit things; "
                                  f"go up to z >= {travel} first")
        elif check == "curve_in_workspace":
            if f == "moveb":
                points = [p for seg in call["tTargetPos"] for p in (seg["pos"][:2] if seg["type"] == 1 else seg["pos"][:1])]
            else:
                points = call["fTargetPos"]
            if not tip:
                raise MotionError(f"step {n}: {f} starts where the fingertip position is not known; "
                                  "go to a known pose with movel first")
            path = [tuple(tip[:3])] + [tuple(p[:3]) for p in points]
            if f == "movec":
                path += _arc(tip, points[0], points[1], bool(call.get("fTargetAngle1")))
            for p in points:
                _gripper_down(n, f, p, framed, lim)
            for p in path:
                _in_workspace(n, f, p, lim, "path point")
                if p[2] < travel:
                    raise MotionError(f"step {n}: {f} passes z={p[2]:g} mm; curved moves must stay at z >= {travel}")
        elif check == "envelope_in_workspace":
            if not tip:
                raise MotionError(f"step {n}: {f} starts where the fingertip position is not known; "
                                  "go to a known pose with movel first")
            if f == "move_periodic":
                reach = [abs(a) for a in call["fAmplitude"][:3]]
            else:
                size = max(abs(call.get("fMaximuRadius") or 0), abs(call.get("fMaximumLength") or 0),
                           *(abs(v) for v in call.get("fTargetPos") or [0]))
                reach = [size] * 3
                if call.get("eTaskAxis") == _enum_value("TASK_AXIS_Z"):
                    # 그리퍼가 아래를 보므로 툴 기준이든 베이스 기준이든 z 축은 수직이다: 옆으로는 반지름, 위아래로는 길이
                    radius = abs(call.get("fMaximuRadius") or 0)
                    reach = [radius, radius, abs(call.get("fMaximumLength") or 0)]
            for sign in (-1, 1):
                p = [tip[i] + sign * reach[i] for i in range(3)]
                _in_workspace(n, f, p, lim, "reach")
                if p[2] < travel:
                    raise MotionError(f"step {n}: {f} would reach z={p[2]:g} mm; it must stay at z >= {travel}")
        elif check == "periodic_speed":
            if any(a != 0 for a in call["fAmplitude"][3:]):
                raise MotionError(f"step {n}: {f} must not rotate: amplitudes 4 to 6 must be 0")
            for a, t in zip(call["fAmplitude"][:3], call["fPeriodic"][:3]):
                if a != 0 and (t <= 0 or 2 * math.pi * abs(a) / t > lim["linear_speed"]):
                    raise MotionError(f"step {n}: {f} amplitude {a:g} mm with period {t:g} s is faster than "
                                      f"{lim['linear_speed']} mm/s")
        else:
            raise KeyError(f"rules.yaml 의 이름 붙은 검사 {check} 가 모의 실행에 없습니다")


def _plain(p, lim) -> list:
    """예전 분석(dry_run.analyze)에 넘길 자세. 같은 자세를 (회전각, 180, 0) 으로 적는다"""
    yaw = yaw_down(p, lim)
    if yaw is not None and abs(yaw) < 0.5:
        yaw = 0.0
    return [str(v) for v in ([*p[:3], round(yaw, 3) + 0.0, 180, 0] if yaw is not None else p)]


def analyze(calls: list[dict], scene: dict) -> dict:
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
        if f not in allowed():
            raise MotionError(f"step {n}: {f} is not allowed")
        shown = {k: v for k, v in call.items() if k not in ("f", "tip", "joint", "unknown")}
        steps.append([f, json.dumps(shown, ensure_ascii=False)])
        if call.get("unknown"):
            raise Unverified(f"{n}번째 호출 {f}: 모의 실행이 모르는 자세를 읽는다. 여기부터는 실행기에서 검사한다")
        _check_call(n, call, scene, notes)
        if f not in rules()["allow"]["motion"]["functions"]:
            continue
        moved = True
        if f == "movel":
            p, v, a = call["fTargetPos"], call["fTargetVel"][0], call["fTargetAcc"][0]
            legacy.append(["movel", *_plain(p, lim), str(v), str(a)])
        else:
            legacy.append(forget)
            end = None  # 좌표로 끝나는 이동은 끝점을 알려 준다
            if f == "movejx":
                end = call["fTargetPos"]
            elif f in ("movec", "movesx") and call["fTargetPos"]:
                end = call["fTargetPos"][-1]
            if end:
                legacy.append(["movel", *_plain(end, lim), str(lim["linear_speed"]), str(lim["linear_speed"])])
    pairs = dry_run.analyze(legacy, scene) if moved else []
    return {"pairs": pairs, "notes": notes, "steps": steps}
