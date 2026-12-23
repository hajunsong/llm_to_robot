"""생성된 C++ 를 이 PC 에서 빌드해 로봇 없이 돌려 보고, 나온 동작이 제한 안에 있는지 본다.

cpp_check.check 를 통과한 코드만 넣는다. 여기서 쓰는 좌표는 scene.yaml 의 모의 값이다.
"""
import functools
import math
import os
import subprocess
import tempfile
from pathlib import Path

import frames

HERE = Path(__file__).resolve().parent
INCLUDE = HERE.parents[1] / "motion" / "include"


class BuildError(ValueError):
    pass


class MotionError(ValueError):
    pass


@functools.lru_cache(maxsize=1)
def msvc_env() -> dict:
    """vcvars64.bat 을 한 번만 불러 컴파일러 환경을 얻는다."""
    base = Path(os.environ["ProgramFiles(x86)"]) / "Microsoft Visual Studio"
    root = subprocess.run(
        [str(base / "Installer" / "vswhere.exe"), "-products", "*", "-latest", "-property", "installationPath"],
        capture_output=True, text=True, check=True).stdout.strip()
    bat = Path(root) / "VC" / "Auxiliary" / "Build" / "vcvars64.bat"
    out = subprocess.run(f'cmd /s /c ""{bat}" >nul 2>nul && set"', capture_output=True, text=True, errors="replace",
                         check=True).stdout
    env = dict(line.split("=", 1) for line in out.splitlines() if "=" in line)
    env["VSLANG"] = "1033"  # 오류 문구를 영어로
    return env


def trace(code: str, scene: dict) -> list[list[str]]:
    """빌드하고 돌려서 호출된 동작 목록을 얻는다."""
    env = msvc_env()
    coords = []
    for group in ("objects", "places"):
        for name, p in scene[group].items():
            coords += [name, *map(str, [*p, 0][:4])]  # 회전각이 없으면 0
    with tempfile.TemporaryDirectory(prefix="motion_dry_") as tmp:
        src = Path(tmp) / "motion_gen.cpp"
        src.write_text(code, encoding="utf-8")
        cl = next(Path(d) / "cl.exe" for d in env.get("PATH", env.get("Path", "")).split(";")
                  if d and (Path(d) / "cl.exe").exists())
        r = subprocess.run([str(cl), "/nologo", "/std:c++17", "/EHsc", "/utf-8", f"/I{INCLUDE}", str(src),
                            str(HERE / "dry_run_host.cpp"), "/Fe:dry.exe"],
                           cwd=tmp, env=env, capture_output=True)
        if r.returncode != 0:
            try:  # cl 의 출력 인코딩은 실행 환경에 따라 다르다
                out = r.stdout.decode("utf-8")
            except UnicodeDecodeError:
                out = r.stdout.decode("mbcs", errors="replace")
            errors = [ln.replace(tmp + os.sep, "") for ln in out.splitlines() if "error" in ln]
            raise BuildError("\n".join(errors[:8]) or out[-500:])
        try:
            r = subprocess.run([str(Path(tmp) / "dry.exe"), *coords], capture_output=True, text=True,
                               encoding="utf-8", errors="replace", timeout=10)
        except subprocess.TimeoutExpired:
            raise MotionError("the program does not finish (endless loop)") from None
    lines = [ln.split(maxsplit=1) if ln.startswith("log ") else ln.split() for ln in r.stdout.splitlines() if ln]
    if not lines or lines[-1][0] != "end":
        raise MotionError("the program crashed")
    if lines[-1] != ["end", "0", "ok"]:
        raise MotionError("the program stopped early: " + " ".join(sum(lines[-2:], [])))
    return lines[:-1]


def nearest(pos, table, tol=10.0):
    for name, p in table.items():
        if math.hypot(pos[0] - p[0], pos[1] - p[1]) <= tol and abs(pos[2] - p[2]) <= tol:
            return name
    return None


def check_yaw(n, yaw, place, name, angles="a, b, c"):
    if abs(yaw - place[3]) > 1:
        raise MotionError(f"step {n}: the gripper is not turned like {name}; pass on {angles} of cam.locate(\"{name}\")")


def analyze(steps, scene, angles="a, b, c") -> list[tuple[str, str]]:
    """제한을 확인하고, 집어서 놓은 (물체, 위치) 쌍을 돌려준다. 제한을 벗어나면 MotionError.
    틀 장면에서는 쌍이 (꺼낸 칸, 넣은 칸) 이고, 칸이 비고 차는 것을 따라가며 확인한다.
    angles 는 오류 문구에 쓰는 자세 세 값의 이름이다 (로봇 묶음 경로는 그 로봇의 이름을 준다)."""
    framed, places = frames.is_frames(scene), scene["places"]
    # 지금 집을 수 있는 것. 틀 장면에서는 물체가 든 칸
    things = {s: places[s] for s, thing in frames.slots(scene).items() if thing} if framed else scene["objects"]
    yaw = 0.0
    lim = scene["limits"]
    pos, closed, holding, pairs = None, False, None, []
    opened = False  # 시작할 때 그리퍼가 열려 있는지 알 수 없으므로 gripper.open() 을 불러야 열린 것으로 본다
    if not any(s[0] != "log" for s in steps):
        raise MotionError("the program does not move the robot")
    for n, s in enumerate(steps, start=1):
        if s[0] == "movej":
            # 실행기도 정해진 자세가 아닌 movej 는 거부한다
            if any(abs(float(v) - h) > 0.01 for v, h in zip(s[1:7], lim["home"])):
                raise MotionError(f"step {n}: movej is only allowed to the home pose posj({', '.join(map(str, lim['home']))})")
            # 가속도의 상한은 속도와 같은 숫자를 쓴다
            if not all(0 < float(v) <= lim["joint_speed"] for v in s[7:9]):
                raise MotionError(f"step {n}: movej vel {s[7]} or acc {s[8]} is out of range (max {lim['joint_speed']})")
            pos = None
        elif s[0] == "movel":
            x, y, z, a, b, c, v, acc = map(float, s[1:9])
            for axis, val in (("x", x), ("y", y), ("z", z)):
                lo, hi = lim[axis]
                if not lo <= val <= hi:
                    raise MotionError(f"step {n}: {axis}={val:g} mm is outside the workspace [{lo}, {hi}]")
            if (b, c) != (180, 0) or not (-90 <= a <= 90 if framed else a == 0):
                raise MotionError(f"step {n}: the gripper must point down, a, b, c must be "
                                  + ("those of the located slot" if framed else "0, 180, 0"))
            if not (0 < v <= lim["linear_speed"] and 0 < acc <= lim["linear_speed"]):
                raise MotionError(f"step {n}: movel vel {v:g} or acc {acc:g} is out of range (max {lim['linear_speed']})")
            if pos and math.hypot(x - pos[0], y - pos[1]) > 5 and min(z, pos[2]) < lim["travel_z"]:
                raise MotionError(f"step {n}: sideways move at z={min(z, pos[2]):g} mm would hit things; "
                                  f"go up to z >= {lim['travel_z']} first")
            if framed and pos and abs(a - yaw) > 1 and min(z, pos[2]) < lim["travel_z"]:
                raise MotionError(f"step {n}: the gripper turns at z={min(z, pos[2]):g} mm; go up to z >= {lim['travel_z']} first")
            pos, yaw = (x, y, z), a
            target = nearest(pos, things)
            if framed and target and holding:
                raise MotionError(f"step {n}: {target} is not empty, the held object would hit the one in it")
            if target and not opened and not holding:
                raise MotionError(f"step {n}: the gripper goes down to {target} without being opened; "
                                  "call gripper.open() before going down")
        elif s[0] == "gripper":
            opened = s[1] == "0"
            if s[1] == "1" and not closed:
                holding = nearest(pos, things) if pos else None
                if not holding:
                    raise MotionError(f"step {n}: the gripper closes where there is no object")
                if framed:
                    check_yaw(n, yaw, places[holding], holding, angles)
                    del things[holding]
                closed = True
            elif s[1] == "0" and closed:
                place = nearest(pos, places, 12) if pos else None
                if not place:
                    raise MotionError(f"step {n}: {holding} is released where there is no place")
                if framed:
                    check_yaw(n, yaw, places[place], place, angles)
                    things[place] = places[place]
                pairs.append((holding, place))
                closed, holding = False, None
    if holding:
        raise MotionError(f"the program ends while holding {holding}")
    return pairs
