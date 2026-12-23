"""로봇 묶음(robots/<이름>/, docs/05 의 4)을 읽는다. generate_fairino.py, check_fairino.py, dry_run_fairino.py 가 쓴다.

묶음에서 읽는 것:
- robot.yaml (값: 클래스 이름, 관절 한계, tool·user, speed, limits, home, observe, scene),
  rules.yaml (함수 허용·금지, 인자 규칙, 속도와 자세의 제한), prompt.md (프롬프트의 로봇 문단과 예시)
- manual.py: functions(), structs(), card(열쇠), catalog(열쇠들)   함수 설명
- check_rules.py: allowed(), denied_why(열쇠)                       규칙 파일 읽기
- pose.py: axis_yaw(자세의 각도 셋), ANGLES, DOWN, YAW              자세 표현
- dry_host.py: stubs(), SOURCE, STUBS                               모의 실행 프로그램

함수의 열쇠는 "이름/인자 개수" 다. 이 파일과 이것을 쓰는 공통 코드에는 로봇의 이름·함수·숫자를 적지 않는다.
"""
import functools
import importlib
import math
import re
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
FRAMES = ROOT / "linux" / "config" / "frames.yaml"   # 틀·칸·원기둥의 치수 (로봇과 무관, 인식 Node 와 실행기가 쓰는 파일)
# 묶음의 칸 이름 → 모듈 이름
MODULES = {"manual": "manual_fairino", "check_rules": "check_rules_fairino", "pose": "pose_fairino",
           "dry_host": "dry_host_fairino"}


class Pack:
    def __init__(self, name: str):
        self.name = name
        self.folder = ROOT / "robots" / name
        if not (self.folder / "robot.yaml").exists():
            raise FileNotFoundError(f"로봇 묶음이 없습니다: {self.folder}")
        self.robot = self._yaml("robot.yaml")
        self.rules = self._yaml("rules.yaml")
        # 묶음의 모듈은 서로를 이름만으로 불러온다 (import manual). 그래서 한 프로세스에서는 묶음 하나만 읽는다
        sys.path.insert(0, str(self.folder))
        for slot, module in MODULES.items():
            loaded = importlib.import_module(module)
            if Path(loaded.__file__).resolve().parent != self.folder:
                raise RuntimeError(f"{module} 이 다른 곳에서 먼저 읽혔습니다: {loaded.__file__} (한 프로세스에서 묶음 하나만 읽습니다)")
            setattr(self, slot, loaded)

    def _yaml(self, name: str) -> dict:
        return yaml.safe_load((self.folder / name).read_text(encoding="utf-8"))

    # ---- 함수 ----
    @property
    def cls(self) -> str:
        """생성 코드가 받는 로봇 클래스의 이름"""
        return self.robot["sdk"]["class"]

    @functools.cached_property
    def allowed(self) -> frozenset:
        return frozenset(self.check_rules.allowed(self.rules))

    @functools.cached_property
    def moves(self) -> frozenset:
        return frozenset(self.rules["allow"]["motion"]["functions"])

    def keys(self, name: str) -> list:
        """그 이름이나 열쇠에 맞는 허용한 함수의 열쇠들"""
        return sorted(k for k in self.allowed if name in (k, k.split("/")[0]))

    def why_not(self, key: str) -> str:
        """허용하지 않은 열쇠의 까닭"""
        why = self.check_rules.denied_why(key, self.rules)
        return why[1] if why else "허용 목록에 없다"

    def why_not_name(self, name: str):
        """이름으로 본다 (인자 개수는 기본값 때문에 코드만 보고 알 수 없다).
        그 이름의 함수 가운데 허용한 것이 있으면 None, 모두 금지면 까닭, 헤더에 없는 이름이면 ''"""
        if self.keys(name):
            return None
        table = self.manual.functions()
        same = [k.lstrip("!") for k in table if k.lstrip("!").split("/")[0] == name]
        return self.why_not(same[0]) if same else ""

    @functools.cached_property
    def types(self) -> frozenset:
        """제조사 헤더의 묶음(struct) 이름"""
        return frozenset(self.manual.structs())

    @functools.cached_property
    def fields(self) -> frozenset:
        """묶음의 칸 이름. 생성 코드가 .이름 으로 읽고 쓸 수 있는 것"""
        names = set()
        for decls in self.manual.structs().values():
            for decl in decls:
                m = re.search(r"(\w+)\s*(?:\[[^\]]*\]\s*)*(?:=.*)?$", decl)
                if m:
                    names.add(m.group(1))
        return frozenset(names)

    def card(self, key: str) -> str:
        """프롬프트에 넣을 함수 설명. 규칙 파일의 hints 를 끝에 붙인다"""
        text = self.manual.card(key)["text"]
        hint = self.rules.get("hints", {}).get(key)
        return text + ("\nNote, this overrides the description above: " + hint if hint else "")

    # ---- 장면과 제한 ----
    def scene(self) -> dict:
        """틀 장면의 모의 좌표. 다른 PC 없이 시험할 때 쓴다 (형식은 scene_frames.yaml 과 같고 limits 는 limits() 가 채운다).
        robot.yaml 의 scene (띄울 때의 틀 자리와 물체) 과 frames.yaml (칸의 자리, 집는 높이) 로 만든다.
        칸의 자리 = 틀 중심 + Rz(방향)·칸, 회전각 = 방향 - 90, 집는 높이는 실행기(config.cpp 의 tip_height)와 같은 식이다"""
        robot, config = self.robot["scene"], yaml.safe_load(FRAMES.read_text(encoding="utf-8"))
        width, drop = config["object"]["diameter"], config["finger"]["drop"]
        i = next(i for i in range(1, len(drop)) if drop[i][0] >= width)
        share = (width - drop[i - 1][0]) / (drop[i][0] - drop[i - 1][0])
        z = (robot["table"]["top"] + config["markers"]["top"] + config["finger"]["clearance"]
             + drop[i - 1][1] + share * (drop[i][1] - drop[i - 1][1]))
        held = {tuple(where): name.split("_")[0] for name, where in robot["start"]["objects"].items()}
        frames, places = {}, {}
        for name in robot["frames"]:
            x, y, yaw = robot["start"]["frames"][name]
            c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            frames[name] = {"color": config["frames"][name]["color"],
                            "slots": {side: held.get((name, side)) for side in config["slots"]}}
            for side, (sx, sy) in config["slots"].items():
                places[f"{name}_{side}"] = [round(x + c * sx - s * sy, 1), round(y + s * sx + c * sy, 1), round(z, 1), yaw - 90]
        return {"kind": "frames", "frames": frames, "missing": {}, "objects": {}, "places": places}

    def limits(self, given: dict = None) -> dict:
        """뒤의 것이 먼저다: rules.yaml 의 limits (속도, 자세) → robot.yaml 의 limits (작업 범위), home, observe → 받은 장면.
        so 가 시작될 때의 자세(start_joint)는 관찰 자세다. 홈과 관찰 자세의 손끝 자세 6값은 robot.yaml 에
        home_tip, observe_tip 이 있으면 쓰고, 없으면 모의 실행이 모르는 값이다"""
        robot = self.robot
        own = {"home": robot.get("home"), "start_joint": robot.get("observe"), "home_tip": robot.get("home_tip"),
               "start_tip": robot.get("observe_tip")}
        return {**self.rules.get("limits", {}), **robot.get("limits", {}), **{k: v for k, v in own.items() if v},
                **(given or {})}

    # ---- 속도 인자의 단위 (docs/05 의 4.2 의 4: 규칙은 mm/s, deg/s 로 적고 로봇의 단위는 묶음이 바꾼다) ----
    def _full(self, limit: str):
        """속도 인자 100 % 의 속도. robot.yaml 에 speed 가 없으면 인자가 이미 mm/s, deg/s 다 (None)"""
        speed = self.robot.get("speed")
        return speed[limit.replace("_speed", "_max")] * speed.get("global", 100) / 100 if speed else None

    def unit(self, limit: str) -> str:
        return "mm/s" if limit.startswith("linear") else "deg/s"

    def to_speed(self, limit: str, value: float) -> float:
        """속도 인자의 값 → mm/s 또는 deg/s. limit 은 규칙의 이름 (linear_speed, joint_speed)"""
        full = self._full(limit)
        return value if full is None else value / 100 * full

    def to_value(self, limit: str, speed: float) -> float:
        """mm/s 또는 deg/s → 속도 인자에 쓸 값"""
        full = self._full(limit)
        return speed if full is None else speed / full * 100

    def value_unit(self, limit: str) -> str:
        return self.unit(limit) if self._full(limit) is None else "%"

    # ---- 프롬프트 ----
    @functools.cached_property
    def prompt(self) -> dict:
        """prompt.md 를 '## 이름' 줄로 나눈 것"""
        text = re.sub(r"<!--.*?-->", "", (self.folder / "prompt.md").read_text(encoding="utf-8"), flags=re.S)
        parts = re.split(r"(?m)^## +(\w+)[ \t]*\n", text)
        return {name: body.strip("\n") for name, body in zip(parts[1::2], parts[2::2])}


@functools.lru_cache(maxsize=None)
def load(name: str) -> Pack:
    return Pack(name)
