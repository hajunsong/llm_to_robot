"""모의 실행에 쓰는 FRRobot 함수의 모의 구현을 SDK 헤더에서 만든다. dry_run_fairino.py 가 쓴다.

- 만드는 함수: unsupported.yaml 의 supported 전부 (전달 코드가 있는 것과 같다). 금지한 함수도 만들어 두어야
  이름이 겹치는 함수(MoveJ/11)를 부른 코드가 링크 오류가 아니라 규칙의 까닭으로 거부된다.
- 모의 함수는 열쇠(이름/인자 개수)와 인자를 찍고 0 을 돌려준다. 구조체 인자는 내용을 찍는다 (JointPos, DescPose, ExaxisPos).
  출력 인자(주석의 [out])는 찍지 않고 0 으로 채운다.
- HOOKS: 상태를 바꾸거나 읽는 함수가 찍은 뒤 실행할 문장 (dry_host.cpp 의 함수). 값을 알 수 없는 읽기는 nan 과
  "unknown" 을 남겨 모의 실행이 Unverified 로 알린다.

사용: python dry_host.py   만든 글을 출력한다
"""
import functools
import re
import sys
from pathlib import Path

import yaml

import manual_fairino as manual

HERE = Path(__file__).resolve().parent
SOURCE = HERE / "dry_host_fairino.cpp"       # 모의 실행 프로그램
STUBS = "robot_stubs.inc"            # SOURCE 가 포함하는 이름

NUMBER = {"int", "float", "double", "bool", "uint8_t", "int8_t", "uint16_t", "int16_t", "uint32_t", "int32_t",
          "unsigned int", "long", "short", "size_t"}
PRINT = {"JointPos": "host::joint", "DescPose": "host::pose", "ExaxisPos": "host::axis"}   # 형 → dry_host.cpp 의 찍는 함수

# 열쇠 → 인자를 찍은 뒤 실행할 문장. 인자 이름은 헤더의 것, host:: 는 dry_host.cpp, dry:: 는 dry_host_fairino.h 의 함수
HOOKS = {
    "MoveJ/10": "host::move_joint(joint_pos);",
    "MoveL/16": "host::move_tip(desc_pos, true);",
    "MoveCart/8": "host::move_tip(desc_pos, false);",
    "GetActualJointPosDegree/2": "host::now_joint(jPos);",
    "GetActualTCPPose/2": "host::now_tip(desc_pos);",
    "GetActualToolFlangePose/2": "host::unknown_pose(desc_pos);",   # 손끝에서 플랜지까지의 거리는 재기 전이다
    "GetForwardKin/2": "host::forward(joint_pos, desc_pos);",
    "GetInverseKin/4": "host::unknown_joint(joint_pos);",
    "GetInverseKinRef/4": "host::unknown_joint(joint_pos);",
    "GetInverseKinHasSolution/4": "host::set(result, 1); dry::unknown();",
    "GetJointSoftLimitDeg/3": "host::fill(negative, kLower, 6); host::fill(positive, kUpper, 6);",
    "GetActualTCPNum/2": "host::set(id, kTool);",
    "GetActualWObjNum/2": "host::set(id, kUser);",
}


def _declare(kind: str, name: str) -> str:
    m = re.match(r"(.*?)\s*((?:\[[^\]]*\])+)$", kind)
    return f"{m.group(1)} {name}{m.group(2)}" if m else f"{kind} {name}"


def _body(f) -> list:
    lines = [f'dry::begin("{f.key}");']
    fills = []
    for kind, name, _ in f.args:
        out = f.params.get(name, ("in", ""))[0] == "out"
        base = kind.replace("const ", "").rstrip("*& ").strip()
        m = re.match(r"(.*?)\s*\[(\d+)\]$", kind)
        if m and m.group(1) in NUMBER:                     # float speed[6]
            lines.append("" if out else f'dry::arr("{name}", {name}, {m.group(2)});')
            if out:
                fills.append(f"for (int i_ = 0; {name} && i_ < {m.group(2)}; ++i_) {name}[i_] = 0;")
        elif kind in NUMBER:
            lines.append(f'dry::num("{name}", double({name}));')
        elif base in NUMBER and kind.endswith("&"):
            lines.append(f"{name} = 0;" if out else f'dry::num("{name}", double({name}));')
        elif base in NUMBER and kind.endswith("*") and out:
            fills.append(f"if ({name}) *{name} = 0;")
        elif base in PRINT and "[" not in kind:
            pointer = kind.endswith("*")
            if not out:
                lines.append(f'{PRINT[base]}("{name}", {"" if pointer else "&"}{name});')
            elif pointer:
                fills.append(f"if ({name}) *{name} = {base}{{}};")
    return [ln for ln in lines if ln] + ([] if f.key in HOOKS else fills) + [HOOKS.get(f.key, "")]


@functools.lru_cache(maxsize=1)
def stubs() -> str:
    """STUBS 에 쓸 글: supported 의 함수마다 모의 구현 하나"""
    robot, table = manual.robot(), manual.functions()
    supported = yaml.safe_load((HERE / "unsupported.yaml").read_text(encoding="utf-8"))["supported"]
    limits = robot["joint_limits"]
    out = ["// dry_host.py 가 만든 글. 손으로 고치지 않는다",
           "namespace {",
           f"const double kLower[6] = {{{', '.join(map(str, limits['lower']))}}};",
           f"const double kUpper[6] = {{{', '.join(map(str, limits['upper']))}}};",
           f"const int kTool = {robot['tool']}, kUser = {robot['user']};",
           "}"]
    cls = robot["sdk"]["class"]
    for key in supported:
        f = table[key]
        params = ", ".join(_declare(kind, name) for kind, name, _ in f.args)
        body = " ".join(b for b in _body(f) if b)
        end = "dry::end_();" if f.ret == "void" else f"dry::end_(); return {'true' if f.ret == 'bool' else '0'};"
        out.append(f"{f.ret} {cls}::{f.name}({params}) {{ {body} {end} }}")
    return "\n".join(out) + "\n"


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    print(stubs())
