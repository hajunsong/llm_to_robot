"""FAIRINO SDK 헤더(robot.h)의 주석에서 함수의 설명을 뽑는다. 생성기의 함수 찾기와 코드 프롬프트가 쓴다.

FAIRINO 는 헤더의 함수마다 설명(@brief, @param, @return)을 주석으로 달아 두었고, 공식 매뉴얼의 글도 같은 것이다.
그래서 매뉴얼 사본 없이 헤더만 읽는다. 헤더는 저장소에 올리지 않고 robot.yaml 의 sdk 에 적힌 곳에서 받는다.

- 함수의 열쇠는 "이름/인자 개수" 다 (MoveJ/10). 이름이 겹치는 함수가 있기 때문이다 (docs/05 의 4.2).
- 한 줄 설명: 함수 찾기 목록에 넣는다.
- 설명 카드: 코드 프롬프트에 넣는다. 서명, 인자 설명, 인자에 쓰인 묶음(struct)의 칸.

사용: python manual.py [이름 또는 이름/개수 ...]   카드를 출력한다. 없으면 한 줄 설명 전체
"""
import functools
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


@functools.lru_cache(maxsize=1)
def robot() -> dict:
    return yaml.safe_load((HERE / "robot.yaml").read_text(encoding="utf-8"))


def include_dir() -> Path:
    """SDK 헤더 폴더. reference/ 아래에 받은 것을 쓴다"""
    return ROOT / "reference" / "fairino-cpp-sdk" / robot()["sdk"]["include"]


@dataclass
class Function:
    name: str
    ret: str
    args: list            # (형, 이름, 기본값 또는 None)
    brief: str = ""
    params: dict = field(default_factory=dict)   # 이름 → (방향, 설명)
    returns: str = ""

    @property
    def key(self) -> str:
        return f"{self.name}/{len(self.args)}"

    def signature(self) -> str:
        def one(kind, name, default):   # 배열은 이름 뒤에 크기를 쓴다 (float negative[6])
            m = re.match(r"(.*?)\s*((?:\[[^\]]*\])+)$", kind)
            text = f"{m.group(1)} {name}{m.group(2)}" if m and "(*" not in kind else f"{kind} {name}"
            return text + (f" = {default}" if default else "")

        inside = ", ".join(one(*a) if "(*" not in a[0] else a[0] for a in self.args)
        return f"{self.ret} {self.name}({inside})"

    def uses_std(self) -> bool:
        return any("std::" in t or re.search(r"\b(vector|string|list)\b", t) for t, _, _ in self.args)

    def uses_callback(self) -> bool:
        return any("(*" in t for t, _, _ in self.args)


def _split_args(text: str) -> list:
    """쉼표로 나누되 괄호와 중괄호 안의 쉼표는 건너뛴다"""
    out, depth, start = [], 0, 0
    for i, c in enumerate(text):
        depth += c in "<({[" and 1 or c in ">)}]" and -1 or 0
        if c == "," and depth == 0:
            out.append(text[start:i])
            start = i + 1
    return [a.strip() for a in [*out, text[start:]] if a.strip()]


def _arg(text: str) -> tuple:
    if "(*" in text:   # 함수 포인터
        return text, re.search(r"\(\*\s*(\w+)", text).group(1), None
    text, _, default = text.partition("=")
    m = re.match(r"(.*?)(\w+)\s*((?:\[[^\]]*\])*)$", text.strip())
    kind = " ".join((m.group(1) + m.group(3)).split()).replace(" *", "*").replace(" &", "&")
    return kind, m.group(2), default.strip() or None


@functools.lru_cache(maxsize=1)
def functions() -> dict:
    """열쇠(이름/개수) → Function. public 선언만. 열쇠가 겹치는 것은 '!' 를 붙인 열쇠 아래에 목록으로 둔다"""
    text = (include_dir() / "robot.h").read_text(encoding="utf-8", errors="replace")
    text = text[text.index("class FR_LIB_EXPORT FRRobot"):text.index("private:")]
    out, clash, comments = {}, {}, []

    def keep(m):   # 주석 안의 글이 선언으로 읽히지 않게 주석을 번호로 바꿔 둔다
        comments.append(m.group())
        return f"\x00{len(comments) - 1}\x00"

    text = re.sub(r"//[^\n]*", "", re.sub(r"/\*.*?\*/", keep, text, flags=re.S))
    pattern = r"(?:\x00(\d+)\x00)?\s*(errno_t|int|void|bool)\s+(\w+)\s*\(([^;{\x00]*)\)\s*;"
    for number, ret, name, args in re.findall(pattern, text):
        comment = comments[int(number)] if number else ""
        f = Function(name, ret, [_arg(a) for a in _split_args(args) if a != "void"])
        for line in re.findall(r"@(brief|param|return)\s*([^@]*)", comment.replace("*/", "")):
            body = " ".join(re.sub(r"^\s*\*", "", part) for part in line[1].splitlines())
            body = " ".join(body.split())
            if line[0] == "brief":
                f.brief = body
            elif line[0] == "return":
                f.returns = body
            else:
                m = re.match(r"\[\s*(in|out)[^\]]*\]\s*(\w+)\s*(.*)", body)
                if m:
                    f.params[m.group(2)] = (m.group(1), m.group(3))
        if f.key in out:
            clash.setdefault(f.key, [out[f.key]]).append(f)
        else:
            out[f.key] = f
    for key, same in clash.items():   # 개수로도 갈리지 않는 것은 쓰지 않는다
        del out[key]
        out["!" + key] = same
    return out


def find(name: str) -> list:
    """이름이나 이름/개수에 맞는 Function 들"""
    table = functions()
    if "/" in name:
        return [table[name]] if name in table else []
    return [f for k, f in table.items() if not k.startswith("!") and f.name == name]


@functools.lru_cache(maxsize=1)
def structs() -> dict:
    """묶음 이름 → 칸 선언 목록 (robot_types.h)"""
    text = (include_dir() / "robot_types.h").read_text(encoding="utf-8", errors="replace")
    text = re.sub(r"//[^\n]*|/\*.*?\*/", "", text, flags=re.S)
    out = {}
    for m in re.finditer(r"typedef\s+struct\s*\w*\s*\{", text):
        depth, i, top = 1, m.end(), []
        while depth:   # 생성자가 든 묶음이 있어 중괄호를 세며 맨 바깥의 글만 모은다
            c = text[i]
            depth += (c == "{") - (c == "}")
            if depth == 1 and c not in "{}":
                top.append(c)
            i += 1
        name = re.match(r"\s*(\w+)\s*;", text[i:])
        if name:
            fields = [" ".join(f.split()) for f in "".join(top).split(";")]
            out[name.group(1)] = [f for f in fields if f and "(" not in f and not f.startswith("typedef")]
    return out


def card(key: str) -> dict:
    """summary (한 줄 설명), text (프롬프트에 넣을 설명 카드). key 는 이름/개수"""
    f = functions()[key]
    lines = [f"### {f.key}", f.signature() + ";", f.brief]
    if f.params:
        lines.append("Parameters:")
        lines += [f"- {n} [{d}]: {t}" for n, (d, t) in f.params.items()]
    if f.returns:
        lines.append(f"Returns: {f.returns} (0 is success)")
    used = [s for s in structs() if any(re.search(rf"\b{s}\b", t) for t, _, _ in f.args)]
    for s in used:
        lines.append(f"struct {s}: " + "; ".join(structs()[s]))
        for inner in structs():   # 묶음 안의 묶음 (DescPose 의 DescTran, Rpy)
            if inner != s and any(re.match(rf"{inner}\b", fld) for fld in structs()[s]):
                lines.append(f"struct {inner}: " + "; ".join(structs()[inner]))
    return {"summary": f.brief[:160], "text": "\n".join(lines)}


def catalog(keys=None) -> str:
    """함수 찾기에 넣을 목록. 열쇠마다 한 줄"""
    table = functions()
    keys = [k for k in table if not k.startswith("!")] if keys is None else keys
    return "\n".join(f"- {k}: {table[k].brief[:160]}" for k in keys if k in table)


def unsupported() -> dict:
    """헤더만으로 가릴 수 있는 쓸 수 없는 함수. 제어PC 가 so 의 심볼로 만든 unsupported.yaml 과 대조하는 데 쓴다"""
    table = functions()
    return {"std_argument": sorted(k for k, f in table.items() if not k.startswith("!") and f.uses_std()),
            "function_pointer": sorted(k for k, f in table.items() if not k.startswith("!") and f.uses_callback()),
            "same_name_and_count": sorted(k[1:] for k in table if k.startswith("!"))}


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    if sys.argv[1:]:
        for name in sys.argv[1:]:
            for f in find(name):
                print(card(f.key)["text"], end="\n\n")
    else:
        table = functions()
        usable = [k for k in table if not k.startswith("!")]
        print(catalog())
        bad = unsupported()
        print(f"\n함수 {len(usable)}개, 설명이 없는 것 {sum(not table[k].brief for k in usable)}개, "
              f"std 인자 {len(bad['std_argument'])}개, 개수로 갈리지 않는 것 {bad['same_name_and_count']}")
