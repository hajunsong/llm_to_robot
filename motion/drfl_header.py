"""두산 헤더(DRFLEx.h)에서 함수 선언을 읽는다. 규칙 파일 검사, 모의 실행, 프롬프트가 같이 쓴다.

DRCF_VERSION 은 헤더의 기본값인 3 으로 본다 (실행기도 3 으로 빌드한다).
"""
import functools
import re
from dataclasses import dataclass
from pathlib import Path

DEFAULT_INCLUDE = Path(__file__).resolve().parent.parent / "reference" / "API-DRFL-GL013306-v1.33.6-" / "include"
DRCF_VERSION = 3
NOT_FUNCTIONS = {"CDRFLEx", "if", "for", "while", "switch", "return", "sizeof", "DRFL_DEPRECATED"}


@dataclass(frozen=True)
class Arg:
    type: str      # float, MOVE_MODE, ...
    name: str
    dims: tuple    # ("NUM_TASK",), ("2", "NUM_TASK"), 스칼라면 ()
    default: str   # 기본값이 없으면 ""

    def text(self) -> str:
        return f"{self.type} {self.name}" + "".join(f"[{d}]" for d in self.dims)


@dataclass(frozen=True)
class Method:
    name: str
    ret: str
    args: tuple    # Arg 들
    cfunc: str     # 이 함수가 부르는 C 함수 (_movel). 찾지 못하면 ""

    def signature(self) -> str:
        return f"{self.ret} {self.name}(" + ", ".join(a.text() + (f" = {a.default}" if a.default else "")
                                                       for a in self.args) + ")"


def _version_branch(text: str) -> str:
    """#if DRCF_VERSION == n 의 가지 가운데 DRCF_VERSION 것만 남긴다. 다른 #if 는 그대로 둔다."""
    out, stack = [], []  # stack: 그 #if 가 버전 분기인지, 지금 가지를 남기는지
    for line in text.splitlines():
        s = line.strip()
        m = re.match(r"#\s*(if|elif)\b.*DRCF_VERSION\s*==\s*(\d+)", s)
        if m and m.group(1) == "if":
            stack.append([True, int(m.group(2)) == DRCF_VERSION])
        elif m and stack and stack[-1][0]:
            stack[-1][1] = int(m.group(2)) == DRCF_VERSION
        elif re.match(r"#\s*if", s):
            stack.append([False, True])
            out.append(line)
        elif re.match(r"#\s*else", s) and stack and stack[-1][0]:
            stack[-1][1] = False
        elif re.match(r"#\s*endif", s) and stack:
            if not stack.pop()[0]:
                out.append(line)
        elif all(keep for _, keep in stack):
            out.append(line)
    return "\n".join(out)


def _clean(path: Path, every_version: bool = False) -> str:
    text = re.sub(r"//[^\n]*|/\*.*?\*/", "", path.read_text(encoding="utf-8", errors="replace"), flags=re.S)
    return text if every_version else _version_branch(text)


def _args(text: str) -> tuple:
    out = []
    for part in re.split(r",(?![^()]*\))", text):
        part = part.strip()
        if not part or part == "void":
            continue
        default = ""
        if "=" in part:
            part, default = (p.strip() for p in part.split("=", 1))
        dims = tuple(re.findall(r"\[([^\]]*)\]", part))
        part = re.sub(r"\[[^\]]*\]", "", part).strip()
        m = re.match(r"(.+?)\s*(\w+)$", part)
        if m and m.group(1).strip():
            out.append(Arg(m.group(1).strip(), m.group(2), dims, default))
        else:
            out.append(Arg(part, "", dims, default))  # 이름이 없는 인자
    return tuple(out)


@functools.lru_cache(maxsize=4)
def methods(include: Path = DEFAULT_INCLUDE) -> dict:
    """CDRFLEx 의 함수 이름 → Method 목록 (이름이 같고 인자가 다른 것이 있다)"""
    text = _clean(Path(include) / "DRFLEx.h")
    text = text[text.index("class CDRFLEx"):]
    out = {}
    pattern = r"([\w\*&]+(?:\s+[\w\*&]+)*?)\s+\*?(\w+)\s*\(([^(){};]*(?:\([^()]*\)[^(){};]*)*)\)\s*\{([^{}]*)\}"
    for ret, name, args, body in re.findall(pattern, text):
        if name in NOT_FUNCTIONS:
            continue
        ret = re.sub(r"\b(virtual|inline|static)\b|DRFL_DEPRECATED", "", ret).strip()
        call = re.search(r"\b(_\w+)\s*\(", body)
        out.setdefault(name, []).append(Method(name, ret, _args(args), call.group(1) if call else ""))
    # 배열 포인터를 돌려주는 함수: float(* 이름(인자))[3] { ... }
    for name, args, body in re.findall(r"\(\s*\*\s*(\w+)\s*\(([^()]*)\)\s*\)\s*\[\d+\]\s*\{([^{}]*)\}", text):
        call = re.search(r"\b(_\w+)\s*\(", body)
        out[name] = [Method(name, "float(*)[3]", _args(args), call.group(1) if call else "")]
    out.pop("float", None)
    return out


@functools.lru_cache(maxsize=4)
def every_method_name(include: Path = DEFAULT_INCLUDE) -> set:
    """DRCF_VERSION 2 에만 있는 것까지 포함한 CDRFLEx 의 함수 이름. 규칙 파일은 이 이름을 모두 분류한다"""
    text = _clean(Path(include) / "DRFLEx.h", every_version=True)
    text = text[text.index("class CDRFLEx"):]
    names = set(re.findall(r"[\w\*&>\]]\s+\*?(\w+)\s*\([^(){};]*(?:\([^()]*\)[^(){};]*)*\)\s*\{", text))
    names |= set(re.findall(r"\(\s*\*\s*(\w+)\s*\([^()]*\)\s*\)\s*\[\d+\]\s*\{", text))
    return names - NOT_FUNCTIONS - {"float"}


@functools.lru_cache(maxsize=4)
def cfunctions(include: Path = DEFAULT_INCLUDE) -> dict:
    """C 함수 이름 → (반환형, Arg 들). 첫 인자 LPROBOTCONTROL 도 들어 있다"""
    text = _clean(Path(include) / "DRFLEx.h")
    out = {}
    for ret, name, args in re.findall(r"DRFL_API\s+([\w\* ]+?)\s*\b(_\w+)\s*\(([^;{}]*)\)\s*;", text):
        out.setdefault(name, (ret.strip(), _args(args)))
    return out


@functools.lru_cache(maxsize=4)
def enums(include: Path = DEFAULT_INCLUDE) -> dict:
    """열거형 이름 → {값 이름: 숫자}"""
    out = {}
    for header in ("DRFC.h", "DRFS.h"):
        for body, enum in re.findall(r"typedef\s+enum\s*\w*\s*\{([^}]*)\}\s*(\w+)\s*;", _clean(Path(include) / header)):
            values, n = {}, -1
            for item in body.split(","):
                item = item.strip()
                if not item:
                    continue
                name, _, expr = (p.strip() for p in item.partition("="))
                if not expr:
                    n += 1
                elif expr in values:
                    n = values[expr]
                else:
                    try:
                        n = int(expr, 0)
                    except ValueError:
                        n += 1  # 식으로 된 값은 쓰지 않는다
                values[name] = n
            out[enum] = values
    return out


@functools.lru_cache(maxsize=4)
def type_names(include: Path = DEFAULT_INCLUDE) -> set:
    """헤더가 정의한 형 이름 (구조체, 열거형, 포인터 형)"""
    out = set()
    for header in ("DRFC.h", "DRFS.h", "DRFLEx.h"):
        text = _clean(Path(include) / header)
        for pair in re.findall(r"\}\s*(\w+)\s*(?:,\s*\*\s*(\w+))?\s*;", text):
            out |= {n for n in pair if n}
        out |= set(re.findall(r"typedef\s+[\w\s\*]+?\b(\w+)\s*;", text))
    return out


@functools.lru_cache(maxsize=4)
def constants(include: Path = DEFAULT_INCLUDE) -> set:
    """#define 으로 된 숫자 상수 이름 (NUM_JOINT 등)"""
    out = set()
    for header in ("DRFC.h", "DRFS.h", "DRFLEx.h"):
        out |= set(re.findall(r"^\s*#\s*define\s+([A-Z][A-Z0-9_]*)\s+\(?[-\d]", _clean(Path(include) / header), re.M))
    return out
