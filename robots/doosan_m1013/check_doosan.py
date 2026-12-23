"""LLM 이 쓴 DRFL 코드의 실행 전 검사. 우리 함수(robot.movel)를 쓰는 예전 코드는 cpp_check.py 가 맡는다.

통과시키는 것: #include "motion_drfl.h" 하나, void motion(CDRFLEx& drfl, Gripper& gripper, Cam& cam) 함수 하나,
숫자 변수와 배열, 두산 헤더의 형(LPROBOT_TASK_POSE 등)과 그 값의 칸(->_fTargetPos), 계산, if/for,
그리고 drfl 의 허용한 함수(robots/doosan_m1013/rules.yaml), gripper.open/close, cam.locate.
함수 호출은 이것뿐이다. 두산 헤더가 끌어오는 C 함수(_movel), printf, std 의 것은 모두 거부한다.
값이 안전한지는 여기서 알 수 없다 (dry_run_doosan.py 와 실행기가 맡는다).
"""
import re

import dry_run_doosan  # 로봇과 무관한 도구(windows/llm_node)를 찾는 길도 이 모듈이 넣는다
from cpp_check import BANNED, TOKEN, CheckError, UnknownNameError

INCLUDE = '#include "motion_drfl.h"'
SIGNATURE = re.compile(
    r"void\s+motion\s*\(\s*CDRFLEx\s*&\s*drfl\s*,\s*Gripper\s*&\s*gripper\s*,\s*Cam\s*&\s*cam\s*\)\s*\{")
OTHER = {"gripper": {"open", "close"}, "cam": {"locate"}}
CALLABLE = {"if", "for", "return", "float", "double", "int", "bool"}  # 뒤에 ( 가 올 수 있는 것
KEYWORDS = {"const", "float", "double", "int", "bool", "unsigned", "char", "auto", "if", "else", "for", "return", "true",
            "false", "break", "continue"}
MORE_BANNED = {"string", "wstring", "list", "std", "cout", "cin", "endl", "nullptr_t", "this", "decltype", "typeid",
               "alignof", "noexcept", "constexpr", "inline", "friend", "virtual", "public", "private", "protected"}


def with_include(code: str) -> str:
    """include 줄이 없으면 붙인다. LLM 이 자주 빠뜨리고, 내용이 정해져 있다."""
    return code if "#include" in code else INCLUDE + "\n\n" + code


def check(code: str, names) -> None:
    """문제가 있으면 CheckError."""
    text = re.sub(r"//[^\n]*|/\*.*?\*/", " ", code, flags=re.S)
    if "\\" in text or "??" in text or "<:" in text or "%:" in text or "<%" in text:
        raise CheckError("백슬래시와 대체 문자 표기는 쓸 수 없습니다")
    for line in text.splitlines():
        if line.lstrip().startswith("#") and not re.fullmatch(r'\s*#\s*include\s+"motion_drfl\.h"\s*', line):
            raise CheckError(f"{INCLUDE} 외의 전처리 구문은 쓸 수 없습니다: {line.strip()}")
    if INCLUDE not in text:
        raise CheckError(f"{INCLUDE} 가 없습니다")
    text = re.sub(r"(?m)^\s*#.*$", "", text).strip()
    m = SIGNATURE.match(text)
    if not m:
        raise CheckError("void motion(CDRFLEx& drfl, Gripper& gripper, Cam& cam) 함수 하나만 정의해야 합니다")

    toks = []
    for t in TOKEN.finditer(text[m.end():]):
        if t.lastgroup == "bad":
            raise CheckError(f"쓸 수 없는 글자: {t.group()}")
        if t.lastgroup != "ws":
            toks.append((t.lastgroup, t.group()))

    allowed, denied = dry_run_doosan.allowed(), dry_run_doosan.denied()
    depth = 1
    for i, (kind, tok) in enumerate(toks):
        prev = toks[i - 1] if i else ("op", "{")
        nxt = toks[i + 1] if i + 1 < len(toks) else ("op", "")
        if depth == 0:
            raise CheckError("motion 함수 뒤에 다른 코드가 있습니다")
        if tok == "{":
            depth += 1
        elif tok == "}":
            depth -= 1
        elif kind == "op" and tok in {"::", "&", "|", "^", "~", "<<", ">>"}:
            raise CheckError(f"'{tok}' 는 쓸 수 없습니다 (주소, 참조, 비트 연산, std:: 금지)")
        elif tok == "*" and not (prev[0] == "num" or prev[1] in {")", "]"} or (prev[0] == "id" and prev[1] not in KEYWORDS)):
            raise CheckError("포인터는 직접 쓸 수 없습니다. 읽기 함수가 돌려주는 값은 LPROBOT_TASK_POSE 같은 형으로 받습니다")
        elif kind == "str":
            before = [t[1] for t in toks[max(0, i - 4):i]]
            if before != ["cam", ".", "locate", "("] or nxt[1] != ",":
                raise CheckError(f'문자열은 cam.locate("이름", pos) 의 이름에만 쓸 수 있습니다: {tok}')
            if tok[1:-1] not in names:
                raise UnknownNameError(f"알 수 없는 이름 {tok} (가능: {', '.join(names)})")
        elif kind == "id":
            if (tok in BANNED and tok != "char") or tok in MORE_BANNED or tok.startswith("__"):
                raise CheckError(f"'{tok}' 는 쓸 수 없습니다")
            if prev[1] in {".", "->"}:
                owner = toks[i - 2][1] if i >= 2 else ""
                if prev[1] == "." and owner == "drfl":
                    if tok in denied:
                        raise CheckError(f"drfl.{tok} 는 금지된 함수입니다: {denied[tok]}")
                    if tok not in allowed:
                        raise CheckError(f"drfl.{tok} 는 없는 함수입니다")
                    if nxt[1] != "(":
                        raise CheckError(f"drfl.{tok} 는 drfl.{tok}(...) 형태로만 쓸 수 있습니다")
                elif prev[1] == "." and owner in OTHER:
                    if tok not in OTHER[owner] or nxt[1] != "(":
                        raise CheckError(f"'{owner}.{tok}' 는 없는 기능입니다 (가능: {', '.join(sorted(OTHER[owner]))})")
                    if tok == "locate" and (i + 2 >= len(toks) or toks[i + 2][0] != "str"):
                        raise CheckError("cam.locate 에는 이름을 문자열로 직접 써야 합니다")
                elif not re.fullmatch(r"_[A-Za-z]\w*", tok) or nxt[1] == "(":
                    raise CheckError(f"'{prev[1]}{tok}' 는 쓸 수 없습니다. 값의 칸(_fTargetPos 등)만 읽을 수 있습니다")
            elif tok in ("drfl", *OTHER):
                if nxt[1] != ".":
                    raise CheckError(f"{tok} 은 {tok}.함수() 형태로만 쓸 수 있습니다")
            elif nxt[1] == "(" and tok not in CALLABLE:
                raise CheckError(f"허용되지 않은 함수 호출: {tok}(). 로봇은 drfl.함수() 로만 움직입니다")
            elif tok.startswith("_"):
                raise CheckError(f"'{tok}' 는 쓸 수 없습니다 (밑줄로 시작하는 이름)")
    if depth != 0:
        raise CheckError("중괄호 짝이 맞지 않습니다")
