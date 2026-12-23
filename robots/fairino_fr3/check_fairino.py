"""LLM 이 쓴 로봇 묶음용 코드의 실행 전 검사 (docs/05 의 4.2 의 5). 두산 DRFL 코드는 check_doosan.py 가 맡는다.

통과시키는 것: #include "motion_robot.h" 하나, void motion(<로봇 클래스>& robot, Gripper& gripper, Cam& cam) 함수 하나,
그 앞의 보조 함수 (static void 이름(...), 인자는 숫자·묶음·robot·gripper·cam), 숫자 변수와 배열, 제조사 헤더의 묶음(struct)과 그 칸, 계산, if/for, 그리고 robot 의 허용한 함수(묶음의 rules.yaml),
gripper.open/close, cam.locate. 함수 호출은 이것과 보조 함수뿐이다.
보조 함수의 안도 motion 과 같은 규칙으로 본다 (묶음의 tests 에 있는, 실행기에서 돌려 본 코드가 이 꼴이다).

로봇 클래스의 이름, 허용한 함수, 묶음의 칸 이름은 묶음(pack_fairino)에서 읽는다.
- 함수는 이름으로 본다. 인자 개수는 기본값 때문에 코드만 보고 알 수 없어, 이름이 겹치는 함수 가운데 어느 것을
  불렀는지는 모의 실행(dry_run_fairino.py)이 열쇠로 가린다.
- & 는 함수에 넘기는 변수 바로 앞에만 쓸 수 있다 (포인터로 받는 API 가 있기 때문이다).
값이 안전한지는 여기서 알 수 없다 (모의 실행과 실행기가 맡는다).
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "windows" / "llm_node"))  # 로봇과 무관한 도구
from cpp_check import BANNED, TOKEN, CheckError, UnknownNameError  # noqa: E402

INCLUDE = '#include "motion_robot.h"'
OTHER = {"gripper": {"open", "close"}, "cam": {"locate"}}
CALLABLE = {"if", "for", "return", "float", "double", "int", "bool", "uint8_t"}  # 뒤에 ( 가 올 수 있는 것
KEYWORDS = {"const", "float", "double", "int", "bool", "unsigned", "char", "auto", "if", "else", "for", "return", "true",
            "false", "break", "continue"}
# check_doosan.py 의 것과 같다 (그 파일은 두산 규칙을 불러와 여기서 가져올 수 없다)
MORE_BANNED = {"string", "wstring", "list", "std", "cout", "cin", "endl", "nullptr_t", "this", "decltype", "typeid",
               "alignof", "noexcept", "constexpr", "inline", "friend", "virtual", "public", "private", "protected",
               "run_robot"}


def with_include(code: str) -> str:
    """include 줄이 없으면 붙인다. LLM 이 자주 빠뜨리고, 내용이 정해져 있다."""
    return code if "#include" in code else INCLUDE + "\n\n" + code


def check(pack, code: str, names) -> None:
    """문제가 있으면 CheckError. pack 은 pack_fairino.load() 가 준 묶음, names 는 cam.locate 에 쓸 수 있는 이름"""
    cls = pack.cls
    text = re.sub(r"//[^\n]*|/\*.*?\*/", " ", code, flags=re.S)
    if "\\" in text or "??" in text or "<:" in text or "%:" in text or "<%" in text:
        raise CheckError("백슬래시와 대체 문자 표기는 쓸 수 없습니다")
    for line in text.splitlines():
        if line.lstrip().startswith("#") and not re.fullmatch(r'\s*#\s*include\s+"motion_robot\.h"\s*', line):
            raise CheckError(f"{INCLUDE} 외의 전처리 구문은 쓸 수 없습니다: {line.strip()}")
    if INCLUDE not in text:
        raise CheckError(f"{INCLUDE} 가 없습니다")
    text = re.sub(r"(?m)^\s*#.*$", "", text).strip()
    toks = []
    for t in TOKEN.finditer(text):
        if t.lastgroup == "bad":
            raise CheckError(f"쓸 수 없는 글자: {t.group()}")
        if t.lastgroup != "ws":
            toks.append((t.lastgroup, t.group()))
    words = [tok for _, tok in toks]
    owners = {cls: "robot", "Gripper": "gripper", "Cam": "cam"}
    main = ["void", "motion", "(", cls, "&", "robot", ",", "Gripper", "&", "gripper", ",", "Cam", "&", "cam", ")", "{"]
    shape = f"void motion({cls}& robot, Gripper& gripper, Cam& cam) 함수 하나와 그 앞의 static void 보조 함수만 정의할 수 있습니다"
    helpers, pos = set(), 0
    while words[pos:pos + len(main)] != main:  # 보조 함수들
        if words[pos:pos + 2] != ["static", "void"] or pos + 3 >= len(toks) or toks[pos + 2][0] != "id" or words[pos + 3] != "(":
            raise CheckError(shape)
        name = words[pos + 2]
        if name in BANNED or name in MORE_BANNED or name in KEYWORDS or name.startswith("_") or name in ("motion", cls):
            raise CheckError(f"보조 함수의 이름으로 쓸 수 없습니다: {name}")
        end = pos + 4
        while end < len(toks) and words[end] != ")":
            kind, tok = toks[end]
            if not (kind == "id" or tok in {",", "&"}) or tok in BANNED or tok in MORE_BANNED:
                raise CheckError(f"보조 함수 {name} 의 인자에 쓸 수 없습니다: {tok}")
            if tok in owners and words[end + 1:end + 3] != ["&", owners[tok]]:
                raise CheckError(f"보조 함수 {name}: {tok} 는 {tok}& {owners[tok]} 로만 받을 수 있습니다")
            if tok in owners.values() and words[end - 2:end] != [next(k for k, v in owners.items() if v == tok), "&"]:
                raise CheckError(f"보조 함수 {name}: {tok} 는 다른 것의 이름으로 쓸 수 없습니다")
            if tok == "&" and words[end - 1] not in owners:
                raise CheckError(f"보조 함수 {name}: 참조(&)로는 robot, gripper, cam 만 받을 수 있습니다")
            end += 1
        if words[end:end + 2] != [")", "{"]:
            raise CheckError(shape)
        helpers.add(name)
        pos = _body(pack, toks, end + 2, names, helpers)
    pos = _body(pack, toks, pos + len(main), names, helpers)
    if pos != len(toks):
        raise CheckError("motion 함수 뒤에 다른 코드가 있습니다")


def _body(pack, toks, start: int, names, helpers) -> int:
    """중괄호 안을 본다. start 는 여는 중괄호의 다음이고, 닫는 중괄호의 다음 자리를 돌려준다"""
    cls = pack.cls
    depth = 1
    for i in range(start, len(toks)):
        kind, tok = toks[i]
        prev = toks[i - 1]
        nxt = toks[i + 1] if i + 1 < len(toks) else ("op", "")
        after = toks[i + 2] if i + 2 < len(toks) else ("op", "")
        if tok == "{":
            depth += 1
        elif tok == "}":
            depth -= 1
            if depth == 0:
                return i + 1
        elif kind == "op" and tok in {"::", "->", "|", "^", "~", "<<", ">>"}:
            raise CheckError(f"'{tok}' 는 쓸 수 없습니다 (포인터, 비트 연산, std:: 금지)")
        elif tok == "&":
            if not (prev[1] in {"(", ","} and nxt[0] == "id" and after[1] in {",", ")"}):
                raise CheckError("'&' 는 함수에 넘기는 변수 바로 앞에만 쓸 수 있습니다 (robot.함수(&pose, ...))")
        elif tok == "*" and not (prev[0] == "num" or prev[1] in {")", "]"} or (prev[0] == "id" and prev[1] not in KEYWORDS)):
            raise CheckError("포인터는 직접 쓸 수 없습니다. 값은 변수에 받고 함수에는 &변수 로 넘깁니다")
        elif kind == "str":
            before = [t[1] for t in toks[max(0, i - 4):i]]
            if before != ["cam", ".", "locate", "("] or nxt[1] != ",":
                raise CheckError(f'문자열은 cam.locate("이름", &pose) 의 이름에만 쓸 수 있습니다: {tok}')
            if tok[1:-1] not in names:
                raise UnknownNameError(f"알 수 없는 이름 {tok} (가능: {', '.join(names)})")
        elif kind == "id":
            if (tok in BANNED and tok != "char") or tok in MORE_BANNED or tok == cls or tok.startswith("__"):
                raise CheckError(f"'{tok}' 는 쓸 수 없습니다")
            if prev[1] == ".":
                owner = toks[i - 2][1] if i >= 2 else ""
                if owner == "robot":
                    why = pack.why_not_name(tok)
                    if why == "":
                        raise CheckError(f"robot.{tok} 는 없는 함수입니다")
                    if why:
                        raise CheckError(f"robot.{tok} 는 금지된 함수입니다: {why}")
                    if nxt[1] != "(":
                        raise CheckError(f"robot.{tok} 는 robot.{tok}(...) 형태로만 쓸 수 있습니다")
                elif owner in OTHER:
                    if tok not in OTHER[owner] or nxt[1] != "(":
                        raise CheckError(f"'{owner}.{tok}' 는 없는 기능입니다 (가능: {', '.join(sorted(OTHER[owner]))})")
                    if tok == "locate" and after[0] != "str":
                        raise CheckError("cam.locate 에는 이름을 문자열로 직접 써야 합니다")
                elif tok not in pack.fields or nxt[1] == "(":
                    raise CheckError(f"'.{tok}' 는 쓸 수 없습니다. 값의 칸만 읽고 쓸 수 있습니다")
            elif tok in ("robot", *OTHER):
                # 보조 함수에 넘기는 것은 된다: go(robot, pose, 20)
                if nxt[1] != "." and not (helpers and prev[1] in {"(", ","} and nxt[1] in {",", ")"}):
                    raise CheckError(f"{tok} 은 {tok}.함수() 형태로만 쓸 수 있습니다")
            elif nxt[1] == "(" and tok in helpers:
                pass
            elif nxt[1] == "(" and tok not in CALLABLE:
                # 묶음을 값으로 만드는 꼴만 허용한다: Type(…) 과 Type name(…)
                if not (tok in pack.types or (prev[0] == "id" and prev[1] in pack.types)):
                    raise CheckError(f"허용되지 않은 함수 호출: {tok}(). 로봇은 robot.함수() 로만 움직입니다")
            elif tok.startswith("_"):
                raise CheckError(f"'{tok}' 는 쓸 수 없습니다 (밑줄로 시작하는 이름)")
    raise CheckError("중괄호 짝이 맞지 않습니다")
