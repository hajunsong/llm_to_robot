"""LLM 이 쓴 C++ 코드의 실행 전 검사.

허용한 것만 통과시킨다: #include "motion.h" 하나, void motion(Robot& robot, Gripper& gripper, Cam& cam) 함수 하나,
숫자·posj·posx 변수와 계산, if/for, Robot·Gripper·Cam 의 공개 함수. 포인터, 배열, 다른 함수 호출, std:: 는 모두 거부한다.
좌표 값이 안전한지는 여기서 알 수 없다 (dry_run.py 와 실행기의 제한이 맡는다).
"""
import re

METHODS = {"robot": {"movej", "movel"}, "gripper": {"open", "close"}, "cam": {"locate"}}
FIELDS = {"x", "y", "z", "a", "b", "c", "j1", "j2", "j3", "j4", "j5", "j6"}
TYPES = {"const", "double", "int", "bool", "auto", "posj", "posx", "Robot", "Gripper", "Cam", "void"}
KEYWORDS = TYPES | {"if", "else", "for", "return", "true", "false", "break", "continue"}
BANNED = {
    "while", "do", "goto", "asm", "__asm", "__asm__", "new", "delete", "using", "namespace", "template", "typedef",
    "struct", "class", "union", "enum", "static", "extern", "thread_local", "volatile", "operator", "sizeof",
    "reinterpret_cast", "static_cast", "const_cast", "dynamic_cast", "throw", "try", "catch", "switch", "char",
    "run", "MotionApi", "system",
}
SIGNATURE = re.compile(r"void\s+motion\s*\(\s*Robot\s*&\s*robot\s*,\s*Gripper\s*&\s*gripper\s*,\s*Cam\s*&\s*cam\s*\)\s*\{")
TOKEN = re.compile(
    r'(?P<str>"(?:[^"\\\n]|\\.)*")|(?P<num>(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?)|(?P<id>[A-Za-z_]\w*)'
    r"|(?P<op>&&|\|\||->|::|\+\+|--|[-+*/<>=!]=|<<|>>|[-+*/%<>=!&|^~?:;,.(){}\[\]])|(?P<ws>\s+)|(?P<bad>.)"
)


class CheckError(ValueError):
    pass


class UnknownNameError(CheckError):
    """목록에 없는 이름. 다시 시키면 다른 이름으로 바꿔 내므로 재생성하지 않는다."""


def check(code: str, names) -> None:
    """문제가 있으면 CheckError."""
    text = re.sub(r"//[^\n]*|/\*.*?\*/", " ", code, flags=re.S)
    if "\\" in text or "??" in text or "<:" in text or "%:" in text or "<%" in text:
        raise CheckError("백슬래시와 대체 문자 표기는 쓸 수 없습니다")
    for line in text.splitlines():
        if line.lstrip().startswith("#") and not re.fullmatch(r'\s*#\s*include\s+"motion\.h"\s*', line):
            raise CheckError(f'#include "motion.h" 외의 전처리 구문은 쓸 수 없습니다: {line.strip()}')
    if '#include "motion.h"' not in text:
        raise CheckError('#include "motion.h" 가 없습니다')
    text = re.sub(r"(?m)^\s*#.*$", "", text).strip()
    m = SIGNATURE.match(text)
    if not m:
        raise CheckError("void motion(Robot& robot, Gripper& gripper, Cam& cam) 함수 하나만 정의해야 합니다")

    toks = []
    for t in TOKEN.finditer(text[m.end():]):
        if t.lastgroup == "bad":
            raise CheckError(f"쓸 수 없는 글자: {t.group()}")
        if t.lastgroup != "ws":
            toks.append((t.lastgroup, t.group()))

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
        elif kind == "op" and tok in {"[", "]", "->", "::", "&", "|", "^", "~", "<<", ">>"}:
            raise CheckError(f"'{tok}' 는 쓸 수 없습니다 (배열, 포인터, 참조, std:: 금지)")
        elif tok == "*" and not (prev[0] == "num" or prev[1] == ")" or (prev[0] == "id" and prev[1] not in KEYWORDS)):
            raise CheckError("포인터는 쓸 수 없습니다")
        elif kind == "str":
            before = [t[1] for t in toks[max(0, i - 4):i]]
            if before != ["cam", ".", "locate", "("] or nxt[1] != ")":
                raise CheckError(f'문자열은 cam.locate("이름") 에만 쓸 수 있습니다: {tok}')
            if tok[1:-1] not in names:
                raise UnknownNameError(f"알 수 없는 이름 {tok} (가능: {', '.join(names)})")
        elif kind == "id":
            if tok in BANNED or tok.startswith("__"):
                raise CheckError(f"'{tok}' 는 쓸 수 없습니다")
            if prev[1] == ".":
                owner = toks[i - 2][1] if i >= 2 else ""
                allowed = METHODS.get(owner, FIELDS)
                if tok not in allowed:
                    raise CheckError(f"'{owner}.{tok}' 는 없는 기능입니다 (가능: {', '.join(sorted(allowed))})")
                if tok == "locate" and (i + 2 >= len(toks) or toks[i + 2][0] != "str"):
                    raise CheckError("cam.locate 에는 이름을 문자열로 직접 써야 합니다")
            elif tok in METHODS and nxt[1] != ".":
                raise CheckError(f"{tok} 은 {tok}.함수() 형태로만 쓸 수 있습니다")
            elif nxt[1] == "(" and tok not in {"if", "for", "return", "double", "int", "posj", "posx"}:
                raise CheckError(f"허용되지 않은 함수 호출: {tok}()")
    if depth != 0:
        raise CheckError("중괄호 짝이 맞지 않습니다")
