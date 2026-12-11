"""LLM이 만든 프로그램 검사.

허용하는 형태는 스킬 함수 호출을 한 줄씩 나열한 것뿐이다.
  pick("red_cube")
  place("blue_hole")
import, 변수, 반복문, 다른 함수 호출은 모두 거부한다. 물체/위치 이름은
config/objects.yaml 에 있어야 하고, pick/place 순서(들고 있는 상태)도 확인한다.

지시를 수행할 수 없을 때(없는 물체/위치 등) LLM은 다음 한 줄만 낸다.
  cannot_do("이유")
이 줄은 다른 호출과 섞을 수 없고, 실행되지 않는다 (is_refusal 로 구분).
"""
import ast

ARGS = {
    "move_home": 0,
    "open_gripper": 0,
    "close_gripper": 0,
    "pick": 1,
    "place": 1,
    "cannot_do": 1,
}


class UnknownNameError(ValueError):
    """config 에 없는 물체/위치 이름. 재생성하면 모델이 다른 이름으로 바꿔 내므로 따로 구분한다."""


def is_refusal(steps) -> bool:
    """cannot_do("이유") 한 줄짜리 프로그램인지."""
    return len(steps) == 1 and steps[0][0] == "cannot_do"


def parse_steps(code: str) -> list[tuple[str, list[str]]]:
    """코드를 (함수명, 인자) 목록으로 바꾼다. 허용되지 않는 구문이면 ValueError."""
    try:
        tree = ast.parse(code)
    except SyntaxError as e:
        raise ValueError(f"문법 오류 (line {e.lineno}): {e.msg}") from None
    steps = []
    for node in tree.body:
        if not (isinstance(node, ast.Expr) and isinstance(node.value, ast.Call)):
            raise ValueError(f"line {node.lineno}: 스킬 함수 호출만 쓸 수 있습니다 ({ast.unparse(node)})")
        call = node.value
        if not isinstance(call.func, ast.Name) or call.func.id not in ARGS:
            raise ValueError(f"line {node.lineno}: 허용되지 않은 함수 {ast.unparse(call.func)} "
                             f"(가능: {', '.join(ARGS)})")
        name = call.func.id
        if call.keywords or len(call.args) != ARGS[name]:
            raise ValueError(f"line {node.lineno}: {name} 의 인자는 {ARGS[name]}개(위치 인자)여야 합니다")
        args = []
        for a in call.args:
            if not (isinstance(a, ast.Constant) and isinstance(a.value, str)):
                raise ValueError(f"line {node.lineno}: {name} 의 인자는 문자열이어야 합니다")
            args.append(a.value)
        steps.append((name, args))
    if not steps:
        raise ValueError("실행할 스킬 호출이 없습니다")
    return steps


def check_steps(steps, cfg: dict) -> None:
    """이름과 pick/place 순서를 확인한다. 문제가 있으면 ValueError."""
    if any(name == "cannot_do" for name, _ in steps):
        if len(steps) != 1:
            raise ValueError("cannot_do 는 다른 호출 없이 한 줄만 써야 합니다")
        if not steps[0][1][0].strip():
            raise ValueError("cannot_do 에는 이유를 적어야 합니다")
        return
    holding = None
    for i, (name, args) in enumerate(steps, start=1):
        if name == "pick":
            if args[0] not in cfg["objects"]:
                raise UnknownNameError(f"step {i}: 알 수 없는 물체 '{args[0]}' (가능: {list(cfg['objects'])})")
            if holding:
                raise ValueError(f"step {i}: {holding} 을(를) 든 채로 다시 pick 할 수 없습니다")
            holding = args[0]
        elif name == "place":
            if args[0] not in cfg["places"]:
                raise UnknownNameError(f"step {i}: 알 수 없는 위치 '{args[0]}' (가능: {list(cfg['places'])})")
            if not holding:
                raise ValueError(f"step {i}: 들고 있는 물체 없이 place 할 수 없습니다")
            holding = None
        elif name == "open_gripper" and holding:
            raise ValueError(f"step {i}: {holding} 을(를) 든 채로 그리퍼를 열면 떨어집니다. place 를 쓰세요")
    if holding:
        raise ValueError(f"프로그램이 {holding} 을(를) 든 채로 끝납니다")


def validate(code: str, cfg: dict):
    steps = parse_steps(code)
    check_steps(steps, cfg)
    return steps
