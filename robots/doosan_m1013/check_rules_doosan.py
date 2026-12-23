"""rules.yaml 을 두산 헤더와 맞춰 본다.

- 헤더(CDRFLEx)의 함수가 allow 나 deny 에 꼭 한 번 들어 있는지
- 규칙 파일에만 있고 헤더에 없는 이름이 있는지
- args 와 hints 의 함수가 allow 에 있는지, 인자 이름이 헤더의 그 함수에 있는지, limits·named 의 이름이 맞는지

사용: python check_rules_doosan.py [두산 헤더가 있는 폴더]
      폴더를 주지 않으면 reference/API-DRFL-GL013306-v1.33.6-/include (모델PC)
"""
import re
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import header_doosan  # noqa: E402


def methods(include: Path) -> dict:
    """CDRFLEx 의 함수 이름 → 인자 이름들 (이름이 같은 함수의 인자는 합친다). DRCF_VERSION 3 의 선언만 본다"""
    return {name: {a.name for m in found for a in m.args} for name, found in header_doosan.methods(include).items()}


def check(rules: dict, header: dict, every: set) -> list[str]:
    problems = []
    where = {}
    for side in ("allow", "deny"):
        for group, body in rules[side].items():
            if side == "deny" and not body.get("reason"):
                problems.append(f"deny.{group}: 이유가 없음")
            for name in body["functions"]:
                if name in where:
                    problems.append(f"{name}: {where[name]} 와 {side}.{group} 에 두 번 있음")
                where[name] = f"{side}.{group}"
    problems += [f"{name}: 분류되지 않음" for name in sorted(every) if name not in where]
    problems += [f"{name}: 헤더에 없는 이름 ({where[name]})" for name in where if name not in every]
    # 허용한 함수는 실행기가 쓰는 DRCF_VERSION 의 선언에 있어야 한다
    problems += [f"{name}: DRCF_VERSION {header_doosan.DRCF_VERSION} 의 헤더에 없는데 허용됨"
                 for name, place in where.items() if place.startswith("allow") and name not in header]

    limits, named = rules["limits"], rules.get("named", {})
    for name, body in rules.get("args", {}).items():
        if not where.get(name, "").startswith("allow"):
            problems.append(f"args.{name}: 허용된 함수가 아님")
            continue
        for key, rule in body.items():
            if key in ("checks", "before"):
                problems += [f"args.{name}.{key}: named 에 없는 이름 {n}" for n in rule if n not in named]
                continue
            arg = re.sub(r"\[\d+\]$", "", key)
            if arg not in header.get(name, ()):
                problems.append(f"args.{name}: 헤더의 {name} 에 없는 인자 {arg}")
            for kind, value in rule.items():
                if kind not in ("max", "equals", "range"):
                    problems.append(f"args.{name}.{key}: 모르는 조건 {kind}")
                elif kind == "range" and not (isinstance(value, list) and len(value) == 2 and value[0] <= value[1]):
                    problems.append(f"args.{name}.{key}: range 는 [작은 값, 큰 값] 이어야 함")
                elif kind == "max" and isinstance(value, str) and value not in limits:
                    problems.append(f"args.{name}.{key}: limits 에 없는 이름 {value}")
    problems += [f"hints.{name}: 허용된 함수가 아님" for name in rules.get("hints", {})
                 if not where.get(name, "").startswith("allow")]
    return problems


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    include = Path(sys.argv[1]) if sys.argv[1:] else header_doosan.DEFAULT_INCLUDE
    rules = yaml.safe_load((HERE / "rules.yaml").read_text(encoding="utf-8"))
    header = methods(include)
    every = header_doosan.every_method_name(include)
    problems = check(rules, header, every)
    count = {side: sum(len(b["functions"]) for b in rules[side].values()) for side in ("allow", "deny")}
    print(f"헤더의 함수 {len(every)}개, 허용 {count['allow']}개, 금지 {count['deny']}개, 인자 규칙 {len(rules.get('args', {}))}개")
    for side in ("allow", "deny"):
        for group, body in rules[side].items():
            print(f"  {side}.{group}: {len(body['functions'])}")
    print("\n".join(problems) if problems else "문제 없음")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
