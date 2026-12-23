"""rules.yaml 이 SDK 헤더와 맞는지 확인하고, 함수가 어느 묶음에 들어갔는지 센다.

확인하는 것:
- allow 의 열쇠가 헤더에 있고, 연결되지 않는 함수(unsupported)가 아니고, 한 번만 나온다.
- deny 에 이름으로 적은 열쇠가 헤더에 있다.
- args, hints 의 열쇠가 allow 에 있고, args 의 인자 이름이 헤더의 인자 이름이다.
- 헤더의 모든 함수가 allow 나 deny 의 한 묶음에 들어간다.

사용: python check_rules_fairino.py [-v]    -v 는 not_opened 에 들어간 이름도 출력한다
"""
import re
import sys
from pathlib import Path

import yaml

import manual_fairino as manual

HERE = Path(__file__).resolve().parent
WORDS = {"before", "checks"}   # args 에서 인자 이름이 아닌 칸


def rules() -> dict:
    return yaml.safe_load((HERE / "rules.yaml").read_text(encoding="utf-8"))


def unsupported() -> set:
    """연결되지 않는 함수의 열쇠. 제어PC 가 so 의 심볼로 만든 파일이 있으면 그것을, 없으면 헤더로 가린 것을 쓴다"""
    path = HERE / "unsupported.yaml"
    groups = yaml.safe_load(path.read_text(encoding="utf-8"))["unsupported"] if path.exists() else manual.unsupported()
    return {k for names in groups.values() for k in names}


def allowed(r=None) -> set:
    return {k for g in (r or rules())["allow"].values() for k in g["functions"]}


def denied_why(key: str, r=None):
    """금지한 함수면 (묶음 이름, 까닭), 아니면 None. 위에서부터 처음 맞는 묶음"""
    r = r or rules()
    if key in allowed(r):
        return None
    if key in unsupported():
        return "unsupported", "생성된 코드와 실행기 사이에서 연결되지 않는 꼴의 함수다"
    name = key.split("/")[0]
    for group, body in r["deny"].items():
        if key in body.get("functions", []) or any(re.search(p, name) for p in body.get("match", [])):
            return group, body["reason"]
    return None


def check() -> list:
    r, table, errors = rules(), manual.functions(), []
    keys = [k for k in table if not k.startswith("!")]
    listed = [k for g in r["allow"].values() for k in g["functions"]]
    for k in listed:
        if k not in table:
            errors.append(f"allow: 헤더에 없는 함수 {k}")
        elif k in unsupported():
            errors.append(f"allow: 연결되지 않는 함수 {k}")
        if listed.count(k) > 1:
            errors.append(f"allow: 두 번 나옴 {k}")
    for group, body in r["deny"].items():
        errors += [f"deny.{group}: 헤더에 없는 함수 {k}" for k in body.get("functions", []) if k not in table]
    for part in ("args", "hints"):
        for k, body in r.get(part, {}).items():
            if k not in listed:
                errors.append(f"{part}: allow 에 없는 함수 {k}")
            elif part == "args":
                names = {n for _, n, _ in table[k].args}
                errors += [f"args.{k}: 헤더에 없는 인자 {a}" for a in body if a not in names | WORDS]
    errors += [f"어느 묶음에도 없음: {k}" for k in keys if k not in listed and denied_why(k, r) is None]
    return errors


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    r, table = rules(), manual.functions()
    keys = [k for k in table if not k.startswith("!")]
    count = {}
    for k in keys:
        why = denied_why(k, r)
        count.setdefault("allow" if why is None else why[0], []).append(k)
    for group, names in count.items():
        print(f"{group:16} {len(names):4}")
    if "-v" in sys.argv:
        print("\nnot_opened:", " ".join(count.get("not_opened", [])))
    errors = check()
    print("\n".join(errors) if errors else f"\n통과: 함수 {len(keys)}개")
    sys.exit(1 if errors else 0)
