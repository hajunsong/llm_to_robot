"""FAIRINO SDK 의 헤더(robot.h)와 라이브러리(libfairino.so)에서 전달 코드와 지원 목록을 만든다.

사용: python3 gen_fairino.py <SDK 의 헤더 폴더> <libfairino.so> <출력 폴더> [--yaml <unsupported.yaml> --tag <SDK 태그>]
  stubs_fairino.inc     자식 쪽. FRRobot 의 함수를 같은 이름으로 정의해, 인자를 묶어 실행기로 보내고 답을 푼다
  dispatch_fairino.inc  실행기 쪽. 받은 것을 풀어 규칙과 대조한 뒤 진짜 FRRobot 함수를 부르고 답을 묶는다
  names_fairino.inc     함수 번호 → "이름/인자 개수"
  unsupported.yaml (--yaml 을 줄 때만) 전달 코드를 만든 함수와 만들지 못한 함수를 사유별로. 모델PC 의 생성기도 읽는다

헤더는 인자의 이름과 배열 크기를, 라이브러리의 심볼은 그 함수가 실제로 있는지를 준다.
포인터와 참조 인자는 입력인지 출력인지 헤더로 알 수 없어 양쪽으로 복사한다 (const 는 보내기만 한다).

만들지 않는 것 (unsupported.yaml 의 사유 이름):
  std_argument         인자에 std:: 형이 있다. 생성 코드(libc++)와 자식(libstdc++)의 심볼 이름이 다르다
  same_name_and_count  이름과 인자 개수가 같은 함수가 둘 이상이다. 규칙 파일의 열쇠(이름/개수)로 가릴 수 없다
  unknown_pointer      크기를 알 수 없는 포인터(char*, void*)나 복사할 수 없는 형이 있다
  function_pointer     함수 포인터를 받는다
  not_in_library       헤더에는 있지만 라이브러리에 없다
"""
import re
import subprocess
import sys
from collections import Counter
from pathlib import Path

PRIM = {
    "int", "float", "double", "bool", "char", "short", "long", "unsigned", "size_t", "errno_t",
    "unsigned char", "unsigned short", "unsigned int", "unsigned long", "long long", "unsigned long long",
    "uint8_t", "int8_t", "uint16_t", "int16_t", "uint32_t", "int32_t", "uint64_t", "int64_t",
}


def strip_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def split_args(args):
    """괄호와 꺾쇠 안의 쉼표는 나누지 않는다"""
    out, depth, cur = [], 0, ""
    for c in args:
        if c in "<([":
            depth += 1
        elif c in ">)]":
            depth -= 1
        if c == "," and depth == 0:
            out.append(cur)
            cur = ""
        else:
            cur += c
    if cur.strip():
        out.append(cur)
    return [a.strip() for a in out]


def struct_types(types_header):
    """robot_types.h 의 구조체·열거형 이름 → 그대로 복사해도 되는지"""
    text = strip_comments(open(types_header, encoding="utf-8", errors="replace").read())
    found = {}
    for m in re.finditer(r"\b(struct|enum(?:\s+class)?)\s+(\w+)?\s*(?::\s*\w+\s*)?\{", text):
        depth, i = 1, m.end()
        while depth and i < len(text):
            depth += {"{": 1, "}": -1}.get(text[i], 0)
            i += 1
        body = text[m.end():i - 1]
        tail = re.match(r"\s*(\w+)?\s*;", text[i:])
        names = {n for n in (m.group(2), tail.group(1) if tail else None) if n}
        # 멤버에 std:: 형이 있으면 바이트로 복사할 수 없다. 함수 안에서만 쓰는 것(std::to_string 등)은 괜찮다
        members = re.sub(r"\{[^{}]*\}", "", body)
        plain = m.group(1).startswith("enum") or not re.search(r"std::\w+(<[^;]*>)?\s+\w+\s*(=[^;]*)?;", members)
        for n in names:
            found[n] = plain
    # 구조체가 다른 구조체를 멤버로 가지면 그쪽을 따른다
    return found


def public_declarations(header):
    text = strip_comments(open(header, encoding="utf-8", errors="replace").read())
    body = text[text.index("FRRobot", text.index("class FR_LIB_EXPORT")):]
    public = body[:body.index("private:")]
    out = []
    for m in re.finditer(r"([\w:<> \*&]+?)\s+(\w+)\s*\(([^;{]*)\)\s*;", public):
        ret, name, args = m.group(1).split("public:")[-1].strip(), m.group(2), " ".join(m.group(3).split())
        if name == "FRRobot" or not ret:
            continue
        params = []
        for a in split_args(args) if args and args != "void" else []:
            a = a.split("=")[0].strip()
            mm = re.match(r"^(.*?)(\w+)((?:\s*\[[^\]]*\])*)$", a)
            if mm:
                typ, pname, dims = mm.group(1).strip(), mm.group(2), mm.group(3).replace(" ", "")
            else:  # 이름 없이 형만 적은 인자 (JointPos* 처럼 기호로 끝난다)
                typ, pname, dims = a, "", ""
            if not typ or typ in ("const", "unsigned"):  # 형이 한 낱말뿐: 이름이 없다
                typ, pname = (typ + " " + pname).strip(), ""
            params.append((" ".join(typ.replace("*", " * ").replace("&", " & ").split()), pname, dims))
        out.append((ret, name, params))
    return out


def library_methods(so):
    """라이브러리가 내보내는 FRRobot 함수의 (이름, 인자 개수)"""
    lines = subprocess.run(["nm", "-DC", "--defined-only", so], capture_output=True, text=True, check=True).stdout.splitlines()
    found = Counter()
    for line in lines:
        m = re.match(r"^[0-9a-f]+ T FRRobot::(\w+)\((.*)\)$", line)
        if m:
            found[(m.group(1), len(split_args(m.group(2))) if m.group(2) not in ("", "void") else 0)] += 1
    return found


def classify(typ, dims, structs):
    """인자 하나의 종류와, 만들 수 없으면 그 사유"""
    if "(" in typ:  # 함수 포인터는 그 안에 std:: 가 있어도 함수 포인터로 센다
        return None, "function_pointer"
    if "std::" in typ or re.search(r"\b(vector|string)\b", typ):
        return None, "std_argument"
    const = typ.startswith("const ") or " const" in typ
    base = typ.replace("const ", "").replace(" const", "").strip()
    stars, refs = base.count("*"), base.count("&")
    base = base.replace("*", "").replace("&", "").strip()
    known = base in PRIM or structs.get(base, False)
    if stars > 1 or (stars and refs):
        return None, "unknown_pointer"
    if dims:
        # 크기를 적지 않은 배열(int x[])은 몇 개를 복사할지 알 수 없다
        return (("arr", base, const), None) if known and "[]" not in dims else (None, "unknown_pointer")
    if stars:
        if base == "char":
            return (("str", base, const), None) if const else (None, "unknown_pointer")
        return (("ptr", base, const), None) if known else (None, "unknown_pointer")
    if refs:
        return (("ref", base, const), None) if known else (None, "unknown_pointer")
    return (("value", base, const), None) if known else (None, "unknown_pointer")


def main():
    include, so, out = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3])
    yaml_path = sys.argv[sys.argv.index("--yaml") + 1] if "--yaml" in sys.argv else None
    tag = sys.argv[sys.argv.index("--tag") + 1] if "--tag" in sys.argv else "?"
    out.mkdir(parents=True, exist_ok=True)
    structs = struct_types(include / "robot_types.h")
    decls = public_declarations(include / "robot.h")
    in_library = library_methods(so)
    same = Counter((name, len(ps)) for _, name, ps in decls)

    stubs, dispatch, names = [], [], []
    unsupported = {k: [] for k in ("std_argument", "same_name_and_count", "unknown_pointer", "function_pointer", "not_in_library")}
    for ret, name, ps in decls:
        key = f"{name}/{len(ps)}"
        kinds, why = [], None
        for typ, _, dims in ps:
            kind, reason = classify(typ, dims, structs)
            kinds.append(kind)
            # 사유가 여럿이면 std 가 먼저다 (연결 자체가 되지 않는다)
            if reason and (why is None or (reason == "std_argument" and why != "function_pointer")):
                why = reason
        if ret not in ("errno_t", "int", "void") and why is None:
            why = "unknown_pointer"
        if why is None and same[(name, len(ps))] > 1:
            why = "same_name_and_count"
        if why is None and (name, len(ps)) not in in_library:
            why = "not_in_library"
        if why:
            if key not in unsupported[why]:
                unsupported[why].append(key)
            continue

        fid = len(names)
        names.append(key)
        signature, s, d, call, back_s, back_d = [], [f"    FrOut o({fid});"], [f"case {fid}: {{  // {key}", "    FrArgs args;"], [], [], []
        for i, ((typ, pname, dims), (kind, base, const)) in enumerate(zip(ps, kinds)):
            p, label = f"p{i}", pname or f"a{i}"
            signature.append(f"{typ} {p}{dims}")
            if kind == "value":
                s.append(f"    o.put(&{p}, sizeof {p});")
                d.append(f"    {base} {p}{{}}; in.get(&{p}, sizeof {p});")
                d.append(f'    args.{"num" if base in PRIM else "obj"}("{label}", &{p});')
                call.append(p)
            elif kind == "ref":
                s.append(f"    o.put(&{p}, sizeof {p});")
                d.append(f"    {base} {p}{{}}; in.get(&{p}, sizeof {p});")
                d.append(f'    args.{"num" if base in PRIM else "obj"}("{label}", &{p});')
                call.append(p)
                if not const:
                    back_d.append(f"    out.put(&{p}, sizeof {p});")
                    back_s.append(f"    r.get(&{p}, sizeof {p});")
            elif kind == "ptr":
                s.append(f"    o.putp({p}, sizeof({base}));")
                d.append(f"    {base} {p}{{}}; const bool h{i} = in.getp(&{p}, sizeof {p});")
                d.append(f'    if (h{i}) args.{"num" if base in PRIM else "obj"}("{label}", &{p});')
                call.append(f"h{i} ? &{p} : nullptr")
                if not const:
                    back_d.append(f"    out.putp(h{i} ? &{p} : nullptr, sizeof {p});")
                    back_s.append(f"    r.getp({p}, sizeof({base}));")
            elif kind == "arr":
                s.append(f"    o.putp({p}, sizeof({base}{dims}));")
                d.append(f"    {base} {p}{dims}{{}}; const bool h{i} = in.getp({p}, sizeof {p});")
                if base in PRIM and base != "char" and dims.count("[") == 1:
                    d.append(f'    if (h{i}) args.arr("{label}", {p}, sizeof {p} / sizeof {p}[0]);')
                call.append(f"h{i} ? {p} : nullptr")
                if not const:
                    back_d.append(f"    out.putp(h{i} ? {p} : nullptr, sizeof {p});")
                    back_s.append(f"    r.getp({p}, sizeof({base}{dims}));")
            elif kind == "str":
                s.append(f"    o.puts({p});")
                d.append(f"    std::string {p}; const bool h{i} = in.gets({p});")
                call.append(f"h{i} ? {p}.c_str() : nullptr")
        s.append("    FrIn r = o.call();")
        d.append(f'    if (!pass.permit("{key}", args, out)) break;')
        invoke = f"sdk.{name}({', '.join(call)})"
        if ret == "void":
            d.append(f'    pass.invoke("{key}", args, [&] {{ {invoke}; return 0; }});')
            d.append("    if (pass.stopped(out)) break;")
        else:
            d.append(f'    {ret} r = pass.invoke("{key}", args, [&] {{ return {invoke}; }});')
            d.append("    if (pass.stopped(out)) break;")
            d.append("    out.put(&r, sizeof r);")
            s.append(f"    {ret} v{{}}; r.get(&v, sizeof v);")
        d += back_d
        s += back_s
        d.append("    break; }")
        s.append("    return v;" if ret != "void" else "    return;")
        stubs.append(f"{ret} FRRobot::{name}({', '.join(signature)}) {{\n" + "\n".join(s) + "\n}")
        dispatch.append("\n".join(d))

    (out / "stubs_fairino.inc").write_text("\n".join(stubs) + "\n")
    (out / "dispatch_fairino.inc").write_text("\n".join(dispatch) + "\n")
    (out / "names_fairino.inc").write_text("".join(f'"{n}",\n' for n in names))
    total = sum(len(v) for v in unsupported.values())
    print(f"gen_fairino: 선언 {len(decls)}개, 전달 코드 {len(names)}개, 만들지 않음 {total}개 "
          + " ".join(f"{k}={len(v)}" for k, v in unsupported.items()))
    if yaml_path:
        def flow(items):
            return "[" + ", ".join(items) + "]"
        lines = [
            "# 손으로 고치지 않는 파일. robots/fairino_fr3/runner/gen_fairino.py 가 SDK 의 헤더와 라이브러리에서 만든다.",
            "# SDK 태그가 바뀌면 다시 만든다. 열쇠는 함수 이름/인자 개수.",
            f"sdk_tag: {tag}",
            "made_by: runner/gen_fairino.py",
            "unsupported:",
        ]
        comments = {
            "std_argument": "인자에 std:: 형이 있어 연결되지 않는다",
            "same_name_and_count": "이름과 인자 개수가 같은 함수가 둘 이상이다",
            "unknown_pointer": "크기를 알 수 없는 포인터나 복사할 수 없는 형이 있다",
            "function_pointer": "함수 포인터를 받는다",
            "not_in_library": "헤더에는 있지만 라이브러리에 없다",
        }
        for k, v in unsupported.items():
            lines.append(f"  # {comments[k]}")
            lines.append(f"  {k}: {flow(sorted(v))}")
        lines.append("# 전달 코드가 만들어진 것. rules.yaml 은 이 가운데서 허용과 금지를 나눈다")
        lines.append("supported:")
        lines += [f"  - {n}" for n in names]
        Path(yaml_path).write_text("\n".join(lines) + "\n")


main()
