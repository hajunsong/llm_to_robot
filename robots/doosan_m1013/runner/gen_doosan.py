"""두산 헤더(DRFLEx.h)의 C 함수 선언에서 전달 코드를 만든다. 빌드할 때 돈다.

사용: python3 gen_doosan.py <두산 include 폴더> <출력 폴더>
  stubs_doosan.inc     자식 쪽. 같은 이름의 C 함수가 인자를 묶어 실행기로 보내고 답을 푼다
  dispatch_doosan.inc  실행기 쪽. 받은 것을 풀어 규칙과 대조한 뒤 진짜 DRFL 함수를 부르고 답을 묶는다
  names_doosan.inc     함수 번호 → 이름
  enums_doosan.inc     열거형 값의 이름 → 숫자 (규칙 파일에서 이름으로 쓴다)

만들지 못하는 것: 콜백을 받는 함수, 크기를 모르는 포인터 인자, 배열 포인터 반환, 핸들 만들기/없애기.
배열과 구조체 포인터는 입력인지 출력인지 헤더로 알 수 없어 양쪽으로 복사한다.
"""
import re
import sys
from pathlib import Path

PRIM = {"float", "int", "unsigned char", "unsigned short", "unsigned int", "bool", "double", "char"}
# 끝난 뒤 돌아오는 이동. 실행기가 비동기 짝으로 바꿔 보내고(pass_doosan.cpp 의 start_ 함수), 자식이 check_motion 을 묻는다
SYNC_MOTIONS = ["_movej", "_movel", "_movejx", "_movec", "_movesj", "_movesx", "_moveb", "_move_spiral", "_move_periodic"]
HANDLES = {"_create_robot_control_udp", "_destroy_robot_control_udp", "_CreateRobotControl", "_DestroyRobotControl"}
NOT_IN_LIBRARY = {"_MultiJog"}  # 헤더에는 있지만 libDRFL.a 에 없다


def declarations(header):
    out = []
    for line in open(header, encoding="utf-8", errors="replace"):
        s = line.strip()
        if not s.startswith("DRFL_API"):
            continue
        s = s[len("DRFL_API"):].split("//")[0].strip()
        m = re.match(r"^(\w+)\s*\(\*\s*(_\w+)\((.*)\)\)\s*(\[\d+\])\s*;$", s)
        if m:  # 배열 포인터를 돌려주는 함수: float(* f(...))[3]
            s = f"{m.group(1)}(*){m.group(4)} {m.group(2)}({m.group(3)});"
        m = re.match(r"^(.*?)\s(_\w+)\s*\((.*)\)\s*;?\s*$", s)
        if not m:
            raise SystemExit(f"읽지 못한 선언: {s}")
        ret, name, args = m.group(1).strip(), m.group(2), m.group(3).strip()
        params = []
        for a in [x.strip() for x in args.split(",")] if args and args != "void" else []:
            a = re.sub(r"/\*.*", "", a).split("=")[0].strip()
            mm = re.match(r"^(.*?)(\w+)((?:\s*\[[^\]]*\])*)$", a)
            typ, pname, dims = mm.group(1).strip(), mm.group(2), mm.group(3).replace(" ", "")
            if not typ:
                typ, pname = pname, f"a{len(params)}"
            params.append((typ, pname, dims))
        out.append((ret, name, params))
    return out


def enums(headers):
    """typedef enum { A, B = 1 } NAME; → {NAME: [A, B]}"""
    found = {}
    for h in headers:
        text = re.sub(r"/\*.*?\*/", "", open(h, encoding="utf-8", errors="replace").read(), flags=re.S)
        text = re.sub(r"//[^\n]*", "", text)
        for body, name in re.findall(r"typedef\s+enum\s*\w*\s*\{([^}]*)\}\s*(\w+)\s*;", text):
            if "#" in body:
                continue  # 조건부 컴파일이 섞인 것은 뺀다
            found[name] = [e.split("=")[0].strip() for e in body.split(",") if e.split("=")[0].strip()]
    return found


def kind_of_param(t, dims):
    if t == "LPROBOTCONTROL": return "handle"
    if t.startswith("TOn"): return "callback"
    if t == "const char*": return "str"
    if dims: return "arr" if t in PRIM else "structarr"
    if t.endswith("*"): return "rawptr"
    if t.startswith("LP"): return "lp"
    return "scalar"


def kind_of_return(t):
    if t == "void": return "void"
    if t == "const char*": return "str"
    if t == "LPROBOTCONTROL": return "handle"
    if "(*)" in t: return "arrptr"
    if t.startswith("LP"): return "lp"
    return "scalar"


def main():
    include, out = Path(sys.argv[1]), Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    enum_types = enums([include / "DRFC.h", include / "DRFS.h"])
    stubs, dispatch, names, seen = [], [], [], set()
    for ret, name, ps in declarations(include / "DRFLEx.h"):
        if name in seen or name in NOT_IN_LIBRARY or name in HANDLES:
            continue
        seen.add(name)
        pk = [kind_of_param(t, d) for t, _, d in ps]
        rk = kind_of_return(ret)
        if "callback" in pk or "rawptr" in pk or rk in ("arrptr", "handle"):
            continue
        fid = len(names)
        names.append(name)
        sync = name in SYNC_MOTIONS
        signature = ", ".join(f"{t} {p}{d}" for t, p, d in ps)
        s = [f"static {ret} remote{name}({signature}) {{" if sync else f"{ret} {name}({signature}) {{", f"    Out o({fid});"]
        d = [f"case {fid}: {{  // {name}", "    Args args;"]
        call = []
        for (t, p, dm), k in zip(ps, pk):
            if k == "handle":
                call.append("pass.handle()")
            elif k == "scalar":
                s.append(f"    o.put(&{p}, sizeof {p});")
                d.append(f"    {t} {p}; in.get(&{p}, sizeof {p});")
                if t in PRIM or t in enum_types:
                    d.append(f'    args.number("{p}", double({p}));')
                call.append(p)
            elif k in ("arr", "structarr"):
                s.append(f"    o.putp({p}, sizeof({t}{dm}));")
                d.append(f"    {t} {p}{dm}; const bool has_{p} = in.getp({p}, sizeof({t}{dm}));")
                if k == "arr":
                    d.append(f'    if (has_{p}) args.array("{p}", reinterpret_cast<const {t}*>({p}), sizeof({t}{dm}) / sizeof({t}));')
                call.append(f"has_{p} ? {p} : nullptr")
            elif k == "lp":
                s.append(f"    o.putp({p}, sizeof(*{p}));")
                d.append(f"    std::remove_pointer_t<{t}> {p}; const bool has_{p} = in.getp(&{p}, sizeof {p});")
                call.append(f"has_{p} ? &{p} : nullptr")
            elif k == "str":
                s.append(f"    o.puts({p});")
                d.append(f"    std::string {p}; const bool has_{p} = in.gets({p});")
                call.append(f"has_{p} ? {p}.c_str() : nullptr")
        d.append(f'    if (!pass.permit("{name[1:]}", args, out)) break;')
        s.append("    In r = o.call();")
        own = ", ".join(c for c in call if c != "pass.handle()")
        if sync:
            invoke = f"pass.start{name}({own})"
        elif name == "_check_motion":
            invoke = "pass.check_motion()"
        else:
            invoke = f"pass.locked([&] {{ return {name}({', '.join(call)}); }})"
        if rk == "void":
            d.append(f"    pass.locked([&] {{ {name}({', '.join(call)}); return 0; }}); out.ok();")
        elif rk == "scalar":
            d.append(f"    {ret} r = {invoke};")
            if sync:
                d.append('    if (!r) { pass.failed(out); break; }')
            if name == "_check_motion":
                d.append('    if (r < 0) { pass.failed(out); break; }')
            d.append("    out.ok(); out.put(&r, sizeof r);")
            s.append(f"    {ret} v{{}}; r.get(&v, sizeof v);")
        elif rk == "lp":
            d.append(f"    {ret} r = {invoke};")
            d.append(f'    if (!r) {{ pass.no_value(out); break; }}')
            d.append("    out.ok(); out.putp(r, sizeof(*r));")
            s.append(f"    static std::remove_pointer_t<{ret}> buf; {ret} v = r.getp(&buf, sizeof buf) ? &buf : nullptr;")
        elif rk == "str":
            d.append(f"    const char* r = {invoke}; out.ok(); out.puts(r);")
            s.append("    static std::string buf; const char* v = r.gets(buf) ? buf.c_str() : nullptr;")
        for (t, p, dm), k in zip(ps, pk):
            if k in ("arr", "structarr"):
                d.append(f"    out.putp(has_{p} ? {p} : nullptr, sizeof({t}{dm}));")
                s.append(f"    r.getp({p}, sizeof({t}{dm}));")
            elif k == "lp":
                d.append(f"    out.putp(has_{p} ? &{p} : nullptr, sizeof {p});")
                s.append(f"    r.getp({p}, sizeof(*{p}));")
        s += ["    return v;" if rk != "void" else "    return;", "}"]
        if sync:
            passed = ", ".join(p for _, p, _ in ps)
            s += [f"{ret} {name}({signature}) {{", f"    const {ret} v = remote{name}({passed});", "    wait_motion();", "    return v;", "}"]
        d.append("    break; }")
        stubs.append("\n".join(s))
        dispatch.append("\n".join(d))
    missing = [m for m in SYNC_MOTIONS if m not in names]
    if missing:
        raise SystemExit(f"헤더에 없는 이동 함수: {missing}")
    (out / "stubs_doosan.inc").write_text("\n".join(stubs) + "\n")
    (out / "dispatch_doosan.inc").write_text("\n".join(dispatch) + "\n")
    (out / "names_doosan.inc").write_text("".join(f'"{n[1:]}",\n' for n in names))
    (out / "enums_doosan.inc").write_text("".join(f'{{"{e}", double({e})}},\n' for es in enum_types.values() for e in es))
    print(f"gen_doosan: 함수 {len(names)}개, 열거형 값 {sum(len(v) for v in enum_types.values())}개")


main()
