"""로봇 묶음용 코드의 검사기와 모의 실행이 잘못된 코드를 막는지 확인한다. LLM 과 로봇은 쓰지 않는다.
시험할 코드는 tests/check_cases_fairino.py 에 있다:
  CASES = [(이름, 코드, 막아야 하는 곳, 까닭에 들어 있어야 하는 말), ...]
  막아야 하는 곳: None(통과) / "check" / "build" / "motion" / "unverified"
  PAIRS (없어도 됨) = {이름: 집어서 놓은 쌍의 목록}   통과한 코드의 모의 실행 결과
사용: python test_check_fairino.py [-v]"""
import argparse
import importlib.util
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # 이 로봇의 생성기
import check_fairino  # noqa: E402
import dry_run_fairino  # noqa: E402
import generate_fairino  # noqa: E402
import pack_fairino  # noqa: E402
import cpp_check  # noqa: E402


def blocked_at(pack, scene, code: str):
    """(막은 곳, 까닭, 집어서 놓은 쌍)"""
    try:
        code = check_fairino.with_include(code)
        check_fairino.check(pack, code, [*scene["objects"], *scene["places"]])
    except cpp_check.CheckError as e:
        return "check", str(e), None
    try:
        calls = dry_run_fairino.trace(pack, code, scene)
    except dry_run_fairino.BuildError as e:
        return "build", str(e), None
    except dry_run_fairino.MotionError as e:
        return "motion", str(e), None
    try:
        done = dry_run_fairino.analyze(pack, calls, scene)
    except dry_run_fairino.MotionError as e:
        return "motion", str(e), None
    except dry_run_fairino.Unverified as e:
        return "unverified", str(e), None
    return None, "", [list(p) for p in done["pairs"]]


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--pack", default=Path(__file__).resolve().parents[1].name)
    ap.add_argument("-v", action="store_true", help="까닭을 줄이지 않고 출력")
    args = ap.parse_args()
    pack = pack_fairino.load(args.pack)
    scene = generate_fairino.with_limits(pack)
    spec = importlib.util.spec_from_file_location("check_cases", pack.folder / "tests" / "check_cases_fairino.py")
    cases = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(cases)
    failed = 0
    for name, code, want, text in cases.CASES:
        got, why, pairs = blocked_at(pack, scene, code)
        ok = got == want and text in why
        if ok and name in getattr(cases, "PAIRS", {}):
            ok = pairs == [list(p) for p in cases.PAIRS[name]]
            why = f"{pairs}"
        failed += not ok
        shown = why if args.v else (why.splitlines()[0][:130] if why else "")
        print(f"{'통과' if ok else '실패'} {name}: {got or '허용'} {shown}")
    print(f"{len(cases.CASES) - failed}/{len(cases.CASES)}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
