"""로봇 묶음용 코드의 검사기와 모의 실행이 잘못된 코드를 막는지 확인한다. LLM 과 로봇은 쓰지 않는다.
시험할 코드는 로봇마다 다르므로 묶음의 tests/check_cases.py 에 있다:
  CASES = [(이름, 코드, 막아야 하는 곳, 까닭에 들어 있어야 하는 말), ...]
  막아야 하는 곳: None(통과) / "check" / "build" / "motion" / "unverified"
  PAIRS (없어도 됨) = {이름: 집어서 놓은 쌍의 목록}   통과한 코드의 모의 실행 결과
사용: python test_robot_check.py --pack <묶음 이름> [-v]"""
import argparse
import importlib.util
import sys

import cpp_check
import robot_check
import robot_dry_run
import robot_generate
import robot_pack


def blocked_at(pack, scene, code: str):
    """(막은 곳, 까닭, 집어서 놓은 쌍)"""
    try:
        code = robot_check.with_include(code)
        robot_check.check(pack, code, [*scene["objects"], *scene["places"]])
    except cpp_check.CheckError as e:
        return "check", str(e), None
    try:
        calls = robot_dry_run.trace(pack, code, scene)
    except robot_dry_run.BuildError as e:
        return "build", str(e), None
    except robot_dry_run.MotionError as e:
        return "motion", str(e), None
    try:
        done = robot_dry_run.analyze(pack, calls, scene)
    except robot_dry_run.MotionError as e:
        return "motion", str(e), None
    except robot_dry_run.Unverified as e:
        return "unverified", str(e), None
    return None, "", [list(p) for p in done["pairs"]]


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--pack", required=True)
    ap.add_argument("-v", action="store_true", help="까닭을 줄이지 않고 출력")
    args = ap.parse_args()
    pack = robot_pack.load(args.pack)
    scene = robot_generate.with_limits(pack)
    spec = importlib.util.spec_from_file_location("check_cases", pack.folder / "tests" / "check_cases.py")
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
