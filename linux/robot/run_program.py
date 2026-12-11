"""생성된 스킬 프로그램을 검사한 뒤 시뮬레이터(또는 실기)에서 실행한다.

사용:
  source ~/ros2_ws/install/setup.bash
  python3 robot/run_program.py generated/<파일>.py          # 확인 후 실행
  python3 robot/run_program.py generated/<파일>.py --dry-run  # 검사만
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import skills  # noqa: E402
from program_check import is_refusal, validate  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("program", type=Path)
    ap.add_argument("--dry-run", action="store_true", help="검사만 하고 실행하지 않음")
    ap.add_argument("-y", "--yes", action="store_true", help="실행 확인을 묻지 않음")
    args = ap.parse_args()

    code = args.program.read_text(encoding="utf-8")
    try:
        steps = validate(code, skills.load_config())
    except ValueError as e:
        print(f"[거부] {e}")
        return 1
    if is_refusal(steps):
        print(f"[수행 불가] {steps[0][1][0]}\n실행할 동작이 없습니다.")
        return 2

    print("실행할 단계:")
    for i, (name, a) in enumerate(steps, start=1):
        print(f"  {i}. {name}({', '.join(repr(x) for x in a)})")
    if args.dry_run:
        return 0
    if not args.yes and input("실행할까요? [y/N] ").strip().lower() != "y":
        print("취소")
        return 0

    skills.init()
    for i, (name, a) in enumerate(steps, start=1):
        print(f"[{i}/{len(steps)}] {name}{tuple(a) if a else '()'}")
        skills.SKILLS[name](*a)
    print("완료")
    return 0


if __name__ == "__main__":
    sys.exit(main())
