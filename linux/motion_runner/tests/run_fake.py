"""로봇 없이 so 생성과 읽기를 확인한다. 실행기 하나를 계속 띄워 두고 so 를 차례로 빌드해 돌린다.

사용: cmake -S . -B build && cmake --build build && python3 tests/run_fake.py
"""
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MOTION = ROOT.parents[1] / "motion"
GOOD = MOTION / "examples" / "pick_red_place_blue_hole.cpp"
GOOD_CALLS = 13  # 예제의 호출 수 (locate 2, movej 2, movel 6, gripper 3)

out = tempfile.mkdtemp(prefix="motion_so_")
runner = subprocess.Popen([ROOT / "build/motion_runner_fake", "--idle-timeout", "2", "--total-timeout", "4"],
                          stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
print(runner.stdout.readline().strip())
fails = 0


def build(cpp, include=None):
    env = {"PATH": "/usr/bin:/bin"}
    if include:
        env["INCLUDE_DIR"] = str(include)
    return subprocess.run([ROOT / "build_motion.sh", cpp, out], env=env, check=True,
                          capture_output=True, text=True).stdout.strip()


def check(title, cpp, expect, calls=None, include=None):
    """실행기를 다시 시작하지 않고, 지금 새로 빌드한 so 를 실행해 결과 줄과 호출 수를 본다."""
    global fails, last
    so = build(cpp, include)
    t = time.time()
    runner.stdin.write(f"run {so}\n")
    lines = []
    while not (lines and lines[-1].startswith("RESULT")):
        line = runner.stdout.readline()
        if not line:
            sys.exit(f"실행기가 죽었다: {title}, 코드 {runner.wait()}")
        lines.append(line.strip())
    last = lines
    n = sum(x.startswith("CALL") for x in lines)
    ok = re.search(expect, lines[-1]) and (calls is None or n == calls) and runner.poll() is None
    fails += not ok
    print(f"{'PASS' if ok else 'FAIL'} {title}: {lines[-1]} (호출 {n}, {time.time() - t:.2f}s)")
    for x in lines:
        if x.startswith("LOG"):
            print("     ", x)


T = ROOT / "tests"
check("정상", GOOD, r" ok run=0", GOOD_CALLS)
check("segfault", T / "segfault.cpp", r"crashed signal=11", 1)
check("정상 (segfault 뒤)", GOOD, r" ok run=0", GOOD_CALLS)
check("0 으로 나누기", T / "div_zero.cpp", r"crashed signal=8", 1)
check("정상 (0 나누기 뒤)", GOOD, r" ok run=0", GOOD_CALLS)
check("무한 루프", T / "infinite_loop.cpp", r"killed 함수 호출 없이", 1)
check("정상 (무한 루프 뒤)", GOOD, r" ok run=0", GOOD_CALLS)
check("끝없는 동작 호출", T / "infinite_calls.cpp", r"killed 전체 시간 초과")
check("동작 실패", T / "move_fails.cpp", r"run=1", 2)
check("없는 이름", T / "unknown_name.cpp", r"run=1", 1)
check("제한: 범위 밖", T / "limit_range.cpp", r"run=1 제한: x=950", 2)
check("제한: 속도 초과", T / "limit_speed.cpp", r"run=1 제한: 직선 속도 400", 2)
check("제한: 직선 가속도", T / "limit_acc.cpp", r"run=1 제한: 직선 가속도 1000", 2)
check("제한: 관절 가속도", T / "limit_acc_joint.cpp", r"run=1 제한: 관절 가속도 200", 1)
check("제한: 기울어진 자세", T / "limit_pose.cpp", r"run=1 제한: 그리퍼는 아래로", 2)
check("제한: 낮은 옆 이동", T / "limit_travel.cpp", r"run=1 제한: 옆으로 100 mm", 4)
check("제한: 좌표가 NaN", T / "limit_nan.cpp", r"run=1 제한: x=", 2)
check("제한: 홈이 아닌 movej", T / "limit_movej.cpp", r"run=1 제한: movej", 1)
check("낮은 곳에서 홈으로", T / "lift_home.cpp", r" ok run=0", 4)
if not any(x == "LIFT 80 -> 110 mm" for x in last):
    fails += 1
    print("FAIL 먼저 올리지 않음")
check("자식의 접근 차단", T / "sandbox.cpp", r" ok run=0", 1)
check("도중 exit(0)", T / "early_exit.cpp", r"crashed exit=0", 1)
try:
    build(T / "no_motion.cpp")
    fails += 1
    print("FAIL motion() 없음: 빌드가 되어 버렸다")
except subprocess.CalledProcessError as e:
    print("PASS motion() 없음: 빌드 오류 |", next(x for x in e.stderr.splitlines() if "undefined" in x))
# 헤더 버전만 올린 사본으로 빌드한 so
old = Path(tempfile.mkdtemp(prefix="motion_inc_"))
for f in (MOTION / "include").iterdir():
    (old / f.name).write_text(f.read_text().replace("MOTION_ABI_VERSION 1", "MOTION_ABI_VERSION 99"))
check("버전 불일치", GOOD, r"run=2", 0, include=old)
check("정상 (마지막)", GOOD, r" ok run=0", GOOD_CALLS)

# 네트워크로 받은 코드의 검사
H = '#include "motion.h"\n'
BODY = "void motion(Robot& robot, Gripper& gripper, Cam& cam) { gripper.open(); }\n"
for title, code, want in [
    ("예제", GOOD.read_text(), ""),
    ("주석과 문자열 속의 #", H + "// # 1번\n/* #include <x> */\n" + BODY + 'const char* s = "#1";\n', ""),
    ("다른 include", H + "#include <cstdio>\n" + BODY, "전처리"),
    ("절대 경로 include", H + '#include "/etc/passwd"\n' + BODY, "전처리"),
    ("주석 뒤의 include", H + '/* */ #include "/etc/passwd"\n' + BODY, "전처리"),
    ("%: 로 쓴 include", H + '%:include "/etc/passwd"\n' + BODY, "전처리"),
    ("define", H + "#define X 1\n" + BODY, "전처리"),
    ("줄 이어 쓰기", H + '#\\\ninclude "/etc/passwd"\n' + BODY, "줄 끝"),
    ("asm", H + 'asm(".incbin \\"/etc/passwd\\"");\n' + BODY, "쓸 수 없는 이름"),
    ("__asm__", H + '__asm__("nop");\n' + BODY, "쓸 수 없는 이름"),
    ("raw 문자열", H + 'const char* s = R"(x)";\n' + BODY, "raw"),
]:
    got = subprocess.run([ROOT / "build/source_check"], input=code, capture_output=True, text=True).stdout
    ok = got.startswith(want) and bool(got) == bool(want)
    fails += not ok
    print(f"{'PASS' if ok else 'FAIL'} 코드 검사, {title}: {got or '통과'}")

runner.stdin.write("quit\n")
runner.wait(5)
print("실패", fails)
sys.exit(fails > 0)
