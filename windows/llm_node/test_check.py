"""검사기와 모의 실행이 잘못된 코드를 막는지 확인한다. LLM 과 로봇은 쓰지 않는다. 사용: python test_check.py"""
import sys

import cpp_check
import dry_run
from generate import HERE, load_scene

SCENE = load_scene("scene.yaml")
NAMES = [*SCENE["objects"], *SCENE["places"]]
GOOD = (HERE.parents[1] / "motion/examples/pick_red_place_blue_hole.cpp").read_text(encoding="utf-8")


def wrap(body: str) -> str:
    return '#include "motion.h"\nvoid motion(Robot& robot, Gripper& gripper, Cam& cam) {\n' + body + "\n}\n"


# (이름, 코드, 막아야 하는 곳: None / check / build / motion)
CASES = [
    ("기준 예제", GOOD, None),
    ("for 와 계산", wrap('posx c = cam.locate("red_cube"); for (int i = 0; i < 2; ++i) '
                      "{ robot.movel(posx(c.x, c.y, c.z + 100 * (i + 1), 0, 180, 0), 150, 150); }"), None),
    ("다른 include", '#include <cstdlib>\n' + GOOD, "check"),
    ("매크로", '#define A 1\n' + GOOD, "check"),
    ("system 호출", wrap('system("dir");'), "check"),
    ("다른 함수 호출", wrap("abort();"), "check"),
    ("std 사용", wrap("std::abort();"), "check"),
    ("배열", wrap("double a[3]; a[5] = 1; robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60);"), "check"),
    ("포인터", wrap("double *p = 0; *p = 1;"), "check"),
    ("주소 변환", wrap("int n = 5; double q = *(double*)n;"), "check"),
    ("참조", wrap("double a = 1; double &b = a;"), "check"),
    ("while", wrap("while (true) robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60);"), "check"),
    ("함수 추가", GOOD + "\nvoid other() {}\n", "check"),
    ("전역 변수 초기화", '#include "motion.h"\nint g = 1;\nvoid motion(Robot& robot, Gripper& gripper, Cam& cam) { robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60); }', "check"),
    ("없는 기능", wrap("robot.set_digital(1);"), "check"),
    ("없는 이름", wrap('posx c = cam.locate("purple_cube"); robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60);'), "check"),
    ("선언 안 한 변수", wrap("robot.movel(posx(height, 0, 0, 0, 180, 0), 150, 150);"), "build"),
    ("실행 중 0 나누기", wrap("int a = 1; for (int i = 0; i < 2; ++i) { a = 5 / (1 - i); } robot.movel(posx(500, a, 200, 0, 180, 0), 150, 150);"), "motion"),
    ("끝없는 반복", wrap("int k = 0; for (;;) { k = 1 - k; }"), "motion"),
    ("끝없는 동작", wrap("for (;;) { robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60); }"), "motion"),
    ("테이블 아래", wrap("robot.movel(posx(550, 0, 20, 0, 180, 0), 150, 150);"), "motion"),
    ("작업 영역 밖", wrap("robot.movel(posx(2000, 0, 200, 0, 180, 0), 150, 150);"), "motion"),
    ("너무 빠름", wrap("robot.movel(posx(550, 0, 200, 0, 180, 0), 900, 150);"), "motion"),
    ("가속도 초과", wrap("robot.movel(posx(550, 0, 200, 0, 180, 0), 150, 900);"), "motion"),
    ("관절 가속도 초과", wrap("robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 600);"), "motion"),
    ("홈이 아닌 movej", wrap("robot.movej(posj(0, 0, 90, 0, 90, 90), 60, 60);"), "motion"),
    ("그리퍼가 아래를 안 봄", wrap("robot.movel(posx(550, 0, 200, 0, 90, 0), 150, 150);"), "motion"),
    ("옛 함수: 로봇에 그리퍼", wrap("robot.open_gripper();"), "check"),
    ("옛 함수: move_home", wrap("robot.move_home();"), "check"),
    ("posx 포인터", wrap("posx *p = 0;"), "check"),
    ("낮은 높이로 옆 이동", wrap('posx c = cam.locate("red_cube"); posx h = cam.locate("blue_hole"); gripper.open();'
                         "robot.movel(posx(c.x, c.y, c.z, 0, 180, 0), 150, 150); gripper.close(); robot.movel(posx(h.x, h.y, h.z, 0, 180, 0), 150, 150);"), "motion"),
    ("빈 곳에서 집기", wrap("robot.movel(posx(600, 0, 200, 0, 180, 0), 150, 150); gripper.close();"), "motion"),
    ("든 채로 끝남", wrap('posx c = cam.locate("red_cube"); gripper.open(); robot.movel(posx(c.x, c.y, c.z, 0, 180, 0), 150, 150); gripper.close();'), "motion"),
    ("그리퍼를 안 열고 내려감", wrap('posx c = cam.locate("red_cube"); robot.movel(posx(c.x, c.y, c.z, 0, 180, 0), 150, 150); gripper.close();'), "motion"),
    ("그리퍼를 안 열고 물체 위까지만", wrap('posx c = cam.locate("red_cube"); robot.movel(posx(c.x, c.y, c.z + 100, 0, 180, 0), 150, 150);'), None),
    ("아무것도 안 함", wrap("double a = 1;"), "motion"),
]

# 틀 장면. A: 왼쪽 파랑, 오른쪽 흰색. B: 오른쪽 파랑
FRAMES = load_scene("scene_frames.yaml")
FRAMES["frames"]["B"]["slots"]["right"] = "blue"


def carry(source: str, target: str, opened="gripper.open();", turn="p.a", height=100) -> str:
    return wrap(f"""posx p = cam.locate("{source}"); posx q = cam.locate("{target}"); {opened}
robot.movel(posx(p.x, p.y, p.z + 100, p.a, 180, 0), 150, 150); robot.movel(posx(p.x, p.y, p.z, {turn}, 180, 0), 50, 50); gripper.close();
robot.movel(posx(p.x, p.y, p.z + {height}, p.a, 180, 0), 50, 50); robot.movel(posx(q.x, q.y, q.z + {height}, q.a, 180, 0), 150, 150);
robot.movel(q, 50, 50); gripper.open(); robot.movel(posx(q.x, q.y, q.z + 100, q.a, 180, 0), 50, 50);""")


FRAME_CASES = [
    ("틀: 빈 칸으로 옮기기", carry("A_left", "B_left"), None),
    ("틀: 찬 칸에 놓기", carry("A_left", "B_right"), "motion"),
    ("틀: 빈 칸에서 집기", carry("C_left", "B_left"), "motion"),
    ("틀: 그리퍼를 안 열고 내려감", carry("A_left", "B_left", opened=""), "motion"),
    ("틀: 낮은 곳에서 그리퍼를 돌림", carry("A_left", "B_left", turn="0"), "motion"),
    ("틀: 낮게 들고 옆으로 이동", carry("A_left", "B_left", height=40), "motion"),
    ("틀: 없는 칸", carry("A_left", "D_left"), "check"),
]


def where(code: str, scene: dict, names):
    try:
        cpp_check.check(code, names)
        dry_run.analyze(dry_run.trace(code, scene), scene)
        return None, ""
    except cpp_check.CheckError as e:
        return "check", str(e)
    except dry_run.BuildError as e:
        return "build", str(e).splitlines()[0]
    except dry_run.MotionError as e:
        return "motion", str(e)


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    bad = 0
    cases = [(*c, SCENE, NAMES) for c in CASES] + [(*c, FRAMES, list(FRAMES["places"])) for c in FRAME_CASES]
    for name, code, expect, scene, names in cases:
        got, why = where(code, scene, names)
        bad += got != expect
        print(f"{'OK  ' if got == expect else 'FAIL'} {name}: {got or '통과'} {why}")
    print(f"{len(cases) - bad}/{len(cases)}")
    sys.exit(bool(bad))
