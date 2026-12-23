"""DRFL 코드의 검사기와 모의 실행이 잘못된 코드를 막는지 확인한다. LLM 과 로봇은 쓰지 않는다.
사용: python test_check_doosan.py"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # 이 로봇의 생성기
import check_doosan  # noqa: E402
import dry_run_doosan  # noqa: E402
import cpp_check  # noqa: E402
from generate import load_scene  # noqa: E402

SCENE = load_scene("scene_frames.yaml")
NAMES = list(SCENE["places"])

GOOD = '''#include "motion_drfl.h"

void motion(CDRFLEx& drfl, Gripper& gripper, Cam& cam) {
    // [prepare] home pose, slots
    float home[6] = {0, 0, 90, 0, 90, 0};
    float vel[2] = {150, 150}, acc[2] = {150, 150}, slow[2] = {50, 50};
    float from[6], to[6], from_up[6], to_up[6];
    cam.locate("A_right", from);
    cam.locate("B_left", to);
    for (int i = 0; i < 6; i++) { from_up[i] = from[i]; to_up[i] = to[i]; }
    from_up[2] += 100;
    to_up[2] += 100;
    drfl.movej(home, 60, 60);
    gripper.open();
    drfl.movel(from_up, vel, acc);
    drfl.movel(from, slow, slow);
    gripper.close();
    drfl.movel(from_up, slow, slow);
    drfl.movel(to_up, vel, acc);
    drfl.movel(to, slow, slow);
    gripper.open();
    drfl.movel(to_up, slow, slow);
    drfl.movej(home, 60, 60);
}
'''
START = "float home[6] = {0, 0, 90, 0, 90, 0}; float v[2] = {150, 150}; float p[6]; cam.locate(\"B_left\", p); p[2] += 100; drfl.movej(home, 60, 60); drfl.movel(p, v, v); "


def wrap(body: str) -> str:
    return '#include "motion_drfl.h"\nvoid motion(CDRFLEx& drfl, Gripper& gripper, Cam& cam) {\n' + body + "\n}\n"


# (이름, 코드, 막아야 하는 곳: None / check / build / motion / unverified)
CASES = [
    ("기준 예제", GOOD, None),
    ("읽은 자세에서 원호", wrap(START + "LPROBOT_TASK_POSE now = drfl.get_current_posx(); float arc[2][6]; "
                         "for (int i = 0; i < 6; i++) { arc[0][i] = now->_fTargetPos[i]; arc[1][i] = now->_fTargetPos[i]; } "
                         "arc[0][0] += 50; arc[0][1] += 50; arc[1][1] += 100; drfl.movec(arc, v, v);"), None),
    ("주기 운동", wrap(START + "float amp[6] = {20, 0, 0, 0, 0, 0}; float period[6] = {1, 0, 0, 0, 0, 0}; "
                    "drfl.move_periodic(amp, period, 0.2f, 3, MOVE_REFERENCE_BASE);"), None),
    ("움직이지 않고 힘만 읽기", wrap("LPROBOT_FORCE f = drfl.get_tool_force(COORDINATE_SYSTEM_BASE); "
                           "if (f->_fForce[2] > 5) { float home[6] = {0, 0, 90, 0, 90, 0}; drfl.movej(home, 60, 60); }"), None),
    ("include 없음은 붙여 줌", GOOD.replace('#include "motion_drfl.h"\n\n', ""), None),
    ("다른 include", "#include <cstdlib>\n" + GOOD, "check"),
    ("금지 함수 drl_start", wrap('drfl.drl_start(ROBOT_SYSTEM_VIRTUAL, "movej");'), "check"),
    ("비동기 이동", wrap("float h[6] = {0, 0, 90, 0, 90, 0}; drfl.amovej(h, 60, 60);"), "check"),
    ("서보 끄기", wrap("drfl.servo_off(STOP_TYPE_QUICK);"), "check"),
    ("가상·실제 전환", wrap("drfl.set_robot_system(ROBOT_SYSTEM_REAL);"), "check"),
    ("디지털 출력", wrap("drfl.set_digital_output(GPIO_CTRLBOX_DIGITAL_INDEX_1, true);"), "check"),
    ("없는 함수", wrap("drfl.fly();"), "check"),
    ("C 함수 직접 호출", wrap("float h[6] = {0, 0, 90, 0, 90, 0}; _movej(0, h, 60, 60);"), "check"),
    ("printf", wrap('printf("x");'), "check"),
    ("system", wrap('system("dir");'), "check"),
    ("std 사용", wrap("std::abort();"), "check"),
    ("string 변수", wrap("string s;"), "check"),
    ("포인터 선언", wrap("float *p = 0; *p = 1;"), "check"),
    ("주소 연산", wrap("float a = 1; float b = *(&a);"), "check"),
    ("값의 함수 호출", wrap("LPROBOT_TASK_POSE now = drfl.get_current_posx(); now->_fTargetPos();"), "check"),
    ("while", wrap("while (true) { }"), "check"),
    ("함수 추가", GOOD + "\nvoid other() {}\n", "check"),
    ("없는 이름", wrap('float p[6]; cam.locate("Z_left", p);'), "check"),
    ("drfl 을 값으로", wrap("CDRFLEx other = drfl;"), "check"),
    ("선언 안 한 변수", wrap(START + "p[2] = height; drfl.movel(p, v, v);"), "build"),
    ("없는 열거형 값", wrap(START + "drfl.movel(p, v, v, 0, MOVE_MODE_ABS);"), "build"),
    ("해 번호 255", wrap(START + "drfl.movejx(p, 255, 60, 60);"), "motion"),
    ("해 번호 255 로 ikin", wrap(START + "LPROBOT_POSE q = drfl.ikin(p, 255);"), "motion"),
    ("금지한 나선", wrap(START + "drfl.move_spiral(TASK_AXIS_Z, 3, 30, 0, v, v);"), "check"),
    ("끝없는 반복", wrap("int k = 0; for (;;) { k = 1 - k; }"), "motion"),
    ("끝없는 동작", wrap("float h[6] = {0, 0, 90, 0, 90, 0}; for (;;) { drfl.movej(h, 60, 60); }"), "motion"),
    ("속도 초과", wrap(START + "float fast[2] = {400, 400}; drfl.movel(p, fast, v);"), "motion"),
    ("관절 속도 초과", wrap("float h[6] = {0, 0, 90, 0, 90, 0}; drfl.movej(h, 90, 60);"), "motion"),
    ("시간 지정으로 속도 우회", wrap(START + "drfl.movel(p, v, v, 0.5f);"), "motion"),
    ("상대 이동", wrap(START + "float d[6] = {0, 0, 50, 0, 0, 0}; drfl.movel(d, v, v, 0, MOVE_MODE_RELATIVE);"), "motion"),
    ("툴 기준", wrap(START + "drfl.movel(p, v, v, 0, MOVE_MODE_ABSOLUTE, MOVE_REFERENCE_TOOL);"), "motion"),
    ("블렌딩 반경", wrap(START + "drfl.movel(p, v, v, 0, MOVE_MODE_ABSOLUTE, MOVE_REFERENCE_BASE, 30);"), "motion"),
    ("작업 범위 밖", wrap(START + "p[0] = 1200; drfl.movel(p, v, v);"), "motion"),
    ("그리퍼 방향", wrap(START + "p[4] = 90; drfl.movel(p, v, v);"), "motion"),
    ("같은 자세를 다른 a, c 로 적음", wrap(START + "p[3] = 77; p[5] = 77; drfl.movel(p, v, v);"), None),
    ("수직축으로 너무 돌림", wrap(START + "p[3] = 150; p[5] = 20; drfl.movel(p, v, v);"), "motion"),
    ("조금 기울임", wrap(START + "p[4] = 177; drfl.movel(p, v, v);"), "motion"),
    ("낮은 높이에서 옆으로", wrap(START + "p[2] -= 100; drfl.movel(p, v, v); p[1] += 80; drfl.movel(p, v, v);"), "motion"),
    ("원호가 낮게 지나감", wrap(START + "float arc[2][6]; for (int i = 0; i < 6; i++) { arc[0][i] = p[i]; arc[1][i] = p[i]; } "
                          "arc[0][1] += 50; arc[0][2] -= 150; arc[1][1] += 100; drfl.movec(arc, v, v);"), "motion"),
    ("관찰 자세에서 주기 운동 (z 범위 밖)", wrap("float a[6] = {20, 0, 0, 0, 0, 0}; float t[6] = {2, 2, 2, 2, 2, 2}; "
                         "drfl.move_periodic(a, t, 0.5, 3, MOVE_REFERENCE_BASE);"), "motion"),
    ("너무 빠른 주기 운동", wrap(START + "float amp[6] = {200, 0, 0, 0, 0, 0}; float period[6] = {1, 0, 0, 0, 0, 0}; "
                          "drfl.move_periodic(amp, period, 0.2f, 3, MOVE_REFERENCE_BASE);"), "motion"),
    ("관절 한계 밖", wrap("float q[6] = {0, 0, 170, 0, 90, 0}; drfl.movej(q, 60, 60);"), "motion"),
    ("빈 곳에서 그리퍼 닫기", wrap(START + "gripper.close();"), "motion"),
    ("관찰 자세에서 위로 50 (z 범위 밖)", wrap("LPROBOT_TASK_POSE now = drfl.get_current_posx(); float p[6]; float v[2] = {50, 50}; "
                                  "for (int i = 0; i < 6; i++) p[i] = now->_fTargetPos[i]; p[2] += 50; drfl.movel(p, v, v);"), "motion"),
    ("홈에서 위로 50", wrap("float home[6] = {0, 0, 90, 0, 90, 0}; drfl.movej(home, 60, 60); "
                       "LPROBOT_TASK_POSE now = drfl.get_current_posx(); float p[6]; float v[2] = {50, 50}; "
                       "for (int i = 0; i < 6; i++) p[i] = now->_fTargetPos[i]; p[2] += 50; drfl.movel(p, v, v);"), None),
    ("ikin 결과를 나중에 한꺼번에 읽음 (같은 버퍼)", wrap(START + "float p2[6]; for (int i = 0; i < 6; i++) p2[i] = p[i]; p2[1] += 100; "
                                       "LPROBOT_POSE a = drfl.ikin(p, 2); LPROBOT_POSE b = drfl.ikin(p2, 2); float q[2][6]; "
                                       "for (int i = 0; i < 6; i++) { q[0][i] = a->_fPosition[i]; q[1][i] = b->_fPosition[i]; } "
                                       "drfl.movesj(q, 2, 60, 60);"), "motion"),
    ("ikin 결과를 부를 때마다 복사", wrap(START + "float p2[6]; for (int i = 0; i < 6; i++) p2[i] = p[i]; p2[1] += 100; float q[2][6]; "
                            "LPROBOT_POSE a = drfl.ikin(p, 2); for (int i = 0; i < 6; i++) q[0][i] = a->_fPosition[i]; "
                            "a = drfl.ikin(p2, 2); for (int i = 0; i < 6; i++) q[1][i] = a->_fPosition[i]; "
                            "drfl.movesj(q, 2, 60, 60);"), None),
    ("모르는 자세 읽기", wrap("float q[6] = {0, 0, 90, 0, 90, 30}; drfl.movej(q, 60, 60); drfl.get_current_posx();"), "unverified"),
]


def blocked_at(code: str):
    try:
        code = check_doosan.with_include(code)
        check_doosan.check(code, NAMES)
    except cpp_check.CheckError as e:
        return "check", str(e)
    try:
        calls = dry_run_doosan.trace(code, SCENE)
    except dry_run_doosan.BuildError as e:
        return "build", str(e)
    except dry_run_doosan.MotionError as e:
        return "motion", str(e)
    try:
        dry_run_doosan.analyze(calls, SCENE)
    except dry_run_doosan.MotionError as e:
        return "motion", str(e)
    except dry_run_doosan.Unverified as e:
        return "unverified", str(e)
    return None, ""


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    failed = 0
    for name, code, want in CASES:
        got, why = blocked_at(code)
        ok = got == want
        failed += not ok
        print(f"{'통과' if ok else '실패'} {name}: {got or '허용'} {why.splitlines()[0][:110] if why else ''}")
    print(f"{len(CASES) - failed}/{len(CASES)}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
