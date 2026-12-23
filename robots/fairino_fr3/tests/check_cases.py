"""FAIRINO 코드의 검사와 모의 실행이 막아야 하는 것과 통과시켜야 하는 것. LLM 과 로봇은 쓰지 않는다.
돌리는 것은 공통 코드다: windows/llm_node 에서 python test_robot_check.py --pack fairino_fr3

장면은 robot.yaml 의 scene 으로 만든 모의 장면이다 (robot_pack.py): A 의 두 칸에 물체가 있고 B 는 비어 있다.
코드의 TOOL, USER, HOME_J 는 robot.yaml 의 tool, user, home 으로 바뀐다 (맨 아래). 그 값이 바뀌어도 사례를 고치지 않는다.
"""
from pathlib import Path

import yaml

_ROBOT = yaml.safe_load((Path(__file__).resolve().parents[1] / "robot.yaml").read_text(encoding="utf-8"))
TOOL, USER = _ROBOT["tool"], _ROBOT["user"]
HOME = "JointPos home(HOME_J); ExaxisPos axis{}; DescPose zero{}; "
GO_HOME = "robot.MoveJ(&home, TOOL, USER, 30, 100, 100, &axis, -1, 0, &zero); "
# 홈으로 간 뒤 B_left 의 100 mm 위로
START = (HOME + 'DescPose p{}; cam.locate("B_left", &p); p.tran.z += 100; ' + GO_HOME
         + "robot.MoveL(&p, TOOL, USER, 15, 100, 100, -1, 0, &axis, 0, 0, &zero); ")

GOOD = '''#include "motion_robot.h"

void motion(FRRobot& robot, Gripper& gripper, Cam& cam) {
    // [prepare] home pose, slots
    JointPos home(HOME_J);
    ExaxisPos axis{};
    DescPose zero{};
    DescPose from{};
    DescPose to{};
    cam.locate("A_right", &from);
    cam.locate("B_left", &to);
    DescPose from_up = from;
    from_up.tran.z = 200;
    DescPose to_up = to;
    to_up.tran.z = 200;
    robot.MoveJ(&home, TOOL, USER, 30, 100, 100, &axis, -1, 0, &zero);
    gripper.open();
    robot.MoveL(&from_up, TOOL, USER, 15, 100, 100, -1, 0, &axis, 0, 0, &zero);
    robot.MoveL(&from, TOOL, USER, 5, 100, 100, -1, 0, &axis, 0, 0, &zero);
    gripper.close();
    robot.MoveL(&from_up, TOOL, USER, 5, 100, 100, -1, 0, &axis, 0, 0, &zero);
    robot.MoveL(&to_up, TOOL, USER, 15, 100, 100, -1, 0, &axis, 0, 0, &zero);
    robot.MoveL(&to, TOOL, USER, 5, 100, 100, -1, 0, &axis, 0, 0, &zero);
    gripper.open();
    robot.MoveL(&to_up, TOOL, USER, 5, 100, 100, -1, 0, &axis, 0, 0, &zero);
    robot.MoveJ(&home, TOOL, USER, 30, 100, 100, &axis, -1, 0, &zero);
}
'''


def wrap(body: str) -> str:
    return '#include "motion_robot.h"\nvoid motion(FRRobot& robot, Gripper& gripper, Cam& cam) {\n' + body + "\n}\n"


def movel(pose: str = "p", vel: str = "15", rest: str = "") -> str:
    return f"robot.MoveL(&{pose}, TOOL, USER, {vel}, 100, 100, -1, 0, &axis, 0, 0, &zero{rest}); "


# 제어PC 의 실행기와 시뮬레이션에서 끝까지 돈 코드 (2026-12-23). 이것이 막히면 검사 쪽이 틀린 것이다
MOVE_A_TO_B = (Path(__file__).resolve().parent / "move_a_to_b.cpp").read_text(encoding="utf-8")

PAIRS = {"기준 예제": [("A_right", "B_left")], "실행기에서 돌려 본 move_a_to_b.cpp": [("A_left", "B_left")]}

# (이름, 코드, 막아야 하는 곳: None / check / build / motion / unverified, 까닭에 들어 있어야 하는 말)
CASES = [
    ("기준 예제", GOOD, None, ""),
    ("실행기에서 돌려 본 move_a_to_b.cpp", MOVE_A_TO_B, None, ""),
    ("include 없음은 붙여 줌", GOOD.replace('#include "motion_robot.h"\n\n', ""), None, ""),
    ("rx 를 -180 으로 적음 (같은 자세)", wrap(START + "p.rpy.rx = -180; p.tran.z += 20; " + movel()), None, ""),
    ("읽은 자세에서 위로 20", wrap(START + "DescPose now{}; robot.GetActualTCPPose(0, &now); now.tran.z += 20; "
                            + movel("now")), None, ""),
    ("좌표로 가는 관절 이동 MoveCart", wrap(START + "robot.MoveCart(&p, TOOL, USER, 30, 100, 100, -1, -1);"), None, ""),
    ("범위의 위쪽 끝까지 올림", wrap(START + "p.tran.z = 250; " + movel()), None, ""),
    ("관절 한계 읽기", wrap("float low[6]; float high[6]; robot.GetJointSoftLimitDeg(0, low, high);"), None, ""),
    # tests/movej_one.cpp 와 같은 동작. 시작할 때의 관절값은 관찰 자세(robot.yaml 의 observe)다
    ("시작 자세의 관절값을 읽어 1번 관절만 돌림", wrap("JointPos joint{}; robot.GetActualJointPosDegree(0, &joint); joint.jPos[0] += 10; "
                                         "ExaxisPos axis{}; DescPose offset{}; "
                                         "robot.MoveJ(&joint, TOOL, USER, 20, 100, 100, &axis, -1, 0, &offset);"),
     None, ""),
    # 검사에서 막는 것
    ("다른 include", "#include <cstdlib>\n" + GOOD, "check", "전처리"),
    ("금지 함수 SetDO", wrap("robot.SetDO(0, 1, 0, 0);"), "check", "그리퍼와 입출력은 로봇과 별개의 장치"),
    ("std 인자 함수 LuaDelete", wrap("robot.LuaDelete(0);"), "check", "연결되지 않는"),
    ("연결 함수 RPC", wrap('robot.RPC(0);'), "check", "제어기 연결은 실행기가 가진다"),
    ("전역 속도 SetSpeed", wrap("robot.SetSpeed(100);"), "check", "실행기만 다룬다"),
    ("기다리지 않는 정지 StopMotion", wrap("robot.StopMotion();"), "check", "실행기와 전달 코드가 한다"),
    ("아직 열지 않은 MoveC", wrap("robot.MoveC(0);"), "check", "아직 열지 않았다"),
    ("없는 함수", wrap("robot.Fly();"), "check", "없는 함수"),
    ("로봇 객체 만들기", wrap("FRRobot other;"), "check", "FRRobot"),
    ("robot 을 값으로", wrap("double x = robot;"), "check", "robot.함수()"),
    ("printf", wrap('printf("x");'), "check", "함수 호출"),
    ("std 사용", wrap("std::abort();"), "check", "std"),
    ("포인터 선언", wrap("float *q = 0; *q = 1;"), "check", "포인터"),
    ("주소를 값으로", wrap("double a = 1; bool b = &a;"), "check", "'&'"),
    ("주소를 거쳐 읽기", wrap("double a = 1; double b = *(&a);"), "check", "포인터"),
    ("while", wrap("while (true) { }"), "check", "while"),
    ("함수 추가", GOOD + "\nvoid other() {}\n", "check", "motion 함수 뒤"),
    ("보조 함수가 금지 함수를 부름", "static void go(FRRobot& robot) { robot.SetDO(0, 1, 0, 0); }\n" + GOOD, "check", "그리퍼와 입출력"),
    ("보조 함수가 포인터를 받음", "static void go(DescPose* p) { }\n" + GOOD, "check", "인자에 쓸 수 없습니다: *"),
    ("static 이 아닌 보조 함수", "void go(double z) { }\n" + GOOD, "check", "static void"),
    ("없는 이름", wrap('DescPose p{}; cam.locate("Z_left", &p);'), "check", "알 수 없는 이름"),
    ("없는 칸", wrap("DescPose p{}; p.height = 1;"), "check", "칸"),
    # 빌드에서 막는 것
    ("선언 안 한 변수", wrap(START + "p.tran.z = height; " + movel()), "build", ""),
    # 모의 실행에서 막는 것
    ("목표를 둘 받는 MoveJ/11", wrap(HOME + "DescPose p{}; robot.MoveJ(&home, &p, TOOL, USER, 30, 100, 100, &axis, -1, 0, &zero);"),
     "motion", "MoveJ/11 is not allowed: 관절값과 손끝 자세를 함께 받는 꼴"),
    ("MoveL 속도 30 % (300 mm/s)", wrap(START + "p.tran.z += 20; " + movel(vel="30")), "motion", "at most 25 % (250 mm/s)"),
    ("MoveJ 속도 50 % (90 deg/s)", wrap(HOME + "robot.MoveJ(&home, TOOL, USER, 50, 100, 100, &axis, -1, 0, &zero);"),
     "motion", "at most 33.3 % (60 deg/s)"),
    ("속도 0", wrap(START + "p.tran.z += 20; " + movel(vel="0")), "motion", "above 0"),
    ("기울인 자세 rx 160", wrap(START + "p.rpy.rx = 160; " + movel()), "motion", "the gripper must point down"),
    ("조금 기울임 ry 3", wrap(START + "p.rpy.ry = 3; " + movel()), "motion", "the gripper must point down"),
    ("수직축으로 너무 돌림 rz 120", wrap(START + "p.rpy.rz = 120; " + movel()), "motion", "about the vertical axis (rz)"),
    ("다른 tool 번호", wrap(START + "p.tran.z += 20; robot.MoveL(&p, WRONG_TOOL, USER, 15, 100, 100, -1, 0, &axis, 0, 0, &zero);"),
     "motion", f"tool must be {TOOL}"),
    ("다른 user 번호", wrap(HOME + "robot.MoveJ(&home, TOOL, WRONG_USER, 30, 100, 100, &axis, -1, 0, &zero);"), "motion", f"user must be {USER}"),
    ("배율 50", wrap(HOME + "robot.MoveJ(&home, TOOL, USER, 30, 100, 50, &axis, -1, 0, &zero);"), "motion", "ovl must be 100"),
    ("기다리지 않는 이동 blendR 0", wrap(START + "p.tran.z += 20; robot.MoveL(&p, TOOL, USER, 15, 100, 100, 0, 0, &axis, 0, 0, &zero);"),
     "motion", "blendR must be -1"),
    ("오프셋 켜기", wrap(START + "robot.MoveL(&p, TOOL, USER, 15, 100, 100, -1, 0, &axis, 0, 1, &zero);"), "motion",
     "offset_flag must be 0"),
    ("해 번호 지정", wrap(START + "p.tran.z += 20; " + movel(rest=", 0")), "motion", "config must be -1"),
    ("속도를 mm/s 로 주는 꼴", wrap(START + "p.tran.z += 20; " + movel(rest=", -1, 1")), "motion", "velAccParamMode must be 0"),
    ("작업 범위 밖", wrap(START + "p.tran.x = 600; " + movel()), "motion", "outside the workspace"),
    ("작업 범위보다 높게", wrap(START + "p.tran.z += 100; " + movel()), "motion", "outside the workspace"),
    ("낮은 높이에서 옆으로", wrap(START + "p.tran.z -= 100; " + movel() + "p.tran.y += 80; " + movel()), "motion", "sideways move"),
    ("관절 한계 밖", wrap("JointPos q(0, 100, 0, 0, 0, 0); ExaxisPos axis{}; DescPose zero{}; "
                     "robot.MoveJ(&q, TOOL, USER, 30, 100, 100, &axis, -1, 0, &zero);"), "motion", "joint 2 = 100"),
    ("관절 목표에 0 을 넘김", wrap(HOME + "robot.MoveJ(0, TOOL, USER, 30, 100, 100, &axis, -1, 0, &zero);"),
     "motion", "joint_pos is a null pointer"),
    ("손끝 목표에 nullptr 을 넘김", wrap(HOME + "robot.MoveL(nullptr, TOOL, USER, 15, 100, 100, -1, 0, &axis, 0, 0, &zero);"),
     "motion", "desc_pos is a null pointer"),
    ("오프셋에 0 을 넘김", wrap(HOME + "robot.MoveJ(&home, TOOL, USER, 30, 100, 100, &axis, -1, 0, 0);"),
     "motion", "offset_pos is a null pointer"),
    ("빈 곳에서 그리퍼 닫기", wrap(START + "gripper.close();"), "motion", "no object"),
    ("열지 않고 물체로 내려감", wrap(HOME + 'DescPose p{}; cam.locate("A_right", &p); DescPose up = p; up.tran.z += 100; '
                           + GO_HOME + movel("up") + movel("p", "5")), "motion", "without being opened"),
    ("끝없는 반복", wrap("int k = 0; for (;;) { k = 1 - k; }"), "motion", "does not finish"),
    ("끝없는 동작", wrap(HOME + "for (;;) { " + GO_HOME + "}"), "motion", "too_many_calls"),
    # 모의 실행이 모르는 값
    ("홈에서 손끝 자세 읽기 (홈의 손끝 자세를 재기 전)", wrap(HOME + GO_HOME + "DescPose now{}; robot.GetActualTCPPose(0, &now);"),
     "unverified", "GetActualTCPPose/2"),
    ("역기구학", wrap(START + "JointPos q{}; robot.GetInverseKin(0, &p, -1, &q);"), "unverified", "GetInverseKin/4"),
]


def _numbers(code: str) -> str:
    # 다른 번호: 0 이 아니면 0 (공구 0번은 플랜지 기준이라 손끝이 tool_offset 만큼 더 내려간다), 0 이면 1
    return (code.replace("WRONG_TOOL", str(0 if TOOL else 1)).replace("WRONG_USER", str(0 if USER else 1))
            .replace("TOOL", str(TOOL)).replace("USER", str(USER))
            .replace("HOME_J", ", ".join(f"{v:g}" for v in _ROBOT["home"])))


CASES = [(name, _numbers(code), where, text) for name, code, where, text in CASES]
