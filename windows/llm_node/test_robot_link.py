"""GUI 의 로봇 명령(robot_link.py)을 가짜 실행기로 확인한다. 제어PC 와 로봇은 쓰지 않는다.

실제 실행기에 명령이 가지 않도록 이 PC 안에서만, 다른 ROS 도메인으로 돈다.
사용: pixi run .\\ros2env.bat python ..\\windows\\llm_node\\test_robot_link.py   (pixi_ws 에서)
"""
import json
import os
import sys
import threading
import time

os.environ["ROS_DOMAIN_ID"] = "77"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import rclpy  # noqa: E402
from PyQt5.QtCore import QCoreApplication  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import String  # noqa: E402

import robot_link  # noqa: E402

JOINTS = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]


class FakeRunner:
    """docs/03_DRFL_전환_계획.md 3절의 약속대로 답한다. 로봇은 없다."""

    def __init__(self, node):
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.virtual, self.connected, self.alive, self.reply_stop = True, True, True, True
        self.state = "idle"
        self.moves, self.stops, self.jogs = [], [], []  # 받은 것. jogs 는 (받은 시각, 내용)
        self.jog = None        # 진행 중인 조그의 id
        self.jog_at = 0.0
        self.jog_end = []      # (id, 끝난 이유)
        self.done_ids = set()
        self.robot = node.create_publisher(String, "/motion/robot", reliable)
        self.status = node.create_publisher(String, "/motion/status", reliable)
        self.stopped = node.create_publisher(String, "/motion/stopped", reliable)
        node.create_subscription(String, "/motion/move_joint", self.on_move, reliable)
        node.create_subscription(String, "/motion/stop", self.on_stop, reliable)
        node.create_subscription(String, "/motion/jog", self.on_jog,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        node.create_timer(0.5, self.tell)
        node.create_timer(0.02, self.watch)

    def send(self, publisher, **content):
        publisher.publish(String(data=json.dumps(content)))

    def tell(self):
        if self.alive:
            self.send(self.robot, virtual=self.virtual, connected=self.connected, state=self.state)

    def on_move(self, msg):
        m = json.loads(msg.data)
        self.moves.append(m)
        self.state = "move"
        self.send(self.status, id=m["id"], stage="running", detail="")

        def finish():
            self.state = "idle"
            self.send(self.status, id=m["id"], stage="done", detail="")
        threading.Timer(0.3, finish).start()

    def on_stop(self, msg):
        m = json.loads(msg.data)
        self.stops.append(m)
        if self.reply_stop:
            self.send(self.stopped, id=m["id"], ok=True)

    def on_jog(self, msg):
        m = json.loads(msg.data)
        self.jogs.append((time.monotonic(), m))
        if m["id"] in self.done_ids:
            return
        if self.jog is None and m["speed"] != 0:
            self.jog, self.state = m["id"], "jog"
        if m["id"] == self.jog:
            self.jog_at = time.monotonic()
            if m["speed"] == 0:
                self.end_jog("released")

    def watch(self):
        if self.jog and time.monotonic() - self.jog_at > 0.2:
            self.end_jog("timeout")

    def end_jog(self, why):
        self.jog_end.append((self.jog, why))
        self.done_ids.add(self.jog)
        self.send(self.status, id=self.jog, stage="done", detail="")
        self.jog, self.state = None, "idle"


def main():
    app = QCoreApplication(sys.argv)
    rclpy.init()
    gui_node, fake_node = rclpy.create_node("llm_gui_test"), rclpy.create_node("fake_runner")
    link = robot_link.RobotLink(gui_node)
    fake = FakeRunner(fake_node)
    notes = []
    link.note.connect(notes.append)
    executor = SingleThreadedExecutor()
    executor.add_node(gui_node)
    executor.add_node(fake_node)
    threading.Thread(target=executor.spin, daemon=True).start()

    def wait(done, timeout, tick=True):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            app.processEvents()
            if tick:
                link.tick(list(JOINTS))
            if done():
                return True
            time.sleep(0.01)
        return False

    def noted(text, since):
        return any(text in n for n in notes[since:])

    failed = []

    def check(name, ok, detail=""):
        print(f"{'OK  ' if ok else 'FAIL'} {name}" + (f"  ({detail})" if detail else ""), flush=True)
        if not ok:
            failed.append(name)

    # 1. 실행기가 알려 주기 전에는 움직이는 명령을 보내지 않는다
    fake.alive = False
    wait(lambda: False, 1.0)
    link.jog(0, 0, 10)
    link.move_joint(JOINTS, 30)
    wait(lambda: False, 0.3)
    check("실행기 없음: 조그와 이동을 보내지 않음", not fake.jogs and not fake.moves and link.jogging is None, link.describe())

    # 2. 가상 로봇이면 관절 이동을 보내고 결과를 받는다
    fake.alive = True
    check("가상 로봇: 명령을 보낼 수 있게 됨", wait(link.can_move, 3.0), link.describe())
    n = len(notes)
    link.move_joint([-3, 8, 51, 0, 121, 90], 30)
    check("관절 이동: 도착 알림", wait(lambda: noted("도착했습니다", n), 3.0), str(notes[n:]))
    check("관절 이동: 보낸 내용", bool(fake.moves) and fake.moves[0]["joints"] == [-3, 8, 51, 0, 121, 90]
          and fake.moves[0]["speed"] == 30 and "id" in fake.moves[0], str(fake.moves))
    check("관절 이동: 높이 확인 없이 보냄 (낮으면 실행기가 올림)", not hasattr(robot_link, "TRAVEL_Z"))

    # 3. 조그: 누르는 동안 되풀이해 보내고, 떼면 속도 0 을 보낸다
    wait(link.can_move, 2.0)
    n, before = len(notes), len(fake.jogs)
    link.jog(8, 0, -10)
    wait(lambda: False, 0.5)
    got = fake.jogs[before:]
    gaps = [b[0] - a[0] for a, b in zip(got, got[1:])]
    check("조그: 30 ms 마다 보냄", len(got) >= 10 and max(gaps) < 0.15, f"{len(got)}번, 가장 긴 간격 {max(gaps, default=0) * 1000:.0f} ms")
    check("조그: 보낸 내용", got and {k: got[0][1][k] for k in ("axis", "reference", "speed")} == {"axis": 8, "reference": 0, "speed": -10.0})
    check("조그 중: 다른 명령을 보내지 않음", not link.can_move() and link.idle())
    link.jog(8, 0, 0)
    check("조그 떼기: 끝남", wait(lambda: link.jogging is None, 1.0) and fake.jog_end[-1][1] == "released", str(fake.jog_end))
    check("조그 떼기: 경고 없음", not any("경고" in t or "끝났습니다" in t for t in notes[n:]), str(notes[n:]))

    # 4. 화면이 멈추면 명령이 끊겨 실행기가 멈춘다
    wait(link.can_move, 2.0)
    n = len(notes)
    link.jog(0, 0, 10)
    wait(lambda: False, 0.3)
    wait(lambda: False, 1.0, tick=False)   # 화면이 멈춘 것처럼
    check("화면 멈춤: 실행기가 신호 끊김으로 멈춤", fake.jog_end[-1][1] == "timeout", str(fake.jog_end[-1]))
    check("화면 멈춤: 조그가 끝난 것을 알림", wait(lambda: link.jogging is None, 1.0) and noted("제어PC 쪽에서 끝났습니다", n), str(notes[n:]))

    # 5. 정지: 쉬는 중에도 보내고 회신을 받는다
    n, before = len(notes), len(fake.stops)
    link.stop()
    check("정지: 회신 받음", wait(lambda: noted("정지했습니다", n), 2.0) and len(fake.stops) == before + 1, str(notes[n:]))
    fake.reply_stop = False
    n = len(notes)
    link.stop()
    check("정지: 회신이 없으면 경고", wait(lambda: noted("정지에 제어PC 응답이 없습니다", n), 5.0), str(notes[n:]))
    fake.reply_stop = True

    # 6. 실행기가 명령을 처리하지 못하면 막는다
    fake.connected = False
    check("실행기 멈춤: 명령을 막음", wait(lambda: not link.idle(), 2.0), link.describe())
    fake.connected = True
    wait(link.can_move, 2.0)

    # 7. 실제 로봇이면 움직이는 명령은 막고 정지는 보낸다
    fake.virtual = False
    check("실제 로봇: 표시", wait(lambda: "실제 로봇" in link.describe(), 2.0), link.describe())
    moves, jogs, stops = len(fake.moves), len(fake.jogs), len(fake.stops)
    link.jog(0, 0, 10)
    link.move_joint(JOINTS, 30)
    wait(lambda: False, 0.3)
    check("실제 로봇: 조그와 이동을 보내지 않음", len(fake.moves) == moves and len(fake.jogs) == jogs and link.jogging is None)
    link.stop()
    check("실제 로봇: 정지는 보냄", wait(lambda: len(fake.stops) == stops + 1, 1.0))
    fake.virtual = True

    # 8. 실행기 소식이 끊기면 연결이 끊긴 것으로 본다
    wait(link.can_move, 2.0)
    fake.alive = False
    check("실행기 끊김: 2초 뒤 연결 안 됨", wait(lambda: link.system is None, 4.0), link.describe())

    link.close()
    executor.shutdown()
    rclpy.try_shutdown()
    print(f"\n{'모두 통과' if not failed else '실패: ' + ', '.join(failed)}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
