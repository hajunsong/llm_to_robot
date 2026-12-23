"""LLM Node: 지시문 → C++ 코드와 so → 사람 확인 → so 를 제어PC 로 전송 → 결과 표시.

코드는 GUI 와 같이 DRFL 생성기(generate_doosan.py)가 만든다.

제어PC 와는 ROS2 (std_msgs/String, JSON) 로 주고받는다.
  /motion/scene   받음: 물체·위치 이름과 좌표, 제한 (LLM 에는 이름만 보낸다)
  /motion/request 보냄: {"id", "so", "expect"}   사람이 y 로 확인한 코드를 빌드한 so (base64)
  /motion/status  받음: {"id", "stage", "detail"}
  /motion/stop    보냄: {"id"}   실행 중 Ctrl+C
  /motion/robot   받음: {"virtual", "connected", "state"}   가상 로봇일 때만 so 를 보낸다 (GUI 와 같다)

사용 (pixi_ws 에서): pixi run ros2env.bat python ..\\windows\\llm_node\\llm_node.py ["지시문"]
"""
import json
import sys
import time
from datetime import datetime
from pathlib import Path

import wired  # noqa: F401  ROS2 를 유선 주소에 묶음. rclpy 보다 먼저
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

import cross_build
import frames

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "robots" / "doosan_m1013"))  # 두산의 생성기
from generate_doosan import DEFAULT_MODEL, generate  # noqa: E402

HERE = Path(__file__).resolve().parent

FINAL = {"done", "failed", "busy"}
ACCEPT_TIMEOUT = 30   # 보낸 뒤 첫 응답까지 [s]
RUN_TIMEOUT = 330     # 실행이 끝날 때까지 [s]. 제어PC 실행기의 전체 제한 시간 300초보다 길게
ROBOT_WAIT = 3        # 보내기 직전에 /motion/robot 의 새 소식을 기다리는 시간 [s]


class Link:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node("llm_node")
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.scene, self.status = None, []
        self.robot, self.robot_at = None, 0.0  # 실행기가 알려 준 로봇 상태와 받은 시각
        self.node.create_subscription(String, "/motion/scene", self._on_scene, latched)
        self.node.create_subscription(String, "/motion/robot", self._on_robot, qos)
        self.node.create_subscription(String, "/motion/status", lambda m: self.status.append(json.loads(m.data)), qos)
        self.request = self.node.create_publisher(String, "/motion/request", qos)
        self.stop = self.node.create_publisher(String, "/motion/stop", qos)

    def _on_scene(self, msg):
        self.scene = json.loads(msg.data)

    def _on_robot(self, msg):
        self.robot, self.robot_at = json.loads(msg.data), time.monotonic()

    def virtual(self) -> bool:
        """실행기가 지금 가상 로봇에 연결돼 있다고 알려 주는지. 예전에 받은 값은 믿지 않고 새 소식을 기다린다."""
        self.spin(0.5)  # 코드를 만드는 동안 쌓인 예전 소식을 먼저 비운다
        asked = time.monotonic()
        while self.robot_at < asked and time.monotonic() - asked < ROBOT_WAIT:
            self.spin()
        return self.robot_at >= asked and self.robot.get("virtual") is True and self.robot.get("connected") is True

    def spin(self, seconds=0.0):
        end = time.monotonic() + seconds
        while True:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if time.monotonic() >= end:
                return

    def wait_ready(self, seconds=20) -> bool:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.spin()
            if self.scene and self.request.get_subscription_count():
                return True
        return False

    def run(self, so: str, expect: dict | None = None) -> tuple[str, str]:
        """so 파일을 보내고 끝날 때까지 기다린다. (stage, detail). expect: 틀 장면에서 코드를 만들 때 본 칸의 상태"""
        if not self.virtual():
            return "not_sent", f"가상 로봇이 아니거나 실행기가 연결되지 않아 보내지 않았습니다: {self.robot}"
        rid = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        extra = {"expect": expect} if expect else {}
        self.request.publish(String(data=json.dumps({"id": rid, "so": cross_build.encode(so), **extra})))
        start, accepted, stopping = time.monotonic(), False, False
        while True:
            try:
                self.spin()
                while self.status:
                    s = self.status.pop(0)
                    if s.get("id") != rid:
                        continue
                    if s["stage"] in FINAL:
                        return s["stage"], s.get("detail", "")
                    accepted = True
                    print(f"  제어PC: {s['stage']} {s.get('detail', '')}", flush=True)
                waited = time.monotonic() - start
                if not accepted and waited > ACCEPT_TIMEOUT:
                    return "no_reply", f"{ACCEPT_TIMEOUT}초 동안 응답이 없습니다. 실행됐는지 알 수 없습니다"
                if waited > RUN_TIMEOUT:
                    self.stop.publish(String(data=json.dumps({"id": rid})))
                    self.spin(1)
                    return "no_reply", f"{RUN_TIMEOUT}초 안에 끝나지 않아 정지를 보냈습니다"
            except KeyboardInterrupt:
                if stopping:
                    raise
                stopping = True
                print("  정지를 보냅니다", flush=True)
                self.stop.publish(String(data=json.dumps({"id": rid})))


def handle(link: Link, task: str) -> str:
    """지시문 하나를 처리하고 마지막 상태를 돌려준다."""
    link.spin()
    out = HERE / "generated"
    out.mkdir(exist_ok=True)
    path = out / f"run_{datetime.now():%Y%m%d_%H%M%S}.json"
    r = generate(task, DEFAULT_MODEL, link.scene)
    record = {"task": task, "result": r}
    if r["select"]:
        print(f"[함수 찾기, LLM {r['select']['seconds']}초] {r['select']['chosen']}")
    for i, a in enumerate(r["attempts"], start=1):
        print(f"[시도 {i}, LLM {a['llm_seconds']}초] {a['error'] or '통과'}")
    if r["status"] != "ok":
        stage = r["status"]
        print("수행 불가: " + r["reason"] if stage == "refused"
              else "쓸 수 있는 코드를 만들지 못했습니다: " + str(r.get("reason") or r["attempts"][-1]["error"]))
    else:
        print(r["code"])
        if r.get("unverified"):
            # 읽은 값에 따라 달라지는 코드. 나머지는 실행기가 실행하면서 검사한다
            print("\n모의 실행으로 끝까지 확인하지 못했습니다:", r["unverified"])
        else:
            print("\n모의 실행에서 집어서 놓은 것:", ", ".join(f"{a} → {b}" for a, b in r["pairs"]) or "없음")
        if r["notes"]:
            print("실행기에서만 검사하는 것:", *r["notes"], sep="\n  ")
        if not link.virtual():
            stage = "not_sent"
            print(f"가상 로봇이 아니거나 실행기가 연결되지 않아 보내지 않습니다: {link.robot}")
        elif input("이 코드를 제어PC 로 보내 실행할까요? [y/N] ").strip().lower() != "y":
            stage = "cancelled"
            print("취소")
        else:
            stage, detail = link.run(r["so"], r.get("expect"))
            record["remote"] = {"stage": stage, "detail": detail}
            print(f"결과: {stage} {detail}")
    record["stage"] = stage
    path.write_text(json.dumps(record, ensure_ascii=False, indent=2), encoding="utf-8")
    return stage


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    if not sys.stdin.isatty():
        sys.stdin.reconfigure(encoding="utf-8")
    link = Link()
    try:
        print("제어PC 를 찾는 중...", flush=True)
        if not link.wait_ready():
            print(f"제어PC 실행기가 보이지 않습니다 (scene {'받음' if link.scene else '없음'}).")
            return 1
        print(frames.describe(link.scene) if frames.is_frames(link.scene)
              else "이름: " + ", ".join([*link.scene["objects"], *link.scene["places"]]))
        if sys.argv[1:]:
            return 0 if handle(link, " ".join(sys.argv[1:])) == "done" else 1
        while task := input("\n지시문 (빈 줄이면 끝): ").strip():
            handle(link, task)
        return 0
    except (KeyboardInterrupt, EOFError):
        return 1
    finally:
        link.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
