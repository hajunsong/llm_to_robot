"""LLM Node: 지시문 → C++ 코드 → 사람 확인 → 심PC 로 전송 → 결과 표시.

심PC 와는 ROS2 (std_msgs/String, JSON) 로 주고받는다.
  /motion/scene   받음: 물체·위치 이름과 좌표, 제한 (LLM 에는 이름만 보낸다)
  /motion/request 보냄: {"id", "source"}   사람이 y 로 확인한 코드만
  /motion/status  받음: {"id", "stage", "detail"}
  /motion/stop    보냄: {"id"}   실행 중 Ctrl+C

사용 (pixi_ws 에서): pixi run ros2env.bat python ..\\windows\\llm_node\\llm_node.py ["지시문"]
"""
import json
import sys
import time
from datetime import datetime

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from generate import DEFAULT_MODEL, HERE, MAX_ATTEMPTS, generate

FINAL = {"build_failed", "done", "failed", "busy"}
ACCEPT_TIMEOUT = 30   # 보낸 뒤 첫 응답까지 [s]
RUN_TIMEOUT = 330     # 실행이 끝날 때까지 [s]. 심PC 실행기의 전체 제한 시간 300초보다 길게


class Link:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node("llm_node")
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.scene, self.status = None, []
        self.node.create_subscription(String, "/motion/scene", self._on_scene, latched)
        self.node.create_subscription(String, "/motion/status", lambda m: self.status.append(json.loads(m.data)), qos)
        self.request = self.node.create_publisher(String, "/motion/request", qos)
        self.stop = self.node.create_publisher(String, "/motion/stop", qos)

    def _on_scene(self, msg):
        self.scene = json.loads(msg.data)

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

    def run(self, source: str) -> tuple[str, str]:
        """코드를 보내고 끝날 때까지 기다린다. (stage, detail)"""
        rid = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.request.publish(String(data=json.dumps({"id": rid, "source": source}, ensure_ascii=False)))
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
                    print(f"  심PC: {s['stage']} {s.get('detail', '')}", flush=True)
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
    scene, messages = link.scene, None
    record = {"task": task, "rounds": []}
    out = HERE / "generated"
    out.mkdir(exist_ok=True)
    path = out / f"run_{datetime.now():%Y%m%d_%H%M%S}.json"
    stage = "failed"
    for _ in range(MAX_ATTEMPTS):
        r = generate(task, DEFAULT_MODEL, scene, messages)
        record["rounds"].append(r)
        if r["status"] != "ok":
            stage = r["status"]
            print("수행 불가: " + r["reason"] if stage == "refused"
                  else "쓸 수 있는 코드를 만들지 못했습니다: " + str(r["attempts"][-1]["error"]))
            break
        print(r["code"])
        print("\n모의 실행에서 집어서 놓은 것:", ", ".join(f"{a} → {b}" for a, b in r["pairs"]) or "없음")
        if input("이 코드를 심PC 로 보내 실행할까요? [y/N] ").strip().lower() != "y":
            stage = "cancelled"
            print("취소")
            break
        stage, detail = link.run(r["code"])
        r["remote"] = {"stage": stage, "detail": detail}
        print(f"결과: {stage} {detail}")
        if stage != "build_failed":  # 로봇이 움직였을 수 있는 실패는 자동으로 다시 하지 않는다
            break
        messages = r["messages"] + [
            {"role": "user", "content": f"The code did not compile on the robot PC:\n{detail[:1500]}\nFix it and output only the code."}]
    record["stage"] = stage
    path.write_text(json.dumps(record, ensure_ascii=False, indent=2), encoding="utf-8")
    return stage


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    if not sys.stdin.isatty():
        sys.stdin.reconfigure(encoding="utf-8")
    link = Link()
    try:
        print("심PC 를 찾는 중...", flush=True)
        if not link.wait_ready():
            print(f"심PC 실행기가 보이지 않습니다 (scene {'받음' if link.scene else '없음'}).")
            return 1
        print("이름:", ", ".join([*link.scene["objects"], *link.scene["places"]]))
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
