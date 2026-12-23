"""코드 생성기 둘(generate_doosan.py, generate_fairino.py)이 같이 쓰는, 로봇과 무관한 부분.

LLM 부르기, 지시문 해석 규칙, 장면의 상태 글, 예시에 넣는 장면별 말. 로봇의 이름·함수·숫자는 여기 적지 않는다.
"""
import json
import time
import urllib.request

import frames
from generate import OLLAMA_URL

NUM_CTX = 16384              # 함수 설명이 길어 generate.py 의 8192 로는 생각과 답이 들어갈 자리가 모자란다

CUBE_RULES = """- The task may be in any language. Match each description to the listed name with the same meaning ("빨간 큐브" and "red block" are red_cube, "파란 구멍" is blue_hole).
  Colors do not have to match, and several objects can go to the same place. The gripper holds one object at a time.
- If the task itself offers alternatives ("A or B", "A 또는 B", "A나 B"), use the first alternative that is listed and ignore the others.
  If none of them is listed, it cannot be done.
- If the task needs an object or place that is not listed, or cannot be done with this API, do not substitute anything."""


# 사용자 결정 2026-12-21: 바꾸기 지시는 같은 프롬프트로도 맞는 답, 물체가 제자리로 돌아오는 답, 실패가 섞여 나왔고,
# 틀린 답이 검사와 모의 실행을 통과해 그대로 실행됐다 (docs/04 의 11절)
SWAP_RULE = """
- Exchanging objects between two frames or two slots ("swap", "서로 바꿔", "맞바꿔") cannot be done."""

# 예시 코드에 넣는 말. 코드 자체는 로봇마다 다르고(두산은 generate_doosan.py, 묶음은 prompt.md) 이 말만 같다
EXAMPLE_FRAMES = dict(
    intro='Example state:\nA (blue): left = empty, right = white object\nB (red): left = empty, right = blue object\n'
          'Example task: "A -> B"', what="the slots", a="A_right", b="B_left", words1="A -> B",
    note1="pick up the only object of A, in the right slot", n2=1, words2="A -> B",
    note2="release it in the left slot of B, the only empty one",
    refusal='Example task with the same state: "red A -> B"\ncannot_do("frame A is blue, not red")')
EXAMPLE_CUBES = dict(
    intro='Example task: "put the green cube into the yellow hole"', what="the cube and the hole", a="green_cube",
    b="yellow_hole", words1="put the green cube", note1="pick up the green cube", n2=2,
    words2="into the yellow hole", note2="carry it over the yellow hole and release it",
    refusal='Example task: "put the orange cube into the yellow hole"\ncannot_do("there is no orange cube")')


def chat(model: str, messages: list[dict]) -> dict:
    """content (답), tokens (프롬프트 토큰 수), out_tokens (생각을 포함한 출력 토큰 수), seconds"""
    body = json.dumps({"model": model, "messages": messages, "stream": False,
                       "options": {"seed": 0, "temperature": 0, "num_ctx": NUM_CTX}}).encode()
    req = urllib.request.Request(OLLAMA_URL, data=body, headers={"Content-Type": "application/json"})
    t0 = time.time()
    with urllib.request.urlopen(req, timeout=900) as r:
        reply = json.loads(r.read())
    return {"content": reply["message"]["content"], "tokens": reply.get("prompt_eval_count"),
            "out_tokens": reply.get("eval_count"), "seconds": round(time.time() - t0, 1)}


def task_rules() -> str:
    """틀 장면의 지시문 해석 규칙. frames.py 의 프롬프트에서 그대로 가져와 모든 경로가 같은 규칙을 쓴다.
    frames.PROMPT 는 format 에 넣는 글이라 중괄호가 겹쳐 있다 ({{ }})"""
    text = frames.PROMPT
    start = text.index("Rules for understanding the task:\n") + len("Rules for understanding the task:\n")
    return text[start:text.index("- When it cannot be done")].rstrip() + SWAP_RULE


def frames_state(task: str, scene: dict) -> str:
    """틀 장면의 상태 줄과 cam.locate 에 쓸 이름. frames.py 가 만든 것을 그대로 쓴다"""
    full = frames.prompt(task, scene)
    state = full[full.index("Current state:"):full.index("\nTask: ")]
    return state.replace("Slot names for cam.locate", "Names for cam.locate")


def names_state(scene: dict) -> str:
    """큐브 장면의 cam.locate 에 쓸 이름"""
    return f"Names for cam.locate:\nobjects: {', '.join(scene['objects'])}\nplaces: {', '.join(scene['places'])}\n"
