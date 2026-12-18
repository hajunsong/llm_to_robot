"""구성도.png 위에서 점과 함께 "지금 흘러가는 내용"이 움직이는 영상을 만든다.

지시문 한 줄이 프롬프트 → C++ 코드 → so 파일 → 로봇·그리퍼 명령 → 실행 결과로 바뀌는 모습을 보여 준다.
점만 움직이는 판은 구성도_흐름_애니메이션.py 이고, 선 좌표는 그 파일의 STEPS 를 그대로 쓴다.

사용법:
    python docs/구성도_흐름_내용_애니메이션.py            # docs/구성도_흐름_내용.gif 와 .mp4
    python docs/구성도_흐름_내용_애니메이션.py --check 폴더  # 단계마다 한 장씩 PNG 로 저장 (확인용)

예는 틀 장면이다. 보여 주는 코드는 windows/llm_node/frames.py 의 프롬프트 예제 형식을 따라 쓴 것이고,
홈 자세로 가는 movej, 먼저 그리퍼 열기, from_up·to_up 계산은 줄였다.
"""
import importlib
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
base = importlib.import_module("구성도_흐름_애니메이션")

OUT_GIF = HERE / "구성도_흐름_내용.gif"
OUT_MP4 = HERE / "구성도_흐름_내용.mp4"

FPS = 15
CROP_H = base.CROP_H
BAR_H = 560
OUT_W, OUT_H = 1920, 1052
FONT_BOLD = "C:/Windows/Fonts/malgunbd.ttf"
FONT_REG = "C:/Windows/Fonts/malgun.ttf"

GLOW = base.GLOW
BAR_BG = base.BAR_BG
PANEL_BG = (18, 25, 43)
CODE = (222, 228, 240)
CMT = (140, 165, 150)
DIM = (150, 162, 190)
SRC = (130, 177, 255)      # 집는 쪽: A의 흰 물체 / A_right
DST = (255, 138, 128)      # 놓는 쪽: B / B_left
NOTE = (255, 214, 90)
DARK = (25, 25, 25)

# 틀 장면의 예. 지시문은 eval/tasks_frames.yaml 의 c04, 칸 상태는 그 과제의 처음 상태 (A: 파랑·흰색, B·C: 빔)
TASK = "A의 흰 물체를 B로"
TASK_SEGS = [('"', CODE), ("A의 흰 물체", SRC), ("를 ", CODE), ("B", DST), ('로"', CODE)]

STAGES = ["지시문", "프롬프트", "C++ 코드", "검사한 코드", "so 파일", "로봇·그리퍼 명령", "실행 결과"]

# ---- 아래 상자에 보여 줄 내용. 한 줄은 (글자, 색[, 강조 이름]) 의 목록 ----
P_TASK = [
    [("사용자가 GUI 에 입력한 말 한 줄 (틀 장면)", DIM)],
    [],
    [("    ", CODE)] + TASK_SEGS,
    [],
    [("칸 이름도 좌표도 없고, 어느 틀의 무엇을 어느 틀로 옮길지만 들어 있음", DIM)],
]

P_PROMPT = [
    [("You write C++ code that moves a robot arm with a parallel gripper over a table.  On the table are frames. Each frame has two slots, left and right, …", DIM)],
    [("    robot.movej(posj, vel, acc)    robot.movel(posx, vel, acc)    gripper.open()    gripper.close()    cam.locate(\"slot\")", CODE)],
    [("Rules: 위에서 접근하고 곧게 내려감 · 틀의 회전각을 그대로 넘김 · 속도와 가속도 제한 · 빈 칸에만 놓고 왼쪽 칸 먼저 · …", DIM)],
    [("Example state + Example task: \"A -> B\"  +  예제 코드", DIM)],
    [("Current state:    A (blue): left = blue object, ", DIM), ("right = white object", SRC),
     ("        B (red): ", DIM), ("left = empty", DST), (", right = empty        C (green): left = empty, right = empty", DIM)],
    [("Slot names for cam.locate: A_left, ", DIM), ("A_right", SRC), (", ", DIM), ("B_left", DST), (", B_right, C_left, C_right", DIM)],
    [],
    [("Task: ", CODE)] + TASK_SEGS,
    [("생성기가 지시문 앞에 API 설명, 규칙, 예제, 지금 칸 상태와 칸 이름을 붙여서 LLM 에 보냄", NOTE)],
]

CODE_LINES = [
    [("void motion(Robot& robot, Gripper& gripper, Cam& cam) {", CODE)],
    [("    posx from = ", CODE), ('cam.locate("A_right")', SRC, "loc"), (";      posx to = ", CODE),
     ('cam.locate("B_left")', DST, "loc"), (";", CODE)],
    [('    // [1] "', CMT), ("A의 흰 물체를", SRC), ('": A 의 오른쪽 칸에 있는 흰 물체를 집는다', CMT)],
    [("    robot.movel(from_up, 150, 150);    ", CODE), ("robot.movel(from, 50, 50);", CODE, "m_from"), ("    ", CODE),
     ("gripper.close();", CODE, "g_close"), ("    robot.movel(from_up, 50, 50);", CODE)],
    [('    // [2] "', CMT), ("B로", DST), ('": B 의 빈 칸 중 왼쪽 칸에 놓는다', CMT)],
    [("    robot.movel(to_up, 150, 150);    ", CODE), ("robot.movel(to, 50, 50);", CODE, "m_to"), ("    ", CODE),
     ("gripper.open();", CODE, "g_open"), ("    robot.movel(to_up, 50, 50);", CODE)],
    [("}", CODE), ("        // 줄인 것: 홈 자세로 가는 movej, 먼저 그리퍼 열기, from_up · to_up 계산", CMT)],
    [],
]


def code_panel(note):
    return CODE_LINES + [[(note, NOTE)]]


P_SO = [
    [("motion.so", CODE), ("    Linux 용 공유 라이브러리 (모델PC 에서 Zig 로 빌드)", DIM)],
    [("    7f 45 4c 46 …", CODE), ("    사람이 읽는 코드가 아니라 기계어", DIM)],
    [("    안에 든 것: motion(Robot&, Gripper&, Cam&) 함수 하나", CODE)],
    [],
    [("함께 보내는 칸 상태", CODE), ("    코드를 만들 때 본 것", DIM)],
    [("    A: 왼쪽 파랑, 오른쪽 흰색        B: 왼쪽 빔, 오른쪽 빔        C: 왼쪽 빔, 오른쪽 빔", CODE)],
    [],
    [],
]

P_RESULT = [
    [("실행기가 코드의 명령을 끝낸 뒤 결과를 돌려보냄", DIM)],
    [],
    [("    ", CODE)] + TASK_SEGS + [("    →    실행 결과", CODE)],
    [],
    [("사용자는 GUI 에서 영상, 관절 상태와 함께 실행 결과를 봄", DIM)],
]

# 단계마다: (자막, 단계 번호(STAGES), 점 옆 딱지, 딱지 위치, 상자 내용, 강조할 코드 조각, 도착 후 멈춤 초)
PAY = [
    ("① 지시문: 사용자가 쓴 말 한 줄", 0, f'"{TASK}"', "up", P_TASK, (), 1.2),
    ("② 프롬프트: 지시문에 API 설명과 칸 상태를 붙임", 1, "프롬프트 = API 설명 + 칸 상태 + 지시문", "right", P_PROMPT, (), 2.6),
    ("② C++ 코드: LLM 이 지시문의 말을 코드로 바꿈", 2, "C++ 코드  motion(...)", "right",
     code_panel("“A의 흰 물체”는 칸 상태에서 흰 물체가 있는 A_right 로, “B로”는 B 의 빈 칸 중 왼쪽인 B_left 로. 좌표는 아직 없고 칸 이름만 있음"), (), 2.8),
    ("③ 검사기로: 문법 확인과 모의 실행", 2, "C++ 코드", "right",
     code_panel("검사기: 허용한 문법만 썼는지 확인하고, 모의 실행으로 좌표·높이·속도·홈을 확인. 틀리면 생성기로 되돌려 다시 생성"), (), 1.4),
    ("④ 검사를 통과한 코드를 빌드로", 3, "검사한 코드", "up", code_panel("검사를 통과한 코드만 빌드로 넘어감"), (), 0.6),
    ("⑤ 사용자가 코드를 확인", 3, "검사한 코드 (화면에 표시)", "down", code_panel("주석의 따옴표 안이 지시문의 어느 말인지 보여 줌. 사용자가 읽고 판단"), (), 1.0),
    ("⑥ 사용자가 실행을 누름", 3, "실행", "up", code_panel("사용자가 실행을 눌러야 다음으로 넘어감"), (), 0.6),
    ("⑦ so 파일과 칸 상태를 실행기로 보냄 (ROS2)", 4, "motion.so + 칸 상태", "down",
     P_SO + [[("C++ 코드가 so 파일 하나가 되어, 코드를 만들 때 본 칸 상태와 함께 ROS2 로 실행기 PC 에 넘어감", NOTE)]], (), 1.8),
    ("실행기가 so 를 확인하고 실행으로 넘김", 4, "motion.so (크기·형식 확인함)", "right",
     P_SO + [[("실행기: so 의 크기와 파일 형식을 확인해 저장하고, 움직이기 직전에 칸 상태가 그때와 같은지 견줌", NOTE)]], (), 1.2),
    ("⑧ 코드 속 칸 이름이 좌표로 바뀜", 5, "A_right → posx(x, y, z, a, b, c)", "right",
     code_panel("cam.locate(\"칸\") 을 부르면 실행기가 관찰 자세에서 잰 좌표를 돌려줌. 틀이 비스듬히 놓일 수 있어 회전각도 함께 줌"), ("loc",), 2.0),
    ("⑨ 코드의 한 줄이 로봇 이동 명령으로 (DRFL)", 5, "robot.movel(from, 50, 50)", "up",
     code_panel("강조한 줄 → DRFL 로 두산 에뮬레이터에 이동 명령. 영역·높이·방향·속도·가속도 제한을 넘으면 실행기가 막음"), ("m_from",), 0.5),
    ("⑨ 관절값을 읽음 (DRFL)", 5, "관절값", "up", code_panel("실행기가 DRFL 로 관절값을 읽음"), ("m_from",), 0.4),
    ("⑨ 코드의 한 줄이 그리퍼 명령으로 (ROS2)", 5, "gripper.close()", "up",
     code_panel("강조한 줄 → ROS2 로 Gripper Node 에 닫기 명령. A 오른쪽 칸의 흰 물체를 잡음"), ("g_close",), 0.5),
    ("⑨ 그리퍼 관절 상태 (ROS2)", 5, "그리퍼 관절 상태", "up", code_panel("그리퍼 관절 상태가 돌아옴"), ("g_close",), 0.4),
    ("⑨ 명령마다 반복 · 로봇 이동 (DRFL)", 5, "robot.movel(to, 50, 50)", "up",
     code_panel("코드의 로봇·그리퍼 명령마다 같은 길을 오감. 지금은 B 왼쪽 칸으로 내려가는 줄"), ("m_to",), 0.5),
    ("⑨ 명령마다 반복 · 관절값 (DRFL)", 5, "관절값", "up", code_panel("실행기가 DRFL 로 관절값을 읽음"), ("m_to",), 0.4),
    ("⑨ 명령마다 반복 · 그리퍼 (ROS2)", 5, "gripper.open()", "up",
     code_panel("강조한 줄 → ROS2 로 Gripper Node 에 열기 명령. 물체를 B 왼쪽 칸에 놓음"), ("g_open",), 0.5),
    ("⑨ 명령마다 반복 · 그리퍼 상태 (ROS2)", 5, "그리퍼 관절 상태", "up", code_panel("그리퍼 관절 상태가 돌아옴"), ("g_open",), 0.4),
    ("⑩ 실행 결과를 LLM Node 로 (ROS2)", 6, "실행 결과", "up", P_RESULT, (), 0.6),
    ("⑩ 실행 결과를 사용자에게 보여 줌", 6, "실행 결과", "up", P_RESULT, (), 0.6),
]
assert len(PAY) == len(base.STEPS)

INTRO_S, END_S = 2.0, 3.0


class Renderer:
    def __init__(self):
        bg = Image.open(base.BG_PATH).convert("RGB")
        self.bg = bg
        self.W = bg.width
        self.base_im = Image.new("RGB", (bg.width, CROP_H + BAR_H), BAR_BG)
        self.base_im.paste(bg.crop((0, 0, bg.width, CROP_H)), (0, 0))
        self.labels = base.label_rects()
        self.f_cap = ImageFont.truetype(FONT_BOLD, 50)
        self.f_pill = ImageFont.truetype(FONT_BOLD, 27)
        self.f_chip = ImageFont.truetype(FONT_BOLD, 30)
        self.f_title = ImageFont.truetype(FONT_BOLD, 29)
        self.f_code = ImageFont.truetype(FONT_REG, 29)

    def segs(self, d, x, y, line, font, hl=()):
        for seg in line:
            text, color = seg[0], seg[1]
            w = font.getlength(text)
            if len(seg) > 2 and seg[2] in hl:
                d.rounded_rectangle((x - 5, y - 1, x + w + 5, y + 39), radius=7, fill=GLOW)
                color = DARK
            d.text((x, y), text, font=font, fill=color)
            x += w
        return x

    def chip(self, d, px, py, text, where, color):
        w = self.f_chip.getlength(text) + 36
        h = 54
        if where == "up":
            cx, cy = px, py - 78
        elif where == "down":
            cx, cy = px, py + 78
        elif where == "right":
            cx, cy = px + 48 + w / 2, py
        else:
            cx, cy = px - 48 - w / 2, py
        cx = min(max(cx, w / 2 + 12), self.W - w / 2 - 12)
        cy = min(max(cy, h / 2 + 12), CROP_H - h / 2 - 12)
        box = (cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)
        d.line((px, py, cx, cy), fill=color + (200,), width=3)
        d.rounded_rectangle((box[0] + 4, box[1] + 5, box[2] + 4, box[3] + 5), radius=14, fill=(0, 0, 0, 60))
        d.rounded_rectangle(box, radius=14, fill=(255, 255, 255, 255), outline=color, width=4)
        d.text((cx, cy - 2), text, font=self.f_chip, fill=DARK, anchor="mm")

    def bar(self, d, caption, stage, panel, hl, progress):
        y0 = CROP_H
        d.text((60, y0 + 52), caption, font=self.f_cap, fill=(255, 255, 255), anchor="lm")
        # 형태가 바뀌는 순서 (오른쪽 위)
        widths = [self.f_pill.getlength(s) + 34 for s in STAGES]
        x = self.W - 60 - sum(widths) - 34 * (len(STAGES) - 1)
        for i, (name, w) in enumerate(zip(STAGES, widths)):
            on = i == stage
            fill = GLOW if on else ((70, 86, 125) if i < stage else (44, 56, 86))
            d.rounded_rectangle((x, y0 + 30, x + w, y0 + 76), radius=23, fill=fill)
            d.text((x + w / 2, y0 + 51), name, font=self.f_pill,
                   fill=DARK if on else ((215, 222, 240) if i < stage else (130, 142, 170)), anchor="mm")
            x += w
            if i < len(STAGES) - 1:
                d.text((x + 17, y0 + 51), "›", font=self.f_pill, fill=(130, 142, 170), anchor="mm")
                x += 34
        # 내용 상자
        bx0, by0, bx1, by1 = 60, y0 + 104, self.W - 60, y0 + BAR_H - 22
        d.rounded_rectangle((bx0, by0, bx1, by1), radius=16, fill=PANEL_BG, outline=(70, 86, 125), width=2)
        d.text((bx0 + 28, by0 + 14), f"지금 흘러가는 것: {STAGES[stage]}", font=self.f_title, fill=GLOW)
        tw = sum(self.f_code.getlength(s[0]) for s in TASK_SEGS) + self.f_code.getlength("지시문  ")
        tx = self.segs(d, bx1 - 28 - tw, by0 + 14, [("지시문  ", DIM)], self.f_code)
        self.segs(d, tx, by0 + 14, TASK_SEGS, self.f_code)
        d.line((bx0 + 20, by0 + 62, bx1 - 20, by0 + 62), fill=(50, 62, 95), width=2)
        for i, line in enumerate(panel):
            self.segs(d, bx0 + 28, by0 + 74 + i * 38, line, self.f_code, hl)
        d.rectangle((0, y0 + BAR_H - 8, self.W * progress, y0 + BAR_H), fill=GLOW)

    def frame(self, done, si, frac, glow_box, progress, edge=None):
        im = self.base_im.copy()
        d = ImageDraw.Draw(im, "RGBA")
        step = base.STEPS[si] if si is not None else None
        for pts, color in done:
            d.line(pts, fill=color, width=5, joint="curve")
        if step:
            d.line(base.partial(step[1], frac), fill=step[4], width=8, joint="curve")
        for x, y, w, h in self.labels:
            box = (x - 2, y - 2, x + w + 2, y + h + 2)
            im.paste(self.bg.crop(box), box[:2])
        if step:
            x, y, w, h = step[2]
            d.rectangle((x - 4, y - 4, x + w + 4, y + h + 4), outline=step[4], width=5)
        if glow_box:
            x, y, w, h = base.BOX[glow_box]
            for k, a in ((16, 70), (10, 130), (5, 255)):
                d.rounded_rectangle((x - k, y - k, x + w + k, y + h + k), radius=22 + k,
                                    outline=GLOW + (a,), width=6)
        if step:
            caption, stage, chip, where, panel, hl, _ = PAY[si]
            px, py = base.partial(step[1], frac)[-1]
            self.chip(d, px, py, chip, where, step[4])
            for r, a in ((34, 50), (26, 90)):
                d.ellipse((px - r, py - r, px + r, py + r), fill=step[4] + (a,))
            d.ellipse((px - 18, py - 18, px + 18, py + 18), fill=(255, 255, 255, 255))
            d.ellipse((px - 13, py - 13, px + 13, py + 13), fill=step[4] + (255,))
        elif edge == "intro":
            caption, stage, panel, hl = "User 의 지시문에서 시작", 0, P_TASK, ()
            x, y, w, h = base.BOX["User"]
            self.chip(d, x + w, y + h / 2, f'"{TASK}"', "up", base.RED)
        else:
            caption, stage, panel, hl = "완료 · 사용자가 실행 결과를 확인", 6, P_RESULT, ()
        self.bar(d, caption, stage, panel, hl, progress)
        return im.resize((OUT_W, OUT_H), Image.LANCZOS)


def timeline():
    """(끝난 선들, 단계 번호, 진행 비율, 강조할 상자, 처음·끝 표시) 를 프레임마다 돌려준다."""
    frames = [([], None, 0.0, "User", "intro")] * round(INTRO_S * FPS)
    done = []
    for i, step in enumerate(base.STEPS):
        _, pts, _, dst, color = step
        sec = min(2.6, max(1.2, base.path_len(pts) / 550))
        if i >= base.REPEAT_FROM and i < 18:
            sec *= 0.7
        n = max(2, round(sec * FPS))
        for k in range(n):
            frames.append((list(done), i, base.ease(k / (n - 1)), None, None))
        for _ in range(round(PAY[i][6] * FPS)):
            frames.append((list(done), i, 1.0, dst, None))
        done.append((pts, base.RED_DONE if color == base.RED else base.ORANGE_DONE))
    frames += [(list(done), None, 0.0, "User", "end")] * round(END_S * FPS)
    return frames


def write_mp4(images):
    if not base.FFMPEG.exists():
        print(f"MP4: ffmpeg 가 없어 만들지 않음 ({base.FFMPEG})")
        return
    cmd = [str(base.FFMPEG), "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-s", f"{OUT_W}x{OUT_H}", "-r", str(FPS), "-i", "-",
           "-c:v", "libx264", "-crf", "18", "-pix_fmt", "yuv420p", str(OUT_MP4)]
    p = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    for im in images:
        p.stdin.write(im.tobytes())
    p.stdin.close()
    if p.wait() != 0:
        print("MP4: ffmpeg 가 실패함")
        return
    print(f"MP4: {OUT_MP4} ({OUT_MP4.stat().st_size / 1e6:.1f} MB, {len(images) / FPS:.1f} 초)")


def main():
    r = Renderer()
    tl = timeline()
    total = len(tl)

    def render(i):
        done, si, frac, glow, edge = tl[i]
        return r.frame(done, si, frac, glow, (i + 1) / total, edge)

    if len(sys.argv) > 2 and sys.argv[1] == "--check":
        out = Path(sys.argv[2])
        out.mkdir(parents=True, exist_ok=True)
        seen = {}
        for idx, f in enumerate(tl):
            if f[1] is not None and f[3] is None and 0.45 < f[2] < 0.7:
                seen.setdefault(f[1], idx)
        for s, idx in seen.items():
            render(idx).save(out / f"step_{s:02d}.png")
        render(0).save(out / "intro.png")
        render(total - 1).save(out / "end.png")
        print(f"{len(seen) + 2} 장 저장: {out}")
        return

    images = [render(i) for i in range(total)]

    # 팔레트는 한 번만 만들어 모든 프레임에 쓴다. 강조 색은 색 띠로 넉넉히 넣는다
    accents = (base.RED, base.RED_DONE, base.ORANGE, base.ORANGE_DONE, GLOW, BAR_BG, PANEL_BG, SRC, DST, NOTE)
    picks = [k for k, f in enumerate(tl) if f[1] in (1, 2, 10)][::40][:3] + [0, total - 1]
    sample = Image.new("RGB", (OUT_W, OUT_H * (len(picks) + 1)))
    for k, idx in enumerate(picks):
        sample.paste(images[idx], (0, OUT_H * k))
    band = OUT_W // len(accents)
    for k, c in enumerate(accents):
        sample.paste(c, (band * k, OUT_H * len(picks), band * (k + 1), OUT_H * (len(picks) + 1)))
    pal = sample.quantize(colors=255, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE)
    pframes = [im.quantize(palette=pal, dither=Image.Dither.NONE) for im in images]
    gif_ms = round(1000 / FPS) // 10 * 10   # GIF 는 10ms 단위로만 저장됨
    pframes[0].save(OUT_GIF, save_all=True, append_images=pframes[1:],
                    duration=gif_ms, loop=0, optimize=False)
    print(f"GIF: {OUT_GIF} ({OUT_GIF.stat().st_size / 1e6:.1f} MB, {total} 프레임, {total * gif_ms / 1000:.1f} 초)")

    write_mp4(images)


if __name__ == "__main__":
    main()
