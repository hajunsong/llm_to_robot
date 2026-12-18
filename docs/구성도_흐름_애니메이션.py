"""구성도.png 위에 지시문 하나가 처리되는 순서(① ~ ⑩)대로 점이 움직이는 영상을 만든다.

사용법:
    python docs/구성도_흐름_애니메이션.py            # docs/구성도_흐름.gif 와 .mp4
    python docs/구성도_흐름_애니메이션.py --check 폴더  # 단계마다 한 장씩 PNG 로 저장 (확인용)

좌표는 docs/구성도.svg 의 값(2950x1440)을 그대로 쓴다. 구성도를 바꾸면 STEPS 의 좌표도 맞춰야 한다.
mp4 는 pixi_ws 안의 ffmpeg.exe 로 만든다. 없으면 gif 만 만든다.
"""
import math
import re
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
BG_PATH = HERE / "구성도.png"
SVG_PATH = HERE / "구성도.svg"
OUT_GIF = HERE / "구성도_흐름.gif"
OUT_MP4 = HERE / "구성도_흐름.mp4"
FFMPEG = HERE.parent / "pixi_ws/.pixi/envs/default/Library/bin/ffmpeg.exe"

FPS = 15
CROP_H = 1055          # 아래 주석 상자는 잘라 냄
BAR_H = 125            # 자막 줄
OUT_W, OUT_H = 1920, 768
FONT_BOLD = "C:/Windows/Fonts/malgunbd.ttf"

RED = (229, 57, 53)
RED_DONE = (240, 150, 145)
ORANGE = (230, 110, 10)
ORANGE_DONE = (240, 180, 130)
GLOW = (255, 200, 0)
BAR_BG = (31, 42, 68)

BOX = {
    "User": (60, 460, 200, 130),
    "생성기": (880, 460, 280, 130),
    "LLM": (880, 240, 280, 100),
    "검사기": (880, 720, 280, 140),
    "빌드": (620, 720, 170, 140),
    "물체 좌표": (1550, 240, 320, 130),
    "so 실행": (1550, 460, 320, 160),
    "so 받기": (1550, 730, 320, 130),
    "에뮬레이터": (2630, 720, 250, 150),
    "Gripper": (2630, 450, 250, 110),
    "LLM Node": (560, 70, 630, 955),
}

L1 = (360, 510, 100, 30)
L2 = (910, 385, 220, 30)
L3 = (895, 640, 110, 30)
L4 = (809, 745, 62, 30)
L5 = (335, 805, 150, 30)
L6 = (335, 745, 150, 30)
L7 = (1293, 880, 180, 30)
L_SO = (1660, 660, 100, 30)
L8 = (1620, 400, 180, 30)
L9_DRFL = (2013, 780, 180, 30)
L9_GRIP = (2013, 470, 180, 30)
L10 = (1293, 197, 180, 30)
L10_USER = (270, 315, 210, 30)

DRFL_GO = [(1870, 560), (1922, 560), (1922, 795), (2630, 795)]
GRIP_GO = [(1870, 485), (2630, 485)]

# (자막, 점이 지나는 좌표, 라벨, 도착 상자, 색)
STEPS = [
    ("① 사용자가 지시문을 입력", [(260, 525), (880, 525)], L1, "생성기", RED),
    ("② 생성기가 LLM 에 프롬프트를 보냄", [(1020, 460), (1020, 340)], L2, "LLM", RED),
    ("② LLM 이 C++ 코드를 돌려줌", [(1020, 340), (1020, 460)], L2, "생성기", RED),
    ("③ C++ 코드를 검사기로", [(950, 590), (950, 720)], L3, "검사기", RED),
    ("④ 검사를 통과한 코드를 빌드로", [(880, 790), (790, 790)], L4, "빌드", RED),
    ("⑤ 빌드된 코드를 사용자에게 보여 줌", [(620, 820), (130, 820), (130, 590)], L5, "User", RED),
    ("⑥ 사용자가 코드를 보고 실행", [(190, 590), (190, 760), (620, 760)], L6, "빌드", RED),
    ("⑦ so 파일을 실행기로 보냄 (ROS2)", [(705, 860), (705, 895), (1710, 895), (1710, 860)], L7, "so 받기", RED),
    ("확인한 so 를 실행으로 넘김", [(1710, 730), (1710, 620)], L_SO, "so 실행", RED),
    ("⑧ 물체 이름으로 좌표와 회전각을 받음", [(1710, 370), (1710, 460)], L8, "so 실행", RED),
    ("⑨ 로봇 이동 명령 (DRFL)", DRFL_GO, L9_DRFL, "에뮬레이터", ORANGE),
    ("⑨ 관절값을 읽음 (DRFL)", DRFL_GO[::-1], L9_DRFL, "so 실행", ORANGE),
    ("⑨ 그리퍼 열기·닫기 (ROS2)", GRIP_GO, L9_GRIP, "Gripper", RED),
    ("⑨ 그리퍼 관절 상태 (ROS2)", GRIP_GO[::-1], L9_GRIP, "so 실행", RED),
    ("⑨ 코드 안의 명령마다 반복 · 로봇 이동 (DRFL)", DRFL_GO, L9_DRFL, "에뮬레이터", ORANGE),
    ("⑨ 코드 안의 명령마다 반복 · 관절값 (DRFL)", DRFL_GO[::-1], L9_DRFL, "so 실행", ORANGE),
    ("⑨ 코드 안의 명령마다 반복 · 그리퍼 (ROS2)", GRIP_GO, L9_GRIP, "Gripper", RED),
    ("⑨ 코드 안의 명령마다 반복 · 그리퍼 상태 (ROS2)", GRIP_GO[::-1], L9_GRIP, "so 실행", RED),
    ("⑩ 실행 결과를 LLM Node 로 (ROS2)", [(1550, 540), (1535, 540), (1535, 212), (1190, 212)], L10, "LLM Node", RED),
    ("⑩ 실행 결과를 사용자에게 보여 줌", [(560, 330), (130, 330), (130, 460)], L10_USER, "User", RED),
]
REPEAT_FROM = 14       # ⑨ 반복 구간은 조금 빠르게

INTRO_S, HOLD_S, END_S = 1.2, 0.45, 2.5


def path_len(pts):
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


def partial(pts, frac):
    """pts 의 앞에서 frac(0~1) 만큼만 잘라 낸 꺾은선."""
    remain = path_len(pts) * frac
    out = [pts[0]]
    for a, b in zip(pts, pts[1:]):
        d = math.dist(a, b)
        if remain >= d:
            out.append(b)
            remain -= d
        else:
            t = remain / d if d else 0
            out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
            break
    return out


def label_rects():
    """선 위에 놓인 라벨 상자. 선을 강조한 뒤 원래 그림으로 되덮는다."""
    svg = SVG_PATH.read_text(encoding="utf-8")
    pat = r'<rect class="(?:lb|pl|dp)" x="([\d.]+)" y="([\d.]+)" width="([\d.]+)" height="([\d.]+)"'
    return [tuple(int(float(v)) for v in m) for m in re.findall(pat, svg)]


def ease(t):
    return 0.5 - 0.5 * math.cos(math.pi * t)


class Renderer:
    def __init__(self):
        bg = Image.open(BG_PATH).convert("RGB")
        self.base = Image.new("RGB", (bg.width, CROP_H + BAR_H), BAR_BG)
        self.base.paste(bg.crop((0, 0, bg.width, CROP_H)), (0, 0))
        self.bg = bg
        self.labels = label_rects()
        self.font = ImageFont.truetype(FONT_BOLD, 54)
        self.font_s = ImageFont.truetype(FONT_BOLD, 30)

    def frame(self, done, step, frac, glow_box, caption, progress):
        im = self.base.copy()
        d = ImageDraw.Draw(im, "RGBA")
        for pts, color in done:
            d.line(pts, fill=color, width=5, joint="curve")
        if step is not None:
            d.line(partial(step[1], frac), fill=step[4], width=8, joint="curve")
        for x, y, w, h in self.labels:
            box = (x - 2, y - 2, x + w + 2, y + h + 2)
            im.paste(self.bg.crop(box), box[:2])
        if step is not None:
            x, y, w, h = step[2]
            d.rectangle((x - 4, y - 4, x + w + 4, y + h + 4), outline=step[4], width=5)
        if glow_box:
            x, y, w, h = BOX[glow_box]
            for k, a in ((16, 70), (10, 130), (5, 255)):
                d.rounded_rectangle((x - k, y - k, x + w + k, y + h + k), radius=22 + k,
                                    outline=GLOW + (a,), width=6)
        if step is not None:
            px, py = partial(step[1], frac)[-1]
            for r, a in ((34, 50), (26, 90)):
                d.ellipse((px - r, py - r, px + r, py + r), fill=step[4] + (a,))
            d.ellipse((px - 18, py - 18, px + 18, py + 18), fill=(255, 255, 255, 255))
            d.ellipse((px - 13, py - 13, px + 13, py + 13), fill=step[4] + (255,))
        # 자막 줄
        d.text((60, CROP_H + BAR_H / 2 - 6), caption, font=self.font, fill=(255, 255, 255), anchor="lm")
        d.text((im.width - 60, CROP_H + 50), "지시문 하나가 처리되는 순서",
               font=self.font_s, fill=(170, 185, 215), anchor="rm")
        d.rectangle((0, CROP_H + BAR_H - 10, im.width * progress, CROP_H + BAR_H), fill=GLOW)
        return im.resize((OUT_W, OUT_H), Image.LANCZOS)


def timeline():
    """(끝난 선들, 지금 단계, 진행 비율, 강조할 상자, 자막) 을 프레임마다 돌려준다."""
    frames = []
    for _ in range(round(INTRO_S * FPS)):
        frames.append(([], None, 0.0, "User", "User 의 지시문에서 시작"))
    done = []
    for i, step in enumerate(STEPS):
        caption, pts, _, dst, color = step
        sec = min(2.2, max(0.9, path_len(pts) / 650))
        if i >= REPEAT_FROM and caption.startswith("⑨"):
            sec *= 0.6
        n = max(2, round(sec * FPS))
        for k in range(n):
            frames.append((list(done), step, ease(k / (n - 1)), None, caption))
        for _ in range(round(HOLD_S * FPS)):
            frames.append((list(done), step, 1.0, dst, caption))
        done.append((pts, RED_DONE if color == RED else ORANGE_DONE))
    for _ in range(round(END_S * FPS)):
        frames.append((list(done), None, 0.0, "User", "완료 · 사용자가 실행 결과를 확인"))
    return frames


def write_mp4(images):
    if not FFMPEG.exists():
        print(f"MP4: ffmpeg 가 없어 만들지 않음 ({FFMPEG})")
        return
    cmd = [str(FFMPEG), "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-s", f"{OUT_W}x{OUT_H}", "-r", str(FPS), "-i", "-",
           "-c:v", "libx264", "-crf", "18", "-pix_fmt", "yuv420p", str(OUT_MP4)]
    p = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    for im in images:
        p.stdin.write(im.tobytes())
    p.stdin.close()
    if p.wait() != 0:
        print("MP4: ffmpeg 가 실패함")
        return
    print(f"MP4: {OUT_MP4} ({OUT_MP4.stat().st_size / 1e6:.1f} MB)")


def main():
    r = Renderer()
    tl = timeline()
    total = len(tl)

    if len(sys.argv) > 2 and sys.argv[1] == "--check":
        out = Path(sys.argv[2])
        out.mkdir(parents=True, exist_ok=True)
        seen = {}
        for idx, f in enumerate(tl):
            if f[1] is not None and f[3] is None and 0.45 < f[2] < 0.7:
                seen.setdefault(STEPS.index(f[1]), idx)
        for s, idx in seen.items():
            r.frame(*tl[idx], (idx + 1) / total).save(out / f"step_{s:02d}.png")
        r.frame(*tl[-1], 1.0).save(out / "end.png")
        print(f"{len(seen) + 1} 장 저장: {out}")
        return

    images = [r.frame(*f, (i + 1) / total) for i, f in enumerate(tl)]

    # 팔레트는 한 번만 만들어 모든 프레임에 쓴다 (프레임마다 만들면 색이 깜빡임)
    # 강조 색은 화면에서 차지하는 넓이가 작아 뭉개지므로 색 띠로 넉넉히 넣는다
    accents = (RED, RED_DONE, ORANGE, ORANGE_DONE, GLOW, BAR_BG)
    sample = Image.new("RGB", (OUT_W, OUT_H * 4))
    for k, idx in enumerate((0, total * 2 // 3, total - 1)):
        sample.paste(images[idx], (0, OUT_H * k))
    band = OUT_W // len(accents)
    for k, c in enumerate(accents):
        sample.paste(c, (band * k, OUT_H * 3, band * (k + 1), OUT_H * 4))
    pal = sample.quantize(colors=255, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE)
    pframes = [im.quantize(palette=pal, dither=Image.Dither.NONE) for im in images]
    gif_ms = round(1000 / FPS) // 10 * 10   # GIF 는 10ms 단위로만 저장됨
    pframes[0].save(OUT_GIF, save_all=True, append_images=pframes[1:],
                    duration=gif_ms, loop=0, optimize=False)
    print(f"GIF: {OUT_GIF} ({OUT_GIF.stat().st_size / 1e6:.1f} MB, {total} 프레임, {total * gif_ms / 1000:.1f} 초)")

    write_mp4(images)


if __name__ == "__main__":
    main()
