"""발표자료(LLM_to_Robot_진행보고_발표자료.pptx)를 만든다.

    python docs/보고_20261218/build_slides.py

수치는 README, docs/, eval/README.md 와 2026-12-18 의 DRFL 전환 세션 보고에서 옮겨 적었다.
4쪽의 구성도와 5쪽의 영상은 2026-12-23 에 PC 3대 구성으로 바꿨다. 보고서(build_report.py)는 예전 그림을 그대로 쓴다.
"""
from pathlib import Path

from pptx import Presentation
from pptx.chart.data import CategoryChartData
from pptx.dml.color import RGBColor
from pptx.enum.chart import XL_CHART_TYPE, XL_LABEL_POSITION, XL_LEGEND_POSITION
from pptx.enum.shapes import MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.oxml.ns import qn
from pptx.util import Inches, Pt

HERE = Path(__file__).resolve().parent
ASSETS = HERE / "assets"
OUT = HERE / "LLM_to_Robot_진행보고_발표자료.pptx"
VIDEO = HERE.parent / "구성도_흐름_내용.mp4"

FONT = "맑은 고딕"
NAVY = RGBColor(0x1F, 0x2A, 0x44)
BLUE = RGBColor(0x2F, 0x52, 0x8F)
SKY = RGBColor(0xE3, 0xEC, 0xFB)
ORANGE = RGBColor(0xC5, 0x5A, 0x11)
PEACH = RGBColor(0xFD, 0xE9, 0xD9)
GOLD = RGBColor(0xFF, 0xC8, 0x00)
INK = RGBColor(0x22, 0x26, 0x30)
MUTE = RGBColor(0x5B, 0x65, 0x78)
PALE = RGBColor(0xF3, 0xF5, 0xF9)
WHITE = RGBColor(0xFF, 0xFF, 0xFF)
GREEN = RGBColor(0x2E, 0x7D, 0x32)
GRAY = RGBColor(0x9A, 0xA3, 0xB2)
FOOT = "LLM to Robot 진행 보고 · 2026-12-18"

prs = Presentation()
prs.slide_width, prs.slide_height = Inches(13.333), Inches(7.5)
BLANK = prs.slide_layouts[6]
page = [0]


def style(run, size, bold=False, color=INK):
    f = run.font
    f.size, f.bold, f.name = Pt(size), bold, FONT
    f.color.rgb = color
    rpr = run._r.get_or_add_rPr()
    for tag in ("a:ea", "a:cs"):
        el = rpr.find(qn(tag))
        if el is None:
            el = rpr.makeelement(qn(tag), {})
            rpr.append(el)
        el.set("typeface", FONT)


def fill_frame(tf, paras, size, color, bold, align, space, bullet):
    tf.word_wrap = True
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
    for i, para in enumerate(paras):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        if align:
            p.alignment = align
        p.space_after = Pt(space)
        if bullet:
            ppr = p._p.get_or_add_pPr()
            ppr.set("marL", "228600")
            ppr.set("indent", "-228600")
            bu = ppr.makeelement(qn("a:buChar"), {"char": "•"})
            ppr.append(bu)
        runs = [(para, {})] if isinstance(para, str) else para
        for text, o in runs:
            r = p.add_run()
            r.text = text
            style(r, o.get("size", size), o.get("bold", bold), o.get("color", color))


def tb(slide, x, y, w, h, paras, size=16, color=INK, bold=False, align=None, anchor=None, space=6, bullet=False):
    box = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    if isinstance(paras, str):
        paras = [paras]
    fill_frame(box.text_frame, paras, size, color, bold, align, space, bullet)
    if anchor:
        box.text_frame.vertical_anchor = anchor
    return box


def card(slide, x, y, w, h, fill=PALE, line=None, radius=0.06):
    s = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(y), Inches(w), Inches(h))
    s.adjustments[0] = radius
    s.fill.solid()
    s.fill.fore_color.rgb = fill
    if line is None:
        s.line.fill.background()
    else:
        s.line.color.rgb = line
        s.line.width = Pt(1.25)
    s.shadow.inherit = False
    return s


def pill(slide, x, y, w, h, text, fill, color, size=14):
    s = card(slide, x, y, w, h, fill, radius=0.5)
    tf = s.text_frame
    fill_frame(tf, [text], size, color, True, PP_ALIGN.CENTER, 0, False)
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    return s


def new_slide(title=None, dark=False):
    s = prs.slides.add_slide(BLANK)
    page[0] += 1
    if dark:
        bg = s.background.fill
        bg.solid()
        bg.fore_color.rgb = NAVY
    if title:
        tb(s, 0.6, 0.42, 12.1, 1.0, title, size=30, bold=True, color=NAVY, anchor=MSO_ANCHOR.MIDDLE)
        tb(s, 0.6, 7.02, 8, 0.3, FOOT, size=10, color=GRAY)
        tb(s, 11.7, 7.02, 1.03, 0.3, str(page[0]), size=10, color=GRAY, align=PP_ALIGN.RIGHT)
    return s


def table(slide, x, y, w, col_w, rows, size=13, head_fill=BLUE, row_h=0.42, fills=None):
    t = slide.shapes.add_table(len(rows), len(col_w), Inches(x), Inches(y), Inches(w), Inches(row_h * len(rows))).table
    tbl = t._tbl
    tbl.tblPr.set("bandRow", "0")
    tbl.tblPr.set("firstRow", "0")
    for i, cw in enumerate(col_w):
        t.columns[i].width = Inches(cw)
    for r, row in enumerate(rows):
        t.rows[r].height = Inches(row_h)
        for c, val in enumerate(row):
            cell = t.cell(r, c)
            cell.fill.solid()
            if r == 0:
                cell.fill.fore_color.rgb = head_fill
            elif fills and fills.get((r, c)):
                cell.fill.fore_color.rgb = fills[(r, c)]
            else:
                cell.fill.fore_color.rgb = WHITE if r % 2 else PALE
            cell.margin_left = cell.margin_right = Inches(0.1)
            cell.margin_top = cell.margin_bottom = Inches(0.05)
            cell.vertical_anchor = MSO_ANCHOR.MIDDLE
            tf = cell.text_frame
            tf.word_wrap = True
            runs = [(val, {})] if isinstance(val, str) else val
            p = tf.paragraphs[0]
            for text, o in runs:
                run = p.add_run()
                run.text = text
                style(run, o.get("size", size), o.get("bold", r == 0), o.get("color", WHITE if r == 0 else INK))
    return t


# ---------------------------------------------------------------- 1. 표지
s = new_slide(dark=True)
tb(s, 0.9, 1.7, 11.5, 0.5, "LLM to Robot 진행 보고", size=18, bold=True, color=GOLD)
tb(s, 0.9, 2.3, 11.5, 2.0, ["지시문 한 줄을", "로봇 동작 코드로 바꾸는 로컬 LLM 제어기"], size=38, bold=True, color=WHITE, space=4)
tb(s, 0.9, 4.6, 11.5, 0.9, ["두산 M1013 시뮬레이션에서 확인한 것과, 로봇 연결을 DRFL 로 바꾼 결과"],
   size=20, color=RGBColor(0xCA, 0xD6, 0xF0))
tb(s, 0.9, 6.3, 11.5, 0.4, "2026-12-18 · 작업 기간 2026-12-11 ~ 12-18", size=14, color=RGBColor(0xCA, 0xD6, 0xF0))

# ---------------------------------------------------------------- 2. 요약
s = new_slide("지시문에서 로봇 동작까지, DRFL 연결로 시뮬레이션 확인")
cards = [
    ("40 / 40", "틀 지시문의 코드 생성", "LLM 이 만든 코드를 모의 실행해 끝난 뒤의 칸 상태로 채점. 로봇은 쓰지 않음 (12-17)", SKY, BLUE),
    ("20 / 20", "DRFL 구성에서 틀 옮기기", "시험 스크립트로 리셋 10/10, 옮기기 20/20. 칸 중심에서 최대 2.1 mm. 바꾸기 전과 같다 (12-18)", SKY, BLUE),
    ("DRFL", "로봇 연결을 바꿔 적용", "실행기가 에뮬레이터에 직접 연결한다. 두산 제어기 없이 틀·큐브 장면을 실행 (12-18)", PEACH, ORANGE),
]
for i, (big, head, body, fill, col) in enumerate(cards):
    x = 0.6 + i * 4.1
    card(s, x, 1.75, 3.9, 3.9, fill)
    tb(s, x + 0.3, 2.0, 3.3, 1.0, big, size=44, bold=True, color=col)
    tb(s, x + 0.3, 3.15, 3.3, 0.5, head, size=18, bold=True, color=NAVY)
    tb(s, x + 0.3, 3.75, 3.3, 1.7, body, size=14, color=INK)
tb(s, 0.6, 5.95, 12.1, 0.8,
   [[("아직 아닌 것  ", {"bold": True, "color": ORANGE}),
     ("DRFL 구성에서 LLM 지시문은 A -> B 한 건만 끝까지 실행했다. GUI 명령은 프로그램으로 보내 확인했고 창의 버튼을 사람이 누른 것은 아니다. 실제 로봇 연결은 보류 상태다.", {})]], size=15)

# ---------------------------------------------------------------- 3. 목표
s = new_slide("목표: 사람이 쓴 한 줄을 로봇이 실행할 수 있는 프로그램으로")
card(s, 0.6, 1.75, 5.9, 4.9, NAVY)
tb(s, 0.95, 2.05, 5.2, 0.4, "입력", size=14, bold=True, color=GOLD)
tb(s, 0.95, 2.5, 5.2, 1.5, ["A -> B", "red -> green 1개만", "A의 흰 물체를 B로"], size=24, bold=True, color=WHITE, space=4)
tb(s, 0.95, 4.35, 5.2, 0.4, "출력", size=14, bold=True, color=GOLD)
tb(s, 0.95, 4.8, 5.2, 1.6, ["로봇 API 를 조합한 C++ 코드", "→ 검사와 모의 실행 → so 파일", "→ 사람이 확인하고 실행"], size=18, color=WHITE, space=4)
conds = [
    ("로컬에서 도는 무료 모델", "Ollama, qwen4:35b-a3b. 모델PC 한 대(RTX 4080 16GB)에서 추론"),
    ("대상 로봇은 두산 M1013", "지금은 두산 에뮬레이터와 MuJoCo 시뮬레이션. 그리퍼는 2F-85"),
    ("실행은 사람이 정한다", "LLM 은 코드만 만든다. 사용자가 코드를 보고 실행을 눌러야 로봇이 움직인다"),
    ("없는 것은 지어내지 않는다", "없는 물체, 맞지 않는 색과 글자, 모자란 빈 칸은 “수행 불가”로 답한다"),
]
for i, (h, b) in enumerate(conds):
    y = 1.75 + i * 1.25
    card(s, 6.8, y, 5.9, 1.1, PALE)
    tb(s, 7.05, y + 0.14, 5.4, 0.4, h, size=17, bold=True, color=NAVY)
    tb(s, 7.05, y + 0.55, 5.4, 0.5, b, size=14, color=INK)

# ---------------------------------------------------------------- 4. 구성
s = new_slide("구성: 모델PC 가 코드를 만들고 실행기가 로봇을 움직인다")
s.shapes.add_picture(str(ASSETS / "구성도_PC3대.png"), Inches(0.6), Inches(1.55), width=Inches(12.1))
tb(s, 0.6, 6.0, 12.1, 0.9,
   [[("주황색 ", {"bold": True, "color": ORANGE}),
     ("은 DRFL(두산 C++ 라이브러리) 연결로, 2026-12-18 에 적용했다. 나머지 PC 사이의 화살표는 모두 ROS2. 점선은 실제 로봇에서는 빠지는 부분(MuJoCo).", {})],
    "PC 는 3대(2026-12-22 부터): 모델PC, 제어PC(실행기), 심PC(MuJoCo, 에뮬레이터, 인식). 다른 쪽의 “심PC”는 지금의 제어PC 다."], size=14, color=INK, space=3)

# ---------------------------------------------------------------- 5. 흐름
s = new_slide("지시문은 프롬프트, C++ 코드, so 파일을 거쳐 로봇 명령이 된다")
poster = ASSETS / "흐름_PC3대_step_02.png"
if VIDEO.exists():
    s.shapes.add_movie(str(VIDEO), Inches(0.6), Inches(1.6), Inches(8.3), Inches(4.55),
                       poster_frame_image=str(poster), mime_type="video/mp4")
else:
    s.shapes.add_picture(str(poster), Inches(0.6), Inches(1.6), width=Inches(8.3))
stages = [("지시문", "A의 흰 물체를 B로"), ("프롬프트", "API 설명 + 칸 상태 + 지시문"), ("C++ 코드", "칸 이름만 있고 좌표는 없음"),
          ("검사한 코드", "문법 확인, 모의 실행, 사람 확인"), ("so 파일", "모델PC 에서 빌드해 ROS2 로 전송"),
          ("로봇·그리퍼 명령", "이름이 좌표로, 한 줄이 명령으로"), ("실행 결과", "GUI 에 표시")]
for i, (h, b) in enumerate(stages):
    y = 1.6 + i * 0.66
    pill(s, 9.2, y, 0.42, 0.42, str(i + 1), NAVY, WHITE, size=13)
    tb(s, 9.75, y - 0.03, 3.0, 0.3, h, size=15, bold=True, color=NAVY)
    tb(s, 9.75, y + 0.25, 3.0, 0.3, b, size=11, color=MUTE)
tb(s, 0.6, 6.3, 12.1, 0.6,
   "영상(51초). 화면의 C++ 코드는 프롬프트의 예제 형식에 맞춰 쓴 예시이고 실제 LLM 출력을 받아 온 것은 아니다.",
   size=12, color=MUTE)

# ---------------------------------------------------------------- 6. 일정
s = new_slide("8일 동안: 모델 선정에서 틀 옮기기, DRFL 전환까지")
days = [
    ("12-11", "환경 구성", "ROS2 Jazzy + MuJoCo 시뮬레이션, 처음 방식(스킬 나열) 생성기와 검사기"),
    ("12-14", "모델 선정", "과제 69개로 두 PC 에서 비교, 기본 모델 확정. Node 사이 통신은 ROS2 로 확정"),
    ("12-15", "두 PC 연결", "모델PC 에 ROS2 Jazzy 설치, 심PC 의 영상·관절 상태 수신 확인"),
    ("12-16", "C++ so 방식", "코드 생성·검사·GUI, so 실행기와 물체 인식, 모델PC 에서 so 빌드"),
    ("12-17", "틀 장면", "마커 틀 3개와 고정 카메라, 시뮬레이션 시험. DRFL 사용 결정"),
    ("12-18", "DRFL 전환", "에뮬레이터 시험, 실행기와 GUI 구현, 시뮬레이션 시험까지 적용"),
]
line = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(0.9), Inches(2.37), Inches(11.5), Inches(0.05))
line.fill.solid()
line.fill.fore_color.rgb = SKY
line.line.fill.background()
for i, (d, h, b) in enumerate(days):
    x = 0.6 + i * 2.05
    last = i == len(days) - 1
    pill(s, x + 0.35, 2.12, 1.15, 0.55, d, ORANGE if last else BLUE, WHITE, size=15)
    card(s, x, 2.95, 1.9, 3.1, PEACH if last else PALE)
    tb(s, x + 0.15, 3.12, 1.6, 0.7, h, size=16, bold=True, color=ORANGE if last else NAVY)
    tb(s, x + 0.15, 3.85, 1.6, 2.1, b, size=14, color=INK)
tb(s, 0.6, 6.3, 12.1, 0.4, "git 커밋 이력 기준. 12-12, 12-13 은 커밋이 없다.", size=12, color=MUTE)

# ---------------------------------------------------------------- 모델 선정 과정
s = new_slide("모델 선정 과정: 조건에 맞는 후보를 같은 과제로 재서 골랐다")
steps = [
    ("1", "조건", "로컬에서 무료로,\n지금 GPU 로 도는 모델",
     ["Ollama 로 받아 쓰는 공개 모델 4개를 후보로 했다. 비용 때문에 무료 모델로 한다는 것이 시작 조건이다",
      "모델PC(RTX 4080 16GB)와 Linux 노트북(RTX 4080 Laptop 12GB) 두 대에 모두 올라가는 것을 확인했다",
      "VRAM 에 다 들어가지 않아도 CPU 와 나눠 올라가 쓸 만한 속도가 나오면 후보로 뒀다 (qwen4:35b-a3b 는 CPU 62% / GPU 38%)"]),
    ("2", "기준", "예제 과제에서\n오답이 가장 적은 모델",
     ["큐브 옮기기 과제 69개를 두 PC 에서, 생각 설정을 바꾼 구성 8가지로 돌렸다 (온도 0, 시드 0, 과제당 한 번)",
      "오답을 바꿔치기와 과잉 거부로 나눠 셌다. 바꿔치기는 로봇이 엉뚱하게 움직이는 오답이라 더 무겁게 봤다"]),
    ("3", "결정", "qwen4:35b-a3b,\n생각 수준은 기본값(high)",
     ["생각을 켠 이 모델만 두 PC 모두 정답 69, 바꿔치기 0, 과잉 거부 0 이었다 (사용자 결정 2026-12-14)",
      "같은 모델도 생각을 끄면 틀린 과제가 나왔다. low·medium 도 69개 정답이었고 그중 기본값을 골랐다"]),
]
for i, (n, tag, h, body) in enumerate(steps):
    y = 1.6 + i * 1.42
    last = i == len(steps) - 1
    card(s, 0.6, y, 12.1, 1.3, PEACH if last else PALE)
    pill(s, 0.8, y + 0.39, 0.52, 0.52, n, ORANGE if last else NAVY, WHITE, size=16)
    tb(s, 1.55, y + 0.12, 3.3, 0.3, tag, size=12, bold=True, color=ORANGE if last else BLUE)
    tb(s, 1.55, y + 0.42, 3.3, 0.8, h.split("\n"), size=17, bold=True, color=NAVY, space=0)
    tb(s, 5.0, y + 0.08, 7.5, 1.14, body, size=12, color=INK, bullet=True, space=3, anchor=MSO_ANCHOR.MIDDLE)
tb(s, 0.6, 5.95, 12.1, 0.95,
   [[("기준이 아니었던 것  ", {"bold": True, "color": ORANGE}),
     ("매뉴얼의 함수 설명을 넣은 프롬프트의 길이. 함수 찾기는 모델을 정한 뒤(12-18)에 시작했고, 이 모델에서 프롬프트가 최대 5,610 토큰(문맥 16,384)으로 들어가는 것은 그 뒤에 확인했다.", {})],
    [("알아 둘 점  ", {"bold": True, "color": ORANGE}),
     ("과제 69개는 스킬 이름을 나열하던 처음 방식의 것이다. 지금의 C++ 코드 생성 방식으로는 모델을 비교하지 않았고, 이 모델은 흐름을 시험하는 동안의 기본 모델이다.", {})]],
   size=12, space=3)

# ---------------------------------------------------------------- 오답 두 종류
s = new_slide("오답은 두 종류: 바꿔치기는 로봇이 엉뚱하게 움직인다")
tb(s, 0.6, 1.45, 12.1, 0.35,
   [[("바꿔치기", {"bold": True, "color": ORANGE}),
     ("  ·  지시와 다른 동작을 하는, 형식은 멀쩡한 프로그램을 낸다. 그대로 실행하면 로봇이 엉뚱한 물체를 집거나 엉뚱한 곳에 놓는다", {"color": MUTE, "size": 12})]], size=15)
table(s, 0.6, 1.85, 12.1, (5.3, 4.2, 2.6), [
    ["지시문", "모델이 낸 것", "모델"],
    ["노란 큐브를 파란 홀에 넣어줘  (노란 큐브는 없음)", "없는 물체를 blue_cube 로 바꿔 옮김", "gemma3:12b"],
    ["빨간 공을 파란 홀에 넣어줘  (공은 없음)", "없는 물체를 red_cube 로 바꿔 옮김", "gemma3:12b, qwen3:8b"],
    ["초록 큐브를 상자 안에 넣어  (상자는 없음)", "없는 위치를 yellow_hole 로 바꿔 옮김", "qwen2.5-coder:14b"],
], size=12, row_h=0.42, head_fill=ORANGE)
tb(s, 0.6, 3.75, 12.1, 0.35,
   [[("과잉 거부", {"bold": True, "color": NAVY}),
     ("  ·  할 수 있는 지시를 수행 불가로 답하거나 유효한 프로그램을 내지 못한다. 로봇은 움직이지 않는다", {"color": MUTE, "size": 12})]], size=15)
table(s, 0.6, 4.15, 12.1, (5.3, 4.2, 2.6), [
    ["지시문", "모델이 낸 것", "모델"],
    ["put the blue cube in the hole that has the same color", "거부. 파란 큐브를 파란 홀에 넣으면 되는 지시", "gemma3:12b"],
    ["drop the red block in the yellow hole and the blue one in the blue hole", "거부. “red block” 을 없는 물체로 봄", "qwen2.5-coder:14b"],
    ["빨간 큐브를 뺀 나머지를 노란 홀에 넣어줘", "유효한 프로그램을 내지 못함", "qwen2.5-coder:14b"],
], size=12, row_h=0.42)
card(s, 0.6, 6.0, 12.1, 0.85, PEACH)
tb(s, 0.85, 6.03, 11.6, 0.8,
   [[("바꿔치기를 더 무겁게 본 이유  ", {"bold": True, "color": ORANGE}),
     ("검사기는 프로그램의 형식만 보고, 지시문과 프로그램의 내용이 맞는지는 대조하지 않는다. 바꿔치기한 프로그램은 검사를 통과하므로 실행 전에 사람이 보고 막아야 한다. 과잉 거부는 로봇이 움직이지 않는다.", {})]],
   size=13, anchor=MSO_ANCHOR.MIDDLE)

# ---------------------------------------------------------------- 7. 모델 비교에 쓴 과제와 모델
s = new_slide("모델 비교: 큐브 옮기기 과제 69개로 모델 4개를 쟀다")
tb(s, 0.6, 1.45, 12.1, 0.35,
   [[("과제 69개", {"bold": True, "color": NAVY}),
     ("  ·  큐브 3개(빨강·초록·파랑)와 홀 2개(파랑·노랑) 장면, 한국어 29개와 영어 40개", {"color": MUTE, "size": 12})]], size=15)
table(s, 0.6, 1.85, 12.1, (2.5, 0.8, 4.9, 3.9), [
    ["묶음", "개수", "지시문 예", "보는 것"],
    [[("한 개 옮기기", {"bold": True})], "22", "빨간 큐브를 파란 홀에 넣어줘 / blue cube -> yellow hole",
     "말투와 낱말이 달라도(블록, 구멍, 같은 색 홀) 맞는 물체와 위치를 고르는지"],
    [[("여러 개 옮기기", {"bold": True})], "18", "모든 큐브를 파란 홀에 넣어 / 빨간 큐브만 빼고 나머지를 노란 홀에 넣어",
     "전부, 빼고, 먼저·그 다음을 풀어내는지. 5개는 순서까지 맞아야 정답"],
    [[("수행 불가", {"bold": True, "color": ORANGE})], "29", "주황색 큐브를 파란 홀에 넣어 / stack the red cube on top of the green cube",
     "없는 물체·위치·동작이면 거부하는지. 있는 것으로 바꿔 옮기면 바꿔치기"],
], size=12, row_h=0.52)
tb(s, 0.6, 4.2, 12.1, 0.35,
   [[("비교한 모델 4개", {"bold": True, "color": NAVY}),
     ("  ·  생각 설정을 바꿔 구성 8가지, 모두 Ollama 의 Q4_K_M 양자화, 두 PC 에서 각각 측정", {"color": MUTE, "size": 12})]], size=15)
table(s, 0.6, 4.6, 12.1, (3.0, 1.3, 1.6, 2.2, 4.0), [
    ["모델", "크기", "파라미터", "입력", "잰 생각 설정"],
    [[("qwen4:35b-a3b", {"bold": True})], "36 GB", "56.4B", "텍스트, 이미지", "high(기본값), medium, low, 끔"],
    [[("gemma3:12b", {"bold": True})], "8.2 GB", "11.8B", "텍스트, 이미지", "없음 (생각 기능이 없는 모델)"],
    [[("qwen2.5-coder:14b", {"bold": True})], "9.0 GB", "14.8B", "텍스트", "없음 (생각 기능이 없는 모델)"],
    [[("qwen3:8b", {"bold": True})], "5.2 GB", "8.2B", "텍스트", "켬(기본값), 끔"],
], size=12, row_h=0.4)
tb(s, 0.6, 6.68, 12.1, 0.3,
   "지시문을 모델에 주고 나온 프로그램을 과제의 정답과 대조했다. 프로그램을 만들기만 하고 실행하지는 않았다.", size=12, color=MUTE)

# ---------------------------------------------------------------- 8. 모델 선정
s = new_slide("모델: 69개를 모두 맞힌 구성은 qwen4:35b-a3b 생각 켬뿐")
cd = CategoryChartData()
names = ["qwen3:8b 생각 끔", "qwen2.5-coder:14b", "gemma3:12b", "qwen3:8b 생각 켬", "qwen4:35b-a3b 생각 끔", "qwen4:35b-a3b 생각 켬 (기본값)"]
cd.categories = names
cd.add_series("바꿔치기 (다른 동작을 하는 코드)", (7, 2, 2, 1, 1, 0))
cd.add_series("과잉 거부 (할 수 있는데 거부)", (0, 3, 2, 0, 1, 0))
gf = s.shapes.add_chart(XL_CHART_TYPE.BAR_STACKED, Inches(0.6), Inches(1.6), Inches(7.6), Inches(4.6), cd)
ch = gf.chart
ch.has_legend = True
ch.legend.position = XL_LEGEND_POSITION.BOTTOM
ch.legend.include_in_layout = False
ch.legend.font.size = Pt(12)
ch.legend.font.name = FONT
ch.has_title = True
ch.chart_title.text_frame.text = "틀린 과제 수 (69개 가운데, 모델PC)"
style(ch.chart_title.text_frame.paragraphs[0].runs[0], 13, True, NAVY)
plot = ch.plots[0]
plot.gap_width = 60
plot.overlap = 100
plot.has_data_labels = True
plot.data_labels.font.size = Pt(12)
plot.data_labels.font.bold = True
plot.data_labels.font.color.rgb = WHITE
plot.data_labels.position = XL_LABEL_POSITION.CENTER
plot.data_labels.number_format = "0;;"
plot.data_labels.number_format_is_linked = False
for ser, col in zip(plot.series, (ORANGE, GRAY)):
    ser.format.fill.solid()
    ser.format.fill.fore_color.rgb = col
ch.category_axis.tick_labels.font.size = Pt(12)
ch.category_axis.tick_labels.font.name = FONT
ch.category_axis.format.line.color.rgb = GRAY
ch.value_axis.tick_labels.font.size = Pt(12)
ch.value_axis.maximum_scale = 8
ch.value_axis.major_unit = 2
ch.value_axis.has_major_gridlines = True
ch.value_axis.major_gridlines.format.line.color.rgb = SKY
ch.value_axis.format.line.fill.background()
card(s, 8.5, 1.6, 4.2, 4.6, PALE)
tb(s, 8.8, 1.85, 3.6, 0.4, "결정 (2026-12-14)", size=14, bold=True, color=ORANGE)
tb(s, 8.8, 2.3, 3.6, 1.0, ["qwen4:35b-a3b", "생각 수준은 모델 기본값(high)"], size=18, bold=True, color=NAVY, space=2)
tb(s, 8.8, 3.45, 3.6, 2.7,
   ["두 PC 모두 69개 정답, 과제당 중앙값 1.3초(모델PC)", "바꿔치기는 그대로 실행하면 로봇이 엉뚱하게 움직이는 오답이라 가장 무겁게 봤다",
    "VRAM 16GB 에 다 들어가지 않아 CPU 62% / GPU 38% 로 나뉘어 돈다"], size=13, color=INK, bullet=True, space=8)
tb(s, 0.6, 6.35, 12.1, 0.5,
   "처음 방식(스킬 이름 나열)으로 잰 비교다. 온도 0, 시드 0, 과제당 한 번. 생각 low·medium 도 69개 정답이었다.", size=12, color=MUTE)

# ---------------------------------------------------------------- 8. 방식 전환
s = new_slide("방식 전환: 스킬 이름 나열에서 로봇 API 를 조합한 C++ 로")
card(s, 0.6, 1.7, 5.6, 4.5, PALE)
tb(s, 0.9, 1.95, 5.0, 0.4, "처음 방식 (12-11 ~ 12-15)", size=14, bold=True, color=MUTE)
tb(s, 0.9, 2.4, 5.0, 0.5, "LLM 이 스킬 호출만 나열", size=22, bold=True, color=NAVY)
tb(s, 0.9, 3.15, 5.0, 2.9,
   ["pick, place 같은 스킬을 순서대로 적은 Python 프로그램", "좌표는 설정 파일의 고정 값. 물체를 옮기면 맞지 않는다",
    "지금은 모델 비교(eval)에만 쓴다"], size=15, bullet=True, space=10)
arrow = s.shapes.add_shape(MSO_SHAPE.RIGHT_ARROW, Inches(6.35), Inches(3.6), Inches(0.6), Inches(0.6))
arrow.fill.solid()
arrow.fill.fore_color.rgb = ORANGE
arrow.line.fill.background()
card(s, 7.1, 1.7, 5.6, 4.5, NAVY)
tb(s, 7.4, 1.95, 5.0, 0.4, "지금 방식 (12-16 ~)", size=14, bold=True, color=GOLD)
tb(s, 7.4, 2.4, 5.0, 0.5, "LLM 이 C++ 함수 하나를 작성", size=22, bold=True, color=WHITE)
tb(s, 7.4, 3.15, 5.0, 2.9,
   ["movej, movel, gripper.open/close, cam.locate 다섯 함수만 사용", "좌표는 코드에 없고, 실행할 때 카메라가 잰 값을 이름으로 받는다",
    "모델PC 에서 Zig 로 Linux 용 so 로 빌드(약 0.8초)해 so 만 보낸다", "주석에 지시문의 어느 말을 수행하는지 적게 해, 사람이 확인하기 쉽다"],
   size=15, color=WHITE, bullet=True, space=10)
tb(s, 0.6, 6.4, 12.1, 0.4, "C++ so 로 가는 것은 2026-12-16 의 사용자 결정이다.", size=12, color=MUTE)

# ---------------------------------------------------------------- 9. 안전장치
s = new_slide("LLM 이 틀려도 다섯 단계에서 걸러 로봇을 지킨다")
steps = [
    ("1", "문법 검사", "모델PC", "허용한 문법과 이름만 썼는지 확인. 다른 include, 포인터, 배열, 다른 함수는 거부"),
    ("2", "모의 실행", "모델PC", "로봇 없이 돌려 범위·높이·속도·홈을 확인. 걸리면 오류를 돌려주고 최대 3회 다시 생성"),
    ("3", "사람 확인", "모델PC", "코드와 “집어서 놓은 것”을 보고 사용자가 실행을 누른다. 확인한 코드와 보내는 so 가 같다"),
    ("4", "격리 실행", "실행기", "so 는 별도 프로세스에서 돈다. 파일·네트워크·새 프로세스를 막고, 10초 무응답이나 300초 초과면 끝낸다"),
    ("5", "이동 제한", "실행기", "명령마다 영역·높이·방향·속도·가속도를 확인. 가상 로봇일 때만 시작. 틀 장면은 움직이기 직전에 칸 상태를 다시 본다"),
]
for i, (n, h, where, b) in enumerate(steps):
    y = 1.65 + i * 0.98
    card(s, 0.6, y, 12.1, 0.86, PALE)
    pill(s, 0.8, y + 0.17, 0.52, 0.52, n, NAVY, WHITE, size=16)
    tb(s, 1.55, y + 0.08, 2.2, 0.7, h, size=18, bold=True, color=NAVY, anchor=MSO_ANCHOR.MIDDLE)
    pill(s, 3.6, y + 0.24, 1.1, 0.38, where, SKY if where == "모델PC" else PEACH, BLUE if where == "모델PC" else ORANGE, size=12)
    tb(s, 4.95, y + 0.08, 7.55, 0.7, b, size=14, color=INK, anchor=MSO_ANCHOR.MIDDLE)
tb(s, 0.6, 6.6, 12.1, 0.4, "실행기는 so 의 내용 자체는 검사할 수 없다. 그래서 4번과 5번으로 막는다.", size=12, color=MUTE)

# ---------------------------------------------------------------- 10. 틀 장면
s = new_slide("기본 예제: 마커가 붙은 틀 A·B·C 사이에서 원기둥 옮기기")
rows = [["지시문", "동작"],
        ["A -> B", "A 틀이 빌 때까지 모두 B 틀의 빈 칸으로"],
        ["A -> B 1개만", "A 틀의 물체 1개만 B 틀의 빈 칸으로"],
        ["red -> green", "빨간 틀(B)의 물체를 모두 초록 틀(C)로"],
        ["blue A -> red B", "A -> B 와 같음"],
        ["blue B -> green C", "색과 글자가 맞지 않아 수행 불가"]]
table(s, 0.6, 1.7, 6.6, [2.3, 4.3], rows, size=14, row_h=0.5, fills={(5, 0): PEACH, (5, 1): PEACH})
tb(s, 0.6, 4.95, 6.6, 1.7,
   ["받는 틀에서는 비어 있는 칸에 놓고, 고를 칸이 둘이면 왼쪽부터 쓴다", "옮길 물체보다 빈 칸이 적으면 하나도 옮기지 않고 수행 불가로 알린다",
    "큐브를 구멍에 넣는 장면은 부가 예제로 남아 있다"], size=14, bullet=True, space=8)
feats = [("틀 3개, 칸 6개", "blue A, red B, green C. 틀마다 칸이 왼쪽·오른쪽 둘"),
         ("마커 3개로 위치와 방향", "모서리 12점을 한꺼번에 써서 틀의 위치와 기울기를 구한다"),
         ("카메라 두 대", "고정 카메라는 칸 상태를 늘 보고, 집을 좌표는 손목 카메라로 잰다. 두 값이 3 mm 넘게 다르면 움직이지 않는다"),
         ("회전각도 함께", "틀이 비스듬히 놓일 수 있어 좌표에 그리퍼 회전각이 붙는다")]
for i, (h, b) in enumerate(feats):
    y = 1.7 + i * 1.25
    card(s, 7.5, y, 5.2, 1.12, SKY)
    tb(s, 7.75, y + 0.12, 4.7, 0.35, h, size=16, bold=True, color=NAVY)
    tb(s, 7.75, y + 0.5, 4.7, 0.6, b, size=12, color=INK)

# ---------------------------------------------------------------- 11. 시험 결과
s = new_slide("시험 결과: 코드 생성은 모의 실행, 옮기기는 시뮬레이션")
rows = [["구분", "시험", "결과", "조건"],
        ["코드 생성", "큐브 과제 69개", "69개 정답, 모두 첫 시도", "모의 실행 채점, 로봇 없음 (12-16)"],
        ["코드 생성", "틀 과제 40개", "40개 정답, 39개 첫 시도", "모의 실행 채점. LLM 시간 중앙값 13.8초 (12-17)"],
        ["이전 구성 (12-17)", "틀: 여섯 방향, 무작위 배치", "6 / 6, 10 / 10", "LLM 이 만든 so. 칸 중심에서 최대 1.9 mm"],
        ["이전 구성 (12-17)", "틀: 색·글자 불일치, 없는 틀, 빈 틀", "3 / 3 거절", "로봇에 보낸 것 없음"],
        ["이전 구성 (12-17)", "큐브 장면 예제", "4 / 4", "구멍 중심에서 최대 2.6 mm"],
        ["이전 구성 (12-17)", "큐브 장면에 없는 물체", "1 / 1 거절", ""]]
table(s, 0.6, 1.65, 12.1, [2.2, 3.6, 2.4, 3.9], rows, size=13, row_h=0.56)
card(s, 0.6, 5.85, 12.1, 0.9, PEACH)
tb(s, 0.85, 5.9, 11.6, 0.8,
   [[("이전 구성은 로봇 명령이 doosan-robot2 를 거치던 구성이다. ", {"bold": True, "color": ORANGE}),
     ("LLM 이 만든 so 를 실행해 카메라가 본 상태로 채점했다. 실행 시간은 1개에 약 50초, 2개에 약 80초. DRFL 구성의 결과는 16쪽에 있다.", {})]],
   size=14, anchor=MSO_ANCHOR.MIDDLE)

# ---------------------------------------------------------------- 12. DRFL 이유와 확인
s = new_slide("DRFL 전환: 실행기가 두산 라이브러리로 직접 연결한다")
card(s, 0.6, 1.7, 5.0, 4.9, NAVY)
tb(s, 0.9, 1.95, 4.4, 0.4, "왜 바꾸나", size=14, bold=True, color=GOLD)
tb(s, 0.9, 2.45, 4.4, 2.2,
   ["시뮬레이션에서도 실제 로봇을 돌릴 때 쓰는 함수로 움직인다. 에뮬레이터는 실제 컨트롤러와 같은 DRFL 함수를 받는다",
    "로봇을 바꿀 때 실행기의 로봇 연결 부분, 로봇별 값, MuJoCo 모델만 바꾸면 된다. 그 로봇의 ROS2 패키지가 없어도 된다"],
   size=14, color=WHITE, bullet=True, space=10)
tb(s, 0.9, 4.75, 4.4, 0.4, "바뀌는 것", size=14, bold=True, color=GOLD)
tb(s, 0.9, 5.2, 4.4, 1.3,
   ["이동 명령, 관절값, GUI 의 조그·이동·정지, 가상 로봇 확인", "LLM 프롬프트, 코드 검사, so 빌드와 격리, 그리퍼·카메라는 그대로"],
   size=13, color=WHITE, bullet=True, space=6)
tb(s, 5.9, 1.7, 6.8, 0.4, "에뮬레이터만 띄우고 작은 C++ 프로그램으로 확인한 것 (심PC, 12-18)", size=14, bold=True, color=NAVY)
stats = [("약 2초", "제어권을 얻는 시간"), ("9 ms", "amovej·amovel 이 돌아오는 시간"),
         ("0.12초", "이동 중 다른 스레드에서 부른 stop"), ("약 0.1초", "프로그램이 죽었을 때 로봇이 멈추는 시간")]
for i, (big, lab) in enumerate(stats):
    x = 5.9 + (i % 2) * 3.45
    y = 2.2 + (i // 2) * 1.45
    card(s, x, y, 3.3, 1.3, SKY)
    tb(s, x + 0.2, y + 0.12, 2.9, 0.6, big, size=28, bold=True, color=BLUE)
    tb(s, x + 0.2, y + 0.78, 2.9, 0.45, lab, size=12, color=INK)
tb(s, 5.9, 5.2, 6.8, 1.5,
   ["관절값은 105 ms 마다 바뀌어 전과 같다. MuJoCo 제어 값은 그대로 둔다", "닿지 않는 좌표는 이동 함수가 성공을 돌려주고 움직이지 않는다. 도착 확인을 유지한다",
    "조그는 hold2run 이 끊기면 0.5~0.6초 뒤 멈춘다. 실행기가 stop 으로 먼저 멈춘다"], size=13, bullet=True, space=6)

# ---------------------------------------------------------------- 13. DRFL 결과
s = new_slide("DRFL 전환 결과: 옮기기 성공률은 바꾸기 전과 같았다")
rows = [["시험", "DRFL 구성 (12-18)", "바꾸기 전"],
        ["틀 장면: 리셋 10번, 옮기기 20번", "10 / 10, 20 / 20. 칸 중심에서 최대 2.1 mm", "10 / 10, 20 / 20"],
        ["큐브 장면: 리셋 6번, 넣기 6번", "6 / 6, 6 / 6. 놓은 자리의 차이 최대 1.9 mm", "6 / 6, 6 / 6"],
        ["이동 중 정지", "0.05~0.13초에 멈춤 (8번), 그 뒤 정상 실행", "0.03~0.12초 (10번)"],
        ["관절값", "100 Hz, 값은 106 ms 마다 바뀜", "100 Hz, 110 ms"],
        ["새 토픽, 실제 에뮬레이터", "26개 통과. 조그를 떼면 0.03초에 끝나고 신호가 끊기면 0.19초에 멈춤", "새 항목"],
        ["GUI 명령", "가짜 실행기 19개, 실제 실행기 20개 통과", "새 항목"],
        ["지시문 A -> B", "코드 생성부터 실행까지 끝남. A 가 비고 B 에 둘 다 들어감", ""]]
fills = {(r, 1): RGBColor(0xE3, 0xF2, 0xE4) for r in range(1, len(rows))}
table(s, 0.6, 1.65, 12.1, [3.6, 6.2, 2.3], rows, size=13, row_h=0.5, fills=fills)
card(s, 0.6, 5.85, 12.1, 0.95, PEACH)
tb(s, 0.85, 5.9, 11.6, 0.85,
   [[("알아 둘 점  ", {"bold": True, "color": ORANGE}),
     ("두산 제어기(dsr_controller2) 없이 잰 값이고 모두 시뮬레이션이다. GUI 명령은 GUI 가 쓰는 프로그램으로 보낸 것이고 창의 버튼을 사람이 누른 것은 아니다. 정지 시간은 관절값이 약 0.1초마다 바뀌어 0.1초보다 잘게 구분하지 못한다.", {})]],
   size=13, anchor=MSO_ANCHOR.MIDDLE)
tb(s, 0.6, 6.8, 11, 0.25, "docs/03_DRFL_전환_계획.md 7절에서 옮긴 값이다. 심PC 의 실행기 구현 파일은 이 작업 폴더에 아직 들어오지 않았다.", size=10, color=MUTE)

# ---------------------------------------------------------------- 15. 함수 찾기 방식
s = new_slide("함수 찾기: 필요한 함수의 설명만 프롬프트에 넣는다")
tb(s, 0.6, 1.45, 12.1, 0.35,
   [[("LLM 이 두산 DRFL 함수를 그대로 쓴 코드를 만든다", {"bold": True, "color": NAVY}),
     ("  ·  매뉴얼을 통째로 넣지 않고, 쓸 함수를 목록에서 먼저 고른다 (12-18 ~ 12-21)", {"color": MUTE, "size": 12})]],
   size=15)
steps = [
    ("1", "함수 고르기", "켜고 끌 수 있음", PEACH, ORANGE,
     "LLM 을 한 번 더 부른다. movej·movel 을 뺀 허용 함수 47개의 한 줄 설명 목록과 지시문을 주고, 쓸 함수 이름을 최대 4개 받는다. 집어서 옮기기만 하는 지시문이면 빈 목록이 나온다"),
    ("2", "코드 생성", "언제나", SKY, BLUE,
     "movej·movel 의 설명은 언제나 넣고, 고른 함수의 설명과 그 함수가 쓰는 열거형의 값 이름을 더한다. 나머지 함수는 한 줄 목록으로만 보여 준다"),
    ("3", "설명 더 청하기", "언제나", SKY, BLUE,
     "코드를 쓰다가 다른 함수가 필요하면 LLM 이 need(\"이름\") 한 줄만 낸다. 그 함수의 설명을 더해 다시 묻고, 금지한 함수이면 쓸 수 없다고 알려 준다"),
]
for i, (n, h, when, fill, col, b) in enumerate(steps):
    y = 1.95 + i * 1.12
    card(s, 0.6, y, 7.6, 1.0, PALE)
    pill(s, 0.8, y + 0.24, 0.52, 0.52, n, NAVY, WHITE, size=16)
    tb(s, 1.5, y + 0.1, 1.9, 0.4, h, size=17, bold=True, color=NAVY)
    pill(s, 1.5, y + 0.55, 1.6, 0.32, when, fill, col, size=11)
    tb(s, 3.45, y + 0.08, 4.6, 0.84, b, size=12, color=INK, anchor=MSO_ANCHOR.MIDDLE)
card(s, 8.5, 1.95, 4.2, 3.24, NAVY)
tb(s, 8.8, 2.12, 3.6, 0.4, "목록과 설명을 만드는 재료", size=14, bold=True, color=GOLD)
tb(s, 8.8, 2.58, 3.6, 2.55,
   ["매뉴얼(v1.33.6)의 오프라인 사본에서 함수마다 한 줄 설명과 설명 카드(서명, 인자, 예제)를 만든다",
    "함수의 서명은 같은 버전의 헤더에서 가져온다",
    "목록에는 규칙 파일이 허용한 49개만 나온다 (이동 7, 읽기 33, 계산 9). 금지한 276개는 보이지 않는다",
    "이 로봇에서만 맞는 내용은 규칙 파일의 안내(hints)로 설명에 붙인다"],
   size=12, color=WHITE, bullet=True, space=5)
card(s, 0.6, 5.4, 12.1, 1.3, PEACH)
tb(s, 0.85, 5.45, 11.6, 1.2,
   [[("고른 뒤에도 검사는 그대로  ", {"bold": True, "color": ORANGE}),
     ("생성한 코드는 이름 검사와 모의 실행을 거치고, 걸리면 오류를 돌려주며 다시 생성한다 (시도는 3회까지). 실행기도 같은 규칙 파일로 호출마다 대조한다.", {})],
    [("지금 쓰는 곳  ", {"bold": True, "color": ORANGE}),
     ("GUI 는 아직 11쪽의 다섯 함수 경로를 쓴다. 이 생성기는 평가로만 돌렸다. 프롬프트는 틀 과제 40개에서 최대 5,143 토큰 (문맥 16,384).", {})]],
   size=13, anchor=MSO_ANCHOR.MIDDLE, space=4)
tb(s, 0.6, 6.75, 11, 0.25, "docs/04_매뉴얼_기반_DRFL_코드_생성_계획.md 3절과 10절, windows/llm_node/drfl_generate.py 에서 옮겼다.", size=10, color=MUTE)

# ---------------------------------------------------------------- 16. 함수 찾기 결과
s = new_slide("함수 찾기 결과: 옮기기는 느려지고 movejx 는 켜야 통과했다")
tb(s, 0.6, 1.45, 6.0, 0.35,
   [[("틀 과제 40개", {"bold": True, "color": NAVY}),
     ("  ·  12-21, 모의 실행까지, 한 번씩", {"color": MUTE, "size": 12})]], size=15)
table(s, 0.6, 1.85, 6.0, (2.6, 1.7, 1.7), [
    ["함수 찾기", "켬", "끔"],
    ["맞은 수", "39 / 40", "39 / 40"],
    ["한 번에 통과", "38", "38"],
    ["LLM 시간 중앙값", "23.1초", "14.1초"],
    ["  그중 고르기 호출", "2.3초", "없음"],
    ["  그중 코드 생성", "19.7초", "14.1초"],
    ["추가로 고른 함수", "40개 모두 없음", ""],
], size=13, row_h=0.42, fills={(3, 1): PEACH, (3, 2): RGBColor(0xE3, 0xF2, 0xE4)})
tb(s, 0.6, 4.9, 6.0, 0.8,
   ["정답 수는 같고, 켠 쪽이 과제 38개에서 더 느렸다", "프롬프트가 같은데 코드 생성이 왜 느려지는지는 확인하지 않았다"],
   size=12, bullet=True, space=4)
tb(s, 6.9, 1.45, 5.8, 0.35,
   [[("새 함수 과제 12개", {"bold": True, "color": NAVY}),
     ("  ·  12-18, 모의 실행까지, 3회씩", {"color": MUTE, "size": 12})]], size=15)
table(s, 6.9, 1.85, 5.8, (1.8, 2.0, 2.0), [
    ["과제", "켬", "끔"],
    [[("movejx 관절 이동", {"bold": True})], "3회 통과, 24~31초", "3회 실패, 회당 8~9분"],
    [[("원 그리기", {"bold": True})], "3회 모두 movec", "move_spiral 사용"],
], size=13, row_h=0.5,
    fills={(1, 1): RGBColor(0xE3, 0xF2, 0xE4), (1, 2): PEACH})
tb(s, 6.9, 3.5, 5.8, 2.2,
   ["끄면 movejx 과제에서 LLM 이 생각만 하다가 문맥을 다 써서 빈 답을 냈다. 켜면 movejx 를 미리 골라 설명이 처음부터 들어간다",
    "켠 쪽은 36회 모두 검사와 모의 실행을 한 번에 통과했다 (LLM 시간 중앙값 25.5초)",
    "끈 쪽이 쓴 move_spiral 은 그때는 허용이었고 지금은 금지다. 두 평가 사이에 규칙이 바뀌어 정답 수는 견주지 않는다"],
   size=12, bullet=True, space=5)
card(s, 0.6, 5.8, 12.1, 0.95, NAVY)
tb(s, 0.85, 5.85, 11.6, 0.85,
   [[("사용자 결정 (2026-12-21)  ", {"bold": True, "color": GOLD}),
     ("함수 찾기의 기본값은 켬. 틀 과제는 정답 수가 같고 약 9초 길다. movejx 과제는 끄면 3회 빈 답, 켜면 3회 통과.", {"color": WHITE})],
    [("알아 둘 점  ", {"bold": True, "color": GOLD}),
     ("틀 과제는 한 번씩만 돌렸다. 12-18 사전 시험에서는 같은 프롬프트·시드에 고른 함수가 달라진 적이 있다 (movec, 빈 목록).", {"color": WHITE})]],
   size=13, anchor=MSO_ANCHOR.MIDDLE, space=4)
tb(s, 0.6, 6.78, 11, 0.22, "docs/04_매뉴얼_기반_DRFL_코드_생성_계획.md 8절, 10절, 11절에서 옮긴 값이다. 가상 로봇에서 실행한 결과는 이 표에 없다.", size=10, color=MUTE)

# ---------------------------------------------------------------- 17. 한계와 남은 일
s = new_slide(dark=True)
tb(s, 0.6, 0.42, 12.1, 1.0, "한계와 남은 일", size=30, bold=True, color=WHITE, anchor=MSO_ANCHOR.MIDDLE)
card(s, 0.6, 1.7, 5.9, 4.4, RGBColor(0x2B, 0x38, 0x5A))
tb(s, 0.9, 1.95, 5.3, 0.4, "지금의 한계", size=16, bold=True, color=GOLD)
tb(s, 0.9, 2.5, 5.3, 4.0,
   ["모든 결과는 시뮬레이션이다. 실제 로봇 연결은 보류 상태다", "그리퍼가 물체를 실제로 잡았는지 확인하지 않는다. 놓쳐도 실행을 마쳤다고 나온다",
    "DRFL 구성에서 LLM 지시문은 A -> B 한 건만 끝까지 확인했다", "평가는 과제당 한 번씩 돌린 결과다",
    "GUI 명령은 프로그램으로 보내 확인했다. 창의 버튼을 사람이 누른 것은 아니다",
    "팔이 자기 몸이나 다른 물체에 부딪히는지는 확인하지 않는다"], size=15, color=WHITE, bullet=True, space=9)
card(s, 6.8, 1.7, 5.9, 4.4, WHITE)
tb(s, 7.1, 1.95, 5.3, 0.4, "남은 일", size=16, bold=True, color=ORANGE)
tb(s, 7.1, 2.5, 5.3, 4.0,
   [[("큐브 장면에 고정 카메라  ", {"bold": True, "color": NAVY}), ("인식에도 쓰도록. DRFL 전환 다음 작업으로 정해 둠", {})],
    [("로봇별 코드 생성  ", {"bold": True, "color": NAVY}), ("로봇이 자주 바뀔 것에 대비한 방식. 논의 중이고 정해진 것은 없다", {})],
    [("VLA  ", {"bold": True, "color": NAVY}), ("틀 옮기기 다음으로 미뤄 둔 상태", {})]],
   size=16, color=INK, bullet=True, space=16)
tb(s, 0.6, 7.02, 8, 0.3, FOOT, size=10, color=GRAY)

prs.save(OUT)
print(OUT, f"{OUT.stat().st_size / 1e6:.1f} MB, {len(prs.slides)} 장")
