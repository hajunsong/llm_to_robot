"""두산 API 매뉴얼의 오프라인 사본에서 허용한 함수의 설명을 뽑는다. drfl_generate.py 가 쓴다.

- 한 줄 설명: 함수 찾기 목록에 넣는다.
- 설명 카드: 코드 프롬프트에 넣는다. 서명은 매뉴얼이 아니라 헤더(DRCF_VERSION 3)에서 가져온다.
  매뉴얼의 정의 절에는 버전 2 에만 있는 인자가 섞여 있어 그대로 쓰면 빌드되지 않는다.

매뉴얼 사본은 reference/doosan_api_manual_GL013306/html 에 있다 (만드는 법은 그 폴더의 build_manual.py).

사용: python drfl_manual.py [함수 이름 ...]   카드를 출력한다. 이름이 없으면 한 줄 설명 전체
"""
import functools
import html.parser
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "motion"))

import drfl_header  # noqa: E402
import drfl_dry_run  # noqa: E402

MANUAL = HERE.parents[1] / "reference" / "doosan_api_manual_GL013306" / "html"
MODES = ("auto", "common", "manual")  # 같은 함수가 여러 곳에 나오면 이 순서로 고른다
EXAMPLE_LIMIT = 700                   # 예제 코드로 카드에 넣는 글자 수
SKIP = ("img", "br", "hr", "input", "meta", "link")


class _Page(html.parser.HTMLParser):
    """본문을 (종류, 내용) 목록으로: h(제목), p(문단), row(표의 한 줄, 칸 목록), pre(코드)"""

    def __init__(self):
        super().__init__()
        self.depth, self.blocks, self.buf, self.cells, self.pre = 0, [], [], None, False

    def _flush(self, kind="p"):
        text = "".join(self.buf)
        text = text.strip("\n") if kind == "pre" else " ".join(text.split())
        text = re.sub(r"[-]", "", text)  # 제목 옆의 링크 기호
        self.buf = []
        if text and self.cells is None:
            self.blocks.append((kind, text))
        return text

    def handle_starttag(self, tag, attrs):
        if not self.depth:
            self.depth = dict(attrs).get("itemprop") == "articleBody"
            return
        self.depth += tag not in SKIP
        if tag in ("h1", "h2", "h3", "p", "li", "pre", "tr", "dt", "dd") and self.cells is None:
            self._flush()
        if tag == "pre":
            self.pre = True
        elif tag == "tr":
            self.cells = []
        elif tag in ("td", "th"):
            self.buf = []

    def handle_endtag(self, tag):
        if not self.depth or tag in SKIP:
            return
        self.depth -= 1
        if tag in ("td", "th") and self.cells is not None:
            self.cells.append(self._flush())
        elif tag == "tr" and self.cells is not None:
            row, self.cells = self.cells, None
            if any(row):
                self.blocks.append(("row", row))
        elif tag in ("h1", "h2", "h3"):
            self._flush("h")
        elif tag == "pre":
            self._flush("pre")
            self.pre = False
        elif tag in ("p", "li", "dt", "dd") and self.cells is None:
            self._flush()

    def handle_data(self, data):
        if self.depth:
            self.buf.append(data if self.pre else data.replace("\n", " "))


def page(name: str):
    """그 함수의 매뉴얼 쪽. 없으면 None"""
    for mode in MODES:
        found = sorted((MANUAL / "mode" / mode).rglob(f"{name}.html"))
        if found:
            return found[0]
    return None


@functools.lru_cache(maxsize=1)
def structs() -> dict:
    """읽기 함수가 돌려주는 형(LPROBOT_TASK_POSE 등) → 칸 선언 목록. 안에 다른 묶음이 든 것은 빼 둔다"""
    out = {}
    for header in ("DRFS.h", "DRFC.h"):
        text = (drfl_header.DEFAULT_INCLUDE / header).read_text(encoding="utf-8", errors="replace")
        text = re.sub(r"//[^\n]*|/\*.*?\*/", "", text, flags=re.S)
        for body, name, pointer in re.findall(r"typedef\s+struct\s*\w*\s*\{([^{}]*)\}\s*(\w+)\s*,\s*\*\s*(\w+)\s*;", text):
            fields = [" ".join(f.split()) for f in body.split(";") if f.strip()]
            out[pointer] = out[name] = fields
    return out


def _sections(blocks: list) -> dict:
    """제목(h2) → 그 아래의 덩어리들. 첫 제목 앞은 '' 에 둔다"""
    out, key = {"": []}, ""
    for kind, text in blocks[1:] if blocks and blocks[0][0] == "h" else blocks:
        if kind == "h":
            key = text
            out[key] = []
        else:
            out[key].append((kind, text))
    return out


@functools.lru_cache(maxsize=None)
def card(name: str) -> dict:
    """summary (한 줄 설명), text (프롬프트에 넣을 설명 카드)"""
    methods = drfl_header.methods().get(name, [])
    lines = [f"### {name}", *(m.signature() + ";" for m in methods)]
    path = page(name)
    if path is None:
        return {"summary": "(매뉴얼에 설명이 없다)", "text": "\n".join(lines)}
    parser = _Page()
    parser.feed(path.read_text(encoding="utf-8"))
    sections = _sections(parser.blocks)
    intro = [t for k, t in sections[""] if k == "p"]
    summary = re.sub(r"^이 함수는\s*", "", intro[0]) if intro else ""
    summary = re.split(r"(?<=[다요]\.)\s", summary)[0]
    lines += intro
    args = {a.name for m in methods for a in m.args}
    for title in ("매개변수", "반환값"):
        rows = [t for k, t in sections.get(title, []) if k == "row"][1:]  # 첫 줄은 표의 제목
        if title == "매개변수":  # 헤더(버전 3)에 없는 인자는 뺀다
            rows = [r for r in rows if re.sub(r"\[.*", "", r[0]) in args]
        if rows:
            lines.append("Parameters:" if title == "매개변수" else "Returns:")
            lines += ["- " + " | ".join(c for c in r if c) for r in rows]
    for m in methods:  # 돌려주는 값의 칸
        if m.ret in structs():
            lines.append(f"{m.ret} points to: " + "; ".join(structs()[m.ret]))
            break
    notes = [t for title, items in sections.items() if title not in ("", "정의", "매개변수", "반환값", "예제")
             for k, t in items if k == "p" and "public 섹션" not in t]
    lines += notes[:4]
    example = [t for k, t in sections.get("예제", []) if k == "pre"]
    if example:
        # 첫 사례만 쓴다. 생성된 코드에 쓸 수 없는 것(new, memcpy, 출력)이 든 예제는 따라 쓰지 않게 뺀다
        first = re.split(r"\n\s*//\s*(?:사례|CASE)\s*2", example[0])[0].strip()[:EXAMPLE_LIMIT]
        if not re.search(r"\bnew\b|memcpy|printf|cout|std::|\*", first):
            lines += ["Example:", first]
    hint = drfl_dry_run.rules().get("hints", {}).get(name)
    if hint:  # 매뉴얼과 이 로봇의 동작이 다른 곳 (규칙 파일의 hints)
        lines.append("Note, this overrides the description above: " + hint)
    return {"summary": summary[:160], "text": "\n".join(lines)}


def enum_text(text: str) -> str:
    """설명에 나오는 열거형의 값 이름. 없는 이름을 지어내지 않게 프롬프트에 넣는다"""
    table = drfl_header.enums()
    used = [e for e in table if re.search(rf"\b{e}\b", text)]
    return "\n".join(f"enum {e}: {', '.join(table[e])}" for e in used)


def catalog(names=None) -> str:
    """함수 찾기에 넣을 목록. 묶음(이동, 읽기, 계산)별로 한 줄씩"""
    lines = []
    for group in drfl_dry_run.rules()["allow"].values():
        for name in group["functions"]:
            if names is None or name in names:
                lines.append(f"- {name}: {card(name)['summary']}")
    return "\n".join(lines)


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    if sys.argv[1:]:
        for n in sys.argv[1:]:
            print(card(n)["text"], enum_text(card(n)["text"]), sep="\n", end="\n\n")
    else:
        print(catalog())
        sizes = sorted((len(card(n)["text"]), n) for n in drfl_dry_run.allowed())
        print(f"\n카드 {len(sizes)}개, 글자 수 중앙값 {sizes[len(sizes) // 2][0]}, 가장 긴 것 {sizes[-3:]}")
