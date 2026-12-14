"""Ollama 모델 한 개의 적재 시간, 생성 속도, VRAM, (선택) 이미지 호출을 잰다. 표준 라이브러리만 쓴다.

  python measure.py gemma3:12b --image
  python measure.py qwen4:35b-a3b --think true --image
  python measure.py qwen3:8b --think false

이 PC 의 Ollama(localhost:11434)만 부른다. 다른 모델이 올라가 있으면 먼저 내린다.
"""
import argparse, base64, json, struct, subprocess, sys, threading, time, urllib.request, zlib

URL = "http://localhost:11434"
TEXT_PROMPT = "Explain step by step how a robot arm picks up a cube and places it into a hole. Write about 200 words."
IMAGE_PROMPT = "List the color of each square in this image, one per line. Then say how many squares there are."


def post(path, payload, timeout=1800):
    req = urllib.request.Request(URL + path, data=json.dumps(payload).encode(), headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read())


def get(path):
    with urllib.request.urlopen(URL + path, timeout=30) as r:
        return json.loads(r.read())


def vram_used():
    out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
                         capture_output=True, text=True).stdout
    return int(out.strip().splitlines()[0])


class Peak:
    """호출하는 동안 VRAM 사용량의 최댓값을 0.2초마다 읽는다."""
    def __enter__(self):
        self.peak, self._stop = vram_used(), False
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()
        return self
    def _run(self):
        while not self._stop:
            self.peak = max(self.peak, vram_used())
            time.sleep(0.2)
    def __exit__(self, *a):
        self._stop = True
        self._t.join()
        self.peak = max(self.peak, vram_used())


def test_png(w=640, h=480):
    """회색 바탕에 빨강, 초록, 파랑, 노랑 정사각형 4개. 항상 같은 바이트가 나온다."""
    squares = [((60, 60), (200, 30, 30)), ((380, 60), (30, 170, 60)), ((60, 280), (30, 60, 200)), ((380, 280), (230, 200, 30))]
    rows = bytearray()
    for y in range(h):
        rows.append(0)
        for x in range(w):
            c = (128, 128, 128)
            for (sx, sy), col in squares:
                if sx <= x < sx + 140 and sy <= y < sy + 140:
                    c = col
            rows.extend(c)
    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)) \
        + chunk(b"IDAT", zlib.compress(bytes(rows), 9)) + chunk(b"IEND", b"")


def speed(resp):
    return round(resp["eval_count"] / resp["eval_duration"] * 1e9, 1) if resp.get("eval_duration") else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("model")
    ap.add_argument("--think", choices=["true", "false", "low", "medium", "high"])
    ap.add_argument("--image", action="store_true", help="이미지를 넣은 호출도 잰다")
    a = ap.parse_args()
    think = None if a.think is None else {"true": True, "false": False}.get(a.think, a.think)

    for m in get("/api/ps").get("models", []):          # 올라가 있는 모델을 내린다
        post("/api/generate", {"model": m["name"], "keep_alive": 0})
    time.sleep(3)
    base = vram_used()
    out = {"model": a.model, "think": a.think or "default", "vram_before_mib": base}

    t0 = time.time()
    post("/api/chat", {"model": a.model, "messages": [], "stream": False})          # 적재만
    out["load_seconds"] = round(time.time() - t0, 1)
    loaded = vram_used()
    out["vram_loaded_mib"], out["vram_model_mib"] = loaded, loaded - base
    for m in get("/api/ps").get("models", []):
        if m["name"] == a.model:
            size, in_vram = m.get("size", 0), m.get("size_vram", 0)
            out["size_loaded_gb"] = round(size / 1e9, 1)
            out["gpu_percent"] = round(100 * in_vram / size) if size else None
            out["context"] = m.get("context_length")

    def chat(content, images=None, n=300):
        msg = {"role": "user", "content": content}
        if images:
            msg["images"] = images
        payload = {"model": a.model, "messages": [msg], "stream": False,
                   "options": {"seed": 0, "temperature": 0, "num_predict": n}}
        if think is not None:
            payload["think"] = think
        with Peak() as p:
            t = time.time()
            r = post("/api/chat", payload)
            wall = round(time.time() - t, 1)
        return r, wall, p.peak

    chat("Reply with the single word: ready", n=20)                                    # 첫 응답은 느려서 버린다
    runs = []
    for _ in range(2):
        r, wall, peak = chat(TEXT_PROMPT)
        runs.append({"tok_s": speed(r), "eval_count": r.get("eval_count"), "seconds": wall, "vram_peak_mib": peak,
                     "thinking_chars": len(r["message"].get("thinking") or "")})
    out["text_runs"] = runs

    if a.image:
        img = base64.b64encode(test_png()).decode()
        runs = []
        for _ in range(2):
            r, wall, peak = chat(IMAGE_PROMPT, images=[img], n=200)
            runs.append({"seconds": wall, "tok_s": speed(r), "prompt_tokens": r.get("prompt_eval_count"),
                         "eval_count": r.get("eval_count"), "vram_peak_mib": peak, "vram_peak_minus_before_mib": peak - base,
                         "answer": r["message"]["content"].strip()[:300]})
        out["image_runs"] = runs

    print(json.dumps(out, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()
