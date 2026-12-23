"""세 PC 의 화면 녹화를 시계 겹침으로 맞춰 한 영상으로 합친다.

쓰는 법: python compose.py <폴더> <이름> <out.mp4> [--no-sync] [--trim-start 초] [--trim-end 초]
  <폴더>/<이름>_gui.mkv, _sim.mkv, _ctl.mkv 와 같은 이름의 .start (녹화 시작 epoch),
  <폴더>/<이름>_offsets.txt ("sim -0.096", "ctl -0.048": 그 PC 시계 - 모델PC 시계) 를 읽는다.
  <폴더>/<이름>_spec.json 이 있으면 아래 SPEC 과 LABELS 의 값을 그것으로 바꾼다 (녹화 영역이나 로봇이 다를 때).
"""
import json
import re
import statistics
import subprocess
import sys
from pathlib import Path

FF = r"d:\07_AI_Controller\LLM_to_Robot\pixi_ws\.pixi\envs\default\Library\bin\ffmpeg.exe"
FONT = "C\\:/Windows/Fonts/malgunbd.ttf"

# 영상마다: 시계가 찍힌 자리(w:h:x:y), 잘라 쓸 자리(w:h:x:y)
SPEC = {
    "gui": {"clock": "120:28:0:0", "crop": "1400:924:0:32"},
    "sim": {"clock": "120:36:0:0", "crop": "1278:834:0:40"},
    "ctl": {"clock": "220:47:60:0", "crop": "2546:433:0:47"},
}
# 화면에 적는 글. ctl_scale 은 실행기 기록을 줄여 넣을 크기와 자리 ("w:h", x)
LABELS = {"ctl": "제어PC  ·  실행기 기록 (DRFL 호출)", "title": 'LLM to Robot  ·  지시문 "A -> B"',
          "ctl_scale": None, "ctl_x": 7}


def ticks(path, clock):
    """시계의 초가 바뀌는 프레임의 pts 목록"""
    r = subprocess.run(
        [FF, "-hide_banner", "-i", str(path), "-vf", f"crop={clock},select='gt(scene,0.003)',showinfo", "-f", "null", "-"],
        capture_output=True, text=True, encoding="utf-8", errors="replace")
    return [float(m) for m in re.findall(r"pts_time:([\d.]+)", r.stderr)]


def duration(path):
    # 강제로 멈춘 mkv 는 머리말의 길이가 맞지 않아, 끝까지 읽어 마지막 시각을 쓴다
    r = subprocess.run([FF, "-hide_banner", "-i", str(path), "-map", "0:v", "-c", "copy", "-f", "null", "-"],
                       capture_output=True, text=True, encoding="utf-8", errors="replace")
    h, m, s = re.findall(r"time=(\d+):(\d+):([\d.]+)", r.stderr)[-1]
    return int(h) * 3600 + int(m) * 60 + float(s)


def first_frame_epoch(path, clock, start):
    """첫 프레임(pts 0)의 그 PC 시각. 초 바뀜의 소수 부분으로 정하고 정수 부분은 .start 로 고른다."""
    ts = ticks(path, clock)
    # 1초 간격으로 이어지는 것만 쓴다 (첫 프레임의 가짜 검출을 버림)
    good = [b for a, b in zip(ts, ts[1:]) if abs((b - a) - round(b - a)) < 0.02 and round(b - a) >= 1]
    if len(good) < 2:
        raise SystemExit(f"{path.name}: 초 바뀜을 찾지 못함 ({len(ts)}개)")
    phase = statistics.median([(t - good[0] + 0.5) % 1.0 - 0.5 for t in good]) + good[0] % 1.0
    frac = (-phase) % 1.0            # 첫 프레임 시각의 소수 부분
    e0 = int(start) + frac
    while e0 < start - 0.2:          # 녹화는 .start 를 적은 뒤에 시작한다
        e0 += 1.0
    spread = max(abs((t - phase + 0.5) % 1.0 - 0.5) for t in good)
    return e0, len(good), spread


def main():
    folder, name, out = Path(sys.argv[1]), sys.argv[2], sys.argv[3]
    own = folder / f"{name}_spec.json"
    if own.exists():
        given = json.loads(own.read_text(encoding="utf-8"))
        LABELS.update(given.pop("labels", {}))
        for k, v in given.items():
            SPEC[k].update(v)
    opts = sys.argv[4:]
    no_sync = "--no-sync" in opts
    trim_start = float(opts[opts.index("--trim-start") + 1]) if "--trim-start" in opts else 0.0
    trim_end = float(opts[opts.index("--trim-end") + 1]) if "--trim-end" in opts else 0.0

    offs = {"gui": 0.0}
    if not no_sync:
        for line in (folder / f"{name}_offsets.txt").read_text().split("\n"):
            if line.strip():
                k, v = line.split()
                offs[k] = float(v)

    info = {}
    for k, spec in SPEC.items():
        p = folder / f"{name}_{k}.mkv"
        dur = duration(p)
        if no_sync:
            info[k] = (p, 0.0, dur)
            continue
        start = float((folder / f"{name}_{k}.start").read_text().strip())
        e0, n, spread = first_frame_epoch(p, spec["clock"], start)
        e0_model = e0 - offs[k]      # 모델PC 시계로 고침
        print(f"{k}: 첫 프레임 {e0:.3f} (시작 기록 뒤 {e0 - start:.3f}s), 초 바뀜 {n}개, 흩어짐 {spread * 1000:.0f}ms, 모델PC 시계로 {e0_model:.3f}, 길이 {dur:.1f}s")
        info[k] = (p, e0_model, dur)

    t0 = max(e for _, e, _ in info.values()) + trim_start
    t1 = min(e + d for _, e, d in info.values()) - trim_end
    length = (min(d for _, _, d in info.values()) if no_sync else t1 - t0)
    print(f"합칠 구간 {length:.1f}s")

    graph = f"""
color=c=0x202428:s=2560x1440:r=30[bg];
[0:v]fps=30,crop={SPEC['gui']['crop']},setpts=PTS-STARTPTS[g];
[1:v]fps=30,crop={SPEC['sim']['crop']},scale=1160:757:flags=lanczos,setpts=PTS-STARTPTS[m];
[2:v]fps=30,crop={SPEC['ctl']['crop']}{',scale=' + LABELS['ctl_scale'] + ':flags=lanczos' if LABELS['ctl_scale'] else ''},setpts=PTS-STARTPTS[t];
[bg][g]overlay=0:40[x1];[x1][m]overlay=1400:40[x2];[x2][t]overlay={LABELS['ctl_x']}:1004[x3];
[x3]drawtext=fontfile='{FONT}':text='모델PC  ·  GUI (지시문 입력, 코드 생성, 실행)':x=14:y=7:fontsize=24:fontcolor=white,
drawtext=fontfile='{FONT}':text='심PC  ·  MuJoCo 시뮬레이션':x=1414:y=7:fontsize=24:fontcolor=white,
drawtext=fontfile='{FONT}':text='{LABELS['ctl']}':x=14:y=971:fontsize=24:fontcolor=white,
drawtext=fontfile='{FONT}':text='{LABELS['title']}':x=1430:y=830:fontsize=40:fontcolor=white,
drawtext=fontfile='{FONT}':text='세 PC 의 화면을 같은 시각으로 맞춰 합침   %{{pts\\:hms}}':x=1430:y=900:fontsize=26:fontcolor=0xb0b8c0[v]
"""
    gfile = folder / f"{name}_graph.txt"
    gfile.write_text(graph, encoding="utf-8")
    cmd = [FF, "-hide_banner", "-y"]
    for k in ("gui", "sim", "ctl"):
        p, e, _ = info[k]
        cmd += ["-ss", f"{0.0 if no_sync else t0 - e:.3f}", "-i", str(p)]
    cmd += ["-filter_complex_script", str(gfile), "-map", "[v]", "-t", f"{length:.3f}",
            "-c:v", "libx264", "-preset", "medium", "-crf", "17", "-pix_fmt", "yuv420p", "-movflags", "+faststart", out]
    r = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    print("\n".join(r.stderr.strip().split("\n")[-4:]))
    sys.exit(r.returncode)


if __name__ == "__main__":
    main()
