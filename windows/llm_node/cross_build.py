"""생성된 C++ 를 이 PC(Windows)에서 제어PC(Linux x86-64)용 so 로 빌드한다.

Zig 의 C++ 컴파일러를 쓴다 (설치는 windows/README.md). C++ 기본 라이브러리는 so 안에 정적으로 들어가고,
so 는 제어PC 의 libc 만 쓴다. 이 PC 에서는 실행할 수 없으므로 동작 확인은 dry_run.py 가 따로 한다.

사용: python cross_build.py x.cpp [x.so]
"""
import base64
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
INCLUDE = ROOT / "motion" / "include"
CROSS = ROOT / "cross_ws"
ZIG = CROSS / "zig-x86_64-windows-0.17.1" / "zig.exe"
TARGET = "x86_64-linux-gnu.2.39"  # 제어PC (Ubuntu 24.04) 의 glibc 버전
TIMEOUT = 300                     # [s]. 설치 뒤 첫 빌드는 C++ 기본 라이브러리도 빌드한다


class CrossBuildError(ValueError):
    """코드가 빌드되지 않음. 내용은 컴파일러 출력. 컴파일러가 없거나 멈춘 것은 다른 예외로 낸다."""


def pack_includes(pack: str) -> list:
    """로봇 묶음(robots/<이름>)의 코드를 빌드할 때 더할 헤더 폴더: 묶음의 include 와 제조사 SDK 의 헤더.
    SDK 는 저장소에 올리지 않고 reference/ 아래에 받아 둔다 (받는 곳과 태그는 묶음의 robot.yaml 의 sdk)"""
    import yaml
    folder = ROOT / "robots" / pack
    sdk = yaml.safe_load((folder / "robot.yaml").read_text(encoding="utf-8"))["sdk"]
    header = ROOT / "reference" / sdk["source"].rstrip("/").split("/")[-1] / sdk["include"]
    if not header.exists():
        raise FileNotFoundError(f"SDK 헤더가 없습니다: {header} ({sdk['source']} 의 {sdk['tag']} 를 받아 둡니다)")
    return [folder / "include", header]


def build(source: Path, so: Path, pack: str = None) -> Path:
    """source 를 빌드해 so 에 쓴다. 실패하면 CrossBuildError 이고 so 는 남지 않는다.
    pack 을 주면 그 로봇 묶음의 헤더로 빌드하고, 로봇 클래스의 함수는 so 에 정의하지 않고 남긴다
    (읽어 들이는 프로그램이 채운다. 묶음의 include/motion_robot.h 의 약속)."""
    source, so = Path(source).resolve(), Path(so).resolve()
    so.unlink(missing_ok=True)
    if not ZIG.exists():
        raise FileNotFoundError(f"크로스 컴파일러가 없습니다: {ZIG} (설치는 windows/README.md)")
    cache = str(CROSS / "cache")
    env = {**os.environ, "ZIG_GLOBAL_CACHE_DIR": cache, "ZIG_LOCAL_CACHE_DIR": cache}
    # -z defs: motion() 을 정의하지 않은 코드를 빌드 오류로 잡는다
    # -fno-sanitize=undefined: zig 가 기본으로 넣는 검사를 빼서 g++ 와 같게 동작하게 한다
    extra = [f"-I{d}" for d in pack_includes(pack)] if pack else ["-Wl,-z,defs"]
    command = [str(ZIG), "c++", "-target", TARGET, "-std=c++17", "-O1", "-Wall", "-shared", "-fPIC",
               "-fvisibility=hidden", "-fno-sanitize=undefined", "-s", f"-I{INCLUDE}", *extra,
               source.name, "-o", str(so)]
    try:
        r = subprocess.run(command, cwd=source.parent, env=env, capture_output=True, text=True, encoding="utf-8",
                           errors="replace", timeout=TIMEOUT, creationflags=subprocess.CREATE_NO_WINDOW)
    except subprocess.TimeoutExpired:
        so.unlink(missing_ok=True)
        raise TimeoutError(f"so 빌드가 {TIMEOUT}초 안에 끝나지 않았습니다") from None
    if r.returncode != 0 or not so.exists():
        so.unlink(missing_ok=True)
        raise CrossBuildError(r.stderr.strip()[:2000] or "빌드에 실패했습니다")
    return so


def encode(so: Path) -> str:
    """/motion/request 의 "so" 에 넣을 문자열."""
    return base64.b64encode(Path(so).read_bytes()).decode("ascii")


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    src = Path(sys.argv[1])
    try:
        print(build(src, Path(sys.argv[2]) if sys.argv[2:] else src.with_suffix(".so")))
    except CrossBuildError as e:
        sys.exit(str(e))
