"""MuJoCo 뷰어 창의 자리와 크기를 정하고, 바뀔 때마다 적어 두었다가 다음 실행에 되돌린다.

뷰어(MuJoCo simulate)에는 창의 자리와 크기를 정하는 옵션이 없어, 창이 뜬 뒤에 X11 로 밖에서 옮긴다.
wmctrl 같은 도구를 깔지 않으려고 ctypes 로 libX11 을 직접 부른다. X11 세션에서만 동작한다.

런치(sim/launch/m1013_drfl.launch.py)가 뷰어와 함께 띄운다. 뷰어 창이 닫히면 스스로 끝난다.

  --window=            지난 실행의 마지막 자리와 크기 (적어 둔 것이 없으면 그대로 둔다)
  --window=1280x720+0+0   너비x높이+X+Y. 그림이 그려지는 영역(제목 줄 제외)의 화면 좌표
"""
import argparse
import ctypes
import ctypes.util
import json
import re
import sys
import time
from ctypes import POINTER, byref, c_char_p, c_int, c_long, c_ubyte, c_uint, c_ulong, c_void_p
from pathlib import Path

STATE_FILE = Path.home() / ".config/llm_to_robot/mujoco_window.json"
WM_CLASS = "MuJoCo"   # GLFW 가 창 제목을 클래스 이름으로 쓴다
FIND_TIMEOUT = 120.0  # 뷰어 창이 뜨기를 기다리는 시간 [s]
POLL = 0.5            # 창의 상태를 보는 주기 [s]

STATIC_GRAVITY = 10   # 좌표가 테두리가 아니라 창 안쪽 영역을 가리키게 한다
SUBSTRUCTURE_MASK = (1 << 20) | (1 << 19)  # SubstructureRedirectMask | SubstructureNotifyMask
CLIENT_MESSAGE = 33


class ClientMessage(ctypes.Structure):
    _fields_ = [("type", c_int), ("serial", c_ulong), ("send_event", c_int), ("display", c_void_p),
                ("window", c_ulong), ("message_type", c_ulong), ("format", c_int), ("data", c_long * 5)]


class Event(ctypes.Union):  # XEvent 는 long 24 개 크기다
    _fields_ = [("client", ClientMessage), ("pad", c_long * 24)]


class ClassHint(ctypes.Structure):
    _fields_ = [("res_name", c_void_p), ("res_class", c_void_p)]


ERROR_HANDLER = ctypes.CFUNCTYPE(c_int, c_void_p, c_void_p)


class Screen:
    """창 관리자에게 묻고 시키는 데 쓰는 X11 호출 몇 가지."""

    def __init__(self):
        name = ctypes.util.find_library("X11")
        if not name:
            raise RuntimeError("libX11 not found")
        x = self.x = ctypes.CDLL(name)
        x.XOpenDisplay.restype = c_void_p
        x.XOpenDisplay.argtypes = [c_char_p]
        x.XDefaultRootWindow.restype = c_ulong
        x.XDefaultRootWindow.argtypes = [c_void_p]
        x.XInternAtom.restype = c_ulong
        x.XInternAtom.argtypes = [c_void_p, c_char_p, c_int]
        x.XGetWindowProperty.argtypes = [
            c_void_p, c_ulong, c_ulong, c_long, c_long, c_int, c_ulong, POINTER(c_ulong),
            POINTER(c_int), POINTER(c_ulong), POINTER(c_ulong), POINTER(POINTER(c_ubyte))]
        x.XGetClassHint.argtypes = [c_void_p, c_ulong, POINTER(ClassHint)]
        x.XGetGeometry.argtypes = [c_void_p, c_ulong, POINTER(c_ulong), POINTER(c_int), POINTER(c_int),
                                   POINTER(c_uint), POINTER(c_uint), POINTER(c_uint), POINTER(c_uint)]
        x.XTranslateCoordinates.argtypes = [c_void_p, c_ulong, c_ulong, c_int, c_int,
                                            POINTER(c_int), POINTER(c_int), POINTER(c_ulong)]
        x.XSendEvent.argtypes = [c_void_p, c_ulong, c_int, c_long, POINTER(Event)]
        x.XFree.argtypes = [c_void_p]
        x.XSync.argtypes = [c_void_p, c_int]
        x.XSetErrorHandler.argtypes = [ERROR_HANDLER]
        x.XSetErrorHandler.restype = c_void_p

        self.display = x.XOpenDisplay(None)
        if not self.display:
            raise RuntimeError("cannot open X display")
        # 창이 닫히는 순간에 물으면 BadWindow 가 난다. 기본 처리기는 프로세스를 끝내므로 넘어가게 한다
        self._on_error = ERROR_HANDLER(lambda display, event: 0)
        x.XSetErrorHandler(self._on_error)
        self.root = x.XDefaultRootWindow(self.display)

    def atom(self, name):
        return self.x.XInternAtom(self.display, name.encode(), 0)

    def _longs(self, window, prop):
        """창의 속성을 정수 목록으로 읽는다 (창 목록, 창 상태)."""
        kind, fmt, count, left = c_ulong(), c_int(), c_ulong(), c_ulong()
        data = POINTER(c_ubyte)()
        status = self.x.XGetWindowProperty(self.display, window, self.atom(prop), 0, 4096, 0, 0,
                                           byref(kind), byref(fmt), byref(count), byref(left), byref(data))
        if status != 0 or not data:
            return []
        try:
            if fmt.value != 32:
                return []
            return list(ctypes.cast(data, POINTER(c_ulong))[:count.value])
        finally:
            self.x.XFree(data)

    def _class(self, window):
        hint = ClassHint()
        if not self.x.XGetClassHint(self.display, window, byref(hint)):
            return None
        try:
            return ctypes.string_at(hint.res_class).decode(errors="replace") if hint.res_class else None
        finally:
            for pointer in (hint.res_name, hint.res_class):
                if pointer:
                    self.x.XFree(pointer)

    def windows(self, wm_class):
        """창 관리자가 맡고 있는 창 가운데 클래스 이름이 맞는 것."""
        return [w for w in self._longs(self.root, "_NET_CLIENT_LIST") if self._class(w) == wm_class]

    def state(self, window):
        """(최대화됨, 전체 화면임)."""
        atoms = self._longs(window, "_NET_WM_STATE")
        maximized = (self.atom("_NET_WM_STATE_MAXIMIZED_VERT") in atoms
                     and self.atom("_NET_WM_STATE_MAXIMIZED_HORZ") in atoms)
        return maximized, self.atom("_NET_WM_STATE_FULLSCREEN") in atoms

    def geometry(self, window):
        """창 안쪽 영역의 화면 좌표와 크기. 창이 없어졌으면 None."""
        root, child = c_ulong(), c_ulong()
        x, y, ax, ay = c_int(), c_int(), c_int(), c_int()
        width, height, border, depth = c_uint(), c_uint(), c_uint(), c_uint()
        if not self.x.XGetGeometry(self.display, window, byref(root), byref(x), byref(y),
                                   byref(width), byref(height), byref(border), byref(depth)):
            return None
        if not self.x.XTranslateCoordinates(self.display, window, self.root, 0, 0,
                                            byref(ax), byref(ay), byref(child)):
            return None
        return {"x": ax.value, "y": ay.value, "width": width.value, "height": height.value}

    def _send(self, window, message, *data):
        event = Event()
        event.client.type = CLIENT_MESSAGE
        event.client.window = window
        event.client.message_type = self.atom(message)
        event.client.format = 32
        for i, value in enumerate(data):
            event.client.data[i] = value
        self.x.XSendEvent(self.display, self.root, 0, SUBSTRUCTURE_MASK, byref(event))
        self.x.XSync(self.display, 0)

    def set_maximized(self, window, on):
        self._send(window, "_NET_WM_STATE", 1 if on else 0,
                   self.atom("_NET_WM_STATE_MAXIMIZED_VERT"), self.atom("_NET_WM_STATE_MAXIMIZED_HORZ"), 1)

    def move_resize(self, window, geometry):
        flags = STATIC_GRAVITY | (0b1111 << 8) | (1 << 12)  # x, y, 너비, 높이를 모두 준다
        self._send(window, "_NET_MOVERESIZE_WINDOW", flags,
                   geometry["x"], geometry["y"], geometry["width"], geometry["height"])


def parse_window(text):
    """'1280x720+0+0' → 자리와 크기. 빈 문자열이면 None."""
    if not text:
        return None
    match = re.fullmatch(r"(\d+)x(\d+)([+-]\d+)([+-]\d+)", text.strip())
    if not match:
        raise ValueError(f"window must look like 1280x720+0+0, got: {text!r}")
    width, height, x, y = map(int, match.groups())
    return {"x": x, "y": y, "width": width, "height": height}


def load_state(path):
    try:
        state = json.loads(path.read_text())
        return {key: int(state[key]) for key in ("x", "y", "width", "height")} | {
            "maximized": bool(state.get("maximized", False))}
    except (OSError, ValueError, KeyError, TypeError):
        return None


def save_state(path, state):
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(state) + "\n")
    temp.replace(path)


def wait_for_window(screen, wm_class, ignore, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        for window in screen.windows(wm_class):
            if window not in ignore:
                return window
        time.sleep(0.2)
    return None


def place(screen, window, target):
    """창을 target 대로 놓는다. 창 관리자가 한 번에 따르지 않을 때가 있어 몇 번 확인한다."""
    geometry = {key: target[key] for key in ("x", "y", "width", "height")}
    for _ in range(10):
        if screen.state(window)[0]:
            screen.set_maximized(window, False)
            time.sleep(0.2)
        screen.move_resize(window, geometry)
        time.sleep(0.2)
        if screen.geometry(window) in (geometry, None):
            break
    if target.get("maximized"):
        screen.set_maximized(window, True)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--window", default="", help="WIDTHxHEIGHT+X+Y. empty: restore the last run")
    parser.add_argument("--wm-class", default=WM_CLASS)
    parser.add_argument("--state-file", type=Path, default=STATE_FILE)
    args = parser.parse_args()

    requested = parse_window(args.window)
    try:
        screen = Screen()
    except RuntimeError as error:
        print(f"[window_placer] {error}. window is left as is", file=sys.stderr)
        return 0

    # 시작할 때 이미 떠 있는 창은 다른 실행의 것이므로 건드리지 않는다
    ignore = set(screen.windows(args.wm_class))
    window = wait_for_window(screen, args.wm_class, ignore, FIND_TIMEOUT)
    if window is None:
        print(f"[window_placer] no {args.wm_class} window appeared", file=sys.stderr)
        return 0

    saved = load_state(args.state_file)
    target = requested or saved
    if target:
        place(screen, window, target)
        print(f"[window_placer] placed: {target}", flush=True)

    # 창이 닫힐 때까지 자리와 크기를 지켜보다가, 바뀐 뒤 가만히 있으면 적는다
    previous = None
    while window in screen.windows(args.wm_class):
        maximized, fullscreen = screen.state(window)
        geometry = screen.geometry(window)
        if geometry and not fullscreen:
            if maximized:  # 최대화를 풀었을 때 돌아갈 자리는 남겨 둔다
                keep = saved or geometry
                current = {key: keep[key] for key in ("x", "y", "width", "height")} | {"maximized": True}
            else:
                current = geometry | {"maximized": False}
            if current == previous and current != saved:
                save_state(args.state_file, current)
                saved = current
            previous = current
        time.sleep(POLL)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(0)
