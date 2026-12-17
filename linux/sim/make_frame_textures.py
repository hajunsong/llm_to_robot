"""틀 장면의 그림을 만든다: 마커(AprilTag tagStandard41h12) 0~8 과 색 라벨 A, B, C.

결과는 scenes/frames/ 에 저장되어 있으므로 번호나 라벨을 바꿀 때만 돌린다.
사용: python3 sim/make_frame_textures.py   (pupil-apriltags, opencv 필요)
"""
import ctypes
from pathlib import Path

import cv2
import numpy as np
from pupil_apriltags import bindings

OUT = Path(__file__).resolve().parent / "scenes/frames"
CELL = 32  # 마커 한 칸의 픽셀 수
LABELS = {"A": (40, 80, 230), "B": (220, 35, 35), "C": (25, 170, 60)}  # RGB


def tag_image(number: int) -> np.ndarray:
    lib = ctypes.CDLL(str(next(Path(bindings.__file__).parent.glob("lib*/libapriltag.so"))))
    lib.tagStandard41h12_create.restype = ctypes.POINTER(bindings._ApriltagFamily)
    lib.apriltag_to_image.restype = ctypes.POINTER(bindings._ImageU8)
    image = lib.apriltag_to_image(lib.tagStandard41h12_create(), number).contents
    return np.array([[image.buf[y * image.stride + x] for x in range(image.width)] for y in range(image.height)], np.uint8)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    for number in range(9):
        tag = np.kron(tag_image(number), np.ones((CELL, CELL), np.uint8))
        cv2.imwrite(str(OUT / f"tag_{number}.png"), cv2.cvtColor(tag, cv2.COLOR_GRAY2BGR))
    for letter, color in LABELS.items():
        label = np.full((60, 240, 3), color[::-1], np.uint8)
        (w, h), _ = cv2.getTextSize(letter, cv2.FONT_HERSHEY_SIMPLEX, 1.6, 5)
        cv2.putText(label, letter, ((240 - w) // 2, (60 + h) // 2), cv2.FONT_HERSHEY_SIMPLEX, 1.6, (255, 255, 255), 5, cv2.LINE_AA)
        cv2.imwrite(str(OUT / f"label_{letter}.png"), label)


if __name__ == "__main__":
    main()
