"""색상·뎁스 영상 한 장에서 마커가 붙은 틀과 칸에 든 물체를 찾는다. ROS 를 쓰지 않는다.

1. 뎁스에서 테이블 평면을 찾는다.
2. 틀의 마커 3개를 찾아, 모서리 12개의 시선이 마커 면(테이블과 나란한 평면)과 만나는 점을 구한다.
3. 그 12점에 도면의 마커 배치를 한꺼번에 맞춰 틀의 위치와 방향을 구한다.
   틀이 테이블에 놓여 있다는 것을 이용하므로 영상만으로 기울기까지 구할 때보다 오차가 작다.
4. 도면으로 계산한 칸의 자리에서 높이를 보고 물체가 있는지, 중심이 어디인지, 색이 무엇인지 확인한다.
"""
import cv2
import numpy as np
from detect import fit_table
from pupil_apriltags import Detector

MAX_HAMMING = 1        # 마커 무늬에서 틀려도 되는 칸 수
MAX_RESIDUAL = 1.5     # 마커 배치를 맞춘 뒤 남는 오차 [mm]
GRID = 2               # 칸을 볼 때 쓰는 점의 간격 [mm]
TOP_TOLERANCE = 4      # 물체 윗면 높이의 오차. 칸에 덜 들어간 물체(10 이상 높음)를 가려낸다 [mm]
FLOOR_TOLERANCE = 5    # 빈 칸에서 보이는 테이블 높이의 오차 [mm]
MIN_SEEN = 0.6         # 윗면(또는 빈 칸의 바닥)이 이만큼은 보여야 있다(비었다)고 본다


def color_name(rgb: np.ndarray) -> str:
    """윗면 픽셀 (n, 3) 의 색 이름."""
    h, s, v = np.median(cv2.cvtColor(rgb[None].astype(np.uint8), cv2.COLOR_RGB2HSV)[0], axis=0)
    if s >= 100 and 95 <= h <= 130 and v >= 40:
        return "blue"
    if s <= 60 and v >= 90:
        return "white"
    return "unknown"


class FrameDetector:
    def __init__(self, config: dict):
        self.frames = config["frames"]
        self.marker_centers = np.array(config["markers"]["centers"], float)
        self.marker_top = float(config["markers"]["top"])
        half = config["markers"]["side"] / 2
        # 인식기가 모서리를 주는 순서: 마커를 바로 봤을 때 왼쪽 아래부터 반시계 방향
        self.corners = np.array([[-half, -half], [half, -half], [half, half], [-half, half]])
        self.slots = {name: np.array(c, float) for name, c in config["slots"].items()}
        self.object_height = float(config["object"]["height"])
        self.object_radius = config["object"]["diameter"] / 2
        side = np.arange(-30, 30 + GRID, GRID)  # 칸(66 x 66) 안쪽
        self.grid = np.stack(np.meshgrid(side, side), axis=-1).reshape(-1, 2).astype(float)
        self.tags = Detector(families="tagStandard41h12", nthreads=2, quad_decimate=1.0)

    def detect(self, rgb: np.ndarray, depth_mm: np.ndarray, k: np.ndarray) -> tuple[dict, dict]:
        """(틀, 못 쓰는 이유). 틀: 이름 → {"origin", "x", "y": 카메라 좌표계의 원점 [mm] 과 축,
        "slots": 칸 → 물체의 색이나 None, "centers": 물체가 든 칸 → 틀 기준 물체의 중심 [mm]}."""
        h, w = depth_mm.shape
        v, u = np.mgrid[0:h:6, 0:w:6]
        z = depth_mm[::6, ::6]
        ok = np.isfinite(z) & (z > 250) & (z < 3000)
        points = self.rays(np.stack([u[ok], v[ok]], axis=1), k) * z[ok][:, None]
        table = fit_table(points, np.random.default_rng(0)) if len(points) >= 100 else None
        if table is None:
            return {}, {name: "테이블을 찾지 못함" for name in self.frames}

        found = {}
        for tag in self.tags.detect(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)):
            if tag.hamming <= MAX_HAMMING:
                found.setdefault(tag.tag_id, []).append(tag.corners)
        good, missing = {}, {}
        for name, spec in self.frames.items():
            tags = [found.get(i, []) for i in spec["markers"]]
            seen = sum(len(t) == 1 for t in tags)
            if any(len(t) > 1 for t in tags):
                missing[name] = "같은 번호의 마커가 둘 이상 보임"
            elif seen < len(tags):
                missing[name] = f"마커 {seen}개만 보임" if seen else "마커가 보이지 않음"
            else:
                frame = self.fit(np.concatenate([t[0] for t in tags]), k, *table)
                if isinstance(frame, str):
                    missing[name] = frame
                    continue
                looks = {s: self.look(frame, c, rgb, depth_mm, k, *table) for s, c in self.slots.items()}
                bad = [s for s, (state, _) in looks.items() if state == "?"]
                if bad:
                    side = {"left": "왼쪽", "right": "오른쪽"}
                    missing[name] = f"{side.get(bad[0], bad[0])} 칸의 상태를 알 수 없음 (가려졌거나 물체가 덜 들어감)"
                else:
                    good[name] = {**{key: value.tolist() for key, value in frame.items()},
                                  "slots": {s: state for s, (state, _) in looks.items()},
                                  "centers": {s: c.tolist() for s, (_, c) in looks.items() if c is not None}}
        return good, missing

    @staticmethod
    def rays(pixels: np.ndarray, k: np.ndarray) -> np.ndarray:
        """픽셀 (n, 2) → 앞으로 1 만큼 간 점 (n, 3)."""
        return np.stack([(pixels[:, 0] - k[0, 2]) / k[0, 0], (pixels[:, 1] - k[1, 2]) / k[1, 1],
                         np.ones(len(pixels))], axis=1)

    def fit(self, pixels: np.ndarray, k: np.ndarray, normal: np.ndarray, distance: float):
        """마커 모서리 픽셀 (12, 2) → 틀의 원점과 축. 배치가 맞지 않으면 이유."""
        rays = self.rays(pixels, k)
        seen = rays * ((self.marker_top - distance) / (rays @ normal))[:, None]
        model = (self.marker_centers[:, None] + self.corners[None]).reshape(-1, 2)
        # 평면 위의 두 축으로 2차원 좌표를 만들고, 회전과 이동만으로 맞춘다
        e1 = np.cross(normal, [0.0, 1.0, 0.0])
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(normal, e1)
        flat = np.stack([seen @ e1, seen @ e2], axis=1)
        a, b = model - model.mean(axis=0), flat - flat.mean(axis=0)
        angle = np.arctan2(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]), np.sum(a * b))
        c, s = np.cos(angle), np.sin(angle)
        rot = np.array([[c, -s], [s, c]])
        if np.sqrt(np.mean(np.sum((a @ rot.T - b) ** 2, axis=1))) > MAX_RESIDUAL:
            return "마커 3개의 배치가 도면과 다름"
        origin = flat.mean(axis=0) - rot @ model.mean(axis=0)
        return {"origin": origin[0] * e1 + origin[1] * e2 - distance * normal,
                "x": rot[0, 0] * e1 + rot[1, 0] * e2, "y": rot[0, 1] * e1 + rot[1, 1] * e2}

    def look(self, frame: dict, center: np.ndarray, rgb, depth_mm, k, normal, distance):
        """칸의 (상태, 물체의 중심). 상태: 물체의 색, 비었으면 None, 알 수 없으면 "?"."""
        def points_at(height: float, tolerance: float):
            """그 높이에 정말 면이 있는 칸 안의 점들과 그 픽셀의 색."""
            xy = center + self.grid
            p = frame["origin"] + xy[:, :1] * frame["x"] + xy[:, 1:] * frame["y"] + height * normal
            u = np.round(p[:, 0] / p[:, 2] * k[0, 0] + k[0, 2]).astype(int)
            v = np.round(p[:, 1] / p[:, 2] * k[1, 1] + k[1, 2]).astype(int)
            inside = (u >= 0) & (v >= 0) & (u < depth_mm.shape[1]) & (v < depth_mm.shape[0])
            xy, u, v = xy[inside], u[inside], v[inside]
            z = np.nan_to_num(depth_mm[v, u])
            seen = (self.rays(np.stack([u, v], axis=1), k) * z[:, None]) @ normal + distance
            on = np.abs(seen - height) < tolerance
            return xy[on], rgb[v[on], u[on]]

        xy, pixels = points_at(self.object_height, TOP_TOLERANCE)
        if len(xy) * GRID**2 >= MIN_SEEN * np.pi * self.object_radius**2:
            middle = xy.mean(axis=0)
            inner = np.hypot(*(xy - middle).T) < 0.7 * self.object_radius  # 가장자리 픽셀의 색은 섞여 있다
            return (color_name(pixels[inner]), middle) if inner.any() else ("?", None)
        floor, _ = points_at(0, FLOOR_TOLERANCE)
        return (None if len(floor) >= MIN_SEEN * len(self.grid) else "?"), None
