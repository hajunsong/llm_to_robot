"""색상·뎁스 영상 한 장에서 색 큐브, 홀, 판을 찾는다. ROS 를 쓰지 않는다.

1. 뎁스에서 테이블 평면을 찾고, 픽셀마다 테이블 위 높이를 구한다. 카메라가 기울어도 된다.
2. 색(hue)별로 위를 향한 평평한 면을 골라 덩어리로 나눈다.
3. 덩어리의 크기, 높이, 채워진 정도로 cube / hole / plate 를 가른다.
   일부가 가려지거나 화면에서 잘린 것은 크기가 맞지 않아 빠진다.
"""
import cv2
import numpy as np

# OpenCV hue 는 0~179
COLORS = {"red": [(0, 8), (172, 179)], "yellow": [(24, 34)], "green": [(45, 85)], "blue": [(100, 130)]}
MIN_SATURATION = 150  # 테이블(베이지)과 그리퍼(검정)를 뺀다
MIN_VALUE = 40

# 종류: (한 변 [mm], 높이 [mm], 채워진 비율의 최소와 최대). 높이가 None 이면 보지 않는다
# 경계 픽셀이 빠져 실제 비율(홀 0.60)보다 작게 나온다. 멀수록 더 작아지므로 최소를 넉넉히 둔다
SHAPES = {
    "cube": (40, None, 0.75, 1.15),  # 다른 물체 위에 있을 수 있어 높이는 보지 않는다
    "hole": (120, 40, 0.3, 0.75),  # 가운데가 빈 테두리
    "plate": (120, 10, 0.8, 1.15),
}
SIZE_TOLERANCE = 0.12   # 변 길이 오차 비율
HEIGHT_TOLERANCE = 6    # [mm]
EDGE_STEP = 1.5         # 이웃 픽셀과 높이가 이보다 다르면 면의 경계로 본다 [mm]


PARALLEL_DEG = 2.0       # 테이블 후보의 법선이 가장 넓은 평면의 법선과 이보다 어긋나면 뺀다 [deg]


def fit_table(points: np.ndarray, rng: np.random.Generator):
    """가장 가까운 큰 평면을 (법선, 거리)로 돌려준다. 법선은 카메라 쪽을 향한다. 없으면 None.

    큰 평면을 몇 개 찾아, 가장 넓은 것(테이블이나 바닥)과 나란한 것 가운데 가장 가까운 것을 고른다.
    나란하지 않은 것을 빼는 까닭: 카메라가 테이블에 가까우면 틀의 마커 판과 윗면처럼 높이가 조금씩 다른 면들을
    비스듬히 지나는 평면이 점을 15 % 넘게 얻고, 테이블보다 가까워서 테이블로 뽑혔다 (FR3 의 관찰 자세, 516 mm 에서
    4.3도 기운 평면). 테이블과 바닥은 나란하고 맞춘 법선은 0.1도 안쪽으로 같았으므로 2도면 둘을 가른다.
    """
    total = len(points)
    planes = []
    rest = points
    for _ in range(3):  # 테이블보다 바닥이 더 넓게 보일 수 있어 큰 평면을 몇 개 찾는다
        if len(rest) < 0.15 * total or len(rest) < 100:
            break
        top = None
        for _ in range(60):
            a, b, c = rest[rng.choice(len(rest), 3, replace=False)]
            n = np.cross(b - a, c - a)
            if (length := np.linalg.norm(n)) < 1e-6:
                continue
            n /= length
            count = np.count_nonzero(np.abs(rest @ n - a @ n) < 3)
            if top is None or count > top[0]:
                top = (count, n, a @ n)
        if top is None or top[0] < 0.15 * total:
            break
        near = np.abs(rest @ top[1] - top[2]) < 3
        center = rest[near].mean(axis=0)
        n = np.linalg.svd(rest[near] - center, full_matrices=False)[2][2]
        n = -n if n @ center > 0 else n
        planes.append((np.count_nonzero(near), n, -(n @ center)))  # 점 수, 법선, 카메라에서 평면까지
        rest = rest[~near]
    if not planes:
        return None
    widest = max(planes, key=lambda plane: plane[0])[1]
    level = [plane for plane in planes if plane[1] @ widest >= np.cos(np.radians(PARALLEL_DEG))]
    _, n, distance = min(level, key=lambda plane: plane[2])
    return n, distance


def detect(rgb: np.ndarray, depth_mm: np.ndarray, k: np.ndarray) -> dict[str, list[list[float]]]:
    """이름 → 찾은 것들의 윗면 중심 [x, y, z] (카메라 광학 좌표계, mm)."""
    h, w = depth_mm.shape
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    rays = np.stack([(u - k[0, 2]) / k[0, 0], (v - k[1, 2]) / k[1, 1], np.ones_like(u, float)], axis=-1)
    valid = np.isfinite(depth_mm) & (depth_mm > 250) & (depth_mm < 3000)  # 가까운 그리퍼와 하늘을 뺀다
    points = rays * np.where(valid, depth_mm, 0)[..., None]

    table = fit_table(points[::6, ::6][valid[::6, ::6]], np.random.default_rng(0))
    if table is None:
        return {}
    normal, distance = table
    height = points @ normal + distance

    # 높이가 급히 바뀌는 곳(옆면, 경계)을 뺀다
    step = np.zeros((h, w))
    dx, dy = np.abs(np.diff(height, axis=1)), np.abs(np.diff(height, axis=0))
    step[:, 1:] = dx
    step[:, :-1] = np.maximum(step[:, :-1], dx)
    step[1:] = np.maximum(step[1:], dy)
    step[:-1] = np.maximum(step[:-1], dy)
    flat = valid & (step < EDGE_STEP) & (height > 5) & (height < 300)

    # 테이블 평면 위의 두 축
    axis_x = np.cross(normal, [0.0, 1.0, 0.0])
    axis_x /= np.linalg.norm(axis_x)
    axis_y = np.cross(normal, axis_x)

    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    colored = (hsv[..., 1] >= MIN_SATURATION) & (hsv[..., 2] >= MIN_VALUE) & flat
    found: dict[str, list[list[float]]] = {}
    for color, ranges in COLORS.items():
        mask = np.zeros((h, w), bool)
        for lo, hi in ranges:
            mask |= (hsv[..., 0] >= lo) & (hsv[..., 0] <= hi)
        count, labels, stats, _ = cv2.connectedComponentsWithStats((mask & colored).astype(np.uint8), connectivity=4)
        for i in range(1, count):
            left, top_row, width, rows, pixels = stats[i]
            # 화면 끝에 닿은 것은 잘렸을 수 있어 중심을 믿을 수 없다
            if pixels < 150 or left == 0 or top_row == 0 or left + width == w or top_row + rows == h:
                continue
            on = labels == i
            p = points[on]
            top = float(np.median(height[on]))
            flat_xy = np.stack([p @ axis_x, p @ axis_y], axis=1).astype(np.float32)
            (cx, cy), size, _ = cv2.minAreaRect(flat_xy)
            # 경계 픽셀을 뺐으므로 변이 약 2픽셀 짧다
            pixel = float(np.median(p[:, 2])) / k[0, 0]
            size = np.array(size) + 2 * pixel
            # 픽셀 하나가 덮는 면의 넓이. 비스듬히 볼수록 넓다
            area = float(np.sum(p[:, 2] ** 2 / np.abs(rays[on] @ normal))) / (k[0, 0] * k[1, 1])
            fill = area / max((size[0] - pixel) * (size[1] - pixel), 1)
            for shape, (side, shape_height, low, high) in SHAPES.items():
                if (np.abs(size / side - 1) < SIZE_TOLERANCE).all() and low < fill < high and (
                        shape_height is None or abs(top - shape_height) < HEIGHT_TOLERANCE):
                    center = cx * axis_x + cy * axis_y + (top - distance) * normal
                    found.setdefault(f"{color}_{shape}", []).append([round(float(c), 2) for c in center])
    return found
