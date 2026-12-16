"""전경 카메라(overview) 색상·깊이 영상으로 빨간 큐브의 위치를 로봇 베이스 기준 mm 로 잰다.

빨간 픽셀의 3차원 좌표 가운데값이라 큐브 중심이 아니라 카메라에 보이는 면의 위치다 (오차 약 2cm).
사용: python3 tests/cube_pos.py [영상을 저장할 png]
"""
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

# table_cubes.xml 의 overview 카메라
POS = np.array([1.6, -1.0, 1.1])
X = np.array([0.53, 0.85, 0.0])
Y = np.array([-0.4, 0.25, 0.88])
FOVY = np.radians(45)

rclpy.init()
node = Node("cube_pos")
got = {}
for key in ("color", "depth"):
    node.create_subscription(Image, f"/dsr01/mj/d435/overview/{key}", lambda m, k=key: got.__setitem__(k, m), 1)
while len(got) < 2:
    rclpy.spin_once(node, timeout_sec=1)
c, d = got["color"], got["depth"]
rgb = np.frombuffer(c.data, np.uint8).reshape(c.height, c.width, 3)
z = np.frombuffer(d.data, np.float32).reshape(d.height, d.width)
if len(sys.argv) > 1:
    from PIL import Image as PImage
    PImage.fromarray(rgb).save(sys.argv[1])

r, g, b = (rgb[..., i].astype(int) for i in range(3))
v, u = np.nonzero((r > 80) & (r > 3 * g) & (r > 3 * b))
X /= np.linalg.norm(X)
Y = Y - X * (X @ Y)
Y /= np.linalg.norm(Y)
Z = np.cross(X, Y)  # 카메라는 -Z 를 본다
f = c.height / 2 / np.tan(FOVY / 2)
zz = z[v, u]
pts = POS + np.outer((u - c.width / 2 + 0.5) / f * zz, X) - np.outer((v - c.height / 2 + 0.5) / f * zz, Y) - np.outer(zz, Z)
print("red px", len(u), "median xyz mm", np.round(np.median(pts, axis=0) * 1000).astype(int).tolist() if len(u) else None,
      "max z", round(float(pts[:, 2].max()) * 1000) if len(u) else None)
