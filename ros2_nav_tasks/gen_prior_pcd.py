#!/usr/bin/env python3
"""从 rmuc_2025.pgm 挤出墙体+地面，生成 map 系先验点云供 small_gicp 定位。"""
import numpy as np
from PIL import Image

MAP = "/home/mingchao/Documents/Qoder/2026-12-15/f4cc807c/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation/rmuc_2025.pgm"
OUT = "/home/mingchao/Documents/Qoder/2026-12-28/532ce222/rmuc_2025_prior.pcd"
RES = 0.05
ORIGIN = (-3.58, -9.44)

im = np.array(Image.open(MAP))
h, w = im.shape
rows, cols = np.nonzero(im < 100)
xs = ORIGIN[0] + (cols + 0.5) * RES
ys = ORIGIN[1] + (h - 1 - rows + 0.5) * RES

pts = []
for z in np.arange(0.05, 1.25, 0.1):
    pts.append(np.column_stack([xs, ys, np.full(len(xs), z)]))

frows, fcols = np.nonzero(im > 200)
sel = (frows % 4 == 0) & (fcols % 4 == 0)
gx = ORIGIN[0] + (fcols[sel] + 0.5) * RES
gy = ORIGIN[1] + (h - 1 - frows[sel] + 0.5) * RES
pts.append(np.column_stack([gx, gy, np.zeros(len(gx))]))

cloud = np.concatenate(pts).astype(np.float32)
header = (
    "# .PCD v0.7 - Point Cloud Data file format\n"
    "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
    f"WIDTH {len(cloud)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
    f"POINTS {len(cloud)}\nDATA binary\n"
)
with open(OUT, "wb") as f:
    f.write(header.encode())
    f.write(cloud.tobytes())
print(f"wrote {len(cloud)} points to {OUT}")