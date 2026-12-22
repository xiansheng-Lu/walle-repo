#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
WALL-E Lite 正交渲染 (软件 z-buffer), 输出:
    renders/walle_lite_iso.png          整机等轴测
    renders/walle_lite_three_view.png   前 / 侧 / 俯
    renders/walle_lite_layout.png       剖视布局 (隐藏外壳, 显示电控包络)
"""
import os
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(__file__))
import walle_lite as W

P = W.P
OUT = "renders"
os.makedirs(OUT, exist_ok=True)
LIGHT = np.array([-0.28, 0.60, 0.75])
LIGHT = LIGHT / np.linalg.norm(LIGHT)
AMBIENT, DIFFUSE = 0.42, 0.58


# ------------------------------------------------------------------ 几何收集
def collect(skip=()):
    meshes = []
    for p in W.PARTS:
        if p["id"] in skip:
            continue
        base = p["build"]()
        for inst in W.INST[p["id"]]:
            s = W.instance(base, inst).val()
            v, f = s.tessellate(0.30, 0.30)
            V = np.array([[q.x, q.y, q.z] for q in v])
            meshes.append((V[np.array(f)], np.array(p["color"])))
    # 眼睛导光片 (装饰)
    for sx in (1, -1):
        meshes.append((mesh_cyl(13.0, 2.0, sx * P["EYE_X"], 32.8, P["EYE_Z"], "Y"),
                       np.array([1.0, 0.87, 0.52])))
    return meshes


def mesh_box(l, w, h, x, y, z, color):
    x0, x1 = x - l / 2, x + l / 2
    y0, y1 = y - w / 2, y + w / 2
    z0, z1 = z - h / 2, z + h / 2
    c = np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                  [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]])
    f = [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4],
         [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]]
    return c[np.array(f)], np.array(color)


def mesh_cyl_col(d, h, x, y, z, axis, color, n=36):
    return (mesh_cyl(d, h, x, y, z, axis, n), np.array(color))


def mesh_cyl(d, h, x, y, z, axis, n=36):
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    r = d / 2
    ring = np.stack([r * np.cos(t), r * np.sin(t), np.full(n, -h / 2)], 1)
    ring2 = ring.copy()
    ring2[:, 2] = h / 2
    pts = np.vstack([ring, ring2, [[0, 0, -h / 2]], [[0, 0, h / 2]]])
    tris = []
    for i in range(n):
        j = (i + 1) % n
        tris += [[i, j, n + j], [i, n + j, n + i], [2 * n, j, i], [2 * n + 1, n + i, n + j]]
    c = pts[np.array(tris)]
    if axis == "X":
        c = c[:, :, [2, 1, 0]]
    elif axis == "Y":
        c = c[:, :, [0, 2, 1]]
    return c + np.array([x, y, z])


# ------------------------------------------------------------------ z-buffer
def render(meshes, elev, azim, size=880, ss=2, bg=(1, 1, 1), pad=0.06):
    Wd, Hd = size * ss, size * ss
    allv = np.vstack([m[0].reshape(-1, 3) for m in meshes])
    lo, hi = allv.min(0), allv.max(0)
    ctr = (lo + hi) / 2

    e, a = np.radians(elev), np.radians(azim)
    eye = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    f = -eye
    up = np.array([0, 0, 1.0])
    r = np.cross(f, up)
    r /= np.linalg.norm(r)
    u = np.cross(r, f)

    def proj(v):
        q = v - ctr
        return np.stack([q @ r, q @ u], 1), q @ f

    xy_all = []
    for tris, col in meshes:
        xy, _ = proj(tris.reshape(-1, 3))
        xy_all.append(xy)
    xy_all = np.vstack(xy_all)
    ext = (xy_all.max(0) - xy_all.min(0)).max()
    scale = (1 - 2 * pad) * min(Wd, Hd) / ext
    cx, cy = Wd / 2, Hd / 2

    zbuf = np.full((Hd, Wd), np.inf, np.float32)
    img = np.ones((Hd, Wd, 3), np.float32) * np.array(bg, np.float32)

    for tris, col in meshes:
        n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
        ln = np.linalg.norm(n, axis=1)
        ln[ln < 1e-12] = 1
        n = n / ln[:, None]
        shade = AMBIENT + DIFFUSE * np.clip(n @ LIGHT, 0, 1)
        for i in range(len(tris)):
            p = tris[i]
            xy, d = proj(p)
            X = xy[:, 0] * scale + cx
            Y = cy - xy[:, 1] * scale
            x0, x1 = int(max(0, np.floor(X.min()))), int(min(Wd - 1, np.ceil(X.max())))
            y0, y1 = int(max(0, np.floor(Y.min()))), int(min(Hd - 1, np.ceil(Y.max())))
            if x1 <= x0 or y1 <= y0:
                continue
            px = np.arange(x0, x1 + 1) + 0.5
            py = np.arange(y0, y1 + 1) + 0.5
            PX, PY = np.meshgrid(px, py)
            (ax_, ay), (bx_, by), (cx_, cy_) = (X[0], Y[0]), (X[1], Y[1]), (X[2], Y[2])
            den = (by - cy_) * (ax_ - cx_) + (cx_ - bx_) * (ay - cy_)
            if abs(den) < 1e-12:
                continue
            w0 = ((by - cy_) * (PX - cx_) + (cx_ - bx_) * (PY - cy_)) / den
            w1 = ((cy_ - ay) * (PX - cx_) + (ax_ - cx_) * (PY - cy_)) / den
            w2 = 1 - w0 - w1
            m = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
            if not m.any():
                continue
            zz = w0 * d[0] + w1 * d[1] + w2 * d[2]
            sub = zbuf[y0:y1 + 1, x0:x1 + 1]
            hit = m & (zz < sub)
            if not hit.any():
                continue
            sub[hit] = zz[hit]
            img[y0:y1 + 1, x0:x1 + 1][hit] = np.clip(col * shade[i], 0, 1)
    im = Image.fromarray((img * 255).astype(np.uint8)).resize((size, size), Image.LANCZOS)
    return im


def save(im, path):
    im.save(path)
    print("saved", path)


def three_view():
    ms = collect()
    views = [(0, 90, "front"), (0, 0, "side"), (89.9, 90, "top")]
    ims = [render(ms, e, a, size=520) for e, a, _ in views]
    canvas = Image.new("RGB", (520 * 3 + 20, 520), "white")
    for i, im in enumerate(ims):
        canvas.paste(im, (i * 530, 0))
    save(canvas, f"{OUT}/walle_lite_three_view.png")


def iso():
    save(render(collect(), 16, 112, size=900), f"{OUT}/walle_lite_iso.png")
    save(render(collect(), 10, 152, size=760), f"{OUT}/walle_lite_iso_front.png")


def layout():
    G = (0.34, 0.58, 0.78)
    Y = (0.92, 0.66, 0.16)
    R = (0.78, 0.26, 0.26)
    GY = (0.52, 0.52, 0.52)
    ms = collect(skip=("P02", "P06"))
    ms += [
        mesh_box(2, 48, 25.4, 23, -14, 51.7, G),       # 主控模组立装 (右内壁)
        mesh_box(2, 36, 17, -23.2, 24, 48.5, G),       # MT3608 立贴左壁
        mesh_box(27, 19, 5, 0, -30, 48.6, G),          # IP2312 平贴 (0,-30)
        mesh_box(2, 21, 21, -23.2, -7.5, 50.5, G),     # DRV8833 立贴左壁
        mesh_box(12.2, 23, 29, 0, 17, 60.5, Y),         # yaw MG90S
        mesh_box(29, 23, 12.2, 0, 17, 84, Y),           # pitch MG90S
        mesh_box(26, 12, 10, 21, 0, 11.5, GY),         # N20 右
        mesh_box(26, 12, 10, -21, 0, 11.5, GY),        # N20 左
        mesh_cyl_col(18.4, 65, 0, -7, 33, "Y", R),         # 18650
        mesh_cyl_col(28, 13, 0, 37, 45, "Y", GY),          # Ø28 喇叭
        mesh_box(32, 14, 8, 16, 41, 11, G),            # TCRT5000 右
        mesh_box(32, 14, 8, -16, 41, 11, G),           # TCRT5000 左
        mesh_box(12, 10, 3, 0, 40.5, 60, G),           # INMP441
        mesh_box(2, 22, 16, 23.2, 23, 54, G),           # MAX98357A 右壁
        mesh_cyl_col(10, 16, -16, -14, 54.5, "Z", GY),  # 2200uF
    ]
    save(render(ms, 16, 118, size=900), f"{OUT}/walle_lite_layout.png")




def clip_x(meshes, x0=0.0):
    """保留 x <= x0 的部分 (剖切)。"""
    out = []
    for tris, col in meshes:
        keep = []
        tlist = []
        for f in tris:
            for i in range(1, len(f) - 1):
                tlist.append(np.array([f[0], f[i], f[i + 1]]))
        for t in tlist:
            inside = t[:, 0] <= x0
            if inside.all():
                keep.append(t)
            elif not inside.any():
                continue
            else:
                # 逐边插值
                pts = []
                for i in range(3):
                    a, b = t[i], t[(i + 1) % 3]
                    if a[0] <= x0:
                        pts.append(a)
                    if (a[0] - x0) * (b[0] - x0) < 0:
                        r = (x0 - a[0]) / (b[0] - a[0])
                        pts.append(a + r * (b - a))
                for i in range(1, len(pts) - 1):
                    keep.append(np.stack([pts[0], pts[i], pts[i + 1]]).reshape(3, 3))
        if keep:
            arr = np.stack([np.asarray(k).reshape(3, 3) for k in keep])
            out.append((arr, col))
    return out


def section():
    G = (0.30, 0.55, 0.80)     # 电控
    O = (0.90, 0.55, 0.15)     # 电源模块
    Y = (0.95, 0.78, 0.20)     # 舵机
    R = (0.80, 0.28, 0.28)     # 电池
    GN = (0.25, 0.65, 0.45)    # 喇叭
    GY = (0.55, 0.55, 0.58)    # 电机/IR
    ms = collect()
    ms += [
        mesh_box(2, 48, 25.4, 23, -14, 51.7, G),
        mesh_box(2, 36, 17, -23.2, 24, 48.5, O),
        mesh_box(27, 19, 5, 0, -30, 48.6, O),
        mesh_box(2, 21, 21, -23.2, -7.5, 50.5, G),
        mesh_box(12.2, 23, 29, 0, 17, 60.5, Y),
        mesh_box(29, 23, 12.2, 0, 17, 84, Y),
        mesh_box(26, 12, 10, 21, 0, 11.5, GY),
        mesh_box(26, 12, 10, -21, 0, 11.5, GY),
        mesh_cyl_col(18.4, 65, 0, -7, 33, "Y", R),
        mesh_cyl_col(28, 13, 0, 37, 45, "Y", GN),
        mesh_box(32, 14, 8, 16, 41, 11, GY),
        mesh_box(32, 14, 8, -16, 41, 11, GY),
        mesh_box(12, 10, 3, 0, 40.5, 60, G),
    ]
    save(render(clip_x(ms, 0.0), 16, 34, size=900), f"{OUT}/walle_lite_layout.png")


if __name__ == "__main__":
    which = sys.argv[1] if len(sys.argv) > 1 else "all"
    if which in ("all", "3v"):
        three_view()
    if which in ("all", "iso"):
        iso()
    if which in ("all", "layout"):
        layout()
        section()
