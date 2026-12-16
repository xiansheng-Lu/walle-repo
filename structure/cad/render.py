"""轻量 z-buffer 渲染器：把 out/*.stl 渲染成 PNG（无 OpenGL 依赖）。"""
import os, sys, json, math
import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(__file__)
OUT = os.path.join(HERE, "out")
FIG = os.path.join(os.path.dirname(HERE), "figures")
os.makedirs(FIG, exist_ok=True)

PALETTE = {
    "chassis_lower": (214, 197, 160),
    "chassis_deck": (206, 189, 152),
    "torso": (222, 205, 168),
    "head": (230, 213, 176),
    "neck_fork": (150, 148, 146),
    "track_pod_L": (120, 118, 116),
    "track_pod_R": (120, 118, 116),
    "arm_L": (216, 199, 162),
    "arm_R": (216, 199, 162),
    "battery_tray": (180, 120, 70),
    "tof_bracket_L": (70, 72, 78),
    "tof_bracket_R": (70, 72, 78),
    "eye_L": (235, 238, 245),
    "eye_R": (235, 238, 245),
    "finger_L_a": (100, 100, 104),
    "finger_L_b": (100, 100, 104),
    "finger_R_a": (100, 100, 104),
    "finger_R_b": (100, 100, 104),
    "belt": (58, 58, 62),
    "pulley": (140, 140, 145),
}


def load_parts():
    parts = []
    for f in sorted(os.listdir(OUT)):
        if not f.endswith(".stl"):
            continue
        name = f[:-4]
        if name.startswith("assembly"):
            continue
        m = trimesh.load(os.path.join(OUT, f), force="mesh")
        key = name.split("_")[0] if name.startswith("belts") else name
        if name.startswith("belt"):
            col = PALETTE["belt"]
        elif name.startswith("pulley"):
            col = PALETTE["pulley"]
        else:
            col = PALETTE.get(name, (190, 190, 190))
        parts.append((name, m, col))
    return parts


def rot(yaw, pitch):
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Rx = np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]])
    return Rx @ Rz


def render(parts, yaw_deg=35, pitch_deg=22, size=(1700, 1250), center=(0, 0, 62),
           scale=7.2, light=((-0.45, 0.55, 0.70), (0.65, -0.35, 0.35))):
    W, H = size
    yaw, pitch = math.radians(yaw_deg), math.radians(pitch_deg)
    # 相机：先绕 Z 转 yaw，再俯视 pitch，正交投影到 (u, v)
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    # 视方向 d（从相机指向物体）
    d = np.array([-cp * sy, cp * cy, sp * 1.0])
    d = d / np.linalg.norm(d)
    right = np.array([cy, sy, 0.0])
    up = np.cross(d, right)
    up = up / np.linalg.norm(up)
    if up[2] < 0:
        up = -up
    c = np.array(center, dtype=float)

    zbuf = np.full((H, W), -1e18, dtype=np.float32)
    img = np.zeros((H, W, 3), dtype=np.float32)
    img[:] = np.array([248, 248, 250], dtype=np.float32) / 255.0

    L = [np.array(l, dtype=float) / np.linalg.norm(l) for l in light]
    A = 0.30
    for name, m, col in parts:
        V = np.asarray(m.vertices, dtype=np.float64) - c
        F = np.asarray(m.faces)
        P = V @ right, V @ up, V @ d          # (u, v, depth)
        u = P[0] * scale + W / 2
        v = H / 2 - P[1] * scale
        z = P[2]
        tri = F
        # 面法线（世界坐标）
        v0 = V[tri[:, 0]]
        n = np.cross(V[tri[:, 1]] - v0, V[tri[:, 2]] - v0)
        ln = np.linalg.norm(n, axis=1)
        ln[ln == 0] = 1e-9
        n = n / ln[:, None]
        base = np.array(col, dtype=np.float32) / 255.0
        shade = np.full(len(tri), A, dtype=np.float32)
        for l in L:
            shade += 0.55 * np.clip(n @ l, 0, 1) ** 1.1
        shade = np.clip(shade, 0, 1.25)[:, None]
        color = np.clip(base[None, :] * shade, 0, 1)
        # 背面剔除（法线朝视点的负方向）
        facing = (n @ (-d)) > -0.02

        uu = u[tri]
        vv = v[tri]
        zz = z[tri]
        for i in range(len(tri)):
            if not facing[i]:
                continue
            x0 = int(max(0, np.floor(uu[i].min())))
            x1 = int(min(W - 1, np.ceil(uu[i].max())))
            y0 = int(max(0, np.floor(vv[i].min())))
            y1 = int(min(H - 1, np.ceil(vv[i].max())))
            if x1 < x0 or y1 < y0:
                continue
            ax, bx, cx = uu[i]
            ay, by, cy2 = vv[i]
            den = (by - cy2) * (ax - cx) + (cx - bx) * (ay - cy2)
            if abs(den) < 1e-9:
                continue
            xs = np.arange(x0, x1 + 1) + 0.5
            ys = np.arange(y0, y1 + 1) + 0.5
            X, Y = np.meshgrid(xs, ys)
            w0 = ((by - cy2) * (X - cx) + (cx - bx) * (Y - cy2)) / den
            w1 = ((cy2 - ay) * (X - cx) + (ax - cx) * (Y - cy2)) / den
            w2 = 1 - w0 - w1
            msk = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
            if not msk.any():
                continue
            zi = w0 * zz[i][0] + w1 * zz[i][1] + w2 * zz[i][2]
            sub_z = zbuf[y0:y1 + 1, x0:x1 + 1]
            sub_i = img[y0:y1 + 1, x0:x1 + 1]
            bet = msk & (zi > sub_z)      # z 轴朝相机 → 越大越近
            if not bet.any():
                continue
            sub_z[bet] = zi[bet]
            sub_i[bet] = color[i]

    # 简易边缘柔化：不做，直接输出
    a = (np.clip(img, 0, 1) * 255).astype(np.uint8)
    return Image.fromarray(a)


def main():
    parts = load_parts()
    print("parts:", len(parts), "tris:", sum(len(p[1].faces) for p in parts))
    views = [
        ("render_iso", 300, 22),
        ("render_front", 270, 3),
        ("render_side", 0, 3),
        ("render_rear34", 120, 20),
    ]
    for name, yaw, pit in views:
        im = render(parts, yaw, pit)
        im.save(os.path.join(FIG, name + ".png"))
        print("saved", name)


if __name__ == "__main__":
    main()
