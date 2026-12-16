"""工程图：三视图 / 侧剖分区 / ToF 光斑几何 / 颈部扫掠包络 / 俯视布局。"""
import os, math, json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import Rectangle, Circle, Polygon, FancyArrowPatch, Arc, Wedge
import walle_params as P

for f in ("NotoSansCJK-Regular.ttc",):
    fm.fontManager.addfont(os.path.join("/usr/share/fonts/opentype/noto", f))
plt.rcParams["font.family"] = "Noto Sans CJK JP"
plt.rcParams["axes.unicode_minus"] = False
plt.rcParams["font.size"] = 9

FIG = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "figures")
os.makedirs(FIG, exist_ok=True)
C = dict(body="#d9c9a3", dark="#4a4a4e", acc="#b0895a", red="#c0392b", blue="#2b6cb0",
         grey="#8a8a8a", light="#f2ede0")


def dim(ax, p1, p2, text, off=0, horiz=True, color="#333", fs=8):
    """简单尺寸标注"""
    (x1, y1), (x2, y2) = p1, p2
    ax.annotate("", xy=(x2, y2), xytext=(x1, y1),
                arrowprops=dict(arrowstyle="<->", lw=0.8, color=color, shrinkA=0, shrinkB=0))
    ax.text((x1 + x2) / 2, (y1 + y2) / 2 + (2 if horiz else 0), text,
            ha="center", va="bottom" if horiz else "center", fontsize=fs, color=color,
            rotation=0 if horiz else 90,
            bbox=dict(fc="white", ec="none", pad=0.8, alpha=0.85))


# ------------------------------------------------------------------ 图1 三视图
def fig_views():
    fig = plt.figure(figsize=(11.2, 8.2))
    gs = fig.add_gridspec(2, 2, height_ratios=[1.25, 1], hspace=0.18, wspace=0.12)

    # --- 正视图
    ax = fig.add_subplot(gs[0, 0])
    ax.set_title("正视图（前脸 / 眼窝 / 履带 / 手臂）", fontsize=10)
    # 履带（两条）
    for s in (1, -1):
        ax.add_patch(Rectangle((s * 38 - (12 if s > 0 else 0), 0), 12, 23, fc=C["dark"], ec="k", lw=0.6))
        ax.add_patch(Circle((0, 0), 12, fc="none", ec="none"))
    ax.add_patch(Rectangle((-33, 6), 66, 18, fc=C["body"], ec="k", lw=0.8))         # 下壳
    ax.add_patch(Rectangle((-42, 24), 84, 21.5, fc=C["body"], ec="k", lw=0.8))      # 甲板
    ax.add_patch(Rectangle((-42, 45.5), 84, 42.5, fc=C["light"], ec="k", lw=0.8))   # 躯干
    for s in (1, -1):                                                                # 手臂
        ax.add_patch(Rectangle((s * 42 - (6 if s > 0 else 0), 25), 6, 45, fc=C["body"], ec="k", lw=0.6))
        ax.add_patch(Rectangle((s * 42 - (6 if s > 0 else 0), 22), 6, 3, fc=C["dark"], ec="k", lw=0.5))
    for s in (1, -1):                                                                # 颈叉
        ax.add_patch(Rectangle((s * 17.5 - (6 if s > 0 else 0), 88), 6, 19, fc=C["grey"], ec="k", lw=0.5))
    ax.add_patch(Rectangle((-33, 94), 66, 36, fc=C["light"], ec="k", lw=0.9))        # 头
    for s in (1, -1):
        ax.add_patch(Circle((s * 18, 116), 12, fc="white", ec=C["dark"], lw=1.0))
        ax.add_patch(Circle((s * 18, 116), 7, fc="#22252b", ec=C["dark"], lw=0.5))
    ax.add_patch(Circle((0, 104.5), 4, fc="#22252b", ec=C["dark"], lw=0.5))
    for s in (1, -1):                                                                # 喇叭格栅
        ax.add_patch(Circle((s * 24, 70), 8, fc="none", ec=C["grey"], ls=":", lw=0.8))
    ax.plot([-33, 33], [130, 130], color="#333", lw=0.6)
    dim(ax, (-50, -14), (50, -14), "100（履带外缘）")
    dim(ax, (-33, 133), (33, 133), "66 头宽", fs=7)
    ax.annotate("", xy=(42, 142), xytext=(-42, 142),
                arrowprops=dict(arrowstyle="<->", lw=0.8, color=C["red"]))
    ax.text(0, 143, "84 躯干外宽", ha="center", fontsize=7, color=C["red"])
    dim(ax, (56, 0), (56, 130), "130", horiz=False)
    for yy, t in [(116, "眼心 Z116"), (104.5, "摄像头 Z104.5"), (70, "肩轴 Z68")]:
        ax.plot([33, 44], [yy, yy], color=C["blue"], lw=0.5, ls=":")
        ax.text(45, yy, t, fontsize=7, va="center", color=C["blue"])
    ax.set_xlim(-66, 80)
    ax.set_ylim(-22, 152)
    ax.set_aspect("equal")
    ax.axis("off")

    # --- 侧视图
    ax = fig.add_subplot(gs[0, 1])
    ax.set_title("侧视图（Z 向分区 / 模块布局，单位 mm）", fontsize=10)
    zones = [(0, 6, "#f7f7f7", "离地 6"), (6, 8, "#cfcfcf", ""), (8, 22, "#e8d7b0", "电池 14"),
             (22, 45.5, "#efe6cf", "电子层"), (45.5, 88, "#f7f4ec", "躯干"),
             (88, 94, "#e2e2e2", "颈"), (94, 130, "#fbf8f0", "头")]
    for z0, z1, col, lab in zones:
        ax.add_patch(Rectangle((-65, z0), 130, z1 - z0, fc=col, ec="none"))
        if lab:
            ax.text(-63, (z0 + z1) / 2, lab, fontsize=7, va="center", color="#555")
    ax.add_patch(Rectangle((-63, 6), 126, 18, fc="none", ec="k", lw=0.8))
    ax.add_patch(Rectangle((-63, 24), 126, 21.5, fc="none", ec="k", lw=0.8))
    ax.add_patch(Rectangle((-58, 45.5), 116, 42.5, fc="none", ec="k", lw=0.8))
    ax.add_patch(Rectangle((-27, 94), 54, 36, fc="none", ec="k", lw=0.9))
    # 履带
    ax.add_patch(Rectangle((-60, 0), 120, 23, fc=C["dark"], ec="k", lw=0.6, alpha=0.9))
    # N20
    ax.add_patch(Rectangle((-46, 6.5), 38, 10, fc=C["grey"], ec="k", lw=0.6))
    ax.text(-27, 11.5, "N20", fontsize=7, ha="center", va="center", color="white")
    # 电池
    ax.add_patch(Rectangle((-56, 8.5), 55, 14, fc=C["acc"], ec="k", lw=0.6))
    ax.text(-28, 15.5, "3000mAh 55×35×14", fontsize=7, ha="center", va="center", color="white")
    # 主控 PCB
    ax.add_patch(Rectangle((-44, 30), 88, 1.6, fc="#2f6f3f", ec="k", lw=0.5))
    ax.text(0, 27.5, "主控 88×52 @Z30", fontsize=7)
    # 手臂
    ax.add_patch(Rectangle((13, 25), 18, 45, fc=C["body"], ec="k", lw=0.6, alpha=0.9))
    ax.text(22, 46, "臂", fontsize=7)
    # 肩舵机 / 颈舵机
    ax.add_patch(Rectangle((16, 57), 12.2, 22.8, fc=C["red"], ec="k", lw=0.5, alpha=0.75))
    ax.text(22, 68, "J5", fontsize=6, ha="center", va="center", color="white")
    ax.add_patch(Rectangle((-4, 58.5), 12.2, 29.5, fc=C["red"], ec="k", lw=0.5, alpha=0.75))
    ax.text(2, 72, "J1", fontsize=6, ha="center", va="center", color="white")
    ax.add_patch(Rectangle((-4.5, 93), 22, 9.5, fc="#c9c9c9", ec="k", lw=0.5))
    ax.text(8, 97, "J2", fontsize=6, ha="center", va="center")
    # 头内件
    ax.add_patch(Rectangle((10, 100), 12, 24, fc="#cfe3f5", ec="k", lw=0.5))
    ax.text(16, 112, "相机", fontsize=6, ha="center")
    ax.add_patch(Circle((18, 116), 12, fc="none", ec=C["dark"], lw=1.0))
    ax.plot([26.5, 26.5], [104, 128], color=C["dark"], lw=1.0)
    ax.text(-26, 112, "头壳 66×54×36", fontsize=7)
    dim(ax, (-76, 0), (-76, 130), "130", horiz=False)
    dim(ax, (-70, 6), (-70, 45.5), "39.5", horiz=False, color=C["red"], fs=6)
    dim(ax, (-64, 8), (-64, 45.5), "37.5", horiz=False, color=C["blue"], fs=6)
    dim(ax, (-65, -10), (65, -10), "130（含保险杠）")
    ax.set_xlim(-86, 64)
    ax.set_ylim(-24, 134)
    ax.set_aspect("equal")
    ax.axis("off")

    # --- 俯视图
    ax = fig.add_subplot(gs[1, 0])
    ax.set_title("俯视图（履带 / 电池 / 主板 / ToF 光斑）", fontsize=10)
    ax.add_patch(Rectangle((-63, -42), 126, 84, fc=C["light"], ec="k", lw=0.8))
    for s_ in (1, -1):
        ax.add_patch(Rectangle((-60, s_ * 50 - (12 if s_ > 0 else 0)), 120, 12,
                               fc=C["dark"], ec="k", lw=0.5))
    ax.add_patch(Rectangle((-56, -19), 55, 38, fc=C["acc"], ec="k", lw=0.6))
    ax.text(-28, 0, "电池", fontsize=7, ha="center", va="center", color="white")
    ax.add_patch(Rectangle((-44, -26), 88, 52, fc="#d7ead9", ec="#2f6f3f", lw=0.6))
    ax.text(0, 6, "主控 PCB 88×52", fontsize=7, ha="center")
    ax.text(0, -8, "（电池在其下方）", fontsize=6, ha="center", color="#555")
    for s_ in (1, -1):
        ax.add_patch(Circle((P.TOF_X, P.TOF_Y * s_), 2.2, fc="k"))
        ax.plot([P.TOF_X, 107], [P.TOF_Y * s_, P.TOF_Y * s_], color=C["red"], lw=0.7, ls="--")
        ax.add_patch(Circle((107, P.TOF_Y * s_), 3.0, fc="none", ec=C["red"], lw=0.9))
        ax.text(109, P.TOF_Y * s_ + 5, "光斑 ⌀6", fontsize=6, color=C["red"], ha="left")
    ax.plot([P.X_FRONT, P.X_FRONT], [-44, 44], color="k", lw=1.0)
    ax.text(P.X_FRONT + 2, 46, "车体前缘 +65", fontsize=6.5)
    dim(ax, (P.X_FRONT, 62), (107, 62), "42 光斑", fs=7)
    dim(ax, (-65, -52), (65, -52), "130")
    dim(ax, (72, -50), (72, 50), "100", horiz=False)
    ax.set_xlim(-72, 118)
    ax.set_ylim(-60, 70)
    ax.set_aspect("equal")
    ax.axis("off")

    # --- 模块表
    ax = fig.add_subplot(gs[1, 1])
    ax.axis("off")
    rows = [["模块", "位置（X,Y,Z 范围）", "质量"],
            ["头部总成", "X −27~27, Y ±33, Z 94~130", "61 g"],
            ["颈（J1/J2+叉）", "X −4~10, Y ±24, Z 58~107", "26 g"],
            ["躯干（板/音腔/肩）", "X ±58, Y ±42, Z 45.5~88", "72 g"],
            ["底盘上甲板", "X ±63, Y ±42, Z 24~45.5", "52 g"],
            ["底盘下壳+电池仓", "X ±65, Y ±33, Z 6~24", "35 g"],
            ["履带侧舱 ×2 + 带轮", "Y 33~50, X ±60, Z 0~23", "62 g"],
            ["双臂 + 夹爪", "X 12~32, Y 42~48, Z 22~78", "22 g"],
            ["电池 3000mAh", "X −56~−1, Y ±19, Z 8.5~22.5", "55 g"]]
    tb = ax.table(cellText=rows[1:], colLabels=rows[0], loc="center", cellLoc="left")
    tb.auto_set_font_size(False)
    tb.set_fontsize(7.2)
    tb.scale(1, 1.55)
    for j in range(3):
        tb[0, j].set_facecolor("#e8e2d0")
        tb[0, j].set_text_props(weight="bold")
    ax.set_title("模块占位（M0 冻结）", fontsize=10)

    fig.savefig(os.path.join(FIG, "fig_views.png"), dpi=170, bbox_inches="tight",
                facecolor="white")
    plt.close(fig)


# ------------------------------------------------------------------ 图2 ToF 光斑
def fig_tof():
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.4),
                                  gridspec_kw=dict(width_ratios=[1.5, 1]))
    h, tilt = P.TOF_Z, P.TOF_TILT
    d = h / math.tan(math.radians(tilt))
    spot_x = P.X_FRONT + (d - (P.X_FRONT - P.TOF_X))
    ax.plot([-20, 118], [0, 0], color="#555", lw=2)
    ax.add_patch(Rectangle((P.TOF_X - 4, h - 5), 8, 6, fc=C["dark"]))
    ax.plot([P.TOF_X], [h], "o", color=C["red"], ms=4)
    ax.text(20, 41, "VL53L1X 镜头 (47, 28)", fontsize=7, ha="left")
    ax.plot([P.TOF_X, spot_x], [h, 0], color=C["red"], lw=1.3)
    # FOV ±13.5°，裁剪到画面
    for sgn, lab in ((1, "上缘 11.5°"), (-1, "下缘 38.5°")):
        ang = math.radians(tilt + sgn * 13.5)
        x_end = min(118, P.TOF_X + h / math.tan(ang))
        ax.plot([P.TOF_X, x_end], [h, h - (x_end - P.TOF_X) * math.tan(ang)],
                color=C["red"], lw=0.6, ls="--")
        ax.text(x_end - 1, 2, lab, fontsize=6, rotation=-18, ha="right", color=C["red"])
    ax.plot([spot_x], [0], "o", color=C["red"], ms=6)
    ax.annotate(f"光斑 {spot_x - P.X_FRONT:.1f}", xy=(spot_x, 0), xytext=(spot_x + 1, 20),
                fontsize=8.5, color=C["red"],
                arrowprops=dict(arrowstyle="->", color=C["red"], lw=0.8))
    ax.plot([P.X_FRONT, P.X_FRONT], [0, 36], color="k", lw=1.0)
    ax.text(P.X_FRONT + 1.5, 32, "车体前缘 65", fontsize=7, ha="left")
    ax.plot([P.BELT_FRONT_X, P.BELT_FRONT_X], [0, 26], color=C["blue"], lw=0.9, ls="-.")
    ax.text(P.BELT_FRONT_X - 2, 25, "接地点 60", fontsize=7, ha="right", color=C["blue"])
    ax.annotate("", xy=(spot_x, -4), xytext=(spot_x - 4.67, -4),
                arrowprops=dict(arrowstyle="<->", color="k", lw=0.9))
    ax.text(spot_x - 2.3, -7, "制动 4.7", fontsize=6.5, ha="center", va="top")
    ax.add_patch(Rectangle((59.5, 12), 5.5, 14, fc="none", ec=C["blue"], lw=0.9, ls="--"))
    ax.text(74, 9, "下巴出光槽 Z12~26", fontsize=6.5, ha="left", color=C["blue"])
    dim(ax, (P.TOF_X, 40), (P.X_FRONT, 40), "18", fs=8)
    ax.annotate("", xy=(P.TOF_X - 7, h), xytext=(P.TOF_X - 7, 0),
                arrowprops=dict(arrowstyle="<->", lw=0.9))
    ax.text(P.TOF_X - 10.5, h / 2, "h=28", rotation=90, va="center", ha="right", fontsize=7.5)
    ax.text(P.TOF_X + 1, h / 2 + 1, "25°", fontsize=7, color=C["red"])
    ax.annotate("", xy=(P.TOF_X, h - 6), xytext=(P.TOF_X + 13, h - 6),
                arrowprops=dict(arrowstyle="-", lw=0.5, ls=":"))
    ax.text(P.TOF_X + 12, h - 9, "d=60", fontsize=6.5, va="center", color="#666")
    ax.set_xlim(-22, 120)
    ax.set_ylim(-12, 48)
    ax.set_aspect("equal")
    ax.set_title("光轴下俯 25°、镜头高 28mm → 光斑落在前缘前 42mm", fontsize=9.5)
    ax.axis("off")

    # 右：公差带
    ax2.axhline(0, color="#888", lw=1.0)
    ax2.add_patch(Rectangle((103, -3), 7, 6, fc="#e8f5e9", ec="#2e7d32"))
    ax2.text(106.5, 5.5, "允许带 38~45", fontsize=7.5, ha="center", color="#2e7d32")
    for xx, lab, col in [(40.6 + 65, "40.6", C["blue"]), (42.0 + 65, "42.0", C["red"]),
                         (43.5 + 65, "43.5", C["blue"])]:
        ax2.plot([xx, xx], [-5, 3], color=col, lw=1.2, ls="-" if col == C["red"] else "--")
        ax2.text(xx, 7, lab, fontsize=7, ha="center", color=col)
    ax2.plot([65 + 30, 65 + 50], [-8, -8], color="#333", lw=0.6)
    for xx in (65 + 38, 65 + 45):
        ax2.plot([xx, xx], [-9.5, -6.5], color="#333", lw=0.6)
        ax2.text(xx, -11.5, str(xx - 65), fontsize=6.5, ha="center")
    ax2.text(65 + 44, -14.5, "光斑位置 (mm，自车体前缘)", fontsize=6.5, ha="center")
    ax2.set_xlim(103, 112)
    ax2.set_ylim(-17, 12)
    ax2.set_title("公差扇：h±0.6 / θ±0.5° → 40.6~43.5mm", fontsize=9)
    ax2.axis("off")
    fig.savefig(os.path.join(FIG, "fig_tof.png"), dpi=170, bbox_inches="tight", facecolor="white")
    plt.close(fig)


# ------------------------------------------------------------------ 图3 颈部扫掠
def fig_neck():
    fig, ax = plt.subplots(figsize=(7.4, 6.0))
    Za = P.NECK_PITCH_Z
    ax.axhline(88, color="k", lw=1.4)
    ax.axhline(86, color=C["blue"], lw=0.9, ls="--")
    ax.text(-40, 88.7, "躯干顶面 88", fontsize=7)
    ax.text(-40, 84.6, "颈部浅盘 86", fontsize=7, color=C["blue"])
    outline = [(-9, 94), (17, 94), (17, 100), (27, 100), (27, 130),
               (-27, 130), (-27, 106), (-18, 106), (-18, 100), (-9, 100)]
    for pitch, col, al in [(0, "#333", 0.16), (30, C["red"], 0.13), (-20, "#2e7d32", 0.13)]:
        th = math.radians(pitch)
        pts = []
        for (x, z) in outline:
            dx, dz = x - P.NECK_X, z - Za
            pts.append((P.NECK_X + dx * math.cos(th) - dz * math.sin(th),
                        Za + dx * math.sin(th) + dz * math.cos(th)))
        ax.add_patch(Polygon(pts, closed=True, fc=col, ec=col, lw=1.1, alpha=al + 0.35))
        ax.plot([p[0] for p in pts] + [pts[0][0]], [p[1] for p in pts] + [pts[0][1]],
                color=col, lw=0.9, label=f"{pitch:+d}°")
    ax.plot([P.NECK_X], [Za], "o", color=C["red"], ms=5)
    ax.text(P.NECK_X + 2, Za + 2, "J2 俯仰轴 (2, 107)", fontsize=7, color=C["red"])
    ax.plot([P.NECK_X, P.NECK_X], [88, 107], color=C["grey"], lw=0.8, ls=":")
    for s_ in (1, -1):
        ax.add_patch(Rectangle((P.NECK_X - 6, 88), 16, 19, fc="#cccccc", ec=C["grey"],
                               lw=0.6, alpha=0.45))
    ax.annotate("+30°：壳后下角 → 最小间隙 3.1mm", xy=(-31.5, 89.2), xytext=(-46, 76),
                fontsize=7.5, color=C["red"],
                arrowprops=dict(arrowstyle="->", color=C["red"], lw=0.7))
    ax.annotate("−20°：颈圈前下角 → 3.4mm", xy=(12.5, 89.5), xytext=(6, 76),
                fontsize=7.5, color="#2e7d32",
                arrowprops=dict(arrowstyle="->", color="#2e7d32", lw=0.7))
    ax.set_xlim(-48, 42)
    ax.set_ylim(72, 134)
    ax.set_aspect("equal")
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Z (mm)")
    ax.set_title("颈部俯仰扫掠包络（−20°~+30°，全程最小间隙 3.1mm）", fontsize=9.5)
    ax.legend(fontsize=8, loc="upper left")
    ax.grid(alpha=0.25, lw=0.4)
    fig.savefig(os.path.join(FIG, "fig_neck.png"), dpi=170, bbox_inches="tight", facecolor="white")
    plt.close(fig)


# ------------------------------------------------------------------ 图4 主控板/装配分块 + 走线
def fig_service():
    fig, ax = plt.subplots(figsize=(10.2, 5.0))
    ax.set_title("装配分层与快拆路径（4 层模块化）", fontsize=10)
    layers = [(6, 24, "L1 底盘下壳（电池/电机/ToF）", C["acc"]),
              (24, 45.5, "L2 上甲板（主控 PCB / 电源 / 传感器）", "#7fb27f"),
              (45.5, 88, "L3 躯干（音腔/肩舵机/颈部 J1）", "#c8b98a"),
              (88, 130, "L4 头颈总成（J2/眼/相机/麦）", "#e2d3ae")]
    for z0, z1, lab, col in layers:
        ax.add_patch(Rectangle((0, z0), 3, z1 - z0, fc=col, ec="k", lw=0.8))
        ax.text(4.5, (z0 + z1) / 2, lab, fontsize=9, va="center")
        ax.annotate("", xy=(9, (z0 + z1) / 2), xytext=(6, (z0 + z1) / 2),
                    arrowprops=dict(arrowstyle="<->", lw=0.8))
    notes = [
        (24, "M3×4 从底部拆 → 换电池托盘"),
        (45.5, "M3×4 从上方拆 → 整层电子可取出"),
        (88, "M2×4 → 躯干上盖/头颈整体拆下"),
        (107, "拔 2 芯舵机线 + 4 芯 I2S → 头 90s 拆装"),
    ]
    for z, t in notes:
        ax.text(10.5, z, "◀ " + t, fontsize=8, va="center", color=C["red"])
    ax.set_xlim(0, 60)
    ax.set_ylim(0, 136)
    ax.axis("off")
    fig.savefig(os.path.join(FIG, "fig_service.png"), dpi=170, bbox_inches="tight", facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    fig_views()
    fig_tof()
    fig_neck()
    fig_service()
    print("figures ok")
