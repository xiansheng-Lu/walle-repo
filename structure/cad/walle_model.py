"""
桌面级瓦力 · 结构 v1.0 参数化模型（M0）
运行： python walle_model.py
输出： out/*.step, out/*.stl, out/assembly.step, out/_mass.json
说明： 尺寸来自 walle_params.py；单位 mm；X前 Y左 Z上，原点=投影中心地面交点。
      本版为"M0 整机外形 + 关键件"：包络与安装面真实，内部特征按接口预留。
"""
import os, json
import cadquery as cq
import walle_params as P

OUT = os.path.join(os.path.dirname(__file__), "out")
os.makedirs(OUT, exist_ok=True)


def box(x0, x1, y0, y1, z0, z1):
    return (cq.Workplane("XY")
            .box(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0), centered=False)
            .translate((min(x0, x1), min(y0, y1), min(z0, z1))))


def hole_x(y, z, r, x0, length):
    """沿 X 方向的圆柱孔：在 YZ 面画圆，沿 +X 拉伸后平移"""
    return cq.Workplane("YZ").center(y, z).circle(r).extrude(length).translate((x0, 0, 0))


def hole_z(x, y, r, z0, length):
    return cq.Workplane("XY").center(x, y).circle(r).extrude(length).translate((0, 0, z0))


def stud(x, y, z0, h, d=4.5, hole=2.1):
    s = box(x - d / 2, x + d / 2, y - d / 2, y + d / 2, z0, z0 + h)
    return s.cut(box(x - hole / 2, x + hole / 2, y - hole / 2, y + hole / 2, z0 + 1.0, z0 + h + 1))


# ============================================================ 1 底盘下壳
def chassis_lower():
    b = box(-65, 65, -36, 36, 6, 24)
    b = b.edges("|Z").fillet(6)
    b = b.edges("<Z").fillet(2.5)
    b = b.cut(box(-63.2, 63.2, -34, 34, 8, 24.5))          # 内腔，顶面 24 敞开接甲板
    b = b.union(box(-63, -2, 19, 22, 8, 11))               # 电池导轨 L
    b = b.union(box(-63, -2, -22, -19, 8, 11))             # 电池导轨 R
    b = b.cut(box(-66, -59, -20, 20, 9, 22.5))             # 电池后抽出口
    b = b.cut(box(-47, -7, 24.2, 34.5, 5.5, 17))           # 电机井（左右各一）
    b = b.cut(box(-47, -7, -34.5, -24.2, 5.5, 17))
    b = b.cut(box(59.5, 66, 16, 34, 12, 26))               # 下巴开槽（ToF 出光）
    b = b.cut(box(59.5, 66, -34, -16, 12, 26))
    b = b.cut(box(-66, -59, -34, -30, 12, 20))             # 后部走线口
    return b


# ============================================================ 2 上甲板
def chassis_deck():
    b = box(-63, 63, -P.DECK_HALF_W, P.DECK_HALF_W, 24, 45.5)
    b = b.edges("|Z").fillet(8)
    b = b.cut(box(-61.2, 61.2, -42, 42, 27.0, 43.5))
    # 地板减重：4 个大减重腔（保 1.5mm 蒙皮 + 井字筋）
    for sx in (-1, 1):
        for sy in (-1, 1):
            b = b.cut(box(sx * 30 - 20, sx * 30 + 20, sy * 20 - 13, sy * 20 + 13, 25.5, 27.2))
    b = b.cut(box(-4, 4, -42, 42, 25.5, 27.2))
    b = b.cut(box(-61, 61, -4, 4, 25.5, 27.2))
    b = b.cut(box(-45, 45, -28, 28, 43, 46))               # 顶部大检修口
    for yy in (P.TOF_Y, -P.TOF_Y):                          # ToF 出光窗（斜穿）
        b = b.cut(box(53, 63.5, yy - 9, yy + 9, 22.5, 27.5))
        b = b.union(box(42, 50, yy - 13, yy - 10.5, 26.2, 34))
        b = b.union(box(42, 50, yy + 10.5, yy + 13, 26.2, 34))
    for sx in (-1, 1):                                      # PCB 立柱 80×44
        for sy in (-1, 1):
            b = b.union(stud(sx * 40, sy * 22, 26.2, 4.0))
    b = b.cut(box(-36, -24, -6, 6, 23, 26.5))               # 电源线过孔
    b = b.cut(box(20, 34, -6, 6, 23, 26.5))                 # 传感器线过孔
    for sx in (-1, 1):                                      # 与下壳连接螺钉
        for sy in (-1, 1):
            b = b.cut(hole_z(sx * 55, sy * 30, 1.6, 24, 22))
    return b


# ============================================================ 3 履带侧舱
def track_pod(side=1):
    y0, y1 = 34.0, 38.0
    b = box(-59.5, 59.5, y0, y1, 1.0, 22.0)
    b = b.edges("|Y").fillet(2)
    for xx in (P.AXLE_X, -P.AXLE_X, 0.0):
        b = b.cut(hole_x(0, 0, 0, 0, 1)) if False else b.cut(
            cq.Workplane("XZ").center(xx, P.AXLE_Z).circle(3.5).extrude(-8)
            .translate((0, y0 - 1, 0)))
    for xx in (-32, 32):
        b = b.cut(box(xx - 12, xx + 12, y0 + 1, y1 + 1, 4, 19))
    b = b.union(box(-50, 50, 33, 34, 6, 20))                # 与下壳连接耳
    b = b.cut(box(-46, 46, 32.5, 36, 9, 17))
    b = b.union(box(-52, 52, 36, 38, 21.0, 23.2))           # 履带上挡边
    if side < 0:
        b = b.mirror("XZ")
    return b


# ============================================================ 4 躯干壳体
def torso():
    b = box(-58, 58, -P.TORSO_HALF_W, P.TORSO_HALF_W, 45.5, 88)
    b = b.edges("|Z").fillet(10)
    b = b.cut(box(-56, 56, -42, 42, 47, 89))
    b = b.union(box(-56, 56, -42, 42, 84, 88))
    b = b.cut(box(-33, 37, -33, 33, 86, 88.5))             # 颈部浅盘（-2mm）
    b = b.cut(hole_z(P.NECK_X, 0, 16, 85.5, 4))
    for sy in (1, -1):                                      # 肩舵机穿墙孔
        b = b.cut(box(13.7, 25.9, sy * 41.5, sy * 44.5, 56.6, 79.4))
    for sy in (1, -1):                                      # 音腔
        b = b.cut(box(26, 55, sy * 9, sy * 39, 58, 86))
    for sy in (1, -1):                                      # 前格栅（Ø26 出声孔）
        b = b.cut(hole_x(sy * 24, 70, 13, 54, 6))
    for sx in (-1, 1):                                      # 与甲板连接过孔
        for sy in (-1, 1):
            b = b.cut(hole_z(sx * 50, sy * 34, 1.7, 45, 44))
    b = b.cut(box(52, 56, 9, 16, 50, 60))                   # 急停按钮孔（前右上）
    b = b.cut(box(52, 56, -16, -9, 50, 60))
    return b


# ============================================================ 5 头部外壳
def head():
    collar = box(-9, 17, -17, 17, 94, 100).edges("|Z").fillet(4)
    mid = box(-18, 27, -30, 30, 100, 106).edges("|Z").fillet(4)
    main = box(-27, 27, -33, 33, 106, 130).edges("|Z").fillet(6)
    main = main.edges(">Z").fillet(5)
    b = collar.union(mid).union(main)
    b = b.cut(box(-25.4, 25.4, -31.4, 31.4, 108, 128.4))    # 主内腔（壁厚 1.6，顶壁 1.6）
    b = b.cut(box(-16.4, 25.4, -28.4, 28.4, 102, 108))      # 下内腔（壁厚 1.6）
    b = b.cut(box(-7.5, 16.2, -15, 15, 96, 102))            # 颈圈内腔
    for sy in (1, -1):                                      # 眼窝 Ø25.5 前孔 + Ø24.6 座
        b = b.cut(hole_x(P.EYE_Y * sy, P.EYE_Z, 12.75, 9, 20))
        b = b.cut(hole_x(P.EYE_Y * sy, P.EYE_Z, 12.3, 11.5, 17))
    b = b.cut(hole_x(0, P.CAM_Z, 4.0, 18, 11))              # 摄像头窗 Ø8
    for sy in (1, -1):                                      # 麦克风孔（顶部前缘）
        b = b.cut(hole_z(sy * 26, -2, 2.2, 124, 10))
    b = b.cut(box(-13, -5, -6, 6, 124, 131))                # 后部走线孔
    for sy in (1, -1):                                      # 颈叉让位通道
        b = b.cut(box(-8, 12, sy * 17.4, sy * 24, 99, 108))
    return b


# ============================================================ 6 眼球（Ø24 罩 + 单销）
def eye_ring():
    r = cq.Workplane("YZ").workplane(offset=-9.5).circle(12).extrude(8.0)
    r = r.union(cq.Workplane("YZ").workplane(offset=-1.5).circle(10.5).extrude(1.5, taper=45))
    r = r.cut(cq.Workplane("YZ").workplane(offset=-10).circle(7).extrude(11))   # Ø14 通光孔
    r = r.union(cq.Workplane("YZ").workplane(offset=-8.4).circle(8.2).extrude(1.2))
    return r.translate((26.5, 0, 0))


def eye_ring_L():
    r = eye_ring()
    return r.union(box(21.0, 23.2, -12.2, -6.0, -1.1, 1.1)).union(
        box(21.0, 23.2, -12.2, -8.0, -3.4, 3.4))


def eye_ring_R():
    return eye_ring_L().mirror("XZ")


# ============================================================ 7 颈叉 + 转台
def neck_fork():
    t = hole_z(0, 0, 13, 88.0, 2.0)
    for sy in (1, -1):
        ch = box(-6, 10, sy * 17.5, sy * 24.0, 90, 107)
        ch = ch.edges("|Z").fillet(2.5)
        t = t.union(ch)
        t = t.cut(cq.Workplane("XZ").center(2, P.NECK_PITCH_Z).circle(3.5).extrude(-9 * sy)
                  .translate((0, sy * 16, 0)))
        t = t.union(box(-4, 8, sy * 17.5, sy * 24.0, 104.5, 107.5))
        t = t.cut(box(-5, 9, sy * 17.8, sy * 23.7, 105.2, 107.8))
    return t


# ============================================================ 8 手臂 / 夹指
def arm(side=1):
    y0, y1 = 42, 48
    b = box(P.ARM_X0, P.ARM_X1, y0, y1, 25, 70)
    b = b.edges("|Y").fillet(2.5)
    b = b.union(cq.Workplane("XZ").center(P.SH_X, P.SH_Z).circle(10).extrude(-6)
                .translate((0, y0, 0)))
    b = b.cut(hole_x(0, P.SH_Z, 1.6, 0, 1)) if False else b.cut(
        cq.Workplane("XZ").center(P.SH_X, P.SH_Z).circle(1.6).extrude(-10)
        .translate((0, y0 - 1, 0)))
    b = b.cut(box(P.ARM_X0 + 1.5, P.ARM_X1 - 1.5, y0 + 1, y1 + 1, 27, 39))
    b = b.union(box(P.ARM_X0, P.ARM_X1, y0, y1, 22, 25))
    b = b.cut(box(P.ARM_X0 + 6, P.ARM_X1 - 6, y0 + 1.2, y1 - 1.2, 42, 64))
    if side < 0:
        b = b.mirror("XZ")
    return b


def finger(mirror=1):
    b = box(-3.5, 3.5, -2.2, 2.2, 0, 22)
    b = b.edges("|Z").fillet(1.2)
    b = b.cut(box(-4, 4, -1.8, 1.8, 15, 22.5))
    if mirror < 0:
        b = b.mirror("YZ")
    return b


# ============================================================ 9 电池托盘
def battery_tray():
    b = box(-57, 0, -19.5, 19.5, 8.2, 10.2)
    b = b.union(box(-57, -0.5, 17.5, 19.5, 10.2, 22.4))
    b = b.union(box(-57, -0.5, -19.5, -17.5, 10.2, 22.4))
    b = b.union(box(-57, -0.5, -19.5, 19.5, 21.4, 22.4))
    b = b.union(box(-57, -50, -19.5, 19.5, 10.2, 21.4))
    b = b.union(box(-63, -57, -8, 8, 12, 14))               # 拉手
    return b


# ============================================================ 10 ToF 支架
def tof_bracket(yy):
    b = box(42, 50, yy - 13, yy + 13, 26.2, 34)
    b = b.cut(box(43, 51, yy - 10, yy + 10, 26.4, 30.5))
    ramp = (cq.Workplane("XZ").center(45.0, 27.0).rect(11, 12).extrude(-16)
            .rotate((45.0, 0, 27.0), (45.0, 1, 27.0), -25)
            .translate((0, yy - 8, 0)))
    b = b.union(ramp)
    b = b.cut(box(44, 52, yy - 6, yy + 6, 27, 33))
    return b


# ============================================================ 11 履带 / 带轮（渲染件）
def belt(side=1):
    R = P.WHEEL_R
    outer = (cq.Workplane("XZ").center(0, P.AXLE_Z)
             .slot2D(2 * P.AXLE_X + 2 * R, 2 * R).extrude(-P.BELT_W))
    inner = (cq.Workplane("XZ").center(0, P.AXLE_Z)
             .slot2D(2 * P.AXLE_X + 2 * (P.WHEEL_R - P.BELT_T), 2 * (P.WHEEL_R - P.BELT_T)).extrude(-(P.BELT_W + 1)))
    b = outer.cut(inner)
    y0 = P.BELT_IN_Y if side > 0 else -P.BELT_OUT_Y
    return b.translate((0, y0, 0))


def pulley(xx, side=1):
    p = cq.Workplane("XZ").center(xx, P.AXLE_Z).circle(P.WHEEL_R - P.BELT_T - 0.2).extrude(-P.BELT_W)
    p = p.cut(cq.Workplane("XZ").center(xx, P.AXLE_Z).circle(1.5).extrude(-(P.BELT_W + 2)))
    y0 = P.BELT_IN_Y if side > 0 else -P.BELT_OUT_Y
    return p.translate((0, y0, 0))


# ============================================================ 装配
def build_all():
    parts = {}
    parts["chassis_lower"] = chassis_lower()
    parts["chassis_deck"] = chassis_deck()
    parts["torso"] = torso()
    parts["head"] = head()
    parts["neck_fork"] = neck_fork().translate((P.NECK_X, 0, 0))
    parts["track_pod_L"] = track_pod(1)
    parts["track_pod_R"] = track_pod(-1)
    parts["arm_L"] = arm(1)
    parts["arm_R"] = arm(-1)
    parts["battery_tray"] = battery_tray()
    parts["tof_bracket_L"] = tof_bracket(P.TOF_Y)
    parts["tof_bracket_R"] = tof_bracket(-P.TOF_Y)
    parts["eye_L"] = eye_ring_L().translate((0, P.EYE_Y, P.EYE_Z))
    parts["eye_R"] = eye_ring_R().translate((0, -P.EYE_Y, P.EYE_Z))
    for s, tag in ((1, "L"), (-1, "R")):
        parts[f"finger_{tag}_a"] = finger(1).translate((17, 45 * s, 2))
        parts[f"finger_{tag}_b"] = finger(-1).translate((27, 45 * s, 2))
    return parts


def main():
    parts = build_all()
    mass = {}
    for name, s in parts.items():
        st = s.val()
        mass[name] = round(abs(st.Volume()) * P.RHO_PETG, 1)
        cq.exporters.export(cq.Workplane(obj=st), os.path.join(OUT, name + ".step"))
        cq.exporters.export(cq.Workplane(obj=st), os.path.join(OUT, name + ".stl"),
                            tolerance=0.2, angularTolerance=0.3)
    asm = [s.val() for s in parts.values()]
    for side, tag in ((1, "L"), (-1, "R")):
        bl = belt(side)
        asm.append(bl.val())
        cq.exporters.export(cq.Workplane(obj=bl.val()),
                            os.path.join(OUT, f"belt_{tag}.stl"), tolerance=0.2)
        for i, xx in enumerate((P.AXLE_X, -P.AXLE_X, 0.0)):
            pl = pulley(xx, side)
            asm.append(pl.val())
            cq.exporters.export(cq.Workplane(obj=pl.val()),
                                os.path.join(OUT, f"pulley_{tag}{i}.stl"), tolerance=0.2)
    comp = cq.Compound.makeCompound(asm)
    cq.exporters.export(cq.Workplane(obj=comp), os.path.join(OUT, "assembly.step"))
    cq.exporters.export(cq.Workplane(obj=comp), os.path.join(OUT, "assembly.stl"),
                        tolerance=0.25, angularTolerance=0.35)
    json.dump(mass, open(os.path.join(OUT, "_mass.json"), "w"), indent=1)
    print(json.dumps(mass, indent=1, ensure_ascii=False))
    print("PETG 实心体积折算总质量 =", round(sum(mass.values()), 1), "g")


if __name__ == "__main__":
    main()
