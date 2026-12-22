#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
WALL-E Lite 结构参数化模型 (M1 版)
==================================
坐标系: X=左右(宽), Y=前后(前为 +Y), Z=上下(地面 z=0)。单位 mm。

全部外形由本文件顶部 PARAMS 驱动; 改动参数后重跑即可重出 STEP/STL/重量表。
    python3 walle_lite.py            # 建模 + 导出
    python3 walle_lite.py --check    # 只跑闭合式与间隙检查

输出:
    model/step/*.step         零件(世界坐标, 供装配/核对)
    model/stl/*.stl           零件(打印姿态, 直接切片)
    model/stl/walle_lite_assembly.stl / .step   整机装配
    model/print-list.json     体积/重量/材料/预计打印时间
"""

import json
import math
import os
import sys

import cadquery as cq

# ----------------------------------------------------------------------------
# 参数表 (所有尺寸 mm)
# ----------------------------------------------------------------------------
P = dict(
    # ---- 宽度闭合: 100 = BODY_W + 2*POD_W + 2*TRACK_W ----
    BODY_W=52.0,
    POD_W=8.0,
    TRACK_W=16.0,
    # ---- 高度闭合: 110 = Z_BODY0 + BODY_H + NECK_H + HEAD_H ----
    BODY_L=88.0,
    BODY_H=44.0,
    NECK_H=8.0,
    HEAD_H=35.0,
    HEAD_W=52.0,
    HEAD_D=42.0,
    HEAD_Y=17.0,         # 头部中心(Y), 与 yaw 轴同轴 (v1.3: 8->17, 让出主板平装空间)
    # ---- 履带/轮系 ----
    WHEEL_D=20.0,
    BELT_T=1.5,
    WHEEL_Y=34.0,        # 前后端轮中心 |y|
    IDLER_Y=(-34.0, -17.0, 0.0, 17.0),   # 每侧 4 个惰轮 + 1 个主动轮
    TRACK_X=42.0,        # 履带中心平面 |x|
    # ---- 头部 ----
    EYE_D=18.0,
    EYE_X=13.0,
    EYE_Z=92.0,
    PITCH_Z=84.0,        # 俯仰轴高度
    # ---- 材料 ----
    WALL=1.8,            # 外壳壁厚
    DENS_PETG=1.27e-3,   # g/mm3
    DENS_TPU=1.21e-3,
)

# 派生量
P["Z_BELT_TOP"] = P["WHEEL_D"] + 2 * P["BELT_T"] * 0.75   # 履带回路外高 ~22.25
P["Z_BODY0"] = 23.0
P["Z_BODY1"] = P["Z_BODY0"] + P["BODY_H"]
P["Z_NECK1"] = P["Z_BODY1"] + P["NECK_H"]
P["Z_TOP"] = P["Z_NECK1"] + P["HEAD_H"]
P["WHEEL_Z"] = P["WHEEL_D"] / 2 + P["BELT_T"]            # 轮心高 = 11.5
P["POD_X"] = P["BODY_W"] / 2 + P["POD_W"] / 2            # 30
P["BODY_Y0"] = -P["BODY_L"] / 2
P["BODY_Y1"] = P["BODY_L"] / 2
P["BELT_Y"] = P["WHEEL_Y"] + P["WHEEL_D"] / 2 + P["BELT_T"]   # 履带外缘 |y| = 45.5
P["DECK_Z"] = 18.5       # 底盘内层板 z17..20
P["EDECK_Z"] = 44.9      # 电控层板 z43.8..46.0 (舵机耳落于 46.0, 轴顶 75; 板位净高 19.2)


def B(l, w, h, x=0, y=0, z=0):
    """以 (x,y,z) 为中心的长方体, l/w/h 沿 X/Y/Z。"""
    return cq.Workplane("XY").box(l, w, h).translate((x, y, z))


def C(d, h, x=0, y=0, z=0, axis="Z"):
    """以 (x,y,z) 为中心、直径 d、长 h 的圆柱, axis 指定轴向。"""
    s = cq.Workplane("XY").circle(d / 2).extrude(h / 2, both=True)
    if axis == "X":
        s = s.rotate((0, 0, 0), (0, 1, 0), 90)
    elif axis == "Y":
        s = s.rotate((0, 0, 0), (1, 0, 0), -90)
    return s.translate((x, y, z))


def tri_prism(y0, z0, dy, dz, width, x=0):
    """YZ 平面直角三角形棱柱(用于倒角切除), 直角在 (y0,z0)。"""
    w = cq.Workplane("YZ").polyline([(y0, z0), (y0 + dy, z0), (y0, z0 + dz)]).close()
    return w.extrude(width, both=True).translate((x, 0, 0))


# ----------------------------------------------------------------------------
# P01 底盘 (双履带舱 + 内层板 + 电机座), 一体打印
# ----------------------------------------------------------------------------
def p01_chassis():
    z0, z1 = 17.5, 20.0                       # 内层板
    deck = B(P["BODY_W"], 80, z1 - z0, 0, 0, (z0 + z1) / 2)
    deck = deck.cut(B(20, 22, 4, 0, -27, (z0 + z1) / 2))    # 减重窗
    deck = deck.cut(B(20, 22, 4, 0, 24, (z0 + z1) / 2))
    s = deck
    # 两侧履带舱 (8 厚, 3..23): 内面掏空, 只留 1.5 外皮 + 轮轴凸台
    for sx in (1, -1):
        pod = B(P["POD_W"], 76, 20, sx * P["POD_X"], 0, 13)
        pod = pod.cut(B(6.5, 64, 15, sx * (P["POD_X"] + 0.75), 0, 13))
        s = s.union(pod)
        for y in P["IDLER_Y"]:
            if y > 33:      # 前端惰轮: 10mm 长圆槽, 可调履带张紧
                s = s.union(C(8, 7.6, sx * P["POD_X"], y - 4, P["WHEEL_Z"], "X"))
                s = s.union(C(8, 7.6, sx * P["POD_X"], y + 4, P["WHEEL_Z"], "X"))
                s = s.cut(B(12, 10, 3.2, sx * P["POD_X"], y, P["WHEEL_Z"]))
            else:
                s = s.union(C(8, 7.6, sx * P["POD_X"], y, P["WHEEL_Z"], "X"))
                s = s.cut(C(3.2, 12, sx * P["POD_X"], y, P["WHEEL_Z"], "X"))
        s = s.union(C(9, 7.6, sx * P["POD_X"], P["WHEEL_Y"], P["WHEEL_Z"], "X"))
        s = s.cut(C(5.2, 12, sx * P["POD_X"], P["WHEEL_Y"], P["WHEEL_Z"], "X"))
        # N20 电机座 (U 形槽, 电机 12x10x26 沿 X 穿过舱壁)
        cx = sx * 17.0
        c = B(18, 17, 15.0, cx, 0, 12.5)                  # z5..20
        c = c.cut(B(18, 13.6, 13.2, cx, 0, 13.4))         # 内腔
        c = c.cut(B(20, 14, 5, cx, 0, 19.5))              # 上方开口
        s = s.union(c)
        # 电机线出口
        s = s.cut(B(6, 8, 4, sx * 13, 0, 5.5))
    # 前部 IR 支架 (2 只 TCRT5000, 45° 朝下前方)
    for sx in (1, -1):
        s = s.union(B(14, 9, 8.5, sx * 16, 35.5, 13.25))
        s = s.cut(C(6.4, 12, sx * 16, 42.2, 11.0, "Y"))
    # 与车身固定的 4 个螺柱 (M3)
    for sx in (1, -1):
        for y in (-34, 30):
            s = s.union(C(7, 6, sx * 21, y, 21.5))
            s = s.cut(C(3.3, 10, sx * 21, y, 21.5))
    return s


# ----------------------------------------------------------------------------
# P02 车身外壳 (前脸 + 两侧 + 顶, 后开)
# ----------------------------------------------------------------------------
def p02_body_shell():
    zc = (P["Z_BODY0"] + P["Z_BODY1"]) / 2
    s = B(P["BODY_W"], P["BODY_L"], P["BODY_H"], 0, 0, zc)
    cav = B(P["BODY_W"] - 2 * P["WALL"], P["BODY_L"] - 2 * P["WALL"],
            P["BODY_H"] - 2 * P["WALL"], 0, -1, zc)
    s = s.cut(cav)                                            # 前/侧/顶/底 壁 2.5, 后开
    # 顶部 yaw 舵机孔
    s = s.cut(C(38, 12, 0, P["HEAD_Y"], P["Z_BODY1"]))
    # 前脸喇叭腔 Ø28
    s = s.cut(C(26.5, 10, 0, P["BODY_Y1"] - 2, 45, "Y"))
    s = s.union(C(33, 14, 0, P["BODY_Y1"] - 9, 45, "Y").cut(
        C(28.5, 18, 0, P["BODY_Y1"] - 9, 45, "Y")))
    for a in (45, 135, 225, 315):
        s = s.cut(C(2.6, 16, 12 * math.cos(math.radians(a)),
                    37 + 11 * math.sin(math.radians(a)), 45, "Y"))
    # 侧通风槽
    for sx in (1, -1):
        for i, z in enumerate((30, 38, 46, 54)):
            s = s.cut(B(6, 26, 3.2, sx * (P["BODY_W"] / 2 - 1), -22, z))
    # 侧面 / 底板 / 顶板减重窗
    for sx in (1, -1):
        s = s.cut(B(8, 24, 9, sx * (P["BODY_W"] / 2), -14, 55))
        s = s.cut(B(20, 58, 6, sx * 17, -10, P["Z_BODY0"] + 1.2))
    s = s.cut(B(34, 28, 8, 0, -26, P["Z_BODY1"] - 1))
    # 麦克风开孔 (INMP441 贴前脸内侧, 端口朝前)
    s = s.cut(C(3.0, 6, 0, P["BODY_Y1"], 60, "Y"))
    s = s.cut(B(13, 1.4, 11, 0, P["BODY_Y1"] - 2.5, 60))
    # 手臂固定孔 (2x M3, 每侧)
    for sx in (1, -1):
        for z in (40.5, 46.5):
            s = s.cut(C(3.2, 8, sx * 17, P["BODY_Y1"] - 1, z, "Y"))
    # 电池舱: 两条侧筋 + 前挡 (电池 Ø18.4 x 65 沿 Y 横置)
    for sx in (1, -1):
        s = s.union(B(2, 66, 19, sx * 10.5, -7, 34))
    s = s.union(B(23, 2.5, 19, 0, 24.5, 34))
    # 顶部两级倒角, 前脸下缘倒角
    s = s.cut(tri_prism(P["BODY_Y1"], P["Z_BODY1"], -4, -4, 120))
    s = s.cut(tri_prism(P["BODY_Y0"] + 30, P["Z_BODY1"], 4, -4, 120))
    return s


# ----------------------------------------------------------------------------
# P03 后板 (USB-C / 开关 / 按键 / 电池抽出口)
# ----------------------------------------------------------------------------
def p03_rear_panel():
    z0, z1 = P["Z_BODY0"] + 0.5, P["Z_BODY1"] - 0.5
    s = B(47, 2.5, z1 - z0, 0, -43.2, (z0 + z1) / 2)
    s = s.cut(B(11, 4, 10.0, 0, -43.2, P["EDECK_Z"] + 6.5))    # USB-C (11x10, 兼容模组+转接板)
    s = s.cut(B(10, 4, 3.6, 15, -43.2, 34))                    # 总开关
    s = s.cut(C(6.4, 4, -15, -43.2, 34, "Y"))                  # 配网/复位键
    s = s.cut(B(22, 4, 19, 0, -43.2, 34))                      # 电池抽出口
    # 与外壳的 2 个卡扣孔
    for sx in (1, -1):
        s = s.cut(C(3.4, 4, sx * 22, -43.2, 63, "Y"))
    return s


# ----------------------------------------------------------------------------
# P04 电控层板 (ESP32-S3 + 驱动 + 电源模块, 兼 yaw 舵机座)
# ----------------------------------------------------------------------------
def p04_electronics_deck():
    zc = P["EDECK_Z"]
    s = B(44, 70, 2.2, 0, -5, zc)                  # x-22..22, y-40..30 (v1.3 前伸, 托住前移后的舵机耳)
    s = s.cut(B(28.6, 25.5, 12, 0, P["HEAD_Y"], zc))   # yaw 舵机让位 (含耳)
    # 舵机耳安装台: 舵机底部落在 z45.9, 耳孔 ±13.9 (SG90/MG90S 27.8)
    for sx in (1, -1):
        s = s.union(B(4.6, 25.5, 2.2, sx * 15.2, P["HEAD_Y"], zc))
        s = s.cut(C(2.2, 6, sx * 13.9, P["HEAD_Y"], zc))
    s = s.cut(C(8, 6, 0, -24, zc))                 # 走线孔
    s = s.cut(C(6, 6, 12, 14, zc))
    # 注: 主控模组改为右内壁立装 (v1.2), 层板顶面让给 IP2312/DRV8833 平贴
    # 两侧安装耳: 搭在车身内壁, 各 1 颗 M2 自攻 (移到 y=+18, 让开立装主板)
    for sx in (1, -1):
        s = s.union(B(3.5, 12, 2.2, sx * 22.3, 18, zc))
        s = s.cut(C(2.2, 6, sx * 22.8, 18, zc))
    return s


# ----------------------------------------------------------------------------
# P05 颈部 (yaw 法兰 + 俯仰舵机摇篮)
# ----------------------------------------------------------------------------
def p05_neck():
    z0 = P["Z_BODY1"] - 1.0
    s = C(38, 9.5, 0, P["HEAD_Y"], z0 + 4.75).cut(
        C(33, 11, 0, P["HEAD_Y"], z0 + 4.75))
    # 法兰后上方让位 (俯仰抬头时头壳后下缘扫过)
    s = s.cut(B(44, 18, 12, 0, P["HEAD_Y"] - 23, 71))
    # v1.3: 法兰前上方让位 (低头 -15 度时头壳前下缘扫过)
    s = s.cut(B(44, 11, 11, 0, P["HEAD_Y"] + 21, 72.5))
    # 左侧俯仰轴承耳 (Ø6 轴伸入头壳左内壁盲孔)
    s = s.union(B(6.8, 3, 12, -18.1, P["HEAD_Y"], P["PITCH_Z"]))
    s = s.union(B(2.3, 5, 8, -15.85, P["HEAD_Y"] + 2.5, P["PITCH_Z"]))   # v1.3: 立筋缩短, 让开眼座
    s = s.union(C(6, 5, -21.6, P["HEAD_Y"], P["PITCH_Z"], "X"))
    # 俯仰舵机摇篮 (MG90S 卧放, 轴沿 X, 体 23 x 12.2 x 29)
    s = s.union(B(30, 28, 2.5, 0, P["HEAD_Y"], P["Z_NECK1"] + 1.25))
    s = s.cut(B(20, 18, 5, 0, P["HEAD_Y"], P["Z_NECK1"] + 1.25))
    for dy in (-13, 13):
        # v1.3: 壁高 12->6 (顶 z82.5, 让开眼睛下缘 z83), 头部前移后不再插进眼座
        w = B(30, 2.5, 6, 0, P["HEAD_Y"] + dy, P["Z_NECK1"] + 3)
        w = w.cut(B(20, 4, 6, 0, P["HEAD_Y"] + dy, P["Z_NECK1"] + 8))
        s = s.union(w)
    # 舵机线出口
    s = s.cut(B(6, 8, 4, 0, P["HEAD_Y"] - 14, P["Z_NECK1"] + 2))
    return s


# ----------------------------------------------------------------------------
# P06 头壳 (双筒眼 + 俯仰让位 + 底部倒角)
# ----------------------------------------------------------------------------
def p06_head_shell():
    zc = (P["Z_NECK1"] + P["Z_TOP"]) / 2
    s = B(P["HEAD_W"], P["HEAD_D"], P["HEAD_H"], 0, P["HEAD_Y"], zc)
    cav = B(P["HEAD_W"] - 2 * P["WALL"], P["HEAD_D"] - 2 * P["WALL"],
            P["HEAD_H"] - 2.5, 0, P["HEAD_Y"], P["Z_NECK1"] + (P["HEAD_H"] - 2.5) / 2)
    s = s.cut(cav)                                   # 底开
    # 底部前后倒角 (为 ±25° 俯仰让位)
    s = s.cut(tri_prism(P["HEAD_Y"] + P["HEAD_D"] / 2, P["Z_NECK1"], -11, 9, 120))   # v1.3 下颌斜切 6x6->11x9
    s = s.cut(tri_prism(P["HEAD_Y"] - P["HEAD_D"] / 2, P["Z_NECK1"], 6, 6, 120))
    # 顶面前后倒角
    s = s.cut(tri_prism(P["HEAD_Y"] + P["HEAD_D"] / 2, P["Z_TOP"], -2.2, -2.2, 120))
    s = s.cut(tri_prism(P["HEAD_Y"] - P["HEAD_D"] / 2, P["Z_TOP"], 2.2, -2.2, 120))
    # 眼筒座 (Ø18.4 通孔 + 内腔)
    for sx in (1, -1):
        s = s.cut(C(P["EYE_D"] + 0.4, 12, sx * P["EYE_X"],
                    P["HEAD_Y"] + P["HEAD_D"] / 2 - 2, P["EYE_Z"], "Y"))
        s = s.cut(C(P["EYE_D"] + 3.0, 8, sx * P["EYE_X"],
                    P["HEAD_Y"] + P["HEAD_D"] / 2 - 9, P["EYE_Z"], "Y"))
    # 俯仰舵机让位 + 摆轴孔
    s = s.cut(B(32.6, 29.6, 13, 0, P["HEAD_Y"], P["Z_NECK1"] + 6.5))
    s = s.union(B(2.6, 16, 16, -23.0, P["HEAD_Y"], P["PITCH_Z"]))   # 左侧轴承台
    s = s.cut(C(6.2, 3.2, -22.9, P["HEAD_Y"], P["PITCH_Z"], "X"))   # 轴承孔
    # 后窗 (减重 + 走线)
    s = s.cut(B(28, 6, 16, 0, P["HEAD_Y"] - P["HEAD_D"] / 2, 96))
    # 右侧舵盘适配块
    s = s.union(B(3, 20, 20, 23.6, P["HEAD_Y"], P["PITCH_Z"]))
    return s


# ----------------------------------------------------------------------------
# P07 眼筒 x2 (Ø18, LED + 磨砂导光片)
# ----------------------------------------------------------------------------
def p07_eye():
    s = C(P["EYE_D"], 12)                       # 沿 Z 打印
    s = s.cut(C(14.4, 10, 0, 0, 2.5))           # 前腔 (导光片)
    s = s.cut(C(9.5, 6, 0, 0, -3.5))            # LED 座
    s = s.cut(B(5, 5, 8, 0, 0, -1))             # 走线槽
    s = s.union(C(P["EYE_D"] + 3, 1.6, 0, 0, 5.4))    # 前缘装饰圈 (瓦力眼框)
    for sx in (1, -1):
        s = s.cut(C(2.2, 4, sx * 9.5, 0, 5.4))
    return s


# ----------------------------------------------------------------------------
# P08 手臂 x2 (固定前伸, 铲形手)
# ----------------------------------------------------------------------------
def p08_arm():
    s = B(7, 19, 5, 0, 52.5, 43.5)              # 上臂 y43..62
    s = s.union(B(7, 9, 13, 0, 58.5, 37))       # 立腕 z30.5..43.5
    s = s.union(B(7, 8, 3.5, 0, 60.5, 31.5))    # 铲形手尖
    s = s.union(B(9, 9, 8, 0, 46.5, 43.5))      # 肩座
    for z in (40, 47):
        s = s.cut(C(3.2, 8, 0, 47.5, z, "Y"))
    return s


# ----------------------------------------------------------------------------
# P09 主动轮 x2 (Ø20 x10, 3mm D 轴)
# ----------------------------------------------------------------------------
def p09_drive_wheel():
    s = C(P["WHEEL_D"], 10)
    s = s.cut(C(3.2, 12))
    s = s.cut(B(1.6, 4.6, 6, 1.55, 0, 0))       # D 形削平
    s = s.union(C(9, 3, 0, 0, 3))               # 轮毂台
    for a in range(0, 360, 60):
        s = s.cut(C(5.4, 12, 6.6 * math.cos(math.radians(a)),
                    6.6 * math.sin(math.radians(a)), 0))
    return s


# ----------------------------------------------------------------------------
# P10 惰轮 x10 (Ø20 x9, 683ZZ 轴承座)
# ----------------------------------------------------------------------------
def p10_idler():
    s = C(P["WHEEL_D"], 9).cut(C(P["WHEEL_D"] - 3.2, 12))     # 轮缘 1.6
    s = s.union(C(P["WHEEL_D"] - 3.2, 1.6))                  # 腹板
    s = s.union(C(9, 9))                                     # 轮毂
    s = s.cut(C(7.0, 12))                                    # 683ZZ 轴承孔
    for a in range(0, 360, 60):
        s = s.cut(C(3.6, 4, 6.0 * math.cos(math.radians(a)),
                    6.0 * math.sin(math.radians(a)), 0))      # 腹板减重孔
    return s


# ----------------------------------------------------------------------------
# P11 履带 x2 (TPU, 周长 ~213, 16 宽)
# ----------------------------------------------------------------------------
def p11_belt():
    yc, zc = 0.0, P["WHEEL_Z"]
    outer = cq.Workplane("YZ").slot2D(2 * P["WHEEL_Y"] + 2 * (P["WHEEL_D"] / 2 + P["BELT_T"]),
                                      P["WHEEL_D"] + 2 * P["BELT_T"]).extrude(P["TRACK_W"] / 2, both=True)
    inner = cq.Workplane("YZ").slot2D(2 * P["WHEEL_Y"] + P["WHEEL_D"],
                                      P["WHEEL_D"]).extrude(P["TRACK_W"] + 4, both=True)
    s = outer.cut(inner)
    s = s.translate((P["TRACK_X"], yc, zc))
    # 防滑纹: 沿回路均布切槽
    R = P["WHEEL_D"] / 2 + P["BELT_T"] / 2
    straight = 2 * P["WHEEL_Y"]
    per = 2 * straight + 2 * math.pi * R
    n = 26
    for i in range(n):
        d = (i + 0.5) * per / n
        if d < straight:                        # 下直段
            y, z, ang = -P["WHEEL_Y"] + d, zc - R, 0.0
        elif d < straight + math.pi * R:        # 前弧
            t = (d - straight) / R
            y = P["WHEEL_Y"] + R * math.sin(t)
            z = zc - R * math.cos(t)
            ang = t
        elif d < 2 * straight + math.pi * R:    # 上直段
            y, z, ang = P["WHEEL_Y"] - (d - straight - math.pi * R), zc + R, math.pi
        else:
            t = (d - 2 * straight - math.pi * R) / R
            y = -P["WHEEL_Y"] - R * math.sin(t)
            z = zc + R * math.cos(t)
            ang = math.pi + t
        g = B(10, 2.0, 3.0, 0, 0, 0).rotate((0, 0, 0), (1, 0, 0), math.degrees(ang))
        s = s.cut(g.translate((P["TRACK_X"], y, z)))
    return s


# ----------------------------------------------------------------------------
# 装配体定义
# ----------------------------------------------------------------------------
PARTS = [
    dict(id="P01", fn="p01_chassis",        build=p01_chassis,        qty=1,  mat="PETG", color=(0.12, 0.12, 0.12), rot=("none",), note="底盘+双履带舱+电机座+IR支架"),
    dict(id="P02", fn="p02_body_shell",     build=p02_body_shell,     qty=1,  mat="PETG", color=(0.85, 0.74, 0.50), rot=("x180",), note="车身外壳(前脸喇叭腔/侧通风)"),
    dict(id="P03", fn="p03_rear_panel",     build=p03_rear_panel,     qty=1,  mat="PETG", color=(0.80, 0.70, 0.47), rot=("x90",), note="后板(USB-C/开关/按键/电池口)"),
    dict(id="P04", fn="p04_electronics_deck", build=p04_electronics_deck, qty=1, mat="PETG", color=(0.26, 0.27, 0.30), rot=("none",), note="电控层板(ESP32/驱动/电源)"),
    dict(id="P05", fn="p05_neck",           build=p05_neck,           qty=1,  mat="PETG", color=(0.70, 0.62, 0.42), rot=("none",), note="颈部法兰+俯仰舵机摇篮"),
    dict(id="P06", fn="p06_head_shell",     build=p06_head_shell,     qty=1,  mat="PETG", color=(0.85, 0.74, 0.50), rot=("x180",), note="头壳(双眼筒座/俯仰让位)"),
    dict(id="P07", fn="p07_eye",            build=p07_eye,            qty=2,  mat="PETG", color=(0.92, 0.90, 0.84), rot=("none",), note="眼筒 Ø18"),
    dict(id="P08", fn="p08_arm",            build=p08_arm,            qty=2,  mat="PETG", color=(0.58, 0.40, 0.26), rot=("none",), note="固定前伸臂(铲形手)"),
    dict(id="P09", fn="p09_drive_wheel",    build=p09_drive_wheel,    qty=2,  mat="PETG", color=(0.55, 0.38, 0.25), rot=("none",), note="主动轮 Ø20x10"),
    dict(id="P10", fn="p10_idler",          build=p10_idler,          qty=10, mat="PETG", color=(0.45, 0.32, 0.22), rot=("none",), note="惰轮 Ø20x9 (683ZZ)"),
    dict(id="P11", fn="p11_belt",           build=p11_belt,           qty=2,  mat="TPU",  color=(0.10, 0.10, 0.10), rot=("y90",),  note="履带 16 宽"),
]


def print_pose(s, rot):
    """把零件转到打印姿态: 主平面贴床, zmin=0。"""
    if rot == ("x90",):
        s = s.rotate((0, 0, 0), (1, 0, 0), -90)
    elif rot == ("x180",):
        s = s.rotate((0, 0, 0), (1, 0, 0), 180)
    elif rot == ("y90",):
        s = s.rotate((0, 0, 0), (0, 1, 0), 90)
    bb = s.val().BoundingBox()
    return s.translate((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))


INST = {
    # part id : [(mirror_x, (rot_axis, deg), (dx,dy,dz)), ...]
    "P01": [((0, 0, 0), None)],
    "P02": [((0, 0, 0), None)],
    "P03": [((0, 0, 0), None)],
    "P04": [((0, 0, 0), None)],
    "P05": [((0, 0, 0), None)],
    "P06": [((0, 0, 0), None)],
    # 眼筒: 沿 Z 建模 -> 绕 X 转 -90 变 +Y, 装到 x=±13
    "P07": [((0, 13, 28.8, P["EYE_Z"]), ("X", -90)), ((0, -13, 28.8, P["EYE_Z"]), ("X", -90))],
    "P08": [((0, 17, 0, 0), None), ((0, -17, 0, 0), None)],
    # 轮: 沿 Z 建模 -> 绕 Y 转 90 变 X 轴
    "P09": [((0, 42, P["WHEEL_Y"], P["WHEEL_Z"]), ("Y", 90)),
            ((0, -42, P["WHEEL_Y"], P["WHEEL_Z"]), ("Y", -90))],
    "P10": [((0, sx * 42, y, P["WHEEL_Z"]), ("Y", 90))
            for sx in (1, -1) for y in P["IDLER_Y"]],
    "P11": [((0, 0, 0, 0), None), ((0, -84, 0, 0), None)],
}


def kid(k):
    return "i%d" % k


def instance(base, inst):
    """inst = ((_,dx,dy,dz), (axis,deg)) , 先转后平移。"""
    tr, rot = inst
    if len(tr) == 3:
        dx, dy, dz = tr
    else:
        _, dx, dy, dz = tr
    s = base
    if rot:
        ax, deg = rot
        axis = {"X": (1, 0, 0), "Y": (0, 1, 0), "Z": (0, 0, 1)}[ax]
        s = s.rotate((0, 0, 0), axis, deg)
    return s.translate((dx, dy, dz))


def main():
    out_step = "model/step"
    out_stl = "model/stl"
    os.makedirs(out_step, exist_ok=True)
    os.makedirs(out_stl, exist_ok=True)
    only_check = "--check" in sys.argv

    asm = cq.Assembly(name="walle_lite")
    report, tot_w = [], 0.0

    for p in PARTS:
        s = p["build"]()
        vol = s.val().Volume()
        dens = P["DENS_TPU"] if p["mat"] == "TPU" else P["DENS_PETG"]
        w = vol * dens * p["qty"]
        tot_w += w
        # 打印时间粗估: 实际挤出体积 ≈ 0.55*实体, 有效流量 6 mm3/s
        tmin = vol * p["qty"] * 0.55 / 6.0 / 60.0
        report.append(dict(id=p["id"], file=p["fn"], qty=p["qty"], mat=p["mat"],
                           vol_cm3=round(vol / 1000, 2), g_each=round(vol * dens, 1),
                           g_total=round(w, 1), t_min_est=round(tmin),
                           note=p["note"]))
        bb = s.val().BoundingBox()
        print(f"{p['id']} {p['fn']:<22} V={vol/1000:6.2f}cm3  m={vol*dens*p['qty']:6.1f}g  "
              f"bbox={bb.xlen:.1f}x{bb.ylen:.1f}x{bb.zlen:.1f}")
        if only_check:
            continue
        for k, inst in enumerate(INST[p["id"]]):
            asm.add(instance(s, inst), name=f"{p['id']}_{kid(k)}", color=cq.Color(*p["color"], 1.0))
        st = print_pose(s, p["rot"])
        cq.exporters.export(st, f"{out_stl}/{p['id']}_{p['fn']}.stl",
                            tolerance=0.12, angularTolerance=0.20)
        cq.exporters.export(s, f"{out_step}/{p['id']}_{p['fn']}.step")

    print(f"\n打印件总重 = {tot_w:.1f} g  (目标 <=150 g)")
    json.dump(dict(params=P, parts=report, print_g=round(tot_w, 1)),
              open("model/print-list.json", "w"), ensure_ascii=False, indent=1)
    if only_check:
        return
    asm.save(f"{out_step}/walle_lite_assembly.step")
    # 整机 STL (世界坐标, 供渲染/核对)
    cq.exporters.export(asm.toCompound(), f"{out_stl}/walle_lite_assembly.stl",
                        tolerance=0.12, angularTolerance=0.20)


if __name__ == "__main__":
    main()
