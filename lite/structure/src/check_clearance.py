#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""运动干涉与包络校核: 俯仰 ±, 偏航 ±, 重心/扭矩估算。"""
import sys
import math
import cadquery as cq

sys.path.insert(0, __file__.rsplit("/", 1)[0])
import walle_lite as W

P = W.P


def head_group():
    g = W.p06_head_shell()
    for inst in W.INST["P07"]:
        g = g.union(W.instance(W.p07_eye(), inst))
    return g


def rot_about(s, axis_point, axis_dir, deg):
    return s.rotate(axis_point, (axis_point[0] + axis_dir[0],
                                 axis_point[1] + axis_dir[1],
                                 axis_point[2] + axis_dir[2]), deg)


def main():
    body = W.p02_body_shell()
    neck = W.p05_neck()
    head = head_group()
    print("== 俯仰干涉 (px = 0, 8, %.1f) ==" % P["PITCH_Z"])
    for deg in (-15, -10, 0, 10, 20, 25):
        h = rot_about(head, (0, P["HEAD_Y"], P["PITCH_Z"]), (1, 0, 0), deg)
        v1 = h.intersect(body).val().Volume()
        v2 = h.intersect(neck).val().Volume()
        bb = h.val().BoundingBox()
        print(f"  pitch {deg:+4d} deg : 车体干涉 {v1:8.2f} mm3 | 颈部干涉 {v2:8.2f} mm3 "
              f"| 最高点 z={bb.zmax:6.1f}")
    print("== 偏航包络 ==")
    for deg in (-70, -35, 0, 35, 70):
        h = rot_about(head, (0, P["HEAD_Y"], 0), (0, 0, 1), deg)
        bb = h.val().BoundingBox()
        print(f"  yaw {deg:+4d} deg : 投影 x[{bb.xmin:6.1f},{bb.xmax:6.1f}] "
              f"y[{bb.ymin:6.1f},{bb.ymax:6.1f}]")
    print("== 质量/重心 (打印件) ==")
    tot, zx, mz = 0.0, 0.0, 0.0
    for p in W.PARTS:
        s = p["build"]()
        dens = P["DENS_TPU"] if p["mat"] == "TPU" else P["DENS_PETG"]
        m = s.val().Volume() * dens * p["qty"]
        c = s.val().Center()
        tot += m
        mz += m * c.z
        print(f"  {p['id']} {p['mat']:<4} {m:6.1f} g  cg_z={c.z:5.1f}")
    print(f"  打印件合计 {tot:.1f} g, 打印件重心 z={mz/tot:.1f} mm")
    print("== 驱动能力 ==")
    # N20 1:150 @6V: 空载 ~100 rpm, 堵转扭矩 ~0.30 kg.cm
    rpm, tstall = 100.0, 0.30 * 0.098
    v = rpm / 60 * 2 * math.pi * (P["WHEEL_D"] / 2) / 1000
    print(f"  轮径 Ø{P['WHEEL_D']:.0f} -> 理论最高速度 {v:.3f} m/s (目标 0.05~0.10)")
    print(f"  堵转扭矩 {tstall:.3f} N·m -> 单侧牵引力 {tstall/(P['WHEEL_D']/2000):.2f} N")
    m_robot = 0.30            # 整机 300 g
    print(f"  整机 {m_robot*1000:.0f} g, 静摩擦系数 0.35 需 {m_robot*9.8*0.35:.2f} N, "
          f"余量 {tstall/(P['WHEEL_D']/2000)/(m_robot*9.8*0.35):.1f} x")
    # 头部 yaw 扭矩
    m_head = 0.045            # 头部 45 g 上限
    print(f"  头部 {m_head*1000:.0f} g, 偏心 10 mm -> 静态扭矩 {m_head*9.8*0.010:.4f} N·m")
    print(f"  MG90S 堵转 2.2 kg·cm = {2.2*0.098:.3f} N·m -> 余量 "
          f"{2.2*0.098/(m_head*9.8*0.010):.0f} x")


if __name__ == "__main__":
    main()
