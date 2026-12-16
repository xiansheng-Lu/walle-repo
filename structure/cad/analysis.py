"""结构校核脚本：ToF 光斑、颈部扫掠、跌落、倾覆、重量预算。输出 JSON + 打印报告。"""
import json, math, os, sys
sys.path.insert(0, os.path.dirname(__file__))
import walle_params as P

R = {}

# ------------------------------------------------------------------ 1 ToF 光斑
def tof_geom(h=P.TOF_Z, tilt=P.TOF_TILT, lens_x=P.TOF_X):
    t = math.radians(tilt)
    d = h / math.tan(t)                 # 光斑水平距离（自镜头）
    spot = d - (P.X_FRONT - lens_x)     # 光斑到车体前缘的距离
    return d, spot

d0, s0 = tof_geom()
rows = []
for dh in (-0.6, 0.0, 0.6):
    for dt in (-1.0, 0.0, 1.0):
        d, s = tof_geom(P.TOF_Z + dh, P.TOF_TILT + dt)
        rows.append((dh, dt, d, s))
ss = [r[3] for r in rows]
R["tof"] = dict(h=P.TOF_Z, tilt=P.TOF_TILT, d_nom=d0, spot_nom=s0,
                spot_min=min(ss), spot_max=max(ss),
                band=(38.0, 45.0),
                ok=min(ss) >= 38.0 and max(ss) <= 45.0,
                table=[dict(dh=r[0], dt=r[1], d=round(r[2], 2), spot=round(r[3], 2)) for r in rows])

# FOV 锥在前缘平面 (X=65) 的截面 —— 决定下巴开槽尺寸
half_fov = 13.5
ang_hi = math.radians(P.TOF_TILT - half_fov)      # 上缘
ang_lo = math.radians(P.TOF_TILT + half_fov)      # 下缘
dx = P.X_FRONT - P.TOF_X
z_hi = P.TOF_Z - dx * math.tan(ang_hi)
z_lo = P.TOF_Z - dx * math.tan(ang_lo)
R["chin_slot"] = dict(z_hi=round(z_hi, 1), z_lo=round(z_lo, 1),
                      req_z=(round(z_lo - 1, 1), round(z_hi + 1, 1)),
                      req_y=(P.TOF_Y - 9, P.TOF_Y + 9))

# 刹车距离 & 停车余量
v, td, a = 0.10, 0.030, 3.0
travel = v * td + v * v / (2 * a)
R["brake"] = dict(v=v, t_detect=td, a=a, travel_mm=round(travel * 1000, 2),
                  margin_front_edge=round(s0 - travel * 1000, 1),
                  margin_support=round(s0 - travel * 1000 + (P.X_FRONT - P.BELT_FRONT_X), 1),
                  ok_edge=bool(s0 - travel * 1000 >= 30),
                  ok_support=bool(s0 - travel * 1000 + (P.X_FRONT - P.BELT_FRONT_X) >= 30))

# ------------------------------------------------------------------ 2 颈部俯仰扫掠
PITCH_AX = (P.NECK_X, P.NECK_PITCH_Z)
HEAD_PTS = [
    ("rear_bottom_shell", -P.HEAD_HALF_L, 106.0, "torso_top"),
    ("front_bottom_shell", P.HEAD_HALF_L, 106.0, "torso_top"),
    ("chamfer_rear", -22.0, 100.0, "torso_top"),
    ("collar_rear", -9.0, P.HEAD_BOT, "torso_top"),
    ("collar_front", 17.0, P.HEAD_BOT, "torso_top"),
    ("eye_rim_bottom", 31.0, 103.0, "torso_top"),
]

def sweep(pitch_deg):
    worst = None
    for name, x0, z0, _ in HEAD_PTS:
        dx, dz = x0 - PITCH_AX[0], z0 - PITCH_AX[1]
        th = math.radians(pitch_deg)
        z = PITCH_AX[1] + dx * math.sin(th) + dz * math.cos(th)
        x = PITCH_AX[0] + dx * math.cos(th) - dz * math.sin(th)
        if abs(x) > P.TORSO_HALF_L or abs(x) > 50:   # 只在躯干顶面覆盖范围内判干涉
            continue
        if worst is None or z < worst[1]:
            worst = (name, z, x)
    return worst

sw = []
for p in (-20, -10, 0, 10, 20, 30):
    w = sweep(p)
    sw.append(dict(pitch=p, min_z=round(w[1], 1), part=w[0], x=round(w[2], 1),
                   clear=round(w[1] - 86.0, 1)))      # 顶面挖 2mm 浅盘 → 86.0
R["neck_sweep"] = sw
R["neck_min_clear"] = min(s["clear"] for s in sw)

# ------------------------------------------------------------------ 3 倾覆
def tipover(cg_z, cg_y=0.0, cg_x=0.0, incline=15.0):
    t = math.tan(math.radians(incline))
    lat = (P.BELT_IN_Y + (P.BELT_OUT_Y - P.BELT_IN_Y) / 2)   # 履带接地中心 ±44
    lon = P.BELT_FRONT_X                                       # ±60
    return dict(lat_ok=cg_z * t <= lat, lon_ok=cg_z * t <= lon,
                lat_margin=round(lat - cg_z * t, 1), lon_margin=round(lon - cg_z * t, 1),
                max_cg_z_lat=round(lat / t, 1))

R["tipover"] = tipover(62.0)

# ------------------------------------------------------------------ 4 跌落
def impact(mass_kg, h=0.75, decel_mm=(8.0, 1.5)):
    g = 9.81
    v = math.sqrt(2 * g * h)
    out = dict(m=mass_kg, h=h, v=round(v, 2), E=round(0.5 * mass_kg * v * v, 2))
    for tag, s in zip(("carpet", "wood"), decel_mm):
        a = v * v / (2 * s / 1000)
        out[f"a_{tag}"] = round(a / g, 0)          # in g
        out[f"F_{tag}"] = round(mass_kg * a, 0)    # N
    return out

R["drop"] = dict(
    whole=impact(0.821),
    head=impact(0.075),
    battery=impact(0.055),
    arm=impact(0.016),
    chassis=impact(0.400),
)

# 颈部悬臂：头部冲击时对 J2 轴的力矩（硬止挡承担前的瞬间）
F = R["drop"]["head"]["F_carpet"]
R["neck_torque"] = dict(F=round(F, 0), lever_mm=22.0,
                        T=round(F * 0.022, 2), servo_T=0.18,
                        ratio=round(F * 0.022 / 0.18, 1))

# ------------------------------------------------------------------ 5 重量
MASS = [
    ("底盘下壳（含下巴/电池仓）", "PETG", 1, 46.0),
    ("上甲板 + PCB 立柱", "PETG", 1, 30.0),
    ("履带侧舱 L/R", "PETG", 2, 14.0),
    ("躯干壳体（含肩座/音腔）", "PETG", 1, 52.0),
    ("头部外壳（含眼窝/颈圈）", "PETG", 1, 30.0),
    ("眼球环 L/R（含支架）", "PLA", 2, 4.5),
    ("颈叉 + 转台", "PETG", 1, 9.0),
    ("臂板 L/R（含腕座）", "PETG", 2, 7.0),
    ("夹爪指 L/R ×2", "PETG", 4, 1.6),
    ("电池仓盖 + 托盘", "PETG", 1, 12.0),
    ("前保险杠 / 角护块", "TPU95A", 1, 14.0),
    ("硅胶同步带 12mm", "硅胶", 2, 5.5),
    ("带轮/惰轮/张紧轮组", "PETG+铝", 6, 3.2),
    ("M3/M2 紧固件与铜柱", "钢/黄铜", 1, 18.0),
    ("N20 1:50 带编码器", "外购", 2, 20.0),
    ("9g 数字金属齿舵机 J1/J2/J5/J6", "外购", 4, 13.4),
    ("4.3g 数字舵机 J3/J4/J7/J8", "外购", 4, 4.3),
    ("1S 3000mAh 软包 + 保护板", "外购", 1, 55.0),
    ("主控 PCB 88×52（含模块）", "外购", 1, 26.0),
    ("电源/升压/充电板", "外购", 1, 16.0),
    ("Pi Zero 2W + SD", "外购", 1, 10.5),
    ("IMX708 + FPC + 转接", "外购", 1, 7.5),
    ("喇叭 28mm ×2 + 功放 + 吸音棉", "外购", 1, 24.0),
    ("INMP441 ×2", "外购", 2, 1.0),
    ("ToF ×2 / TCRT ×3 / IMU", "外购", 1, 9.0),
    ("急停按钮 + Type-C 座", "外购", 1, 6.0),
    ("线束/端子/热缩（估）", "外购", 1, 26.0),
    ("铝内衬 + 配重块", "铝", 1, 12.0),
    ("磁铁 Ø6×3 ×6 + 减震垫", "外购", 1, 9.0),
]
tot = sum(m[2] * m[3] for m in MASS)
R["mass"] = dict(items=[dict(name=m[0], mat=m[1], qty=m[2], each=m[3], sub=round(m[2] * m[3], 1)) for m in MASS],
                 total=round(tot, 1), limit=900.0, target=821.0,
                 head_est=75.0, head_limit=90.0)

# ------------------------------------------------------------------ 6 体积预算回填
VOL = [
    ("头部（含双目机构、摄像头、LED）", (60, 50, 45), (64, 62, 36)),
    ("躯干（主控、音频板、线束）", (90, 60, 55), (88, 105, 42.5)),
    ("底盘（双电机、履带轮、ToF、电池）", (95, 110, 37), (100, 126, 37.5)),
    ("电池", (55, 35, 14), (55, 35, 14)),
    ("双臂收纳位 ×2", (20, 25, 40), (18, 6, 46)),
]
R["volume"] = [dict(name=v[0], budget=v[1], budget_cm3=round(v[1][0]*v[1][1]*v[1][2]/1000, 1),
                    actual=v[2], actual_cm3=round(v[2][0]*v[2][1]*v[2][2]/1000, 1),
                    use=round(100*v[2][0]*v[2][1]*v[2][2]/(v[1][0]*v[1][1]*v[1][2]), 0)) for v in VOL]

# ------------------------------------------------------------------ 7 关节扭矩复核
def torque(mass_g, lever_mm, sf=4):
    T = mass_g / 1000 * 9.81 * lever_mm / 1000
    return dict(m=mass_g, L=lever_mm, T=round(T, 4), T_sf=round(T * sf, 3))
R["joints"] = {
    "J1_yaw": torque(75, 9),        # 头重心距偏航轴 9mm（X 偏 7 / 水平）
    "J2_pitch": torque(75, 12),
    "J5_shoulder": torque(16, 23),
    "J7_grip": dict(F_need=3.0),
}

out = os.path.join(os.path.dirname(__file__), "analysis.json")
json.dump(R, open(out, "w"), ensure_ascii=False, indent=1)
print(json.dumps(R, ensure_ascii=False, indent=1))
