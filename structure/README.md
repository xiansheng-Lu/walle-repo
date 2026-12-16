# 结构包（v1.1 · M0）

> 本目录即结构设计与 CAD 交付物，**已纳入本仓库**（此前"CAD 单独提供"的说明作废）。
> 与 `build-manual.md` v1.1 配套；尺寸唯一真源是 `cad/walle_params.py`。

| 项 | 内容 |
|---|---|
| 文档版本 | **v1.1**（M0） |
| 对齐产品 | 产品定义 v2.2（头包络 A1/A2 已签字） |
| 规模 | **62 个文件 / 8.4 MB**（另有本 README） |
| 单位与坐标系 | mm；X 前、Y 左、Z 上；原点 = 投影中心地面交点 |
| 状态 | 待评审（M0 冻结项见 `structure-design.md` §14） |

## 目录

| 路径 | 内容 |
|---|---|
| `structure-design.md` | 结构设计 v1.1 正文：12 条结论、尺寸链、头颈、手臂、底盘、电池仓、光斑几何、跌落、公差链 |
| `cad/walle_params.py` | **唯一尺寸真源**（改件只改这里） |
| `cad/walle_model.py` | 参数化建模（CadQuery）→ `out/*.step`、`out/*.stl`、`assembly.step`、`_mass.json` |
| `cad/analysis.py` | 校核脚本：ToF 光斑、颈部扫掠、跌落、倾覆、重量预算 → `cad/analysis.json` |
| `cad/drawings.py` / `cad/render.py` | 工程图与 z-buffer 渲染 → `figures/*.png` |
| `cad/out/` | 18 个零件的 STEP + STL，整机 `assembly.step/.stl`，质量表 `_mass.json` |
| `figures/` | 三视图、剖视（颈/维护/ToF）、前/侧/后 3/4 渲染共 7 张 |

## 零件与质量（`cad/out/_mass.json`）

| 零件 | g | 零件 | g |
|---|---|---|---|
| chassis_lower | 34.6 | track_pod_L / R | 9.2 / 9.2 |
| chassis_deck | 47.6 | arm_L / R | 5.7 / 5.7 |
| torso | 61.7 | battery_tray | 15.4 |
| head | 24.0 | tof_bracket_L / R | 2.9 / 2.9 |
| neck_fork | 5.2 | eye_L / R | 3.6 / 3.6 |
| finger_L_a/b、finger_R_a/b | 0.6 ×4 | **合计** | **233.7 g** |

- 与手册第 2 章排产口径 **234 g** 一致（±0.2%）。
- `structure-design.md` S7 的 **237.3 g** 是含支撑/胶水/余量的口径；整机 **≈620 g**（手册取 619 g）。三者差异 <1.5%，验收按 **±5%** 允差。
- 头部：打印件 `head` 24.0 + `neck_fork` 5.2 + 双眼 7.2；结构文档给"头部总成 58 g"（含 J1/J2、摄像头）；手册验收门限 **≤90 g**，以实测为准。

## 关键几何（手册已按此固化）

| 项 | 值 |
|---|---|
| 整机 | 130 × 100 × 130 mm；打印件 233.7 g；整机 ≈620 g |
| 底盘内高 | **37.5 mm**（Z 8.0~45.5：电池 14 + 电子层 21.5 + 余量 2.0） |
| 头部包络 | **66 × 54 × 36 mm**（宽×深×高） |
| 眼距 / 眼径 | **36 mm** / **22 mm**（Ø24 眼罩 + 45° 倒角，见 S6） |
| ToF 光斑 | 前缘前 **42.0 mm**（公差 40.6~43.5），镜头 (47, 28)、下俯 **25°** |
| 颈部俯仰 | −20°~+30°，全程最小间隙 **3.7 mm** |
| 离地间隙 | **6 mm**（算出来的，不是留出来的） |
| 头部磁吸 | 2×Ø6，脱开力 **6 N**；跌落时脱开保护颈舵机（S8） |
| 四角 | TPU 护块 + R≥3 圆角（S9） |
| 轴承 | **683ZZ（3×7×3）**×6（Ø23 带轮塞不进 608） |
| 前唇 TCRT | 抬到 **8 mm** 兜底，20 mm 判据交给双 ToF（S10） |

## 怎么用

```bash
# 1) 打印：STL 单位 mm，按手册 2.2/2.4 的层高与壁厚；先打底盘与支架试配
# 2) 干涉检查：assembly.step 导入 CAD 软件，重点看颈扫掠与手臂贴身位
# 3) 改件：只改 cad/walle_params.py，再重生成，不要直接改 STL
cd cad
pip install cadquery trimesh numpy pillow
python walle_model.py      # → out/*.step, out/*.stl, assembly.step, _mass.json
python analysis.py         # → 光斑/扫掠/跌落/倾覆/重量预算（analysis.json）
python drawings.py         # → figures/fig_*.png
python render.py           # → figures/render_*.png
```

## 与手册的对应关系

| 手册 | 用本包的哪部分 |
|---|---|
| 2.2 / 2.3 打印清单 | `cad/out/*.stl`（按零件组对签）、`_mass.json`（称重基准） |
| 2.7 打印件验收 | `structure-design.md` §2.2 尺寸链、`figures/fig_views.png` |
| 3.3 下视传感器 | §8 光斑几何 + `figures/fig_tof.png` |
| 3.4 电源与电池 | §7 电池仓、`battery_tray.stl` |
| 3.6 头部 | §4 头颈与眼机构、`figures/fig_neck.png` |
| M1 机械验收 | §12 跌落、§14 冻结项、§15 风险 |

> 结构侧仍待上游确认的两条：S6 眼睛机构（Ø24 眼罩 + 眼距 36）与 S10 前唇 TCRT（8 mm 兜底）。若这两条改判，先改 `walle_params.py` 并升结构版本，再同步手册第 2/3 章。
