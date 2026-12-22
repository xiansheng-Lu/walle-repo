#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""由 model/print-list.json 生成采购/切片用打印件清单 CSV。"""
import csv
import json

META = {
    "P01": ("底盘(双履带舱+电机座+IR支架)", 0.20, "4周/30%", "否", "平放, 履带舱朝上"),
    "P02": ("车身外壳(前脸喇叭腔+麦克风孔)", 0.20, "4周/15%", "否", "倒置(开口朝上)打印"),
    "P03": ("后板(USB-C/开关/按键/电池口)", 0.20, "3周/25%", "否", "平放"),
    "P04": ("电控层板(ESP32/驱动/电源)", 0.20, "3周/25%", "否", "平放, 支撑柱朝上"),
    "P05": ("颈部法兰+俯仰舵机摇篮", 0.20, "4周/30%", "局部", "法兰在下, 摇篮朝上"),
    "P06": ("头壳(双眼筒座+俯仰让位)", 0.20, "4周/15%", "否", "倒置(开口朝上)打印"),
    "P07": ("眼筒 Ø18(含前缘装饰圈)", 0.16, "3周/20%", "否", "轴向竖直"),
    "P08": ("固定前伸臂(铲形手)", 0.20, "3周/25%", "否", "平放"),
    "P09": ("主动轮 Ø20x10 (3mm D轴)", 0.16, "3周/40%", "否", "轴向竖直"),
    "P10": ("惰轮 Ø20x9 (683ZZ)", 0.16, "3周/40%", "否", "整盘 10 件一次排满"),
    "P11": ("履带 16 宽 (TPU)", 0.20, "2周/100%", "否", "平放成环, 慢速 20mm/s"),
}


def main():
    d = json.load(open("model/print-list.json"))
    rows = []
    tg, tt = 0.0, 0
    tg_exact = d["print_g"]
    for p in d["parts"]:
        name, lh, infill, sup, pose = META[p["id"]]
        rows.append([p["id"], p["file"] + ".stl", name, p["qty"], p["mat"],
                     f"{p['g_each']:.1f}", f"{p['g_total']:.1f}", f"{lh:.2f}",
                     infill, sup, p["t_min_est"], pose])
        tg += p["g_total"]
        tt += p["t_min_est"]
    rows.append(["合计", "", "", sum(p["qty"] for p in d["parts"]), "", "",
                 f"{tg_exact:.1f}", "", "", "", tt, f"约 {tt/60:.1f} h (单机)"])
    with open("docs/print-list-lite.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["编号", "STL 文件", "零件", "数量", "材料", "单件 g",
                    "合计 g", "层高 mm", "壁厚/填充", "支撑", "打印 min", "打印姿态"])
        w.writerows(rows)
    print(f"ok  {tg:.1f} g / {tt} min")
    for r in rows:
        print("| " + " | ".join(str(x) for x in r) + " |")


if __name__ == "__main__":
    main()
