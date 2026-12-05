# 第三课：比较两种信号设计方案的行人安全
#
# 方案 A（现状）：行人和同方向车辆同时绿灯，转弯车要穿过正在过马路的行人
# 方案 B（LPI）：每次绿灯先给行人 5 秒，车辆晚 5 秒放行（Leading Pedestrian Interval）
#
# 每个方案用 5 个不同的随机种子各仿真 1 小时，比较：
#   - 冲突数/小时（PET < 3 秒）和严重冲突数/小时（PET < 1.5 秒）
#   - 车辆平均延误、行人平均延误（安全和效率之间的取舍）
#
# 运行方法：在 sumo_lesson3 文件夹里，终端输入  python lesson3_compare.py
# 大约需要 3-5 分钟。

import os
import subprocess
import xml.etree.ElementTree as ET
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# ---------- 参数 ----------
SCENARIOS = {
    "A: Baseline": [],                     # 不加载额外文件
    "B: Leading ped. interval": ["tls_lpi.add.xml"],
}
SEEDS = [1, 2, 3, 4, 5]
SIM_END = 3700     # 3600 秒交通需求 + 100 秒清空
PET_LIMIT = 3.0
SEVERE = 1.5
CELL = 1.0         # 把路口划成 1m x 1m 的格子，同一格子 = 同一位置


def run_sumo(extra_files, seed):
    """运行一次 SUMO（不开图形界面），返回轨迹文件和出行信息文件名"""
    additional = ",".join(["area.add.xml"] + extra_files)
    cmd = [
        "sumo", "-n", "intersection.net.xml", "-r", "routes_1h.rou.xml",
        "-a", additional,
        "--end", str(SIM_END), "--step-length", "0.1", "--seed", str(seed),
        "--fcd-output", "fcd_tmp.xml",
        "--fcd-output.filter-shapes", "junction_area",   # 只记录路口附近
        "--fcd-output.attributes", "x,y",
        "--tripinfo-output", "tripinfo_tmp.xml",
        "--no-step-log", "--no-warnings",
    ]
    subprocess.run(cmd, check=True)
    return "fcd_tmp.xml", "tripinfo_tmp.xml"


def read_fcd(path):
    """读取轨迹文件，返回表格：时间、类型、编号、x、y"""
    rows = []
    t = 0.0
    for event, el in ET.iterparse(path, events=("start", "end")):
        if event == "start" and el.tag == "timestep":
            t = float(el.get("time"))
        elif event == "end" and el.tag in ("vehicle", "person"):
            rows.append((t, el.tag, el.get("id"), float(el.get("x")), float(el.get("y"))))
        elif event == "end" and el.tag == "timestep":
            el.clear()
    return pd.DataFrame(rows, columns=["time", "kind", "id", "x", "y"])


def compute_pet(df):
    """在每个 1m 格子里，找行人经过时间和车辆经过时间最接近的一次，差值即 PET"""
    df = df.copy()
    df["cell"] = list(zip((df["x"] // CELL).astype(int), (df["y"] // CELL).astype(int)))
    peds = df[df["kind"] == "person"]
    cars = df[df["kind"] == "vehicle"]
    cars_by_cell = {c: g.sort_values("time") for c, g in cars.groupby("cell")}

    found = []
    for cell, p in peds.groupby("cell"):
        if cell not in cars_by_cell:
            continue  # 这个格子从来没有车经过（比如人行道）
        c = cars_by_cell[cell]
        ct, cid = c["time"].to_numpy(), c["id"].to_numpy()
        pt = p["time"].to_numpy()
        # 用二分查找，找到每个行人时刻前后最近的车辆时刻
        i = np.clip(np.searchsorted(ct, pt), 1, len(ct) - 1) if len(ct) > 1 else np.zeros(len(pt), int)
        before, after = np.clip(i - 1, 0, None), i
        d_before, d_after = np.abs(pt - ct[before]), np.abs(pt - ct[after])
        best = np.where(d_before < d_after, before, after)
        pet = np.minimum(d_before, d_after)
        found.append(pd.DataFrame({"ped": p["id"].to_numpy(), "car": cid[best],
                                   "x": p["x"].to_numpy(), "y": p["y"].to_numpy(), "PET": pet}))
    if not found:
        return pd.DataFrame(columns=["ped", "car", "x", "y", "PET"])
    allc = pd.concat(found)
    allc = allc[allc["PET"] < PET_LIMIT]
    # 同一对行人和车辆只算一次冲突，取最危险的
    return allc.sort_values("PET").drop_duplicates(["ped", "car"])


def read_delays(path):
    """从出行信息文件中读取车辆和行人的平均延误（秒）"""
    root = ET.parse(path).getroot()
    veh = [float(t.get("timeLoss")) for t in root.iter("tripinfo")]
    ped = [float(w.get("timeLoss")) for w in root.iter("walk") if w.get("timeLoss")]
    return np.mean(veh), np.mean(ped), len(ped)


# ---------- 主程序：逐个方案、逐个种子运行 ----------
results, conflict_points = [], []
for name, extra in SCENARIOS.items():
    for seed in SEEDS:
        print(f"运行 {name}，种子 {seed} ...")
        fcd, trip = run_sumo(extra, seed)
        c = compute_pet(read_fcd(fcd))
        veh_delay, ped_delay, n_ped = read_delays(trip)
        hours = 3600 / 3600
        results.append({
            "scenario": name, "seed": seed,
            "conflicts_per_h": len(c) / hours,
            "severe_per_h": (c["PET"] < SEVERE).sum() / hours,
            "conflicts_per_1000_peds": len(c) / n_ped * 1000,
            "min_PET": c["PET"].min() if len(c) else np.nan,
            "veh_delay_s": veh_delay,
            "ped_delay_s": ped_delay,
        })
        c["scenario"] = name
        conflict_points.append(c)
        os.remove(fcd)
        os.remove(trip)

res = pd.DataFrame(results)
res.to_csv("results_by_run.csv", index=False)
pd.concat(conflict_points).to_csv("conflicts_all.csv", index=False)

summary = res.drop(columns="seed").groupby("scenario").agg(["mean", "std"]).round(1)
summary.to_csv("summary.csv")
print("\n===== 结果汇总（5 次仿真的平均值和标准差）=====")
print(summary.T.to_string())

# ---------- 画图 ----------
metrics = [("conflicts_per_h", "Conflicts per hour (PET < 3 s)"),
           ("severe_per_h", "Severe conflicts per hour (PET < 1.5 s)"),
           ("veh_delay_s", "Mean vehicle delay (s)"),
           ("ped_delay_s", "Mean pedestrian delay (s)")]
names = list(SCENARIOS)
colors = ["#888888", "#2b7bba"]

fig, axes = plt.subplots(1, 4, figsize=(15, 4.5))
for ax, (col, title) in zip(axes, metrics):
    for k, n in enumerate(names):
        vals = res.loc[res["scenario"] == n, col]
        ax.bar(k, vals.mean(), color=colors[k], width=0.6)
        ax.scatter(np.full(len(vals), k), vals, color="k", s=12, zorder=3)  # 每个点 = 一次仿真
    ax.set_xticks(range(len(names)))
    ax.set_xticklabels([n.split(":")[0] for n in names])
    ax.set_title(title, fontsize=10)
fig.suptitle("A: Baseline   vs   B: Leading pedestrian interval (5 s)   |   bars = mean of 5 runs, dots = single runs")
plt.tight_layout()
plt.savefig("comparison.png", dpi=150)
print("\n图已保存为 comparison.png")
plt.show()
