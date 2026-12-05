# 第二课：从 SUMO 轨迹数据中找出行人与车辆的冲突（PET）
#
# PET（Post-Encroachment Time，后侵入时间）：
#   一个交通参与者离开某个位置，到另一个参与者到达同一位置之间的时间差。
#   PET 越小，说明两者"擦肩而过"得越近，越危险。常用阈值：PET < 1.5 秒算严重冲突。
#
# 运行方法：在 sumo_lesson1 文件夹里，终端输入  python lesson2_conflicts.py

import xml.etree.ElementTree as ET
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# ---------- 参数（以后可以改这里） ----------
FCD_FILE = "trajectories.xml"      # SUMO 输出的轨迹文件
NET_FILE = "intersection.net.xml"  # 路网文件
RADIUS = 20       # 只分析路口中心 20 米范围内的数据
SAME_PLACE = 1.0  # 两点距离小于 1 米，算"同一位置"
PET_LIMIT = 3.0   # 只记录 PET 小于 3 秒的冲突
SEVERE = 1.5      # PET 小于 1.5 秒算严重冲突

# ---------- 第 1 步：找到路口中心坐标 ----------
net = ET.parse(NET_FILE).getroot()
center = net.find("junction[@id='C']")
cx, cy = float(center.get("x")), float(center.get("y"))
print(f"路口中心坐标: ({cx}, {cy})")

# ---------- 第 2 步：读取轨迹，只保留路口附近的点 ----------
rows = []
time = 0.0
for event, elem in ET.iterparse(FCD_FILE, events=("start", "end")):
    if event == "start" and elem.tag == "timestep":
        time = float(elem.get("time"))
    elif event == "end" and elem.tag in ("vehicle", "person"):
        x, y = float(elem.get("x")), float(elem.get("y"))
        if (x - cx) ** 2 + (y - cy) ** 2 <= RADIUS ** 2:
            rows.append((time, elem.tag, elem.get("id"), x, y, float(elem.get("speed"))))
    elif event == "end" and elem.tag == "timestep":
        elem.clear()  # 释放内存

df = pd.DataFrame(rows, columns=["time", "kind", "id", "x", "y", "speed"])
df.to_csv("trajectories_near_junction.csv", index=False)
print(f"路口附近共有 {len(df)} 条轨迹记录")

peds = df[df["kind"] == "person"]
cars = df[df["kind"] == "vehicle"]
print(f"行人 {peds['id'].nunique()} 人，车辆 {cars['id'].nunique()} 辆")

# ---------- 第 3 步：对每一对"行人-车辆"计算 PET ----------
conflicts = []
car_xy = cars[["x", "y"]].to_numpy()
car_t = cars["time"].to_numpy()
car_id = cars["id"].to_numpy()

for pid, p in peds.groupby("id"):
    for _, pt in p.iterrows():
        # 这个行人点到所有车辆点的距离
        dist = np.hypot(car_xy[:, 0] - pt["x"], car_xy[:, 1] - pt["y"])
        near = dist < SAME_PLACE
        if not near.any():
            continue
        # 在同一位置上，时间差就是 PET
        dt = np.abs(car_t[near] - pt["time"])
        k = dt.argmin()
        if dt[k] < PET_LIMIT:
            conflicts.append((pid, car_id[near][k], pt["time"], pt["x"], pt["y"], dt[k]))

c = pd.DataFrame(conflicts, columns=["ped", "car", "time", "x", "y", "PET"])
# 同一对行人和车辆只保留最危险（PET 最小）的那一次
c = c.sort_values("PET").drop_duplicates(["ped", "car"])
c.to_csv("conflicts.csv", index=False)

n_severe = (c["PET"] < SEVERE).sum()
print(f"\n冲突（PET < {PET_LIMIT} 秒）: {len(c)} 次")
print(f"严重冲突（PET < {SEVERE} 秒）: {n_severe} 次")
if len(c):
    print(f"最小 PET: {c['PET'].min():.1f} 秒，平均 PET: {c['PET'].mean():.1f} 秒")

# ---------- 第 4 步：画图 ----------
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))

# 左图：冲突发生在哪里
ax1.scatter(cars["x"], cars["y"], s=1, c="lightgrey", label="Vehicle positions")
ax1.scatter(peds["x"], peds["y"], s=1, c="lightblue", label="Pedestrian positions")
sc = ax1.scatter(c["x"], c["y"], c=c["PET"], cmap="autumn", s=40,
                 vmin=0, vmax=PET_LIMIT, edgecolors="k", label="Conflicts")
plt.colorbar(sc, ax=ax1, label="PET (s)")
ax1.set_aspect("equal")
ax1.set_title("Where pedestrian-vehicle conflicts happen")
ax1.legend(loc="upper right", fontsize=8)

# 右图：PET 分布
ax2.hist(c["PET"], bins=np.arange(0, PET_LIMIT + 0.25, 0.25), color="steelblue")
ax2.axvline(SEVERE, color="red", linestyle="--", label=f"Severe threshold ({SEVERE} s)")
ax2.set_xlabel("PET (s)")
ax2.set_ylabel("Number of conflicts")
ax2.set_title("Distribution of PET")
ax2.legend()

plt.tight_layout()
plt.savefig("conflicts.png", dpi=150)
print("\n图已保存为 conflicts.png")
plt.show()
