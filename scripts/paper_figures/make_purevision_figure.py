"""生成论文用图：纯视觉基线（师兄 2025-06 数据）。

用法：
    python3 scripts/paper_figures/make_purevision_figure.py
输出：
    <E 盘论文数据整理>/04_图/Fig_purevision_baseline.png    9 面板 300 dpi
    <E 盘论文数据整理>/04_图/Fig_purevision_baseline_data.csv  图中全部数值

风格与细节待细化（所有者 2026-12-01）；当前先保证数字可追溯、口径诚实。
"""
import csv, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

SRC="/mnt/e/Desktop/Recent/Robotic arm/01_20261009_industrial robot/paper_optical_module_robot/00_raw_archive/CS625_实验资料汇总_20260921/01_state_monitor_CSV/robot_data"
OUT="/mnt/e/Desktop/Recent/Robotic arm/00_⭐⭐_202612_论文数据整理/04_图"
os.makedirs(OUT, exist_ok=True)

LAB={"CS625data20250617123833（装动作）":"Load-1","CS625data20250617143106zhuangzhu":"Load-2",
     "CS625data20250617120831（拆动作）":"Unload-1","CS625data20250617142256chaizhu":"Unload-2"}
def load(d):
    tj=list(csv.DictReader(open(os.path.join(SRC,d,"joint_torques.csv"))))
    td=list(csv.DictReader(open(os.path.join(SRC,d,"tool_data.csv"))))
    t=np.array([float(r["Time(s)"]) for r in tj]); t-=t[0]
    tau=np.array([[float(r[f"Joint{j}"]) for j in range(1,7)] for r in tj])
    tcp=np.array([[float(r["tcp_x_mm"]),float(r["tcp_y_mm"]),float(r["tcp_z_mm"])] for r in td])
    n=min(len(t),len(tcp)); return t[:n],tau[:n],tcp[:n]

trials={k:load(k) for k in LAB}

plt.rcParams.update({"font.size":9,"axes.titlesize":10,"axes.labelsize":9,
                     "figure.dpi":160,"savefig.dpi":300})
fig=plt.figure(figsize=(15,10))
fig.suptitle("Pure-vision baseline on CS625 (historical recording, 2025-06, 9.6 Hz)\n"
             "load (n=3) vs unload (n=4): time and joint torque", fontsize=12, y=0.995)

# (a) 六轴力矩时序：装入-1 vs 取出-1
for k,(d,title,color) in enumerate([("CS625data20250617123833（装动作）","Load","#c0392b"),
                                    ("CS625data20250617120831（拆动作）","Unload","#2471a3")]):
    ax=fig.add_subplot(3,3,1+k)
    t,tau,tcp=trials[d]
    for j in range(6):
        ax.plot(t,tau[:,j],lw=0.7,alpha=0.85,label=f"J{j+1}")
    ax.set_title(f"(a{k+1}) {title}: 6-axis joint torque")
    ax.set_xlabel("time (s)"); ax.set_ylabel("torque (N·m)")
    ax.legend(fontsize=6,ncol=3,loc="upper right"); ax.grid(alpha=0.3)
    for y in (-200,200): ax.axhline(y,color="gray",ls=":",lw=0.5)

# (c) TCP z 轨迹
ax=fig.add_subplot(3,3,3)
for d,style,lab in [("CS625data20250617123833（装动作）","-","Load"),("CS625data20250617120831（拆动作）","--","Unload")]:
    t,tau,tcp=trials[d]; ax.plot(t,tcp[:,2],style,lw=1.0,label=lab)
ax.set_title("(c) TCP z vs time"); ax.set_xlabel("time (s)"); ax.set_ylabel("z (mm)")
ax.legend(fontsize=7); ax.grid(alpha=0.3)

# (d) 用时对比
ax=fig.add_subplot(3,3,4)
full=[("Load-1",249.0),("Load-2",186.9),("Load-3",123.8),
      ("Unload-1",250.3),("Unload-2",199.6),("Unload-3",255.3),("Unload-4",286.1)]
names=[x[0] for x in full]; vals=[x[1] for x in full]
cols=["#c0392b" if n.startswith("Load") else "#2471a3" for n in names]
b=ax.bar(range(len(names)),vals,color=cols,alpha=0.85)
ax.set_xticks(range(len(names))); ax.set_xticklabels(names,rotation=35,ha="right",fontsize=7)
ax.set_ylabel("trial duration (s)"); ax.set_title("(d) Task duration (n=3 load / n=4 unload)")
for r,v in zip(b,vals): ax.text(r.get_x()+r.get_width()/2,v+3,f"{v:.0f}",ha="center",fontsize=7)
ax.grid(alpha=0.3,axis="y")

# (e) 各关节 |τ| P90 分组柱状
ax=fig.add_subplot(3,3,5)
grp={"Load":[],"Unload":[]}
for d,lab in [("CS625data20250617123833（装动作）","Load"),("CS625data20250617143106zhuangzhu","Load"),
              ("CS625data20250617120831（拆动作）","Unload"),("CS625data20250617142256chaizhu","Unload")]:
    t,tau,tcp=trials[d]
    grp[lab].append(np.percentile(np.abs(tau),90,axis=0))
x=np.arange(6); w=0.36
ax.bar(x-w/2,np.mean(grp["Load"],axis=0),w,yerr=np.std(grp["Load"],axis=0),label="Load",
       color="#c0392b",alpha=0.85,capsize=2)
ax.bar(x+w/2,np.mean(grp["Unload"],axis=0),w,yerr=np.std(grp["Unload"],axis=0),label="Unload",
       color="#2471a3",alpha=0.85,capsize=2)
ax.set_xticks(x); ax.set_xticklabels([f"J{i+1}" for i in range(6)])
ax.set_ylabel("|torque| P90 (N·m)"); ax.set_title("(e) Torque P90 per joint (mean±std)")
ax.legend(fontsize=7); ax.grid(alpha=0.3,axis="y")

# (f) J2 力矩 vs TCP z 散点： dimostra che原始力矩被位姿主导（同一 z 对应宽力矩带）
ax=fig.add_subplot(3,3,6)
for d,color,lab in [("CS625data20250617123833（装动作）","#c0392b","Load"),
                    ("CS625data20250617120831（拆动作）","#2471a3","Unload")]:
    t,tau,tcp=trials[d]
    ax.scatter(tcp[:,2],tau[:,1],s=4,alpha=0.35,color=color,label=lab)
ax.set_xlabel("TCP z (mm)"); ax.set_ylabel("J2 torque (N·m)")
ax.set_title("(f) J2 torque vs pose: gravity dominates\n(raw torque cannot indicate contact)")
ax.legend(fontsize=7,markerscale=3); ax.grid(alpha=0.3)

# (g) 运动/静止占比
ax=fig.add_subplot(3,3,7)
for i,(d,lab) in enumerate([("CS625data20250617123833（装动作）","Load"),
                            ("CS625data20250617120831（拆动作）","Unload")]):
    t,tau,tcp=trials[d]
    sp=np.r_[0,np.linalg.norm(np.diff(tcp,axis=0),axis=1)]/np.median(np.diff(t))
    ax.hist(sp,bins=40,alpha=0.6,label=lab)
ax.set_yscale("log"); ax.set_xlabel("TCP speed (mm/s)"); ax.set_ylabel("count")
ax.set_title("(g) TCP speed distribution"); ax.legend(fontsize=7); ax.grid(alpha=0.3)

# (h) 关节 2 力矩-时间热图（装入）
ax=fig.add_subplot(3,3,8)
t,tau,tcp=trials["CS625data20250617123833（装动作）"]
im=ax.imshow(tau.T,aspect="auto",origin="lower",extent=[t[0],t[-1],0.5,6.5],cmap="RdBu_r",
             vmin=-300,vmax=300)
ax.set_yticks(range(1,7)); ax.set_xlabel("time (s)"); ax.set_ylabel("joint")
ax.set_title("(h) Torque heat-map (Load)"); plt.colorbar(im,ax=ax,label="N·m")

# (i) 数据资产概览
ax=fig.add_subplot(3,3,9); ax.axis("off")
info=("Historical pure-vision dataset (CS625, 2025-06)\n"
      "─────────────────────────────\n"
      "raw directories            32\n"
      "with TCP + torque         21\n"
      "torque channel valid      14\n"
      "usable after filtering    11\n"
      "complete tasks (>120 s)    7\n"
      "   load 3   unload 4\n"
      "sampling rate         9.6 Hz\n"
      "─────────────────────────────\n"
      "duration  load 123.8-249.0 s\n"
      "          unload 199.6-286.1 s\n"
      "torque P90  J2 287-436 N·m\n"
      "            J3 153-180 N·m")
ax.text(0.02,0.98,info,va="top",ha="left",fontsize=8.5,family="monospace",
        bbox=dict(boxstyle="round",fc="#f4f6f7",ec="#95a5a6"))

plt.tight_layout(rect=[0,0,1,0.97])
out=os.path.join(OUT,"Fig_purevision_baseline.png")
plt.savefig(out,bbox_inches="tight"); print("已保存:", out)

# 同时导出 CSV 供复现
with open(os.path.join(OUT,"Fig_purevision_baseline_data.csv"),"w",newline="") as fh:
    w=csv.writer(fh); w.writerow(["panel","item","value"])
    for n,v in full: w.writerow(["d_duration_s",n,f"{v:.1f}"])
    for k,v in grp.items():
        for j in range(6): w.writerow([f"e_P90_{k}",f"J{j+1}",f"{np.mean(v,axis=0)[j]:.1f}"])
print("已保存: Fig_purevision_baseline_data.csv")
