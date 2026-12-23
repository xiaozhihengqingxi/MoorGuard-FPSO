"""把 fn_harness.exe 的 CSV 结果画成图, 用来核对 LabVIEW 里应看到的效果。"""
import csv
import glob
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, "results")
TITLES = {
    "normal": "正常作业", "typhoon_snap": "台风松弛冲击", "corrosion": "腐蚀/附着退化",
    "angle_drift": "倾角传感器漂移", "wire_break": "断丝冲击", "line_break": "断缆失效",
}


def load(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    return {k: [float(r[k]) for r in rows] for k in rows[0]}


for feat_path in sorted(glob.glob(os.path.join(RES, "feat_*.csv"))):
    key = os.path.basename(feat_path)[7:-4]
    wave = load(feat_path.replace("feat_", "wave_"))
    feat = load(feat_path)
    fig, ax = plt.subplots(4, 1, figsize=(11, 11), sharex=True)
    fig.suptitle(f"工况: {TITLES.get(key, key)}  (目标缆 L1, 60 s 时切换工况)", fontsize=14)
    for i in range(1, 5):
        ax[0].plot(wave["t"], wave[f"TA{i}"], lw=0.8, label=f"L{i} 倾角法")
    ax[0].plot(wave["t"], wave["Tt1"], "k--", lw=0.8, label="L1 真值")
    ax[0].set_ylabel("顶端张力 kN"); ax[0].legend(ncol=5, fontsize=8)
    ax[1].plot(wave["t"], wave["acc1"], lw=0.5)
    ax[1].set_ylabel("L1 加速度 m/s²")
    for i in range(1, 5):
        ax[2].plot(feat["t"], feat[f"TB{i}"], lw=1, label=f"L{i} 频率法 TB")
        ax[2].plot(feat["t"], feat[f"TA{i}"], ":", lw=1, label=f"L{i} 倾角法 TA")
    ax[2].set_ylabel("窗口张力 kN"); ax[2].legend(ncol=4, fontsize=7)
    for i in range(1, 5):
        ax[3].plot(feat["t"], feat[f"HI{i}"], lw=1.2, label=f"L{i} HI")
    ax[3].plot(feat["t"], feat["HIall"], "k", lw=2, label="综合 HI")
    ax3b = ax[3].twinx()
    ax3b.step(feat["t"], feat["code1"], "r", where="post", lw=1, label="L1 诊断码")
    ax3b.set_ylim(-0.5, 6.5); ax3b.set_ylabel("L1 诊断码", color="r")
    ax[3].set_ylabel("健康指数"); ax[3].set_ylim(-5, 105); ax[3].legend(ncol=5, fontsize=8, loc="lower left")
    ax[3].set_xlabel("时间 s")
    for a in ax:
        a.axvline(60, color="gray", ls="--", lw=0.8)
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(RES, f"plot_{key}.png"), dpi=90)
    plt.close(fig)
print("plots saved")
