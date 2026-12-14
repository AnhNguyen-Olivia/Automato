#!/usr/bin/env python3
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

# Load benchmark CSV files from the current folder
v1 = pd.read_csv("benchmark_V1.csv")
v2 = pd.read_csv("benchmark_V2.csv")
v3 = pd.read_csv("benchmark_V3.csv")

versions = [
    ("V1 (Single-Pose)", v1),
    ("V2 (Multi-Angle)", v2),
    ("V3 (IK-First)", v3),
]
short_labels = ["V1\n(Single-Pose)", "V2\n(Multi-Angle)", "V3\n(IK-First)"]

tiers = ["offset_clutter", "front_blocked", "tight_corridor"]
tier_labels = ["Offset Clutter\n(n=50)", "Front Blocked\n(n=100)", "Tight Corridor\n(n=50)"]
blocked_scenes = [4] + list(range(6, 21))  # 160 obstacle-blocked trials per version

# Compute metrics
succ_by_tier = []
time_all_means = []
time_ok_means = []
time_ok_sds = []
path_means = []
path_sds = []
blocked_counts = []

for _, df in versions:
    succ_by_tier.append([100.0 * df[df["tier"] == t]["success"].mean() for t in tiers])

    sub = df[df["scenario_id"].isin(blocked_scenes)]
    ok = sub[sub["success"] == True]

    blocked_counts.append(len(ok))
    time_all_means.append(sub["planning_time_s"].mean())
    time_ok_means.append(ok["planning_time_s"].mean())
    time_ok_sds.append(ok["planning_time_s"].std() if len(ok) > 1 else 0.0)
    path_means.append(ok["total_joint_path_rad"].mean())
    path_sds.append(ok["total_joint_path_rad"].std() if len(ok) > 1 else 0.0)

# ---------------------------------------------------------
# Figure 1: Success Rate by Difficulty Tier
# ---------------------------------------------------------
fig, ax = plt.subplots(figsize=(7.5, 5.0), dpi=300)
x = np.arange(len(tiers))
width = 0.25

for i, (label, _) in enumerate(versions):
    vals = succ_by_tier[i]
    bars = ax.bar(x + (i - 1) * width, vals, width, label=label)
    for bar, val in zip(bars, vals):
        ax.text(
            bar.get_x() + bar.get_width() / 2.0,
            val + 1.5,
            f"{val:.0f}%",
            ha="center",
            va="bottom",
            fontsize=9,
        )

ax.set_title("Success Rate by Difficulty Tier")
ax.set_ylabel("Success Rate (%)")
ax.set_xticks(x)
ax.set_xticklabels(tier_labels)
ax.set_ylim(0, 122)
ax.set_yticks([0, 20, 40, 60, 80, 100])
ax.grid(axis="y", linestyle="--", alpha=0.5)
ax.set_axisbelow(True)
ax.legend(loc="upper center", ncol=3, fontsize=8.5)

plt.tight_layout()
plt.savefig("fig1_success_rate.png", dpi=300)
plt.close(fig)

# ---------------------------------------------------------
# Figure 2: Planning Time on Obstacle-Blocked Trials
# ---------------------------------------------------------
fig, ax = plt.subplots(figsize=(7.0, 5.0), dpi=300)
x = np.arange(len(versions))
width = 0.35

bars_all = ax.bar(
    x - width / 2,
    time_all_means,
    width,
    label="All Blocked Trials (n=160)",
)
bars_ok = ax.bar(
    x + width / 2,
    time_ok_means,
    width,
    yerr=time_ok_sds,
    capsize=4,
    label="Successful Plans Only (Mean ± SD)",
)

for i, (b_all, b_ok) in enumerate(zip(bars_all, bars_ok)):
    ax.text(
        b_all.get_x() + b_all.get_width() / 2.0,
        time_all_means[i] + 0.12,
        f"{time_all_means[i]:.2f}s",
        ha="center",
        va="bottom",
        fontsize=9,
    )
    ok_text = (
        f"{time_ok_means[i]:.2f}s\n(n={blocked_counts[i]})"
        if blocked_counts[i] == 1
        else f"{time_ok_means[i]:.2f}s"
    )
    ax.text(
        b_ok.get_x() + b_ok.get_width() / 2.0,
        time_ok_means[i] + time_ok_sds[i] + 0.15,
        ok_text,
        ha="center",
        va="bottom",
        fontsize=9,
    )

ax.set_title("Planning Time on Obstacle-Blocked Trials")
ax.set_ylabel("Planning Time (s)")
ax.set_xticks(x)
ax.set_xticklabels(short_labels)
ax.set_ylim(0, 8.2)
ax.grid(axis="y", linestyle="--", alpha=0.5)
ax.set_axisbelow(True)
ax.legend(loc="upper right", fontsize=9)

plt.tight_layout()
plt.savefig("fig2_planning_time.png", dpi=300)
plt.close(fig)

# ---------------------------------------------------------
# Figure 3: Joint Path Length on Obstacle-Blocked Trials
# ---------------------------------------------------------
fig, ax = plt.subplots(figsize=(7.0, 5.0), dpi=300)
x = np.arange(len(versions))
width = 0.5

bars = ax.bar(
    x,
    path_means,
    width,
    yerr=path_sds,
    capsize=4,
    color=["C0", "C1", "C2"],
)

for i, bar in enumerate(bars):
    if blocked_counts[i] == 1:
        txt = f"{path_means[i]:.2f}\n(n=1)"
    else:
        txt = f"{path_means[i]:.2f} ± {path_sds[i]:.2f}"
    ax.text(
        bar.get_x() + bar.get_width() / 2.0,
        path_means[i] + path_sds[i] + 0.4,
        txt,
        ha="center",
        va="bottom",
        fontsize=9,
    )

ax.set_title("Joint Path Length on Successful Obstacle-Blocked Plans")
ax.set_ylabel("Total Joint Path Length (rad)")
ax.set_xticks(x)
ax.set_xticklabels(short_labels)
ax.set_ylim(0, 25.0)
ax.grid(axis="y", linestyle="--", alpha=0.5)
ax.set_axisbelow(True)

plt.tight_layout()
plt.savefig("fig3_joint_path.png", dpi=300)
plt.close(fig)

print("Saved:")
print(" - fig1_success_rate.png")
print(" - fig2_planning_time.png")
print(" - fig3_joint_path.png")