"""复盘 174221：uv run --with matplotlib python analyze.py 数据目录 task.json 输出目录。"""
import csv
import json
import math
from pathlib import Path
import statistics
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

source, task_file, output = map(Path, sys.argv[1:])
output.mkdir(parents=True, exist_ok=True)
meta = json.loads((source / "meta.json").read_text())
task = json.loads(task_file.read_text())
t0 = meta["started_at_mono_s"]
rows = lambda name: [json.loads(line) for line in (source / name).read_text().splitlines() if line.strip()]
states = [r for r in rows("state.jsonl") if r["mono"] >= t0]
events = [e for e in rows("events.jsonl") if e["event"] == "gait"]
times = [r["mono"] - t0 for r in states]
durations = [events[i+1]["mono"] - events[i]["mono"] for i in range(0, len(events), 2)]
with (output / "aligned.csv").open("w") as handle:
    writer = csv.writer(handle)
    writer.writerow(["elapsed_s", "mono", "x", "y", "yaw", "gait", "cmd_v", "safe_v", "out_v", "fusion_v", "cmd_w", "out_w", "fusion_w"])
    for t, r in zip(times, states):
        writer.writerow([t, r["mono"], *[r["pose"][k] for k in ("x", "y", "yaw")], r["chassis"]["gait"],
                         *[r[k]["v"] for k in ("cmd", "safe", "out", "actual")],
                         *[r[k]["w"] for k in ("cmd", "out", "actual")]])
summary = {"task_id": task["task_id"], "t0_mono": t0, "states_in_task": len(states),
           "stairs_durations_s": durations, "stairs_total_s": sum(durations), "phases": []}
for lo, hi in [(40, 70), (73, 83), (83, 220)]:
    samples = [r for t, r in zip(times, states) if lo <= t < hi]
    summary["phases"].append({"seconds": [lo, hi], "samples": len(samples),
        "mean_v": {k: statistics.mean(r[k]["v"] for r in samples) for k in ("cmd", "safe", "out", "actual")},
        "out_forward_fraction": sum(r["out"]["v"] > .02 for r in samples) / len(samples)})
(output / "metrics.json").write_text(json.dumps(summary, indent=2) + "\n")

fig = plt.figure(figsize=(12, 9), layout="constrained")
gs = fig.add_gridspec(4, 2, width_ratios=[1.05, 1.8])
ax = fig.add_subplot(gs[:, 0])
ref = task["reference_path"]
ax.plot([p["x"] for p in ref], [p["y"] for p in ref], "k--", label="Reference route")
ax.plot([p["x"] for p in ref[3:5]], [p["y"] for p in ref[3:5]], color="orange", lw=5, alpha=.5, label="Stair section")
sc = ax.scatter([r["pose"]["x"] for r in states], [r["pose"]["y"] for r in states], c=times, s=5, cmap="viridis")
ax.scatter(states[-1]["pose"]["x"], states[-1]["pose"]["y"], marker="x", color="red", s=70, label="Stopped")
ax.set(xlabel="Map X (m)", ylabel="Map Y (m)", title="RTK + IMU trajectory", aspect="equal")
ax.legend(fontsize=8, loc="upper left")
fig.colorbar(sc, ax=ax, label="Seconds since task start", shrink=.55)
axes = [fig.add_subplot(gs[i, 1]) for i in range(4)]
axes[0].step(times, [r["chassis"]["gait"] == 12291 for r in states], where="post", color="tab:purple")
axes[0].set(yticks=[0, 1], yticklabels=["Flat 12290", "Stairs 12291"], title="8 stair attempts; only 22.32 s in stair gait")
for key, label in [("cmd", "Controller"), ("out", "Sent"), ("actual", "RTK+IMU estimate")]:
    axes[1].plot(times, [r[key]["v"] for r in states], lw=.8, label=label)
axes[1].set(ylabel="Forward speed (m/s)")
axes[1].legend(fontsize=8, ncol=3)
axes[2].plot(times, [r["cmd"]["w"] for r in states], label="Controller", lw=.8)
axes[2].plot(times, [r["out"]["w"] for r in states], label="Sent", lw=.8)
axes[2].set(ylabel="Turn rate (rad/s)")
# 沿楼梯入口至出口方向的有符号投影；不等同于系统的单调路线进度。
a, b = ref[3:5]
length = math.hypot(b["x"]-a["x"], b["y"]-a["y"])
projected = [((r["pose"]["x"]-a["x"])*(b["x"]-a["x"]) + (r["pose"]["y"]-a["y"])*(b["y"]-a["y"])) / length for r in states]
axes[3].plot(times, projected, lw=1, label="Projection from stair entry")
axes[3].axhline(length, color="orange", ls="--", label="Stair exit")
axes[3].set(ylabel="Along stair axis (m)", xlabel="Seconds since task start", ylim=(-1, 3.8))
axes[3].legend(fontsize=8)
for ax in axes:
    ax.set_xlim(0, 220.2)
    ax.grid(alpha=.2)
    for i in range(0, len(events), 2):
        ax.axvspan(events[i]["mono"]-t0, events[i+1]["mono"]-t0, color="tab:purple", alpha=.09)
fig.suptitle("174221_1732587f | 2026-11-26 17:42 | failed", fontsize=14)
fig.savefig(output / "timeline.png", dpi=160)
print(json.dumps(summary, indent=2))
