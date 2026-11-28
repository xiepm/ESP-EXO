"""Compare recorded motor velocity with sampled angle changes; no 100 Hz reconstruction."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

p = argparse.ArgumentParser(description=__doc__)
p.add_argument("recording", type=Path)
p.add_argument("output", type=Path)
a = p.parse_args()
a.output.mkdir(parents=True, exist_ok=True)
with a.recording.open(encoding="utf-8-sig", newline="") as f:
    rows = list(csv.DictReader(f))
t = np.array([float(r["timestampMs"]) for r in rows]) / 1000
t -= t[0]
assert np.all(np.diff(t) > 0), "Split repeated sessions/time resets before analysis"
result = dict(recording=str(a.recording), sha256=hashlib.sha256(a.recording.read_bytes()).hexdigest(),
              samples=len(rows), duration_s=float(t[-1]),
              interval_s=np.quantile(np.diff(t), [0, .5, 1]).tolist(), sides={},
              caveat="10 Hz differences are interval averages. Central differences are offline, "
                     "noncausal comparisons, not control velocities or ground truth. "
                     "Correlated angle and velocity may share an upstream error.")
fig, axes = plt.subplots(3, 2, figsize=(14, 9), layout="constrained")
selected = []
for col, side in enumerate(["left", "right"]):
    def series(key):
        return np.array([float(r[side + key]) if r[side + key] else np.nan for r in rows])
    q, v = series("PositionDeg"), series("VelocityDegS")
    dq = np.diff(q) / np.diff(t)
    central = (q[2:] - q[:-2]) / (t[2:] - t[:-2])
    end_average = (v[1:] + v[:-1]) / 2
    central_mask = (abs(v[1:-1]) > 50) & (abs(central) > 50)
    flip = (v[1:] * v[:-1] < 0) & (abs(v[1:]) > 50) & (abs(v[:-1]) > 50)
    info = dict(min_velocity=float(v.min()), max_velocity=float(v.max()),
                above_600_samples=int(sum(abs(v) > 600)),
                above_1000_samples=int(sum(abs(v) > 1000)),
                flips_both_above_50=int(sum(flip)),
                central_comparison_both_above_50=int(sum(central_mask)),
                central_opposite_both_above_50=int(sum(central_mask & (v[1:-1] * central < 0))),
                velocity_vs_central_correlation=float(np.corrcoef(v[1:-1], central)[0, 1]),
                endpoint_average_vs_displacement_correlation=float(np.corrcoef(end_average, dq)[0, 1]))
    # Explicit, reproducible window of interest from the latest recording.
    if side == "left":
        mask = t >= 63
        vv, qq = v[mask], q[mask]
        info["tail_from_63_s"] = dict(samples=int(mask.sum()), duration_s=float(t[mask][-1]-t[mask][0]),
            angle_span_deg=float(np.ptp(qq)), velocity_min=float(vv.min()), velocity_max=float(vv.max()),
            velocity_abs_above_3=int(sum(abs(vv) > 3)),
            applied_nonzero_samples=int(sum(abs(series("AppliedTorqueNm")[mask]) > .0005)))
    result["sides"][side] = info
    axes[0, col].plot(t, v, lw=.8, label="Motor-reported instantaneous velocity")
    axes[0, col].plot(t[1:-1], central, lw=.8, alpha=.8, label="Centered angle difference (~200 ms)")
    axes[0, col].set_title(side.capitalize() + ": velocity comparison")
    axes[0, col].set_ylabel("deg/s")
    mask = (t >= 33) & (t <= 35.5)
    axes[1, col].plot(t[mask], q[mask], "o-", ms=3, color="tab:green")
    axes[1, col].set_ylabel("Angle (deg)")
    axis2 = axes[1, col].twinx()
    axis2.plot(t[mask], v[mask], ".--", color="tab:orange", alpha=.8)
    axis2.set_ylabel("Motor velocity (deg/s)", color="tab:orange")
    axes[1, col].set_title("Large sign changes: angle (green), velocity (orange)")
    for i in np.flatnonzero(mask):
        selected.append([side, t[i], q[i], v[i]])
    mask = t >= 63
    axes[2, col].plot(t[mask], q[mask]-q[mask][0], "o-", ms=2, color="tab:green")
    axes[2, col].set_ylabel("Angle relative to first point (deg)")
    axis2 = axes[2, col].twinx()
    axis2.plot(t[mask], v[mask], ".-", color="tab:orange", lw=.7)
    axis2.set_ylabel("Motor velocity (deg/s)", color="tab:orange")
    axes[2, col].set_title("Last 7.7 s: left nearly stationary; right still moves")
    for ax in axes[:, col]:
        ax.grid(alpha=.2)
        ax.set_xlabel("Time since recording start (s)")
    axes[0, col].legend(fontsize=7)
fig.suptitle("Recorded speed audit — no interpolation to invent 100 Hz samples")
fig.savefig(a.output / "velocity-audit.png", dpi=160)
plt.close(fig)
(a.output / "summary.json").write_text(json.dumps(result, ensure_ascii=False, indent=2)+"\n")
with (a.output / "reversal-examples.csv").open("w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["side", "time_s", "angle_deg", "motor_velocity_deg_s"])
    w.writerows(selected)
print(json.dumps(result, ensure_ascii=False, indent=2))
