"""Stage 1 demo: draws the workspace, both IK solutions, and a path check.

Run:  python demos/stage1_kinematics.py   -> writes demos/stage1_kinematics.png
"""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from config import Settings, rad_to_deg
from kinematics import Elbow, elbow_point, fk, ik_solutions, solve_path

s = Settings.load()
g, table = s.geometry(), s.table()

fig, axes = plt.subplots(1, 2, figsize=(13, 6.5))

# ---- left: workspace + both elbow solutions -------------------------------
ax = axes[0]
n = 301
half = table.size / 2
xs = np.linspace(table.center_x - half, table.center_x + half, n)
ys = np.linspace(table.center_y - half, table.center_y + half, n)
count = np.zeros((n, n))
for i, y in enumerate(ys):
    for j, x in enumerate(xs):
        if table.contains(x, y):
            count[i, j] = len(ik_solutions(x, y, g))
cmap = matplotlib.colors.ListedColormap(["#f4efe6", "#e3c98f", "#b8d4a8"])
ax.imshow(count, origin="lower", extent=(xs[0], xs[-1], ys[0], ys[-1]), cmap=cmap, vmin=0, vmax=2)
ax.add_patch(plt.Circle((table.center_x, table.center_y), half, fill=False, lw=2, color="#6b5b45"))
ax.add_patch(plt.Circle((table.center_x, table.center_y), table.usable_half, fill=False, ls="--", color="#6b5b45"))

for target, col in [((180, 120), "#1f5fa8"), ((-90, -200), "#a8321f")]:
    for e, q in ik_solutions(*target, g).items():
        ex, ey = elbow_point(q, g)
        px, py = fk(q, g)
        ax.plot([0, ex, px], [0, ey, py], marker="o", color=col, lw=3 if e is Elbow.DOWN else 1.5,
                ls="-" if e is Elbow.DOWN else "--", ms=4,
                label=f"{target} {e.value}: θ1={rad_to_deg(q[0]):.0f}°, θ2={rad_to_deg(q[1]):.0f}°")
ax.plot(0, 0, "ks", ms=8)
ax.set_title(f"Workspace  L1={s.l1_mm:g}, L2={s.l2_mm:g} mm, θ2 ∈ [{s.theta2_min_deg:g}°, {s.theta2_max_deg:g}°]\n"
             "green: both elbows reach · tan: one elbow · cream: unreachable")
ax.set_aspect("equal"); ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)")
ax.legend(fontsize=8, loc="lower left")

# ---- right: a path solved in joint space ----------------------------------
ax = axes[1]
t = np.linspace(0, 2 * math.pi, 720)
path = list(zip(60 + 255 * np.cos(t), 255 * np.sin(t) * 0.8))   # off-center ellipse, clips the edge
sol = solve_path(path, g, s.elbow(), table, s.max_joint_step())
ok = np.array([q is not None for q in sol.joints])
P = np.array(path)
ax.add_patch(plt.Circle((table.center_x, table.center_y), table.usable_half, fill=False, ls="--", color="#6b5b45"))
ax.add_patch(plt.Circle((0, 0), g.r_max, fill=False, color="#999"))
ax.plot(P[ok, 0], P[ok, 1], ".", color="#2a7a3a", ms=3, label=f"reachable ({ok.sum()})")
ax.plot(P[~ok, 0], P[~ok, 1], "x", color="#c0392b", ms=4, label=f"flagged unreachable ({(~ok).sum()}), never sent")
for i in sol.jumps:
    ax.plot(*P[i], "o", mfc="none", mec="#7b2cbf", ms=14, mew=2)
if sol.jumps:
    ax.plot([], [], "o", mfc="none", mec="#7b2cbf", ms=10, mew=2,
            label=f"θ1 wrap jump flagged ({len(sol.jumps)})")
ax.plot(0, 0, "ks", ms=8)
ax.set_title(f"solve_path: elbow-{sol.elbow.value} for the whole path, no flips")
ax.set_aspect("equal"); ax.set_xlim(-310, 310); ax.set_ylim(-310, 310)
ax.legend(fontsize=8, loc="lower left")

out = ROOT / "demos" / "stage1_kinematics.png"
fig.tight_layout()
fig.savefig(out, dpi=110)
print(f"wrote {out}")
print(f"path: {len(path)} pts, elbow={sol.elbow.value}, unreachable={len(sol.unreachable)}, jumps={sol.jumps}")
