"""Picture of a scored annex5 run: the last /map snapshot (turned into the
Gazebo frame) over the true walls, plus the true path and the closest wall
approach. Needs matplotlib + numpy.

    python sim/tools/render_run.py RUN_DIR OUT.png [SLAM_START_YAW]

SLAM_START_YAW: the SLAM yaw at the start (first DBG line, slam=x,y,YAW) --
with FCU odometry Cartographer's map frame starts turned (~1.2 rad)."""
import sys, json, glob, csv, math, os
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import score_run as sr
run, out = sys.argv[1], sys.argv[2]
maze = sr.load_annex5()
rows = list(csv.DictReader(open(os.path.join(run, "run.csv"))))
T = np.array([[float(r["t"]), float(r["x"]), float(r["y"]), float(r["z"]), float(r["yaw"])] for r in rows])
yaw0 = T[0, 4]; X0, Y0 = T[0, 1], T[0, 2]
maps = sorted(glob.glob(os.path.join(run, "maps", "*.json")))
fig, ax = plt.subplots(figsize=(9, 9), dpi=110)
if maps:
    g = json.load(open(maps[-1])); i = g["info"]; r = i["resolution"]; W, H = i["width"], i["height"]
    ox, oy = i["origin"]["position"]["x"], i["origin"]["position"]["y"]
    d = np.array(g["data"]).reshape(H, W)
    ys, xs = np.mgrid[0:H, 0:W]
    mx = ox + (xs + 0.5) * r; my = oy + (ys + 0.5) * r
    rot = yaw0 - (float(sys.argv[3]) if len(sys.argv) > 3 else 0.0)
    c, s = math.cos(rot), math.sin(rot)
    gx = X0 + c * mx - s * my; gy = Y0 + s * mx + c * my
    for mask, col, sz in ((d >= 50, "#333333", 3), ((d >= 0) & (d < 48), "#cfe8ff", 3)):
        ax.scatter(gx[mask], gy[mask], s=sz, c=col, marker="s", linewidths=0)
for x0, y0, x1, y1 in maze.segments:
    ax.plot([x0, x1], [y0, y1], color="#e0457b", lw=1.6, alpha=0.8)
air = T[:, 3] > T[0, 3] + 0.3
ax.plot(T[air, 1], T[air, 2], color="#2a7de1", lw=1.0)
sc = json.load(open(os.path.join(run, "run.score.json"))) if os.path.exists(os.path.join(run, "run.score.json")) else {}
if sc.get("min_clearance_at"):
    m = sc["min_clearance_at"]; ax.plot(m["x"], m["y"], "x", color="red", ms=12, mew=3)
ax.plot(X0, Y0, "o", color="green", ms=8)
ax.plot(T[-1, 1], T[-1, 2], "s", color="orange", ms=8)
ax.set_aspect("equal"); ax.set_xlim(-1.5, 15.5); ax.set_ylim(-0.5, 16.5)
ax.set_xticks(range(-1, 16)); ax.set_yticks(range(0, 17)); ax.grid(alpha=0.15)
name = os.path.basename(run.rstrip("/\\"))
ax.set_title(f"{name}  flight {sc.get('flight_time_s','?')} s  seen {sc.get('seen_pct','?')}%  visited {sc.get('visited_pct','?')}%  min wall {sc.get('min_wall_clearance_m','?')} m  returned {sc.get('returned','?')}\n"
             "pink = true walls, grey/blue = SLAM map (last snapshot), blue line = true path, red x = closest wall approach", fontsize=8)
fig.savefig(out, bbox_inches="tight"); print("wrote", out)
