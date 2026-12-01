"""Offline viewer: turn a recorded session into something you can look at.

    python -m tiltscan.view sessions/20261201_221044
    -> sessions/<stamp>/view.html   interactive 3D cloud (open in any browser, any device)
    -> sessions/<stamp>/topdown.png top-down view (if matplotlib is installed)

IMPORTANT: there is no pose estimation yet. Every revolution is placed as if the device
did not move. So:
  * device held still  -> you see one true tilted slice of the room
  * device moved       -> the revolutions smear/overlap; that is expected, NOT a bug.
A real map of a moving scan needs the IMU + scan-matching step (see README roadmap).
"""
import argparse
import glob
import json
from pathlib import Path

import numpy as np

from .geometry import polar_to_device


def load(session):
    s = Path(session)
    meta = json.load(open(s / "meta.json"))
    R = np.array(meta["R_lidar_to_device"])
    t = np.array(meta["t_lidar_to_device_m"])
    pts, rev_idx = [], []
    for i, f in enumerate(sorted(glob.glob(str(s / "scans" / "*.npz")))):
        d = np.load(f)
        p = polar_to_device(d["angles_deg"], d["ranges_m"], R, t)
        pts.append(p)
        rev_idx.append(np.full(len(p), i))
    return np.concatenate(pts), np.concatenate(rev_idx)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("session")
    ap.add_argument("--max-points", type=int, default=200000)
    a = ap.parse_args()
    P, rev = load(a.session)
    if len(P) > a.max_points:
        k = np.random.default_rng(0).choice(len(P), a.max_points, replace=False)
        P, rev = P[k], rev[k]
    print(f"{len(P)} points; x[{P[:,0].min():.2f},{P[:,0].max():.2f}] "
          f"y[{P[:,1].min():.2f},{P[:,1].max():.2f}] z[{P[:,2].min():.2f},{P[:,2].max():.2f}] m")
    out = Path(a.session)

    try:
        import plotly.graph_objects as go
        fig = go.Figure(go.Scatter3d(
            x=P[:, 0], y=P[:, 1], z=P[:, 2], mode="markers",
            marker=dict(size=1.5, color=P[:, 2], colorscale="Turbo",
                        colorbar=dict(title="height m"))))
        fig.update_layout(scene=dict(aspectmode="data", xaxis_title="forward m",
                                     yaxis_title="left m", zaxis_title="up m"),
                          margin=dict(l=0, r=0, t=0, b=0))
        fig.write_html(out / "view.html", include_plotlyjs="cdn")
        print("wrote", out / "view.html")
    except ImportError:
        print("pip install plotly  for the interactive 3D view")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        plt.figure(figsize=(7, 7))
        plt.scatter(P[:, 1], P[:, 0], s=0.5, c=rev, cmap="viridis")
        plt.plot(0, 0, "r^")
        plt.axis("equal")
        plt.xlabel("left (m)")
        plt.ylabel("forward (m)")
        plt.gca().invert_xaxis()
        plt.title("top-down, colour = revolution number")
        plt.savefig(out / "topdown.png", dpi=130, bbox_inches="tight")
        print("wrote", out / "topdown.png")
    except ImportError:
        pass


if __name__ == "__main__":
    main()