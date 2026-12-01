"""Offline viewer: turn a recorded session into something you can look at.

    python -m tiltscan.view sessions/<stamp>            # uses imu.csv automatically if present
    python -m tiltscan.view sessions/<stamp> --no-imu   # old behaviour: ignore the IMU
    -> view.html    interactive 3D cloud (open in any browser)
    -> topdown.png  top-down plan, colour = height above the sensor
    -> sides.png    two vertical cross-sections (forward-up and left-up): walls should be vertical lines

What the IMU buys you: every lidar point is rotated into a GRAVITY-ALIGNED world frame using the
orientation at the moment that point was measured. So turning the device in place, nodding or
tilting it all produce a consistent room.

What it does NOT give you: position. Translation is still assumed zero (the device stays at one
spot and rotates). Walking around needs scan matching - the next step. MPU6050 yaw also drifts
slowly (gyro only, no compass); check `yaw drift` in the printout by ending the scan at the heading
you started from.
"""
import argparse
import glob
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from .geometry import polar_to_device
from . import pose


def sample_times(a_deg, t0, t1):
    """Per-point time: points arrive in angle order from the revolution start."""
    rel = (a_deg - a_deg[0]) % 360.0
    return t0 + rel / 360.0 * (t1 - t0)


def load(session, use_imu=True):
    s = Path(session)
    meta = json.load(open(s / "meta.json"))
    R = np.array(meta["R_lidar_to_device"])
    t = np.array(meta["t_lidar_to_device_m"])
    imu_path = s / "imu.csv"
    rots = None
    if use_imu and imu_path.exists():
        ti, acc, gyr = pose.load_imu(imu_path)
        rots = pose.orientations(ti, acc, gyr, meta.get("imu_gyro_bias_dps"))
    pts, rev_idx, tt = [], [], []
    for i, f in enumerate(sorted(glob.glob(str(s / "scans" / "*.npz")))):
        d = np.load(f)
        if len(d["angles_deg"]) < 3:
            continue
        p = polar_to_device(d["angles_deg"], d["ranges_m"], R, t)
        ts = sample_times(d["angles_deg"], float(d["t_start"]), float(d["t_end"]))
        if rots is not None:
            p = pose.at_times(ti, rots, ts).apply(p)
        pts.append(p)
        rev_idx.append(np.full(len(p), i))
        tt.append(ts)
    info = {"imu": rots is not None}
    if rots is not None:
        yaw = rots.as_euler("ZYX", degrees=True)[:, 0]
        info["yaw_total_deg"] = float(np.unwrap(np.radians(yaw))[-1] * 180 / np.pi - yaw[0])
        info["imu_hz"] = float(len(ti) / (ti[-1] - ti[0]))
    return np.concatenate(pts), np.concatenate(rev_idx), info


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("session")
    ap.add_argument("--max-points", type=int, default=200000)
    ap.add_argument("--no-imu", action="store_true")
    a = ap.parse_args()
    P, rev, info = load(a.session, not a.no_imu)
    if info["imu"]:
        print(f"IMU orientation applied ({info['imu_hz']:.0f} Hz). Net yaw change over the session: "
              f"{info['yaw_total_deg']:+.1f} deg  (if you ended where you started, this is ~ the drift + your own turning)")
    else:
        print("No IMU orientation: every revolution placed as if the device never moved.")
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
            marker=dict(size=1.5, color=P[:, 2], colorscale="Turbo", colorbar=dict(title="height m"))))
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
        sc = plt.scatter(P[:, 1], P[:, 0], s=0.5, c=P[:, 2], cmap="turbo")
        plt.colorbar(sc, label="height above sensor (m)", shrink=0.8)
        plt.plot(0, 0, "k^")
        plt.axis("equal")
        plt.xlabel("left (m)"); plt.ylabel("forward (m)")
        plt.gca().invert_xaxis()
        plt.title("top-down" + (" (IMU gravity-aligned)" if info["imu"] else " (no IMU)"))
        plt.savefig(out / "topdown.png", dpi=130, bbox_inches="tight")
        plt.close()
        print("wrote", out / "topdown.png")
        fig, ax = plt.subplots(1, 2, figsize=(11, 5))
        for k, (i, lab) in enumerate([(0, "forward (m)"), (1, "left (m)")]):
            ax[k].scatter(P[:, i], P[:, 2], s=0.5, c=P[:, 2], cmap="turbo")
            ax[k].set_xlabel(lab); ax[k].set_ylabel("up (m)"); ax[k].axis("equal")
        fig.suptitle("side views: walls should be vertical, floor/ceiling flat")
        fig.savefig(out / "sides.png", dpi=110, bbox_inches="tight")
        plt.close(fig)
        print("wrote", out / "sides.png")
    except ImportError:
        pass


if __name__ == "__main__":
    main()
