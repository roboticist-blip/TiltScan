"""Make a fake session (box room, device yawing in place with a little nod/roll) to test the
viewer + IMU pipeline without hardware.   python tools/make_synthetic.py /tmp/synth"""
import json, sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as Rot
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tiltscan.geometry import lidar_to_device

out = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/synth")
(out / "scans").mkdir(parents=True, exist_ok=True)
rng = np.random.default_rng(1)
R_L, t_L = lidar_to_device(30, 1, (-26.3, 28.0, 7.7))
LO = np.array([-2.5, -2.0, -1.2]); HI = np.array([3.0, 2.5, 1.4])      # room, relative to device origin
def Rwd(t):
    m = np.clip((t - 2.0) / 1.0, 0, 1)                                  # 2 s still, then move
    yaw = m * np.radians(25.0) * (t - 2.0) if t > 2 else 0.0
    return Rot.from_euler("ZYX", [yaw, m * np.radians(3) * np.sin(0.3 * t), m * np.radians(5) * np.sin(0.5 * t)])
def raycast(o, d):
    with np.errstate(divide="ignore", invalid="ignore"):
        t1, t2 = (LO - o) / d, (HI - o) / d
    tt = np.where(d > 0, t2, t1)
    return tt.min()
T = 24.0
# IMU
ti = np.arange(0, T, 0.005); bias = np.array([0.8, -0.5, 0.3])
rots = [Rwd(t) for t in ti]
acc = np.array([r.inv().apply([0, 0, 1.0]) for r in rots]) + rng.normal(0, 0.01, (len(ti), 3))
gyr = np.zeros((len(ti), 3))
for i in range(len(ti) - 1):
    gyr[i] = np.degrees((rots[i].inv() * rots[i + 1]).as_rotvec() / 0.005)
gyr += bias + rng.normal(0, 0.05, gyr.shape)
t0 = 1000.0
with open(out / "imu.csv", "w") as f:
    f.write("t,ax,ay,az,gx,gy,gz\n")
    for t, a, g in zip(ti, acc, gyr):
        f.write("%.6f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f\n" % (t0 + t, *a, *g))
# lidar revs
n, tc, per = 0, 0.0, 1 / 10.8
while tc + per < T:
    ang = (np.arange(0, 360, 1.5) + rng.uniform(0, 1.5)) % 360
    ts = tc + (np.arange(len(ang)) / len(ang)) * per
    rr = []
    for a, t in zip(ang, ts):
        R = Rwd(t); o = R.apply(t_L)
        d = R.apply(R_L @ [np.cos(np.radians(a)), np.sin(np.radians(a)), 0])
        rr.append(raycast(o, d))
    rr = np.array(rr) + rng.normal(0, 0.01, len(ang))
    ok = (rr > 0.12) & (rr < 8)
    np.savez_compressed(out / "scans" / f"{n:06d}.npz", angles_deg=ang[ok].astype(np.float32),
                        ranges_m=rr[ok].astype(np.float32), ts=ts[ok] + t0, t_start=t0 + tc, t_end=t0 + tc + per)
    n += 1; tc += per
json.dump({"R_lidar_to_device": R_L.tolist(), "t_lidar_to_device_m": t_L.tolist(),
           "imu_gyro_bias_dps": gyr[ti < 2].mean(0).tolist()}, open(out / "meta.json", "w"))
print("wrote", out, n, "revs")
