"""Orientation from the logged IMU (offline, so the filter can be improved without re-recording).

Complementary filter: gyro integration for fast motion, accelerometer to pull roll/pitch back to
gravity. Yaw has NO absolute reference on an MPU6050 and drifts with gyro bias; the startup bias
calibration in the recorder keeps this small, scan matching must correct the rest.

Convention: Rotation `Rwd(t)` maps device-frame vectors into the world frame (z up, yaw 0 = the
heading at the start of the recording):   p_world = Rwd(t).apply(p_device)
"""
import numpy as np
from scipy.spatial.transform import Rotation as Rot, Slerp


def load_imu(path):
    d = np.genfromtxt(path, delimiter=",", names=True)
    return d["t"], np.stack([d["ax"], d["ay"], d["az"]], 1), np.stack([d["gx"], d["gy"], d["gz"]], 1)


def _align_up(a):
    a = a / np.linalg.norm(a)
    z = np.array([0, 0, 1.0])
    ax = np.cross(a, z)
    s = np.linalg.norm(ax)
    if s < 1e-9:
        return Rot.identity() if a[2] > 0 else Rot.from_rotvec([np.pi, 0, 0])
    return Rot.from_rotvec(ax / s * np.arctan2(s, a @ z))


def orientations(t, acc_g, gyr_dps, bias_dps=None, kp=0.6, init_s=0.5):
    """-> scipy Rotation sequence (len N): device->world at each IMU timestamp."""
    if bias_dps is None:                                    # fall back: first second assumed still
        m = t < t[0] + 1.0
        bias_dps = gyr_dps[m].mean(0)
    w = np.radians(gyr_dps - np.asarray(bias_dps))
    R = _align_up(acc_g[t < t[0] + init_s].mean(0))
    out = [R]
    for i in range(1, len(t)):
        dt = t[i] - t[i - 1]
        if dt <= 0 or dt > 0.2:                             # dropout: don't integrate across a gap
            out.append(R)
            continue
        R = R * Rot.from_rotvec(w[i] * dt)
        n = np.linalg.norm(acc_g[i])
        if abs(n - 1.0) < 0.15:                             # trust accel only when ~1 g (not accelerating hard)
            up_w = R.apply(acc_g[i] / n)
            R = Rot.from_rotvec(kp * dt * np.cross(up_w, [0, 0, 1.0])) * R
        out.append(R)
    return Rot.concatenate(out)


def at_times(t_imu, rots, tq):
    """Slerp-interpolate orientations at query times (clamped to the logged range)."""
    return Slerp(t_imu, rots)(np.clip(tq, t_imu[0], t_imu[-1]))
