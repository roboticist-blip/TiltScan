"""Mount geometry derived from rpi5_case.scad.

Device frame D (what everything downstream uses):
    x = forward (camera side, +Z of the Pi frame)
    y = left    (= +Y of the Pi frame)
    z = up      (= -X of the Pi frame; lidar sits on the closed end, which is the top)
Lidar frame L: scans in its own x-y plane, z = spin axis (plate normal).

The plate is rotated about D's y axis by tilt_deg. tilt_dir=+1 -> plate normal leans
forward, so the scan plane dips toward the camera side (same convention as the SCAD).
"""
import numpy as np


def rot_y(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def lidar_to_device(tilt_deg, tilt_dir, plate_centre_mm_pi, scan_plane_offset_mm=25.0):
    """Return (R, t) with p_D = R @ p_L + t   (metres).

    scan_plane_offset_mm: height of the X1's scan plane above the plate surface.
    PLACEHOLDER - measure it on your unit.
    """
    R = rot_y(tilt_dir * tilt_deg)
    px, py, pz = plate_centre_mm_pi
    t = np.array([pz, py, -px]) / 1000.0           # Pi frame -> device frame
    t = t + R @ np.array([0, 0, scan_plane_offset_mm / 1000.0])
    return R, t


def polar_to_device(angles_deg, ranges_m, R, t):
    a = np.radians(angles_deg)
    pl = np.stack([ranges_m * np.cos(a), ranges_m * np.sin(a), np.zeros_like(a)], 1)
    return pl @ R.T + t


def vertical_fov_note(tilt_deg):
    """At a fixed pose a 2D lidar only ever sees ONE plane. 3D comes from motion:
    the tilted plane sweeps floor-to-ceiling as the device yaws/walks. With a 30 deg
    tilt, rays span +/-30 deg of elevation toward the tilt direction; the plane is
    horizontal only at the two azimuths 90 deg left/right of it."""
    return f"elevation spans +/-{tilt_deg:.0f} deg around the horizon"


if __name__ == "__main__":
    R, t = lidar_to_device(30, 1, (-26.3, 28.0, 7.7))
    ang = np.array([0, 90, 180, 270.0])
    print(polar_to_device(ang, np.ones(4), R, t).round(3))
