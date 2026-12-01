"""Synchronized recorder: lidar revolutions + camera frames on one monotonic clock.

    python -m tiltscan.record --config config.yaml

Press the button (or Enter in the terminal) to start/stop a session. LED shows state.
Session layout:
    sessions/<stamp>/meta.json            config snapshot + extrinsics
    sessions/<stamp>/scans/000123.npz     angles_deg, ranges_m, ts  (lidar frame, per revolution)
    sessions/<stamp>/frames/<t_ns>.jpg    camera frames, filename = monotonic time in ns
    sessions/<stamp>/imu.csv              t,ax,ay,az (g),gx,gy,gz (deg/s), device frame, same clock (if imu.enabled)
Offline, any frame can be matched to the lidar revolution whose [t_start, t_end] contains it
(or the nearest), which is the basis for coloured point clouds and photo-tagged maps.
"""
import argparse
import json
import queue
import select
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml

from .camera import Camera
from .geometry import lidar_to_device
from .led import StatusLED
from .x1 import X1
from .imu import MPU6050, IMULogger


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="config.yaml")
    args = ap.parse_args()
    cfg = yaml.safe_load(open(args.config))

    led = StatusLED(cfg["led"]["gpio"])
    lid = X1(cfg["lidar"]["port"], cfg["lidar"]["baud"], cfg["lidar"]["min_range_m"],
             cfg["lidar"]["max_range_m"], cfg["lidar"]["zero_angle_offset_deg"],
             cfg["lidar"]["use_angle_correction"])
    cam = Camera(cfg["camera"]["source"], cfg["camera"]["usb_index"],
                 cfg["camera"]["width"], cfg["camera"]["height"], cfg["camera"]["fps"])
    R, t = lidar_to_device(cfg["mount"]["tilt_deg"], cfg["mount"]["tilt_dir"],
                           cfg["mount"]["plate_centre_mm"])

    imu_cfg = cfg.get("imu", {})
    imu_log, gyro_bias = None, None
    if imu_cfg.get("enabled"):
        imu = MPU6050(R_imu_to_device=imu_cfg.get("R_imu_to_device"))
        print(f"[imu] keep the device STILL for {imu_cfg.get('gyro_cal_s', 2.0)} s ...")
        gyro_bias, noise, acc0 = imu.calibrate_gyro(imu_cfg.get("gyro_cal_s", 2.0))
        print(f"[imu] gyro bias {gyro_bias.round(3)} dps, noise {noise:.3f} dps, gravity {acc0.round(2)} g")
        if noise > 0.5 or acc0[2] < 0.9:
            print("[imu] WARNING: device moved during calibration, or R_imu_to_device is wrong "
                  "(run: python -m tiltscan.imu --check)")
        imu_log = IMULogger(imu)
        imu_log.start()

    recording = threading.Event()
    toggle = threading.Event()
    stop = threading.Event()
    frames_q = queue.Queue(maxsize=8)
    state = {"last_lidar": time.monotonic(), "last_cam": time.monotonic(), "pts": 0,
             "last_bright": time.monotonic()}

    # --- start/stop sources: GPIO button and/or Enter key
    bgpio = cfg.get("button", {}).get("gpio")
    if bgpio is not None:
        try:
            from gpiozero import Button
            btn = Button(bgpio, pull_up=True)
            btn.when_pressed = toggle.set
        except Exception as e:
            print(f"[button] unavailable: {e}")

    def stdin_loop():
        for _ in sys.stdin:
            toggle.set()
    threading.Thread(target=stdin_loop, daemon=True).start()

    def cam_loop():
        import cv2
        n = 0
        while not stop.is_set():
            ts, img = cam.read()
            if ts is None:
                continue
            state["last_cam"] = ts
            n += 1
            if n % 5 == 0:                    # a camera that returns black frames is a dead camera
                if img.mean() > 3.0:
                    state["last_bright"] = ts
            if recording.is_set() and n % cfg["camera"]["save_every_n"] == 0:
                try:
                    frames_q.put_nowait((ts, img))
                except queue.Full:
                    pass                      # drop rather than stall the lidar
    threading.Thread(target=cam_loop, daemon=True).start()

    session = None
    scans_n = 0

    def writer_loop():
        import cv2
        while not stop.is_set() or not frames_q.empty():
            try:
                ts, img = frames_q.get(timeout=0.2)
            except queue.Empty:
                continue
            if session:
                cv2.imwrite(str(session / "frames" / f"{int(ts*1e9)}.jpg"), img,
                            [cv2.IMWRITE_JPEG_QUALITY, 90])
    threading.Thread(target=writer_loop, daemon=True).start()

    print("Ready. Press button / Enter to start & stop. Ctrl-C to quit.")
    try:
        for rev in lid.revolutions():
            now = time.monotonic()
            if toggle.is_set():
                toggle.clear()
                if not recording.is_set():
                    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                    session = Path(cfg["recording"]["out_dir"]) / stamp
                    (session / "scans").mkdir(parents=True)
                    (session / "frames").mkdir()
                    json.dump({"config": cfg, "R_lidar_to_device": R.tolist(),
                               "t_lidar_to_device_m": t.tolist(),
                               "imu_gyro_bias_dps": None if gyro_bias is None else gyro_bias.tolist(),
                               "clock": "time.monotonic() seconds",
                               "wall_start": datetime.now().isoformat()},
                              open(session / "meta.json", "w"), indent=2)
                    scans_n = 0
                    if imu_log:
                        imu_log.start_logging(session / "imu.csv")
                    recording.set()
                    print("REC ->", session)
                else:
                    recording.clear()
                    if imu_log:
                        imu_log.stop_logging()
                    print(f"STOP. {scans_n} revolutions saved.")
            if rev is None:
                if now - state["last_lidar"] > 2.0:
                    led.set("ERROR")
                continue
            state["last_lidar"] = now
            npts = len(rev.ranges_m)
            if now - state["last_cam"] > 2.0 or now - state["last_bright"] > 3.0:
                led.set("ERROR")              # camera lost, or only black frames (lens covered / wrong index)
            elif imu_log and now - imu_log.last_t > 1.0:
                led.set("ERROR")              # IMU stopped answering
            elif not recording.is_set():
                led.set("READY")
            elif npts < 150:                  # too few valid returns: pointed at glass/sky, too close, etc.
                led.set("WEAK")
            else:
                led.set("RECORDING")
            if recording.is_set():
                np.savez_compressed(session / "scans" / f"{scans_n:06d}.npz",
                                    angles_deg=rev.angles_deg.astype(np.float32),
                                    ranges_m=rev.ranges_m.astype(np.float32),
                                    ts=rev.ts, t_start=rev.t_start, t_end=rev.t_end)
                scans_n += 1
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        if imu_log:
            imu_log.stop_logging()
            imu_log.stop()
        led.close()
        lid.close()
        cam.close()


if __name__ == "__main__":
    main()
