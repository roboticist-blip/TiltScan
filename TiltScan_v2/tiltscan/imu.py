"""MPU6050 (GY-521) driver, read over I2C at ~200 Hz on the same monotonic clock as lidar/camera.

Wiring (Pi 5):  VCC -> 3.3V (pin 1) | GND -> pin 6 | SDA -> GPIO2 (pin 3) | SCL -> GPIO3 (pin 5)
                AD0 floating/GND -> address 0x68.   Enable I2C:  sudo raspi-config -> Interface -> I2C
Check it is seen:  sudo apt install i2c-tools && i2cdetect -y 1     (expect 68)

The MPU6050 is a 6-axis part (gyro + accel, NO magnetometer): roll/pitch are locked to gravity,
but heading (yaw) comes from gyro integration and slowly drifts. Scan matching has to correct
that later. All values returned here are already rotated into the DEVICE frame
(x forward, y left, z up) using imu.R_imu_to_device from config.yaml.

    python -m tiltscan.imu --check     # still-test: shows which board axis is 'up' and gyro bias/noise
"""
import threading
import time

import numpy as np

ADDR = 0x68
ACC_LSB = 8192.0     # LSB/g   (+-4 g)
GYR_LSB = 65.5       # LSB/dps (+-500 dps)


class MPU6050:
    def __init__(self, bus=1, addr=ADDR, R_imu_to_device=None):
        from smbus2 import SMBus
        self.bus = SMBus(bus)
        self.addr = addr
        self.R = np.eye(3) if R_imu_to_device is None else np.array(R_imu_to_device, float)
        w = self.bus.write_byte_data
        w(addr, 0x6B, 0x00)      # wake
        time.sleep(0.05)
        w(addr, 0x6B, 0x01)      # clock = gyro X PLL
        w(addr, 0x1A, 0x03)      # DLPF ~42 Hz
        w(addr, 0x19, 0x04)      # sample-rate divider (internal 1 kHz / 5 = 200 Hz)
        w(addr, 0x1B, 0x08)      # gyro  +-500 dps
        w(addr, 0x1C, 0x08)      # accel +-4 g

    def read(self):
        """-> (t_monotonic, accel_g[3], gyro_dps[3]) in the device frame."""
        t0 = time.monotonic()
        raw = self.bus.read_i2c_block_data(self.addr, 0x3B, 14)
        t = 0.5 * (t0 + time.monotonic())
        v = np.array([(raw[i] << 8 | raw[i + 1]) for i in range(0, 14, 2)], dtype=np.int32)
        v = np.where(v > 32767, v - 65536, v).astype(float)
        acc = self.R @ (v[0:3] / ACC_LSB)
        gyr = self.R @ (v[4:7] / GYR_LSB)       # v[3] is temperature
        return t, acc, gyr

    def calibrate_gyro(self, secs=2.0):
        """Device must be STILL. Returns (bias_dps[3], gyro_noise_dps, mean_accel_g[3])."""
        g, a = [], []
        end = time.monotonic() + secs
        while time.monotonic() < end:
            _, acc, gyr = self.read()
            g.append(gyr)
            a.append(acc)
            time.sleep(0.004)
        g, a = np.array(g), np.array(a)
        return g.mean(0), float(g.std(0).max()), a.mean(0)

    def close(self):
        self.bus.close()


class IMULogger(threading.Thread):
    """Background reader. Keeps the latest sample; writes imu.csv while logging."""

    def __init__(self, imu, rate_hz=200):
        super().__init__(daemon=True)
        self.imu, self.dt = imu, 1.0 / rate_hz
        self.last_t = time.monotonic()
        self.n_err = 0
        self._f = None
        self._lock = threading.Lock()
        self._halt = threading.Event()

    def start_logging(self, path):
        with self._lock:
            self._f = open(path, "w")
            self._f.write("t,ax,ay,az,gx,gy,gz\n")      # accel in g, gyro in deg/s, device frame
            self._rows = 0

    def stop_logging(self):
        with self._lock:
            if self._f:
                self._f.close()
                self._f = None

    def stop(self):
        self._halt.set()

    def run(self):
        nxt = time.monotonic()
        while not self._halt.is_set():
            try:
                t, a, g = self.imu.read()
                self.last_t = t
                with self._lock:
                    if self._f:
                        self._f.write("%.6f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f\n" % (t, *a, *g))
                        self._rows += 1
                        if self._rows % 200 == 0:
                            self._f.flush()
            except OSError:
                self.n_err += 1
            nxt += self.dt
            time.sleep(max(0.0, nxt - time.monotonic()))
            if nxt < time.monotonic() - 0.1:
                nxt = time.monotonic()


def _check():
    import argparse
    import yaml
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="config.yaml")
    ap.add_argument("--raw", action="store_true", help="ignore R_imu_to_device (see board axes)")
    a = ap.parse_args()
    cfg = yaml.safe_load(open(a.config))
    R = None if a.raw else cfg.get("imu", {}).get("R_imu_to_device")
    imu = MPU6050(R_imu_to_device=R)
    print("Keep the device STILL and upright (the way it will be used) for 3 s ...")
    bias, noise, acc = imu.calibrate_gyro(3.0)
    print("gyro bias  dps:", bias.round(3), "  noise (std) dps: %.3f" % noise)
    print("accel mean g  :", acc.round(3), " |a| = %.3f g" % np.linalg.norm(acc))
    k = int(np.argmax(np.abs(acc)))
    print(f"strongest gravity axis: {'xyz'[k]} ({acc[k]:+.2f} g)")
    if a.raw:
        print("-> In the DEVICE frame gravity should read about (0, 0, +1). If it doesn't, set\n"
              "   imu.R_imu_to_device in config.yaml so board axes map to x=forward, y=left, z=up.")
    else:
        up_ok = acc[2] > 0.9 and abs(acc[0]) < 0.2 and abs(acc[1]) < 0.2
        print("mounting OK (z up)" if up_ok else
              "!! gravity is not on +z: fix imu.R_imu_to_device (run with --raw to see board axes)")
    if noise > 0.5:
        print("!! gyro noise is high: device was moving, or the board is loose/vibrating")


if __name__ == "__main__":
    _check()
