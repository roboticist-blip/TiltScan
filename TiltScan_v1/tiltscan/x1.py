"""YDLIDAR X1/X2 serial driver (no SDK needed).

Packet format (X-series, 115200 baud):
  AA 55 | CT | LSN | FSA(2) | LSA(2) | CS(2) | LSN * 2-byte samples
  CT bit0 = 1 -> first packet of a new revolution.
  distance_mm = sample >> 2   (low 2 bits are flags)
  angle = (word >> 1) / 64 deg, interpolated between FSA and LSA,
  plus the X-series per-sample angle correction.

!! Verify baud and sample scaling against YOUR unit's datasheet. Run
   `python -m tiltscan.x1 --selftest` to see if checksums validate; a high
   checksum-failure rate means a wrong baud rate or wrong adapter.
"""
import math
import struct
import time
from dataclasses import dataclass

import numpy as np
import serial


@dataclass
class Revolution:
    t_start: float          # time.monotonic() when the rev started
    t_end: float
    angles_deg: np.ndarray  # lidar frame, 0..360
    ranges_m: np.ndarray
    ts: np.ndarray          # per-sample monotonic time (linear within rev)


class X1:
    def __init__(self, port, baud=115200, min_range=0.12, max_range=8.0,
                 zero_offset_deg=0.0, angle_correction=True, send_start=False):
        self.ser = serial.Serial(port, baud, timeout=0.2)
        self.min_r, self.max_r = min_range, max_range
        self.off = zero_offset_deg
        self.corr = angle_correction
        self.bad_checksums = 0
        self.good_packets = 0
        if send_start:                      # only some models need this; X1/X2 usually stream on power-up
            self.ser.write(b"\xA5\x60")

    def close(self):
        self.ser.close()

    def _sync(self):
        while True:
            b = self.ser.read(1)
            if not b:
                return False
            if b == b"\xAA":
                if self.ser.read(1) == b"\x55":
                    return True

    def _packet(self):
        if not self._sync():
            return None
        head = self.ser.read(8)
        if len(head) < 8:
            return None
        ct, lsn, fsa, lsa, cs = struct.unpack("<BBHHH", head)
        body = self.ser.read(2 * lsn)
        if len(body) < 2 * lsn:
            return None
        s = struct.unpack("<%dH" % lsn, body)
        chk = 0x55AA ^ (ct | (lsn << 8)) ^ fsa ^ lsa
        for v in s:
            chk ^= v
        if chk != cs:
            self.bad_checksums += 1
            return None
        self.good_packets += 1
        a0 = (fsa >> 1) / 64.0
        a1 = (lsa >> 1) / 64.0
        diff = a1 - a0
        if diff < 0:
            diff += 360.0
        out = []
        for i, v in enumerate(s):
            d = v >> 2
            if d == 0:
                continue
            a = a0 + (diff / (lsn - 1) * i if lsn > 1 else 0.0)
            if self.corr:
                a += math.degrees(math.atan(21.8 * (155.3 - d) / (155.3 * d)))
            a = (a + self.off) % 360.0
            r = d / 1000.0
            if self.min_r <= r <= self.max_r:
                out.append((a, r))
        return bool(ct & 1), out

    def revolutions(self):
        """Generator yielding one Revolution per full 360 deg turn."""
        buf_a, buf_r = [], []
        t0 = time.monotonic()
        while True:
            p = self._packet()
            if p is None:
                yield None                  # lets the caller notice a stalled lidar
                continue
            first, pts = p
            now = time.monotonic()
            if first and buf_a:
                n = len(buf_a)
                yield Revolution(t0, now, np.array(buf_a), np.array(buf_r),
                                 np.linspace(t0, now, n))
                buf_a, buf_r, t0 = [], [], now
            for a, r in pts:
                buf_a.append(a)
                buf_r.append(r)


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    lid = X1(a.port, a.baud)
    n = 0
    for rev in lid.revolutions():
        if rev is None:
            continue
        n += 1
        dt = rev.t_end - rev.t_start
        print(f"rev {n}: {len(rev.ranges_m)} pts, {1/dt:.1f} Hz, "
              f"bad/good packets {lid.bad_checksums}/{lid.good_packets}")
        if n >= 20:
            break
