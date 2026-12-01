# tiltscan: tilted-lidar + camera platform on a Raspberry Pi 5

Starter project for the vertical Pi 5 case with a lidar plate at 30° on the top end and a camera on the lid.
This repo is the **hardware layer + synchronized recorder**. Mapping/SLAM comes next (see roadmap).

## Read this first: three things to check

1. **Your CAD says X2, you say X1.** `rpi5_case.scad` is labelled for the YDLIDAR/XLidar **X2**, and its
   `lidar_holes` pattern is explicitly a *placeholder* (`MEASURE YOUR X2`). Measure your actual X1 hole
   pattern and cable position before printing the bracket. The X1 is a different board; do not trust the placeholder.
2. **A 2D lidar tilted 30° is not a 3D sensor by itself.** At a fixed pose it still scans one (tilted) plane.
   3D structure only appears as the device *moves or yaws*, and then the point cloud is only as good as your
   pose estimate. Moving by hand with no motion sensor, scan-matching will drift or fail (and a tilted
   plane makes classic 2D SLAM wrong, because the "2D" assumption is violated). **Add an IMU** (BNO085 on I²C, ~₹2-3k).
   It is the single biggest upgrade, much more than any software feature.
3. **Verify the X1 serial protocol on your unit** (baud, sample scaling). `python -m tiltscan.x1` prints the
   checksum failure rate; if it is high, the parameters are wrong. I wrote the driver from the X-series packet
   format but have not run it against hardware.

## What makes this better than "lidar only"

| Idea | Why it matters | Status |
|---|---|---|
| Tilted plane + motion → quasi-3D cloud (floor, walls, ceiling, overhangs) | Sees obstacles a flat 2D lidar misses (table tops, hanging objects, stairs) | geometry done, fusion = phase 2 |
| Camera colour/texture on every lidar point | Coloured, photo-realistic maps; semantic labels | timestamps shared, projection = phase 2 |
| Live LED quality feedback while you walk | You find holes/too-fast motion *during* the scan, not after | done (basic) |
| Photo-tagged map: every N metres a frame is stored with its pose | Inspection/audit use: "show me what was at this spot" | data captured, tagging = phase 2 |
| Everything on one monotonic clock | Required for any real fusion; easy to get wrong later | done |
| Lidar ↔ camera calibration stored in `meta.json` | Reproducible results per session | extrinsics from CAD, refine in phase 2 |

## Applications worth building on this (pick one to focus)

1. **Handheld 3D room/building scanner → floor plan + coloured cloud** (your stated goal).
2. **Height-aware obstacle perception for your AGV**: the tilted plane sees tabletops/forklift forks that a flat
   lidar misses. Mount the same head on the AGV and feed an occupancy map. Likely the most useful for your current work.
3. **Inspection logger**: warehouse/construction/mine walk-throughs with photos pinned to a map. Fits Indian
   MSME and mining use cases you have been exploring.
4. **Stockpile/room volume estimation** from the swept cloud (needs IMU).

## Wiring

- Lidar USB adapter → Pi USB (`/dev/ttyUSB0`). Use a good 5 V supply: motor spin-up + Pi 5 + camera can brown out a weak one.
- LED: GPIO17 (pin 11) → 330 Ω → LED → GND (pin 9). Config key `led.gpio`.
- Optional button: GPIO27 (pin 13) → GND. Config key `button.gpio`.
- GPIO is exposed by the slot in the Y=56 wall of the case, so the pins are reachable.

## Camera: USB now, CSI later

Change one line in `config.yaml`: `camera.source: usb` → `csi`. Install `python3-picamera2`. Your case already has the
CSI ribbon pass-through. The USB path uses V4L2.

## IMU (MPU6050) quick start

Wire VCC→3.3V (pin 1), GND→pin 6, SDA→GPIO2 (pin 3), SCL→GPIO3 (pin 5); enable I2C in `raspi-config`; `i2cdetect -y 1` should show `68`.
Then `python -m tiltscan.imu --check --raw` (device still, upright) to see which board axis gravity falls on, set
`imu.R_imu_to_device` in `config.yaml` until `python -m tiltscan.imu --check` reports "mounting OK", and record.
The recorder holds still for 2 s at startup to measure gyro bias: **do not touch the device until it prints "Ready"**.
Test the whole pipeline without hardware: `python tools/make_synthetic.py /tmp/synth && python -m tiltscan.view /tmp/synth`.

## Run

```bash
pip install -r requirements.txt --break-system-packages
python -m tiltscan.x1 --port /dev/ttyUSB0      # sanity check: revs/s and checksum errors
python -m tiltscan.geometry                    # prints the mount transform for 4 test rays
python -m tiltscan.record --config config.yaml # press button/Enter to start/stop
```

LED: slow blink = ready · solid = recording · fast blink = recording but weak data · double pulse = sensor lost.

## Roadmap

1. **Bring-up** (this repo): verify driver, tune `zero_angle_offset_deg`, measure `scan_plane_offset_mm`.
2. **IMU** (done, MPU6050): raw accel/gyro logged to `imu.csv` on the same clock; `pose.py` runs a complementary filter offline and
   `view.py` rotates every lidar point into a gravity-aligned frame using the orientation at that point's own timestamp.
   MPU6050 has no magnetometer, so yaw drifts slowly; translation is still assumed zero (turn in place, don't walk yet).
3. **Odometry**: scan-to-map ICP (Open3D) seeded by IMU orientation; start with slow, deliberate yaw-in-place scans.
4. **Camera↔lidar extrinsic calibration** (checkerboard + a few corner reflectors), then colour projection.
5. **Map products**: coloured point cloud, 2D floor-plan slice at a chosen height, photo-tagged waypoints.
6. **Loop closure** (pose graph) so long walks don't drift.
7. **Application packs**: AGV obstacle layer, inspection report generator.

## Case notes (from the SCAD)

- Frame mapping used in `geometry.py`: device x = Pi +Z (forward), y = Pi +Y, z = Pi −X (up). If your lidar end is
  actually the *bottom* when standing, flip the sign of `z`.
- `plate_centre_mm` in `config.yaml` is computed as `px = -(end_pad + wall) - lidar_h = -26.3`; `zc = (zb+zt)/2 = 7.7`.
  Recompute if you edit those parameters.
