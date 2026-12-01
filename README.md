# TiltScan

**Low-cost tilted-LiDAR and camera platform for experimental 3D spatial perception on Raspberry Pi.**

TiltScan investigates whether a conventional 2D scanning LiDAR, mounted at a fixed inclination and combined with a camera and inertial sensing, can provide a practical foundation for low-cost spatial mapping. The project separates sensor acquisition, geometric projection, orientation compensation and offline reconstruction so that each stage can be tested independently.

> **Development status:** Research prototype. Physical LiDAR acquisition and offline visualization have been demonstrated on Raspberry Pi with v1. Orientation compensation is implemented in v2; full translational pose estimation and globally consistent 3D mapping remain future work.

## Experimental results

A Raspberry Pi acquisition using TiltScan v1 produced an interactive point cloud containing **108,203 points**. The values below were extracted from the exported Plotly HTML file, not inferred from a screenshot.

| Metric | Value |
| --- | ---: |
| Visualized points | 108,203 |
| Finite XYZ coordinates | 100% |
| X range (m) | −3.136 to 3.197 |
| Y range (m) | −2.811 to 6.899 |
| Z range (m) | −4.253 to 3.102 |
| Output | Interactive 3D scatter plot |

[Interactive point cloud (HTML)](results/pi-v1-20261202/view.html) · [Selected experimental dataset](results/pi-v1-20261202/)

Download the HTML file and open it in a browser. The exported file loads Plotly from a CDN, so an internet connection is required unless the JavaScript is bundled locally. GitHub normally displays HTML as source rather than executing it.

The coordinate ranges characterize the visualized data only. They do not establish room dimensions, mapping accuracy, acquisition duration, or localization performance. Raw timestamps and calibration metadata should be used for further analysis.

## Concept

A 2D LiDAR produces a planar range scan. Tilting the sensor by approximately 30° changes the orientation of that plane relative to the device; it does not make the LiDAR a native 3D sensor. Sweeping the plane through space provides additional geometric observations. Combining those observations into a consistent map requires reliable sensor pose estimates.

For a range measurement r and angle θ, the initial point is:

```text
p_L = [r cos(θ), r sin(θ), 0]ᵀ
p_D = R_DL p_L + t_DL
p_W = R_WD(t) p_D + t_WD(t)
```

Here L is the LiDAR frame, D is the device frame, and W is the reference frame. The first transform represents mounting geometry; the second represents time-varying device pose. Version 1 uses the mounting transform only. Version 2 estimates orientation from inertial measurements while assuming zero device translation.

## System architecture

```text
                 Raspberry Pi 5
                        │
       ┌────────────────┼──────────────────┐
       │                │                  │
  2D LiDAR          USB camera       MPU6050 (v2)
  USB/UART             V4L2               I²C
       │                │                  │
       └────────────────┼──────────────────┘
                        │
              Timestamped acquisition
                        │
              Session data + calibration
                        │
              Polar-to-Cartesian projection
                        │
         Orientation compensation (v2)
                        │
           Offline point-cloud viewer
                        │
              Future odometry / SLAM
```

## Hardware

| Component | Function |
| --- | --- |
| Raspberry Pi 5 | Embedded host and acquisition controller |
| X-series 2D LiDAR | Planar range measurement; X1-format driver |
| Logitech C270 USB webcam | Image capture via V4L2 |
| MPU6050 (v2) | Accelerometer and gyroscope measurements |
| Inclined LiDAR bracket | Nominal 30° sensor mounting |
| LED and optional push button | Recording status and acquisition control |

The X1/X2 model designation and mounting-hole geometry must be checked against the actual sensor. The enclosure design uses placeholder mounting dimensions; verify them before fabrication. Confirm the serial baud rate, range scaling, angle offset and mount transform for the installed unit.

## Versions

| Capability | [TiltScan v1](TiltScan_v1/) | [TiltScan v2](TiltScan_v2/) |
| --- | --- | --- |
| LiDAR and camera acquisition | Implemented | Implemented |
| Session-based timestamped recording | Implemented | Implemented |
| Geometric point projection | Implemented | Implemented |
| MPU6050 data logging | — | Implemented |
| Offline orientation estimation | — | Implemented |
| Orientation-aware point projection | — | Implemented |
| Synthetic pipeline test | — | Available |
| Translational odometry / loop closure | Not implemented | Not implemented |
| Registered RGB point cloud | Planned | Planned |

Implementation status is distinct from hardware validation. The experimental result above is from v1; v2 hardware performance is not quantified here.

## Installation

Clone the repository and choose a version:

```bash
git clone https://github.com/roboticist-blip/TiltScan.git
cd TiltScan/TiltScan_v2
```

Using Miniforge or another Conda distribution suitable for the host architecture:

```bash
conda create -n tiltscan python=3.12 pip -y
conda activate tiltscan
conda env config vars set PYTHONNOUSERSITE=1
conda deactivate
conda activate tiltscan
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
python -m pip install plotly matplotlib
python -m pip check
```

Use a 64-bit ARM installer for the Raspberry Pi and an x86-64 installer for a compatible desktop. Recreate the environment on each architecture; do not copy compiled packages between hosts. No system Python overrides are required for this Conda installation.

On the Raspberry Pi, check serial, GPIO, camera and (for v2) I²C permissions. Enable I²C through the operating system's Raspberry Pi configuration mechanism. Ensure that no ROS node, Docker container or serial terminal is using the LiDAR concurrently.

## Usage

From the selected version's directory, with the Conda environment active:

```bash
# Verify LiDAR communication
python -m tiltscan.x1 --port /dev/ttyUSB0

# Verify mounting geometry
python -m tiltscan.geometry

# Review sensor and mounting parameters
nano config.yaml

# Record a session
python -m tiltscan.record --config config.yaml
```

Replace `/dev/ttyUSB0` with the actual serial device or its persistent `/dev/serial/by-id/` path. Use the configured button or terminal input to start and stop recording.

To visualize a recorded session:

```bash
python -m tiltscan.view sessions/<session_timestamp>
```

Open the generated `view.html` in a browser and inspect `topdown.png` when available. The v1 visualization assumes the device remains in a single pose.

### Version 2: inertial bring-up and synthetic testing

```bash
python -m tiltscan.imu --check --raw
python -m tiltscan.imu --check
python tools/make_synthetic.py /tmp/tiltscan-synth
python -m tiltscan.view /tmp/tiltscan-synth
```

Confirm the IMU mounting rotation in `config.yaml`. Keep the device stationary during startup gyroscope bias calibration. The MPU6050 has no magnetometer; yaw is not absolutely observable from gravity and may drift. Rotation-only experiments are the appropriate next validation step.

## Data organization

Recording sessions contain calibration metadata (`meta.json`), LiDAR scan arrays (`scans/`), and camera frames (`frames/`). Version 2 also records inertial samples (`imu.csv`). Generated visualization files can be stored alongside a session.

```text
TiltScan/
├── README.md
├── TiltScan_v1/          # Baseline acquisition and visualization
├── TiltScan_v2/          # Inertial sensing and orientation compensation
├── results/              # Curated, shareable experimental sessions
│   └── pi-v1-20261202/   # Raspberry Pi v1 experimental capture
└── .gitignore
```

Keep large or sensitive recordings outside the Git repository; publish representative datasets with their metadata, sensor configuration, software revision, and experimental conditions. Camera frames should be published only after reviewing them for privacy.

## Research roadmap

- [x] Embedded LiDAR data acquisition and session recording
- [x] Baseline geometric projection and interactive visualization
- [x] Raspberry Pi v1 physical data acquisition
- [x] MPU6050 logging and offline orientation estimation implemented in v2
- [ ] Quantitative sensor calibration and repeatability evaluation
- [ ] Hardware validation of orientation compensation
- [ ] Translational odometry and scan-to-map registration
- [ ] LiDAR–camera extrinsic calibration and RGB point projection
- [ ] Loop closure and pose-graph optimization
- [ ] Quantitative comparison against a reference 3D mapping system

## Potential applications

Handheld spatial scanning, height-aware mobile robot perception, indoor inspection, and low-cost experimental mapping. These are target applications, not validated deployment claims.

## Maintainer

Sumit Maheshwari — [roboticist-blip](https://github.com/roboticist-blip)

This is an ongoing engineering research project. Issues and reproducible experimental observations are welcome.
