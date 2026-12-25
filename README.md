<h1 align="center">Autonomous F1 Digital Twin: Monza</h1>

<p align="center">
A full autonomy stack in ROS 2 and C++ that drives a simulated Formula 1 car around Monza,<br>
chasing Max Verstappen's 2025 pole lap: <b>1:18.792</b>.
</p>

<p align="center">
<a href="https://github.com/Adim-Jebali/f1-twin/actions/workflows/ci.yml"><img alt="Build and tests" src="https://github.com/Adim-Jebali/f1-twin/actions/workflows/ci.yml/badge.svg?branch=main"></a>
<img alt="ROS 2 Humble" src="https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros">
<img alt="C++17" src="https://img.shields.io/badge/C++-17-00599C?logo=cplusplus">
<img alt="Python 3.10" src="https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white">
<img alt="Unity 6" src="https://img.shields.io/badge/Unity-6000.3-000000?logo=unity">
<img alt="MIT licence" src="https://img.shields.io/badge/Licence-MIT-green">
</p>

<p align="center">
<a href="https://github.com/Adim-Jebali/f1-twin/releases/tag/demo-v4"><b>Demo video</b></a> ·
<a href="docs/RESULTS.md">Results</a> ·
<a href="docs/ARCHITECTURE.md">Architecture</a> ·
<a href="docs/GETTING_STARTED.md">Getting started</a> ·
<a href="README.fr.md">Version française</a>
</p>

![The simulated car on the Monza digital twin, with its speed trace against Verstappen's](docs/media/hero.jpg)

## Overview

The circuit is rebuilt in 3D in Unity. The car model is calibrated on real F1 telemetry from OpenF1. Everything that drives the car (localization, mapping, perception and control) runs as C++ nodes in ROS 2.

| Question the car must answer | How it is solved |
|---|---|
| **Where am I?** | Extended Kalman filter on IMU, RTK GNSS and wheel speed. If GNSS drops out, LiDAR scans are matched to a 3D map of 1.5 million points. |
| **What do I see?** | U-Net with a MobileNetV3 encoder, running in C++ with ONNX Runtime. |
| **What should I do next?** | Model predictive control: 1.5 s horizon, 100 Hz, custom ADMM solver, friction-circle constraint. |
| **How much grip do I have?** | Recursive least squares on lateral force while driving, which then scales the target speed. |

## Results

All results are in simulation.

| Lap, driven live in ROS 2 | Time |
|---|---|
| Verstappen, real pole lap, 2025 | 1:18.792 |
| Qualifying mode, exact simulator state | **1:18.304** |
| Qualifying mode, on its own sensors (EKF) | **1:18.56** |
| Adaptive mode, on its own sensors | 1:20.36 |
| Robust mode, GNSS switched off, LiDAR + IMU | 1:20.33 |

The fastest setup is also the most fragile. Each mode drove the same 40 simulated laps with random grip, mass, aerodynamics and wind:

| Mode | Laps finished | Nominal lap |
|---|---|---|
| Qualifying | 2 / 40 * | 78.23 s |
| Imitation network | 25 / 40 | 80.31 s |
| Robust MPC | 29 / 40 | 80.23 s |
| **Adaptive MPC (online grip estimate)** | **35 / 40** | 80.77 s |
| Safe MPC | 38 / 40 | 81.82 s |

\* Measured in an earlier 40-lap campaign.

> **How to read the lap time.** The car model is calibrated on Verstappen's own telemetry, so these laps show that the twin reproduces that level of performance. They do not show that a real autonomous car would beat him.

![Speed and time gap against Verstappen along the lap](docs/comparaison_ver.png)

Methods, sources and negative results are in [docs/RESULTS.md](docs/RESULTS.md).

## See it run

| LiDAR scan (yellow) and MPC prediction (blue) | Ascari chicane in Unity |
|---|---|
| ![LiDAR view](docs/media/lidar.gif) | ![Ascari](docs/media/ascari.gif) |

**Live web dashboard**: position, predictions, telemetry against Verstappen, driving mode, and a button to cut the GPS while driving.

![Dashboard](docs/media/dashboard.jpg)

**Camera segmentation**: 82% mean IoU, 99% on the track class, about 14 ms per image on CPU.

![U-Net output](docs/vision_unet.png)

## Architecture

```mermaid
flowchart LR
  subgraph Unity["Unity 6"]
    W["Monza in 3D"] --> L["LiDAR 32 x 1024"]
    W --> C["RGB camera"]
  end
  subgraph ROS["ROS 2 Humble, C++"]
    D["f1_dynamics<br>vehicle model"] --> S["f1_sensors<br>IMU, GNSS, wheel speed"]
    S --> E["f1_localization<br>EKF"]
    M["LiDAR map<br>f1_mapping"] --> I["f1_localization<br>ICP scan matching"]
    I --> E
    E --> K["f1_control<br>MPC"]
    K -->|control_cmd| D
    P["f1_perception<br>U-Net"]
  end
  D -->|odom| W
  L --> I
  C --> P
  E --> B["Web dashboard"]
  K --> B
  P --> B
```

The perception output is displayed and evaluated; the controller does not use it. Topics and packages are listed in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Repository

| Folder | Content |
|---|---|
| [`src/`](src) | ROS 2 packages: track, dynamics, sensors, localization, mapping, perception, control, launch files |
| [`unity/F1Twin/`](unity) | Unity project: circuit, car, LiDAR and cameras |
| [`dashboard/`](dashboard) | Web dashboard |
| [`scripts/`](scripts) | Offline Python: telemetry, calibration, optimal trajectory, training, evaluation |
| [`models/`](models) | Trained networks (PyTorch and ONNX) |
| [`data/`](data) | Track, racing lines, telemetry, LiDAR maps |
| [`docs/`](docs) | Documentation, figures and raw results |
| [`archive/`](archive) | Abandoned approaches, kept with the reasons |

## Quick start

Ubuntu 22.04 with ROS 2 Humble:

```bash
git clone https://github.com/Adim-Jebali/f1-twin.git && cd f1-twin
./scripts/set_workspace.sh
mkdir -p third_party && curl -L https://github.com/microsoft/onnxruntime/releases/download/v1.20.1/onnxruntime-linux-x64-1.20.1.tgz | tar xz -C third_party
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch f1_bringup twin.launch.py
```

This runs the car without the 3D view. For Unity, LiDAR, vision and the dashboard, see [docs/GETTING_STARTED.md](docs/GETTING_STARTED.md).

## Known limits

- The twin has about 10% less low-speed grip than the real car and does not model tyre temperature or wear.
- LiDAR scans are instantaneous: motion distortion is not simulated.
- With 10% less grip than expected, only the safe mode finishes the lap.

## Credits and licence

Telemetry: [OpenF1](https://openf1.org). Map: © [OpenStreetMap](https://www.openstreetmap.org/copyright) contributors, ODbL. Track centreline: [TUMFTM racetrack-database](https://github.com/TUMFTM/racetrack-database), LGPL-3.0. Textures: [ambientCG](https://ambientcg.com), CC0. `src/ros_tcp_endpoint`: Unity Technologies, Apache-2.0.

The project's own code is under the [MIT licence](LICENSE). Third-party content keeps its own terms: see [THIRD_PARTY.md](THIRD_PARTY.md).

Independent student project, not affiliated with Formula 1 or any team. The car is a generic model.
