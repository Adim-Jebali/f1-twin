# Getting started

Development machine: Ubuntu 22.04, ROS 2 Humble, Unity 6000.3.31f1, NVIDIA GPU with 4 GB. The ROS 2 part alone needs neither Unity nor a GPU.

## 1. Build

```bash
git clone https://github.com/Adim-Jebali/f1-twin.git && cd f1-twin
./scripts/set_workspace.sh          # writes this folder's path in the ROS 2 configs
mkdir -p third_party && curl -L https://github.com/microsoft/onnxruntime/releases/download/v1.20.1/onnxruntime-linux-x64-1.20.1.tgz | tar xz -C third_party
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --base-paths src && colcon test-result
```

A `Dockerfile` is provided for the ROS 2 part, but it has not been tested yet.

## 2. Run

One terminal per command, each after `source install/setup.bash`:

```bash
ros2 launch f1_bringup twin.launch.py
```

With Unity, start the bridge, open `unity/F1Twin` in Unity and press Play:

```bash
ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=127.0.0.1
```

LiDAR localization and vision:

```bash
ros2 run f1_localization lidar_localizer_node --ros-args --params-file install/f1_localization/share/f1_localization/config/lidar_localizer.yaml
ros2 run f1_perception segmentation_node --ros-args --params-file install/f1_perception/share/f1_perception/config/segmentation.yaml
```

Dashboard, at http://localhost:5180:

```bash
./dashboard/lancer.sh
```

## 3. Try it

Drive on estimated state instead of exact state:

```bash
ros2 launch f1_bringup twin.launch.py ctrl_params:=$PWD/src/f1_control/config/controller_mpc_robust_ekf.yaml
```

Change mode, applied at the next start line:

```bash
ros2 param set /controller driving_mode mpc_hybrid
```

Cut the GNSS while driving (LiDAR localization must be running):

```bash
ros2 param set /ekf_localization use_gnss false
```

## 4. Reproduce the offline results

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
```

| Script | Purpose |
|---|---|
| `fetch_openf1.py` | Download the telemetry |
| `calibrate.py`, `fit_speed_trace.py` | Calibrate the car model |
| `validate_model.py` | Check it on laps not used for calibration |
| `mintime_segment.py` | Minimum-time trajectory |
| `tune_hybrid.py` | Tune the MPC per zone |
| `compare_drivers.py`, `robustness.py` | 40 perturbed laps per mode |
| `train_bc.py` | Imitation policy |
| `record_vision.py`, `train_unet.py` | Segmentation dataset and training |
| `final_comparison.py` | Comparison with Verstappen |

The simulation scripts use the C++ library `libf1_gym`, so build the workspace first. The exact commands for the main ones are in [README.fr.md](../README.fr.md).
