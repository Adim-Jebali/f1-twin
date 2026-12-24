# Architecture

The physics runs in ROS 2. Unity receives the car pose, renders the scene and returns LiDAR and camera data over ROS-TCP.

## ROS 2 packages

| Package | Role |
|---|---|
| `f1_track` | Loads Monza, Frenet projection, lap timing |
| `f1_dynamics` | Dynamic bicycle model: Pacejka tyres, aerodynamics, ERS, wind |
| `f1_sensors` | IMU 100 Hz, RTK GNSS 10 Hz (2 cm noise, 50 ms latency), wheel speed, with realistic noise |
| `f1_localization` | EKF (position, heading, speeds, gyro bias) and point-to-line ICP on the LiDAR map |
| `f1_mapping` | Voxel LiDAR map, exported as PCD |
| `f1_perception` | U-Net inference with ONNX Runtime |
| `f1_control` | MPC, imitation policy, pure pursuit, mode selection, safety monitor |
| `f1_bringup` | Launch files, URDF, RViz and PlotJuggler layouts |
| `f1_msgs` | `ControlCmd`, `VehicleState` |
| `ros_tcp_endpoint` | Unity bridge (Unity Technologies, third party) |

## Main topics

| Topic | Type | Published by |
|---|---|---|
| `control_cmd` | `f1_msgs/ControlCmd` | controller |
| `vehicle_state`, `odom` | `f1_msgs/VehicleState`, `Odometry` | dynamics (exact state) |
| `sensors/imu`, `sensors/gnss/fix`, `sensors/gnss/odom`, `sensors/wheel_speed` | standard messages | simulated sensors |
| `sensors/lidar/points`, `sensors/camera/image_raw`, `sensors/segmentation/image_raw` | `PointCloud2`, `Image` | Unity, about 10 Hz |
| `localization/odom`, `localization/error_m` | `Odometry`, `Float64` | EKF |
| `localization/lidar_pose` | `PoseWithCovarianceStamped` | LiDAR localizer |
| `perception/segmentation`, `perception/segmentation_color` | `Image` | U-Net |
| `controller/driving_mode_active`, `controller/mu_ratio`, `controller/safety_state` | `String`, `Float64`, `String` | controller |

## Control

- Linear time-varying MPC on the dynamic model, 30 steps of 50 ms, called at 100 Hz.
- Condensed QP solved with ADMM, with a friction-circle constraint.
- It follows a minimum-time racing line computed offline with CasADi and IPOPT.
- Speed and braking are tuned per track zone with Optuna, against the worst case of several perturbed cars for the robust and safe modes.

| `driving_mode` | Use |
|---|---|
| `mpc_qualif` | Fast lap, ideal conditions |
| `mpc_robust` | Default |
| `mpc_hybrid` | Robust MPC with the online grip estimate, called "adaptive" in the README |
| `mpc_safe` | Degraded conditions |
| `imitation` | Neural network cloned from the MPC with DART, DAgger and domain randomization |

A mode change takes effect at the start line.

## Grip estimation

In corners (lateral acceleration above 12 m/s²), recursive least squares compare the measured lateral force with the tyre model. The estimated-to-model grip ratio is bounded between 0.85 and 1.02, and the target speed is multiplied by its square root.

## Safety (EKF mode)

| `controller/safety_state` | Condition | Action |
|---|---|---|
| `OK` | Recent position fix | Normal driving |
| `DEGRADE` | No fix for 1 s | No more throttle |
| `ARRET` | No fix for 3 s | Brake to a stop |

LiDAR fixes more than 3 m away from the estimate are rejected.
