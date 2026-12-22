"""Lance le jumeau : piste, dynamique F1 calibrée, contrôleur, capteurs proprioceptifs (IMU, GNSS, roue) et EKF."""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _start_pose(csv_path):
    with open(csv_path) as f:
        next(f)
        a = [float(v) for v in next(f).split(",")]
        b = [float(v) for v in next(f).split(",")]
    return a[1], a[2], math.atan2(b[2] - a[2], b[1] - a[1])


def generate_launch_description():
    dyn_cfg = LaunchConfiguration("dyn_params")
    ctrl_cfg = LaunchConfiguration("ctrl_params")
    track_csv = os.path.join(get_package_share_directory("f1_track"), "data", "monza.csv")
    x0, y0, psi0 = _start_pose(track_csv)
    sens_cfg = os.path.join(get_package_share_directory("f1_sensors"), "config", "proprio_sensors.yaml")
    ekf_cfg = os.path.join(get_package_share_directory("f1_localization"), "config", "ekf.yaml")
    use_sim_time = LaunchConfiguration("use_sim_time")
    sensors_on = IfCondition(LaunchConfiguration("sensors"))
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("dyn_params", description="paramètres du modèle dynamique",
                              default_value=os.path.join(get_package_share_directory("f1_dynamics"),
                                                         "config", "f1_monza_speedfit.yaml")),
        DeclareLaunchArgument("ctrl_params", description="contrôleur : controller_mpc.yaml ou pure_pursuit.yaml",
                              default_value=os.path.join(get_package_share_directory("f1_control"),
                                                         "config", "controller_mpc.yaml")),
        DeclareLaunchArgument("controller", default_value="true", description="lancer le contrôleur (MPC par défaut)"),
        DeclareLaunchArgument("sensors", default_value="true", description="capteurs IMU/GNSS/roue + EKF"),
        Node(package="f1_track", executable="track_server_node", name="track_server",
             parameters=[{"track_csv": track_csv, "use_sim_time": use_sim_time}]),
        Node(package="f1_dynamics", executable="f1_dynamics_node", name="f1_dynamics",
             parameters=[dyn_cfg, {"initial.x": x0, "initial.y": y0, "initial.psi": psi0,
                                   "use_sim_time": use_sim_time}]),
        Node(package="f1_control", executable="controller_node", name="controller",
             parameters=[ctrl_cfg, {"use_sim_time": use_sim_time}],
             condition=IfCondition(LaunchConfiguration("controller"))),
        Node(package="f1_sensors", executable="proprio_sensors_node", name="proprio_sensors",
             parameters=[sens_cfg, {"use_sim_time": use_sim_time}], condition=sensors_on),
        Node(package="f1_localization", executable="ekf_node", name="ekf_localization",
             parameters=[ekf_cfg, {"use_sim_time": use_sim_time}], condition=sensors_on),
    ])
