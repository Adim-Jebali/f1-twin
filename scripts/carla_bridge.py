#!/usr/bin/env python3
"""Pont CARLA <-> twin (co-simulation, principe CARLA-SUMO).

CARLA n'intègre pas la physique de la F1 : il fait avancer le monde en mode synchrone (50 Hz) et place
la voiture « hero » à la pose publiée par le nœud C++ f1_dynamics (/odom). Les capteurs (LiDAR 3D,
caméra RGB, segmentation sémantique, GNSS, IMU) sont publiés par l'interface ROS 2 native de CARLA
sous /carla/hero/<capteur>/..., avec /clock.

Pourquoi ce pont est en Python et pas en C++ : CARLA 0.9.16 précompilé ne fournit pas la bibliothèque
cliente C++ (LibCarla), qu'il faudrait recompiler avec tout CARLA (~100 Go, plusieurs heures). Le pont
ne fait que du placement de pose ; toute la boucle temps réel (dynamique, contrôle) reste en C++.

IMPORTANT : CARLA publie sur ROS_DOMAIN_ID=0. Lancer ce pont ET le twin avec `export ROS_DOMAIN_ID=0`.

Usage : python3 scripts/carla_bridge.py [--host localhost] [--no-sensors] [--reload]
"""
import argparse
import math
import pathlib

import carla
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

ROOT = pathlib.Path(__file__).resolve().parents[1]

SENSORS = {
    # nom ROS : (blueprint, attributs, position (x, y, z), pitch)
    "lidar": ("sensor.lidar.ray_cast",
              dict(channels="32", range="100", points_per_second="120000", rotation_frequency="25",
                   upper_fov="10", lower_fov="-25"), (0.0, 0.0, 1.9), 0.0),
    "rgb": ("sensor.camera.rgb", dict(image_size_x="640", image_size_y="360", fov="90"), (0.0, 0.0, 1.65), -4.0),
    "semantic": ("sensor.camera.semantic_segmentation",
                 dict(image_size_x="640", image_size_y="360", fov="90"), (0.0, 0.0, 1.65), -4.0),
    "gnss": ("sensor.other.gnss", {}, (0.0, 0.0, 0.5), 0.0),
    "imu": ("sensor.other.imu", {}, (0.0, 0.0, 0.5), 0.0),
}


class CarlaBridge(Node):
    def __init__(self, args):
        super().__init__("carla_bridge")
        self.client = carla.Client(args.host, args.port)
        self.client.set_timeout(120.0)
        world = self.client.get_world()
        if args.reload or "OpenDrive" not in world.get_map().name:
            xodr = pathlib.Path(args.xodr).read_text()
            params = carla.OpendriveGenerationParameters(
                vertex_distance=2.0, max_road_length=200.0, wall_height=0.8,
                additional_width=1.0, smooth_junctions=True, enable_mesh_visibility=True)
            self.get_logger().info("chargement de monza.xodr dans CARLA...")
            world = self.client.generate_opendrive_world(xodr, params)
        self.world = world
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = 1.0 / args.rate
        settings.no_rendering_mode = args.no_rendering
        world.apply_settings(settings)

        bp = world.get_blueprint_library().find(args.vehicle)
        bp.set_attribute("role_name", "hero")
        if bp.has_attribute("ros_name"):
            bp.set_attribute("ros_name", "hero")
        self.pose = (0.0, 0.0, 0.0)
        self.hero = world.spawn_actor(bp, self.to_carla(*self.pose))
        self.hero.set_simulate_physics(False)  # la physique est celle de f1_dynamics
        self.sensors = []
        if not args.no_sensors:
            lib = world.get_blueprint_library()
            for name, (bp_id, attrs, (x, y, z), pitch) in SENSORS.items():
                sbp = lib.find(bp_id)
                for k, v in attrs.items():
                    sbp.set_attribute(k, v)
                sbp.set_attribute("ros_name", name)
                sbp.set_attribute("role_name", name)
                s = world.spawn_actor(sbp, carla.Transform(carla.Location(x, y, z), carla.Rotation(pitch=pitch)),
                                      attach_to=self.hero)
                s.enable_for_ros()
                self.sensors.append(s)
        self.spectator = world.get_spectator()
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.create_timer(1.0 / args.rate, self.tick)
        self.ticks = 0
        self.get_logger().info(f"pont prêt : {len(self.sensors)} capteurs, {args.rate:.0f} Hz synchrone")

    @staticmethod
    def to_carla(x, y, psi, z=0.05):
        # repère twin (main droite, y à gauche) -> Unreal (main gauche) : y et lacet inversés
        return carla.Transform(carla.Location(x=x, y=-y, z=z), carla.Rotation(yaw=-math.degrees(psi)))

    def on_odom(self, m):
        q = m.pose.pose.orientation
        psi = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, psi)

    def tick(self):
        tf = self.to_carla(*self.pose)
        self.hero.set_transform(tf)
        back = tf.transform(carla.Location(x=-12.0, z=5.0))
        self.spectator.set_transform(carla.Transform(back, carla.Rotation(pitch=-15, yaw=tf.rotation.yaw)))
        self.world.tick()
        self.ticks += 1

    def shutdown(self):
        for s in self.sensors:
            s.destroy()
        self.hero.destroy()
        st = self.world.get_settings()
        st.synchronous_mode = False
        self.world.apply_settings(st)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--xodr", default=str(ROOT / "data/monza.xodr"))
    ap.add_argument("--rate", type=float, default=50.0)
    ap.add_argument("--vehicle", default="vehicle.mini.cooper_s_2021")
    ap.add_argument("--no-sensors", action="store_true")
    ap.add_argument("--no-rendering", action="store_true")
    ap.add_argument("--reload", action="store_true", help="recharger la carte même si déjà chargée")
    args = ap.parse_args()
    rclpy.init()
    node = CarlaBridge(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
