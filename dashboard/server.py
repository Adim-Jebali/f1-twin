"""Dashboard local du jumeau F1 (Monza) : lit les topics ROS 2 et les pousse au navigateur (WebSocket, 127.0.0.1).

Le dashboard ne commande pas la voiture. Seules écritures possibles, sur clic : couper ou
rétablir le GPS dans l'EKF, et demander un mode de conduite au contrôleur (quand il le propose).
Usage : ./lancer.sh   puis http://localhost:5180
"""
import argparse
import bisect
import collections
import csv
import ctypes as C
import gzip
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import tornado.ioloop
import tornado.web
import tornado.websocket
import yaml
from f1_msgs.msg import VehicleState
from geometry_msgs.msg import PoseWithCovarianceStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, ListParameters, SetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import Float64, Float64MultiArray, String

HERE = Path(__file__).resolve().parent
_PARENT = HERE.parent  # racine du dépôt : utilisée si elle est compilée
WS = Path(os.environ.get("F1_WS") or (_PARENT if (_PARENT / "install/setup.bash").exists() else Path.home() / "f1_twin_ws"))
REC = HERE / "enregistrements"
VER_LAP = 78.792
VER_SECTORS = [26.262, 26.483, 26.047]
CORNERS = [("Rettifilo", 934), ("Curva Grande", 1480), ("Roggia", 2148), ("Lesmo 1", 2596), ("Lesmo 2", 2884),
           ("Ascari", 3957), ("Parabolica", 5155)]
SEG_NAMES = ["fond", "piste", "ligne", "vibreur", "dégagement", "herbe", "barrière", "bâtiment", "végétation",
             "route", "eau", "panneau", "voiture"]
SEG_COLORS = [(0, 0, 0), (128, 64, 128), (255, 255, 255), (255, 0, 0), (0, 255, 128), (152, 251, 152),
              (190, 153, 153), (70, 70, 70), (107, 142, 35), (244, 35, 232), (0, 0, 230), (220, 220, 0), (0, 0, 142)]

MPC_KEYS = ["mpc.horizon", "mpc.dt", "vehicle.mass", "vehicle.iz", "vehicle.lf", "vehicle.lr", "vehicle.mu",
            "vehicle.cla", "vehicle.cda", "vehicle.power_max", "vehicle.brake_scale", "mpc.q_ey", "mpc.q_epsi",
            "mpc.q_r", "mpc.r_u", "mpc.r_delta", "mpc.stiffness_scale", "mpc.friction_margin", "actuators.max_steer",
            "actuators.max_steer_rate", "speed.scale", "speed.ki", "mpc.brake_preview", "mpc.accel_gain"]
VEH_KEYS = ["vehicle.mass", "vehicle.iz", "vehicle.lf", "vehicle.lr", "vehicle.h_cg", "aero.rho", "aero.cla",
            "aero.cda", "aero.balance_front", "powertrain.power_max", "powertrain.brake_bias_front",
            "powertrain.c_roll", "powertrain.brake_scale", "tyre.traction_scale", "tyre.mu", "tyre.B", "tyre.C",
            "tyre.E"]
N_PRED, PRED_DT = 15, 0.1
LIDAR_X, LIDAR_Z = -0.25, 1.25          # montage du LiDAR (SensorSuite.cs, lidar_mapper.yaml)
LIDAR_MAX = 12000                       # points envoyés au navigateur par balayage
MAP_PCD = WS / "data/monza_lidar_map.pcd"

# Interrupteur GPS : paramètre booléen dynamique de l'EKF (relu à chaque mesure GNSS).
GPS_NODE, GPS_PARAM = "ekf_localization", "use_gnss"

# Modes de conduite. Le mode demandé passe par des paramètres du nœud controller, s'ils existent :
# driving_mode (demandé), driving_mode_active, driving_modes_available. Sinon le mode actif est reconnu en comparant
# les réglages lus aux profils du projet, et le sélecteur reste désactivé.
MODES = [("mpc_qualif", "MPC qualif", "controller_mpc_qualif.yaml"), ("mpc_robust", "MPC robuste", "controller_mpc_robust.yaml"),
         ("mpc_safe", "MPC sûr", "controller_mpc_sur.yaml"), ("imitation", "IA d'imitation", None),
         ("mpc_hybrid", "Hybride", None)]


def rnd(x, n=3):
    return None if x is None or not math.isfinite(x) else round(x, n)


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read_csv(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


class Reference:
    """Piste et tour de Verstappen (télémétrie Q3 2025), abscisses ramenées à la longueur de la piste."""

    def __init__(self):
        t = read_csv(WS / "src/f1_track/data/monza.csv")
        self.track = t
        self.length = float(t["s"][-1] + (t["s"][1] - t["s"][0]))
        x, y = t["x"], t["y"]
        dx, dy = np.roll(x, -1) - np.roll(x, 1), np.roll(y, -1) - np.roll(y, 1)
        n = np.hypot(dx, dy)
        self.nx, self.ny = -dy / n, dx / n
        v = read_csv(WS / "data/ver_monza_2025_q.csv")
        self.vs = v["s"] * self.length / v["s"][-1]
        self.vt = v["t"] * VER_LAP / v["t"][-1]
        self.vv = v["v_kmh"]
        cut = np.cumsum(VER_SECTORS)[:2]
        self.sector_s = [float(np.interp(c, self.vt, self.vs)) for c in cut]

    def ver_time(self, s):
        return float(np.interp(s, self.vs, self.vt))

    def ver_speed(self, s):
        return float(np.interp(s, self.vs, self.vv))

    def static(self):
        t, k = self.track, slice(None, None, 2)
        r = lambda a: [round(float(v), 2) for v in a[k]]  # noqa: E731
        xi = lambda s: int(np.argmin(np.abs(t["s"] - s)))  # noqa: E731
        return dict(
            length=self.length, s=r(t["s"]), cx=r(t["x"]), cy=r(t["y"]),
            lx=r(t["x"] + self.nx * t["w_left"]), ly=r(t["y"] + self.ny * t["w_left"]),
            rx=r(t["x"] - self.nx * t["w_right"]), ry=r(t["y"] - self.ny * t["w_right"]),
            sector_s=self.sector_s, ver_lap=VER_LAP, ver_sectors=VER_SECTORS,
            ver_s=[round(float(a), 1) for a in self.vs[::4]], ver_v=[round(float(a), 1) for a in self.vv[::4]],
            corners=[dict(name=n, s=s, x=float(t["x"][xi(s)]), y=float(t["y"][xi(s)]),
                          nx=float(self.nx[xi(s)]), ny=float(self.ny[xi(s)])) for n, s in CORNERS],
            seg=[dict(name=n, color="rgb(%d,%d,%d)" % c) for n, c in zip(SEG_NAMES, SEG_COLORS)])


def cloud_map(ref):
    """Carte LiDAR (PCD) -> tuiles de 64 m : [taille de l'en-tête][en-tête JSON][points de 8 octets].
    Point : x, y, z en cm (int16, relatifs au centre de la tuile), hauteur (uint8), sur la piste (uint8).
    Points mélangés dans chaque tuile : en dessiner les premiers donne une version allégée fidèle."""
    out = REC / "carte3d.bin"
    if not MAP_PCD.exists():
        return None
    if out.exists() and out.stat().st_mtime > MAP_PCD.stat().st_mtime:
        return out
    from scipy.spatial import cKDTree
    raw = MAP_PCD.read_bytes()
    p = np.frombuffer(raw[raw.index(b"DATA binary\n") + 12:], np.float32).reshape(-1, 4)[:, :3]
    p = p[np.random.default_rng(0).permutation(len(p))]
    t = ref.track
    d, i = cKDTree(np.c_[t["x"], t["y"]]).query(p[:, :2], distance_upper_bound=12)
    i = np.minimum(i, len(t["x"]) - 1)
    side = (p[:, 0] - t["x"][i]) * ref.nx[i] + (p[:, 1] - t["y"][i]) * ref.ny[i]
    on = np.isfinite(d) & (p[:, 2] < 0.3) & (side < t["w_left"][i]) & (side > -t["w_right"][i])
    k = np.floor(p[:, :2] / 64).astype(np.int32)
    order = np.lexsort((k[:, 1], k[:, 0]))
    p, k, on = p[order], k[order], on[order]
    cut = np.r_[0, np.flatnonzero(np.any(np.diff(k, axis=0), axis=1)) + 1, len(p)]
    a = np.zeros(len(p), np.dtype([("q", "<i2", 3), ("h", "u1"), ("on", "u1")]))
    a["q"][:, :2] = np.round((p[:, :2] - (k * 64 + 32)) * 100)
    a["q"][:, 2] = np.round(p[:, 2] * 100)
    a["h"] = np.clip(p[:, 2] * 25, 0, 255)
    a["on"] = on * 255
    head = dict(n=len(p), date=time.strftime("%d/%m/%Y", time.localtime(MAP_PCD.stat().st_mtime)),
                tiles=[[int(k[s][0]) * 64 + 32, int(k[s][1]) * 64 + 32, int(s), int(e - s)] for s, e in zip(cut, cut[1:])])
    h = json.dumps(head).encode()
    h += b" " * (-len(h) % 8)
    tmp = REC / "carte3d.tmp"
    tmp.write_bytes(len(h).to_bytes(8, "little") + h + a.tobytes())
    tmp.replace(out)
    return out


class Laps:
    """Chronométrage au passage de la ligne (s = 0), interpolé entre deux états."""

    def __init__(self, ref):
        self.ref = ref
        self.new_session()

    def new_session(self):        # simulateur relancé ou réinitialisé : les tours précédents ne sont plus comparables
        self.last = self.best = None
        self.count = 0
        self.reset()

    def reset(self):
        self.t0 = None            # inconnu tant que la ligne n'a pas été franchie
        self.prev = None
        self.off = 0
        self.is_off = False
        self.splits = []
        self.trace = []           # (s, t) du tour en cours

    def update(self, s, ey, t, limit, v):
        """Retourne True si un tour chronométré vient de se terminer."""
        L, done = self.ref.length, False
        if self.prev is not None:
            ps, pt = self.prev
            # saut de position ou coupure de signal (pas un vrai passage de ligne)
            jump = min(abs(s - ps), L - abs(s - ps))
            if not 0 <= t - pt < 1.0 or jump > 15 + 1.5 * v * (t - pt):
                self.new_session()
                self.prev = (s, t)
                return False
            ds = s - ps
            if ds < -0.5 * L:
                f = (L - ps) / max(1e-6, ds + L)
                tc = pt + min(1, max(0, f)) * (t - pt)
                if self.t0 is not None and len(self.splits) == 2:
                    lap = tc - self.t0
                    sec = [self.splits[0], self.splits[1] - self.splits[0], lap - self.splits[1]]
                    self.count += 1
                    self.last = dict(n=self.count, time=lap, sectors=sec, off=self.off, trace=self.trace)
                    if self.off == 0 and (self.best is None or lap < self.best["time"]):
                        self.best = self.last
                    done = True
                # départ arrêté : pas un tour lancé, donc pas chronométré
                self.t0, self.off, self.splits, self.trace = (tc if v > 30 else None), 0, [], []
            elif self.t0 is not None and len(self.splits) < 2 and ps < self.ref.sector_s[len(self.splits)] <= s:
                b = self.ref.sector_s[len(self.splits)]
                self.splits.append(pt + (b - ps) / max(1e-6, ds) * (t - pt) - self.t0)
        off = abs(ey) > limit
        if off and not self.is_off:
            self.off += 1
        self.is_off = off
        self.prev = (s, t)
        if self.t0 is not None and (not self.trace or s > self.trace[-1][0] + 5):
            self.trace.append((s, t - self.t0))
        return done

    def summary(self, now):
        cur = None if self.t0 is None else now - self.t0
        s = self.prev[0] if self.prev else 0
        proj = None
        if cur is not None and self.best and s > 100:
            tr = self.best["trace"]
            k = min(len(tr) - 1, bisect.bisect_left(tr, (s, 0)))
            proj = self.best["time"] + cur - tr[k][1]
        view = lambda l: l and dict(n=l["n"], time=rnd(l["time"]), sectors=[rnd(v) for v in l["sectors"]],  # noqa: E731
                                    off=l["off"])
        return dict(cur=rnd(cur), off=self.off, splits=[rnd(v) for v in self.splits], last=view(self.last),
                    best=view(self.best), delta=None if cur is None else rnd(cur - self.ref.ver_time(s)),
                    proj=rnd(proj), n=self.count + 1)


class Predictor:
    """Prévisions sur 1,5 s, recalculées avec le code du jumeau (core/predict.cpp)."""

    def __init__(self):
        self.lib = C.CDLL(str(HERE / "core/libf1_dash.so"))
        L, D = self.lib, C.POINTER(C.c_double)
        L.dash_create.restype = C.c_void_p
        L.dash_create.argtypes = [C.c_char_p, D, D, C.c_char_p]
        L.dash_destroy.argtypes = [C.c_void_p]
        L.dash_has_policy.argtypes = [C.c_void_p]
        L.dash_set_grip.argtypes = [C.c_void_p, C.c_double]
        L.dash_rollout.argtypes = [C.c_void_p, C.c_int, D, C.c_double, C.c_int, C.c_double, D, D]
        self.h = None
        self.lock = threading.Lock()

    def configure(self, ctrl, veh):
        line = ctrl["raceline_csv"]
        if not line.startswith("/"):
            line = str(WS / "install/f1_track/share/f1_track/data" / line)
        m = [float(ctrl[k]) for k in MPC_KEYS] + [float(z) for z in ctrl["mpc.zone_scale"]]
        v = [float(veh[k]) for k in VEH_KEYS]
        # réseau du mode imitation s'il est configuré, sinon le plus robuste des réseaux entraînés
        nets = [WS / "models" / f"policy_{n}.onnx" for n in ("bc_dr", "bc_robust", "bc")]
        onnx = ctrl.get("modes.imitation_onnx") or str(next((n for n in nets if n.exists()), ""))
        h = self.lib.dash_create(line.encode(), (C.c_double * len(m))(*m), (C.c_double * len(v))(*v), onnx.encode())
        with self.lock:
            if self.h:
                self.lib.dash_destroy(self.h)
            self.h = h

    def rollout(self, which, st, dt, grip=1.0):
        out, cmd = (C.c_double * (5 * N_PRED))(), (C.c_double * 2)()
        with self.lock:
            if not self.h:
                return None
            self.lib.dash_set_grip(self.h, grip)
            n = self.lib.dash_rollout(self.h, which, (C.c_double * 7)(*st), dt, N_PRED, PRED_DT, out, cmd)
        if n < N_PRED:
            return None
        return np.array(out).reshape(-1, 5), cmd[0], cmd[1]


class Twin:
    def __init__(self, ref, predictor):
        self.ref, self.predictor, self.laps = ref, predictor, Laps(ref)
        self.node = rclpy.create_node("f1_dashboard")
        self.lock = threading.Lock()
        self.state = self.frenet = self.ekf = self.ekf_err = None
        self.state_wall = self.ekf_wall = 0.0
        self.ctrl, self.veh, self.veh0, self.cfg_wall = {}, {}, None, 0.0
        self.pred = None
        self.pred_id = 0
        self.pending = collections.deque()          # prévisions à vérifier une seconde plus tard
        self.fc_err = collections.deque(maxlen=60)
        self.hist = collections.deque(maxlen=300)
        self.err_hist = collections.deque(maxlen=1000)
        self.rec, self.lap_saved = [], None
        self.cam_on, self.cam_subs = False, []
        self.cam = {}
        self.lidar_subs, self.scan, self.scan_info, self.icp = [], None, None, None
        self.vision = dict(ms=None, acc=None, share=None, wall=0.0)
        n, q = self.node, qos_profile_sensor_data
        n.create_subscription(VehicleState, "vehicle_state", self.on_state, q)
        n.create_subscription(Vector3Stamped, "frenet_pose", self.on_frenet, q)
        n.create_subscription(Odometry, "localization/odom", self.on_ekf, q)
        n.create_subscription(Float64, "localization/error_m", self.on_err, q)
        self.lap_topic = None
        n.create_subscription(Float64, "lap_time", self.on_lap,
                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.clients = {}
        for name in ("controller", "f1_dynamics"):
            self.clients[name] = (n.create_client(ListParameters, f"/{name}/list_parameters"),
                                  n.create_client(GetParameters, f"/{name}/get_parameters"))
        self.gnss, self.lidar_wall = None, 0.0
        n.create_subscription(PoseWithCovarianceStamped, "localization/lidar_pose",
                              lambda m: setattr(self, "lidar_wall", time.time()), q)
        self.rejects, self.rejects_wall = 0, 0.0
        n.create_subscription(Float64, "localization/lidar_rejects", self.on_rejects, q)
        n.create_subscription(String, "controller/driving_mode_active", lambda m: self.poll_params(),
                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.mode_err, self.mode_err_wall = None, 0.0
        self.mu, self.mu_wall = None, 0.0
        n.create_subscription(Float64, "controller/mu_ratio", self.on_mu, q)
        self.safety, self.fix_age, self.fix_wall = None, None, 0.0
        n.create_subscription(String, "controller/safety_state", lambda m: setattr(self, "safety", m.data),
                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        n.create_subscription(Float64, "localization/fix_age", self.on_fix_age, q)
        self.gps_get = n.create_client(GetParameters, f"/{GPS_NODE}/get_parameters")
        self.gps_set = n.create_client(SetParameters, f"/{GPS_NODE}/set_parameters")
        self.mode_set = n.create_client(SetParameters, "/controller/set_parameters")
        self.mode_view = None
        n.create_timer(1.0, self.poll_gps)
        n.create_timer(3.0, self.poll_params)
        self.alive = True
        threading.Thread(target=self.spin, daemon=True).start()
        threading.Thread(target=self.predict_loop, daemon=True).start()

    def spin(self):
        ex = rclpy.executors.SingleThreadedExecutor()
        ex.add_node(self.node)
        while self.alive and rclpy.ok():
            ex.spin_once(timeout_sec=0.2)

    # ---- topics
    def on_state(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        with self.lock:
            self.state, self.state_wall = (t, m), time.time()
            self.hist.append((t, m.x, m.y, m.psi))
            self.check_forecast(t, m)

    def on_frenet(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        with self.lock:
            self.frenet = (m.vector.x, m.vector.y, m.vector.z)
            if self.laps.update(m.vector.x, m.vector.y, t, float(self.ctrl.get("monitor.off_track_ey") or 7.0),
                                self.state[1].vx if self.state else 0.0):
                self.save_lap()

    def on_ekf(self, m):
        p, v = m.pose, m.twist.twist
        self.ekf = (p.pose.position.x, p.pose.position.y, yaw(p.pose.orientation), v.linear.x, v.linear.y, v.angular.z,
                    math.sqrt(max(0.0, p.covariance[0] + p.covariance[7])))
        self.ekf_wall = time.time()

    def on_err(self, m):
        self.ekf_err = m.data
        self.err_hist.append(m.data)

    def on_rejects(self, m):
        self.rejects, self.rejects_wall = int(m.data), time.time()

    def on_mu(self, m):
        self.mu, self.mu_wall = m.data, time.time()

    def grip(self):
        """Adhérence estimée / adhérence du modèle : n'a de sens qu'en mode hybride (sinon le contrôleur publie 1)."""
        ok = self.ctrl.get("driving_mode_active") == "mpc_hybrid" and time.time() - self.mu_wall < 1
        return self.mu if ok else None

    def on_fix_age(self, m):
        self.fix_age, self.fix_wall = m.data, time.time()

    def on_lap(self, m):
        self.lap_topic = m.data

    # ---- paramètres réels des nœuds (lecture seule)
    def poll_params(self):
        for name, (lst, get) in self.clients.items():
            if not lst.service_is_ready() or not get.service_is_ready():
                if name == "controller":
                    self.ctrl, self.safety = {}, None
                continue
            fut = lst.call_async(ListParameters.Request())
            fut.add_done_callback(lambda f, name=name, get=get: self.on_names(f, name, get))

    def on_names(self, fut, name, get):
        names = list(fut.result().result.names)
        g = get.call_async(GetParameters.Request(names=names))
        g.add_done_callback(lambda f: self.on_values(names, f, name))

    def on_values(self, names, fut, name):
        d = {}
        for k, v in zip(names, fut.result().values):
            d[k] = {1: v.bool_value, 2: v.integer_value, 3: v.double_value, 4: v.string_value,
                    8: list(v.double_array_value), 9: list(v.string_array_value)}.get(v.type)
        old = self.ctrl if name == "controller" else self.veh
        if name == "controller":
            self.ctrl = d
        else:
            self.veh = d
            self.veh0 = self.veh0 or d
        self.cfg_wall = time.time()
        if name == "controller" and (d != old or self.mode_view is None):
            self.mode_view = self.modes()
        if d != old and self.ctrl and self.veh:
            try:
                ctrl = self.effective()
                if ctrl.get("type") != "mpc" and "mpc.q_ey" not in ctrl:       # le MPC de comparaison garde alors son réglage de référence
                    base = yaml.safe_load(open(WS / "src/f1_control/config/controller_mpc_robust.yaml"))
                    ctrl = {**flatten(base["controller"]["ros__parameters"]), "raceline_csv": ctrl["raceline_csv"]}
                self.predictor.configure(ctrl, self.veh)
            except (KeyError, OSError, TypeError) as e:
                print("prévisions indisponibles :", repr(e), file=sys.stderr)

    # ---- GPS
    def poll_gps(self):
        if not self.gps_get.service_is_ready():
            self.gnss = None
            return

        def done(f):
            v = f.result().values
            self.gnss = v[0].bool_value if v and v[0].type == ParameterType.PARAMETER_BOOL else None
        self.gps_get.call_async(GetParameters.Request(names=[GPS_PARAM])).add_done_callback(done)

    def set_gps(self, on):
        if not self.gps_set.service_is_ready():
            return
        v = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=on)
        self.gps_set.call_async(SetParameters.Request(parameters=[Parameter(name=GPS_PARAM, value=v)])) \
            .add_done_callback(lambda f: self.poll_gps())

    # ---- modes de conduite
    def effective(self):
        """Réglages réellement utilisés : le contrôleur garde ses paramètres mpc.* de départ quand le mode change,
        le profil actif (modes.<nom>) les remplace."""
        c = dict(self.ctrl)
        active = c.get("driving_mode_active")
        # l'hybride reprend le profil robuste, plus l'adhérence estimée
        p = c.get("modes." + ("mpc_robust" if active == "mpc_hybrid" else active)) if active else None
        if p and len(p) == 11:
            c.update({"mpc.friction_margin": p[0], "mpc.q_ey": p[1], "mpc.accel_gain": p[2], "mpc.brake_preview": p[3],
                      "mpc.stiffness_scale": p[4], "mpc.zone_scale": list(p[5:])})
        if active == "imitation":
            c["type"] = "policy"
        return c

    def modes(self):
        c = self.ctrl
        avail = c.get("driving_modes_available")
        active, asked = c.get("driving_mode_active"), c.get("driving_mode")
        if c and not active:
            if c.get("type") == "policy":
                active = "imitation"
            for key, _, f in MODES:
                p = WS / "src/f1_control/config" / (f or "-")
                if c.get("type") == "mpc" and p.exists():
                    ref = flatten(yaml.safe_load(open(p))["controller"]["ros__parameters"])
                    if all(np.allclose(c.get(k, 0), ref[k]) for k in ref if k.startswith("mpc.")):
                        active = key
                        break
        return dict(active=active, asked=asked if asked != active else None, can=bool(avail),
                    list=[dict(key=k, name=n, ok=k in (avail or [])) for k, n, _ in MODES])

    def set_mode(self, key):
        cl = self.mode_set
        if key not in (self.ctrl.get("driving_modes_available") or []) or not cl.service_is_ready():
            return
        v = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=key)
        cl.call_async(SetParameters.Request(parameters=[Parameter(name="driving_mode", value=v)])) \
            .add_done_callback(self.on_mode_set)

    def on_mode_set(self, fut):
        r = fut.result().results[0]
        self.mode_err, self.mode_err_wall = (None if r.successful else r.reason or "demande refusée"), time.time()
        self.poll_params()

    # ---- prévisions
    def predict_loop(self):
        last = time.time()
        while self.alive:
            time.sleep(max(0.0, 0.2 - (time.time() - last)))
            now = time.time()
            dt, last = min(0.5, now - last), now
            with self.lock:
                if not self.state or now - self.state_wall > 1 or not self.ctrl:
                    self.pred = None
                    continue
                t, m = self.state
                st = [m.x, m.y, m.psi, m.vx, m.vy, m.r, m.delta]
                applied = m.throttle_brake
            if self.ctrl.get("state_source") == "ekf" and self.ekf and now - self.ekf_wall < 1:
                st = list(self.ekf[:6]) + [m.delta]
            res = {}
            for which, key in ((0, "mpc"), (1, "ai")):
                r = self.predictor.rollout(which, st, dt, self.grip() or 1.0)
                if r:
                    p, sr, thr = r
                    res[key] = dict(xy=[[rnd(a, 2), rnd(b, 2)] for a, b in p[:, :2]],
                                    v=[rnd(v * 3.6, 1) for v in p[:, 2]], thr=rnd(thr), steer_rate=rnd(sr))
            if not res:
                self.pred = None
                continue
            res["applied"] = rnd(applied)
            if len(res) == 3:
                a, b = res["mpc"]["xy"][-1], res["ai"]["xy"][-1]
                res["gap"] = rnd(math.dist(a, b), 2)
            self.pred_id += 1
            res["id"] = self.pred_id
            driver = "ai" if self.effective().get("type") == "policy" else "mpc"
            with self.lock:
                if driver in res:
                    self.pending.append((t + 1.0, res[driver]["xy"][9]))
                if self.fc_err:
                    res["err1s"] = rnd(float(np.mean(self.fc_err)), 2)
                self.pred = res

    def check_forecast(self, t, m):
        while self.pending and self.pending[0][0] <= t:
            tp, xy = self.pending.popleft()
            if t - tp < 0.05:
                k = (t - tp)                          # ramené à l'instant visé
                c, s = math.cos(m.psi), math.sin(m.psi)
                x, y = m.x - (m.vx * c - m.vy * s) * k, m.y - (m.vx * s + m.vy * c) * k
                self.fc_err.append(math.dist(xy, (x, y)))

    # ---- images (abonnement seulement si quelqu'un regarde)
    def set_camera(self, on):
        if on == self.cam_on:
            return
        self.cam_on = on
        if on:
            for topic, cb in (("sensors/camera/image_raw", self.on_cam), ("sensors/segmentation/image_raw", self.on_truth),
                              ("perception/segmentation", self.on_seg)):
                self.cam_subs.append(self.node.create_subscription(Image, topic, cb, qos_profile_sensor_data))
            self.cam_subs.append(self.node.create_subscription(Float64, "perception/segmentation_ms", self.on_ms, 5))
        else:
            for s in self.cam_subs:
                self.node.destroy_subscription(s)
            self.cam_subs, self.cam = [], {}
            self.truth = {}

    truth = {}

    def on_cam(self, m):
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        ok, b = cv2.imencode(".jpg", img[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            self.cam[1] = (time.time(), b.tobytes())

    def on_truth(self, m):
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)[::2, ::2]
        self.truth[(m.header.stamp.sec, m.header.stamp.nanosec)] = img
        while len(self.truth) > 6:
            self.truth.pop(next(iter(self.truth)))

    def on_seg(self, m):
        ids = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width)
        pal = np.array(SEG_COLORS, np.uint8)
        ok, b = cv2.imencode(".png", pal[ids][..., ::-1], [cv2.IMWRITE_PNG_COMPRESSION, 1])
        now = time.time()
        if ok:
            self.cam[2] = (now, b.tobytes())
        self.vision["share"] = [rnd(v, 4) for v in np.bincount(ids.ravel(), minlength=13)[:13] / ids.size]
        self.vision["wall"] = now
        tr = self.truth.get((m.header.stamp.sec, m.header.stamp.nanosec))
        if tr is not None and tr.shape[:2] == ids.shape:
            a = float((pal[ids] == tr).all(axis=2).mean())
            old = self.vision["acc"]
            self.vision["acc"] = a if old is None else 0.9 * old + 0.1 * a

    def on_ms(self, m):
        old = self.vision["ms"]
        self.vision["ms"] = m.data if old is None else 0.9 * old + 0.1 * m.data

    # ---- LiDAR (abonnement seulement si quelqu'un regarde)
    def set_lidar(self, on):
        if on == bool(self.lidar_subs):
            return
        if on:
            q = QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability)
            self.lidar_subs = [self.node.create_subscription(PointCloud2, "sensors/lidar/points", self.on_scan, q),
                               self.node.create_subscription(Float64MultiArray, "localization/lidar_diag", self.on_icp, q)]
        else:
            for s in self.lidar_subs:
                self.node.destroy_subscription(s)
            self.lidar_subs, self.scan, self.scan_info, self.icp = [], None, None, None

    def on_icp(self, m):
        if len(m.data) >= 8:      # [v, err, err_apriori, rmse, inliers, ms, ok, n]
            self.icp = (time.time(), dict(rmse=rnd(m.data[3]), ok=m.data[6] > 0.5))

    def on_scan(self, m):
        """Balayage (repère LiDAR) placé dans le repère de la piste avec la position exacte à son horodatage."""
        now, t = time.time(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        with self.lock:
            h = [a for a in self.hist if abs(a[0] - t) < 0.03]
        if not h or m.point_step != 16:
            return
        tp, x, y, psi = min(h, key=lambda a: abs(a[0] - t))
        p = np.frombuffer(m.data, np.float32).reshape(-1, 4)
        total = len(p)
        p = p[::max(1, math.ceil(total / LIDAR_MAX))]
        c, s = math.cos(psi), math.sin(psi)
        a = np.zeros(len(p), np.dtype([("q", "<i2", 3), ("h", "u1"), ("on", "u1")]))
        px = p[:, 0] + LIDAR_X
        a["q"][:, 0] = np.round((c * px - s * p[:, 1]) * 100)
        a["q"][:, 1] = np.round((s * px + c * p[:, 1]) * 100)
        a["q"][:, 2] = np.round((p[:, 2] + LIDAR_Z) * 100)
        a["h"] = np.clip((p[:, 2] + LIDAR_Z) * 25, 0, 255)
        old = self.scan_info
        gap = None if not old else now - old["wall"] if not old["gap"] else 0.85 * old["gap"] + 0.15 * (now - old["wall"])
        self.scan_info = dict(wall=now, n=total, shown=len(p), gap=gap)
        self.scan = (now, np.array([x, y], "<f8").tobytes() + a.tobytes())

    # ---- sortie vers le navigateur
    def frame(self):
        now = time.time()
        with self.lock:
            live = bool(self.state) and now - self.state_wall < 1.0
            f = dict(live=live, age=rnd(now - self.state_wall, 1) if self.state else None)
            if live:
                t, m = self.state
                s, ey, epsi = self.frenet or (0, 0, 0)
                f.update(t=rnd(t), x=rnd(m.x, 2), y=rnd(m.y, 2), psi=rnd(m.psi, 4), v=rnd(m.vx * 3.6, 1), vy=rnd(m.vy, 2),
                         r=rnd(m.r), delta=rnd(m.delta, 4), ax=rnd(m.ax / 9.81, 2), ay=rnd(m.ay / 9.81, 2),
                         thr=rnd(m.throttle_brake), fzf=rnd(m.fz_front, 0), fzr=rnd(m.fz_rear, 0), s=rnd(s, 1),
                         ey=rnd(ey, 2), epsi=rnd(epsi, 4), ver_v=rnd(self.ref.ver_speed(s), 1), lap=self.laps.summary(t))
                if self.ekf and now - self.ekf_wall < 1:
                    e = self.err_hist
                    f["ekf"] = dict(x=rnd(self.ekf[0], 2), y=rnd(self.ekf[1], 2), psi=rnd(self.ekf[2], 4),
                                    v=rnd(self.ekf[3] * 3.6, 1), sig=rnd(self.ekf[6]), err=rnd(self.ekf_err),
                                    rmse=rnd(math.sqrt(sum(a * a for a in list(e)) / len(e))) if e else None)
                f["pred"] = self.pred
                if self.laps.t0 is not None:
                    self.rec.append(f)
                    if len(self.rec) > 6000:
                        self.rec = []
        return f

    def save_lap(self):
        rec, self.rec = self.rec, []
        last = self.laps.last
        if len(rec) < 200:
            return
        meta = dict(date=time.strftime("%d/%m/%Y %H:%M"), time=rnd(last["time"]), off=last["off"])
        data = dict(meta=meta, config=self.config(), frames=rec)

        def write():
            tmp = REC / "dernier_tour.tmp"
            with gzip.open(tmp, "wt", compresslevel=5) as g:
                json.dump(data, g, separators=(",", ":"))
            tmp.replace(REC / "dernier_tour.json.gz")
        threading.Thread(target=write, daemon=True).start()

    def config(self):
        c, v, now = self.effective(), self.veh, time.time()
        base = self.veh0 or v
        setup = [dict(key=k, value=v.get(k), base=base.get(k)) for k in
                 ("aero.cla", "aero.cda", "aero.balance_front", "powertrain.brake_bias_front", "powertrain.brake_scale",
                  "powertrain.power_max", "tyre.mu", "vehicle.mass")] if v else []
        return dict(type=c.get("type"), source=c.get("state_source", "sim") if c else None,
                    raceline=Path(c["raceline_csv"]).name if c.get("raceline_csv") else None,
                    horizon=(c["mpc.horizon"] * c["mpc.dt"]) if c.get("mpc.horizon") else None,
                    margin=c.get("mpc.friction_margin"), zones=c.get("mpc.zone_scale"), setup=setup,
                    rho=v.get("aero.rho"), modes={**self.mode_view, "err": self.mode_err if now - self.mode_err_wall < 10 else None}
                    if c and self.mode_view else None, grip=rnd(self.grip(), 3), safety=self.safety or ("OK" if "safety.stop_fix_age" in c else None), gps=dict(fix=rnd(self.fix_age, 1) if now - self.fix_wall < 1 and self.fix_age < 1e5 else None, on=self.gnss, can=self.gnss is not None,
                                                      lidar=now - self.lidar_wall < 1,
                             rejects=self.rejects if now - self.rejects_wall < 1 else 0),
                     lap_topic=rnd(self.lap_topic), domain=os.environ.get("ROS_DOMAIN_ID", "0"))


def flatten(d, p=""):
    out = {}
    for k, v in d.items():
        out.update(flatten(v, p + k + ".") if isinstance(v, dict) else {p + k: v})
    return out


class UNet:
    """Lance le nœud f1_perception existant à la demande ; n'arrête que le processus lancé ici."""

    def __init__(self):
        self.p = None

    def set(self, on):
        if on and not self.running():
            exe = WS / "install/f1_perception/lib/f1_perception/segmentation_node"
            self.p = subprocess.Popen(["nice", "-n", "10", str(exe), "--ros-args", "-r", "__node:=segmentation_dashboard",
                                       "-p", f"model:={WS}/models/unet_mnv3.onnx", "-p", "threads:=2"],
                                      stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        elif not on and self.running():
            self.p.terminate()
            self.p.wait(5)

    def running(self):
        return self.p is not None and self.p.poll() is None


class Socket(tornado.websocket.WebSocketHandler):
    peers = set()

    def initialize(self, twin, unet):
        self.twin, self.unet = twin, unet
        self.want_cam, self.want_lidar, self.sent = False, False, {}

    def open(self):
        self.peers.add(self)

    def on_close(self):
        self.peers.discard(self)
        self.sync()

    def on_message(self, msg):
        try:
            d = json.loads(msg)
        except ValueError:
            return
        if isinstance(d, dict) and "cam" in d:
            self.want_cam = bool(d["cam"])
        if isinstance(d, dict) and "lidar" in d:
            self.want_lidar = bool(d["lidar"])
        if isinstance(d, dict) and "unet" in d:
            self.unet.set(bool(d["unet"]))
        if isinstance(d, dict) and isinstance(d.get("gps"), bool):
            self.twin.set_gps(d["gps"])
        if isinstance(d, dict) and isinstance(d.get("mode"), str):
            self.twin.set_mode(d["mode"])
        self.sync()

    def sync(self):
        on = any(p.want_cam for p in self.peers)
        self.twin.set_camera(on)
        self.twin.set_lidar(any(p.want_lidar for p in self.peers))
        if not on:
            self.unet.set(False)


class Static(tornado.web.StaticFileHandler):
    def set_extra_headers(self, path):
        self.set_header("Cache-Control", "no-cache")


class Reference_(tornado.web.RequestHandler):
    def initialize(self, ref):
        self.ref = ref

    def get(self):
        self.write(self.ref.static())


def world_cloud(_ref):
    """Monde complet d'Unity en points (monde3d.py, processus à part pour ne pas bloquer le flux en direct)."""
    r = subprocess.run(["nice", "-n", "10", sys.executable, str(HERE / "monde3d.py"), "--si-besoin"], capture_output=True, text=True)
    if r.returncode:
        print("monde3d :", r.stderr[-400:])
        return None
    return REC / "monde3d.bin"


class Cloud(tornado.web.RequestHandler):
    def initialize(self, ref, make):
        self.ref, self.make = ref, make

    async def get(self):
        p = await tornado.ioloop.IOLoop.current().run_in_executor(None, self.make, self.ref)
        if p is None:
            raise tornado.web.HTTPError(404)
        self.set_header("Content-Type", "application/octet-stream")
        with open(p, "rb") as f:
            while chunk := f.read(1 << 20):
                self.write(chunk)
                await self.flush()


class Replay(tornado.web.RequestHandler):
    def get(self):
        p = REC / "dernier_tour.json.gz"
        if not p.exists():
            p = REC / "exemple.json.gz"
        if not p.exists():
            raise tornado.web.HTTPError(404)
        self.set_header("Content-Type", "application/json")
        self.set_header("Content-Encoding", "gzip")
        self.write(p.read_bytes())


def twin_domain():
    """Domaine ROS du jumeau en cours, lu dans l'environnement de f1_dynamics_node (F1_DOMAIN pour l'imposer)."""
    if os.environ.get("F1_DOMAIN"):
        return os.environ["F1_DOMAIN"]
    for d in Path("/proc").iterdir():
        try:
            if d.name.isdigit() and (d / "comm").read_text().startswith("f1_dynamics"):
                env = (d / "environ").read_bytes().split(b"\0")
                return next((e.split(b"=")[1].decode() for e in env if e.startswith(b"ROS_DOMAIN_ID=")), "0")
        except OSError:
            continue
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=5180)
    a = ap.parse_args()
    REC.mkdir(exist_ok=True)
    dom = twin_domain()
    if dom is not None:
        os.environ["ROS_DOMAIN_ID"] = dom
    rclpy.init()
    ref = Reference()
    twin, unet = Twin(ref, Predictor()), UNet()
    app = tornado.web.Application([
        (r"/ws", Socket, dict(twin=twin, unet=unet)), (r"/api/reference", Reference_, dict(ref=ref)),
        (r"/api/replay", Replay), (r"/api/carte3d", Cloud, dict(ref=ref, make=cloud_map)),
        (r"/api/monde3d", Cloud, dict(ref=ref, make=world_cloud)),
        (r"/(.*)", Static, dict(path=str(HERE / "web"), default_filename="index.html"))])
    app.listen(a.port, address="127.0.0.1")
    tick = [0]

    def push():
        tick[0] += 1
        f = twin.frame()
        if tick[0] % 10 == 1:
            f = {**f, "cfg": twin.config()}
        if twin.cam_on and tick[0] % 5 == 0:
            v = twin.vision
            on = time.time() - v["wall"] < 2
            f = {**f, "vision": dict(running=unet.running() or on, ms=rnd(v["ms"], 1) if on else None,
                                     acc=rnd(v["acc"], 4) if on else None, share=v["share"] if on else None)}
        if twin.lidar_subs and tick[0] % 5 == 0:
            i, now = twin.scan_info, time.time()
            on = i and now - i["wall"] < 1.5
            f = {**f, "lidar": dict(on=bool(on), n=i["n"] if on else 0, shown=i["shown"] if on else 0,
                                    hz=rnd(1 / i["gap"], 1) if on and i["gap"] else None,
                                    age=rnd(now - i["wall"], 1) if i else None,
                                    icp=twin.icp[1] if twin.icp and now - twin.icp[0] < 1 else None)}
        msg = json.dumps(f, separators=(",", ":"))
        for p in list(Socket.peers):
            try:
                p.write_message(msg)
                sc = twin.scan
                if p.want_lidar and sc and p.sent.get(3) != sc[0]:
                    p.sent[3] = sc[0]
                    p.write_message(bytes([3]) + bytes(7) + sc[1], binary=True)
                if p.want_cam:
                    for k, (w, b) in list(twin.cam.items()):
                        if p.sent.get(k) != w:
                            p.sent[k] = w
                            p.write_message(bytes([k]) + b, binary=True)
            except tornado.websocket.WebSocketClosedError:
                Socket.peers.discard(p)

    def domain_watch():
        # le jumeau a été relancé sur un autre domaine ROS : on se relance dessus
        if time.time() - twin.state_wall > 5:
            d = twin_domain()
            if d is not None and d != os.environ.get("ROS_DOMAIN_ID", "0"):
                unet.set(False)
                os.environ["ROS_DOMAIN_ID"] = d
                os.execv(sys.executable, [sys.executable] + sys.argv)

    tornado.ioloop.PeriodicCallback(push, 50).start()
    tornado.ioloop.PeriodicCallback(domain_watch, 5000).start()
    loop = tornado.ioloop.IOLoop.current()
    for sg in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sg, lambda *_: loop.add_callback_from_signal(loop.stop))
    print(f"Dashboard : http://localhost:{a.port}  (domaine ROS {os.environ.get('ROS_DOMAIN_ID', '0')})", flush=True)
    loop.start()
    unet.set(False)
    twin.alive = False


if __name__ == "__main__":
    main()
