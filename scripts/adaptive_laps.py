"""MPC adaptatif tour après tour (apprentissage itératif, esprit BayesRace / ILC) : la voiture part du profil
« qualif » (le plus rapide, fragile) sur un véhicule différent du modèle. Après chaque tour, l'échelle de vitesse
de chaque zone est corrigée : −4 % dans la zone d'une sortie (puis nouveau départ), −1 % si |ey| > 2,5 m,
+0,5 % si la zone est propre (|ey| < 1,5 m). Comparé aux profils fixes robuste et sûr sur les mêmes véhicules."""
import ctypes as C
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).parent))
from f1_gym import F1Env, ROOT, vehicle_params  # noqa: E402

LINE = ROOT / "src/f1_track/data/raceline_mintime_speedfit96.csv"
env = F1Env(raceline=LINE, params=vehicle_params(ROOT / "src/f1_dynamics/config/f1_monza_speedfit.yaml"))
for f in ("f1g_set_mpc", "f1g_perturb"):
    getattr(env.lib, f).argtypes = [C.c_void_p, C.POINTER(C.c_double)]
modes = yaml.safe_load(open(ROOT / "src/f1_control/config/controller_mpc.yaml"))["controller"]["ros__parameters"]["modes"]
L = 5763.0
START = sys.argv[1] if len(sys.argv) > 1 else "mpc_qualif"


def lap(p, pert):
    env.lib.f1g_set_mpc(env.h, (C.c_double * 11)(*p)); env.lib.f1g_perturb(env.h, (C.c_double * 6)(*pert))
    env.reset(s0=0.0); ey = np.zeros(6)
    while True:
        _, _, done, i = env.step(env.expert())
        z = min(int(6 * (i["progress"] % L) / L), 5); ey[z] = max(ey[z], abs(i["ey"]))
        if done:
            return None, z, ey
        if i["lap_time"] > 0:
            return i["lap_time"], None, ey


def adapt(pert, n=12, start="mpc_qualif"):
    p = list(modes[start]); hist = []; frozen = set()
    for _ in range(n):
        t, zc, ey = lap(p, pert); hist.append(t)
        for z in range(6):
            if zc is not None and z == zc:
                p[5 + z] *= 0.96; frozen.add(z)
            elif ey[z] > 2.5:
                p[5 + z] *= 0.99
            elif zc is None and ey[z] < 1.5 and z not in frozen:
                p[5 + z] = min(p[5 + z] * 1.005, 1.06)
    return hist


cases = {"nominal": (1, 1, 1, 1, 0, 0), "adhérence −5 %": (0.95, 1, 1, 1, 0, 0),
         "adhérence −10 %": (0.90, 1, 1, 1, 0, 0), "masse +25 kg, vent 5 m/s": (1, 1.031, 1, 1, 0, 5),
         "appui −5 %, adhérence −3 %": (0.97, 1, 1, 0.95, 0, 0)}
for name, pert in cases.items():
    fixed = {m: lap(modes[m], pert)[0] for m in ("mpc_qualif", "mpc_robust", "mpc_safe")}
    h = adapt(pert, start=START)
    first = next((k + 1 for k, t in enumerate(h) if t), None)
    ok = [t for t in h if t]
    fmt = lambda t: f"{t:.2f}" if t else "sortie"  # noqa: E731
    print(f"{name:26s} fixe : qualif {fmt(fixed['mpc_qualif'])} | robuste {fmt(fixed['mpc_robust'])} | "
          f"sûr {fmt(fixed['mpc_safe'])} || adaptatif : 1er tour propre au tour {first}, "
          f"sorties {sum(t is None for t in h)}/12, dernier {fmt(h[-1])}, meilleur {fmt(min(ok) if ok else None)}")
