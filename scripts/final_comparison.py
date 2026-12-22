"""Comparaison finale jumeau autonome (MPC hybride, libf1_gym = même code que le jumeau) contre VER, Monza 2025 Q.
Tour lancé : la voiture fait un tour de lancement puis on chronomètre le suivant. Sorties : secteurs, vitesses
(V max, V min aux freinages clés), delta-temps cumulé, figure docs/comparaison_ver.png."""
import ctypes as C
import sys
from pathlib import Path

import matplotlib
import numpy as np
import pandas as pd
import yaml

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, str(Path(__file__).parent))
from f1_gym import F1Env, ROOT, vehicle_params  # noqa: E402

REAL = np.array([26.262, 26.483, 26.047])
LINE = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "src/f1_track/data/raceline_mintime_unified96.csv"
PARAMS = sys.argv[2] if len(sys.argv) > 2 else ROOT / "src/f1_dynamics/config/f1_monza_mintime.yaml"

cfg = yaml.safe_load(open(ROOT / "src/f1_control/config/controller_mpc.yaml"))["controller"]["ros__parameters"]["mpc"]
p = [cfg["friction_margin"], cfg["q_ey"], cfg["accel_gain"], cfg["brake_preview"], cfg["stiffness_scale"]] + \
    list(cfg["zone_scale"])
env = F1Env(raceline=LINE, params=vehicle_params(PARAMS))
env.lib.f1g_set_mpc.argtypes = [C.c_void_p, C.POINTER(C.c_double)]
env.lib.f1g_set_mpc(env.h, (C.c_double * 11)(*p))
line = pd.read_csv(LINE)
L = float(line.s.iloc[-1] + (line.s.iloc[1] - line.s.iloc[0]))
env.reset(s0=0.0)
log = []
while True:
    _, _, done, i = env.step(env.expert())
    log.append((i["t"], i["progress"], i["v"], i["ey"]))
    if done or i["progress"] > 2 * L + 10:
        break
log = np.array(log)
k = (log[:, 1] >= L) & (log[:, 1] <= 2 * L)              # 2e tour : lancé
t = log[k, 0] - log[k, 0][0]
s = log[k, 1] - L
v = log[k, 2] * 3.6
tel = pd.read_csv(ROOT / "data/ver_monza_2025_q.csv")
# mise à l'échelle des abscisses : longueur de la ligne du jumeau vs distance télémétrie
sv = tel.s.values * L / tel.s.values[-1]
b = np.interp(np.cumsum(REAL)[:2], tel.t.values, sv)
tb = np.interp(b, s, t)
lap = t[-1]
sect = np.array([tb[0], tb[1] - tb[0], lap - tb[1]])
grid = np.linspace(0, L, 2000)
dt = np.interp(grid, s, t) - np.interp(grid, sv, tel.t.values)
print(f"Tour lancé jumeau : {lap:.3f} s | VER : {REAL.sum():.3f} s | écart {lap - REAL.sum():+.3f} s")
for n in range(3):
    print(f"S{n + 1} : jumeau {sect[n]:.3f} s | VER {REAL[n]:.3f} s | écart {sect[n] - REAL[n]:+.3f} s")
print(f"V max : jumeau {v.max():.0f} km/h | VER {tel.v_kmh.max():.0f} km/h ; |ey| max {np.abs(log[k, 3]).max():.2f} m")
for name, (a0, a1) in {"Rettifilo": (750, 1050), "Lesmo 2": (2300, 2700), "Ascari": (3700, 4200),
                       "Parabolica": (5000, 5400)}.items():
    mt = (s > a0 * L / 5793) & (s < a1 * L / 5793)
    mv = (sv > a0 * L / 5793) & (sv < a1 * L / 5793)
    print(f"V min {name:10s} : jumeau {v[mt].min():.0f} km/h | VER {tel.v_kmh.values[mv].min():.0f} km/h")
fig, ax = plt.subplots(2, 1, figsize=(13, 7), dpi=110, sharex=True, gridspec_kw=dict(height_ratios=[2, 1]))
ax[0].plot(sv, tel.v_kmh, color="#c8102e", lw=1.4, label=f"Verstappen Q3 2025 ({REAL.sum():.3f} s)")
ax[0].plot(s, v, color="#1f4e9c", lw=1.4, label=f"Jumeau autonome, MPC hybride ({lap:.3f} s)")
for x in b:
    ax[0].axvline(x, color="0.6", ls="--", lw=0.8); ax[1].axvline(x, color="0.6", ls="--", lw=0.8)
ax[0].set_ylabel("vitesse [km/h]"); ax[0].legend(loc="lower left"); ax[0].grid(alpha=0.3)
ax[0].set_title("Monza : jumeau numérique autonome face au record de la piste")
ax[1].plot(grid, dt, color="#1f4e9c"); ax[1].axhline(0, color="k", lw=0.6)
ax[1].set_ylabel("Δt jumeau − VER [s]"); ax[1].set_xlabel("distance [m]"); ax[1].grid(alpha=0.3)
plt.tight_layout(); plt.savefig(ROOT / "docs/comparaison_ver.png")
print("->", ROOT / "docs/comparaison_ver.png")
