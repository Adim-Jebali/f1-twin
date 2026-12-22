"""Équilibre aérodynamique avant/arrière et répartition de freinage : balayage sur le modèle dynamique complet
(libf1_gym, MPC profil robuste, qui connaît l'équilibre aéro de sa voiture). Score = temps au tour nominal,
à condition de finir aussi 3 tours perturbés (adhérence −5 %, masse +25 kg + vent 5 m/s, appui −5 %).
Sorties : docs/equilibre_freinage.png et .txt."""
import ctypes as C
import sys
from pathlib import Path

import matplotlib
import numpy as np
import yaml

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, str(Path(__file__).parent))
from f1_gym import F1Env, ROOT, vehicle_params  # noqa: E402

env = F1Env(raceline=ROOT / "src/f1_track/data/raceline_mintime_speedfit96.csv",
            params=vehicle_params(ROOT / "src/f1_dynamics/config/f1_monza_speedfit.yaml"))
for f in ("f1g_set_mpc", "f1g_perturb", "f1g_set_setup"):
    getattr(env.lib, f).argtypes = [C.c_void_p, C.POINTER(C.c_double)]
MODE = yaml.safe_load(open(ROOT / "src/f1_control/config/controller_mpc.yaml"))["controller"]["ros__parameters"]["modes"]["mpc_robust"]
PERT = [(1, 1, 1, 1, 0, 0), (0.95, 1, 1, 1, 0, 0), (1, 1.031, 1, 1, 0, 5), (1, 1, 1, 0.95, 0, 0)]


def lap(ab, bb, pert):
    env.lib.f1g_set_setup(env.h, (C.c_double * 2)(ab, bb))
    env.lib.f1g_set_mpc(env.h, (C.c_double * 11)(*MODE))
    env.lib.f1g_perturb(env.h, (C.c_double * 6)(*pert))
    env.reset(s0=0.0)
    while True:
        _, _, done, i = env.step(env.expert())
        if done:
            return None
        if i["lap_time"] > 0:
            return i["lap_time"]


AB = np.round(np.arange(0.36, 0.481, 0.02), 2); BB = np.round(np.arange(0.52, 0.641, 0.02), 2)
T = np.full((len(AB), len(BB)), np.nan); OK = np.zeros_like(T)
for a, ab in enumerate(AB):
    for b, bb in enumerate(BB):
        r = [lap(ab, bb, p) for p in PERT]
        T[a, b] = r[0] if r[0] else np.nan; OK[a, b] = sum(x is not None for x in r)
lines = []
for a, ab in enumerate(AB):
    lines.append(f"aéro avant {ab:.2f} : " + " ".join(f"{bb:.2f}:{T[a, b]:.2f}/{int(OK[a, b])}" for b, bb in enumerate(BB)))
score = np.where(OK == len(PERT), T, np.inf); a, b = np.unravel_index(np.argmin(score), score.shape)
ref_a, ref_b = int(np.argmin(np.abs(AB - 0.42))), int(np.argmin(np.abs(BB - 0.58)))
lines.append(f"référence (0,42 / 0,58) : {T[ref_a, ref_b]:.3f} s, {int(OK[ref_a, ref_b])}/4 tours finis")
lines.append(f"meilleur robuste : aéro avant {AB[a]:.2f}, freinage avant {BB[b]:.2f} -> {T[a, b]:.3f} s "
             f"({T[a, b] - T[ref_a, ref_b]:+.3f} s), 4/4 tours finis")
print("\n".join(lines)); open(ROOT / "docs/equilibre_freinage.txt", "w").write("\n".join(lines) + "\n")
fig, ax = plt.subplots(figsize=(7.5, 5), dpi=110)
im = ax.imshow(np.where(OK == 4, T, np.nan), origin="lower", cmap="viridis_r", aspect="auto",
               extent=[BB[0] - 0.01, BB[-1] + 0.01, AB[0] - 0.01, AB[-1] + 0.01])
for i, ab in enumerate(AB):
    for j, bb in enumerate(BB):
        if OK[i, j] < 4:
            ax.text(bb, ab, f"{int(OK[i, j])}/4", ha="center", va="center", fontsize=7, color="#c8102e")
ax.plot(BB[b], AB[a], "*", c="w", ms=14, mec="k"); ax.plot(0.58, 0.42, "s", mfc="none", mec="w", ms=10)
plt.colorbar(im, label="tour nominal [s] (cases blanches = tours perturbés non finis)")
ax.set_xlabel("répartition de freinage avant"); ax.set_ylabel("équilibre aérodynamique avant")
ax.set_title("Réglage équilibre / freinage (MPC robuste, modèle dynamique)"); fig.tight_layout()
fig.savefig(ROOT / "docs/equilibre_freinage.png")
