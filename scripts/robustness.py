"""Robustesse du MPC hybride (protocole inspiré de Learn-to-Race) : le véhicule simulé est perturbé
(adhérence, masse, appui, traînée, vent), le MPC garde son modèle nominal. Métriques par tour :
temps, % du tour complété, infractions (|ey| > 3 m), sortie (|ey| > 6 m), |ey| max, jerk longitudinal RMS.
Sorties : docs/robustesse.md (tableau) et docs/robustesse.png."""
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

import os  # noqa: E402
LINE = Path(os.environ.get("LINE", ROOT / "src/f1_track/data/raceline_mintime_speedfit96.csv"))
PARAMS = Path(os.environ.get("PARAMS", ROOT / "src/f1_dynamics/config/f1_monza_speedfit.yaml"))
SEED = int(os.environ.get("SEED", 0))
cfg = yaml.safe_load(open(ROOT / "src/f1_control/config/controller_mpc.yaml"))["controller"]["ros__parameters"]["mpc"]
MPC = [cfg["friction_margin"], cfg["q_ey"], cfg["accel_gain"], cfg["brake_preview"], cfg["stiffness_scale"]] + \
    list(cfg["zone_scale"])
env = F1Env(raceline=LINE, params=vehicle_params(PARAMS))
env.lib.f1g_set_mpc.argtypes = [C.c_void_p, C.POINTER(C.c_double)]
env.lib.f1g_perturb.argtypes = [C.c_void_p, C.POINTER(C.c_double)]
env.lib.f1g_set_slip.argtypes = [C.c_void_p, C.POINTER(C.c_double)]
SLIP = [float(x) for x in __import__("os").environ.get("SLIP", "0,4,0.02,0.85").split(",")]
DT = 0.01


def run(mu=1.0, mass=1.0, cda=1.0, cla=1.0, wx=0.0, wy=0.0):
    env.lib.f1g_set_mpc(env.h, (C.c_double * 11)(*MPC))
    env.lib.f1g_set_slip(env.h, (C.c_double * 4)(*SLIP))
    env.lib.f1g_perturb(env.h, (C.c_double * 6)(mu, mass, cda, cla, wx, wy))
    env.reset(s0=0.0)
    v, ey, infr, inside = [], [], 0, True
    while True:
        _, _, done, i = env.step(env.expert())
        v.append(i["v"]); ey.append(abs(i["ey"]))
        if abs(i["ey"]) > 3.0 and inside:
            infr += 1
        inside = abs(i["ey"]) <= 3.0
        if done or i["lap_time"] > 0 or i["t"] > 120:
            break
    a = np.diff(v) / DT
    jerk = np.sqrt(np.mean((np.diff(a) / DT) ** 2)) if len(a) > 2 else np.nan
    L = env.lib.f1g_length(env.h) if hasattr(env.lib, "f1g_length") else None
    return dict(lap=i["lap_time"] if i["lap_time"] > 0 else np.nan, done=bool(done),
                pct=100.0 if i["lap_time"] > 0 else 100.0 * i["progress"] / 5793.0,
                infr=infr, eymax=max(ey), jerk=jerk)


cases = [("Nominal", {}),
         ("Adhérence −5 %", dict(mu=0.95)), ("Adhérence −10 %", dict(mu=0.90)), ("Adhérence +5 %", dict(mu=1.05)),
         ("Masse +25 kg (essence)", dict(mass=1.031)), ("Appui −5 %", dict(cla=0.95)), ("Traînée +5 %", dict(cda=1.05)),
         ("Vent 5 m/s du nord", dict(wy=-5.0)), ("Vent 5 m/s du sud", dict(wy=5.0)),
         ("Vent 5 m/s de l'est", dict(wx=-5.0)), ("Vent 5 m/s de l'ouest", dict(wx=5.0))]
rows = []
for name, kw in cases:
    r = run(**kw); rows.append((name, r))
    print(f"{name:24s} tour {r['lap']:7.3f} s | {r['pct']:5.1f} % | infractions {r['infr']} | sortie {r['done']} | "
          f"|ey| max {r['eymax']:.2f} m | jerk {r['jerk']:.0f} m/s³")
rng = np.random.default_rng(SEED)
mc = []
for k in range(40):
    kw = dict(mu=rng.uniform(0.92, 1.03), mass=rng.uniform(1.0, 1.04), cla=rng.uniform(0.95, 1.05),
              cda=rng.uniform(0.97, 1.05))
    w = rng.uniform(0, 6); th = rng.uniform(0, 2 * np.pi); kw.update(wx=w * np.cos(th), wy=w * np.sin(th))
    mc.append((kw, run(**kw)))
laps = np.array([r["lap"] for _, r in mc]); ok = np.isfinite(laps) & np.array([not r["done"] for _, r in mc])
print(f"Monte-Carlo 40 tirages : {ok.sum()}/40 tours complets, temps médian {np.nanmedian(laps[ok]):.3f} s, "
      f"p5-p95 {np.nanpercentile(laps[ok], 5):.3f}-{np.nanpercentile(laps[ok], 95):.3f} s, "
      f"infractions totales {sum(r['infr'] for _, r in mc)}")
with open(ROOT / "docs/robustesse.md", "w") as f:
    f.write("| Cas | Tour [s] | % complété | Infractions (>3 m) | Sortie | max ey [m] | jerk RMS [m/s³] |\n|---|---|---|---|---|---|---|\n")
    for name, r in rows:
        f.write(f"| {name} | {r['lap']:.3f} | {r['pct']:.0f} | {r['infr']} | {'oui' if r['done'] else 'non'} | "
                f"{r['eymax']:.2f} | {r['jerk']:.0f} |\n")
    f.write(f"\nMonte-Carlo (40 tirages : mu 0,92-1,03, masse +0-4 %, ClA ±5 %, CdA −3/+5 %, vent 0-6 m/s toutes directions) : "
            f"{ok.sum()}/40 tours complets, médiane {np.nanmedian(laps[ok]):.3f} s, "
            f"p5-p95 {np.nanpercentile(laps[ok], 5):.3f}-{np.nanpercentile(laps[ok], 95):.3f} s.\n")
mus = np.array([kw["mu"] for kw, _ in mc])
plt.figure(figsize=(8, 4.5), dpi=110)
plt.scatter(mus[ok], laps[ok], c="#1f4e9c", label="tour complet")
plt.scatter(mus[~ok], np.full((~ok).sum(), np.nanmax(laps) + 0.5), marker="x", c="#c8102e", label="sortie / incomplet")
plt.axhline(78.792, color="#c8102e", ls="--", lw=1, label="VER 78,792 s")
plt.xlabel("échelle d'adhérence réelle / modèle du MPC"); plt.ylabel("temps au tour [s]")
plt.title("Robustesse du MPC hybride (Monte-Carlo, 40 tirages)"); plt.legend(); plt.grid(alpha=0.3); plt.tight_layout()
plt.savefig(ROOT / "docs/robustesse.png")
