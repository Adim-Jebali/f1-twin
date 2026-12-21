#!/usr/bin/env python3
"""Calibration du twin (brique IA n°1) : optimisation bayésienne (Optuna, TPE) des paramètres physiques
(µ, ClA, CdA, puissance) pour que le profil QSS sur la raceline colle à la vitesse réelle de VER (OpenF1).

Coût = RMSE vitesse [km/h] + 2 x |écart de temps au tour| [s] ; bornes physiques sur chaque paramètre.
Sorties : src/f1_dynamics/config/f1_monza_calibrated.yaml, data/calibration.png, data/calibration.json
"""
import argparse
import json
import pathlib

import numpy as np
import optuna
import pandas as pd
import yaml

from qss_laptime import Car, qss

ROOT = pathlib.Path(__file__).resolve().parents[1]
REF_LAP = 78.792

BOUNDS = {  # bornes physiquement plausibles (F1 2025, configuration basse charge Monza)
    "mu": (1.4, 2.8),
    "mu_load_sens": (0.0, 0.35),  # sensibilité à la charge des pneus
    "cla": (2.5, 5.5),
    "cda": (0.8, 1.4),
    "p_ice": (520e3, 640e3),     # moteur thermique ; + MGU-K 120 kW limité à 4 MJ par tour
    "brake_scale": (0.5, 1.0),
    "traction_scale": (0.8, 1.6),
    "j_lat": (30.0, 400.0),      # jerk latéral : transitoire des chicanes
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=400)
    ap.add_argument("--params", default=str(ROOT / "src/f1_dynamics/config/f1_monza.yaml"))
    a = ap.parse_args()

    rl = pd.read_csv(ROOT / "data/raceline.csv")
    tel = pd.read_csv(ROOT / "data/ver_monza_2025_q.csv")
    s, k = rl.s.to_numpy(), rl.kappa.to_numpy()
    L = s[-1] + (s[1] - s[0])
    # Alignement spatial : recalage ICP de la raceline sur les positions GPS OpenF1, puis projection
    # de chaque échantillon sur la raceline -> abscisse s réelle (au lieu de l'intégrale de vitesse).
    from scipy.spatial import cKDTree
    from build_monza_data import register
    gps = tel[["x", "y"]].to_numpy()
    rl_xy, flip = register(rl[["x", "y"]].to_numpy(), gps)
    dist, j = cKDTree(rl_xy).query(gps)
    s_tel = np.unwrap(s[j] * 2 * np.pi / L) * L / (2 * np.pi)
    if s_tel[-1] < s_tel[0]:
        raise RuntimeError("sens de parcours inversé entre raceline et GPS")
    print(f"Recalage GPS : écart moyen {dist.mean():.2f} m, max {dist.max():.2f} m (miroir={flip < 0})")
    s_tel = s_tel - s_tel[0]
    order = np.argsort(s_tel)
    v_real = np.interp(s, s_tel[order], tel.v_kmh.to_numpy()[order], period=L)
    base = Car.from_yaml(a.params)

    def evaluate(p):
        car = Car(**{**base.__dict__, **p})
        v, t = qss(car, s, k)
        rmse = float(np.sqrt(np.mean((v * 3.6 - v_real) ** 2)))
        return rmse, t, v

    def objective(trial):
        p = {n: trial.suggest_float(n, *b) for n, b in BOUNDS.items()}
        rmse, t, _ = evaluate(p)
        trial.set_user_attr("rmse", rmse)
        trial.set_user_attr("laptime", t)
        return rmse + 2.0 * abs(t - REF_LAP)

    rmse0, t0, v0 = evaluate({})
    optuna.logging.set_verbosity(optuna.logging.WARNING)
    study = optuna.create_study(sampler=optuna.samplers.TPESampler(seed=0, multivariate=True))
    study.optimize(objective, n_trials=a.trials)
    best = study.best_params
    rmse, t, v = evaluate(best)
    print(f"Avant : RMSE {rmse0:.1f} km/h, tour {t0:.3f} s")
    print(f"Après : RMSE {rmse:.1f} km/h, tour {t:.3f} s (réel {REF_LAP} s)")
    print("Paramètres :", {k_: round(v_, 4) for k_, v_ in best.items()})

    # points clés : vitesses minimales des freinages principaux et vitesse de pointe
    def minima(vv, n=6):
        idx = [i for i in range(1, len(vv) - 1) if vv[i] <= vv[i - 1] and vv[i] <= vv[i + 1] and vv[i] < 250]
        idx = sorted(idx, key=lambda i: vv[i])[:n]
        return sorted(idx)
    keys = minima(v_real)
    rows = [(f"{s[i]:.0f} m", v_real[i], v[i] * 3.6, 100 * (v[i] * 3.6 - v_real[i]) / v_real[i]) for i in keys]
    rows.append(("v max", v_real.max(), v.max() * 3.6, 100 * (v.max() * 3.6 - v_real.max()) / v_real.max()))
    print("Point clé | réel | twin | écart %")
    for r in rows:
        print(f"{r[0]:>9} | {r[1]:5.0f} | {r[2]:5.0f} | {r[3]:+5.1f}")

    # Temps par secteur : bornes réelles déduites des durées de secteur OpenF1, appliquées au twin
    import urllib.request
    url = "https://api.openf1.org/v1/laps?session_key=9908&driver_number=1&lap_number=17"
    lap = json.load(urllib.request.urlopen(url, timeout=60))[0]
    secs = [lap["duration_sector_1"], lap["duration_sector_2"], lap["duration_sector_3"]]
    t_real = np.interp(s, s_tel[order], tel.t.to_numpy()[order])
    ds_ = np.diff(np.r_[s, L])
    t_twin = np.r_[0.0, np.cumsum(2 * ds_ / (v + np.roll(v, -1)))][:-1]
    b1 = np.interp(secs[0], t_real, s)
    b2 = np.interp(secs[0] + secs[1], t_real, s)
    tw = [np.interp(b1, s, t_twin), np.interp(b2, s, t_twin) - np.interp(b1, s, t_twin)]
    tw.append(t - tw[0] - tw[1])
    print("Secteur | réel | twin | écart")
    for i in range(3):
        print(f"   S{i + 1}   | {secs[i]:6.3f} | {tw[i]:6.3f} | {tw[i] - secs[i]:+.3f} s")
    sector_rows = [dict(sector=i + 1, real=secs[i], twin=tw[i]) for i in range(3)]

    cfg = yaml.safe_load(open(a.params))
    rp = cfg["f1_dynamics"]["ros__parameters"]
    rp["tyre"]["mu"] = round(best["mu"], 4)
    rp["aero"]["cla"] = round(best["cla"], 4)
    rp["aero"]["cda"] = round(best["cda"], 4)
    rp["powertrain"]["power_max"] = round(best["p_ice"] + 120e3, 1)  # C++ : pas encore de limite d'énergie ERS
    rp["powertrain"]["p_ice"] = round(best["p_ice"], 1)
    rp["tyre"]["mu_load_sens"] = round(best["mu_load_sens"], 4)
    rp["tyre"]["j_lat"] = round(best["j_lat"], 1)
    rp["powertrain"]["brake_scale"] = round(best["brake_scale"], 4)
    rp["tyre"]["traction_scale"] = round(best["traction_scale"], 4)
    out = ROOT / "src/f1_dynamics/config/f1_monza_calibrated.yaml"
    with open(out, "w") as f:
        f.write(f"# Calibré par scripts/calibrate.py sur VER Monza 2025 Q (OpenF1) : "
                f"RMSE {rmse:.1f} km/h, tour QSS {t:.3f} s\n")
        yaml.safe_dump(cfg, f, sort_keys=False)
    json.dump(dict(before=dict(rmse=rmse0, laptime=t0), after=dict(rmse=rmse, laptime=t), params=best,
                   key_points=rows, sectors=sector_rows), open(ROOT / "data/calibration.json", "w"), indent=2)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(2, 1, figsize=(14, 8), sharex=True, gridspec_kw=dict(height_ratios=[3, 1]))
    ax[0].plot(s, v_real, "k", lw=1.5, label=f"VER réel ({REF_LAP:.3f} s)")
    ax[0].plot(s, v0 * 3.6, "--", alpha=.6, label=f"twin non calibré ({t0:.2f} s)")
    ax[0].plot(s, v * 3.6, label=f"twin calibré ({t:.2f} s, RMSE {rmse:.1f} km/h)")
    ax[0].set_ylabel("vitesse [km/h]"); ax[0].legend(); ax[0].grid(alpha=.3)
    ax[0].set_title("Monza 2025 Q : vitesse du twin contre le tour record de Verstappen")
    ax[1].plot(s, v * 3.6 - v_real); ax[1].axhline(0, color="k", lw=.5)
    ax[1].set_ylabel("écart [km/h]"); ax[1].set_xlabel("distance [m]"); ax[1].grid(alpha=.3)
    fig.tight_layout(); fig.savefig(ROOT / "data/calibration.png", dpi=110)


if __name__ == "__main__":
    main()
