"""Hybride MPC + apprentissage : recherche de politique (optimisation bayésienne TPE, Optuna) sur les réglages du MPC,
dont une échelle de vitesse par zone de piste, dans libf1_gym (même modèle et même MPC C++ que le jumeau).
Objectif robuste : temps au tour lancé, avec contrôle sur 2 départs perturbés (écart latéral et de cap) ;
pénalité si sortie de piste ou si |ey| > 2,5 m. Écrit le meilleur jeu dans controller_mpc.yaml (section mpc)."""
import argparse
import ctypes as C
import sys
from pathlib import Path

import numpy as np
import optuna
import yaml

sys.path.insert(0, str(Path(__file__).parent))
from f1_gym import F1Env, ROOT, vehicle_params  # noqa: E402

LINE = ROOT / "src/f1_track/data/raceline_mintime_unified96.csv"


PERTURB = [(1, 1, 1, 1, 0, 0)]
ROBUST = [(1, 1, 1, 1, 0, 0), (0.95, 1, 1, 1, 0, 0), (0.90, 1, 1, 1, 0, 0), (0.95, 1.03, 1, 0.95, 4, 3), (1, 1.04, 1, 1, 0, 0), (1, 1, 1, 0.95, 0, 0),
          (1, 1, 1.05, 1, 0, 0), (1, 1, 1, 1, 0, 5), (1, 1, 1, 1, 0, -5), (1, 1, 1, 1, 5, 0), (1, 1, 1, 1, -5, 0)]


def lap(env, p, s0=0.0, ey0=0.0, epsi0=0.0, max_t=110.0, pert=(1, 1, 1, 1, 0, 0)):
    env.lib.f1g_set_mpc(env.h, (C.c_double * 11)(*p))
    env.lib.f1g_perturb(env.h, (C.c_double * 6)(*pert))
    env.reset(s0=s0, ey0=ey0, epsi0=epsi0)
    worst = 0.0
    while True:
        _, _, done, info = env.step(env.expert())
        worst = max(worst, abs(info["ey"]))
        if done or info["lap_time"] > 0 or info["t"] > max_t:
            return (info["lap_time"] if (not done and info["lap_time"] > 0) else None), worst


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=250)
    ap.add_argument("--line", default=str(LINE))
    ap.add_argument("--robust", action="store_true")
    ap.add_argument("--params", default=str(ROOT / "src/f1_dynamics/config/f1_monza_mintime.yaml"))
    a = ap.parse_args()
    env = F1Env(raceline=a.line, params=vehicle_params(a.params))
    env.lib.f1g_set_mpc.argtypes = [C.c_void_p, C.POINTER(C.c_double)]
    env.lib.f1g_perturb.argtypes = [C.c_void_p, C.POINTER(C.c_double)]
    base = [0.9, 6.0, 4.0, 0.2, 0.8] + [1.0] * 6
    t0, w0 = lap(env, base)
    print(f"MPC actuel : tour {t0:.3f} s, |ey| max {w0:.2f} m")

    def objective(tr):
        p = [tr.suggest_float("friction_margin", 0.80 if a.robust else 0.85, 1.0), tr.suggest_float("q_ey", 1.0, 12.0, log=True),
             tr.suggest_float("accel_gain", 1.0, 8.0), tr.suggest_float("brake_preview", 0.1, 0.4),
             tr.suggest_float("stiffness_scale", 0.6, 1.0)] + \
            [tr.suggest_float(f"zone{k}", 0.90 if a.robust else 0.97, 1.04) for k in range(6)]
        if a.robust:   # pire cas sur un ensemble de véhicules perturbés (adhérence, masse, appui, traînée, vent)
            worst_t, fails = 0.0, 0
            for k, pert in enumerate(ROBUST):
                t, w = lap(env, p, pert=pert)
                if t is None or w > 3.0:
                    fails += 1
                else:
                    worst_t = max(worst_t, t)
                if k == 0 and fails:
                    return 300.0
                tr.report(fails, k)
            return 200.0 + 10 * fails if fails else worst_t
        t, w = lap(env, p)
        if t is None or w > 2.5:
            return 200.0 + (w if t is None else 0)
        for s0, ey0, epsi0 in [(1500.0, 0.8, 0.02), (4000.0, -0.8, -0.02)]:  # robustesse
            t2, w2 = lap(env, p, s0, ey0, epsi0)
            if t2 is None or w2 > 3.0:
                return 150.0
        return t

    study = optuna.create_study(sampler=optuna.samplers.TPESampler(seed=0))
    study.enqueue_trial(dict(friction_margin=0.9, q_ey=6.0, accel_gain=4.0, brake_preview=0.2, stiffness_scale=0.8,
                             **{f"zone{k}": 1.0 for k in range(6)}))
    study.enqueue_trial(dict(friction_margin=0.88, q_ey=6.0, accel_gain=4.0, brake_preview=0.25, stiffness_scale=0.7,
                             **{f"zone{k}": 0.96 for k in range(6)}))
    optuna.logging.set_verbosity(optuna.logging.WARNING)
    study.optimize(objective, n_trials=a.trials, show_progress_bar=False)
    b = study.best_params
    print(f"meilleur : tour {study.best_value:.3f} s (contre {t0:.3f} s) ->", {k: round(v, 3) for k, v in b.items()})
    cfg_p = ROOT / "src/f1_control/config/controller_mpc.yaml"
    cfg = yaml.safe_load(open(cfg_p))
    m = cfg["controller"]["ros__parameters"]["mpc"]
    for k in ("friction_margin", "q_ey", "accel_gain", "brake_preview", "stiffness_scale"):
        m[k] = round(b[k], 4)
    m["zone_scale"] = [round(b[f"zone{k}"], 4) for k in range(6)]
    yaml.safe_dump(cfg, open(cfg_p, "w"), sort_keys=False, allow_unicode=True)
    print("->", cfg_p)


if __name__ == "__main__":
    main()
