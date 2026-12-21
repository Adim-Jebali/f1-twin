#!/usr/bin/env python3
"""Simulation quasi statique (QSS) du tour : profil de vitesse limité par l'adhérence (avec appui),
la puissance et la traînée, en passes avant/arrière. Mêmes paramètres que f1_dynamics/config/f1_monza.yaml.

Usage : .venv/bin/python scripts/qss_laptime.py [--csv data/monza.csv] [--telemetry data/ver_monza_2025_q.csv]
Sert de fonction objectif à la calibration Optuna (temps < 50 ms par tour).
"""
import argparse
import pathlib
from dataclasses import dataclass

import numpy as np
import pandas as pd
import yaml

ROOT = pathlib.Path(__file__).resolve().parents[1]
G = 9.81


@dataclass
class Car:
    mass: float = 800.0
    rho: float = 1.20
    cla: float = 3.0
    cda: float = 1.20
    power_max: float = 750e3      # puissance totale si le modèle ERS est désactivé (p_ice = 0)
    p_ice: float = 0.0            # moteur thermique [W] ; > 0 active le modèle ERS
    p_ers: float = 120e3          # MGU-K, plafond réglementaire 120 kW
    e_ers: float = 4.0e6          # énergie MGU-K déployable par tour [J] (4 MJ, règlement 2025)
    mu_load_sens: float = 0.0     # sensibilité à la charge : mu = mu0 (1 - k (Fz/Fz0 - 1))
    j_lat: float = 0.0            # jerk latéral max [m/s^3] ; > 0 : v <= (j / |dkappa/ds|)^(1/3)
                                  # (transitoire de lacet ignoré par le QSS dans les changements d'appui)
    mu: float = 1.7
    c_roll: float = 0.012
    lf: float = 1.98
    lr: float = 1.62
    aero_balance_front: float = 0.42
    brake_scale: float = 1.0      # part de l'adhérence utilisable au freinage
    traction_scale: float = 1.0   # adhérence longitudinale en traction / adhérence latérale

    @classmethod
    def from_yaml(cls, path):
        p = yaml.safe_load(open(path))["f1_dynamics"]["ros__parameters"]
        return cls(mass=p["vehicle"]["mass"], rho=p["aero"]["rho"], cla=p["aero"]["cla"],
                   cda=p["aero"]["cda"], power_max=p["powertrain"]["power_max"], mu=p["tyre"]["mu"],
                   c_roll=p["powertrain"]["c_roll"], lf=p["vehicle"]["lf"], lr=p["vehicle"]["lr"],
                   aero_balance_front=p["aero"]["balance_front"],
                   brake_scale=p["powertrain"].get("brake_scale", 1.0),
                   traction_scale=p["tyre"].get("traction_scale", 1.0))


def smooth_curvature(kappa, ds, window_m=20.0):
    """Lissage circulaire de la courbure (la ligne centrale brute a des pics irréalistes)."""
    n = max(1, int(window_m / ds))
    k = np.ones(n) / n
    pad = np.r_[kappa[-n:], kappa, kappa[:n]]
    return np.convolve(pad, k, mode="same")[n:-n]


def qss(car: Car, s, kappa, v_start=None, return_ers=False):
    ds = np.diff(np.r_[s, s[-1] + (s[1] - s[0])])
    k = np.abs(kappa) + 1e-6
    fz0 = car.mass * G

    def mu_eff(fz):
        # sensibilité à la charge des pneus : l'adhérence spécifique baisse quand l'appui augmente
        return car.mu * np.maximum(1.0 - car.mu_load_sens * (fz / fz0 - 1.0), 0.5)

    def fz_of(v):
        return fz0 + 0.5 * car.rho * car.cla * v * v

    # 1) vitesse limite en virage : m v^2 k = mu(Fz) Fz(v), résolue par dichotomie vectorisée
    lo, hi = np.zeros_like(k), np.full_like(k, 120.0)
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        ok = car.mass * mid * mid * k <= mu_eff(fz_of(mid)) * fz_of(mid)
        lo, hi = np.where(ok, mid, lo), np.where(ok, hi, mid)
    v_lat = lo
    if car.j_lat > 0:
        dk = np.abs(np.gradient(kappa, s))
        v_lat = np.minimum(v_lat, np.cbrt(car.j_lat / np.maximum(dk, 1e-9)))

    def ax_avail(v, kk, sign, power):
        fz = fz_of(v)
        mu = mu_eff(fz)
        ay = v * v * kk
        fx_grip = mu * fz * np.sqrt(max(0.0, 1.0 - (car.mass * ay / (mu * fz)) ** 2))
        drag = 0.5 * car.rho * car.cda * v * v + car.c_roll * fz
        if sign > 0:   # accélération : adhérence arrière + puissance
            fz_r = car.mass * G * car.lf / (car.lf + car.lr) + 0.5 * car.rho * car.cla * v * v * (1 - car.aero_balance_front)
            fx = min(power / max(v, 5.0), car.traction_scale * fx_grip * fz_r / fz)
            return (fx - drag) / car.mass
        return (car.brake_scale * fx_grip + drag) / car.mass  # décélération disponible

    n = len(s)
    v = v_lat.copy()
    ers_on = np.zeros(n, bool)
    # passes avant/arrière, deux tours pour la périodicité ; ERS : déploiement à pleine charge
    # tant que l'énergie du tour n'est pas épuisée (« clipping » en fin de ligne droite sinon)
    for _ in range(2):
        e_used = 0.0
        for i in range(n):
            j = (i + 1) % n
            power = car.power_max
            if car.p_ice > 0:
                ers_on[i] = e_used < car.e_ers
                power = car.p_ice + (car.p_ers if ers_on[i] else 0.0)
            v_new = np.sqrt(max(v[i] ** 2 + 2 * ax_avail(v[i], k[i], +1, power) * ds[i], 0.0))
            if v_new < v[j]:  # accélération limitée : moteur à pleine charge sur ce pas
                if ers_on[i]:
                    e_used += car.p_ers * ds[i] / max(v[i], 1.0)
                v[j] = v_new
        for i in range(n - 1, -1, -1):
            j = (i + 1) % n
            v[i] = min(v[i], np.sqrt(v[j] ** 2 + 2 * ax_avail(v[j], k[j], -1, 0.0) * ds[i]))
    t = np.sum(2 * ds / (v + np.roll(v, -1)))
    if return_ers:
        return v, t, ers_on
    return v, t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default=str(ROOT / "data/monza.csv"))
    ap.add_argument("--params", default=str(ROOT / "src/f1_dynamics/config/f1_monza.yaml"))
    ap.add_argument("--telemetry", default=str(ROOT / "data/ver_monza_2025_q.csv"))
    ap.add_argument("--plot", default=str(ROOT / "data/qss_speed.png"))
    a = ap.parse_args()

    tr = pd.read_csv(a.csv)
    s = tr["s"].to_numpy()
    kap = smooth_curvature(tr["kappa"].to_numpy(), s[1] - s[0])
    car = Car.from_yaml(a.params)
    v, t = qss(car, s, kap)
    print(f"Temps QSS (ligne centrale, non optimisée) : {int(t // 60)}:{t % 60:06.3f}  "
          f"| v max {v.max() * 3.6:.0f} km/h, v min {v.min() * 3.6:.0f} km/h")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(13, 4.5))
    ax.plot(s, v * 3.6, label=f"QSS ligne centrale ({t:.2f} s)")
    tel = pathlib.Path(a.telemetry)
    if tel.exists():
        d = pd.read_csv(tel)
        ax.plot(d["s"], d["v_kmh"], label="VER Q3 2025 (réel)")
        vr = np.interp(s, d["s"], d["v_kmh"])
        print(f"RMSE vitesse vs réel : {np.sqrt(np.mean((vr - v * 3.6) ** 2)):.1f} km/h")
    ax.set_xlabel("distance [m]"); ax.set_ylabel("vitesse [km/h]"); ax.grid(alpha=.3); ax.legend()
    fig.tight_layout(); fig.savefig(a.plot, dpi=120)


if __name__ == "__main__":
    main()
