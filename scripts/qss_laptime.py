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
    power_max: float = 750e3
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


def qss(car: Car, s, kappa, v_start=None):
    ds = np.diff(np.r_[s, s[-1] + (s[1] - s[0])])
    k = np.abs(kappa) + 1e-6
    # 1) vitesse limite en virage : m v^2 k = mu (m g + 0.5 rho ClA v^2)
    den = car.mass * k - car.mu * 0.5 * car.rho * car.cla
    v_lat = np.where(den > 0, np.sqrt(np.maximum(car.mu * car.mass * G / np.maximum(den, 1e-9), 0)), 400.0)
    v_lat = np.minimum(v_lat, 120.0)

    def ax_avail(v, kk, sign):
        fz = car.mass * G + 0.5 * car.rho * car.cla * v * v
        ay = v * v * kk
        fx_grip = car.mu * fz * np.sqrt(max(0.0, 1.0 - (car.mass * ay / (car.mu * fz)) ** 2))
        drag = 0.5 * car.rho * car.cda * v * v + car.c_roll * fz
        if sign > 0:   # accélération : adhérence arrière + puissance
            fz_r = car.mass * G * car.lf / (car.lf + car.lr) + 0.5 * car.rho * car.cla * v * v * (1 - car.aero_balance_front)
            fx = min(car.power_max / max(v, 5.0), car.traction_scale * fx_grip * fz_r / fz)
            return (fx - drag) / car.mass
        return (car.brake_scale * fx_grip + drag) / car.mass  # décélération disponible

    n = len(s)
    v = v_lat.copy()
    # passes avant/arrière, deux tours pour la périodicité
    for _ in range(2):
        for i in range(n):
            j = (i + 1) % n
            v[j] = min(v[j], np.sqrt(max(v[i] ** 2 + 2 * ax_avail(v[i], k[i], +1) * ds[i], 0.0)))
        for i in range(n - 1, -1, -1):
            j = (i + 1) % n
            v[i] = min(v[i], np.sqrt(v[j] ** 2 + 2 * ax_avail(v[j], k[j], -1) * ds[i]))
    t = np.sum(2 * ds / (v + np.roll(v, -1)))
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
