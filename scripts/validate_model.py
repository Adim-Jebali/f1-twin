"""Validation indépendante du modèle recalé : comparaison avec des tours qui n'ont PAS servi au calage
(VER 2e meilleur tour, NOR, LEC, Monza 2025 Q, OpenF1). Deux tests :
1) le même ajustement a_y(v) + V max, refait sur chaque tour → dispersion de (mu, ClA, CdA) ;
2) la vitesse de la ligne optimale du modèle (OCP) contre chaque tour : écart de V min aux virages, V max, RMSE."""
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.signal import argrelmin

ROOT = Path(__file__).resolve().parents[1]
line = pd.read_csv(ROOT / "src/f1_track/data/raceline_mintime_speedfit96.csv")
L = line.s.iloc[-1]
m, rho, g, pm = 800.0, 1.2, 9.81, 674732.4
CORNERS = {"Rettifilo": 949, "Roggia": 2119, "Lesmo 1": 2517, "Lesmo 2": 2843, "Ascari": 3918, "Parabolica": 5143}


def fit(tel):
    sv = tel.s.values * L / tel.s.values[-1]; v = tel.v_kmh.values / 3.6
    X, Y = [], []
    for i in [i for i in argrelmin(tel.v_kmh.values, order=60)[0] if tel.v_kmh.values[i] < 300]:
        w = (line.s > sv[i] - 40) & (line.s < sv[i] + 40)
        k = np.abs(line.kappa[w]).max(); X.append(v[i] ** 2); Y.append(m * v[i] ** 2 * k)
    b, a = np.polyfit(X, Y, 1); mu = a / (m * g); cla = b / (mu * 0.5 * rho)
    vm = tel.v_kmh.max() / 3.6
    cda = 2 * (pm - 0.012 * (m * g + 0.5 * rho * cla * vm ** 2) * vm) / (rho * vm ** 3)
    return mu, cla, cda


def vmins(s, vk):
    return [vk[(s > c - 120) & (s < c + 120)].min() for c in CORNERS.values()]


rows = []
model_v = line.v.values * 3.6
mm = vmins(line.s.values, model_v)
print(f"{'tour':22s} {'temps':>7s}  {'mu':>5s} {'ClA':>5s} {'CdA':>5s}  Vmax  " + " ".join(f"{k[:9]:>9s}" for k in CORNERS)
      + "  RMSE v")
for name, f, lap in [("VER pole (calage)", "ver_monza_2025_q.csv", 78.792), ("VER 2e tour", "ver_monza_2025_q_lap2.csv", 78.923),
                     ("NOR meilleur tour", "nor_monza_2025_q.csv", 78.869), ("LEC meilleur tour", "lec_monza_2025_q.csv", 79.007)]:
    tel = pd.read_csv(ROOT / "data" / f)
    sv = tel.s.values * L / tel.s.values[-1]
    mu, cla, cda = fit(tel)
    dv = [a - b for a, b in zip(mm, vmins(sv, tel.v_kmh.values))]
    rmse = np.sqrt(np.mean((np.interp(sv, line.s, model_v) - tel.v_kmh.values) ** 2))
    rows.append((name, lap, mu, cla, cda, tel.v_kmh.max(), dv, rmse))
    print(f"{name:22s} {lap:7.3f}  {mu:5.2f} {cla:5.2f} {cda:5.2f}  {tel.v_kmh.max():4.0f}  "
          + " ".join(f"{d:+9.0f}" for d in dv) + f"  {rmse:5.1f}")
print(f"{'modèle (ligne OCP)':22s} {76.677:7.3f}  {2.748:5.2f} {2.673:5.2f} {1.196:5.2f}  {model_v.max():4.0f}  (écarts de V min : modèle − pilote, km/h)")
P = np.array([r[2:5] for r in rows[1:]])
print("dispersion sur les 3 tours indépendants : mu %.2f ± %.2f, ClA %.2f ± %.2f, CdA %.2f ± %.2f" %
      (P[:, 0].mean(), P[:, 0].std(), P[:, 1].mean(), P[:, 1].std(), P[:, 2].mean(), P[:, 2].std()))
with open(ROOT / "docs/validation_independante.md", "w") as fo:
    fo.write("| Tour | Temps [s] | mu | ClA | CdA | V max | " + " | ".join(CORNERS) + " | RMSE v [km/h] |\n")
    fo.write("|" + "---|" * (7 + len(CORNERS)) + "\n")
    for r in rows:
        fo.write(f"| {r[0]} | {r[1]:.3f} | {r[2]:.2f} | {r[3]:.2f} | {r[4]:.2f} | {r[5]:.0f} | "
                 + " | ".join(f"{d:+.0f}" for d in r[6]) + f" | {r[7]:.1f} |\n")
    fo.write("\nÉcarts de V min = vitesse du modèle (ligne optimale) − vitesse du pilote, en km/h.\n")
