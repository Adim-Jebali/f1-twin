"""Recalage aéro/adhérence sur la trace de vitesse de VER (Monza 2025 Q), en complément du calibrage par secteurs.
- Minima de vitesse des virages : accélération latérale a_y = v² κ (κ de la ligne du jumeau au même endroit).
  En régime établi : m v² κ = mu m g + mu ½ ρ ClA v², linéaire en v² → régression → (mu, ClA).
- Vitesse maximale : puissance = ½ ρ CdA v³ + roulement → CdA.
Limite : les chicanes sont transitoires et la ligne de VER n'est pas la nôtre ; l'ajustement est empirique."""
from pathlib import Path

import numpy as np
import pandas as pd
import yaml
from scipy.signal import argrelmin

ROOT = Path(__file__).resolve().parents[1]
tel = pd.read_csv(ROOT / "data/ver_monza_2025_q.csv")
line = pd.read_csv(ROOT / "src/f1_track/data/raceline_mintime_unified96.csv")
L = line.s.iloc[-1]
sv = tel.s.values * L / tel.s.values[-1]
v = tel.v_kmh.values / 3.6
m, rho, g = 800.0, 1.2, 9.81
X, Y = [], []
for i in [i for i in argrelmin(tel.v_kmh.values, order=60)[0] if tel.v_kmh.values[i] < 300]:
    w = (line.s > sv[i] - 40) & (line.s < sv[i] + 40)
    k = np.abs(line.kappa[w]).max()
    print(f"s={sv[i]:5.0f}  v={v[i] * 3.6:5.1f} km/h  R={1 / k:4.0f} m  a_y={v[i] ** 2 * k / g:.1f} g")
    X.append(v[i] ** 2); Y.append(m * v[i] ** 2 * k)
b, a = np.polyfit(X, Y, 1)
mu = a / (m * g); cla = b / (mu * 0.5 * rho)
P = yaml.safe_load(open(ROOT / "src/f1_dynamics/config/f1_monza_mintime.yaml"))["f1_dynamics"]["ros__parameters"]
pm = P["powertrain"]["power_max"]
vm = tel.v_kmh.max() / 3.6
cda = 2 * (pm - 0.012 * (m * g + 0.5 * rho * cla * vm ** 2) * vm) / (rho * vm ** 3)
print(f"mu = {mu:.3f}, ClA = {cla:.3f}, CdA = {cda:.3f}  (V max VER {vm * 3.6:.0f} km/h, P {pm / 1e3:.0f} kW)")
