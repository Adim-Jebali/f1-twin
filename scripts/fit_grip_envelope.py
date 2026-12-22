"""Séparation adhérence / appui : enveloppe g-g sur tout le tour (pas seulement les minima des virages).
Pour chaque tour OpenF1 (VER x2, NOR, LEC), on lisse la trajectoire réelle (x, y), on calcule sa courbure κ et
a_y = v² κ en tout point. L'enveloppe (quantile 95 % par tranche de vitesse) suit, à la limite d'adhérence,
m a_y,max = mu (m g + ½ ρ ClA v²), soit a_y,max = mu g + (mu ρ ClA / 2m) v² : la pente en v² donne mu·ClA,
l'ordonnée à l'origine donne mu. 4 tours, de 70 à 330 km/h → bien mieux conditionné que 6 minima."""
from pathlib import Path

import matplotlib
import numpy as np
import pandas as pd
from scipy.ndimage import gaussian_filter1d

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
m, rho, g = 800.0, 1.2, 9.81
V, A = [], []
for f in ["ver_monza_2025_q.csv", "ver_monza_2025_q_lap2.csv", "nor_monza_2025_q.csv", "lec_monza_2025_q.csv"]:
    t = pd.read_csv(ROOT / "data" / f)
    s = t.s.values; v = t.v_kmh.values / 3.6
    x = gaussian_filter1d(t.x.values, 4); y = gaussian_filter1d(t.y.values, 4)
    dx, dy = np.gradient(x, s), np.gradient(y, s); ddx, ddy = np.gradient(dx, s), np.gradient(dy, s)
    k = np.abs(dx * ddy - dy * ddx) / np.maximum((dx * dx + dy * dy) ** 1.5, 1e-9)
    k = gaussian_filter1d(k, 2)
    V.append(v); A.append(v * v * k)
V, A = np.concatenate(V), np.concatenate(A)
bins = np.arange(18, 95, 6.0)
vb, ab = [], []
for lo in bins:
    sel = (V >= lo) & (V < lo + 6) & (A < 70)
    if sel.sum() > 15:
        vb.append(V[sel].mean()); ab.append(np.quantile(A[sel], 0.95))
vb, ab = np.array(vb), np.array(ab)
# Monza ne sollicite la limite latérale que dans les virages : chicanes (70-130 km/h) et Lesmo/Ascari/Parabolica
# (180-255 km/h). Les tranches 135-170 et > 260 km/h sont des phases de freinage/accélération ou de lignes droites
# courbes (Curva Grande) loin de la limite latérale : exclues de l'ajustement.
lim = ((vb * 3.6 > 70) & (vb * 3.6 < 130)) | ((vb * 3.6 > 180) & (vb * 3.6 < 255))
c1, c0 = np.polyfit(vb[lim] ** 2, ab[lim], 1)
cov_res = []
for drop in np.where(lim)[0]:   # sensibilité : on retire une tranche à la fois
    k2 = lim.copy(); k2[drop] = False
    d1, d0 = np.polyfit(vb[k2] ** 2, ab[k2], 1); cov_res.append((d0 / g, d1 * 2 * m / ((d0 / g) * rho)))
mu = c0 / g; cla = c1 * 2 * m / (mu * rho)
print("tranches :", " ".join(f"{a:.0f}@{b * 3.6:.0f}" for a, b in zip(ab, vb)))
cr = np.array(cov_res)
print(f"sensibilité (une tranche retirée) : mu {cr[:, 0].min():.2f}-{cr[:, 0].max():.2f}, ClA {cr[:, 1].min():.2f}-{cr[:, 1].max():.2f}")
print(f"enveloppe : a_y,max = {c0:.1f} + {c1:.5f} v²  ->  mu = {mu:.2f}, ClA = {cla:.2f}")
plt.figure(figsize=(8, 4.5), dpi=110)
plt.scatter(V * 3.6, A / g, s=3, alpha=0.25, c="0.5", label="4 tours (VER x2, NOR, LEC)")
plt.plot(vb[lim] * 3.6, ab[lim] / g, "o", c="#c8102e", label="enveloppe 95 % (virages à la limite)")
plt.plot(vb[~lim] * 3.6, ab[~lim] / g, "o", mfc="none", c="#c8102e", label="hors limite (exclu)")
vv = np.linspace(15, 95, 100)
plt.plot(vv * 3.6, (c0 + c1 * vv ** 2) / g, c="#1f4e9c", label=f"ajustement mu = {mu:.2f}, ClA = {cla:.2f}")
plt.xlabel("vitesse [km/h]"); plt.ylabel("accélération latérale [g]"); plt.ylim(0, 7); plt.grid(alpha=0.3); plt.legend()
plt.title("Enveloppe d'adhérence latérale mesurée, Monza 2025 Q"); plt.tight_layout()
plt.savefig(ROOT / "docs/enveloppe_adherence.png")
