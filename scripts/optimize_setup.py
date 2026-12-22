"""Réglage aérodynamique de la voiture pour Monza (choisi avant le tour, fixe pendant le tour comme en F1).
Variable : niveau d'aileron w (−15 % … +30 % d'appui autour du réglage calibré). Compromis appui/traînée borné :
chaque N d'appui ajouté coûte 1/LD_MARG N de traînée (efficacité marginale 1,8, plus faible que l'efficacité
moyenne de la voiture ≈ 2,2 : hypothèse usuelle, les derniers points d'appui coûtent le plus cher).
Évaluation : simulation quasi statique (QSS) sur la ligne optimale, puissance et ERS inclus ; le meilleur réglage
est ensuite à recalculer par OCP + MPC. Sortie : docs/reglage_aileron.png."""
import sys
from pathlib import Path

import matplotlib
import numpy as np
import pandas as pd

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, str(Path(__file__).parent))
from qss_laptime import Car, qss, smooth_curvature  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
LD_MARG = 1.8
line = pd.read_csv(ROOT / "src/f1_track/data/raceline_mintime_speedfit96.csv")
s = line.s.to_numpy(); kap = smooth_curvature(line.kappa.to_numpy(), s[1] - s[0])
base = Car.from_yaml(ROOT / "src/f1_dynamics/config/f1_monza_speedfit.yaml")
ws = np.linspace(-0.15, 0.30, 19); res = []   # borne basse : aileron spécial Monza minimal
for w in ws:
    c = Car(**{**base.__dict__})
    c.cla = base.cla * (1 + w); c.cda = base.cda + (c.cla - base.cla) / LD_MARG
    v, t = qss(c, s, kap)
    res.append((w, c.cla, c.cda, t, v.max() * 3.6))
res = np.array(res); i0 = np.argmin(np.abs(ws)); ib = np.argmin(res[:, 3])
for w, cla, cda, t, vm in res[::3]:
    print(f"aileron {w:+.0%} : ClA {cla:.2f} CdA {cda:.3f} -> QSS {t:.3f} s, V max {vm:.0f} km/h")
print(f"calibré : {res[i0, 3]:.3f} s | optimum : aileron {res[ib, 0]:+.0%} (ClA {res[ib, 1]:.2f}, CdA {res[ib, 2]:.3f}) "
      f"-> {res[ib, 3]:.3f} s ({res[ib, 3] - res[i0, 3]:+.3f} s)")
fig, ax = plt.subplots(figsize=(8, 4.5), dpi=110)
ax.plot(res[:, 0] * 100, res[:, 3], c="#1f4e9c"); ax.plot(res[ib, 0] * 100, res[ib, 3], "o", c="#c8102e", label="optimum")
ax.plot(0, res[i0, 3], "s", c="0.4", label="réglage calibré")
ax.set_xlabel("niveau d'aileron [% d'appui vs calibré]"); ax.set_ylabel("temps au tour QSS [s]"); ax.grid(alpha=.3); ax.legend()
ax.set_title("Monza : compromis appui / traînée (efficacité marginale 1,8)"); fig.tight_layout()
fig.savefig(ROOT / "docs/reglage_aileron.png")
