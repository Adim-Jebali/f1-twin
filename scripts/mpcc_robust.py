"""MPCC sur les conditions variées déjà utilisées pour les autres pilotes (adaptive_laps.py)."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
from mpcc_proto import run  # noqa: E402
cases = {"adhérence −5 %": (0.95, 1, 1, 1, 0, 0), "adhérence −10 %": (0.90, 1, 1, 1, 0, 0),
         "masse +25 kg, vent 5 m/s": (1, 1.031, 1, 1, 0, 5), "appui −5 %, adhérence −3 %": (0.97, 1, 1, 0.95, 0, 0)}
for k, p in cases.items():
    r = run(p, verbose=False)
    print(f"{k:28s} MPCC : {'%.2f s' % r[0] if r[0] else 'sortie à %.0f m' % r[1]}, |ey| max {r[2]:.2f} m", flush=True)
