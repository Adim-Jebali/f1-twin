#!/usr/bin/env python3
"""Télémétrie du tour de pole de Verstappen (Monza 2025, Q, 1:18.792) via l'API publique OpenF1 (sans compte).

OpenF1 : car_data ~3,7 Hz (vitesse, régime, rapport, throttle, brake, drs) et location ~3,7 Hz (x, y, z en 1/10 m).
Sortie : data/ver_monza_2025_q.csv (s, v_kmh, throttle, brake, gear, rpm, drs, x, y, t), même format que FastF1.
"""
import json
import os
import pathlib
import urllib.request
from datetime import datetime, timedelta

import numpy as np
import pandas as pd

ROOT = pathlib.Path(__file__).resolve().parents[1]
API = "https://api.openf1.org/v1"
SESSION_KEY = 9908   # Monza 2025, qualifications
DRIVER = int(os.environ.get("DRIVER", 1))   # 1 Verstappen, 4 Norris, 81 Piastri, 16 Leclerc
RANK = int(os.environ.get("RANK", 0))       # 0 = meilleur tour, 1 = 2e meilleur…
OUT = os.environ.get("OUT", "data/ver_monza_2025_q.csv")


def get(endpoint, **q):
    url = f"{API}/{endpoint}?" + "&".join(f"{k}={v}" for k, v in q.items())
    with urllib.request.urlopen(url, timeout=60) as r:
        return pd.DataFrame(json.load(r))


def main():
    laps = get("laps", session_key=SESSION_KEY, driver_number=DRIVER)
    laps = laps.dropna(subset=["lap_duration"])
    best = laps.sort_values("lap_duration").iloc[RANK]
    t0 = datetime.fromisoformat(best.date_start)
    t1 = t0 + timedelta(seconds=float(best.lap_duration))
    print(f"Pilote {DRIVER}, rang {RANK} : tour {best.lap_number}, {best.lap_duration:.3f} s, départ {t0}")

    rng = dict(session_key=SESSION_KEY, driver_number=DRIVER)
    # marge de 2 s de chaque côté pour l'interpolation
    a = (t0 - timedelta(seconds=2)).isoformat().replace("+00:00", "")
    b = (t1 + timedelta(seconds=2)).isoformat().replace("+00:00", "")
    car = get("car_data", **rng, **{"date>": a, "date<": b})
    loc = get("location", **rng, **{"date>": a, "date<": b})
    for df in (car, loc):
        df["t"] = (pd.to_datetime(df.date, format="ISO8601").dt.tz_localize(None)
                   - pd.Timestamp(t0).tz_localize(None)).dt.total_seconds()
        df.sort_values("t", inplace=True)

    t = np.arange(0.0, float(best.lap_duration), 0.05)
    out = pd.DataFrame({"t": t})
    for col, name in [("speed", "v_kmh"), ("throttle", "throttle"), ("brake", "brake"),
                      ("n_gear", "gear"), ("rpm", "rpm"), ("drs", "drs")]:
        out[name] = np.interp(t, car.t, car[col].astype(float))
    out["x"] = np.interp(t, loc.t, loc.x.astype(float)) / 10.0
    out["y"] = np.interp(t, loc.t, loc.y.astype(float)) / 10.0
    # distance : intégrale de la vitesse (plus fiable que les positions à 3,7 Hz)
    v = out.v_kmh.to_numpy() / 3.6
    out["s"] = np.r_[0.0, np.cumsum(0.5 * (v[1:] + v[:-1]) * np.diff(t))]
    out = out[["s", "v_kmh", "throttle", "brake", "gear", "rpm", "drs", "x", "y", "t"]]
    out.to_csv(ROOT / OUT, index=False, float_format="%.3f")
    print(f"{len(car)} échantillons car_data, {len(loc)} location ; distance intégrée {out.s.iloc[-1]:.0f} m ; "
          f"v max {out.v_kmh.max():.0f} km/h, v min {out.v_kmh.min():.0f} km/h")


if __name__ == "__main__":
    main()
