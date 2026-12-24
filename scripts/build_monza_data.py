#!/usr/bin/env python3
"""Jour 1 : télémétrie FastF1 du tour record (Monza 2025, Q, VER) + piste TUM recalée sur le GPS.

Sorties (data/) :
  ver_monza_2025_q.csv : télémétrie du tour (distance, vitesse, throttle, brake, gear, rpm, drs, x, y)
  monza.csv            : s, x, y, w_left, w_right, kappa (pas de 2 m, boucle fermée)
  track_vs_gps.png     : piste superposée au GPS + écart
"""
import pathlib
import numpy as np
import pandas as pd
import fastf1
from scipy.interpolate import splprep, splev
from scipy.spatial import cKDTree
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = pathlib.Path(__file__).resolve().parents[1]
DATA = ROOT / "data"
DS = 2.0           # pas de rééchantillonnage [m]
REF_LENGTH = 5793.0


def load_lap():
    fastf1.Cache.enable_cache(str(ROOT / "cache"))
    ses = fastf1.get_session(2025, "Monza", "Q")
    ses.load(laps=True, telemetry=True, weather=False, messages=False)
    lap = ses.laps.pick_drivers("VER").pick_fastest()
    tel = lap.get_telemetry().add_distance()
    print(f"Tour VER : {lap['LapTime']}")
    cols = ["Distance", "Speed", "Throttle", "Brake", "nGear", "RPM", "DRS", "X", "Y"]
    df = tel[cols].copy()
    df["Brake"] = df["Brake"].astype(float)
    df["X"] /= 10.0  # FastF1 : X/Y en 1/10 m
    df["Y"] /= 10.0
    df["t"] = tel["SessionTime"].dt.total_seconds() - tel["SessionTime"].dt.total_seconds().iloc[0]
    df.columns = ["s", "v_kmh", "throttle", "brake", "gear", "rpm", "drs", "x", "y", "t"]
    df.to_csv(DATA / "ver_monza_2025_q.csv", index=False)
    return df, lap["LapTime"].total_seconds()


def resample_closed(x, y, *extra, ds=DS, smooth=0.0):
    pts = [x, y, *extra]
    tck, u = splprep(pts, s=smooth, per=True)
    # longueur fine
    uu = np.linspace(0, 1, 20000, endpoint=False)
    xx, yy = splev(uu, tck)[:2]
    seg = np.hypot(np.diff(np.r_[xx, xx[0]]), np.diff(np.r_[yy, yy[0]]))
    L = seg.sum()
    sfine = np.r_[0, np.cumsum(seg)[:-1]]
    n = int(round(L / ds))
    s = np.linspace(0, L, n, endpoint=False)
    u_s = np.interp(s, sfine, uu)
    out = splev(u_s, tck)
    d1 = splev(u_s, tck, der=1)
    d2 = splev(u_s, tck, der=2)
    kappa = (d1[0] * d2[1] - d1[1] * d2[0]) / np.power(d1[0] ** 2 + d1[1] ** 2, 1.5)
    return s, L, out, kappa


def fit_rigid(src, dst):
    """Transformation 2D rigide (R, t) minimisant |R src + t - dst| (Kabsch)."""
    ms, md = src.mean(0), dst.mean(0)
    H = (src - ms).T @ (dst - md)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[1] *= -1
        R = Vt.T @ U.T
    return R, md - R @ ms


def register(track_xy, gps_xy, iters=60):
    """ICP point-à-point du tracé TUM vers le GPS FastF1 (après alignement initial par barycentre + recherche d'angle)."""
    best = None
    for ang in np.linspace(0, 2 * np.pi, 72, endpoint=False):
        for flip in (1, -1):
            R0 = np.array([[np.cos(ang), -np.sin(ang)], [np.sin(ang), np.cos(ang)]]) @ np.diag([1, flip])
            P = (track_xy - track_xy.mean(0)) @ R0.T + gps_xy.mean(0)
            tree = cKDTree(gps_xy)
            for _ in range(15):
                d, j = tree.query(P)
                R, t = fit_rigid(P, gps_xy[j])
                P = P @ R.T + t
            err = tree.query(P)[0].mean()
            if best is None or err < best[0]:
                best = (err, P, flip)
    _, P, flip = best
    tree = cKDTree(gps_xy)
    for _ in range(iters):
        d, j = tree.query(P)
        R, t = fit_rigid(P, gps_xy[j])
        P = P @ R.T + t
    return P, flip


def main():
    DATA.mkdir(exist_ok=True)
    tum = np.loadtxt(DATA / "monza_tum.csv", delimiter=",", comments="#")
    try:
        tel, laptime = load_lap()
    except Exception as e:  # FastF1 exige désormais un compte F1 (F1_USERNAME / F1_PASSWORD)
        print(f"FastF1 indisponible ({type(e).__name__}) : piste TUM seule, sans recalage GPS")
        s, L, (x, y, wl_s, wr_s), kappa = resample_closed(tum[:, 0], tum[:, 1], tum[:, 3], tum[:, 2],
                                                          smooth=len(tum) * 0.05)
        pd.DataFrame(dict(s=s, x=x, y=y, w_left=wl_s, w_right=wr_s, kappa=kappa)).to_csv(
            DATA / "monza.csv", index=False, float_format="%.4f")
        print(f"Longueur piste : {L:.1f} m (réf {REF_LENGTH} m, écart {100 * (L - REF_LENGTH) / REF_LENGTH:+.2f} %)")
        return
    gps = tel[["x", "y"]].to_numpy()
    xy, flip = register(tum[:, :2], gps)
    wr, wl = tum[:, 2], tum[:, 3]
    if flip < 0:  # miroir : gauche/droite échangées
        wr, wl = wl, wr

    # sens de parcours identique au GPS
    tree = cKDTree(xy)
    j = tree.query(gps[:: max(1, len(gps) // 50)])[1]
    if np.median(np.diff(j)) < 0:
        xy, wr, wl = xy[::-1], wr[::-1], wl[::-1]
    # départ au point le plus proche de la ligne (premier point GPS)
    k0 = cKDTree(xy).query(gps[0])[1]
    xy, wr, wl = np.roll(xy, -k0, 0), np.roll(wr, -k0), np.roll(wl, -k0)

    s, L, (x, y, wl_s, wr_s), kappa = resample_closed(xy[:, 0], xy[:, 1], wl, wr, smooth=len(xy) * 0.05)
    track = pd.DataFrame(dict(s=s, x=x, y=y, w_left=wl_s, w_right=wr_s, kappa=kappa))
    track.to_csv(DATA / "monza.csv", index=False, float_format="%.4f")

    dev = cKDTree(np.c_[x, y]).query(gps)[0]
    print(f"Longueur piste : {L:.1f} m (réf {REF_LENGTH} m, écart {100 * (L - REF_LENGTH) / REF_LENGTH:+.2f} %)")
    print(f"Écart GPS ↔ ligne centrale : moyen {dev.mean():.2f} m, max {dev.max():.2f} m")
    print(f"Distance GPS du tour : {tel['s'].iloc[-1]:.1f} m, temps {laptime:.3f} s")

    fig, ax = plt.subplots(1, 2, figsize=(14, 6))
    ax[0].plot(x, y, "k-", lw=1, label="Ligne centrale TUM recalée")
    ax[0].scatter(gps[:, 0], gps[:, 1], c=tel["v_kmh"], s=4, cmap="turbo", label="GPS VER (vitesse)")
    ax[0].set_aspect("equal"); ax[0].legend(); ax[0].set_title("Monza : piste vs GPS FastF1")
    ax[1].plot(tel["s"], dev); ax[1].set_xlabel("distance [m]"); ax[1].set_ylabel("écart [m]")
    ax[1].set_title(f"Écart GPS-ligne centrale (moyen {dev.mean():.2f} m)")
    fig.tight_layout(); fig.savefig(DATA / "track_vs_gps.png", dpi=120)


if __name__ == "__main__":
    main()
