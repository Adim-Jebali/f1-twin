#!/usr/bin/env python3
"""Raceline à courbure minimale (formulation QP itérative de Heilmeier et al., TUM 2019).

La trajectoire est paramétrée par un décalage latéral alpha_i le long de la normale de la ligne centrale :
    p_i = c_i + alpha_i * n_i,   -w_right_i + m <= alpha_i <= w_left_i - m
On minimise sum(kappa_i^2) avec la courbure linéarisée autour de la solution courante
(kappa ≈ (x' y'' - y' x'') / |p'|^3 par différences finies périodiques), en itérant.
Ensuite : profil de vitesse QSS et temps théorique.

Sortie : data/raceline.csv (s, x, y, psi, kappa, v, ax) + data/raceline.png
"""
import argparse
import pathlib

import numpy as np
import pandas as pd
import scipy.sparse as sp
from scipy.optimize import minimize
from scipy.signal import savgol_filter

from qss_laptime import Car, qss

ROOT = pathlib.Path(__file__).resolve().parents[1]


def periodic_diff_mats(n, ds):
    """Opérateurs de dérivée 1re et 2e centrés, périodiques."""
    e = np.ones(n)
    D1 = sp.diags([-e, e], [-1, 1], shape=(n, n)).tolil()
    D1[0, n - 1] = -1; D1[n - 1, 0] = 1
    D2 = sp.diags([e, -2 * e, e], [-1, 0, 1], shape=(n, n)).tolil()
    D2[0, n - 1] = 1; D2[n - 1, 0] = 1
    return (D1.tocsr() / (2 * ds)), (D2.tocsr() / ds ** 2)


def resample(x, y, ds):
    seg = np.hypot(np.diff(np.r_[x, x[0]]), np.diff(np.r_[y, y[0]]))
    s = np.r_[0, np.cumsum(seg)]
    L = s[-1]
    s_new = np.arange(0, L, ds)
    xc, yc = np.r_[x, x[0]], np.r_[y, y[0]]
    return np.interp(s_new, s, xc), np.interp(s_new, s, yc), s_new, L


def curvature(x, y, ds):
    D1, D2 = periodic_diff_mats(len(x), ds)
    dx, dy, ddx, ddy = D1 @ x, D1 @ y, D2 @ x, D2 @ y
    return (dx * ddy - dy * ddx) / np.power(dx * dx + dy * dy, 1.5)


def min_curvature(cx, cy, wl, wr, ds, margin, iters=4):
    n = len(cx)
    D1, D2 = periodic_diff_mats(n, ds)
    # normale gauche de la ligne centrale
    tx, ty = D1 @ cx, D1 @ cy
    tn = np.hypot(tx, ty)
    nx, ny = -ty / tn, tx / tn
    lo, hi = -(wr - margin), (wl - margin)
    alpha = np.zeros(n)
    for it in range(iters):
        px, py = cx + alpha * nx, cy + alpha * ny
        dx, dy = D1 @ px, D1 @ py
        den = np.power(dx * dx + dy * dy, 1.5)
        # kappa ≈ (dx * D2 p_y - dy * D2 p_x) / den, linéaire en alpha à dx, dy fixés
        A = sp.diags(dx / den) @ D2 @ sp.diags(ny) - sp.diags(dy / den) @ D2 @ sp.diags(nx)
        b = (dx * (D2 @ cy) - dy * (D2 @ cx)) / den
        H = (A.T @ A).tocsr()
        g = A.T @ b

        def f(a):
            return 0.5 * a @ (H @ a) + g @ a, H @ a + g

        res = minimize(f, alpha, jac=True, method="L-BFGS-B",
                       bounds=list(zip(lo, hi)), options=dict(maxiter=5000))
        alpha = res.x
        k = curvature(cx + alpha * nx, cy + alpha * ny, ds)
        print(f"  itération {it + 1} : sum(kappa^2) = {np.sum(k ** 2):.4e}, |kappa| max = {np.abs(k).max():.4f}")
    return cx + alpha * nx, cy + alpha * ny, alpha


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--track", default=str(ROOT / "data/monza.csv"))
    ap.add_argument("--params", default=str(ROOT / "src/f1_dynamics/config/f1_monza.yaml"))
    ap.add_argument("--ds", type=float, default=3.0)
    ap.add_argument("--margin", type=float, default=1.2, help="demi-largeur voiture + sécurité [m]")
    ap.add_argument("--smooth", type=int, default=9, help="fenêtre savgol de la ligne centrale (0 = aucun lissage)")
    ap.add_argument("--chicane_margin", type=float, default=0.0,
                    help="marge supplémentaire dans les virages serrés (saucisses/vibreurs hauts des chicanes) [m]")
    a = ap.parse_args()

    tr = pd.read_csv(a.track)
    cx, cy, _, L = resample(tr.x.to_numpy(), tr.y.to_numpy(), a.ds)
    ds = L / len(cx)
    s_old = tr.s.to_numpy()
    wl = np.interp(np.arange(len(cx)) * ds, s_old, tr.w_left)
    wr = np.interp(np.arange(len(cx)) * ds, s_old, tr.w_right)
    # léger lissage de la ligne centrale (bruit de mesure TUM)
    if a.smooth >= 5:
        cx = savgol_filter(cx, a.smooth, 3, mode="wrap"); cy = savgol_filter(cy, a.smooth, 3, mode="wrap")

    # Marge variable : dans les chicanes (|kappa| > 1/80 m sur la ligne centrale), les saucisses interdisent
    # d'utiliser toute la largeur ; la ligne min-courbure « ouvre » sinon trop la chicane.
    dx, dy = np.gradient(cx), np.gradient(cy)
    k_c = np.abs(dx * np.gradient(dy) - dy * np.gradient(dx)) / np.maximum((dx**2 + dy**2) ** 1.5, 1e-9)
    tight = np.convolve(np.r_[k_c[-10:], k_c, k_c[:10]] > 1 / 80, np.ones(21), "same")[10:-10] > 0
    margin = a.margin + a.chicane_margin * tight
    print(f"Optimisation courbure minimale : marge {a.margin} m (+{a.chicane_margin} m sur {tight.mean() * 100:.0f} % du tour)")
    rx, ry, alpha = min_curvature(cx, cy, wl, wr, ds, margin)
    rx, ry, s, Lr = resample(rx, ry, a.ds)
    dsr = Lr / len(rx)
    k = curvature(rx, ry, dsr)
    k = savgol_filter(k, 7, 2, mode="wrap")
    psi = np.unwrap(np.arctan2(np.gradient(ry), np.gradient(rx)))

    car = Car.from_yaml(a.params)
    v, t = qss(car, s, k)
    v_c, t_c = qss(car, np.arange(len(cx)) * ds, curvature(cx, cy, ds))
    ax = np.gradient(v, s) * v
    pd.DataFrame(dict(s=s, x=rx, y=ry, psi=psi, kappa=k, v=v, ax=ax)).to_csv(
        ROOT / "data/raceline.csv", index=False, float_format="%.4f")
    print(f"Longueur raceline {Lr:.1f} m (ligne centrale {L:.1f} m)")
    print(f"Temps QSS : raceline {int(t // 60)}:{t % 60:06.3f} | ligne centrale {int(t_c // 60)}:{t_c % 60:06.3f}")
    print(f"v max {v.max() * 3.6:.0f} km/h, v min {v.min() * 3.6:.0f} km/h, |alpha| max {np.abs(alpha).max():.2f} m")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, 2, figsize=(15, 6), gridspec_kw=dict(width_ratios=[1, 1.4]))
    D1, _ = periodic_diff_mats(len(cx), ds)
    tx, ty = D1 @ cx, D1 @ cy; tn = np.hypot(tx, ty); nx, ny = -ty / tn, tx / tn
    axs[0].plot(cx + wl * nx, cy + wl * ny, "k", lw=.6); axs[0].plot(cx - wr * nx, cy - wr * ny, "k", lw=.6)
    sc = axs[0].scatter(rx, ry, c=v * 3.6, s=2, cmap="turbo"); fig.colorbar(sc, ax=axs[0], label="km/h")
    axs[0].set_aspect("equal"); axs[0].set_title("Raceline courbure minimale")
    axs[1].plot(np.arange(len(cx)) * ds, v_c * 3.6, label=f"ligne centrale ({t_c:.2f} s)")
    axs[1].plot(s, v * 3.6, label=f"raceline ({t:.2f} s)")
    axs[1].set_xlabel("s [m]"); axs[1].set_ylabel("v [km/h]"); axs[1].grid(alpha=.3); axs[1].legend()
    fig.tight_layout(); fig.savefig(ROOT / "data/raceline.png", dpi=110)


if __name__ == "__main__":
    main()
