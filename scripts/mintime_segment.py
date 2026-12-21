#!/usr/bin/env python3
"""Temps minimal TRANSITOIRE sur un tronçon (par défaut la variante del Rettifilo, s = 600..1250 m).

But : tester l'hypothèse « le QSS surestime la vitesse en chicane car il ignore la dynamique de lacet ».
Modèle : bicyclette dynamique en repère de Frenet (n, xi, vx, vy, r), pneus Pacejka simplifiés,
charges statiques + aéro (répartition balance_front), ellipse de frottement par essieu,
limite de puissance, freinage réparti (brake_bias_front). Commandes : braquage delta, force Fx totale.
Discrétisation : collocation trapézoïdale en abscisse curviligne (pas ds), CasADi + IPOPT.
Paramètres : f1_monza_calibrated.yaml (mêmes valeurs que le jumeau C++).
"""
import argparse
from pathlib import Path

import casadi as ca
import numpy as np
import pandas as pd
import yaml

ROOT = Path(__file__).resolve().parents[1]
G = 9.81


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--s0", type=float, default=600.0)
    ap.add_argument("--s1", type=float, default=1250.0)
    ap.add_argument("--ds", type=float, default=2.0)
    ap.add_argument("--margin", type=float, default=1.2)
    a = ap.parse_args()

    P = yaml.safe_load(open(ROOT / "src/f1_dynamics/config/f1_monza_calibrated.yaml"))["f1_dynamics"]["ros__parameters"]
    veh, aero, pt, ty = P["vehicle"], P["aero"], P["powertrain"], P["tyre"]
    m, Iz, lf, lr = veh["mass"], veh["iz"], veh["lf"], veh["lr"]
    mu, B, C = ty["mu"], ty["B"], ty["C"]
    cla, cda, rho, bal = aero["cla"], aero["cda"], aero["rho"], aero["balance_front"]
    Pmax, bias, bscale = pt["power_max"], pt["brake_bias_front"], pt.get("brake_scale", 1.0)
    tscale = ty.get("traction_scale", 1.0)
    L = lf + lr

    tr = pd.read_csv(ROOT / "data/monza.csv")
    s = np.arange(a.s0, a.s1, a.ds)
    kap = np.interp(s, tr.s, tr.kappa)
    wl = np.interp(s, tr.s, tr.w_left) - a.margin
    wr = np.interp(s, tr.s, tr.w_right) - a.margin
    N = len(s)

    # vitesse d'entrée : vitesse réelle de VER au début du tronçon (télémétrie OpenF1)
    tel = pd.read_csv(ROOT / "data/ver_monza_2025_q.csv")
    v0 = float(np.interp(a.s0, tel.s, tel.v_kmh)) / 3.6

    opti = ca.Opti()
    X = opti.variable(5, N)   # n, xi, vx, vy, r
    U = opti.variable(3, N)   # delta, Fd >= 0 (traction, kN), Fb <= 0 (freinage, kN)
    n, xi, vx, vy, r = X[0, :], X[1, :], X[2, :], X[3, :], X[4, :]
    delta, Fd, Fb = U[0, :], U[1, :], U[2, :]
    Fx = 1e3 * (Fd + Fb)

    def f(x, u, k):
        n_, xi_, vx_, vy_, r_ = x[0], x[1], x[2], x[3], x[4]
        d_, Fd_, Fb_ = u[0], 1e3 * u[1], 1e3 * u[2]
        down = 0.5 * rho * cla * vx_**2
        Fzf = m * G * lr / L + bal * down
        Fzr = m * G * lf / L + (1 - bal) * down
        drag = 0.5 * rho * cda * vx_**2
        af = d_ - ca.atan2(vy_ + lf * r_, vx_)
        ar = -ca.atan2(vy_ - lr * r_, vx_)
        Fyf = mu * Fzf * ca.sin(C * ca.atan(B * af))
        Fyr = mu * Fzr * ca.sin(C * ca.atan(B * ar))
        Fxf = Fb_ * bias
        Fxr = Fd_ + Fb_ * (1 - bias)
        dvx = (Fxr + Fxf * ca.cos(d_) - Fyf * ca.sin(d_) - drag) / m + vy_ * r_
        dvy = (Fyr + Fyf * ca.cos(d_) + Fxf * ca.sin(d_)) / m - vx_ * r_
        dr = (lf * (Fyf * ca.cos(d_) + Fxf * ca.sin(d_)) - lr * Fyr) / Iz
        sdot = (vx_ * ca.cos(xi_) - vy_ * ca.sin(xi_)) / (1 - n_ * kap[k])
        dn = vx_ * ca.sin(xi_) + vy_ * ca.cos(xi_)
        dxi = r_ - kap[k] * sdot
        dt_ds = 1 / sdot
        aux = dict(Fzf=Fzf, Fzr=Fzr, Fyf=Fyf, Fyr=Fyr, Fxf=Fxf, Fxr=Fxr)
        return ca.vertcat(dn, dxi, dvx, dvy, dr) * dt_ds, dt_ds, aux

    T = 0
    for k in range(N):
        fk, dtk, aux = f(X[:, k], U[:, k], k)
        # ellipses de frottement par essieu (traction limitée par traction_scale, freinage par brake_scale)
        opti.subject_to((aux["Fxr"] / (tscale * mu * aux["Fzr"]))**2 + (aux["Fyr"] / (mu * aux["Fzr"]))**2 <= 1)
        opti.subject_to((aux["Fxf"] / (mu * aux["Fzf"]))**2 + (aux["Fyf"] / (mu * aux["Fzf"]))**2 <= 1)
        opti.subject_to(1e3 * Fb[k] >= -bscale * mu * (aux["Fzf"] + aux["Fzr"]))
        opti.subject_to(1e3 * Fd[k] * vx[k] <= Pmax)
        if k < N - 1:
            f1, dt1, _ = f(X[:, k + 1], U[:, k + 1], k + 1)
            opti.subject_to(X[:, k + 1] == X[:, k] + 0.5 * a.ds * (fk + f1))
            T = T + 0.5 * a.ds * (dtk + dt1)
    opti.subject_to(opti.bounded(ca.DM(-wr).T, n, ca.DM(wl).T))
    opti.subject_to(opti.bounded(-0.35, delta, 0.35))
    opti.subject_to(opti.bounded(0, Fd, 30)); opti.subject_to(opti.bounded(-60, Fb, 0))
    opti.subject_to(opti.bounded(10, vx, 100))
    opti.subject_to(vx[0] == v0)
    opti.subject_to(xi[0] == 0); opti.subject_to(vy[0] == 0); opti.subject_to(r[0] == 0); opti.subject_to(n[0] == 0)
    opti.minimize(T + 1e-2 * ca.sumsqr(ca.diff(delta)) + 1e-4 * ca.sumsqr(ca.diff(Fd + Fb)) + 1e-5 * ca.sumsqr(Fd * Fb))

    # initialisation : profil de vitesse réel (VER), braquage cinématique, tout le reste à zéro
    v_init = np.interp(s, tel.s, tel.v_kmh) / 3.6
    opti.set_initial(vx, v_init)
    opti.set_initial(delta, np.clip(L * kap, -0.3, 0.3))
    opti.solver("ipopt", {"print_time": False}, {"max_iter": 5000, "print_level": 0, "tol": 1e-4, "acceptable_tol": 1e-3})
    sol = opti.solve()
    v = sol.value(vx) * 3.6
    v_real = np.interp(s, tel.s, tel.v_kmh)
    i_min = np.argmin(v)
    print(f"Tronçon s = {a.s0:.0f}..{a.s1:.0f} m, entrée {v0 * 3.6:.0f} km/h")
    print(f"Temps transitoire : {sol.value(T):.3f} s")
    print(f"Vitesse mini : transitoire {v.min():.0f} km/h à s = {s[i_min]:.0f} m | VER {v_real.min():.0f} km/h")
    out = ROOT / "data/mintime_segment.csv"
    pd.DataFrame(dict(s=s, v_kmh=v, v_real=v_real, n=sol.value(n), delta=sol.value(delta))).to_csv(out, index=False)
    print(f"-> {out}")


if __name__ == "__main__":
    main()
