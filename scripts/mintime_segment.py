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
    ap.add_argument("--full", action="store_true", help="tour complet périodique ; exporte data/raceline_mintime.csv")
    ap.add_argument("--legacy_model", action="store_true",
                    help="ancien modèle OCP (sans transfert de charge ni réduction latérale par Fx) ; par défaut, "
                         "équations identiques à f1_dynamics/vehicle_model.cpp")
    ap.add_argument("--params", default=str(ROOT / "src/f1_dynamics/config/f1_monza_calibrated.yaml"))
    ap.add_argument("--homotopy", default="",
                    help="YAML cible : résout d'abord avec --params, puis repart à chaud vers ces paramètres (NLP non convexe)")
    ap.add_argument("--calib", type=int, default=0,
                    help="N évaluations Nelder-Mead de (mu, ClA, brake_scale) contre les secteurs de VER (avec --full)")
    a = ap.parse_args()

    P = yaml.safe_load(open(a.params))["f1_dynamics"]["ros__parameters"]
    veh, aero, pt, ty = P["vehicle"], P["aero"], P["powertrain"], P["tyre"]
    m, Iz, lf, lr = veh["mass"], veh["iz"], veh["lf"], veh["lr"]
    mu, B, C = ty["mu"], ty["B"], ty["C"]
    cla, cda, rho, bal = aero["cla"], aero["cda"], aero["rho"], aero["balance_front"]
    Pmax, bias, bscale = pt["power_max"], pt["brake_bias_front"], pt.get("brake_scale", 1.0)
    tscale = ty.get("traction_scale", 1.0)
    E, h_cg, c_roll = ty.get("E", 0.0), veh.get("h_cg", 0.0), pt.get("c_roll", 0.0)
    L = lf + lr

    tr = pd.read_csv(ROOT / "data/monza.csv")
    if a.full:
        a.s0, a.s1 = 0.0, float(tr.s.iloc[-1] + (tr.s.iloc[1] - tr.s.iloc[0]))
    s = np.arange(a.s0, a.s1, a.ds)
    kap = np.interp(s, tr.s, tr.kappa)
    wl = np.interp(s, tr.s, tr.w_left) - a.margin
    wr = np.interp(s, tr.s, tr.w_right) - a.margin
    N = len(s)

    # vitesse d'entrée : vitesse réelle de VER au début du tronçon (télémétrie OpenF1)
    tel = pd.read_csv(ROOT / "data/ver_monza_2025_q.csv")
    v0 = float(np.interp(a.s0, tel.s, tel.v_kmh)) / 3.6

    opti = ca.Opti()
    p0 = np.array([mu, cla, bscale])
    par = opti.parameter(3)        # paramètres calibrés : le NLP est construit une seule fois
    opti.set_value(par, p0)
    mu, cla, bscale = par[0], par[1], par[2]
    X = opti.variable(5, N)   # n, xi, vx, vy, r
    U = opti.variable(3, N)   # delta, Fd >= 0 (traction, kN), Fb <= 0 (freinage, kN)
    n, xi, vx, vy, r = X[0, :], X[1, :], X[2, :], X[3, :], X[4, :]
    delta, Fd, Fb = U[0, :], U[1, :], U[2, :]
    Fx = 1e3 * (Fd + Fb)

    def f(x, u, k):
        n_, xi_, vx_, vy_, r_ = x[0], x[1], x[2], x[3], x[4]
        d_, Fd_, Fb_ = u[0], 1e3 * u[1], 1e3 * u[2]
        Fxf = Fb_ * bias
        Fxr = Fd_ + Fb_ * (1 - bias)
        af = d_ - ca.atan2(vy_ + lf * r_, vx_)
        ar = -ca.atan2(vy_ - lr * r_, vx_)
        if a.legacy_model:
            down = 0.5 * rho * cla * vx_**2
            Fzf = m * G * lr / L + bal * down
            Fzr = m * G * lf / L + (1 - bal) * down
            drag = 0.5 * rho * cda * vx_**2
            roll = 0
            Fyf = mu * Fzf * ca.sin(C * ca.atan(B * af))
            Fyr = mu * Fzr * ca.sin(C * ca.atan(B * ar))
        else:
            # Mêmes équations que vehicle_model.cpp : aéro sur |v|², transfert de charge longitudinal (h_cg),
            # Pacejka avec E, capacité latérale réduite par la force longitudinale (ellipse), roulement.
            v2 = vx_**2 + vy_**2
            down = 0.5 * rho * cla * v2
            drag = 0.5 * rho * cda * v2
            dfz = m * ((Fxf + Fxr - drag) / m) * h_cg / L
            Fzf = m * G * lr / L + bal * down - dfz
            Fzr = m * G * lf / L + (1 - bal) * down + dfz
            roll = c_roll * (m * G + down)

            def pac(al):
                ba = B * al
                return ca.sin(C * ca.atan(ba - E * (ba - ca.atan(ba))))

            def cap(fx, fz):
                kk = fx / (tscale * mu * fz)
                return mu * fz * ca.sqrt(ca.fmax(1 - kk**2, 1e-4))
            Fyf = cap(Fxf, Fzf) * pac(af)
            Fyr = cap(Fxr, Fzr) * pac(ar)
        dvx = (Fxr + Fxf * ca.cos(d_) - Fyf * ca.sin(d_) - drag - roll) / m + vy_ * r_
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
        if a.legacy_model:
            opti.subject_to((aux["Fxr"] / (tscale * mu * aux["Fzr"]))**2 + (aux["Fyr"] / (mu * aux["Fzr"]))**2 <= 1)
            opti.subject_to((aux["Fxf"] / (mu * aux["Fzf"]))**2 + (aux["Fyf"] / (mu * aux["Fzf"]))**2 <= 1)
        else:  # l'ellipse est dans le modèle (capacité latérale) ; bornes de vehicle_model.cpp sur Fx
            opti.subject_to((aux["Fxr"] / (tscale * mu * aux["Fzr"]))**2 <= 0.98)
            opti.subject_to((aux["Fxf"] / (mu * aux["Fzf"]))**2 <= 0.98)
        opti.subject_to(1e3 * Fb[k] >= -bscale * mu * (aux["Fzf"] + aux["Fzr"]))
        opti.subject_to(1e3 * Fd[k] * vx[k] <= Pmax)
        if k < N - 1 or a.full:
            k1 = (k + 1) % N  # tour complet : la dernière maille referme la boucle (périodicité)
            f1, dt1, _ = f(X[:, k1], U[:, k1], k1)
            h = a.ds if k < N - 1 else (a.s1 - s[-1])
            opti.subject_to(X[:, k1] == X[:, k] + 0.5 * h * (fk + f1))
            T = T + 0.5 * h * (dtk + dt1)
    opti.subject_to(opti.bounded(ca.DM(-wr).T, n, ca.DM(wl).T))
    opti.subject_to(opti.bounded(-0.35, delta, 0.35))
    opti.subject_to(opti.bounded(0, Fd, 30)); opti.subject_to(opti.bounded(-60, Fb, 0))
    opti.subject_to(opti.bounded(10, vx, 100))
    if not a.full:
        opti.subject_to(vx[0] == v0)
        opti.subject_to(xi[0] == 0); opti.subject_to(vy[0] == 0); opti.subject_to(r[0] == 0); opti.subject_to(n[0] == 0)
    opti.minimize(T + 1e-2 * ca.sumsqr(ca.diff(delta)) + 1e-4 * ca.sumsqr(ca.diff(Fd + Fb)) + 1e-5 * ca.sumsqr(Fd * Fb))

    # initialisation : profil de vitesse réel (VER), braquage cinématique, tout le reste à zéro
    v_init = np.interp(s, tel.s, tel.v_kmh) / 3.6
    opti.set_initial(vx, v_init)
    opti.set_initial(delta, np.clip(L * kap, -0.3, 0.3))
    opti.set_initial(r, v_init * kap)   # lacet cohérent avec la courbure
    opti.set_initial(Fd, 5.0)
    opti.solver("ipopt", {"print_time": False}, {"max_iter": 3000, "print_level": 0, "tol": 1e-4, "acceptable_tol": 1e-3, "acceptable_iter": 10})
    sol = opti.solve()
    if a.homotopy:
        Q = yaml.safe_load(open(a.homotopy))["f1_dynamics"]["ros__parameters"]
        p1 = np.array([Q["tyre"]["mu"], Q["aero"]["cla"], Q["powertrain"]["brake_scale"]])
        warm = sol.value_variables()
        for w in (0.25, 0.5, 0.75, 1.0):  # continuation : petits pas, repli sur l'itéré courant si échec
            opti.set_value(par, (1 - w) * p0 + w * p1)
            opti.set_initial(warm)
            try:
                sol = opti.solve()
                warm = sol.value_variables()
            except RuntimeError:
                print(f"  pas w = {w} : échec IPOPT, on repart de l'itéré courant")
                warm = opti.debug.value_variables()
        opti.set_initial(warm)
        sol = opti.solve()
        print(f"Homotopie vers mu {p1[0]:.4f}, ClA {p1[1]:.3f}, brake_scale {p1[2]:.3f}")
    if a.full and a.calib:
        sol = calibrate(opti, sol, par, p0, s, vx, a, tel, a.calib)
    v = sol.value(vx) * 3.6
    v_real = np.interp(s, tel.s, tel.v_kmh)
    i_min = np.argmin(v)
    print(f"Tronçon s = {a.s0:.0f}..{a.s1:.0f} m, entrée {v0 * 3.6:.0f} km/h")
    print(f"Temps transitoire : {sol.value(T):.3f} s")
    print(f"Vitesse mini : transitoire {v.min():.0f} km/h à s = {s[i_min]:.0f} m | VER {v_real.min():.0f} km/h")
    if a.full:
        export_raceline(tr, s, sol.value(n), v / 3.6, a.s1)
    if a.full:
        st = sector_times(s, v / 3.6, a.s1, tel)
        for i in range(3):
            print(f"S{i + 1} : VER {REAL_SECTORS[i]:.3f} s | jumeau {st[i]:.3f} s | écart {st[i] - REAL_SECTORS[i]:+.3f} s")
    out = ROOT / ("data/mintime_lap.csv" if a.full else "data/mintime_segment.csv")
    pd.DataFrame(dict(s=s, v_kmh=v, v_real=v_real, n=sol.value(n), delta=sol.value(delta))).to_csv(out, index=False)
    print(f"-> {out}")


REAL_SECTORS = np.array([26.262, 26.483, 26.047])  # VER Q3 2025, tour 17 (OpenF1 duration_sector_1/2/3)


def sector_times(s, v, L, tel):
    ds = np.diff(np.r_[s, L])
    tt = np.r_[0, np.cumsum(2 * ds / (v + np.roll(v, -1)))]
    b1 = np.interp(REAL_SECTORS[0], tel.t, tel.s)
    b2 = np.interp(REAL_SECTORS[:2].sum(), tel.t, tel.s)
    t1, t2 = np.interp([b1, b2], np.r_[s, L], tt)
    return np.array([t1, t2 - t1, tt[-1] - t2])


def calibrate(opti, sol, par, p0, s, vx, a, tel, n_eval):
    """Nelder-Mead sur (mu, ClA, brake_scale) ; chaque évaluation repart à chaud de la meilleure solution."""
    from scipy.optimize import minimize
    v_real = np.interp(s, tel.s, tel.v_kmh) / 3.6
    best = {"J": np.inf, "sol": sol, "p": p0}
    log = open(ROOT / "log_run/calib_mintime.log", "a")

    def J(p):
        p = np.clip(p, [1.4, 2.0, 0.4], [2.6, 6.0, 1.0])
        opti.set_value(par, p)
        opti.set_initial(best["sol"].value_variables())
        try:
            so = opti.solve()
        except RuntimeError:
            log.write(f"{p} échec\n"); log.flush()
            return 1e3
        v = so.value(vx)
        st = sector_times(s, v, a.s1, tel)
        rmse = np.sqrt(np.mean((v - v_real) ** 2)) * 3.6
        cost = float(np.sum((st - REAL_SECTORS) ** 2) + (rmse / 10) ** 2)
        log.write(f"mu {p[0]:.4f} cla {p[1]:.3f} bs {p[2]:.3f} | secteurs {np.round(st - REAL_SECTORS, 3)} "
                  f"| tour {st.sum():.3f} | RMSE {rmse:.1f} | J {cost:.4f}\n"); log.flush()
        if cost < best["J"]:
            best.update(J=cost, sol=so, p=p)
        return cost

    minimize(J, p0, method="Nelder-Mead",
             options=dict(maxfev=n_eval, initial_simplex=[p0, p0 * [0.92, 1, 1], p0 * [1, 1.15, 1], p0 * [1, 1, 1.25]]))
    p = best["p"]
    print(f"Calibrage transitoire : mu {p[0]:.4f}, ClA {p[1]:.3f}, brake_scale {p[2]:.3f} (J {best['J']:.4f})")
    cfg = yaml.safe_load(open(ROOT / "src/f1_dynamics/config/f1_monza_calibrated.yaml"))
    rp = cfg["f1_dynamics"]["ros__parameters"]
    rp["tyre"]["mu"], rp["aero"]["cla"], rp["powertrain"]["brake_scale"] = round(float(p[0]), 4), round(float(p[1]), 4), round(float(p[2]), 4)
    out = ROOT / "src/f1_dynamics/config/f1_monza_mintime.yaml"
    with open(out, "w") as fo:
        fo.write("# Calibré par scripts/mintime_segment.py --full --calib (temps minimal transitoire vs secteurs VER)\n")
        yaml.safe_dump(cfg, fo, sort_keys=False)
    print(f"-> {out}")
    return best["sol"]


def export_raceline(tr, s, n, v, L):
    """Trajectoire temps minimal -> data/raceline_mintime.csv (même format que raceline.py : s,x,y,psi,kappa,v,ax)."""
    cx, cy = np.interp(s, tr.s, tr.x, period=L), np.interp(s, tr.s, tr.y, period=L)
    psi_c = np.unwrap(np.arctan2(np.gradient(np.r_[cy, cy[0]])[:-1], np.gradient(np.r_[cx, cx[0]])[:-1]))
    x, y = cx - n * np.sin(psi_c), cy + n * np.cos(psi_c)   # n > 0 : à gauche
    dx, dy = np.diff(np.r_[x, x[0]]), np.diff(np.r_[y, y[0]])
    seg = np.hypot(dx, dy)
    sr = np.r_[0, np.cumsum(seg)[:-1]]
    psi = np.arctan2(dy, dx)
    kappa = np.diff(np.unwrap(np.r_[psi, psi[0]])) / np.maximum(seg, 1e-6)
    dt = 2 * seg / (v + np.roll(v, -1))
    ax = (np.roll(v, -1) - v) / dt
    out = ROOT / "data/raceline_mintime.csv"
    pd.DataFrame(dict(s=sr, x=x, y=y, psi=psi, kappa=kappa, v=v, ax=ax)).to_csv(out, index=False, float_format="%.4f")
    print(f"Raceline temps minimal : {np.sum(dt):.3f} s sur {sr[-1] + seg[-1]:.1f} m -> {out}")


if __name__ == "__main__":
    main()
