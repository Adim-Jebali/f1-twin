"""Prototype MPCC (Model Predictive Contouring Control, formulation curviligne à la Liniger et al. 2015) :
maximise la progression le long de la ligne optimale sur 2 s, avec le modèle bicyclette dynamique non linéaire
(Pacejka, ellipse d'adhérence, appui/traînée, puissance, freinage) et la piste comme contrainte (largeur réelle
moins une marge), au lieu de suivre une vitesse imposée comme le MPC LTV. Résolu par CasADi + IPOPT (démarrage à
chaud), 20 Hz, en boucle fermée sur libf1_gym (même modèle que le jumeau). Usage : mpcc_proto.py [pert...]"""
import ctypes as C
import sys
import os
import time
from pathlib import Path

import casadi as ca
import numpy as np
import pandas as pd
import yaml

sys.path.insert(0, str(Path(__file__).parent))
from f1_gym import F1Env, ROOT, vehicle_params  # noqa: E402

PRM = ROOT / "src/f1_dynamics/config/f1_monza_speedfit.yaml"
LINE = ROOT / "src/f1_track/data/raceline_mintime_speedfit96.csv"
P = yaml.safe_load(open(PRM))["f1_dynamics"]["ros__parameters"]
m, Iz, lf, lr, hcg = (P["vehicle"][k] for k in ("mass", "iz", "lf", "lr", "h_cg")); L = lf + lr
rho, cla, cda, bal = P["aero"]["rho"], P["aero"]["cla"], P["aero"]["cda"], P["aero"]["balance_front"]
Pmax, bias, croll, bsc = (P["powertrain"][k] for k in ("power_max", "brake_bias_front", "c_roll", "brake_scale"))
mu, B, Cc, E, tsc = (P["tyre"][k] for k in ("mu", "B", "C", "E", "traction_scale"))
dmax, drate = P["actuators"]["max_steer"], P["actuators"]["max_steer_rate"]
MU_MARGIN = float(__import__("os").environ.get("MU_MARGIN", 0.95))
mu = mu * MU_MARGIN   # marge d'adhérence du modèle de prédiction (comme l'OCP)
AMAX = float(__import__("os").environ.get("AMAX", 0.10))
G = 9.81; N, DT, MARGIN = 40, 0.05, 1.2
import os; TMAX = float(os.environ.get("TMAX", 120))

rl = pd.read_csv(LINE); tr = pd.read_csv(ROOT / "data/monza.csv"); Ltot = rl.s.iloc[-1] + np.hypot(
    rl.x.iloc[0] - rl.x.iloc[-1], rl.y.iloc[0] - rl.y.iloc[-1])
# couloir autour de la ligne : bords de piste exprimés relativement à la ligne optimale
ci = np.array([np.argmin((tr.x - x) ** 2 + (tr.y - y) ** 2) for x, y in zip(rl.x, rl.y)])
cpsi = np.arctan2(np.gradient(tr.y), np.gradient(tr.x))[ci]
d = -np.sin(cpsi) * (rl.x.values - tr.x.values[ci]) + np.cos(cpsi) * (rl.y.values - tr.y.values[ci])
nl, nr = tr.w_left.to_numpy()[ci] - d - MARGIN, tr.w_right.to_numpy()[ci] + d - MARGIN
# le simulateur déclare une sortie à |ey| > 6 m de la ligne : couloir borné à 4,5 m de part et d'autre
nl, nr = np.clip(nl, 0.5, 4.5), np.clip(nr, 0.5, 4.5)
s2 = np.r_[rl.s, rl.s + Ltot]
kap_f = ca.interpolant("k", "linear", [s2], np.r_[rl.kappa, rl.kappa])
VT = float(__import__("os").environ.get("VT", 1.0))
vref_f = ca.interpolant("v", "linear", [s2], np.r_[rl.v, rl.v] * VT)   # ensemble terminal : vitesse « freinable »
nl_f = ca.interpolant("nl", "linear", [s2], np.r_[nl, nl]); nr_f = ca.interpolant("nr", "linear", [s2], np.r_[nr, nr])


def dyn(x, u):
    s, n, ep, vx, vy, r, de = (x[i] for i in range(7)); tb = u[1]
    v2 = vx**2 + vy**2; down = 0.5 * rho * cla * v2; drag = 0.5 * rho * cda * v2
    fz = m * G + down
    fdrive = ca.fmin(ca.fmax(tb, 0) * Pmax / ca.fmax(vx, 5), tsc * mu * (m * G * lf / L + (1 - bal) * down))
    fbr = ca.fmin(tb, 0) * bsc * mu * fz
    fxf, fxr = fbr * bias, fdrive + fbr * (1 - bias)
    dfz = (fxf + fxr - drag) * hcg / L
    fzf, fzr = m * G * lr / L + bal * down - dfz, m * G * lf / L + (1 - bal) * down + dfz
    pac = lambda a: ca.sin(Cc * ca.atan(B * a - E * (B * a - ca.atan(B * a))))  # noqa: E731
    cap = lambda fx, z: mu * z * ca.sqrt(ca.fmax(1 - (fx / (tsc * mu * z))**2, 1e-3))  # noqa: E731
    fyf = cap(fxf, fzf) * pac(de - ca.atan2(vy + lf * r, vx)); fyr = cap(fxr, fzr) * pac(-ca.atan2(vy - lr * r, vx))
    k = kap_f(s); sd = (vx * ca.cos(ep) - vy * ca.sin(ep)) / (1 - n * k)
    return ca.vertcat(sd, vx * ca.sin(ep) + vy * ca.cos(ep), r - k * sd,
                      (fxr + fxf * ca.cos(de) - fyf * ca.sin(de) - drag - croll * fz) / m + vy * r,
                      (fyr + fyf * ca.cos(de) + fxf * ca.sin(de)) / m - vx * r,
                      (lf * (fyf * ca.cos(de) + fxf * ca.sin(de)) - lr * fyr) / Iz, u[0])


xs, us = ca.MX.sym("x", 7), ca.MX.sym("u", 2); h = DT / 2; z = xs
for _ in range(2):
    k1 = dyn(z, us); k2 = dyn(z + h / 2 * k1, us); k3 = dyn(z + h / 2 * k2, us); k4 = dyn(z + h * k3, us)
    z = z + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
F = ca.Function("F", [xs, us], [z])

opti = ca.Opti(); X = opti.variable(7, N + 1); U = opti.variable(2, N); S = opti.variable(N); x0 = opti.parameter(7)
opti.subject_to(X[:, 0] == x0)
J = -X[0, N] / 10 + 1e3 * ca.sumsqr(S)
for k in range(N):
    opti.subject_to(X[:, k + 1] == F(X[:, k], U[:, k]))
    J += 2.0 * (U[0, k] / drate) ** 2 + 0.05 * X[1, k + 1] ** 2 / 25 + (0.5 * (U[1, k] - U[1, k - 1]) ** 2 if k else 0)
    opti.subject_to(opti.bounded(-nr_f(X[0, k + 1]) - S[k], X[1, k + 1], nl_f(X[0, k + 1]) + S[k]))
    opti.subject_to(S[k] >= 0)
    # dérives bornées sous le pic de Pacejka : le MPCC ne doit pas planifier dans la zone instable (dérapage)
    vxk, vyk, rk, dk = X[3, k + 1], X[4, k + 1], X[5, k + 1], X[6, k + 1]
    opti.subject_to(opti.bounded(-AMAX, -ca.atan2(vyk - lr * rk, vxk), AMAX))
    opti.subject_to(opti.bounded(-AMAX * 1.2, dk - ca.atan2(vyk + lf * rk, vxk), AMAX * 1.2))
# horizon 2 s < distance de freinage de 340 à 80 km/h : sans contrainte terminale le problème devient infaisable
# à l'approche des chicanes. Terminal : vitesse ≤ profil de la ligne optimale (atteignable par construction), souple.
St = opti.variable(); opti.subject_to(St >= 0); J += 1e2 * St
opti.subject_to(X[3, N] <= vref_f(X[0, N]) + St)
opti.subject_to(opti.bounded(-drate, U[0, :], drate)); opti.subject_to(opti.bounded(-1, U[1, :], 1))
opti.subject_to(opti.bounded(-dmax, X[6, :], dmax)); opti.subject_to(X[3, :] >= 10)
opti.minimize(J)
opti.solver("ipopt", {"expand": True, "print_time": 0, "ipopt.sb": "yes", "ipopt.print_level": 0, "ipopt.max_iter": int(os.environ.get("ITER", 60)), "ipopt.tol": 1e-4,
                      "ipopt.warm_start_init_point": "yes", "ipopt.mu_init": 1e-3})


def frenet(st, hint):
    x, y, psi, vx, vy, r, de = st
    w = np.arange(hint - 30, hint + 120) % len(rl); i = w[np.argmin((rl.x.values[w] - x)**2 + (rl.y.values[w] - y)**2)]
    p = rl.iloc[i]; n = -np.sin(p.psi) * (x - p.x) + np.cos(p.psi) * (y - p.y)
    ds = np.cos(p.psi) * (x - p.x) + np.sin(p.psi) * (y - p.y)
    return np.array([p.s + ds, n, (psi - p.psi + np.pi) % (2 * np.pi) - np.pi, vx, vy, r, de]), i


def run(pert=(1, 1, 1, 1, 0, 0), verbose=True):
    env = F1Env(raceline=LINE, params=vehicle_params(PRM))
    for f in ("f1g_perturb", "f1g_state"):
        getattr(env.lib, f).argtypes = [C.c_void_p, C.POINTER(C.c_double)]
    env.lib.f1g_perturb(env.h, (C.c_double * 6)(*pert)); env.reset(s0=0.0)
    st = (C.c_double * 7)(); hint = 0; Xw = Uw = None; tsolve = []; eymax = 0; fails = 0
    while True:
        env.lib.f1g_state(env.h, st); xf, hint = frenet(np.array(st[:]), hint)
        if Xw is not None and xf[0] < Xw[0, 0] - Ltot / 2:
            xf[0] += Ltot   # continuité de s au passage de la ligne
        if Xw is None or abs(Xw[0, 1] - xf[0]) > 50:
            Xw = np.tile(xf[:, None], (1, N + 1)); Xw[0] = xf[0] + xf[3] * DT * np.arange(N + 1); Uw = np.zeros((2, N))
        opti.set_value(x0, xf); opti.set_initial(X, Xw); opti.set_initial(U, Uw)
        t0 = time.perf_counter()
        try:
            sol = opti.solve(); Xs, Us = sol.value(X), sol.value(U)
        except RuntimeError:
            fails += 1
            if opti.stats()["return_status"] == "Maximum_Iterations_Exceeded":
                Xs, Us = opti.debug.value(X), opti.debug.value(U)   # itéré sous-optimal, appliqué (esprit RTI)
            else:   # vrai échec : plan précédent décalé, freinage léger (repli sûr)
                Xs, Us = np.c_[xf[:, None], Xw[:, 1:]], Uw.copy(); Us[1, 0] = min(Us[1, 0], -0.2)
            if os.environ.get("DBG"):
                print("échec IPOPT :", opti.stats()["return_status"], flush=True)
        tsolve.append(time.perf_counter() - t0)
        Xw = np.c_[Xs[:, 1:], Xs[:, -1:]]; Uw = np.c_[Us[:, 1:], Us[:, -1:]]
        if Xs[0, 0] >= Ltot and xf[0] >= Ltot:
            Xw[0] -= Ltot
        for _ in range(5):
            _, _, done, i = env.step(np.array([Us[0, 0] / drate, Us[1, 0]], np.float32)); eymax = max(eymax, abs(i["ey"]))
            if os.environ.get("DBG") and int(i["t"] * 100) % 100 == 0:
                print(f"t {i['t']:.0f} s  s {i['progress']:.0f} m  v {3.6 * i['v']:.0f} km/h  ey {i['ey']:+.2f}  échecs {fails}", flush=True)
            if done or i["lap_time"] > 0 or i["t"] > TMAX:
                if verbose:
                    print("arrêt :", "sortie/instabilité" if done else ("tour" if i["lap_time"] > 0 else "temps max"), np.array(st[:]).round(2))
                res = (i["lap_time"] if i["lap_time"] > 0 else None, i["progress"], eymax, np.mean(tsolve), np.max(tsolve))
                if verbose:
                    print(f"tour {res[0]} | progression {res[1]:.0f} m | |ey| max {res[2]:.2f} m | "
                          f"échecs {fails}, résolution moyenne {1e3 * res[3]:.0f} ms, max {1e3 * res[4]:.0f} ms", flush=True)
                return res


if __name__ == "__main__":
    run(tuple(float(a) for a in sys.argv[1:7]) if len(sys.argv) > 6 else (1, 1, 1, 1, 0, 0))
