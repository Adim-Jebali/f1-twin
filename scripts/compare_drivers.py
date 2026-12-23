"""Comparaison des pilotes dans les mêmes conditions (libf1_gym, modèle speedfit, ligne speedfit96) :
MPC robuste, MPC sûr, IA d'imitation (réseau cloné du MPC robuste, DAgger, ONNX). Tirages Monte-Carlo
indépendants des réglages (graine 7). Sortie : docs/comparaison_pilotes.txt."""
import ctypes as C
import sys
from pathlib import Path

import numpy as np
import onnxruntime as ort
import yaml

sys.path.insert(0, str(Path(__file__).parent))
from f1_gym import F1Env, ROOT, vehicle_params  # noqa: E402

env = F1Env(raceline=ROOT / "src/f1_track/data/raceline_mintime_speedfit96.csv",
            params=vehicle_params(ROOT / "src/f1_dynamics/config/f1_monza_speedfit.yaml"))
env.lib.f1g_mu_ratio.restype = C.c_double; env.lib.f1g_mu_ratio.argtypes = [C.c_void_p]
for f in ("f1g_set_mpc", "f1g_perturb", "f1g_set_adapt", "f1g_set_noise"):
    getattr(env.lib, f).argtypes = [C.c_void_p, C.POINTER(C.c_double)]
modes = yaml.safe_load(open(ROOT / "src/f1_control/config/controller_mpc.yaml"))["controller"]["ros__parameters"]["modes"]
pol = ort.InferenceSession(str(ROOT / "models" / __import__("os").environ.get("POLICY", "policy_bc_robust.onnx")), providers=["CPUExecutionProvider"])


def lap(driver, pert):
    env.lib.f1g_set_mpc(env.h, (C.c_double * 11)(*modes["mpc_safe" if driver.startswith("mpc_safe") else ("mpc_qualif" if driver.startswith("mpc_qualif") else "mpc_robust")]))
    env.lib.f1g_set_adapt(env.h, (C.c_double * 4)(1.0 if driver.endswith("_adapt") else 0.0, FORGET, 0.85, 1.02))
    env.lib.f1g_set_noise(env.h, (C.c_double * 4)(*NOISE))
    env.lib.f1g_perturb(env.h, (C.c_double * 6)(*pert))
    o = env.reset(s0=0.0)
    while True:
        a = env.expert() if driver != "imitation" else pol.run(None, {"obs": o[None].astype(np.float32)})[0][0]
        o, _, done, i = env.step(a)
        if done:
            if __import__("os").environ.get("DBG"):
                print(f"  {driver} {pert[0]:.3f} sortie s={i['progress']:.0f} mu_ratio={env.lib.f1g_mu_ratio(env.h):.3f}")
            return None
        if i["lap_time"] > 0:
            return i["lap_time"]


NOISE = (0.022, 0.104, 0.152, 0.002) if __import__("os").environ.get("EKF") else (0, 0, 0, 0)   # mesuré en direct
FORGET = float(__import__("os").environ.get("FORGET", 0.995))
rng = np.random.default_rng(7); draws = [(1, 1, 1, 1, 0, 0)]
for _ in range(40):
    w, th = rng.uniform(0, 6), rng.uniform(0, 2 * np.pi)
    draws.append((rng.uniform(0.92, 1.03), rng.uniform(1.0, 1.04), rng.uniform(0.97, 1.05), rng.uniform(0.95, 1.05),
                  w * np.cos(th), w * np.sin(th)))
out = []
for d in __import__("os").environ.get("DRIVERS", "mpc_robust,mpc_safe,imitation").split(","):
    r = [lap(d, p) for p in draws]
    ok = [t for t in r[1:] if t]
    out.append(f"{d:11s} nominal {r[0]:.3f} s | Monte-Carlo : {len(ok)}/40 tours finis, médiane {np.median(ok):.3f} s")
    print(out[-1], flush=True)
open(ROOT / "docs" / __import__("os").environ.get("OUTTXT", "comparaison_pilotes.txt"), "w").write("\n".join(out) + "\n")
