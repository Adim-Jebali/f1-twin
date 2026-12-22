"""Clonage comportemental du MPC (étape 1 du RL) avec injection de bruit DART (Laskey et al., 2017) :
on exécute l'action de l'expert bruitée, mais on étiquette avec l'action propre de l'expert. La politique voit
ainsi les états hors trajectoire qu'elle rencontrera, et apprend à y revenir (contre le décalage de distribution).
Sortie : models/policy_bc.onnx (entrée obs[1, 36] -> action[1, 2]), inférée en C++ par ONNX Runtime."""
import argparse
import sys
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn

sys.path.insert(0, str(Path(__file__).parent))
from f1_gym import F1Env, ROOT  # noqa: E402


class Policy(nn.Module):
    def __init__(self, n_in=36, n_h=256):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(n_in, n_h), nn.ELU(), nn.Linear(n_h, n_h), nn.ELU(),
                                 nn.Linear(n_h, n_h), nn.ELU(), nn.Linear(n_h, 2), nn.Tanh())

    def forward(self, x):
        return self.net(x)


def collect(env, episodes, steps, sigma, rng):
    O, A = [], []
    for ep in range(episodes):
        env.reset(seed=ep, s0=-1.0, speed_scale=rng.uniform(0.85, 1.0), ey0=rng.uniform(-1.5, 1.5),
                  epsi0=rng.uniform(-0.05, 0.05))
        sig = sigma * rng.uniform(0.3, 1.0)
        for _ in range(steps):
            o = env.obs()
            a = env.expert()
            O.append(o); A.append(a)
            _, _, done, _ = env.step(np.clip(a + rng.normal(0, sig, 2), -1, 1))
            if done:
                break
    return np.array(O, np.float32), np.array(A, np.float32)


def evaluate(env, pol, dev, s0=0.0):
    o = env.reset(s0=s0)
    worst = 0.0
    for _ in range(15000):
        with torch.no_grad():
            a = pol(torch.from_numpy(o)[None].to(dev))[0].cpu().numpy()
        o, _, done, info = env.step(a)
        worst = max(worst, abs(info["ey"]))
        if done or info["lap_time"] > 0:
            break
    return info["lap_time"] if not done else -info["progress"], worst


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--episodes", type=int, default=150)
    ap.add_argument("--steps", type=int, default=2500)
    ap.add_argument("--sigma", type=float, default=0.15)
    ap.add_argument("--epochs", type=int, default=60)
    a = ap.parse_args()
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    rng = np.random.default_rng(0)
    env = F1Env()
    t0 = time.time()
    O, A = collect(env, a.episodes, a.steps, a.sigma, rng)
    print(f"démonstrations MPC (DART σ={a.sigma}) : {len(O)} paires en {time.time() - t0:.0f} s")
    out = ROOT / "models"
    out.mkdir(exist_ok=True)
    np.savez_compressed(out / "bc_dataset.npz", obs=O, act=A)

    pol = Policy().to(dev)
    opt = torch.optim.AdamW(pol.parameters(), 1e-3, weight_decay=1e-5)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, a.epochs)
    X, Y = torch.from_numpy(O).to(dev), torch.from_numpy(A).to(dev)
    n_val = len(X) // 20
    perm = torch.randperm(len(X), device=dev)
    va, tr = perm[:n_val], perm[n_val:]
    w = torch.tensor([4.0, 1.0], device=dev)  # le braquage compte plus que l'accélérateur
    for ep in range(a.epochs):
        pol.train()
        for b in tr[torch.randperm(len(tr), device=dev)].split(1024):
            loss = (w * (pol(X[b]) - Y[b]) ** 2).mean()
            opt.zero_grad(); loss.backward(); opt.step()
        sched.step()
        if ep % 10 == 9 or ep == a.epochs - 1:
            pol.eval()
            with torch.no_grad():
                vl = (w * (pol(X[va]) - Y[va]) ** 2).mean().item()
            lap, worst = evaluate(env, pol, dev)
            print(f"époque {ep + 1:3d} | val {vl:.5f} | tour en boucle fermée {lap:.2f} s, |ey| max {worst:.2f} m")
    pol.eval().cpu()
    torch.save(pol.state_dict(), out / "policy_bc.pt")
    torch.onnx.export(pol, torch.zeros(1, 36), out / "policy_bc.onnx", input_names=["obs"], output_names=["action"],
                      opset_version=17)
    print("->", out / "policy_bc.onnx")


if __name__ == "__main__":
    main()
