"""Étape 2 du RL : SAC (Haarnoja et al., 2018) initialisé par le clonage du MPC.
- Acteur gaussien tanh dont la moyenne part de la politique clonée (policy_bc.pt) ;
- tampon de rejeu pré-rempli avec les démonstrations du MPC (comme DDPGfD / SACfD) ;
- terme de clonage décroissant dans la perte de l'acteur (évite l'effondrement des premiers épisodes) ;
- critiques réchauffés avant de libérer l'acteur.
Récompense de libf1_gym : progression (m par pas) − écart latéral² − braquage brusque − 100 si sortie de piste.
Évaluation périodique : tour lancé déterministe ; le meilleur est exporté en models/policy_sac.onnx."""
import argparse
import copy
import sys
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

sys.path.insert(0, str(Path(__file__).parent))
from f1_gym import F1Env, ROOT  # noqa: E402
from train_bc import Policy, evaluate  # noqa: E402


class Actor(nn.Module):
    def __init__(self, bc: Policy):
        super().__init__()
        self.body = copy.deepcopy(bc.net[:-2])          # couches cachées clonées
        self.mu = copy.deepcopy(bc.net[-2])
        self.log_std = nn.Linear(self.mu.in_features, 2)
        nn.init.constant_(self.log_std.bias, -2.5)
        nn.init.zeros_(self.log_std.weight)

    def forward(self, o, deterministic=False):
        h = self.body(o)
        mu = self.mu(h)
        if deterministic:
            return torch.tanh(mu), None
        std = self.log_std(h).clamp(-6, 0).exp()
        e = mu + std * torch.randn_like(mu)
        a = torch.tanh(e)
        logp = (-0.5 * ((e - mu) / std) ** 2 - std.log() - 0.5 * np.log(2 * np.pi)).sum(-1)
        logp -= torch.log(1 - a ** 2 + 1e-6).sum(-1)
        return a, logp


class Critic(nn.Module):
    def __init__(self, n=36):
        super().__init__()
        mk = lambda: nn.Sequential(nn.Linear(n + 2, 256), nn.ReLU(), nn.Linear(256, 256), nn.ReLU(), nn.Linear(256, 1))
        self.q1, self.q2 = mk(), mk()

    def forward(self, o, a):
        x = torch.cat([o, a], -1)
        return self.q1(x).squeeze(-1), self.q2(x).squeeze(-1)


class Det(nn.Module):  # export ONNX : action déterministe
    def __init__(self, actor):
        super().__init__()
        self.a = actor

    def forward(self, o):
        return self.a(o, deterministic=True)[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=400_000)
    ap.add_argument("--warmup_critic", type=int, default=20_000)
    ap.add_argument("--bc_weight", type=float, default=2.5)
    ap.add_argument("--auto_alpha", action="store_true")
    ap.add_argument("--eval_every", type=int, default=25_000)
    a = ap.parse_args()
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    out = ROOT / "models"
    bc = Policy()
    bc.load_state_dict(torch.load(out / "policy_bc.pt"))
    actor = Actor(bc).to(dev)
    critic = Critic().to(dev)
    critic_t = copy.deepcopy(critic)
    log_alpha = torch.tensor(np.log(1e-3), device=dev, requires_grad=True)
    oa = torch.optim.Adam(actor.parameters(), 1e-5)
    oc = torch.optim.Adam(critic.parameters(), 3e-4)
    oal = torch.optim.Adam([log_alpha], 3e-4)
    gamma, tau, target_ent = 0.995, 0.005, -2.0

    # tampon : démonstrations + expérience
    demo = np.load(out / "bc_dataset.npz")
    N = 1_500_000
    B = {k: np.zeros((N, d), np.float32) for k, d in [("o", 36), ("a", 2), ("o2", 36)]}
    B["r"] = np.zeros(N, np.float32); B["d"] = np.zeros(N, np.float32)
    nb = 0
    env = F1Env()

    def add(o, act, r, o2, d):
        nonlocal nb
        i = nb % N
        B["o"][i], B["a"][i], B["r"][i], B["o2"][i], B["d"][i] = o, act, r, o2, d
        nb += 1

    # transitions de démonstration : rejouées avec l'action de l'expert (récompenses réelles du simulateur)
    rng = np.random.default_rng(1)
    for ep in range(40):
        o = env.reset(seed=1000 + ep, s0=-1.0, speed_scale=rng.uniform(0.9, 1.0), ey0=rng.uniform(-1, 1))
        for _ in range(2500):
            act = env.expert()
            o2, r, d, _ = env.step(act)
            add(o, act, r, o2, float(d)); o = o2
            if d:
                break
    print(f"tampon initial : {nb} transitions MPC")
    Do, Da = torch.from_numpy(demo["obs"]).to(dev), torch.from_numpy(demo["act"]).to(dev)

    best = evaluate(env, Det(actor).eval(), dev)[0]
    print(f"départ (clonage) : tour {best:.2f} s")
    torch.onnx.export(Det(actor).cpu().eval(), torch.zeros(1, 36), out / "policy_sac.onnx", input_names=["obs"],
                      output_names=["action"], opset_version=17)
    actor.to(dev)
    o = env.reset(seed=0, s0=-1.0)
    ep_ret, t0 = 0.0, time.time()
    for t in range(1, a.steps + 1):
        with torch.no_grad():
            act = actor(torch.from_numpy(o)[None].to(dev))[0][0].cpu().numpy()
        o2, r, d, info = env.step(act)
        add(o, act, r, o2, float(d)); o = o2; ep_ret += r
        if d or info["t"] > 30.0:
            o = env.reset(seed=t, s0=-1.0, speed_scale=rng.uniform(0.9, 1.0), ey0=rng.uniform(-1, 1)); ep_ret = 0.0
        # mise à jour (1 par pas)
        idx = np.random.randint(0, min(nb, N), 256)
        bo, ba, br, bo2, bd = (torch.from_numpy(B[k][idx]).to(dev) for k in ("o", "a", "r", "o2", "d"))
        alpha = log_alpha.exp().detach()
        with torch.no_grad():
            a2, lp2 = actor(bo2)
            q1t, q2t = critic_t(bo2, a2)
            y = br + gamma * (1 - bd) * (torch.min(q1t, q2t) - alpha * lp2)
        q1, q2 = critic(bo, ba)
        lc = F.mse_loss(q1, y) + F.mse_loss(q2, y)
        oc.zero_grad(); lc.backward(); oc.step()
        with torch.no_grad():
            for p, pt in zip(critic.parameters(), critic_t.parameters()):
                pt.mul_(1 - tau).add_(tau * p)
        if t > a.warmup_critic:
            pa, lp = actor(bo)
            qa = torch.min(*critic(bo, pa))
            k = torch.randint(0, len(Do), (256,), device=dev)
            lam = a.bc_weight * max(0.2, 1 - t / (0.8 * a.steps))   # clonage décroissant, plancher 20 %
            la = (alpha * lp - qa).mean() / qa.abs().mean().detach().clamp(min=1.0) \
                + lam * ((actor(Do[k], deterministic=True)[0] - Da[k]) ** 2).mean()
            oa.zero_grad(); la.backward(); oa.step()
            if a.auto_alpha:
                lal = -(log_alpha * (lp.detach() + target_ent)).mean()
                oal.zero_grad(); lal.backward(); oal.step()
        if t % a.eval_every == 0:
            lap, worst = evaluate(env, Det(actor).eval(), dev)
            print(f"pas {t:7d} | tour {lap:.2f} s, |ey| max {worst:.2f} m | alpha {alpha.item():.4f} | "
                  f"{t / (time.time() - t0):.0f} pas/s", flush=True)
            if lap > 0 and (best < 0 or lap < best) and worst < 4.0:
                best = lap
                torch.onnx.export(Det(actor).cpu().eval(), torch.zeros(1, 36), out / "policy_sac.onnx",
                                  input_names=["obs"], output_names=["action"], opset_version=17)
                torch.save(actor.state_dict(), out / "actor_sac.pt")
                actor.to(dev)
                print(f"  -> nouveau meilleur : {best:.2f} s (policy_sac.onnx)", flush=True)
            o = env.reset(seed=t, s0=-1.0)
    print("meilleur tour SAC :", best)


if __name__ == "__main__":
    main()
