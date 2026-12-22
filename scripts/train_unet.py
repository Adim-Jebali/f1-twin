"""U-Net à encodeur MobileNetV3-Large (pré-entraîné ImageNet) pour la segmentation sémantique de la caméra.
Vérité terrain : caméra de segmentation d'Unity (13 classes). Entraînement en précision mixte (4 Go de VRAM),
augmentations photométriques et géométriques légères, perte entropie croisée pondérée + Dice.
Export ONNX (entrée 1x3x180x320, sortie 1x13x180x320) pour l'inférence C++/TensorRT."""
import argparse
import sys
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from torchvision.models import MobileNet_V3_Large_Weights, mobilenet_v3_large

ROOT = Path(__file__).resolve().parents[1]
NAMES = ["fond", "piste", "ligne", "vibreur", "dégagement", "herbe", "barrière", "bâtiment", "végétation", "route",
         "eau", "panneau", "voiture"]  # = record_vision.NAMES (sans dépendance à rclpy)

NC = len(NAMES)
MEAN = torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1)
STD = torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1)


class Up(nn.Module):
    def __init__(self, cin, cskip, cout):
        super().__init__()
        self.conv = nn.Sequential(nn.Conv2d(cin + cskip, cout, 3, padding=1, bias=False), nn.BatchNorm2d(cout),
                                  nn.ReLU(inplace=True), nn.Conv2d(cout, cout, 3, padding=1, bias=False),
                                  nn.BatchNorm2d(cout), nn.ReLU(inplace=True))

    def forward(self, x, skip):
        x = F.interpolate(x, size=skip.shape[-2:], mode="bilinear", align_corners=False)
        return self.conv(torch.cat([x, skip], 1))


class UNetMobileNetV3(nn.Module):
    """Sorties de l'encodeur prises aux résolutions 1/2, 1/4, 1/8, 1/16, 1/32."""
    TAPS = (1, 3, 6, 12, 16)

    def __init__(self, nc=NC, pretrained=True):
        super().__init__()
        w = MobileNet_V3_Large_Weights.IMAGENET1K_V2 if pretrained else None
        self.enc = mobilenet_v3_large(weights=w).features
        ch = [self.enc[i].out_channels if hasattr(self.enc[i], "out_channels") else None for i in self.TAPS]
        ch = [16, 24, 40, 112, 960]
        self.up4 = Up(ch[4], ch[3], 128)
        self.up3 = Up(128, ch[2], 64)
        self.up2 = Up(64, ch[1], 48)
        self.up1 = Up(48, ch[0], 32)
        self.head = nn.Conv2d(32, nc, 1)
        self.register_buffer("mean", MEAN)
        self.register_buffer("std", STD)

    def forward(self, x):  # x : uint8 converti en float [0, 255], NCHW
        h, w = x.shape[-2:]
        x = (x / 255.0 - self.mean) / self.std
        feats = []
        for i, layer in enumerate(self.enc):
            x = layer(x)
            if i in self.TAPS:
                feats.append(x)
        y = self.up4(feats[4], feats[3])
        y = self.up3(y, feats[2])
        y = self.up2(y, feats[1])
        y = self.up1(y, feats[0])
        return F.interpolate(self.head(y), size=(h, w), mode="bilinear", align_corners=False)


def miou(pred, lab, nc=NC):
    ious = []
    for c in range(1, nc):
        i = ((pred == c) & (lab == c)).sum().item()
        u = ((pred == c) | (lab == c)).sum().item()
        if u > 0:
            ious.append(i / u)
    return np.mean(ious), ious


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=str(ROOT / "data/vision/monza_seg_a.npz"))
    ap.add_argument("--epochs", type=int, default=25)
    ap.add_argument("--bs", type=int, default=12)
    a = ap.parse_args()
    dev = "cuda"
    D = np.load(a.data)
    X = torch.from_numpy(D["rgb"]).permute(0, 3, 1, 2).contiguous()   # N 3 H W uint8
    Y = torch.from_numpy(D["label"]).long()
    n = len(X)
    # validation sur un bloc contigu (autre portion de piste) : évite les images quasi identiques en train/val
    va = torch.arange(int(0.85 * n), n)
    tr = torch.arange(0, int(0.85 * n))
    freq = torch.bincount(Y[tr].flatten(), minlength=NC).float()
    wcls = (1.0 / torch.log(1.02 + freq / freq.sum())).to(dev)       # pondération ENet
    model = UNetMobileNetV3().to(dev)
    opt = torch.optim.AdamW(model.parameters(), 1e-3, weight_decay=1e-4)
    steps = a.epochs * (len(tr) // a.bs + 1)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, 1e-3, total_steps=steps)
    scaler = torch.cuda.amp.GradScaler()
    t0 = time.time()
    for ep in range(a.epochs):
        model.train()
        for b in tr[torch.randperm(len(tr))].split(a.bs):
            if len(b) < 2:
                continue
            x, y = X[b].to(dev).float(), Y[b].to(dev)
            # augmentations : luminosité/contraste/teinte, miroir horizontal
            g = 1 + 0.3 * (torch.rand(len(b), 1, 1, 1, device=dev) - 0.5)
            o = 40 * (torch.rand(len(b), 3, 1, 1, device=dev) - 0.5)
            x = (x * g + o).clamp(0, 255)
            flip = torch.rand(len(b), device=dev) < 0.5
            x[flip] = x[flip].flip(-1); y[flip] = y[flip].flip(-1)
            with torch.autocast("cuda", dtype=torch.float16):
                logit = model(x)
                ce = F.cross_entropy(logit, y, weight=wcls)
                p = logit.float().softmax(1)
                oh = F.one_hot(y, NC).permute(0, 3, 1, 2).float()
                dice = 1 - ((2 * (p * oh).sum((0, 2, 3)) + 1) / (p.sum((0, 2, 3)) + oh.sum((0, 2, 3)) + 1)).mean()
                loss = ce + dice
            opt.zero_grad(set_to_none=True)
            scaler.scale(loss).backward(); scaler.step(opt); scaler.update(); sched.step()
        if ep % 5 == 4 or ep == a.epochs - 1:
            model.eval()
            P = []
            with torch.no_grad(), torch.autocast("cuda", dtype=torch.float16):
                for b in va.split(16):
                    P.append(model(X[b].to(dev).float()).argmax(1).cpu())
            m, ious = miou(torch.cat(P), Y[va])
            print(f"époque {ep + 1:2d} | perte {loss.item():.3f} | mIoU val {100 * m:.1f} % | {time.time() - t0:.0f} s",
                  flush=True)
    present = [k for k in range(1, NC) if (Y[va] == k).any()]
    print("IoU par classe :", ", ".join(f"{NAMES[k]} {100 * v:.0f}" for k, v in zip(present, ious)))
    out = ROOT / "models"
    model.eval().cpu()
    torch.save(model.state_dict(), out / "unet_mnv3.pt")
    torch.onnx.export(model, torch.zeros(1, 3, 180, 320), out / "unet_mnv3.onnx", input_names=["image"],
                      output_names=["logits"], opset_version=17)
    # latence d'inférence GPU (fp16) en 320x180
    model.half().cuda()
    x = torch.zeros(1, 3, 180, 320, device="cuda").half()
    with torch.no_grad():
        for _ in range(20):
            model(x)
        torch.cuda.synchronize(); t1 = time.time()
        for _ in range(100):
            model(x)
        torch.cuda.synchronize()
    print(f"latence GPU fp16 (PyTorch) : {(time.time() - t1) * 10:.1f} ms/image -> {out / 'unet_mnv3.onnx'}")


if __name__ == "__main__":
    main()
