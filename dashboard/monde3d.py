#!/usr/bin/env python3
"""Monde d'Unity -> nuage de points (enregistrements/monde3d.bin).

Refait la géométrie de OsmBuilder.cs et TrackDecor.cs à partir des mêmes fichiers, puis répartit des points
sur chaque surface. Ce ne sont PAS des mesures du LiDAR : il ne voit ni le haut des arbres ni derrière les murs.
Format : [taille en-tête, 8 octets][JSON][points de 8 octets : x, y, z en cm (int16, relatifs à la tuile), éclairage, classe].
"""
import json, math, sys, time
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree

VERSION = 2
_REL = "unity/F1Twin/Assets/StreamingAssets"
_PARENT = Path(__file__).resolve().parent.parent  # racine du dépôt
SCENE = _PARENT / _REL if (_PARENT / _REL).exists() else Path.home() / "f1_twin_ws" / _REL
OUT = Path(__file__).parent / "enregistrements/monde3d.bin"
SOURCES = [SCENE / "monza.csv", SCENE / "monza_osm.txt", SCENE / "raceline.csv"]
TILE = 128
HERBE, PISTE, LIGNE, VIBREUR, DEGAGEMENT, MURET, MUR, TOIT, MUR_GRIS, TOIT_GRIS, FEUILLE, TRONC, ROUTE, EAU, PANNEAU = range(15)
SUN = np.array([-0.557, -0.321, 0.766])       # vers le soleil (TwinBootstrap : Euler(50, -30, 0)), repère ROS
rng = np.random.default_rng(1)
clouds = []                                   # (xyz, éclairage 0..1, classe)


class UnityRandom:
    """Générateur de UnityEngine.Random (xorshift128), pour retrouver la forme exacte de chaque houppier."""
    def __init__(self, seed):
        s = [seed & 0xFFFFFFFF]
        for _ in range(3):
            s.append((s[-1] * 1812433253 + 1) & 0xFFFFFFFF)
        self.s = s

    def next(self):
        x, y, z, w = self.s
        t = (x ^ (x << 11)) & 0xFFFFFFFF
        n = w ^ (w >> 19) ^ t ^ (t >> 8)
        self.s = [y, z, w, n]
        return n

    def value(self):
        return (self.next() & 0x7FFFFF) / 8388607.0

    def range(self, a, b):
        v = self.value()
        return v * a + (1 - v) * b


def add(p, n, cls, noise=0.06, tint=1.0):
    if len(p):
        light = (0.5 + 0.5 * np.clip(n @ SUN, 0, 1)) * tint * (1 + noise * rng.standard_normal(len(p)))
        clouds.append((p, np.clip(light, 0, 1), np.broadcast_to(np.uint8(cls), len(p))))


def density(d):
    """Points par m² relatifs, selon la distance à la piste : 1 au bord, moins au loin."""
    return np.minimum(1.0, (45 / np.maximum(d, 1.0)) ** 1.3)


def tris(a, b, c, dens, cls, nrm=None, **k):
    """Points répartis sur des triangles, `dens` points par m² (nombre ou tableau)."""
    cr = np.cross(b - a, c - a)
    s = np.linalg.norm(cr, axis=1)
    m = s / 2 * dens
    i = np.repeat(np.arange(len(a)), np.floor(m + rng.random(len(a))).astype(int))
    j = np.arange(len(i)) + rng.random()      # suite R2 : répartition régulière, sans paquets ni trous
    r, t = np.sqrt((j * 0.7548776662) % 1)[:, None], ((j * 0.5698402910) % 1)[:, None]
    nn = (cr / np.maximum(s, 1e-9)[:, None] if nrm is None else nrm)[i]
    tint = k.pop("tint", 1.0)
    add(a[i] * (1 - r) + b[i] * r * (1 - t) + c[i] * r * t, nn, cls, tint=tint if np.isscalar(tint) else tint[i], **k)


def quads(a, b, c, d, dens, cls, nrm=None, **k):
    two = lambda v: v if v is None or np.isscalar(v) else np.concatenate([v, v])
    k = {n: two(v) for n, v in k.items()}
    tris(np.r_[a, a], np.r_[b, c], np.r_[c, d], two(dens), cls, two(nrm), **k)


def up(n):
    return np.tile([0.0, 0.0, 1.0], (n, 1))


def z3(p, z):
    return np.c_[p, np.broadcast_to(z, len(p))]


def inside(poly, p):
    x, y = p.T
    ok = np.zeros(len(p), bool)
    a, b = poly, np.roll(poly, -1, 0)
    for (x0, y0), (x1, y1) in zip(a, b):
        if y0 != y1:
            ok ^= ((y0 > y) != (y1 > y)) & (x < (x1 - x0) * (y - y0) / (y1 - y0) + x0)
    return ok


def fill(poly, z, dens, cls):
    lo, hi = poly.min(0), poly.max(0)
    n = int(np.prod(hi - lo) * dens + rng.random())
    if n:
        p = lo + rng.random((n, 2)) * (hi - lo)
        p = p[inside(poly, p)]
        add(z3(p, z), up(len(p)), cls)


def box(p, t, size, cls, dens=25):
    """Boîte centrée en p (x, y, z), largeur (travers), hauteur, épaisseur (le long de t)."""
    l = np.array([-t[1], t[0], 0.0]); t = np.array([t[0], t[1], 0.0]); u = np.array([0, 0, 1.0])
    e = [l * size[0] / 2, u * size[1] / 2, t * size[2] / 2]
    for k in range(3):
        n, a, b = e[k], e[(k + 1) % 3], e[(k + 2) % 3]
        for s in (1, -1):
            o = p + s * n
            q = [np.array([o + i * a + j * b]) for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            quads(*q, dens, cls, nrm=np.array([s * n / np.linalg.norm(n)]))


def ground_and_track():
    t = np.genfromtxt(SCENE / "monza.csv", delimiter=",", skip_header=1)
    C = t[:, 1:3]
    d = np.roll(C, -1, 0) - np.roll(C, 1, 0)
    d /= np.linalg.norm(d, axis=1)[:, None]
    left = np.c_[-d[:, 1], d[:, 0]]
    edges = {1: C + left * t[:, 3:4], -1: C - left * t[:, 4:5]}
    nx = lambda a: np.roll(a, -1, 0)

    def strip(a, b, z, dens, cls, **k):
        A, B = z3(a, z), z3(b, z)
        quads(A, B, nx(B), nx(A), dens, cls, nrm=up(len(a)), **k)

    def wall(foot, z0, h, dens, cls, side):
        a, b = z3(foot, z0), z3(foot, z0 + h)
        quads(a, nx(a), nx(b), b, dens, cls, nrm=np.c_[-side * left, np.zeros(len(foot))])

    corner = np.zeros(len(C), bool)
    a, b = np.roll(C, -5, 0) - C, C - np.roll(C, 5, 0)
    ang = np.abs(np.arctan2(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0], (a * b).sum(1)))
    ds = 0.5 * (np.linalg.norm(a, axis=1) + np.linalg.norm(b, axis=1))
    for i in np.flatnonzero(ang / np.maximum(ds, 0.1) > 1 / 400):
        corner[(i + np.arange(-15, 16)) % len(C)] = True

    strip(edges[1], edges[-1], 0, 8, PISTE)
    seg = np.linalg.norm(nx(C) - C, axis=1)
    s = np.r_[0, np.cumsum(seg)[:-1]]
    for side, e in edges.items():
        out = lambda x: e + side * left * x
        strip(out(-0.2), e, 0.008, 28, LIGNE)
        red = (np.floor(s / 2) % 2 == 0)      # blocs plus longs que dans Unity (1 m) pour rester lisibles en points
        w = np.where(corner & nx(corner), 1.0, 0.0)
        strip(e, out(1.2), 0.012, 22 * w * red, VIBREUR)
        strip(e, out(1.2), 0.012, 22 * w * ~red, LIGNE)
        strip(out(1.2), out(7), 0.004, 5, DEGAGEMENT)
        for k in range(2):
            wall(out(7.2), 0.45 + 0.35 * k, 0.28, 22, MURET, side)
        wall(out(7.6), 0, 1.0, 14, MURET, side)

    # portique de départ
    half = np.linalg.norm(edges[1][0] - edges[-1][0]) / 2 + 3
    for sd in (1, -1):
        box(np.r_[C[0] + sd * left[0] * half, 4], d[0], (0.6, 8, 0.6), PANNEAU)
    box(np.r_[C[0], 8], d[0], (2 * half + 0.6, 1.2, 0.8), PANNEAU)

    # panneaux 150 / 100 / 50 m
    r = np.genfromtxt(SCENE / "raceline.csv", delimiter=",", skip_header=1)
    S, P, V, AX = r[:, 0], r[:, 1:3], r[:, 5], r[:, 6]
    near = cKDTree(C)
    for i in range(1, len(S)):
        if not (AX[i] < -15 and AX[i - 1] >= -15):
            continue
        e = i
        while e < len(S) - 1 and AX[e] < -5:
            e += 1
        if V[i] - V[e] < 25:
            continue
        for back in (150, 100, 50):
            k = e
            while k > 0 and S[k] > S[e] - back:
                k -= 1
            ci = near.query(P[k])[1]
            pos = edges[1][ci] + left[ci] * 8.5
            box(np.r_[pos, 0.6], d[ci], (0.12, 1.2, 0.12), PANNEAU, 60)
            box(np.r_[pos, 1.7], d[ci], (1.4, 1.0, 0.06), LIGNE, 120)
    return C, near


def grass(near):
    lo, hi = near.data.min(0) - 450, near.data.max(0) + 450
    p = lo + rng.random((int(np.prod(hi - lo) * 0.8), 2)) * (hi - lo)
    d = near.query(p)[0]
    p = p[(d > 13.5) & (rng.random(len(p)) < np.minimum(1, (40 / d) ** 1.8))]
    add(z3(p, -0.05), up(len(p)), HERBE, noise=0.12)


def osm(near):
    cat = dict(grandstand=1, industrial=1, commercial=1, service=1, garage=1, garages=1, shed=1, roof=1, farm=1)
    rnd = UnityRandom(11)
    trees = []
    for line in open(SCENE / "monza_osm.txt"):
        f = line.split()
        if not f:
            continue
        if f[0] == "T":
            k = rnd.next() % 3
            trees.append([float(v) for v in f[1:5]] + [k, rnd.range(0, 30), rnd.range(0, 360)] + [rnd.value() for _ in range(12)])
            continue
        p = np.array(f[3 if f[0] in "BR" else 1:], float)
        p = p[:len(p) // 2 * 2].reshape(-1, 2)
        dist = near.query(p)[0].min()
        k = float(density(dist))
        if f[0] == "B":
            h, grey = float(f[1]), f[2] in cat
            q = np.roll(p, -1, 0)
            area = (p[:, 0] * q[:, 1] - q[:, 0] * p[:, 1]).sum()
            e = (q - p) * (1 if area > 0 else -1)
            n = np.c_[e[:, 1], -e[:, 0], np.zeros(len(p))] / np.maximum(np.linalg.norm(e, axis=1), 1e-9)[:, None]
            quads(z3(p, 0), z3(q, 0), z3(q, h), z3(p, h), max(0.15, 8 * k), MUR_GRIS if grey else MUR, nrm=n)
            fill(p, h, max(0.15, 5 * k), TOIT_GRIS if grey else TOIT)
        elif f[0] == "G":
            fill(p, 0.02, max(0.02, 0.25 * k), HERBE)
        elif f[0] == "W":
            fill(p, 0.03, max(0.2, 2 * k), EAU)
        elif f[0] == "R" and len(p) > 1:
            road(p, float(f[1]), float(f[2]), near)
    forest(np.array(trees), near)


def road(p, width, bank, near):
    n = len(p)
    t = p[np.minimum(np.arange(n) + 1, n - 1)] - p[np.maximum(np.arange(n) - 1, 0)]
    t /= np.maximum(np.linalg.norm(t, axis=1), 1e-9)[:, None]
    l = np.c_[-t[:, 1], t[:, 0]] * width / 2
    hl, hr = np.zeros(n), np.zeros(n)
    if bank > 0 and n > 2:
        a, b = p[1:-1] - p[:-2], p[2:] - p[1:-1]
        ang = np.degrees(np.arctan2(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0], (a * b).sum(1)))      # > 0 : virage à gauche
        k = np.clip(np.abs(ang) / np.maximum(0.5 * (np.linalg.norm(a, axis=1) + np.linalg.norm(b, axis=1)), 1) * 12, 0, 1) * bank
        hl[1:-1], hr[1:-1] = np.where(ang < 0, k, 0), np.where(ang < 0, 0, k)
    L, R = z3(p + l, 0.04 + hl), z3(p - l, 0.04 + hr)
    dens = np.maximum(0.1, 1.6 * density(near.query((p[1:] + p[:-1]) / 2)[0]))
    quads(L[:-1], R[:-1], R[1:], L[1:], dens, ROUTE)


def forest(T, near):
    g = (1 + math.sqrt(5)) / 2
    ico = np.array([[-1, g, 0], [1, g, 0], [-1, -g, 0], [1, -g, 0], [0, -1, g], [0, 1, g], [0, -1, -g], [0, 1, -g],
                    [g, 0, -1], [g, 0, 1], [-g, 0, -1], [-g, 0, 1]])
    ico /= np.linalg.norm(ico[0])
    I = np.array([0,11,5, 0,5,1, 0,1,7, 0,7,10, 0,10,11, 1,5,9, 5,11,4, 11,10,2, 10,7,6, 7,1,8,
                  3,9,4, 3,4,2, 3,2,6, 3,6,8, 3,8,9, 4,9,5, 2,4,11, 6,2,10, 8,6,7, 9,8,1]).reshape(-1, 3)
    xy, h, r, kind = T[:, :2], T[:, 2], T[:, 3], T[:, 4].astype(int)
    ax, ay = np.radians(T[:, 5]), np.radians(T[:, 6])
    sy = np.minimum(r * 1.25, h * 0.45)
    v = ico[None] * np.c_[r, sy, r][:, None]                                    # repère Unity (x droite, y haut, z avant)
    c, s = np.cos(ax)[:, None], np.sin(ax)[:, None]
    y, z = c * v[..., 1] - s * v[..., 2], s * v[..., 1] + c * v[..., 2]         # Euler(x, y, 0) = Ry * Rx
    c, s = np.cos(ay)[:, None], np.sin(ay)[:, None]
    x, z = c * v[..., 0] + s * z, -s * v[..., 0] + c * z
    f = 0.85 + 0.3 * T[:, 7:19]
    W = np.stack([z * f + xy[:, :1], -x * f + xy[:, 1:2], y * f + (h - sy)[:, None]], -1)       # -> repère ROS
    k = density(near.query(xy)[0])
    a, b, cc = (W[:, I[:, j]] for j in range(3))
    n = np.cross(b - a, cc - a)
    n /= np.maximum(np.linalg.norm(n, axis=2), 1e-9)[..., None]
    mid = (a + b + cc) / 3 - np.c_[xy, h - sy][:, None]
    n *= np.sign((n * mid).sum(2))[..., None]
    rep = lambda q: np.repeat(q, 20)
    tint = rep(np.array([0.92, 1.05, 0.8])[kind] * (1 + 0.08 * rng.standard_normal(len(T))))
    tris(a.reshape(-1, 3), b.reshape(-1, 3), cc.reshape(-1, 3), rep(np.maximum(0.14, 4.5 * k)), FEUILLE, n.reshape(-1, 3), noise=0.12, tint=tint)
    m = k > 0.12
    q, tr, th = xy[m], (0.18 + 0.02 * h)[m], (h * 0.55)[m]
    for j in range(6):
        d0, d1 = (np.array([-math.sin(w), math.cos(w)]) * [-1, -1] for w in (j * math.pi / 3, (j + 1) * math.pi / 3))
        lo, hi = q + d0 * tr[:, None], q + d1 * tr[:, None]
        nn = np.tile(np.r_[(d0 + d1) / np.linalg.norm(d0 + d1), 0], (len(q), 1))
        quads(z3(lo, 0), z3(hi, 0), z3(hi, th), z3(lo, th), 5 * k[m], TRONC, nrm=nn)


def main():
    t0 = time.time()
    C, near = ground_and_track()
    grass(near)
    osm(near)
    p = np.concatenate([c[0] for c in clouds]); light = np.concatenate([c[1] for c in clouds]); cls = np.concatenate([c[2] for c in clouds])
    o = rng.permutation(len(p)); p, light, cls = p[o], light[o], cls[o]
    k = np.floor(p[:, :2] / TILE).astype(np.int32)
    o = np.lexsort((k[:, 1], k[:, 0])); p, light, cls, k = p[o], light[o], cls[o], k[o]
    cut = np.r_[0, np.flatnonzero(np.any(np.diff(k, axis=0), axis=1)) + 1, len(p)]
    a = np.zeros(len(p), np.dtype([("q", "<i2", 3), ("h", "u1"), ("on", "u1")]))
    a["q"][:, :2] = np.round((p[:, :2] - (k * TILE + TILE / 2)) * 100)
    a["q"][:, 2] = np.round(p[:, 2] * 100)
    a["h"], a["on"] = light * 255, cls
    head = json.dumps(dict(n=len(p), tile=TILE, version=VERSION, counts=np.bincount(cls, minlength=15).tolist(),
                           tiles=[[int(k[s][0]) * TILE + TILE // 2, int(k[s][1]) * TILE + TILE // 2, int(s), int(e - s)] for s, e in zip(cut, cut[1:])])).encode()
    head += b" " * (-len(head) % 8)
    tmp = OUT.with_suffix(".tmp")
    tmp.write_bytes(len(head).to_bytes(8, "little") + head + a.tobytes())
    tmp.replace(OUT)
    print(f"{len(p)} points, {len(cut) - 1} tuiles, {OUT.stat().st_size / 1e6:.1f} Mo, {time.time() - t0:.1f} s", np.bincount(cls, minlength=15).tolist())


def fresh():
    return OUT.exists() and OUT.stat().st_mtime > max(p.stat().st_mtime for p in [*SOURCES, Path(__file__)])


if __name__ == "__main__":
    if "--si-besoin" not in sys.argv or not fresh():
        main()
