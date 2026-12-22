#!/usr/bin/env python3
"""Environnement réel de Monza depuis OpenStreetMap (© contributeurs OSM, licence ODbL).

Entrée  : data/osm/monza_osm_raw.json (Overpass : raceways, bâtiments, bois, prairies, eau, routes)
Sortie  : unity/F1Twin/Assets/StreamingAssets/monza_osm.txt, dans le repère de data/monza.csv.

Recalage : les tronçons OSM du circuit GP sont recalés par ICP (rotation, translation, miroir testé)
sur la ligne médiane du jumeau ; la même transformation est appliquée à tous les objets.

Format texte (une entité par ligne, coordonnées x y en mètres) :
  B hauteur type x y x y ...     bâtiment (polygone extrudé)
  T x y hauteur rayon            arbre (semé dans les bois OSM, hors piste)
  G x y x y ...                  prairie / pelouse
  W x y x y ...                  eau
  R largeur devers x y x y ...   route ou piste annexe (devers = surélévation du bord extérieur, m)
"""
import json
import sys
from pathlib import Path

import numpy as np
from matplotlib.path import Path as MplPath
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from build_monza_data import register  # noqa: E402

GP_NAMES = {"Rettifilo di partenza", "Variante del Rettifilo", "Curva Biassono", "Variante della Roggia",
            "Lesmo 1", "Lesmo 2", "Curva del Serraglio", "Variante Ascari", "Curva Alboreto"}
HEIGHT = {"grandstand": 11, "house": 7, "detached": 7, "residential": 10, "apartments": 16, "terrace": 9,
          "industrial": 9, "commercial": 10, "garage": 3, "garages": 3, "shed": 3, "service": 4, "farm": 6,
          "roof": 5, "yes": 6}


def main():
    raw = json.load(open(ROOT / "data/osm/monza_osm_raw.json"))
    nodes = {e["id"]: (e["lat"], e["lon"]) for e in raw["elements"] if e["type"] == "node"}
    ways = {e["id"]: e for e in raw["elements"] if e["type"] == "way"}
    lat0, lon0 = 45.62, 9.285
    kx, ky = np.cos(np.radians(lat0)) * 111320.0, 110540.0

    def xy(way):
        pts = [nodes[n] for n in way["nodes"] if n in nodes]
        return np.array([((lo - lon0) * kx, (la - lat0) * ky) for la, lo in pts])

    # --- recalage OSM -> repère du jumeau
    track = np.loadtxt(ROOT / "data/monza.csv", delimiter=",", skiprows=1)
    C = track[:, 1:3]
    gp = []
    for w in ways.values():
        if w.get("tags", {}).get("name") in GP_NAMES and w["tags"].get("highway") == "raceway":
            p = xy(w)
            for a, b in zip(p[:-1], p[1:]):  # densifie tous les 2 m
                k = max(int(np.linalg.norm(b - a) / 2), 1)
                gp += [a + (b - a) * i / k for i in range(k)]
    gp = np.array(gp)
    P, _ = register(gp, C)
    A = np.linalg.lstsq(np.c_[gp, np.ones(len(gp))], P, rcond=None)[0]  # transformation affine exacte (rigide ± miroir)
    tree_c = cKDTree(C)
    err = tree_c.query(P)[0]
    print(f"Recalage OSM -> jumeau : écart moyen {err.mean():.2f} m, max {err.max():.2f} m ({len(gp)} points)")

    def T(p):
        return np.c_[p, np.ones(len(p))] @ A

    def split_off_track(p, clear):
        """Coupe une polyligne là où elle passe à moins de `clear` m de la ligne médiane (évite de recouvrir la piste GP)."""
        far = tree_c.query(p)[0] > clear
        parts, cur = [], []
        for q, ok in zip(p, far):
            if ok:
                cur.append(q)
            elif len(cur) >= 2:
                parts.append(np.array(cur)); cur = []
            else:
                cur = []
        if len(cur) >= 2:
            parts.append(np.array(cur))
        return parts

    def fmt(p):
        return " ".join(f"{v:.1f}" for v in p.ravel())

    out, n_b, n_r = [], 0, 0
    woods, grass = [], []
    for w in ways.values():
        t = w.get("tags", {})
        if len(w["nodes"]) < 2:
            continue
        p = T(xy(w))
        if len(p) < 2:
            continue
        closed = w["nodes"][0] == w["nodes"][-1]
        if "building" in t and closed and len(p) >= 4:
            if tree_c.query(p)[0].min() < 14:  # rien sur la piste
                continue
            h = float(t.get("height", "0").split()[0] or 0) if t.get("height", "").replace(".", "").isdigit() else 0
            if not h and t.get("building:levels", "").isdigit():
                h = 3.2 * int(t["building:levels"]) + 1
            h = h or HEIGHT.get(t["building"], 6)
            out.append(f"B {h:.1f} {t['building']} {fmt(p[:-1])}")
            n_b += 1
        elif t.get("landuse") == "forest" or t.get("natural") == "wood":
            if closed:
                woods.append(p)
        elif t.get("landuse") in ("grass", "meadow") and closed:
            grass.append(p)
            out.append(f"G {fmt(p[:-1])}")
        elif t.get("natural") == "water" and closed:
            out.append(f"W {fmt(p[:-1])}")
        elif t.get("highway") == "raceway" and t.get("name") not in GP_NAMES and t.get("area") != "yes":
            if tree_c.query(p)[0].max() < 4:  # tronçon confondu avec le GP
                continue
            name = t.get("name") or ""
            bank = 3.5 if "Sopraelevata" in name else 0.0  # virages relevés de l'anneau de vitesse
            width = 12.0 if "Pit" in name else 10.0
            for part in split_off_track(p, 8.0 + width / 2):
                out.append(f"R {width:.0f} {bank:.1f} {fmt(part)}")
                n_r += 1
        elif t.get("highway") in ("service", "unclassified", "tertiary", "secondary", "residential"):
            width = {"secondary": 9, "tertiary": 8, "residential": 6, "unclassified": 6}.get(t["highway"], 4)
            for part in split_off_track(p, 8.0 + width / 2):
                out.append(f"R {width} 0 {fmt(part)}")
                n_r += 1

    # bois en multipolygones : on prend les anneaux extérieurs
    for e in raw["elements"]:
        if e["type"] == "relation" and (e.get("tags", {}).get("landuse") == "forest" or e.get("tags", {}).get("natural") == "wood"):
            for m in e.get("members", []):
                if m["type"] == "way" and m.get("role") == "outer" and m["ref"] in ways:
                    p = T(xy(ways[m["ref"]]))
                    if len(p) >= 4:
                        woods.append(p)

    # --- arbres semés dans les bois OSM (Parco di Monza), hors piste, hors bâtiments
    rng = np.random.default_rng(7)
    trees = []
    for p in woods:
        poly = MplPath(p)
        lo, hi = p.min(0), p.max(0)
        area = abs(0.5 * np.sum(p[:-1, 0] * p[1:, 1] - p[1:, 0] * p[:-1, 1]))
        k = int(min(area / 140.0, 4000))
        if k < 1:
            continue
        cand = lo + rng.random((k * 2, 2)) * (hi - lo)
        cand = cand[poly.contains_points(cand)][:k]
        trees.append(cand)
    trees = np.vstack(trees) if trees else np.zeros((0, 2))
    trees = trees[tree_c.query(trees)[0] > 20]
    if len(trees) > 16000:
        trees = trees[rng.choice(len(trees), 16000, replace=False)]
    for x, y in trees:
        out.append(f"T {x:.1f} {y:.1f} {rng.uniform(9, 22):.1f} {rng.uniform(2.5, 5.0):.1f}")

    dst = ROOT / "unity/F1Twin/Assets/StreamingAssets/monza_osm.txt"
    dst.write_text("\n".join(out) + "\n")
    print(f"{n_b} bâtiments, {len(trees)} arbres ({len(woods)} bois), {len(grass)} prairies, {n_r} routes/pistes -> {dst}")


if __name__ == "__main__":
    main()
