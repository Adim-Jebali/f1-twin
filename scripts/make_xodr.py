#!/usr/bin/env python3
"""Génère data/monza.xodr (OpenDRIVE 1.4) depuis data/monza.csv pour le mode OpenDRIVE autonome de CARLA.

- Ligne de référence = ligne centrale, découpée en arcs (courbure constante par tronçon de ~step m).
  Chaque géométrie porte ses propres x, y, hdg (pris sur la piste réelle) : pas de dérive, boucle fermée.
- Une voie à gauche (largeur w_left) et une à droite (w_right), type driving ; largeur interpolée
  linéairement par tronçon (enregistrements <width> successifs).
- Piste plate (simplification du plan) ; la route est sa propre successeur (circuit fermé).
Repère : x, y de monza.csv (y vers la gauche). CARLA inverse y en interne (repère main gauche d'Unreal).
"""
import argparse
import pathlib

import numpy as np
import pandas as pd

ROOT = pathlib.Path(__file__).resolve().parents[1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--track", default=str(ROOT / "data/monza.csv"))
    ap.add_argument("--out", default=str(ROOT / "data/monza.xodr"))
    ap.add_argument("--step", type=float, default=6.0, help="longueur des tronçons [m]")
    a = ap.parse_args()

    tr = pd.read_csv(a.track)
    x, y = tr.x.to_numpy(), tr.y.to_numpy()
    seg = np.hypot(np.diff(np.r_[x, x[0]]), np.diff(np.r_[y, y[0]]))
    s = np.r_[0.0, np.cumsum(seg)]
    L = s[-1]
    xs, ys = np.r_[x, x[0]], np.r_[y, y[0]]
    n = int(round(L / a.step))
    sk = np.linspace(0.0, L, n + 1)
    X, Y = np.interp(sk, s, xs), np.interp(sk, s, ys)
    # cap aux nœuds : direction moyenne des cordes adjacentes (lisse et continu)
    dx, dy = np.diff(X), np.diff(Y)
    chord_hdg = np.arctan2(dy, dx)
    hdg = np.empty(n + 1)
    hdg[1:-1] = chord_hdg[:-1] + 0.5 * np.angle(np.exp(1j * (chord_hdg[1:] - chord_hdg[:-1])))
    hdg[0] = hdg[-1] = chord_hdg[-1] + 0.5 * np.angle(np.exp(1j * (chord_hdg[0] - chord_hdg[-1])))
    chord = np.hypot(dx, dy)
    # arc par tronçon passant exactement par les deux nœuds (position continue) :
    # theta = écart cap de départ / corde, k = 2 sin(theta) / corde, longueur = corde * theta / sin(theta)
    theta = np.angle(np.exp(1j * (chord_hdg - hdg[:-1])))
    curv = 2.0 * np.sin(theta) / chord
    lengths = np.where(np.abs(theta) > 1e-9, chord * theta / np.where(np.abs(theta) > 1e-9, np.sin(theta), 1), chord)
    wl = np.interp(sk, s, np.r_[tr.w_left, tr.w_left.iloc[0]])
    wr = np.interp(sk, s, np.r_[tr.w_right, tr.w_right.iloc[0]])
    total = float(lengths.sum())

    geo, wl_rec, wr_rec = [], [], []
    so = 0.0
    for i in range(n):
        geo.append(f'      <geometry s="{so:.4f}" x="{X[i]:.4f}" y="{Y[i]:.4f}" hdg="{hdg[i]:.6f}" '
                   f'length="{lengths[i]:.4f}"><arc curvature="{curv[i]:.8f}"/></geometry>')
        bl = (wl[i + 1] - wl[i]) / lengths[i]
        br = (wr[i + 1] - wr[i]) / lengths[i]
        wl_rec.append(f'              <width sOffset="{so:.4f}" a="{wl[i]:.4f}" b="{bl:.6f}" c="0" d="0"/>')
        wr_rec.append(f'              <width sOffset="{so:.4f}" a="{wr[i]:.4f}" b="{br:.6f}" c="0" d="0"/>')
        so += lengths[i]

    xodr = f'''<?xml version="1.0" encoding="UTF-8"?>
<OpenDRIVE>
  <header revMajor="1" revMinor="4" name="Monza" version="1.0" north="0" south="0" east="0" west="0">
    <geoReference><![CDATA[+proj=tmerc +lat_0=45.6156 +lon_0=9.2811 +k=1 +x_0=0 +y_0=0 +datum=WGS84 +units=m +no_defs]]></geoReference>
  </header>
  <road name="Monza" length="{total:.4f}" id="1" junction="-1">
    <link><predecessor elementType="road" elementId="1" contactPoint="end"/>
          <successor elementType="road" elementId="1" contactPoint="start"/></link>
    <type s="0" type="motorway"><speed max="400" unit="km/h"/></type>
    <planView>
{chr(10).join(geo)}
    </planView>
    <elevationProfile><elevation s="0" a="0" b="0" c="0" d="0"/></elevationProfile>
    <lateralProfile/>
    <lanes>
      <laneSection s="0">
        <left>
          <lane id="1" type="driving" level="false">
            <link/>
{chr(10).join(wl_rec)}
            <roadMark sOffset="0" type="solid" weight="standard" color="white" width="0.2"/>
          </lane>
        </left>
        <center>
          <lane id="0" type="none" level="false"><roadMark sOffset="0" type="none"/></lane>
        </center>
        <right>
          <lane id="-1" type="driving" level="false">
            <link/>
{chr(10).join(wr_rec)}
            <roadMark sOffset="0" type="solid" weight="standard" color="white" width="0.2"/>
          </lane>
        </right>
      </laneSection>
    </lanes>
  </road>
</OpenDRIVE>
'''
    pathlib.Path(a.out).write_text(xodr)
    # contrôle : intégration des arcs depuis chaque départ -> écart à l'extrémité suivante
    err = []
    for i in range(n):
        k, l, h = curv[i], lengths[i], hdg[i]
        if abs(k) < 1e-9:
            ex, ey = X[i] + l * np.cos(h), Y[i] + l * np.sin(h)
        else:
            ex = X[i] + (np.sin(h + k * l) - np.sin(h)) / k
            ey = Y[i] - (np.cos(h + k * l) - np.cos(h)) / k
        err.append(np.hypot(ex - X[i + 1], ey - Y[i + 1]))
    print(f"{a.out} : {n} arcs, longueur {total:.1f} m, discontinuité max entre arcs {max(err) * 100:.1f} cm")


if __name__ == "__main__":
    main()
