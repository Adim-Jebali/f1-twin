#!/usr/bin/env python3
"""Enregistre le flux réel du dashboard (états, LiDAR, caméra, U-Net) pour le rendu de rendre.py.

  enregistrer.py sortie.pkl --duree 120 [--unet] [--couper 12 --retablir 27] [--port 5180]
--couper et --retablir envoient la même commande que le bouton GPS, à ces instants (en secondes).
"""
import argparse, asyncio, json, pickle, time
from tornado.websocket import websocket_connect


async def main():
    a = argparse.ArgumentParser()
    a.add_argument("sortie"); a.add_argument("--duree", type=float, default=120); a.add_argument("--port", type=int, default=5180)
    a.add_argument("--unet", action="store_true"); a.add_argument("--couper", type=float); a.add_argument("--retablir", type=float)
    a = a.parse_args()
    ws = await websocket_connect(f"ws://127.0.0.1:{a.port}/ws", max_message_size=1 << 26)
    await ws.write_message(json.dumps(dict(cam=True, lidar=True)))
    if a.unet:
        await ws.write_message('{"unet":true}')
    await asyncio.sleep(0)
    out, events, t0, last = [], [], time.time(), None
    todo = [(t, on) for t, on in ((a.couper, False), (a.retablir, True)) if t is not None]
    try:
        while time.time() - t0 < a.duree:
            m = await ws.read_message()
            if m is None:
                break
            if isinstance(m, str):
                last = json.loads(m).get("t", last)
            out.append((last, m))
            if todo and time.time() - t0 > todo[0][0]:
                on = todo.pop(0)[1]
                await ws.write_message(json.dumps(dict(gps=on)))
                events.append((last, on)); print("GPS", "rétabli" if on else "coupé", "à t =", last, flush=True)
    finally:
        if any(on for _, on in todo) and events:      # arrêt anticipé : ne jamais laisser le GPS coupé
            await ws.write_message('{"gps":true}'); await asyncio.sleep(1)
        pickle.dump(dict(messages=out, events=events), open(a.sortie, "wb"))
    n = {k: sum(isinstance(m, bytes) and m[0] == k for _, m in out) for k in (1, 2, 3)}
    print(f"{len(out)} messages, caméra {n[1]}, U-Net {n[2]}, balayages {n[3]}, t = {out[0][0]} à {out[-1][0]}")

asyncio.run(main())
