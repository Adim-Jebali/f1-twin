#!/usr/bin/env python3
"""Rend un plan 1920x1080 à 30 images/s à partir d'un flux enregistré par enregistrer.py (Firefox invisible, une capture par image).

  rendre.py flux.pkl sortie.mp4 --vue map|cloud|car|cam [--camera suivi|dessus|circuit] [--debut 40] [--duree 14] [--plein] [--gps]
--debut : secondes depuis le début du flux. --plein : la vue 3D seule, plein cadre. --gps : montre le clic sur le bouton GPS.
"""
import argparse, asyncio, base64, json, pickle, re, struct, subprocess, threading, urllib.request
from pathlib import Path
import tornado.ioloop, tornado.web

ICI = Path(__file__).resolve().parent
WEB = ICI.parents[1] / "web"
FPS, ECHELLE = 30, 1.2


def serve(rec, port, dash):
    blob = b"".join(struct.pack("<IId", len(d), txt, t) + d for t, d, txt in
                    ((t, m.encode() if isinstance(m, str) else m, isinstance(m, str)) for t, m in rec["messages"] if t is not None))

    class Page(tornado.web.RequestHandler):
        def get(self):
            h = (WEB / "index.html").read_text()
            self.write(h.replace('<script src="car3d.js">', '<script src="film.js"></script><script src="car3d.js">'))

    class Flux(tornado.web.RequestHandler):
        def get(self):
            self.write(blob)

    class Film(tornado.web.RequestHandler):
        def get(self):
            self.set_header("Content-Type", "text/javascript; charset=utf-8"); self.write((ICI / "film.js").read_text())

    class Api(tornado.web.RequestHandler):      # référence et nuages : ceux du vrai serveur
        def get(self, p):
            with urllib.request.urlopen(f"http://127.0.0.1:{dash}/api/{p}") as r:
                self.set_header("Content-Type", r.headers["Content-Type"]); self.write(r.read())

    def run():
        asyncio.set_event_loop(asyncio.new_event_loop())
        tornado.web.Application([(r"/", Page), (r"/flux", Flux), (r"/film.js", Film), (r"/api/(\w+)", Api),
                                 (r"/(.*)", tornado.web.StaticFileHandler, dict(path=str(WEB)))]).listen(port, "127.0.0.1")
        tornado.ioloop.IOLoop.current().start()
    threading.Thread(target=run, daemon=True).start()


class Firefox:
    def __init__(self, port=4455):
        self.p = subprocess.Popen(["nice", "-n", "5", "geckodriver", "--port", str(port), "--log", "error"])
        self.u = f"http://127.0.0.1:{port}/session"
        opts = {"args": ["-headless", "--width=1920", "--height=1080"],
                "prefs": {"layout.css.devPixelsPerPx": str(ECHELLE), "webgl.force-enabled": True, "privacy.reduceTimerPrecision": False}}
        for _ in range(60):
            try:
                self.id = self.rq("POST", "", {"capabilities": {"alwaysMatch": {"browserName": "firefox", "moz:firefoxOptions": opts}}})["sessionId"]
                break
            except urllib.error.URLError as e:
                if hasattr(e, "read"):
                    raise RuntimeError(e.read().decode())
                __import__("time").sleep(0.3)
        self.rq("POST", "/timeouts", {"script": 120000})

    def rq(self, m, path, body=None):
        base = self.u + (f"/{self.id}" if hasattr(self, "id") else "")
        r = urllib.request.Request(base + path, None if body is None else json.dumps(body).encode(), {"Content-Type": "application/json"}, method=m)
        with urllib.request.urlopen(r, timeout=180) as f:
            v = json.load(f)["value"]
        if isinstance(v, str) and v.startswith("ERREUR"):
            raise RuntimeError(v)
        return v

    def js(self, code, *a):
        return self.rq("POST", "/execute/async", {"script": "const done=arguments[arguments.length-1],A=arguments;(async()=>{" + code + "})().then(done,e=>done('ERREUR '+e+e.stack))", "args": list(a)})

    def close(self):
        try:
            self.rq("DELETE", "")
        finally:
            self.p.terminate()


def main():
    a = argparse.ArgumentParser()
    a.add_argument("flux"); a.add_argument("sortie"); a.add_argument("--vue", default="map"); a.add_argument("--camera", default="suivi")
    a.add_argument("--debut", type=float, default=35); a.add_argument("--duree", type=float, default=14)
    a.add_argument("--plein", action="store_true"); a.add_argument("--gps", action="store_true")
    a.add_argument("--port", type=int, default=5183); a.add_argument("--dash", type=int, default=5181); a.add_argument("--image", action="store_true")
    a = a.parse_args()
    rec = pickle.load(open(a.flux, "rb"))
    serve(rec, a.port, a.dash)
    fx, enc = Firefox(), None
    try:
        fx.rq("POST", "/window/rect", {"width": 1920, "height": 1080})
        fx.rq("POST", "/url", {"url": f"http://127.0.0.1:{a.port}/?vue={a.vue}"})
        W, H = 1920, 1080      # fenêtre ajustée jusqu'à ce que la page fasse exactement 1920x1080 pixels réels
        for _ in range(6):
            w, h = fx.js("await window.Film.ready; await new Promise(r=>setTimeout(r,250)); return [innerWidth, innerHeight]")
            if (w, h) == (1600, 900):
                break
            W, H = W + 1600 - w, H + 900 - h
            fx.rq("POST", "/window/rect", {"width": W, "height": H})
        t0 = next(t for t, _ in rec["messages"] if t is not None) + a.debut
        n = 1 if a.image else round(a.duree * FPS)
        print("page", fx.js("""await new Promise(r=>setTimeout(r,500)); document.documentElement.style.overflow='hidden';
            const st=document.createElement('style'); st.textContent='*{transition:none!important;animation:none!important;scrollbar-width:none!important}#setupNote{display:none!important}'+(A[2]?'header,aside,.traces,.cl.top,.hint{visibility:hidden!important}.stage,#v-cloud{z-index:9;position:fixed!important;inset:0!important;height:100vh!important;width:100vw!important;border:0!important;border-radius:0!important}':''); document.head.append(st);
            await window.Film.setup(A[0],A[1]);
            const g=document.createElement('canvas').getContext('webgl'),x=g&&g.getExtension('WEBGL_debug_renderer_info'); return [innerWidth,innerHeight,devicePixelRatio,g&&g.getParameter(x?x.UNMASKED_RENDERER_WEBGL:g.RENDERER)].join(' ')""",
            t0 - 1 / FPS, a.camera if a.vue == "cloud" else None, a.plein))
        if not a.image:
            enc = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "image2pipe", "-c:v", "png", "-r", str(FPS), "-i", "-", "-vf", "scale=1920:1080:flags=lanczos,format=yuv420p",
                                    "-c:v", "libx264", "-preset", "slow", "-crf", "17", "-maxrate", "16M", "-bufsize", "32M", "-colorspace", "bt709", "-movflags", "+faststart", a.sortie], stdin=subprocess.PIPE)
        for i in range(n):
            t = t0 + i / FPS
            cur = None
            if a.gps:
                for te, _ in rec["events"]:      # le pointeur arrive en 1,2 s, clique à l'instant réel de la commande, repart
                    if te - 1.6 < t < te + 1.4:
                        cur = [min(1, max(0, (t - te + 1.6) / 1.2)), max(0, 1 - abs(t - te) / 0.3)]
            e = fx.js("""await window.Film.frame(A[0]); const c=document.getElementById('film-c'); if(A[1]){const b=document.getElementById('gpsB').getBoundingClientRect(),u=1-(1-A[1][0])**3,x=b.left+b.width*.6,y=b.top+b.height*.6; window.Film.cursor(x-260*(1-u),y+180*(1-u),A[1][1]);} else if(c) c.remove(); return ''""", t, cur)
            if e:
                raise RuntimeError(e)
            png = base64.b64decode(fx.rq("GET", "/screenshot"))
            if a.image:
                Path(a.sortie).write_bytes(png)
            else:
                enc.stdin.write(png)
            if i % 60 == 0:
                print(i, "/", n, flush=True)
        print("textes sans traduction :", fx.js("return [...window.Film.missing]"))
    finally:
        if enc:
            enc.stdin.close(); enc.wait()
        fx.close()


main()
