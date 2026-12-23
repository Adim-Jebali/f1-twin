'use strict';
// Horloge et flux simulés pour le rendu image par image, interface traduite en anglais. Chargé avant app.js, jamais par le vrai dashboard.
window.Film = (() => {
  const Q = new URLSearchParams(location.search), raf = []; let clock = 1000, sock = null, msgs = [], pos = 0, poses = [], simT = 0;
  performance.now = () => clock;
  window.requestAnimationFrame = f => raf.push(f);
  window.WebSocket = class { constructor() { this.readyState = 1; sock = this; setTimeout(() => this.onopen && this.onopen(), 0); } send() {} };
  Object.defineProperty(document, 'hidden', {get: () => false});

  // ---- anglais
  const D = {
    'F1 autonome': 'Autonomous F1', 'Circuit': 'Track', 'Nuage de points': 'Point cloud', 'Voiture': 'Car', 'Caméra et U-Net': 'Camera & U-Net', 'En direct': 'Recorded lap', 'Connexion': 'Connecting', 'Rejouer le dernier tour': 'Replay last lap',
    'Prévisions': 'Predictions', '1,5 s devant': '1.5 s ahead', "IA d'imitation": 'Imitation AI', 'pilote': 'driving', 'Écart entre les deux': 'Gap between them', 'Erreur mesurée à 1 s': 'Measured error at 1 s',
    "Le MPC est un algorithme de commande, pas une IA. L'IA montre ce qu'elle ferait à sa place.": 'The MPC is a control algorithm, not an AI. The AI shows what it would do instead.',
    "L'IA pilote. Le MPC, un algorithme de commande et non une IA, montre ce qu'il ferait.": 'The AI is driving. The MPC, a control algorithm and not an AI, shows what it would do.',
    'Réglages': 'Setup', 'valeurs du simulateur': 'simulator values', "Réglage par l'IA : pas encore branché.": 'AI-chosen setup: not connected yet.', 'Mode de conduite': 'Driving mode',
    'Appui aéro (ClA)': 'Downforce (ClA)', 'Traînée (CdA)': 'Drag (CdA)', "Part d'appui à l'avant": 'Front downforce share', 'Répartition de frein avant': 'Front brake bias', 'Adhérence au freinage': 'Braking grip', 'Puissance maximale': 'Maximum power', 'Adhérence des pneus (µ)': 'Tyre grip (µ)', 'Masse': 'Mass', 'Appui à 300 km/h (calculé)': 'Downforce at 300 km/h (computed)',
    'MPC qualif': 'MPC qualifying', 'MPC robuste': 'MPC robust', 'MPC sûr': 'MPC safe', 'Hybride': 'Hybrid',
    "Hybride : MPC robuste, vitesse adaptée à l'adhérence estimée en roulant.": 'Hybrid: robust MPC, speed adapted to the grip estimated while driving.', 'Un changement prend effet au passage de la ligne.': 'A change takes effect at the finish line.',
    'Voiture arrêtée par sécurité : rétablis le GPS, puis clique sur un mode pour repartir.': 'Car stopped for safety: restore GPS, then pick a mode to restart.',
    'Position utilisée': 'Position source', 'estimée (EKF)': 'estimated (EKF)', 'exacte (simulateur)': 'exact (simulator)', 'Adhérence utilisée (MPC)': 'Grip used (MPC)', 'Adhérence estimée': 'Estimated grip',
    'Position EKF': 'EKF position', 'Départ': 'Start', 'Derrière': 'Chase', 'Dessus': 'Top', 'Circuit entier': 'Full track', 'Balayage en direct': 'LiDAR scan', "Monde complet d'Unity": 'Full Unity world', 'Carte vue par le LiDAR': 'Map built by LiDAR', 'masquée': 'hidden', 'chargement': 'loading', 'aucun point reçu': 'no points received',
    'Arbres': 'Trees', 'Maisons': 'Houses', 'Toits': 'Roofs', 'Tribunes, hangars': 'Grandstands, sheds', 'Murs et rails': 'Walls and rails', 'Glisser pour tourner, molette pour zoomer': 'Drag to rotate, scroll to zoom',
    'Caméra Unity': 'Unity camera', 'Prédiction du U-Net': 'U-Net prediction', 'Lancer le U-Net': 'Start U-Net', 'Arrêter le U-Net': 'Stop U-Net', 'Démarrage du réseau': 'Network starting',
    'Télémétrie': 'Telemetry', 'Jumeau': 'Digital twin', 'Verstappen au même endroit': 'Verstappen at the same spot', 'Figer': 'Freeze', 'maintenant': 'now', 'Vitesse': 'Speed', 'Accélérateur': 'Throttle', 'Frein': 'Brake', 'Écart VER': 'Gap to VER', 'VER ici': 'VER here',
    'Longitudinal': 'Longitudinal', 'Latéral': 'Lateral', 'Braquage': 'Steering', 'Charge avant': 'Front load', 'Charge arrière': 'Rear load', 'Localisation': 'Localization', 'GPS activé': 'GPS on', 'GPS coupé': 'GPS off', 'Couper le GPS': 'Cut GPS', 'Rétablir le GPS': 'Restore GPS',
    'Sécurité': 'Safety', 'normal': 'normal', '⚠ dégradé': '⚠ degraded', '■ arrêt': '■ stop', 'Relais LiDAR': 'LiDAR backup', 'absent': 'off', 'actif': 'active', 'Erreur de l’EKF': 'EKF error', 'Moyenne sur 10 s': '10 s average',
    'Chrono': 'Lap timer', 'au passage de la ligne': 'starts at the line', 'En attente': 'Waiting', 'Dernier tour': 'Last lap', 'Meilleur tour': 'Best lap', 'Tour prévu': 'Predicted lap', 'Sorties de piste': 'Off-track count', 'Ligne droite des stands': 'Main straight',
    'fond': 'background', 'piste': 'track', 'ligne': 'line', 'vibreur': 'kerb', 'degagement': 'run-off', 'dégagement': 'run-off', 'herbe': 'grass', 'barriere': 'barrier', 'barrière': 'barrier', 'batiment': 'building', 'bâtiment': 'building', 'vegetation': 'vegetation', 'végétation': 'vegetation', 'route': 'road', 'eau': 'water', 'panneau': 'sign', 'voiture': 'car', 'ciel': 'sky',
  };
  const RX = [[/^accélère /, 'throttle '], [/^freine /, 'brake '], [/^tour (\d)/, 'lap $1'], [/^Vers /, 'To '], [/ m sur /, ' m of '], [/ % du modèle$/, '% of model'], [/(\d:\d\d),(\d)/, '$1.$2'], [/ points, ([\d.–]+) fois par seconde/, ' points, $1 per second'], [/, recalage à (.+)$/, ', aligned within $1'], [/, recalage rejeté$/, ', alignment rejected'],
    [/ millions? de points, tirés de la scène/, ' million points, sampled from the scene'], [/ million de points, faite le .*/, ' million points'], [/^(.+) demandé, actif au passage de la ligne\.$/, '$1 requested, active at the finish line.'], [/ ms par image/, ' ms per frame'], [/ % des pixels identiques à la vérité Unity/, '% of pixels match Unity ground truth'], [/ rejets? de suite/, ' rejected in a row'], [/° g\.$/, '° L'], [/° d\.$/, '° R'], [/(\d) %/, '$1%']];
  const missing = new Set();
  function tr(s) {
    const k = s.trim(); if (!k) return s; if (D[k]) return s.replace(k, D[k]);
    let r = k; for (const [a, b] of RX) r = r.replace(a, b); const m = r.match(/^(\S+) (\d+%)$/); if (m && D[m[1]]) r = D[m[1]] + ' ' + m[2];
    if (/[éèêàçùûôî]|\b(le|la|les|des|du|une?)\b/i.test(r) && !/Lesmo|Curva|Ascari|Roggia/.test(r)) missing.add(r);
    return s.replace(k, r);
  }
  const loc = Number.prototype.toLocaleString; Number.prototype.toLocaleString = function (_, o) { return loc.call(this, 'en-US', o); };
  const ft = CanvasRenderingContext2D.prototype.fillText; CanvasRenderingContext2D.prototype.fillText = function (s, ...a) { return ft.call(this, tr(String(s)), ...a); };
  function translate() { const w = document.createTreeWalker(document.body, NodeFilter.SHOW_TEXT); for (let n; (n = w.nextNode());) { if (n.parentNode.tagName === 'SCRIPT') continue; const v = tr(n.data); if (v !== n.data) n.data = v; } }

  // ---- flux : [longueur, t, texte ?] puis octets
  async function load() {
    const b = await (await fetch('flux')).arrayBuffer(), d = new DataView(b); let o = 0;
    while (o < b.byteLength) { const n = d.getUint32(o, true), t = d.getFloat64(o + 8, true), txt = d.getUint32(o + 4, true); o += 16; const u = new Uint8Array(b, o, n); const data = txt ? new TextDecoder().decode(u) : new Blob([u]); msgs.push({t, data}); if (txt) { const f = JSON.parse(data); if (f.live) poses.push([f.t, f.x, f.y, f.psi]); } o += n; }
    window.now = () => {      // pose interpolée entre deux états réels : mouvement régulier
      let i = 0, j = poses.length - 1; while (j - i > 1) { const m = (i + j) >> 1; poses[m][0] <= simT ? i = m : j = m; }
      const a = poses[i], c = poses[j], u = Math.max(0, Math.min(1, (simT - a[0]) / ((c[0] - a[0]) || 1))), dp = Math.atan2(Math.sin(c[3] - a[3]), Math.cos(c[3] - a[3]));
      return {x: a[1] + u * (c[1] - a[1]), y: a[2] + u * (c[2] - a[2]), psi: a[3] + u * dp, dt: Math.max(0, Math.min(.1, simT - F.t))};
    };
  }
  async function feed(t) { while (pos < msgs.length && msgs[pos].t <= t) await sock.onmessage(msgs[pos++]); }
  return {
    ready: load(), missing,
    async setup(t, cam) {
      while (!sock) await new Promise(r => setTimeout(r, 50));
      await this.frame(t); if (!cam) return; await this.frame(t + .001); document.querySelector(`#cloudV [data-m=${cam}]`).click();
      for (let i = 0; i < 300 && cloud.layers.world.state !== 'prête'; i++) { await this.frame(t + .002); await new Promise(r => setTimeout(r, 100)); }
    }, translate, info: () => [msgs[0].t, msgs[msgs.length - 1].t],
    async frame(t) {      // t : temps de la simulation
      clock += simT ? (t - simT) * 1000 : 0; simT = t; await feed(t);
      for (const k of [1, 2]) { const im = document.getElementById('img' + k); if (im.src) await im.decode().catch(() => 0); }
      const q = raf.splice(0); for (const f of q) f(clock); translate();
    },
    cursor(x, y, down) { let c = document.getElementById('film-c'); if (!c) { c = document.createElement('div'); c.id = 'film-c'; c.style.cssText = 'position:fixed;z-index:99;pointer-events:none;left:0;top:0'; c.innerHTML = '<svg width="30" height="36" viewBox="0 0 20 24" style="position:absolute"><path d="M2 1v18l5-4 3 7 3-1-3-7h7z" fill="#fff" stroke="#111" stroke-width="1.3"/></svg><i style="position:absolute;left:-20px;top:-20px;width:44px;height:44px;border-radius:50%;border:3px solid #fff"></i>'; document.body.append(c); } c.style.transform = `translate(${x}px,${y}px)`; c.lastChild.style.opacity = down; },
  };
})();
