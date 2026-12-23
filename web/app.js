'use strict';
const $ = id => document.getElementById(id), css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const C = {mpc: css('--mpc'), ai: css('--ai'), ekf: css('--ekf'), ver: css('--ver'), good: css('--good'), bad: css('--bad'), ink: css('--ink'), ink2: css('--ink2'), line: css('--line'), card: css('--card')};
const nf = (x, d = 0) => x == null ? '–' : x.toLocaleString('fr-FR', {minimumFractionDigits: d, maximumFractionDigits: d}).replace('-', '−');
const sg = (x, d) => x == null ? '–' : (x >= 0 ? '+' : '') + nf(x, d);
const lapT = t => { if (t == null) return '–'; const ms = Math.round(t * 1000), m = Math.floor(ms / 60000); return m + ':' + String(Math.floor(ms / 1000) % 60).padStart(2, '0') + ',' + String(ms % 1000).padStart(3, '0'); };
const set = (id, v) => { const e = $(id); if (e.textContent !== v) e.textContent = v; };

let R, ws, F = null, Fwall = 0, cfg = null, view = 'map', live = null, vision = null;
let hist = [], trail = [], frozen = null, replay = null, hover = null;

// ---------- couleurs de vitesse (une seule teinte, du foncé au clair)
const RAMP = [[23, 87, 172], [51, 140, 237], [204, 227, 253]];
const ramp = v => { let u = Math.max(0, Math.min(.999, (v - 60) / 290)) * 2, k = u | 0; u -= k; return 'rgb(' + RAMP[k].map((a, i) => Math.round(a + (RAMP[k + 1][i] - a) * u)).join() + ')'; };

// ---------- canevas
function fit(c) {
  const d = Math.min(2, devicePixelRatio || 1), w = c.clientWidth, h = c.clientHeight, g = c.getContext('2d');
  if (c.width !== Math.round(w * d) || c.height !== Math.round(h * d)) { c.width = Math.round(w * d); c.height = Math.round(h * d); c.dirty = true; }
  g.setTransform(d, 0, 0, d, 0, 0); return [g, w, h];
}
const font = (g, s, w = 400) => g.font = `${w} ${s}px Ubuntu, "Noto Sans", sans-serif`;

// ---------- carte complète
let M = null, base = null;
function mapSetup(w, h) {
  // la piste fait 2,2 km sur 1,2 : orientation choisie selon la place disponible
  const land = w > h * .95, P = land ? (x, y) => [y, x] : (x, y) => [x, -y];
  let a = [1e9, 1e9, -1e9, -1e9];
  R.cx.forEach((x, i) => { const p = P(x, R.cy[i]); a = [Math.min(a[0], p[0]), Math.min(a[1], p[1]), Math.max(a[2], p[0]), Math.max(a[3], p[1])]; });
  const mx = 88, top = 66, bot = 48, k = Math.min((w - 2 * mx) / (a[2] - a[0]), (h - top - bot) / (a[3] - a[1]));
  const ox = (w - k * (a[2] - a[0])) / 2 - k * a[0], oy = top + (h - top - bot - k * (a[3] - a[1])) / 2 - k * a[1];
  M = {k, to: (x, y) => { const p = P(x, y); return [ox + k * p[0], oy + k * p[1]]; }};
}
function drawBase(w, h, d) {
  base = document.createElement('canvas'); base.width = w * d; base.height = h * d;
  const g = base.getContext('2d'); g.scale(d, d);
  g.lineJoin = 'round'; g.beginPath(); R.cx.forEach((x, i) => { const p = M.to(x, R.cy[i]); i ? g.lineTo(...p) : g.moveTo(...p); }); g.closePath();
  g.lineWidth = 11; g.strokeStyle = '#3a3f49'; g.stroke(); g.lineWidth = 8; g.strokeStyle = '#1f232a'; g.stroke();
  const tick = (s, len, col, lw) => { const i = R.s.findIndex(q => q >= s), a = M.to(R.lx[i], R.ly[i]), b = M.to(R.rx[i], R.ry[i]), c = M.to(R.cx[i], R.cy[i]), n = Math.hypot(a[0] - b[0], a[1] - b[1]) || 1, u = [(a[0] - b[0]) / n, (a[1] - b[1]) / n]; g.beginPath(); g.moveTo(c[0] + u[0] * len, c[1] + u[1] * len); g.lineTo(c[0] - u[0] * len, c[1] - u[1] * len); g.strokeStyle = col; g.lineWidth = lw; g.stroke(); return [c, u]; };
  const cen = R.cx.reduce((a, x, i) => { const p = M.to(x, R.cy[i]); return [a[0] + p[0] / R.cx.length, a[1] + p[1] / R.cx.length]; }, [0, 0]);
  const label = (c, t, col, sz, off) => { let dx = c[0] - cen[0], dy = c[1] - cen[1]; const n = Math.hypot(dx, dy); dx /= n; dy /= n; font(g, sz); g.fillStyle = col; g.textAlign = dx > .35 ? 'left' : dx < -.35 ? 'right' : 'center'; g.textBaseline = 'middle'; g.fillText(t, c[0] + dx * off, c[1] + dy * off); };
  R.corners.forEach(c => label(M.to(c.x, c.y), c.name, C.ink2, 13, 20));
  R.sector_s.forEach((s, i) => tick(s, 9, C.ink2, 2));
  const [c, u] = tick(0, 10, '#fff', 3); font(g, 12); g.fillStyle = C.ink; g.textAlign = 'center'; g.textBaseline = 'middle'; const sd = (c[1] - cen[1]) * u[1] > 0 ? 1 : -1; g.fillText('Départ', c[0] + sd * u[0] * 22, c[1] + sd * u[1] * 22);
}
function marker(g, x, y, ang, k, col) { g.save(); g.translate(x, y); g.rotate(ang); g.beginPath(); g.moveTo(11 * k, 0); g.lineTo(-7 * k, 6.5 * k); g.lineTo(-3.5 * k, 0); g.lineTo(-7 * k, -6.5 * k); g.closePath(); g.fillStyle = col; g.strokeStyle = C.card; g.lineWidth = 2; g.stroke(); g.fill(); g.restore(); }
function now() {   // pose affichée : dernier état prolongé de quelques ms pour un mouvement fluide
  const dt = replay && !replay.play ? 0 : Math.min(.08, (performance.now() - Fwall) / 1000), v = F.v / 3.6;
  return {x: F.x + Math.cos(F.psi) * v * dt, y: F.y + Math.sin(F.psi) * v * dt, psi: F.psi + F.r * dt, dt};
}
function drawMap() {
  const c = $('map'), [g, w, h] = fit(c); if (!w || !h) return;
  if (c.dirty || !base) { c.dirty = false; mapSetup(w, h); drawBase(w, h, c.width / w); }
  g.clearRect(0, 0, w, h); g.drawImage(base, 0, 0, w, h);
  g.lineWidth = 4; g.lineCap = 'round';
  for (let i = 1; i < trail.length; i++) { const a = trail[i - 1], b = trail[i]; if (Math.hypot(a[0] - b[0], a[1] - b[1]) > 80) continue; g.beginPath(); g.moveTo(...M.to(a[0], a[1])); g.lineTo(...M.to(b[0], b[1])); g.strokeStyle = ramp(b[2]); g.stroke(); }
  if (!F) return;
  const p = now(), a = M.to(p.x, p.y), b = M.to(p.x + Math.cos(p.psi) * 50, p.y + Math.sin(p.psi) * 50);
  marker(g, a[0], a[1], Math.atan2(b[1] - a[1], b[0] - a[0]), 1.25, '#fff');
  if (F.ekf) { const e = M.to(F.ekf.x, F.ekf.y); g.beginPath(); g.arc(e[0], e[1], 19, 0, 7); g.strokeStyle = C.ekf; g.lineWidth = 2; g.stroke(); }
}

// ---------- vue rapprochée : cap vers le haut, prévisions sur 1,5 s
function drawNear() {
  const [g, w, h] = fit($('near')); if (!w || !h) return; g.clearRect(0, 0, w, h); if (!F) return;
  const p = now(), k = h / 175, cs = Math.cos(p.psi), sn = Math.sin(p.psi), ox = w / 2, oy = h - 26 * k;
  const T = (x, y) => { const dx = x - p.x, dy = y - p.y; return [ox - k * (-sn * dx + cs * dy), oy - k * (cs * dx + sn * dy)]; };
  const n = R.s.length, i0 = Math.round(F.s / R.length * n), idx = []; for (let j = -14; j < 62; j++) idx.push((i0 + j + n) % n);
  const path = (X, Y, rev) => (rev ? [...idx].reverse() : idx).forEach((i, j) => { const q = T(X[i], Y[i]); j || rev ? g.lineTo(...q) : g.moveTo(...q); });
  g.beginPath(); path(R.lx, R.ly); path(R.rx, R.ry, true); g.closePath(); g.fillStyle = '#20242b'; g.fill();
  g.lineWidth = 1.5; g.strokeStyle = '#6b7280'; for (const [X, Y] of [[R.lx, R.ly], [R.rx, R.ry]]) { g.beginPath(); path(X, Y); g.stroke(); }
  if (F.pred) for (const [key, col, lw, dash] of [['mpc', C.mpc, 5, []], ['ai', C.ai, 2.5, [7, 6]]]) {
    const q = F.pred[key]; if (!q) continue; g.beginPath(); g.moveTo(ox, oy); let on = false;
    q.xy.forEach(a => { const dx = a[0] - p.x, dy = a[1] - p.y; if (!on && cs * dx + sn * dy < 1) return; on = true; g.lineTo(...T(a[0], a[1])); });
    g.strokeStyle = col; g.lineWidth = lw; g.setLineDash(dash); g.lineJoin = 'round'; g.stroke(); g.setLineDash([]);
    const e = T(...q.xy[q.xy.length - 1]); g.beginPath(); g.arc(e[0], e[1], 4.5, 0, 7); g.fillStyle = col; g.strokeStyle = C.card; g.lineWidth = 2; g.stroke(); g.fill();
  }
  marker(g, ox, oy, -Math.PI / 2, 1.3, '#fff');
  if (F.ekf) { const v = F.v / 3.6 * p.dt, e = T(F.ekf.x + cs * v, F.ekf.y + sn * v); g.beginPath(); g.arc(e[0], e[1], 19, 0, 7); g.strokeStyle = C.ekf; g.lineWidth = 2; g.stroke(); }
  g.strokeStyle = C.ink2; g.lineWidth = 1.5; g.beginPath(); g.moveTo(w - 16 - 20 * k, h - 16); g.lineTo(w - 16, h - 16); g.stroke(); font(g, 12); g.fillStyle = C.ink2; g.textAlign = 'right'; g.textBaseline = 'bottom'; g.fillText('20 m', w - 16, h - 20);
}

// ---------- courbes
const GUT = 104, DL = d => d.dl;
function strips(h) { const u = h - 20, g = 12, a = (u - 2 * g) * .44, b = (u - 2 * g) * .28; return [[0, a], [a + g, b], [a + b + 2 * g, b]]; }
function drawTrace() {
  const [g, w, h] = fit($('trace')); if (!w || !h) return; g.clearRect(0, 0, w, h);
  const D = frozen || hist, W = +$('win').value, S = strips(h), t1 = D.length ? D[D.length - 1].t : 0, X = t => w - 4 - (t1 - t) / W * (w - GUT - 4);
  let i0 = 0; while (i0 < D.length && D[i0].t < t1 - W) i0++;
  g.textBaseline = 'middle'; font(g, 12);
  for (let q = 0; q <= W; q += W / 6) { const x = X(t1 - q); g.strokeStyle = C.line; g.lineWidth = 1; g.beginPath(); g.moveTo(x, 0); g.lineTo(x, h - 20); g.stroke(); g.fillStyle = C.ink2; g.textAlign = q === 0 ? 'right' : 'center'; if (q < W) g.fillText(q ? '−' + nf(q) + ' s' : 'maintenant', x, h - 8); }
  const line = (f, y, col, lw, dash = []) => { g.beginPath(); let pen = false, pt = 0; for (let i = i0; i < D.length; i++) { const v = f(D[i]); if (v == null || D[i].t - pt > .5 || (i && D[i].s < D[i - 1].s - 1000 && f(D[i - 1]) != null && f === DL)) pen = false; pt = D[i].t; if (v == null) continue; const x = X(D[i].t); pen ? g.lineTo(x, y(v)) : g.moveTo(x, y(v)); pen = true; } g.strokeStyle = col; g.lineWidth = lw; g.setLineDash(dash); g.lineJoin = 'round'; g.stroke(); g.setLineDash([]); };
  const head = (k, a, b) => { g.textAlign = 'left'; font(g, 13); g.fillStyle = C.ink; g.fillText(a, 0, S[k][0] + 9); font(g, 12); g.fillStyle = C.ink2; g.fillText(b, 0, S[k][0] + 27); };
  const hl = (y, t) => { g.strokeStyle = C.line; g.lineWidth = 1; g.beginPath(); g.moveTo(GUT, y); g.lineTo(w, y); g.stroke(); font(g, 11); g.fillStyle = C.ink2; g.textAlign = 'right'; g.fillText(t, GUT - 6, y); };
  // vitesse
  let [y0, H] = S[0]; const yv = v => y0 + H - Math.max(0, v) / 370 * H; [100, 200, 300].forEach(v => hl(yv(v), v)); hl(yv(0), '0');
  line(d => d.ver, yv, C.ver, 1.5, [5, 4]); line(d => d.v, yv, C.mpc, 2); head(0, 'Vitesse', 'km/h');
  // pédales : accélérateur vers le haut, frein vers le bas
  [y0, H] = S[1]; const yc = y0 + H / 2;
  for (const [f, col] of [[d => Math.max(0, d.thr), C.good], [d => Math.min(0, d.thr), C.bad]]) { g.beginPath(); let a = false, xl = 0; for (let i = i0; i < D.length; i++) { const x = X(D[i].t); if (!a) { g.moveTo(x, yc); a = true; } g.lineTo(x, yc - f(D[i]) * H / 2); xl = x; } g.lineTo(xl, yc); g.closePath(); g.fillStyle = col; g.globalAlpha = .8; g.fill(); g.globalAlpha = 1; }
  hl(yc, ''); head(1, 'Accélérateur', ''); font(g, 13); g.fillStyle = C.ink; g.fillText('Frein', 0, y0 + H - 9);
  // écart à VER
  [y0, H] = S[2]; let m = .5; for (let i = i0; i < D.length; i++) if (D[i].dl != null) m = Math.max(m, Math.abs(D[i].dl) * 1.15); m = Math.ceil(m * 2) / 2; const yd = v => y0 + H / 2 - v / m * H / 2;
  hl(yd(0), '0'); hl(yd(m), '+' + nf(m, 1)); hl(yd(-m), '−' + nf(m, 1)); line(DL, yd, C.mpc, 2); head(2, 'Écart VER', 's');
  // survol
  const tip = $('tip');
  if (hover != null && hover > GUT && D.length) {
    const t = t1 - (w - 4 - hover) / (w - GUT - 4) * W; let j = i0; while (j < D.length - 1 && D[j].t < t) j++; const d = D[j], x = X(d.t);
    g.strokeStyle = C.ink2; g.lineWidth = 1; g.beginPath(); g.moveTo(x, 0); g.lineTo(x, h - 20); g.stroke();
    for (const [v, y, col] of [[d.v, yv, C.mpc], [d.ver, yv, C.ver], [d.dl, yd, C.mpc]]) if (v != null) { g.beginPath(); g.arc(x, y(v), 4, 0, 7); g.fillStyle = col; g.strokeStyle = C.card; g.lineWidth = 2; g.stroke(); g.fill(); }
    tip.innerHTML = `<b>${nf(d.v)} km/h</b> · VER ${nf(d.ver)}<br>${d.thr >= 0 ? 'Accélérateur' : 'Frein'} <b>${nf(Math.abs(d.thr) * 100)} %</b><br>Écart VER <b>${sg(d.dl, 2)} s</b><br>${place(d.s)}`;
    tip.hidden = false; tip.style.left = (x > w - 190 ? x - tip.offsetWidth - 12 : x + 12) + 'px';
  } else tip.hidden = true;
}
$('trace').addEventListener('pointermove', e => hover = e.offsetX); $('trace').addEventListener('pointerleave', () => hover = null);

function drawGG() {
  const [g, w, h] = fit($('gg')); g.clearRect(0, 0, w, h); const c = w / 2, k = (c - 3) / 6;
  g.strokeStyle = C.line; g.lineWidth = 1; [2, 4, 6].forEach(r => { g.beginPath(); g.arc(c, c, r * k, 0, 7); g.stroke(); }); g.beginPath(); g.moveTo(3, c); g.lineTo(w - 3, c); g.moveTo(c, 3); g.lineTo(c, h - 3); g.stroke();
  font(g, 10); g.fillStyle = C.ink2; g.textAlign = 'left'; g.textBaseline = 'bottom'; g.fillText('6 g', c + 3, 14);
  const D = hist.slice(-60); D.forEach((d, i) => { g.globalAlpha = i / 60 * .5; g.beginPath(); g.arc(c - d.ay * k, c - d.ax * k, 1.5, 0, 7); g.fillStyle = C.mpc; g.fill(); }); g.globalAlpha = 1;
  if (F) { g.beginPath(); g.arc(c - F.ay * k, c - F.ax * k, 4.5, 0, 7); g.fillStyle = '#fff'; g.fill(); }
}

// ---------- textes
function place(s) {
  let best = null, d = 1e9; for (const c of R.corners) { const q = Math.abs(c.s - s); if (q < d) { d = q; best = c; } }
  if (d < (best.name === 'Curva Grande' ? 330 : 130)) return best.name;
  const nx = R.corners.find(c => c.s > s); return nx ? 'Vers ' + nx.name : 'Ligne droite des stands';
}
function bi(id, tid, thr) { const e = $(id); e.style.width = Math.abs(thr) * 50 + '%'; e.style.left = (thr >= 0 ? 50 : 50 - Math.abs(thr) * 50) + '%'; e.style.background = thr >= 0 ? C.good : C.bad; set(tid, (thr >= 0 ? 'accélère ' : 'freine ') + nf(Math.abs(thr) * 100) + ' %'); }
function texts() {
  const f = F; if (!f) return;
  set('v', nf(f.v)); set('vv', nf(f.ver_v)); const a = Math.max(0, f.thr), b = Math.max(0, -f.thr); set('thT', nf(a * 100) + ' %'); set('brT', nf(b * 100) + ' %'); $('th').style.width = a * 100 + '%'; $('br').style.width = b * 100 + '%';
  set('ax', sg(f.ax, 1) + ' g'); set('ay', nf(Math.abs(f.ay), 1) + ' g'); set('st', nf(Math.abs(f.delta) * 57.2958, 1) + '° ' + (Math.abs(f.delta) < .002 ? '' : f.delta > 0 ? 'g.' : 'd.')); set('fzf', nf(f.fzf / 1000, 1) + ' kN'); set('fzr', nf(f.fzr / 1000, 1) + ' kN');
  const cm = e => e == null ? '–' : e < 1 ? nf(e * 100) + ' cm' : nf(e, 1) + ' m', E = f.ekf || {}; set('ee', cm(E.err)); set('er', cm(E.rmse)); $('ee').style.color = E.err > 2 ? '#ff8d8d' : '';
  set('where', place(f.s)); set('dist', nf(f.s) + ' m sur ' + nf(R.length));
  const L = f.lap, sec = L.last ? L.last.sectors : null; set('cur', L.cur == null ? 'En attente' : lapT(L.cur).slice(0, -2)); set('lapN', L.cur == null ? 'au passage de la ligne' : 'tour ' + L.n);
  const dl = $('dl'); set('dl', L.delta == null ? '' : sg(L.delta, 2) + ' s / VER'); dl.style.color = L.delta == null ? '' : L.delta <= 0 ? '#3fcf56' : '#ff8d8d';
  set('last', L.last ? lapT(L.last.time) : '–'); set('best', L.best ? lapT(L.best.time) : '–'); set('proj', lapT(L.proj)); set('ver', lapT(R.ver_lap)); set('offT', L.cur == null ? '–' : nf(L.off));
  const cs = f.s < R.sector_s[0] ? 0 : f.s < R.sector_s[1] ? 1 : 2, sp = L.splits || [], key = JSON.stringify([cs, sp, sec]);
  if ($('sect').k !== key) { $('sect').k = key; $('sect').innerHTML = [0, 1, 2].map(i => { let v = null, old = false; if (sp.length > i) v = i ? sp[i] - sp[i - 1] : sp[0]; else if (sec) { v = sec[i]; old = true; } return `<div class="${i === cs ? 'on' : ''}">S${i + 1}<b style="opacity:${old ? .55 : 1}">${nf(v, 3)}</b>${v == null ? 'VER ' + nf(R.ver_sectors[i], 3) : sg(v - R.ver_sectors[i], 3) + ' s'}</div>`; }).join(''); }
  const p = f.pred, ai = cfg && cfg.type === 'policy'; set('tagMpc', cfg && cfg.type === 'mpc' ? 'pilote' : ''); set('tagAi', ai ? 'pilote' : '');
  if (p) { if (p.mpc) { set('vMpc', nf(p.mpc.v.at(-1))); bi('bMpc', 'cMpc', p.mpc.thr); } if (p.ai) { set('vAi', nf(p.ai.v.at(-1))); bi('bAi', 'cAi', p.ai.thr); } set('gap', p.gap == null ? '–' : nf(p.gap, 2) + ' m'); set('err1', p.err1s == null ? '–' : nf(p.err1s, 2) + ' m'); }
  else ['vMpc', 'vAi', 'cMpc', 'cAi', 'gap', 'err1'].forEach(i => set(i, '–'));
}
const SET = {'aero.cla': ['Appui aéro (ClA)', v => nf(v, 2) + ' m²'], 'aero.cda': ['Traînée (CdA)', v => nf(v, 2) + ' m²'], 'aero.balance_front': ["Part d'appui à l'avant", v => nf(v * 100) + ' %'], 'powertrain.brake_bias_front': ['Répartition de frein avant', v => nf(v * 100) + ' %'], 'powertrain.brake_scale': ['Adhérence au freinage', v => nf(v * 100) + ' %'], 'powertrain.power_max': ['Puissance maximale', v => nf(v / 1000) + ' kW'], 'tyre.mu': ['Adhérence des pneus (µ)', v => nf(v, 2)], 'vehicle.mass': ['Masse', v => nf(v) + ' kg']};
function texts2() {
  if (!cfg) return; const c = cfg; let changed = false;
  const q = c.gps || {}, b = $('gpsB'); set('gpsS', q.on == null ? 'GPS : état inconnu' : q.on ? 'GPS activé' : 'GPS coupé'); $('gpsS').className = q.on === false ? 'cut' : '';
  const Z = {OK: ['normal', ''], DEGRADE: ['⚠ dégradé', '#ffb454'], ARRET: ['■ arrêt', '#ff8d8d']}[c.safety] || [c.safety || '–', '']; set('safe', Z[0] + (Z[1] && q.fix > .5 ? ', ' + nf(q.fix, 1) + ' s' : '')); $('safe').style.color = Z[1];
  set('gpsB', q.on === false ? 'Rétablir le GPS' : 'Couper le GPS'); b.disabled = !!replay || !q.can; b.title = replay ? 'Disponible en direct seulement' : q.can ? '' : "Interrupteur pas encore disponible dans le jumeau"; set('lid', !q.lidar ? 'absent' : q.rejects ? nf(q.rejects) + ' rejet' + (q.rejects > 1 ? 's' : '') + ' de suite' : 'actif'); $('lid').style.color = q.rejects > 2 ? '#ffb454' : '';
  let rows = c.setup.filter(s => s.value != null).map(s => { const [n, f] = SET[s.key], d = s.base ? s.value / s.base - 1 : 0; if (Math.abs(d) > 1e-6) changed = true; return `<dt>${n}</dt><dd>${f(s.value)}${Math.abs(d) > 1e-6 ? ` <span title="par rapport au démarrage du dashboard">(${sg(d * 100, 1)} %)</span>` : ''}</dd>`; }).join('');
  const cla = c.setup.find(s => s.key === 'aero.cla'); if (cla && cla.value && c.rho) rows += `<dt>Appui à 300 km/h (calculé)</dt><dd>${nf(.5 * c.rho * cla.value * (300 / 3.6) ** 2 / 1000, 1)} kN</dd>`;
  $('setup').innerHTML = rows || '<dt>Simulateur arrêté</dt><dd></dd>';
  const m = c.modes, stop = c.safety === 'ARRET', key = JSON.stringify([m, !!replay, stop]);
  if ($('modes').k !== key) {
    $('modes').k = key; const nm = k => (m.list.find(x => x.key === k) || {name: k}).name;
    $('modes').innerHTML = m ? m.list.map(x => { const a = x.key === m.active, q = x.key === m.asked; return `<button data-k="${x.key}" class="${a ? 'act' : q ? 'ask' : x.ok ? '' : 'no'}" ${replay || !x.ok || a && !m.asked && !stop ? 'disabled' : ''} aria-pressed="${a}" title="${a ? 'Mode actif' : q ? 'Demandé' : x.ok ? '' : 'Indisponible'}">${x.name}</button>`; }).join('') : '';
    set('modeNote', !m ? 'Contrôleur arrêté.' : (m.active ? '' : 'Réglage actif hors des profils connus. ') + (stop && !replay ? 'Voiture arrêtée par sécurité : rétablis le GPS, puis clique sur un mode pour repartir.' : m.err ? 'Refusé : ' + m.err + '.' : m.asked ? nm(m.asked) + ' demandé, actif au passage de la ligne.' : replay ? '' : m.can && m.active === 'mpc_hybrid' ? "Hybride : MPC robuste, vitesse adaptée à l'adhérence estimée en roulant." : m.can ? 'Un changement prend effet au passage de la ligne.' : 'Choix pas encore disponible dans le jumeau.'));
  }
  $('drive').innerHTML = c.type ? `<dt>Position utilisée</dt><dd>${c.source === 'ekf' ? 'estimée (EKF)' : 'exacte (simulateur)'}</dd>${c.margin && c.type === 'mpc' ? `<dt>Adhérence utilisée (MPC)</dt><dd>${nf(c.margin * 100)} %</dd>` : ''}${c.grip != null ? `<dt>Adhérence estimée</dt><dd>${nf(c.grip * 100, 1)} % du modèle</dd>` : ''}` : '';
  set('predNote', c.type === 'policy' ? "L'IA pilote. Le MPC, un algorithme de commande et non une IA, montre ce qu'il ferait." : "Le MPC est un algorithme de commande, pas une IA. L'IA montre ce qu'elle ferait à sa place.");
}

// ---------- flux
function push(f) {
  if (F && (Math.abs(f.t - F.t) > 3 || f.t < F.t)) { hist = []; trail = []; }
  const lapNew = F && f.s < F.s - 1000; F = f; Fwall = performance.now();
  if (lapNew) trail = [];
  const l = trail[trail.length - 1]; if (!l || Math.hypot(l[0] - f.x, l[1] - f.y) > 8) trail.push([f.x, f.y, f.v]);
  hist.push({t: f.t, v: f.v, ver: f.ver_v, thr: f.thr, dl: f.lap.delta, s: f.s, ax: f.ax, ay: f.ay}); if (hist.length > 2000) hist.splice(0, 200);
}
function status() {
  const e = $('status'), rep = !!replay; e.className = 'pill ' + (rep ? 'rep' : live && live.live ? 'live' : 'off');
  e.lastElementChild.textContent = rep ? 'Rejeu du ' + replay.meta.date : live ? live.live ? 'En direct' : 'Jumeau arrêté' : 'Dashboard déconnecté';
  $('replayBtn').textContent = rep ? 'Revenir au direct' : 'Rejouer le dernier tour'; document.querySelector('.stage').classList.toggle('replay', rep); $('scrub').hidden = !rep;
  const off = !rep && !(live && live.live) && view !== 'cam' && view !== 'cloud'; $('empty').hidden = !off;
  if (off) { set('emptyT', live ? "Le jumeau n'envoie pas de données" : 'Le serveur du dashboard ne répond pas'); set('emptyP', live ? "L'affichage reprend tout seul dès que le simulateur est relancé." : 'Relance ./lancer.sh, la page se reconnecte toute seule.'); $('emptyB').hidden = !live; }
}
let urls = {};
function connect() {
  ws = new WebSocket(`ws://${location.host}/ws`); ws.binaryType = 'blob';
  ws.onopen = () => sendCam();
  ws.onmessage = async e => {
    if (typeof e.data !== 'string') { const k = new Uint8Array(await e.data.slice(0, 1).arrayBuffer())[0]; if (k === 3) { if (cloud && !replay) cloud.scan(await e.data.arrayBuffer()); return; } const u = URL.createObjectURL(e.data.slice(1, e.data.size, k === 1 ? 'image/jpeg' : 'image/png')), im = $('img' + k); if (!im) return; const old = urls[k]; urls[k] = u; im.onload = () => old && URL.revokeObjectURL(old); im.src = u; return; }
    const f = JSON.parse(e.data); const was = live && live.live; live = f; if (f.lidar) lidar = f.lidar; if (f.vision) { vision = f.vision; drawVision(); }
    if (!replay) { if (f.cfg) { cfg = f.cfg; texts2(); } if (f.live) push(f); }
    if (was !== f.live) status();
  };
  ws.onclose = () => { live = null; status(); setTimeout(connect, 1500); };
}
const sendCam = () => ws && ws.readyState === 1 && ws.send(JSON.stringify({cam: view === 'cam' && !document.hidden, lidar: view === 'cloud' && !document.hidden}));
document.addEventListener('visibilitychange', sendCam);
function drawVision() {
  const v = vision; $('unet').textContent = v.running ? 'Arrêter le U-Net' : 'Lancer le U-Net';
  set('visTxt', v.ms != null ? `${nf(v.ms, 1)} ms par image` + (v.acc != null ? `, ${nf(v.acc * 100, 1)} % des pixels identiques à la vérité Unity` : '') : v.running ? 'Démarrage du réseau' : "Le réseau de segmentation est arrêté pour laisser le processeur au simulateur.");
  $('classes').innerHTML = v.share ? v.share.map((s, i) => [s, R.seg[i]]).filter(a => a[0] > .005).sort((a, b) => b[0] - a[0]).map(([s, c]) => `<li><i style="background:${c.color}"></i>${c.name} ${nf(s * 100)} %</li>`).join('') : '';
  if (v.ms == null) $('img2').removeAttribute('src');
}
$('modes').onclick = e => { const k = e.target.dataset && e.target.dataset.k; if (k && !e.target.disabled) ws.send(JSON.stringify({mode: k})); };
$('gpsB').onclick = () => { $('gpsB').disabled = true; ws.send(JSON.stringify({gps: cfg.gps.on === false})); };
$('unet').onclick = () => ws.send(JSON.stringify({unet: !(vision && vision.running)}));

// ---------- rejeu
async function startReplay() {
  const r = await fetch('api/replay'); if (!r.ok) { set('emptyP', "Aucun tour enregistré pour l'instant."); return; }
  const d = await r.json(); hist = []; trail = []; F = null; replay = {...d, i: 0, play: true, t: d.frames[0].t, w: performance.now()}; cfg = d.config; texts2();
  $('pos').max = d.frames.length - 1; $('play').textContent = 'Pause'; status();
}
function stopReplay() { replay = null; hist = []; trail = []; F = null; cfg = null; status(); }
function seek(i) { hist = []; trail = []; F = null; const f = replay.frames; for (let j = 0; j <= i; j++) push(f[j]); replay.i = i; replay.t = f[i].t; }
function stepReplay() {
  const n = performance.now(), f = replay.frames; if (replay.play) { replay.t += (n - replay.w) / 1000; while (replay.i < f.length && f[replay.i].t <= replay.t) push(f[replay.i++]); if (replay.i >= f.length) { replay.i = 0; replay.t = f[0].t; } $('pos').value = replay.i; }
  replay.w = n; set('posT', F ? lapT(F.lap.cur).slice(0, -4) + ' / ' + lapT(replay.meta.time) : '');
}
$('replayBtn').onclick = () => replay ? stopReplay() : startReplay(); $('emptyB').onclick = startReplay;
$('play').onclick = () => { replay.play = !replay.play; $('play').textContent = replay.play ? 'Pause' : 'Lecture'; };
$('pos').oninput = e => seek(+e.target.value);
$('pause').onclick = () => { frozen = frozen ? null : hist.slice(); $('pause').textContent = frozen ? 'Reprendre' : 'Figer'; };
document.querySelectorAll('#views button').forEach(b => b.onclick = () => { view = b.dataset.view; document.querySelectorAll('#views button').forEach(o => o.setAttribute('aria-selected', o === b)); document.querySelectorAll('.view').forEach(v => v.classList.toggle('on', v.id === 'v-' + view)); if (view === 'cloud') cloudT = performance.now(); sendCam(); status(); });

let car = null, lastDraw = 0, cloud = null, lidar = null, cloudT = 0;
$('cloudV').onclick = e => { const m = e.target.dataset.m; if (!m || !cloud) return; cloud.view(m); document.querySelectorAll('#cloudV button').forEach(b => b.setAttribute('aria-pressed', b === e.target)); };
$('cScan').onchange = e => cloud && (cloud.show.scan = e.target.checked); $('cMap').onchange = e => cloud && (cloud.show.map = e.target.checked);
$('cWorld').onchange = e => { if (cloud) cloud.show.world = e.target.checked; $('worldK').hidden = !e.target.checked; };
function drawCloud() {
  if (!cloud) { cloud = Cloud3D($('cloud')); if (!cloud) return; }
  const ok = F && (replay || live && live.live); cloud.draw(ok ? F : null, F ? now() : null);
  const on = !replay && live && lidar && lidar.on, {world, map} = cloud.layers, txt = (l, ok) => l.info ? ok(l.info) : l.state === 'absente' ? 'introuvable' : l.state === 'charge' ? 'chargement' : 'masquée';
  set('scanT', on ? `${nf(lidar.n)} points, ${nf(lidar.hz, 1)} fois par seconde` + (lidar.icp ? `, recalage ${lidar.icp.ok ? 'à ' + nf(lidar.icp.rmse * 100) + ' cm' : 'rejeté'}` : '') : 'aucun point reçu');
  set('worldT', txt(world, i => `${nf(i.n / 1e6, 1)} millions de points, tirés de la scène`));
  set('mapT', txt(map, i => `${nf(i.n / 1e6, 1)} million de points, faite le ${i.date}`));
  const wait = !replay && live && live.live && performance.now() - cloudT < 3000;
  const msg = on || wait ? '' : replay ? "Le rejeu ne contient pas les balayages du LiDAR." : !live ? 'Le serveur du dashboard ne répond pas.' : !live.live ? "Le jumeau est arrêté : pas de balayage en direct." : lidar && lidar.age != null && lidar.age < 20 ? `Unity n'envoie presque plus de balayages (dernier il y a ${nf(lidar.age, 0)} s). Si sa fenêtre est réduite, rouvrez-la.` : "Le LiDAR n'envoie rien : Unity n'est pas lancé ou n'est pas connecté."; set('noLidar', msg); $('noLidar').hidden = !msg;
}
function loop(t) {
  requestAnimationFrame(loop); if (t - lastDraw < 30) return; lastDraw = t;
  if (replay) stepReplay();
  if (view === 'map') { drawMap(); drawNear(); }
  if (view === 'cloud') drawCloud();
  if (view === 'car') { car = car || Car3D($('car')); const p = F ? car.draw(F) : car.draw({delta: 0, v: 0, thr: 0}); for (const [id, q, l, v] of [['hudF', p.front, 'Charge avant', F && F.fzf], ['hudR', p.rear, 'Charge arrière', F && F.fzr]]) { const e = $(id); e.hidden = v == null; if (v != null) { e.style.left = q[0] + 'px'; e.style.top = q[1] + 'px'; e.innerHTML = `${l}<b>${nf(v / 1000, 1)} kN</b>`; } } }
  drawTrace(); drawGG(); texts();
}
fetch('api/reference').then(r => r.json()).then(r => { R = r; const v = new URLSearchParams(location.search).get('vue'); if (v) document.querySelector(`#views [data-view="${CSS.escape(v)}"]`)?.click(); connect(); requestAnimationFrame(loop); });
