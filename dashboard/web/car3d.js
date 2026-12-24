'use strict';
// Voiture 3D en WebGL pur (aucune bibliothèque) : mêmes sections que unity/.../F1CarBuilder.cs du projet.
// Repère véhicule ROS : x avant, y gauche, z haut.
const V3 = {sub: (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]], cross: (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]], norm: a => { const n = Math.hypot(...a) || 1; return a.map(v => v / n); }};
const m4 = (a, b) => { const o = new Array(16).fill(0); for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) for (let k = 0; k < 4; k++) o[j * 4 + i] += a[k * 4 + i] * b[j * 4 + k]; return o; };
let carCache = null;
function carMesh() {   // x, y, z, normale, couleur (4) ; parties : body, lamp, wf, wr, floor
  if (carCache) return carCache;
  const V = [], {sub, cross, norm} = V3;
  const vert = (p, n, c) => V.push(...p, ...n, ...c), tri = (a, b, c, col, n) => { n = n || norm(cross(sub(b, a), sub(c, a))); vert(a, n, col); vert(b, n, col); vert(c, n, col); };
  const quad = (a, b, c, d, col) => { tri(a, b, c, col); tri(a, c, d, col); };
  const BODY = [.10, .15, .30, .8], RED = [.85, .12, .10, .7], CARB = [.085, .09, .10, .35], TYRE = [.05, .05, .055, .08], RIM = [.32, .33, .36, .7], STR = [.95, .78, .10, .2], WH = [.93, .94, .96, .8], VIS = [.03, .03, .05, 1], METAL = [.3, .31, .33, .6];
  function box(x, y, z, lx, ly, lz, col, pitch = 0) {
    const a = pitch * Math.PI / 180, c = Math.cos(a), s = Math.sin(a), P = (i, j, k) => { const u = i * lx / 2, w = k * lz / 2; return [x + u * c + w * s, y + j * ly / 2, z - u * s + w * c]; };
    const f = [[1, 1], [1, -1], [-1, -1], [-1, 1]];
    for (const q of [1, -1]) { let A = f.map(e => P(q, e[0], e[1])), B = f.map(e => P(e[0], q, e[1])), D = f.map(e => P(e[0], e[1], q)); if (q > 0) { A.reverse(); D.reverse(); } else B.reverse(); quad(...A, col); quad(...B, col); quad(...D, col); }
  }
  function loft(yc, secs, col) {
    const K = 28, G = secs.map(([x, w, z0, z1, p]) => Array.from({length: K}, (_, j) => { const a = 2 * Math.PI * j / K, c = Math.cos(a), s = Math.sin(a), f = v => Math.sign(v) * Math.abs(v) ** (2 / p); return [x, yc + w / 2 * f(c), (z0 + z1) / 2 + (z1 - z0) / 2 * f(s)]; }));
    const N = G.map((r, i) => r.map((_, j) => { const a = G[Math.min(i + 1, G.length - 1)][j], b = G[Math.max(i - 1, 0)][j], c = r[(j + 1) % K], d = r[(j + K - 1) % K]; return norm(cross(sub(c, d), sub(b, a))).map(v => -v); }));
    for (let i = 0; i + 1 < G.length; i++) for (let j = 0; j < K; j++) { const q = (j + 1) % K; for (const [a, b] of [[i, j], [i + 1, j], [i + 1, q], [i, j], [i + 1, q], [i, q]]) vert(G[a][b], N[a][b], col); }
    for (const [i, s] of [[0, 1], [G.length - 1, -1]]) { const r = G[i], c = [r[0][0], yc, (secs[i][2] + secs[i][3]) / 2]; for (let j = 0; j < K; j++) tri(c, r[j], r[(j + 1) % K], col, [s, 0, 0]); }
  }
  function tube(a, b, r, col, K = 10) { const d = norm(sub(b, a)), u = norm(cross(d, Math.abs(d[2]) > .9 ? [1, 0, 0] : [0, 0, 1])), w = cross(d, u); for (let j = 0; j < K; j++) { const e = [j, j + 1].map(q => { const t = 2 * Math.PI * q / K; return [0, 1, 2].map(i => Math.cos(t) * u[i] + Math.sin(t) * w[i]); }), P = (o, n) => o.map((v, i) => v + r * n[i]); for (const [o, n] of [[a, e[0]], [b, e[0]], [b, e[1]], [a, e[0]], [b, e[1]], [a, e[1]]]) vert(P(o, n), n, col); } }
  function ball(x, y, z, rx, ry, rz, col) { const P = (i, j) => { const a = Math.PI * i / 12, b = 2 * Math.PI * j / 20; return [Math.sin(a) * Math.cos(b), Math.sin(a) * Math.sin(b), Math.cos(a)]; }; for (let i = 0; i < 12; i++) for (let j = 0; j < 20; j++) for (const [a, b] of [[i, j], [i + 1, j], [i + 1, j + 1], [i, j], [i + 1, j + 1], [i, j + 1]]) { const n = P(a, b); vert([x + rx * n[0], y + ry * n[1], z + rz * n[2]], n, col); } }
  const parts = {}, part = (n, f) => { const a = V.length / 10; f(); parts[n] = [a, V.length / 10 - a]; };
  part('body', () => {
    loft(0, [[3.2, .16, .17, .27, 2.4], [2.7, .28, .15, .36, 2.6], [2.1, .42, .13, .48, 3], [1.4, .62, .11, .62, 3.6], [.75, .78, .10, .66, 4], [.1, .8, .1, .7, 4], [-.3, .74, .1, .95, 3.2], [-.9, .56, .12, .82, 3], [-1.45, .36, .16, .62, 2.8], [-1.95, .22, .2, .45, 2.4]], BODY);
    for (const s of [1, -1]) {
      loft(s * .52, [[.7, .3, .28, .6, 4.5], [.45, .46, .2, .64, 4], [-.1, .44, .16, .58, 3], [-.7, .32, .15, .46, 2.6], [-1.25, .14, .15, .3, 2.2]], BODY);
      box(.71, s * .52, .44, .02, .28, .3, CARB); box(.95, s * .48, .78, .08, .16, .07, RED); box(.97, s * .4, .72, .03, .03, .1, CARB); box(-.2, s * .8, .08, 3.2, .06, .05, RED);
      tube([.05, s * .26, .72], [.62, s * .2, .9], .035, METAL); box(3.05, s * .99, .17, .62, .015, .22, CARB); box(-2.18, s * .51, .74, .7, .015, .62, BODY);
      const A = 1.98, B = -1.62; for (const [a, b] of [[[A + .25, .22, .45], [A, .62, .5]], [[A - .35, .28, .45], [A, .62, .5]], [[A + .3, .18, .22], [A, .64, .22]], [[A - .4, .25, .2], [A, .64, .22]], [[B + .35, .24, .5], [B, .55, .52]], [[B - .25, .2, .48], [B, .55, .52]], [[B + .4, .25, .2], [B, .56, .2]], [[B - .3, .2, .2], [B, .56, .2]]]) tube([a[0], s * a[1], a[2]], [b[0], s * b[1], b[2]], .018, METAL, 6);
    }
    box(-.12, 0, 1, .3, .26, .22, CARB); box(-1.05, 0, .88, .9, .015, .16, BODY); box(-.1, 0, .055, 3.6, 1.58, .025, CARB); box(-1.95, 0, .17, .55, 1.05, .02, CARB, -14); box(.3, 0, .69, .85, .5, .04, CARB); box(-.3, 0, 1.13, .1, .12, .05, STR);
    ball(.28, 0, .8, .135, .125, .145, WH); ball(.33, 0, .82, .1, .11, .06, VIS); tube([.62, .2, .9], [.62, -.2, .9], .035, METAL); tube([.62, 0, .9], [.98, 0, .66], .03, METAL);
    for (let k = 0; k < 4; k++) box(3.2 - .13 * k, 0, .08 + .045 * k, .26 - .04 * k, 1.96 - .12 * k, .018, k === 3 ? RED : CARB, 8 + 7 * k);
    box(2.95, 0, .18, .25, .06, .1, BODY); box(-2.25, 0, .88, .34, 1, .025, CARB, 10); box(-2.08, 0, .99, .2, 1, .02, RED, 28); box(-2.2, 0, .4, .22, .8, .02, CARB, 6); box(-2.1, 0, .62, .18, .04, .5, CARB);
  });
  part('lamp', () => box(-2.02, 0, .33, .04, .12, .13, [1, .05, .04, 0]));
  function wheel(w) { const R = .36, K = 40; for (let j = 0; j < K; j++) { const a = [j, j + 1].map(q => 2 * Math.PI * q / K).map(t => [Math.cos(t), 0, Math.sin(t)]), P = (n, y, r) => [n[0] * r, y, n[2] * r]; const [m, n] = a; for (const [p, q, nn] of [[P(m, -w / 2, R), 0, m], [P(m, w / 2, R), 0, m], [P(n, w / 2, R), 0, n], [P(m, -w / 2, R), 0, m], [P(n, w / 2, R), 0, n], [P(n, -w / 2, R), 0, n]]) vert(p, nn, TYRE); for (const s of [1, -1]) { const y = s * w / 2, N = [0, s, 0]; const ringq = (r0, r1, yy, c) => { tri(P(m, yy, r0), P(m, yy, r1), P(n, yy, r1), c, N); tri(P(m, yy, r0), P(n, yy, r1), P(n, yy, r0), c, N); }; ringq(.24, R, y, TYRE); ringq(.285, .305, y * 1.004, STR); ringq(0, .24, y * .86, (j >> 1) % 2 ? RIM : CARB); ringq(0, .05, y * .9, RED); } } }
  part('wf', () => wheel(.305)); part('wr', () => wheel(.405));
  part('floor', () => { const a = 14; quad([-a, -a, 0], [a, -a, 0], [a, a, 0], [-a, a, 0], [0, 0, 0, -1]); });
  return carCache = {V: new Float32Array(V), parts};
}
function Car3D(cv) {
  const gl = cv.getContext('webgl', {antialias: true, alpha: true, premultipliedAlpha: false});
  if (!gl) return {draw: () => ({front: [0, 0], rear: [0, 0]})};
  const {V, parts} = carMesh(), {sub, cross, norm} = V3;
  const sh = (t, s) => { const o = gl.createShader(t); gl.shaderSource(o, s); gl.compileShader(o); if (!gl.getShaderParameter(o, gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(o)); return o; }, pr = gl.createProgram();
  gl.attachShader(pr, sh(gl.VERTEX_SHADER, 'attribute vec3 p,n;attribute vec4 c;uniform mat4 vp,m;varying vec3 P,N;varying vec4 K;void main(){vec4 w=m*vec4(p,1.);P=w.xyz;N=mat3(m)*n;K=c;gl_Position=vp*w;}'));
  gl.attachShader(pr, sh(gl.FRAGMENT_SHADER, `precision highp float;varying vec3 P,N;varying vec4 K;uniform vec3 eye;uniform float off,glow;
  float ln(float v,float w){float d=abs(fract(v-.5)-.5);return 1.-smoothstep(w*.5,w*1.8,d);}
  void main(){if(K.a<-.5){float r=length(P.xy);float g=max(ln(P.x+off,.012),ln(P.y,.012));vec2 q=vec2(max(abs(P.x-.45)-2.3,0.)/.75,max(abs(P.y)-.55,0.)/.6);float s=1.-smoothstep(0.,1.,length(q));float f=1.-smoothstep(3.,12.,r);gl_FragColor=vec4(mix(vec3(.36,.39,.45),vec3(0.),s),max(g*.38*(1.-s),s*.7)*f);return;}
  vec3 n=normalize(N),v=normalize(eye-P);if(dot(n,v)<0.)n=-n;vec3 l=normalize(vec3(.45,.55,.9)),l2=normalize(vec3(-.7,-.6,.35));vec3 a=mix(vec3(.16,.17,.2),vec3(.62,.67,.76),n.z*.5+.5);vec3 c=K.rgb*(a+1.25*max(dot(n,l),0.)+.4*max(dot(n,l2),0.));float sp=pow(max(dot(n,normalize(l+v)),0.),50.)+.35*pow(max(dot(n,normalize(l2+v)),0.),24.);float fr=pow(1.-max(dot(n,v),0.),3.);c+=K.a*(sp*.9+fr*vec3(.28,.33,.42));c+=K.rgb*glow;gl_FragColor=vec4(pow(c,vec3(.8)),1.);}`));
  gl.linkProgram(pr); gl.useProgram(pr);
  gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ARRAY_BUFFER, V, gl.STATIC_DRAW);
  [['p', 3, 0], ['n', 3, 12], ['c', 4, 24]].forEach(([n, s, o]) => { const l = gl.getAttribLocation(pr, n); gl.enableVertexAttribArray(l); gl.vertexAttribPointer(l, s, gl.FLOAT, false, 40, o); });
  const U = n => gl.getUniformLocation(pr, n), u = {vp: U('vp'), m: U('m'), eye: U('eye'), off: U('off'), glow: U('glow')};
  const mul = (a, b) => { const o = new Array(16).fill(0); for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) for (let k = 0; k < 4; k++) o[j * 4 + i] += a[k * 4 + i] * b[j * 4 + k]; return o; };
  const I = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
  let az = .75, el = .33, dist = 7.2, drag = null, off = 0, spin = 0, last = performance.now();
  cv.style.cursor = 'grab'; cv.style.touchAction = 'none';
  cv.onpointerdown = e => { drag = [e.clientX, e.clientY]; cv.setPointerCapture(e.pointerId); }; cv.onpointerup = () => drag = null;
  cv.onpointermove = e => { if (!drag) return; az -= (e.clientX - drag[0]) * .008; el = Math.max(.05, Math.min(1.4, el + (e.clientY - drag[1]) * .006)); drag = [e.clientX, e.clientY]; };
  cv.addEventListener('wheel', e => { e.preventDefault(); dist = Math.max(4, Math.min(14, dist * Math.exp(e.deltaY * .001))); }, {passive: false});
  gl.enable(gl.DEPTH_TEST); gl.enable(gl.BLEND); gl.blendFuncSeparate(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA, gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
  return {draw(f) {
    const d = Math.min(2, devicePixelRatio || 1), w = cv.clientWidth, h = cv.clientHeight, t = performance.now(), dt = Math.min(.1, (t - last) / 1000); last = t;
    if (cv.width !== Math.round(w * d) || cv.height !== Math.round(h * d)) { cv.width = Math.round(w * d); cv.height = Math.round(h * d); }
    off = (off + f.v / 3.6 * dt) % 1000; spin = (spin + f.v / 3.6 / .36 * dt) % 6.28318;
    const T = [.45, 0, .42], D = dist * Math.max(1, 1.45 / (w / h)), eye = [T[0] + D * Math.cos(el) * Math.cos(az), D * Math.cos(el) * Math.sin(az), T[2] + D * Math.sin(el)], z = norm(sub(eye, T)), x = norm(cross([0, 0, 1], z)), y = cross(z, x), dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    const view = [x[0], y[0], z[0], 0, x[1], y[1], z[1], 0, x[2], y[2], z[2], 0, -dot(x, eye), -dot(y, eye), -dot(z, eye), 1], q = 1 / Math.tan(.32), P = [q * h / w, 0, 0, 0, 0, q, 0, 0, 0, 0, -1.01, -1, 0, 0, -.402, 0], vp = mul(P, view);
    gl.viewport(0, 0, cv.width, cv.height); gl.clearColor(0, 0, 0, 0); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.uniformMatrix4fv(u.vp, false, vp); gl.uniform3fv(u.eye, eye); gl.uniform1f(u.off, off); gl.uniform1f(u.glow, 0);
    const go = (n, m) => { gl.uniformMatrix4fv(u.m, false, m || I); gl.drawArrays(gl.TRIANGLES, ...parts[n]); };
    go('floor'); go('body'); gl.uniform1f(u.glow, f.thr < -.02 ? 2 : -.75); go('lamp'); gl.uniform1f(u.glow, 0);
    const cs = Math.cos(spin), sn = Math.sin(spin), rot = [cs, 0, -sn, 0, 0, 1, 0, 0, sn, 0, cs, 0, 0, 0, 0, 1], at = (X, Y, a) => mul([Math.cos(a), Math.sin(a), 0, 0, -Math.sin(a), Math.cos(a), 0, 0, 0, 0, 1, 0, X, Y, .36, 1], rot);
    for (const s of [1, -1]) { go('wf', at(1.98, s * .8, f.delta)); go('wr', at(-1.62, s * .775, 0)); }
    const pj = p => { const o = [0, 1, 3].map(i => vp[i] * p[0] + vp[4 + i] * p[1] + vp[8 + i] * p[2] + vp[12 + i]); return [Math.max(70, Math.min(w - 70, (o[0] / o[2] * .5 + .5) * w)), Math.max(56, (.5 - o[1] / o[2] * .5) * h)]; };
    return {front: pj([1.98, 0, 1.0]), rear: pj([-1.7, 0, 1.35])};
  }};
}
