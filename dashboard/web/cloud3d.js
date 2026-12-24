'use strict';
// Nuage de points : monde d'Unity (surfaces de la scène), carte LiDAR enregistrée et balayages en direct, WebGL sans bibliothèque.
// Tout est dessiné relativement à la voiture pour garder la précision des flottants.
function Cloud3D(cv) {
  const gl = cv.getContext('webgl', {antialias: false, alpha: false});
  if (!gl) return null;
  const prog = (v, f) => { const p = gl.createProgram(); for (const [t, s] of [[gl.VERTEX_SHADER, v], [gl.FRAGMENT_SHADER, f]]) { const o = gl.createShader(t); gl.shaderSource(o, s); gl.compileShader(o); if (!gl.getShaderParameter(o, gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(o)); gl.attachShader(p, o); } gl.linkProgram(p); const u = {}, a = {}; for (let i = 0, n = gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS); i < n; i++) { const k = gl.getActiveUniform(p, i).name; u[k] = gl.getUniformLocation(p, k); } for (let i = 0, n = gl.getProgramParameter(p, gl.ACTIVE_ATTRIBUTES); i < n; i++) { const k = gl.getActiveAttrib(p, i).name; a[k] = gl.getAttribLocation(p, k); } return {p, u, a}; };
  // points : monde coloré par classe (live = 0), carte LiDAR gris-bleu (live = -1), balayage en direct jaune (live = 1)
  const P = prog('attribute vec3 p;attribute vec2 a;uniform mat4 vp;uniform vec3 o;uniform float size,live,age,fade;uniform vec3 pal[15];varying vec3 c;void main(){vec3 w=p*.01+o;gl_Position=vp*vec4(w,1.);float d=gl_Position.w;gl_PointSize=clamp(size/d,1.,live>.5?5.:3.5);float f=exp(-d*fade);vec3 m=mix(vec3(.15,.21,.29),vec3(.62,.74,.86),sqrt(a.x));m=mix(m,vec3(.34,.40,.48),a.y);if(live>-.5)m=pal[int(a.y*255.+.5)]*(.25+.95*a.x);vec3 l=mix(vec3(1.,.72,.05),vec3(1.,.95,.45),a.x)*age;c=mix(vec3(.047,.051,.063),live>.5?l:m,live>.5?max(f,.55):f);}', 'precision mediump float;varying vec3 c;void main(){gl_FragColor=vec4(c,1.);}');
  const L = prog('attribute vec3 p;uniform mat4 vp;void main(){gl_Position=vp*vec4(p,1.);}', 'precision mediump float;uniform vec4 c;void main(){gl_FragColor=c;}');
  const K = prog('attribute vec3 p,n;attribute vec4 c;uniform mat4 vp,m;varying vec3 N;varying vec4 k;void main(){N=mat3(m)*n;k=c;gl_Position=vp*m*vec4(p,1.);}', 'precision mediump float;varying vec3 N;varying vec4 k;uniform float glow;void main(){vec3 n=normalize(N);float d=.45+.35*n.z+.6*max(dot(n,normalize(vec3(.4,.5,.8))),0.);gl_FragColor=vec4(pow(k.rgb*d*1.5+k.rgb*glow,vec3(.75)),1.);}');
  const mesh = carMesh(), carBuf = gl.createBuffer(), dyn = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, carBuf); gl.bufferData(gl.ARRAY_BUFFER, mesh.V, gl.STATIC_DRAW);
  // herbe, piste, ligne, vibreur, dégagement, muret, mur, toit, mur gris, toit gris, feuille, tronc, route, eau, panneau (ordre de monde3d.py)
  const PAL = [.20,.34,.17, .42,.44,.49, .92,.92,.92, .85,.16,.14, .24,.38,.34, .70,.72,.75, .82,.72,.57, .70,.35,.24, .60,.64,.70, .42,.47,.54, .29,.62,.27, .46,.34,.23, .36,.35,.39, .20,.46,.64, .52,.52,.58];
  const layers = {world: {url: 'api/monde3d', live: 0, state: 'vide'}, map: {url: 'api/carte3d', live: -1, state: 'vide'}};
  let scans = [];
  const free = [];
  async function load(k) {
    const l = layers[k]; if (l.state !== 'vide') return; l.state = 'charge';
    try {
      const r = await fetch(l.url); if (!r.ok) throw 0; const b = await r.arrayBuffer(), n = new DataView(b).getUint32(0, true);
      l.info = JSON.parse(new TextDecoder().decode(new Uint8Array(b, 8, n))); l.buf = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, l.buf); gl.bufferData(gl.ARRAY_BUFFER, new Uint8Array(b, 8 + n), gl.STATIC_DRAW); l.state = 'prête';
    } catch (e) { l.state = 'absente'; }
  }
  function scan(buf) {   // 8 octets d'en-tête, origine (2 x float64), points de 8 octets
    const d = new DataView(buf), s = {x: d.getFloat64(8, true), y: d.getFloat64(16, true), n: (buf.byteLength - 24) / 8, t: performance.now(), b: free.pop() || gl.createBuffer()};
    gl.bindBuffer(gl.ARRAY_BUFFER, s.b); gl.bufferData(gl.ARRAY_BUFFER, new Uint8Array(buf, 24), gl.DYNAMIC_DRAW); scans.push(s); while (scans.length > 3) free.push(scans.shift().b);
  }
  const VIEWS = {suivi: {el: .2, dist: 15, az: 0}, dessus: {el: 1.45, dist: 150, az: 0}, circuit: {el: 1.05, dist: 1550, az: 0}};
  let mode = 'suivi', cam = {...VIEWS.suivi}, psi = null, drag = null, spin = 0, last = 0;
  const show = {world: true, map: false, scan: true};
  cv.style.cursor = 'grab'; cv.style.touchAction = 'none';
  cv.onpointerdown = e => { drag = [e.clientX, e.clientY]; cv.setPointerCapture(e.pointerId); }; cv.onpointerup = () => drag = null;
  cv.onpointermove = e => { if (!drag) return; cam.az -= (e.clientX - drag[0]) * .006; cam.el = Math.max(.04, Math.min(1.5, cam.el + (e.clientY - drag[1]) * .005)); drag = [e.clientX, e.clientY]; };
  cv.addEventListener('wheel', e => { e.preventDefault(); cam.dist = Math.max(6, Math.min(3500, cam.dist * Math.exp(e.deltaY * .001))); }, {passive: false});
  function points(buf, n, first, o, size, live, age) { gl.bindBuffer(gl.ARRAY_BUFFER, buf); gl.vertexAttribPointer(P.a.p, 3, gl.SHORT, false, 8, first * 8); gl.vertexAttribPointer(P.a.a, 2, gl.UNSIGNED_BYTE, true, 8, first * 8 + 6); gl.uniform3fv(P.u.o, o); gl.uniform1f(P.u.size, size); gl.uniform1f(P.u.live, live); gl.uniform1f(P.u.age, age); gl.drawArrays(gl.POINTS, 0, n); }
  function ribbon(pts, w, z, col, vp) {
    if (pts.length < 2) return; const v = []; pts.forEach((p, i) => { const a = pts[Math.max(0, i - 1)], b = pts[Math.min(pts.length - 1, i + 1)], n = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1, nx = -(b[1] - a[1]) / n * w, ny = (b[0] - a[0]) / n * w; v.push(p[0] + nx, p[1] + ny, z, p[0] - nx, p[1] - ny, z); });
    gl.useProgram(L.p); gl.uniformMatrix4fv(L.u.vp, false, vp); gl.uniform4fv(L.u.c, col); gl.bindBuffer(gl.ARRAY_BUFFER, dyn); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(v), gl.DYNAMIC_DRAW); gl.enableVertexAttribArray(L.a.p); gl.vertexAttribPointer(L.a.p, 3, gl.FLOAT, false, 0, 0); gl.drawArrays(gl.TRIANGLE_STRIP, 0, pts.length * 2);
  }
  return {
    load, scan, show, layers, get mode() { return mode; },
    view(m) { mode = m; cam = {...VIEWS[m]}; },
    draw(f, p) {   // f : dernier état (ou null) ; p : pose affichée {x, y, psi}
      const d = Math.min(1.5, devicePixelRatio || 1), w = cv.clientWidth, h = cv.clientHeight, t = performance.now(), dt = Math.min(.1, (t - last) / 1000); last = t; if (!w || !h) return 0;
      if (cv.width !== Math.round(w * d) || cv.height !== Math.round(h * d)) { cv.width = Math.round(w * d); cv.height = Math.round(h * d); }
      const wide = mode === 'circuit', cx = 600, cy = 610, R = p || {x: cx, y: cy, psi: 0};
      if (psi == null) psi = R.psi; psi += Math.atan2(Math.sin(R.psi - psi), Math.cos(R.psi - psi)) * Math.min(1, dt * 5);   // la caméra suit le cap en douceur
      const T = wide ? [cx - R.x, cy - R.y, 0] : mode === 'dessus' ? [Math.cos(psi) * 35, Math.sin(psi) * 35, 0] : [Math.cos(psi) * 4, Math.sin(psi) * 4, 2.2], az = cam.az + (wide ? 0 : psi + Math.PI), D = cam.dist * (wide ? Math.max(1, 1.9 / (w / h)) : 1);
      const {sub, cross, norm} = V3, eye = [T[0] + D * Math.cos(cam.el) * Math.cos(az), T[1] + D * Math.cos(cam.el) * Math.sin(az), T[2] + D * Math.sin(cam.el)], z = norm(sub(eye, T)), x = norm(cross([0, 0, 1], z)), y = cross(z, x), dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
      const near = Math.max(.4, D * .02), far = D + 1500, q = 1 / Math.tan(.45), vp = m4([q * h / w, 0, 0, 0, 0, q, 0, 0, 0, 0, -(far + near) / (far - near), -1, 0, 0, -2 * far * near / (far - near), 0], [x[0], y[0], z[0], 0, x[1], y[1], z[1], 0, x[2], y[2], z[2], 0, -dot(x, eye), -dot(y, eye), -dot(z, eye), 1]);
      gl.viewport(0, 0, cv.width, cv.height); gl.clearColor(.047, .051, .063, 1); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT); gl.enable(gl.DEPTH_TEST);
      let drawn = 0; gl.useProgram(P.p); gl.uniformMatrix4fv(P.u.vp, false, vp); gl.enableVertexAttribArray(P.a.p); gl.enableVertexAttribArray(P.a.a); gl.uniform1f(P.u.fade, wide ? .00012 : mode === 'dessus' ? .0008 : .0028); gl.uniform3fv(P.u['pal[0]'], PAL);
      const far1 = Math.max(600, D * 2.2), px = cv.height * q;
      for (const k in layers) if (show[k]) {
        const l = layers[k]; if (l.state === 'vide') load(k); if (l.state !== 'prête') continue; const half = (l.info.tile || 64) / 2, diag = half * 1.42, sz = k === 'world' ? .15 : .13;
        for (const [tx, ty, o, n] of l.info.tiles) {
          const ox = tx - R.x, oy = ty - R.y, dc = Math.max(0, Math.hypot(ox - eye[0], oy - eye[1]) - diag); if (!wide && dc > far1) continue;
          if (vp[3] * ox + vp[7] * oy + vp[15] < -diag) continue;   // derrière la caméra
          const lod = Math.max(.09, Math.min(1, 60 / Math.hypot(dc, eye[2]))), m = Math.ceil(n * lod); points(l.buf, m, o, [ox, oy, 0], px * sz / Math.sqrt(lod), l.live, 1); drawn += m;
        }
      }
      if (show.scan) scans.forEach((s, i) => { const a = t - s.t; if (a > 1500) return; const old = scans.length - 1 - i; points(s.b, s.n, 0, [s.x - R.x, s.y - R.y, .02], px * (old ? .07 : .12), 1, old ? .5 : 1); drawn += s.n; });
      gl.disableVertexAttribArray(P.a.a);
      if (f) {
        const rel = a => [a[0] - R.x, a[1] - R.y], cs = Math.cos(R.psi), sn = Math.sin(R.psi);
        if (f.pred && !wide) for (const [k, wd, zz, col] of [['mpc', .5, .08, [.2, .55, .93, 1]], ['ai', .17, .12, [.906, .4, .141, 1]]]) if (f.pred[k]) ribbon([[cs * 2, sn * 2], ...f.pred[k].xy.map(rel).filter(a => cs * a[0] + sn * a[1] > 3)], wd, zz, col, vp);
        if (wide || mode === 'dessus') { const s = D * (wide ? .014 : .02), g = (a, b) => [cs * a - sn * b, sn * a + cs * b]; gl.disable(gl.DEPTH_TEST); for (const [k, c] of [[1.35, [.047, .051, .063, 1]], [1, [1, 1, 1, 1]]]) { const v = [g(1.7 * s * k, 0), g(-s * k, s * k), g(-.5 * s * k, 0), g(-s * k, -s * k)]; gl.useProgram(L.p); gl.uniformMatrix4fv(L.u.vp, false, vp); gl.uniform4fv(L.u.c, c); gl.bindBuffer(gl.ARRAY_BUFFER, dyn); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([...v[0], 2, ...v[1], 2, ...v[2], 2, ...v[0], 2, ...v[2], 2, ...v[3], 2]), gl.DYNAMIC_DRAW); gl.enableVertexAttribArray(L.a.p); gl.vertexAttribPointer(L.a.p, 3, gl.FLOAT, false, 0, 0); gl.drawArrays(gl.TRIANGLES, 0, 6); } gl.enable(gl.DEPTH_TEST); }
        else {
          spin = (spin + f.v / 3.6 / .36 * dt) % 6.28318; gl.useProgram(K.p); gl.uniformMatrix4fv(K.u.vp, false, vp); gl.bindBuffer(gl.ARRAY_BUFFER, carBuf); for (const [n, s, o] of [['p', 3, 0], ['n', 3, 12], ['c', 4, 24]]) { gl.enableVertexAttribArray(K.a[n]); gl.vertexAttribPointer(K.a[n], s, gl.FLOAT, false, 40, o); }
          const B = [cs, sn, 0, 0, -sn, cs, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1], go = (n, m) => { gl.uniformMatrix4fv(K.u.m, false, m); gl.drawArrays(gl.TRIANGLES, ...mesh.parts[n]); }, c2 = Math.cos(spin), s2 = Math.sin(spin), rot = [c2, 0, -s2, 0, 0, 1, 0, 0, s2, 0, c2, 0, 0, 0, 0, 1], at = (X, Y, a) => m4(B, m4([Math.cos(a), Math.sin(a), 0, 0, -Math.sin(a), Math.cos(a), 0, 0, 0, 0, 1, 0, X, Y, .36, 1], rot));
          gl.uniform1f(K.u.glow, 0); go('body', B); for (const s of [1, -1]) { go('wf', at(1.98, s * .8, f.delta)); go('wr', at(-1.62, s * .775, 0)); } gl.uniform1f(K.u.glow, f.thr < -.02 ? 2.5 : -.8); go('lamp', B); gl.disableVertexAttribArray(K.a.n); gl.disableVertexAttribArray(K.a.c);
        }
      }
      return drawn;
    }
  };
}
