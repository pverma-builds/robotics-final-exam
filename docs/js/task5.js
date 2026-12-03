// Task 5 - Graph SLAM: world, factors, Levenberg-Marquardt (+ Schur), ring edges, bearing-only
import * as la from './la.js';
import * as ui from './ui.js';

const { wrap } = la;
const L = ui.layout({
  page: 'task5.html', code: 'task5_graph_slam',
  kicker: 'Task 5 · SLAM seminar · Graph SLAM',
  title: 'Graph SLAM: build the graph, then optimise it',
  text: 'A robot drives a loop with noisy odometry and measures landmarks on six obstacles. Poses and landmarks are nodes, measurements are factors, and Levenberg-Marquardt minimises ½Σ eᵀΩe. Change the noise, the loop closures, add landmark ring edges, eliminate the landmarks with the Schur complement, or switch to a bearing-only camera, then step through the solver.',
  chips: ['factor graph', 'H = ΣJᵀΩJ', 'LM damping', 'Schur complement', 'bearing-only + scale'],
  legend: [ui.legendItem('#16a34a', 'ground truth'), ui.legendItem('#ef4444', 'odometry guess'), ui.legendItem('#2563eb', 'estimate'),
    ui.legendItem('#f59e0b', 'loop closures'), ui.legendItem('#a855f7', 'ring edges')].join(''),
  hint: 'drag = pan · scroll = zoom · double-click = fit',
});

const S = {
  seed: 10, N: 36, Rmax: 9.5, maxObs: 10,
  sOt: 0.02, sOth: 0.01, sR: 0.05, sB: 0.02, drift: 1,
  loops: { 6: false, 12: true, 18: false }, endStart: true, ring: false, sLL: 0.05,
  bearing: false, depth: 5, minViews: 2, schur: false,
  lam0: 1e-3, maxIt: 60, wPrior: 1e6, animMs: 350,
};
const VIS = { gt: true, init: true, est: true, lms: true, odo: false, loop: true, obs: false, ringE: true, blobs: true, err: false };

// ---------- SE(2) toolbox ----------
const R2 = la.rot2;
function relPose(xi, xj) { const RiT = la.T(R2(xi[2])); const dt = la.mv(RiT, [xj[0] - xi[0], xj[1] - xi[1]]); return [dt[0], dt[1], wrap(xj[2] - xi[2])]; }
function compose(xi, z) { const p = la.mv(R2(xi[2]), [z[0], z[1]]); return [xi[0] + p[0], xi[1] + p[1], wrap(xi[2] + z[2])]; }

// ---------- world (same construction as the notebook, JS random numbers) ----------
const BLOBS = [
  { mu: [-4.5, -2.0], s: [1.6, 1.0], rot: 0.3, col: '#d62728' }, { mu: [4.5, -2.0], s: [1.5, 0.9], rot: -0.4, col: '#2ca02c' },
  { mu: [0.0, 3.2], s: [1.8, 0.9], rot: 0.1, col: '#9467bd' }, { mu: [0.0, 10.5], s: [1.7, 1.0], rot: 0.2, col: '#ff7f0e' },
  { mu: [-12.5, -4.0], s: [1.6, 1.0], rot: 1.2, col: '#1f77b4' }, { mu: [12.5, -4.0], s: [1.6, 1.0], rot: 0.5, col: '#8c564b' },
];
function trajectory(N) {
  const a = 9.0, b = 6.5, r = 3.0, pts = [], tans = [], n = 300;
  const line = (p0, p1) => { const d = la.sub(p1, p0), l = la.norm(d); for (let k = 0; k < n; k++) { pts.push(la.add(p0, la.scale(d, k / n))); tans.push(la.scale(d, 1 / l)); } };
  const arc = (c, a0, a1) => { for (let k = 0; k < n; k++) { const t = a0 + ((a1 - a0) * k) / n; pts.push([c[0] + r * Math.cos(t), c[1] + r * Math.sin(t)]); tans.push([-Math.sin(t), Math.cos(t)]); } };
  line([a, -(b - r)], [a, b - r]); arc([a - r, b - r], 0, Math.PI / 2);
  line([a - r, b], [-(a - r), b]); arc([-(a - r), b - r], Math.PI / 2, Math.PI);
  line([-a, b - r], [-a, -(b - r)]); arc([-(a - r), -(b - r)], Math.PI, 1.5 * Math.PI);
  line([-(a - r), -b], [a - r, -b]); arc([a - r, -(b - r)], 1.5 * Math.PI, 2 * Math.PI);
  const cum = [0];
  for (let i = 1; i < pts.length; i++) cum.push(cum[i - 1] + la.norm(la.sub(pts[i], pts[i - 1])));
  const total = cum[cum.length - 1] + la.norm(la.sub(pts[0], pts[pts.length - 1]));
  const out = [];
  for (let i = 0; i < N; i++) {
    const s = (b - r + (total * i) / N) % total;
    let idx = cum.findIndex((c) => c >= s); if (idx < 0) idx = 0;
    out.push([pts[idx][0], pts[idx][1], Math.atan2(tans[idx][1], tans[idx][0])]);
  }
  return out;
}
function blobSigma(b) { const RS = la.mul(R2(b.rot), [[b.s[0], 0], [0, b.s[1]]]); return la.mul(RS, la.T(RS)); }
function chol2(A) { const l11 = Math.sqrt(A[0][0]), l21 = A[1][0] / l11, l22 = Math.sqrt(A[1][1] - l21 * l21); return [[l11, 0], [l21, l22]]; }

let W = null; // the world + measurements
function buildWorld() {
  const rng = la.makeRng(S.seed * 7919 + 13);
  const poses = trajectory(S.N), lms = [], blobOf = [];
  BLOBS.forEach((b, bi) => {
    const Lc = chol2(blobSigma(b));
    for (let k = 0; k < 12; k++) {
      const t = (k / 12) * 2 * Math.PI, uu = [1.6 * Math.cos(t), 1.6 * Math.sin(t)];
      const p = la.add(b.mu, la.mv(Lc, uu));
      lms.push([p[0] + rng.normal(0, 0.05), p[1] + rng.normal(0, 0.05)]); blobOf.push(bi);
    }
  });
  const N = S.N, M = lms.length;
  const Opp = [[1 / S.sOt ** 2, 0, 0], [0, 1 / S.sOt ** 2, 0], [0, 0, 1 / S.sOth ** 2]];
  const Opl = [[1 / S.sR ** 2, 0], [0, 1 / S.sB ** 2]];
  const noisyRel = (i, j) => { const z = relPose(poses[i], poses[j]); z[0] += rng.normal(0, S.sOt); z[1] += rng.normal(0, S.sOt); z[2] = wrap(z[2] + rng.normal(0, S.sOth)); return z; };
  const odo = [];
  for (let i = 0; i < N - 1; i++) odo.push({ i, j: i + 1, z: noisyRel(i, i + 1), O: Opp });
  const loopsBy = {};
  for (const st of [6, 12, 18]) { loopsBy[st] = []; for (let i = 0; i + st < N; i++) loopsBy[st].push({ i, j: i + st, z: noisyRel(i, i + st), O: Opp }); }
  const endStart = { i: N - 1, j: 0, z: noisyRel(N - 1, 0), O: Opp };
  const obs = [];
  for (let i = 0; i < N; i++) {
    const cand = lms.map((m, k) => [k, Math.hypot(m[0] - poses[i][0], m[1] - poses[i][1])]).filter((c) => c[1] < S.Rmax).sort((a, b) => a[1] - b[1]).slice(0, S.maxObs);
    for (const [k] of cand) obs.push(meas(i, k));
  }
  function meas(i, k) {
    const dx = lms[k][0] - poses[i][0], dy = lms[k][1] - poses[i][1];
    return { i, k, z: [Math.hypot(dx, dy) + rng.normal(0, S.sR), wrap(Math.atan2(dy, dx) - poses[i][2] + rng.normal(0, S.sB))], O: Opl };
  }
  const seen = new Set(obs.map((o) => o.k));
  let forced = 0;
  for (let k = 0; k < M; k++) if (!seen.has(k)) {
    let bi = 0, bd = 1e9; poses.forEach((p, i) => { const dd = Math.hypot(p[0] - lms[k][0], p[1] - lms[k][1]); if (dd < bd) { bd = dd; bi = i; } });
    obs.push(meas(bi, k)); forced++;
  }
  const ring = [];
  for (let b = 0; b < BLOBS.length; b++) {
    const ids = blobOf.map((bb, k) => (bb === b ? k : -1)).filter((k) => k >= 0);
    ids.forEach((a, j) => { const c = ids[(j + 1) % ids.length]; ring.push({ a, b: c, z: [lms[c][0] - lms[a][0] + rng.normal(0, S.sLL), lms[c][1] - lms[a][1] + rng.normal(0, S.sLL)] }); });
  }
  // initial guess: integrate odometry with extra drift, back-project landmarks
  const pe = [poses[0].slice()];
  for (let i = 0; i < N - 1; i++) {
    const z = odo[i].z;
    pe.push(compose(pe[i], [z[0] + rng.normal(0, 0.05 * S.drift), z[1] + rng.normal(0, 0.05 * S.drift), z[2] + rng.normal(0, 0.02 * S.drift)]));
  }
  const le = new Array(M).fill(null);
  for (const o of obs) if (!le[o.k]) {
    const p = pe[o.i], v = la.mv(R2(p[2]), [o.z[0] * Math.cos(o.z[1]), o.z[0] * Math.sin(o.z[1])]);
    le[o.k] = [p[0] + v[0] + rng.normal(0, 0.2), p[1] + v[1] + rng.normal(0, 0.2)];
  }
  const views = new Array(M).fill(0); obs.forEach((o) => views[o.k]++);
  W = { poses, lms, blobOf, N, M, odo, loopsBy, endStart, obs, ring, pe, le, views, forced, Opl };
}

// ---------- graph from the current options ----------
function graph() {
  const pp = [...W.odo];
  for (const st of [6, 12, 18]) if (S.loops[st]) pp.push(...W.loopsBy[st]);
  if (S.endStart) pp.push(W.endStart);
  const well = W.views.map((v) => v >= S.minViews);
  const pl = S.bearing ? W.obs.filter((o) => well[o.k]).map((o) => ({ ...o, z: [o.z[1]], O: [[1 / S.sB ** 2]], b: true })) : W.obs;
  const ll = S.ring ? W.ring.map((r) => ({ ...r, O: [[1 / S.sLL ** 2, 0], [0, 1 / S.sLL ** 2]] })) : [];
  return { pp, pl, ll, well };
}
function initialState() {
  const x = [];
  W.pe.forEach((p) => x.push(...p));
  if (S.bearing) { // camera: no range -> put each landmark at 'depth' along its first ray
    const done = new Array(W.M).fill(false), le = new Array(W.M).fill(null);
    for (const o of W.obs) if (!done[o.k]) { const p = W.pe[o.i], a = p[2] + o.z[1]; le[o.k] = [p[0] + S.depth * Math.cos(a), p[1] + S.depth * Math.sin(a)]; done[o.k] = true; }
    le.forEach((m) => x.push(...m));
  } else W.le.forEach((m) => x.push(...m));
  return x;
}

// ---------- residuals + Jacobians ----------
const pIdx = (i) => 3 * i, mIdx = (k) => 3 * W.N + 2 * k;
const P3 = (x, i) => [x[3 * i], x[3 * i + 1], x[3 * i + 2]], M2 = (x, k) => [x[mIdx(k)], x[mIdx(k) + 1]];
function rPP(xi, xj, z) { const e = la.sub(relPose(xi, xj), z); e[2] = wrap(e[2]); return e; }
function jPP(xi, xj) {
  const RiT = la.T(R2(xi[2])), dp = [xj[0] - xi[0], xj[1] - xi[1]];
  const Sdp = [-dp[1], dp[0]], t = la.mv(RiT, Sdp);
  const Ji = [[-RiT[0][0], -RiT[0][1], -t[0]], [-RiT[1][0], -RiT[1][1], -t[1]], [0, 0, -1]];
  const Jj = [[RiT[0][0], RiT[0][1], 0], [RiT[1][0], RiT[1][1], 0], [0, 0, 1]];
  return [Ji, Jj];
}
function rPL(xi, m, z, bearingOnly) {
  const dx = m[0] - xi[0], dy = m[1] - xi[1];
  const br = wrap(Math.atan2(dy, dx) - xi[2] - (bearingOnly ? z[0] : z[1]));
  return bearingOnly ? [br] : [Math.hypot(dx, dy) - z[0], br];
}
function jPL(xi, m, bearingOnly) {
  const dx = m[0] - xi[0], dy = m[1] - xi[1], r = Math.hypot(dx, dy), q = r * r;
  const Jp = [[-dx / r, -dy / r, 0], [dy / q, -dx / q, -1]], Jm = [[dx / r, dy / r], [-dy / q, dx / q]];
  return bearingOnly ? [[Jp[1]], [Jm[1]]] : [Jp, Jm];
}
function quad(e, O) { let s = 0; for (let i = 0; i < e.length; i++) for (let j = 0; j < e.length; j++) s += e[i] * O[i][j] * e[j]; return 0.5 * s; }
function cost(x, G) {
  let c = 0;
  for (const f of G.pp) c += quad(rPP(P3(x, f.i), P3(x, f.j), f.z), f.O);
  for (const f of G.pl) c += quad(rPL(P3(x, f.i), M2(x, f.k), f.z, !!f.b), f.O);
  for (const f of G.ll) { const a = M2(x, f.a), b = M2(x, f.b); c += quad([b[0] - a[0] - f.z[0], b[1] - a[1] - f.z[1]], f.O); }
  return c;
}
function linearize(x, G) {
  const D = 3 * W.N + 2 * W.M;
  const H = la.zeros(D, D), b = new Array(D).fill(0);
  const scatter = (ia, Ja, ib, Jb, O, e) => {
    const OJa = la.mul(O, Ja), OJb = la.mul(O, Jb);
    const blocks = [[ia, Ja, ia, OJa], [ia, Ja, ib, OJb], [ib, Jb, ia, OJa], [ib, Jb, ib, OJb]];
    for (const [r0, Jr, c0, OJc] of blocks) {
      const B = la.mul(la.T(Jr), OJc);
      for (let i = 0; i < B.length; i++) for (let j = 0; j < B[0].length; j++) H[r0 + i][c0 + j] += B[i][j];
    }
    const Oe = la.mv(O, e);
    la.mv(la.T(Ja), Oe).forEach((v, i) => { b[ia + i] += v; });
    la.mv(la.T(Jb), Oe).forEach((v, i) => { b[ib + i] += v; });
  };
  for (const f of G.pp) { const xi = P3(x, f.i), xj = P3(x, f.j); const [Ji, Jj] = jPP(xi, xj); scatter(pIdx(f.i), Ji, pIdx(f.j), Jj, f.O, rPP(xi, xj, f.z)); }
  for (const f of G.pl) { const xi = P3(x, f.i), m = M2(x, f.k); const [Jp, Jm] = jPL(xi, m, !!f.b); scatter(pIdx(f.i), Jp, mIdx(f.k), Jm, f.O, rPL(xi, m, f.z, !!f.b)); }
  for (const f of G.ll) { const a = M2(x, f.a), bb = M2(x, f.b); scatter(mIdx(f.a), [[-1, 0], [0, -1]], mIdx(f.b), [[1, 0], [0, 1]], f.O, [bb[0] - a[0] - f.z[0], bb[1] - a[1] - f.z[1]]); }
  return { H, b };
}
// Schur: eliminate landmarks, solve the pose-only system, back-substitute
function schurSolve(A, b) {
  const P = 3 * W.N, D = b.length;
  const sl = (r0, r1, c0, c1) => A.slice(r0, r1).map((r) => r.slice(c0, c1));
  const App = sl(0, P, 0, P), Apl = sl(0, P, P, D), All = sl(P, D, P, D);
  const bp = b.slice(0, P), bl = b.slice(P);
  let AllInv;
  if (!S.ring) { // block diagonal: invert each 2x2 landmark block
    AllInv = la.zeros(D - P, D - P);
    for (let k = 0; k < W.M; k++) {
      const a = All[2 * k][2 * k], c = All[2 * k][2 * k + 1], d = All[2 * k + 1][2 * k], e = All[2 * k + 1][2 * k + 1], det = a * e - c * d;
      AllInv[2 * k][2 * k] = e / det; AllInv[2 * k][2 * k + 1] = -c / det; AllInv[2 * k + 1][2 * k] = -d / det; AllInv[2 * k + 1][2 * k + 1] = a / det;
    }
  } else AllInv = la.inv(All);
  const AplAi = la.mul(Apl, AllInv);
  const Sm = la.msub(App, la.mul(AplAi, la.T(Apl)));
  const rhs = la.sub(bp, la.mv(AplAi, bl));
  const dxp = la.solve(Sm, rhs).map((v) => -v);
  const dxl = la.mv(AllInv, la.add(bl, la.mv(la.T(Apl), dxp))).map((v) => -v);
  return { dx: [...dxp, ...dxl], Ssize: P };
}

// ---------- LM solver state (so it can be stepped) ----------
let G = null, X = null, X0 = null, lam = 0, hist = [], its = 0, done = false, lastH = null, tSolve = 0;
function resetSolver() {
  G = graph(); X = initialState(); X0 = X.slice(); lam = S.lam0; its = 0; done = false;
  hist = [cost(X, G)]; lastH = null; tSolve = 0;
}
function lmStep() {
  if (done) return false;
  const t0 = performance.now();
  const { H, b } = linearize(X, G);
  const prior = W.poses[0];
  for (let i = 0; i < 3; i++) { H[i][i] += S.wPrior; b[i] += S.wPrior * (i === 2 ? wrap(X[i] - prior[i]) : X[i] - prior[i]); }
  const D = b.length;
  const A = H.map((r, i) => { const rr = r.slice(); rr[i] += lam * (H[i][i] + 1e-12) + 1e-9; return rr; });
  let dx;
  if (S.schur) dx = schurSolve(A, b).dx; else { const s = la.solve(A, b); dx = s ? s.map((v) => -v) : new Array(D).fill(0); }
  dx[0] = dx[1] = dx[2] = 0;
  const xt = X.map((v, i) => v + dx[i]);
  for (let i = 0; i < W.N; i++) xt[3 * i + 2] = wrap(xt[3 * i + 2]);
  const c0 = hist[hist.length - 1], ct = cost(xt, G);
  its++;
  if (ct < c0) {
    const imp = c0 - ct;
    X = xt; lam = Math.max(lam * 0.5, 1e-12); hist.push(ct);
    if (la.norm(dx) < 1e-7 || imp < 1e-10 || imp < 1e-8 * ct) done = true;
  } else {
    lam = Math.min(lam * 10, 1e12); hist.push(c0);
    if (lam >= 1e6) done = true;
  }
  if (its >= S.maxIt) done = true;
  lastH = H;
  tSolve += performance.now() - t0;
  return !done;
}
function metrics(x) {
  let s = 0; for (let i = 0; i < W.N; i++) s += (x[3 * i] - W.poses[i][0]) ** 2 + (x[3 * i + 1] - W.poses[i][1]) ** 2;
  const ate = Math.sqrt(s / W.N);
  const mask = G.well && S.bearing ? G.well : W.lms.map(() => true);
  let sl = 0, n = 0, se = 0, st = 0;
  const idx = [];
  for (let k = 0; k < W.M; k++) if (mask[k]) { const m = M2(x, k); sl += (m[0] - W.lms[k][0]) ** 2 + (m[1] - W.lms[k][1]) ** 2; n++; idx.push(k); }
  for (let a = 0; a < idx.length; a++) for (let c = a + 1; c < idx.length; c++) {
    const ma = M2(x, idx[a]), mc = M2(x, idx[c]);
    se += Math.hypot(ma[0] - mc[0], ma[1] - mc[1]); st += Math.hypot(W.lms[idx[a]][0] - W.lms[idx[c]][0], W.lms[idx[a]][1] - W.lms[idx[c]][1]);
  }
  return { ate, rmse: Math.sqrt(sl / Math.max(1, n)), scale: se / st, nl: n };
}

// ---------- 2D canvas view ----------
const cv = document.createElement('canvas');
cv.style.width = '100%'; cv.style.height = '100%'; cv.style.display = 'block'; cv.style.cursor = 'grab';
L.view.append(cv);
const cam = { cx: 0, cy: 1, s: 0 };
function fit() { const w = cv.clientWidth, h = cv.clientHeight; cam.s = Math.min(w / 34, h / 30); cam.cx = 0; cam.cy = 1.5; draw(); }
let drag = null;
cv.addEventListener('mousedown', (e) => { drag = [e.clientX, e.clientY, cam.cx, cam.cy]; cv.style.cursor = 'grabbing'; });
window.addEventListener('mouseup', () => { drag = null; cv.style.cursor = 'grab'; });
window.addEventListener('mousemove', (e) => { if (!drag) return; cam.cx = drag[2] - (e.clientX - drag[0]) / cam.s; cam.cy = drag[3] + (e.clientY - drag[1]) / cam.s; draw(); });
cv.addEventListener('wheel', (e) => { e.preventDefault(); cam.s *= Math.exp(-e.deltaY * 0.0015); draw(); }, { passive: false });
cv.addEventListener('dblclick', fit);
new ResizeObserver(() => { if (!cam.s) fit(); else draw(); }).observe(L.view);
ui.onTheme(() => draw());

function draw() {
  if (!W) return;
  const dpr = Math.min(2, window.devicePixelRatio || 1), w = cv.clientWidth, h = cv.clientHeight;
  if (!w || !h) return;
  cv.width = w * dpr; cv.height = h * dpr;
  const g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0);
  const css = getComputedStyle(document.documentElement), dark = ui.isDark();
  g.fillStyle = css.getPropertyValue('--view-bg'); g.fillRect(0, 0, w, h);
  const X_ = (x) => w / 2 + (x - cam.cx) * cam.s, Y_ = (y) => h / 2 - (y - cam.cy) * cam.s;
  // grid
  g.strokeStyle = dark ? '#1f2530' : '#e1e5eb'; g.lineWidth = 1;
  for (let k = -20; k <= 20; k += 2) { g.beginPath(); g.moveTo(X_(k), Y_(-20)); g.lineTo(X_(k), Y_(20)); g.stroke(); g.beginPath(); g.moveTo(X_(-20), Y_(k)); g.lineTo(X_(20), Y_(k)); g.stroke(); }
  if (VIS.blobs) BLOBS.forEach((b) => { // 1-sigma and 1.6-sigma ellipses
    const Sg = blobSigma(b), ev = la.eigSym(Sg), ang = Math.atan2(Sg[1][0] !== 0 ? ev[0] - Sg[0][0] : 0, Sg[1][0] !== 0 ? Sg[1][0] : 1);
    const a0 = Sg[0][1] === 0 ? 0 : Math.atan2(ev[0] - Sg[0][0], Sg[0][1]);
    for (const [k, fill] of [[1, true], [1.6, false]]) {
      g.beginPath(); g.ellipse(X_(b.mu[0]), Y_(b.mu[1]), k * Math.sqrt(ev[0]) * cam.s, k * Math.sqrt(ev[1]) * cam.s, -a0, 0, 2 * Math.PI);
      if (fill) { g.fillStyle = b.col + '33'; g.fill(); } else { g.setLineDash([4, 4]); g.strokeStyle = b.col + 'aa'; g.stroke(); g.setLineDash([]); }
    }
    void ang;
  });
  const P = (x, i) => [x[3 * i], x[3 * i + 1], x[3 * i + 2]];
  const loopPath = (getP, color, width, dash) => {
    g.beginPath(); for (let i = 0; i <= W.N; i++) { const p = getP(i % W.N); i ? g.lineTo(X_(p[0]), Y_(p[1])) : g.moveTo(X_(p[0]), Y_(p[1])); }
    g.strokeStyle = color; g.lineWidth = width; g.setLineDash(dash || []); g.stroke(); g.setLineDash([]);
  };
  const edge = (p, q, color, width = 1) => { g.beginPath(); g.moveTo(X_(p[0]), Y_(p[1])); g.lineTo(X_(q[0]), Y_(q[1])); g.strokeStyle = color; g.lineWidth = width; g.stroke(); };
  // factor edges on the current estimate
  if (VIS.obs) G.pl.forEach((f) => edge(P(X, f.i), M2(X, f.k), dark ? 'rgba(148,163,184,0.12)' : 'rgba(100,116,139,0.13)'));
  if (VIS.loop) G.pp.filter((f) => f.j !== f.i + 1).forEach((f) => edge(P(X, f.i), P(X, f.j), 'rgba(245,158,11,0.55)', 1.2));
  if (VIS.ringE) G.ll.forEach((f) => edge(M2(X, f.a), M2(X, f.b), 'rgba(168,85,247,0.8)', 1.4));
  if (VIS.gt) loopPath((i) => W.poses[i], '#16a34a', 2, [6, 5]);
  if (VIS.init) loopPath((i) => P(X0, i), 'rgba(239,68,68,0.6)', 1.3);
  if (VIS.est) loopPath((i) => P(X, i), '#2563eb', 2);
  if (VIS.err) for (let i = 0; i < W.N; i++) edge(P(X, i), W.poses[i], '#ef4444', 1);
  // poses as small triangles
  if (VIS.est) for (let i = 0; i < W.N; i++) {
    const p = P(X, i), sz = 0.32 * cam.s, c = Math.cos(-p[2]), s = Math.sin(-p[2]);
    const pt = (a, b) => [X_(p[0]) + (a * c - b * s) * sz, Y_(p[1]) + (a * s + b * c) * sz];
    g.beginPath(); g.moveTo(...pt(0.9, 0)); g.lineTo(...pt(-0.5, 0.45)); g.lineTo(...pt(-0.5, -0.45)); g.closePath();
    g.fillStyle = i === 0 ? '#0f172a' : '#2563eb'; g.fill();
  }
  if (VIS.lms) {
    W.lms.forEach((m) => { const x = X_(m[0]), y = Y_(m[1]), r = 3; g.strokeStyle = '#16a34a'; g.lineWidth = 1.3; g.beginPath(); g.moveTo(x - r, y - r); g.lineTo(x + r, y + r); g.moveTo(x - r, y + r); g.lineTo(x + r, y - r); g.stroke(); });
    for (let k = 0; k < W.M; k++) {
      const m = M2(X, k), excl = S.bearing && !G.well[k];
      g.beginPath(); g.arc(X_(m[0]), Y_(m[1]), excl ? 2 : 2.6, 0, 2 * Math.PI);
      g.fillStyle = excl ? 'rgba(239,68,68,0.5)' : dark ? '#e2e8f0' : '#0f172a'; g.fill();
    }
  }
  g.fillStyle = dark ? '#94a3b8' : '#64748b'; g.font = '11px Inter, sans-serif';
  g.fillText('pose 0 (anchored)', X_(W.poses[0][0]) + 8, Y_(W.poses[0][1]) - 8);
}

// ---------- controls ----------
const Pn = L.panel;
const gS = ui.group(Pn, 'Solve');
const btn = ui.buttons(gS, [
  ['solve', 'Solve', () => { stopAnim(); while (lmStep()); update(); }, true],
  ['anim', '▶ Animate', () => { stopAnim(); anim = setInterval(() => { const more = lmStep(); update(); if (!more) stopAnim(); }, S.animMs); }],
  ['step', 'One LM step', () => { stopAnim(); lmStep(); update(); }],
  ['reset', 'Reset to guess', () => { stopAnim(); resetSolver(); update(); }],
]);
ui.buttons(gS, [['add', '+ Add to comparison', () => addRow()], ['new', 'New random noise', () => { S.seed++; seedF.set(S.seed); rebuild(); }]]);
let anim = null;
function stopAnim() { if (anim) { clearInterval(anim); anim = null; } }
ui.note(gS, 'Every change below rebuilds the graph and restarts from the odometry guess.');

const gG = ui.group(Pn, 'Graph construction (5.1)');
[6, 12, 18].forEach((st) => ui.toggle(gG, { label: `loop closures i → i+${st}`, value: S.loops[st], onChange: (v) => { S.loops[st] = v; restart(); } }));
ui.toggle(gG, { label: 'end → start closure', value: S.endStart, onChange: (v) => { S.endStart = v; restart(); } });
ui.toggle(gG, { label: 'landmark ring edges (same blob)', value: S.ring, onChange: (v) => { S.ring = v; restart(); } });
ui.slider(gG, { label: 'ring edge σ', min: 0.005, max: 0.5, step: 0.005, value: S.sLL, unit: 'm', onChange: (v) => { S.sLL = v; rebuild(); } });
ui.toggle(gG, { label: 'Schur complement (eliminate landmarks)', value: S.schur, onChange: (v) => { S.schur = v; restart(); } });
ui.select(gG, { label: 'preset', options: [['vanilla', 'vanilla (Part 4)'], ['none', 'no loop closure'], ['sparse', 'sparse LC (end → start)'], ['dense', 'dense LC (6, 12, 18)'], ['ring', 'vanilla + ring edges'], ['dr', 'dense + ring']], value: 'vanilla', onChange: (v) => preset(v) });

const gB = ui.group(Pn, 'Bearing-only camera (5.2)', false);
ui.toggle(gB, { label: 'bearing-only factors (drop the range)', value: S.bearing, onChange: (v) => { S.bearing = v; restart(); } });
ui.slider(gB, { label: 'start depth along the ray', min: 0.5, max: 20, step: 0.5, value: S.depth, unit: 'm', onChange: (v) => { S.depth = v; restart(); } });
ui.slider(gB, { label: 'min views per landmark', min: 1, max: 5, step: 1, value: S.minViews, onChange: (v) => { S.minViews = v; restart(); } });
ui.note(gB, 'A landmark seen from one pose is only a ray (no depth). Set min views = 1 to see what happens (red dots = excluded landmarks).');

const gN = ui.group(Pn, 'Noise + sensor', false);
ui.slider(gN, { label: 'odometry σ translation', min: 0.001, max: 0.2, step: 0.001, value: S.sOt, unit: 'm', onChange: (v) => { S.sOt = v; rebuild(); } });
ui.slider(gN, { label: 'odometry σ rotation', min: 0.001, max: 0.1, step: 0.001, value: S.sOth, unit: 'rad', onChange: (v) => { S.sOth = v; rebuild(); } });
ui.slider(gN, { label: 'range σ', min: 0.005, max: 0.5, step: 0.005, value: S.sR, unit: 'm', onChange: (v) => { S.sR = v; rebuild(); } });
ui.slider(gN, { label: 'bearing σ', min: 0.002, max: 0.2, step: 0.002, value: S.sB, unit: 'rad', onChange: (v) => { S.sB = v; rebuild(); } });
ui.slider(gN, { label: 'initial guess drift ×', min: 0, max: 4, step: 0.1, value: S.drift, onChange: (v) => { S.drift = v; rebuild(); } });
ui.slider(gN, { label: 'sensor range', min: 3, max: 20, step: 0.5, value: S.Rmax, unit: 'm', onChange: (v) => { S.Rmax = v; rebuild(); } });
ui.slider(gN, { label: 'max landmarks per pose', min: 2, max: 30, step: 1, value: S.maxObs, onChange: (v) => { S.maxObs = v; rebuild(); } });
ui.slider(gN, { label: 'number of poses N', min: 12, max: 72, step: 1, value: S.N, onChange: (v) => { S.N = v; rebuild(); } });
const seedF = ui.numField(gN, { label: 'random seed', value: S.seed, step: 1, onChange: (v) => { S.seed = v; rebuild(); } });

const gL = ui.group(Pn, 'Solver', false);
ui.select(gL, { label: 'initial λ', options: [['1e-6', '1e-6'], ['1e-3', '1e-3 (notebook)'], ['1', '1'], ['100', '100']], value: '1e-3', onChange: (v) => { S.lam0 = +v; restart(); } });
ui.slider(gL, { label: 'max iterations', min: 1, max: 200, step: 1, value: S.maxIt, onChange: (v) => { S.maxIt = v; restart(); } });
ui.select(gL, { label: 'gauge prior on pose 0', options: [['1e6', '1e6 (notebook)'], ['1e2', '1e2 (weak)'], ['0', '0 (no anchor: gauge free)']], value: '1e6', onChange: (v) => { S.wPrior = +v; restart(); } });
ui.slider(gL, { label: 'animation step', min: 50, max: 1500, step: 50, value: S.animMs, unit: 'ms', onChange: (v) => { S.animMs = v; } });

ui.viewToggles(L.card, [
  { label: 'Truth', value: true, onChange: (v) => { VIS.gt = v; draw(); } },
  { label: 'Guess', value: true, onChange: (v) => { VIS.init = v; draw(); } },
  { label: 'Estimate', value: true, onChange: (v) => { VIS.est = v; draw(); } },
  { label: 'Landmarks', value: true, onChange: (v) => { VIS.lms = v; draw(); } },
  { label: 'Loop edges', value: true, onChange: (v) => { VIS.loop = v; draw(); } },
  { label: 'Observations', value: false, onChange: (v) => { VIS.obs = v; draw(); } },
  { label: 'Ring edges', value: true, onChange: (v) => { VIS.ringE = v; draw(); } },
  { label: 'Blobs', value: true, onChange: (v) => { VIS.blobs = v; draw(); } },
  { label: 'Errors', value: false, onChange: (v) => { VIS.err = v; draw(); } },
  { label: 'Fit', action: () => fit() },
]);
const bad = ui.badges(L.badges);

function preset(v) {
  const set = { vanilla: [0, 1, 0, 1, 0], none: [0, 0, 0, 0, 0], sparse: [0, 0, 0, 1, 0], dense: [1, 1, 1, 1, 0], ring: [0, 1, 0, 1, 1], dr: [1, 1, 1, 1, 1] }[v];
  S.loops[6] = !!set[0]; S.loops[12] = !!set[1]; S.loops[18] = !!set[2]; S.endStart = !!set[3]; S.ring = !!set[4];
  const tg = gG.querySelectorAll('.toggle input');
  tg[0].checked = S.loops[6]; tg[1].checked = S.loops[12]; tg[2].checked = S.loops[18]; tg[3].checked = S.endStart; tg[4].checked = S.ring;
  restart();
  while (lmStep());
  update();
}
function rebuild() { stopAnim(); buildWorld(); resetSolver(); update(); }
function restart() { stopAnim(); resetSolver(); update(); }

// ---------- readouts ----------
const R = L.readouts;
const rM = ui.rcard(R, 'Result', 'compared with the ground truth');
const rC = ui.rcard(R, 'LM cost per iteration', 'log scale');
rC.innerHTML = '<canvas class="chart"></canvas>';
const chart = new ui.Chart(rC.querySelector('canvas'), { series: [{ name: 'cost', color: '#2563eb', dots: true }], yLabel: 'iteration', window: 0, logY: true });
const rH = ui.rcard(R, 'Sparsity of H = ΣJᵀΩJ', 'poses first, then landmarks');
rH.innerHTML = '<canvas style="width:100%;aspect-ratio:1;display:block;max-width:300px;margin:auto"></canvas><p class="note" style="text-align:center">Each factor fills only the blocks of the 2 nodes it links. Dashed line = pose | landmark split (Schur).</p>';
const hCanvas = rH.querySelector('canvas');
const rT = ui.rcard(R, 'Comparison table', 'press “+ Add to comparison” after solving', true);
const rows = [];
function addRow() {
  const m = metrics(X);
  const name = [S.bearing ? `bearing-only (depth ${S.depth})` : 'range-bearing', S.endStart || S.loops[6] || S.loops[12] || S.loops[18] ? 'LC ' + [6, 12, 18].filter((s) => S.loops[s]).join('/') + (S.endStart ? '+end' : '') : 'no LC', S.ring ? 'ring' : '', S.schur ? 'Schur' : ''].filter(Boolean).join(' · ');
  rows.push([name, G.pp.length + G.pl.length + G.ll.length, m.ate, m.rmse, m.scale, its, hist[0], hist[hist.length - 1]]);
  renderRows();
}
function renderRows() {
  rT.innerHTML = rows.length ? `<div class="mat-wrap"><table class="mat"><thead><tr><th style="text-align:left">graph</th><th>factors</th><th>ATE [m]</th><th>lm RMSE [m]</th><th>scale</th><th>iters</th><th>cost start</th><th>cost end</th></tr></thead><tbody>
    ${rows.map((r) => `<tr><td style="text-align:left;font-family:var(--sans)">${r[0]}</td><td>${r[1]}</td><td>${r[2].toFixed(3)}</td><td>${r[3].toFixed(3)}</td><td>${r[4].toFixed(3)}</td><td>${r[5]}</td><td>${r[6].toFixed(0)}</td><td>${r[7].toFixed(1)}</td></tr>`).join('')}
    </tbody></table></div><div class="btns" style="margin-top:8px"><button class="btn" id="clr">Clear table</button></div>` : '<p class="note">Empty. Solve a graph, press “+ Add to comparison”, change the graph, solve again …</p>';
  const c = rT.querySelector('#clr'); if (c) c.onclick = () => { rows.length = 0; renderRows(); };
}

function drawH() {
  const c = hCanvas, sz = c.clientWidth || 280, dpr = Math.min(2, window.devicePixelRatio || 1);
  c.width = sz * dpr; c.height = sz * dpr;
  const g = c.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0);
  const D = 3 * W.N + 2 * W.M, H = lastH || linearize(X, G).H;
  const dark = ui.isDark();
  g.fillStyle = dark ? '#0f131a' : '#f8fafc'; g.fillRect(0, 0, sz, sz);
  const cell = sz / D;
  g.fillStyle = dark ? '#5b8cff' : '#2563eb';
  for (let i = 0; i < D; i++) for (let j = 0; j < D; j++) if (Math.abs(H[i][j]) > 1e-12) g.fillRect(j * cell, i * cell, Math.max(cell, 0.8), Math.max(cell, 0.8));
  const p = (3 * W.N) * cell;
  g.setLineDash([4, 3]); g.strokeStyle = '#ef4444'; g.beginPath(); g.moveTo(p, 0); g.lineTo(p, sz); g.moveTo(0, p); g.lineTo(sz, p); g.stroke(); g.setLineDash([]);
}

L.theory.innerHTML = `
<h2>What is computed</h2>
<div class="eq">state x = [poses (x, y, θ) × N ; landmarks (x, y) × M]            cost F(x) = ½ Σ eᵀ Ω e   (Ω = Σ⁻¹ = trust)
odometry / loop closure:  e = relative_pose(xᵢ, xⱼ) − z                range-bearing:  e = [|d| − r ,  wrap(atan2(d_y, d_x) − θᵢ − φ)]
ring edge:                e = (m_b − m_a) − z   (J = −I, +I)            bearing-only:   e = wrap(atan2(d_y, d_x) − θᵢ − φ)
linearise:  H = Σ JᵀΩJ ,  b = Σ JᵀΩe          LM:  (H + λ·diag H) Δ = −b ,  accept → λ/2 , reject → λ×10
gauge:  pin pose 0 with a strong prior        Schur:  S = H_pp − H_pl H_ll⁻¹ H_lp  (pose-only system, then back-substitute)</div>
<p><b>Why it works:</b> with Gaussian noise the most probable trajectory and map minimise this weighted sum of squared errors. <b>Loop closures</b> tie the end of the loop to the start and spread the drift. <b>Ring edges</b> make each obstacle rigid. <b>Schur</b> gives exactly the same answer by eliminating the landmarks. <b>Bearing-only:</b> one view is only a ray (no depth); with ≥ 2 views the depth comes from triangulation, and the scale is right only because the odometry is metric.</p>
<p class="note">This page uses its own JavaScript random numbers, so the values differ slightly from the Python notebook (same method; the notebook numbers are in the repository).</p>`;

function update() {
  const m = metrics(X);
  const c0 = hist[0], c1 = hist[hist.length - 1];
  bad.set([
    { t: `${done ? 'Converged' : its ? 'Iterating' : 'Odometry guess'} · iteration ${its} · λ = ${lam.toExponential(0)}`, cls: done ? 'good' : '' },
    S.bearing && { t: `Bearing-only: ${m.nl}/${W.M} landmarks used (seen ≥ ${S.minViews}×)`, cls: 'warn' },
    S.wPrior === 0 && { t: 'No anchor: the whole map can drift (gauge freedom)', cls: 'bad' },
    S.bearing && S.minViews < 2 && { t: 'Landmarks seen once have no depth: they can slide along their ray', cls: 'bad' },
  ]);
  rM.innerHTML = ui.statsHTML([
    { k: 'ATE [m]', v: m.ate.toFixed(3), cls: m.ate < 0.05 ? 'good' : m.ate > 0.2 ? 'bad' : '' },
    { k: 'landmark RMSE [m]', v: m.rmse.toFixed(3) },
    { k: 'scale ratio', v: m.scale.toFixed(3) },
    { k: 'iterations', v: String(its) },
    { k: 'cost start', v: c0.toFixed(0) }, { k: 'cost now', v: c1.toFixed(1) },
  ]) + `<dl class="kv" style="margin-top:8px"><dt>unknowns</dt><dd>${3 * W.N} pose + ${2 * W.M} landmark = ${3 * W.N + 2 * W.M}</dd>
    <dt>factors</dt><dd>${W.odo.length} odometry · ${G.pp.length - W.odo.length} loop · ${G.pl.length} ${S.bearing ? 'bearing' : 'range-bearing'} · ${G.ll.length} ring</dd>
    <dt>forced first sightings</dt><dd>${W.forced}</dd><dt>solve time</dt><dd>${tSolve.toFixed(0)} ms ${S.schur ? `(Schur: ${3 * W.N}×${3 * W.N} system)` : `(full ${3 * W.N + 2 * W.M}² system)`}</dd></dl>`;
  chart.setAll(hist.map((_, i) => i), [hist]);
  draw();
  drawH();
}

buildWorld();
resetSolver();
fit();
while (lmStep());
update();
