// Task 2 - UR3 iterative Newton-Euler dynamics on the real UR3 model
import * as la from './la.js';
import * as ui from './ui.js';
import { createViewer, frameAxes, setPose, Trail, mat, ghostify, label, THREE } from './viewer.js';
import { ColladaLoader } from 'three/addons/loaders/ColladaLoader.js';

const { rad, deg } = la;
const L = ui.layout({
  page: 'task2.html', code: 'task2_ur3_dynamics',
  kicker: 'Task 2 · Lecture 11 · Dynamics',
  title: 'UR3: Newton-Euler joint torques, live',
  text: 'The UR3 standard DH table is converted to Craig DH, then the outward/inward Newton-Euler passes give the joint torques for any q, q̇, q̈. They are split into τ = M(q)·q̈ + V(q,q̇) + G(q). Drag the joints, set speeds and accelerations, add a payload, or play a smooth trajectory and watch the torques.',
  chips: ['std → Craig DH', 'outward / inward NE', 'M · V · G', 'energy check', 'real UR3 meshes'],
  legend: [ui.legendItem('#7c3aed', 'flange path'), ui.legendItem('#f59e0b', 'centres of mass'), ui.legendItem('#ef4444', 'out of limits / collision / over torque')].join(''),
});

// ---------- data from the exam slide (standard DH) ----------
const a = [0, -0.24365, -0.21325, 0, 0, 0];
const d = [0.1519, 0, 0, 0.11235, 0.08535, 0.0819];
const alpha = [Math.PI / 2, 0, 0, Math.PI / 2, -Math.PI / 2, 0];
const COM_STD = [[0, -0.02, 0], [0.13, 0, 0.1157], [0.05, 0, 0.0238], [0, 0, 0.01], [0, 0, 0.01], [0, 0, -0.02]];
// std -> Craig: alpha, a slide one row down; CoM_C = [a_i,0,0] + Rx(alpha_i) CoM_std
const alphaC = [0, ...alpha.slice(0, 5)], aC = [0, ...a.slice(0, 5)], dC = d;
const COM = COM_STD.map((c, i) => la.add([a[i], 0, 0], la.mv(la.rotx(alpha[i]), c)));
// UR3 inertia tensors (Universal Robots description, cylinder approximation), in each link frame
const UR_I = [
  la.zeros(3, 3).map((r, i) => r.map((_, j) => (i === j ? [0.008093167, 0.008093167, 0.005625][i] : 0))),
  null, null,
  [[0.0016106415, 0, 0], [0, 0.0016106415, 0], [0, 0, 0.00225]],
  [[0.001572174, 0, 0], [0, 0.001572174, 0], [0, 0, 0.00225]],
  [[0.000136267, 0, 0], [0, 0.000136267, 0], [0, 0, 0.0001792]],
];
{ // upper arm + forearm tensors are rotated by Ry(90°) in the UR description
  const Ry = la.roty(Math.PI / 2);
  const rot = (D) => la.mul(la.mul(Ry, D), la.T(Ry));
  UR_I[1] = rot([[0.0217284919, 0, 0], [0, 0.0217284919, 0], [0, 0, 0.00961875]]);
  UR_I[2] = rot([[0.0065468091, 0, 0], [0, 0.0065468091, 0], [0, 0, 0.00354375]]);
}
const ZERO3 = la.zeros(3, 3);

const S = {
  mode: 'manual',
  q: [10, -60, 45, -30, 20, 15], qd: [0.5, -0.3, 0.4, 0.2, -0.6, 0.8], qdd: [1.0, 0.5, -0.8, 1.2, 0.3, -0.5],
  m: [2.0, 3.42, 1.26, 0.8, 0.8, 0.35], g: 9.81, inertia: 'zero', payload: 0, payloadZ: 0.05,
  qlim: [360, 360, 360, 360, 360, 360], tlim: [56, 56, 28, 12, 12, 12],
  A: [0, -90, 0, -90, 0, 0], B: [60, -40, -70, -60, 90, 45], T: 5, t: 0, playing: false, loop: true,
};

function link(i, qi) {
  const R = la.mul(la.rotx(alphaC[i]), la.rotz(qi));
  const P = la.add([aC[i], 0, 0], la.mv(la.rotx(alphaC[i]), [0, 0, dC[i]]));
  return { R, P };
}
// iterative Newton-Euler (same as the Python script, plus optional inertia + payload)
function NE(q, qd, qdd, grav) {
  const Z = [0, 0, 1];
  const Rs = [], Ps = [];
  for (let i = 0; i < 6; i++) { const l = link(i, q[i]); Rs.push(l.R); Ps.push(l.P); }
  Rs.push(la.eye(3)); Ps.push([0, 0, 0]);
  let w = [0, 0, 0], wd = [0, 0, 0], vd = [0, 0, grav];
  const F = [], N = [];
  let Fp = [0, 0, 0];
  const pp = [0, 0, S.payloadZ];
  for (let i = 0; i < 6; i++) {
    const Rt = la.T(Rs[i]);
    const wn = la.add(la.mv(Rt, w), la.scale(Z, qd[i]));
    const wdn = la.add(la.add(la.mv(Rt, wd), la.cross(la.mv(Rt, w), la.scale(Z, qd[i]))), la.scale(Z, qdd[i]));
    const vdn = la.mv(Rt, la.add(la.add(la.cross(wd, Ps[i]), la.cross(w, la.cross(w, Ps[i]))), vd));
    const vdc = la.add(la.add(la.cross(wdn, COM[i]), la.cross(wn, la.cross(wn, COM[i]))), vdn);
    F.push(la.scale(vdc, S.m[i]));
    const I = S.inertia === 'ur' ? UR_I[i] : ZERO3;
    N.push(la.add(la.mv(I, wdn), la.cross(wn, la.mv(I, wn))));
    if (i === 5 && S.payload > 0) {
      const vp = la.add(la.add(la.cross(wdn, pp), la.cross(wn, la.cross(wn, pp))), vdn);
      Fp = la.scale(vp, S.payload);
    }
    w = wn; wd = wdn; vd = vdn;
  }
  let f = [0, 0, 0], n = [0, 0, 0];
  const tau = [0, 0, 0, 0, 0, 0];
  for (let i = 5; i >= 0; i--) {
    const Rn = Rs[i + 1], Pn = Ps[i + 1];
    let fN = la.add(la.mv(Rn, f), F[i]);
    let nN = la.add(la.add(la.add(N[i], la.mv(Rn, n)), la.cross(COM[i], F[i])), la.cross(Pn, la.mv(Rn, f)));
    if (i === 5 && S.payload > 0) { fN = la.add(fN, Fp); nN = la.add(nN, la.cross(pp, Fp)); }
    f = fN; n = nN; tau[i] = n[2];
  }
  return tau;
}
const Z6 = [0, 0, 0, 0, 0, 0];
const G_of = (q) => NE(q, Z6, Z6, S.g);
const V_of = (q, qd) => NE(q, qd, Z6, 0);
function M_of(q) {
  const M = la.zeros(6, 6);
  for (let j = 0; j < 6; j++) { const e = Z6.slice(); e[j] = 1; const c = NE(q, Z6, e, 0); for (let i = 0; i < 6; i++) M[i][j] = c[i]; }
  return M;
}
// Craig FK (frames 0..6) in the DH base frame
function fk(q) {
  const Ts = [la.eye(4)];
  for (let i = 0; i < 6; i++) { const l = link(i, q[i]); Ts.push(la.mul(Ts[i], la.hom(l.R, l.P))); }
  return Ts;
}
// gravity check: G = dU/dq by finite differences of the potential energy
function potential(q) {
  const Ts = fk(q);
  let U = 0;
  for (let i = 0; i < 6; i++) { const p = la.mv(Ts[i + 1], [...COM[i], 1]); U += S.m[i] * S.g * p[2]; }
  if (S.payload > 0) { const p = la.mv(Ts[6], [0, 0, S.payloadZ, 1]); U += S.payload * S.g * p[2]; }
  return U;
}
function G_check(q) {
  const e = 1e-6;
  return q.map((_, j) => { const a1 = q.slice(), b1 = q.slice(); a1[j] += e; b1[j] -= e; return (potential(a1) - potential(b1)) / (2 * e); });
}

// ---------- 3D: real UR3 meshes on the Craig frames ----------
const V = createViewer(L.view, { cam: [0.95, -0.85, 0.62], target: [0, 0, 0.22], floorZ: 0, grid: 1, gridStep: 0.1 });
const BASE = la.hom(la.rotz(Math.PI), [0, 0, 0]); // base_link -> base_link_inertia (= DH frame 0)
const MESH = [
  ['shoulder', [0, 0, 0], [0, 0, Math.PI]],
  ['upperarm', [0, 0, 0.1198], [Math.PI / 2, 0, -Math.PI / 2]],
  ['forearm', [0, 0, 0.0275], [Math.PI / 2, 0, -Math.PI / 2]],
  ['wrist1', [0, 0, -0.085], [Math.PI / 2, 0, 0]],
  ['wrist2', [0, 0, -0.083], [0, 0, 0]],
  ['wrist3', [0, -0.002, -0.082], [Math.PI / 2, 0, 0]],
];
const linkGroups = [], ghostGroups = [];
const robot = new THREE.Group(), ghostRobot = new THREE.Group();
V.scene.add(robot, ghostRobot);
for (let i = 0; i < 6; i++) {
  const g = new THREE.Group(), gg = new THREE.Group();
  robot.add(g); ghostRobot.add(gg);
  linkGroups.push(g); ghostGroups.push(gg);
}
const baseG = new THREE.Group();
robot.add(baseG);
setPose(baseG, BASE);
// mounting table
const table = new THREE.Mesh(new THREE.CylinderGeometry(0.11, 0.12, 0.012, 64), mat.dark());
table.rotation.x = Math.PI / 2; table.position.z = -0.006; table.receiveShadow = true;
V.scene.add(table);

const loader = new ColladaLoader();
let meshesReady = 0;
const loading = { t: 'Loading UR3 model…' };
function placeMesh(obj, xyz, rpy) {
  obj.rotation.set(0, 0, 0);
  const wrapG = new THREE.Group();
  wrapG.position.set(...xyz);
  wrapG.rotation.set(rpy[0], rpy[1], rpy[2], 'ZYX');
  wrapG.add(obj);
  return wrapG;
}
// UR look: aluminium tubes, light-grey joint housings, blue caps (mesh material names are German)
function urMaterial(m0) {
  const n = (m0.name || '').toLowerCase();
  if (n.includes('blau')) return { color: 0x4a90d9, metalness: 0.15, roughness: 0.38 };
  if (n.includes('rohr')) return { color: 0xc4c9cf, metalness: 0.3, roughness: 0.32, side: THREE.DoubleSide };
  if (n.includes('verbindung')) return { color: 0xdfe2e6, metalness: 0.12, roughness: 0.42 };
  if (n.includes('grey')) return { color: 0x9aa1aa, metalness: 0.35, roughness: 0.45 };
  const c = m0.color ? m0.color.clone() : new THREE.Color(0x999999);
  const hsl = {}; c.getHSL(hsl);
  return { color: new THREE.Color().setHSL(hsl.h, hsl.s, Math.min(0.85, 0.35 + hsl.l * 1.6)), metalness: 0.4, roughness: 0.4 };
}
function loadMesh(name, onLoad) {
  loader.load(`assets/ur3/${name}.dae`, (c) => {
    c.scene.rotation.set(0, 0, 0); // DAE is Z-up already, undo the loader's Y-up turn
    c.scene.traverse((o) => {
      if (!o.isMesh) return;
      o.castShadow = true; o.receiveShadow = true;
      const swap = (m0) => new THREE.MeshStandardMaterial(urMaterial(m0));
      o.material = Array.isArray(o.material) ? o.material.map(swap) : swap(o.material);
    });
    onLoad(c.scene);
    meshesReady++;
    refresh();
  });
}
loadMesh('base', (s) => baseG.add(placeMesh(s, [0, 0, 0], [0, 0, Math.PI])));
MESH.forEach(([name, xyz, rpy], i) => loadMesh(name, (s) => {
  linkGroups[i].add(placeMesh(s, xyz, rpy));
  ghostGroups[i].add(ghostify(placeMesh(s.clone(true), xyz, rpy)));
}));

const frames = [], flabels = [];
for (let i = 0; i <= 6; i++) {
  const f = frameAxes(0.055); const lb = label('{' + i + '}', { size: 0.02 });
  frames.push(f); flabels.push(lb); V.scene.add(f, lb);
}
const worldFrame = frameAxes(0.08); V.scene.add(worldFrame);
const coms = S.m.map(() => { const s = new THREE.Mesh(new THREE.SphereGeometry(1, 20, 14), new THREE.MeshBasicMaterial({ color: 0xf59e0b, depthTest: false, transparent: true, opacity: 0.9 })); s.renderOrder = 18; V.scene.add(s); return s; });
const payloadM = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, 0.05), mat.paint(0x334155));
V.scene.add(payloadM);
const trail = new Trail(V.scene, { color: 0x7c3aed });
const VIS = { frames: true, labels: false, com: true, trail: true };
ui.viewToggles(L.card, [
  { label: 'Frames', value: true, onChange: (v) => { VIS.frames = v; refresh(); } },
  { label: 'Labels', value: false, onChange: (v) => { VIS.labels = v; refresh(); } },
  { label: 'CoM', value: true, onChange: (v) => { VIS.com = v; refresh(); } },
  { label: 'Robot', value: true, onChange: (v) => { robot.visible = v; } },
  { label: 'Trail', value: true, onChange: (v) => { VIS.trail = v; trail.visible = v; } },
  { label: 'Clear trail', action: () => trail.clear() },
  { label: 'Front', action: () => V.view([1.3, 0, 0.3], [0, 0, 0.22]) },
  { label: 'Top', action: () => V.view([0.001, -0.001, 1.5], [0, 0, 0]) },
  { label: '3D', action: () => V.view([0.95, -0.85, 0.62], [0, 0, 0.22]) },
]);
const bad = ui.badges(L.badges);

// ---------- controls ----------
const P = L.panel;
const gM = ui.group(P, 'Mode');
ui.segmented(gM, { options: [['manual', 'Manual q, q̇, q̈'], ['traj', 'Trajectory A → B']], value: S.mode, onChange: (v) => { S.mode = v; S.playing = v === 'traj'; S.t = 0; chart.clear(); trail.clear(); refresh(); } });
ui.buttons(gM, [
  ['ex', 'Exam example', () => { setVec('q', [10, -60, 45, -30, 20, 15]); setVec('qd', [0.5, -0.3, 0.4, 0.2, -0.6, 0.8]); setVec('qdd', [1.0, 0.5, -0.8, 1.2, 0.3, -0.5]); }, true],
  ['home', 'Upright', () => { setVec('q', [0, -90, 0, -90, 0, 0]); setVec('qd', Z6); setVec('qdd', Z6); }],
  ['flat', 'Arm stretched', () => { setVec('q', [0, 0, 0, 0, 0, 0]); setVec('qd', Z6); setVec('qdd', Z6); }],
  ['still', 'q̇ = q̈ = 0', () => { setVec('qd', Z6); setVec('qdd', Z6); }],
]);
const names = ['base', 'shoulder', 'elbow', 'wrist 1', 'wrist 2', 'wrist 3'];
const gQ = ui.group(P, 'Joint angles q [deg]');
const qS = [0, 1, 2, 3, 4, 5].map((i) => ui.slider(gQ, { label: `q${i + 1}`, unit: names[i], min: -360, max: 360, step: 0.5, value: S.q[i], onChange: (v) => { S.q[i] = v; refresh(); } }));
const gV = ui.group(P, 'Joint speeds q̇ [rad/s]', false);
const qdS = [0, 1, 2, 3, 4, 5].map((i) => ui.slider(gV, { label: `q̇${i + 1}`, min: -3, max: 3, step: 0.05, value: S.qd[i], onChange: (v) => { S.qd[i] = v; refresh(); } }));
const gA = ui.group(P, 'Joint accelerations q̈ [rad/s²]', false);
const qddS = [0, 1, 2, 3, 4, 5].map((i) => ui.slider(gA, { label: `q̈${i + 1}`, min: -6, max: 6, step: 0.05, value: S.qdd[i], onChange: (v) => { S.qdd[i] = v; refresh(); } }));
function setVec(k, v) { const sl = k === 'q' ? qS : k === 'qd' ? qdS : qddS; v.forEach((x, i) => { S[k][i] = x; sl[i].set(x, true); }); S.mode === 'traj' || trail.clear(); refresh(); }

const gT = ui.group(P, 'Trajectory A → B (smooth cosine profile)', false);
const dur = ui.slider(gT, { label: 'duration T', min: 0.5, max: 20, step: 0.1, value: S.T, unit: 's', onChange: (v) => { S.T = v; } });
ui.toggle(gT, { label: 'loop (A → B → A …)', value: true, onChange: (v) => { S.loop = v; } });
ui.buttons(gT, [
  ['a', 'Set A = current q', () => { S.A = S.q.slice(); }],
  ['b', 'Set B = current q', () => { S.B = S.q.slice(); }],
  ['play', '▶ Play / pause', () => { S.mode = 'traj'; modeSeg(); S.playing = !S.playing; }, true],
]);
const abNote = ui.note(gT, '');
const modeSeg = () => { gM.querySelectorAll('.seg button').forEach((b) => b.classList.toggle('on', b.dataset.v === S.mode)); };

const gL = ui.group(P, 'Payload, gravity, inertia', false);
ui.slider(gL, { label: 'payload mass', min: 0, max: 5, step: 0.05, value: S.payload, unit: 'kg (UR3 max 3)', onChange: (v) => { S.payload = v; refresh(); } });
ui.slider(gL, { label: 'payload offset z', min: 0, max: 0.3, step: 0.005, value: S.payloadZ, unit: 'm from flange', onChange: (v) => { S.payloadZ = v; refresh(); } });
ui.slider(gL, { label: 'gravity g', min: 0, max: 25, step: 0.01, value: S.g, unit: 'm/s² (Earth 9.81, Moon 1.62)', onChange: (v) => { S.g = v; refresh(); } });
ui.select(gL, { label: 'link inertia', options: [['zero', 'I = 0 (exam: point masses)'], ['ur', 'UR3 inertia tensors']], value: S.inertia, onChange: (v) => { S.inertia = v; refresh(); } });
ui.note(gL, 'With real inertia, N = I·ω̇ + ω×(I·ω) is no longer 0, so τ6 ≠ 0 when q̈6 ≠ 0.');

const gMass = ui.group(P, 'Link masses [kg]', false);
const r3a = document.createElement('div'); r3a.className = 'row3'; gMass.append(r3a);
S.m.forEach((mv, i) => ui.numField(r3a, { label: `m${i + 1}`, value: mv, step: 0.01, onChange: (v) => { S.m[i] = Math.max(0, v); refresh(); } }));

const gLim = ui.group(P, 'Limits', false);
ui.note(gLim, 'Torque limits: approximate UR3 joint ratings (size 2/2/1/0/0/0). Joint limit = ±value.');
const r3b = document.createElement('div'); r3b.className = 'row3'; gLim.append(r3b);
S.tlim.forEach((tv, i) => ui.numField(r3b, { label: `|τ${i + 1}| max [N·m]`, value: tv, step: 1, onChange: (v) => { S.tlim[i] = v; refresh(); } }));
const r3c = document.createElement('div'); r3c.className = 'row3'; gLim.append(r3c);
S.qlim.forEach((tv, i) => ui.numField(r3c, { label: `|q${i + 1}| max [deg]`, value: tv, step: 1, onChange: (v) => { S.qlim[i] = v; refresh(); } }));

// ---------- readouts ----------
const R = L.readouts;
const rTau = ui.rcard(R, 'Joint torques: τ = M·q̈ + V + G', 'N·m', true);
const rChart = ui.rcard(R, 'Torques over time', 'live', true);
rChart.innerHTML = '<canvas class="chart" style="height:200px"></canvas>';
const chart = new ui.Chart(rChart.querySelector('canvas'), { series: names.map((n, i) => ({ name: 'τ' + (i + 1), color: ui.SERIES[i] })), yLabel: 'N·m vs t [s]', window: 500 });
const rM = ui.rcard(R, 'Mass matrix M(q)', '6×6, symmetric, kg·m²', true);
const rChk = ui.rcard(R, 'Checks', 'independent methods');
const rDH = ui.rcard(R, 'Craig DH (converted from the standard table)', 'α(i−1), a(i−1), dᵢ, CoM in frame i');

L.theory.innerHTML = `
<h2>What is computed</h2>
<p>The slide's table is <b>standard DH</b> (frame i at the end of link i). The lecture's Newton-Euler is written for <b>Craig DH</b> (frame i on joint axis i), so α and a slide one row down and each CoM moves: <span class="mono">CoM_C = [aᵢ, 0, 0] + Rx(αᵢ)·CoM_std</span>. The converted frames coincide with Universal Robots' own link frames, so the real meshes sit on exactly these frames.</p>
<div class="eq">Outward, i = 0 → 5:
  ωᵢ₊₁ = Rᵀωᵢ + q̇ᵢ₊₁Ẑ
  ω̇ᵢ₊₁ = Rᵀω̇ᵢ + Rᵀωᵢ × q̇ᵢ₊₁Ẑ + q̈ᵢ₊₁Ẑ
  v̇ᵢ₊₁ = Rᵀ(ω̇ᵢ × P + ωᵢ × (ωᵢ × P) + v̇ᵢ)
  v̇_C  = ω̇ × P_C + ω × (ω × P_C) + v̇ ,   F = m·v̇_C ,   N = I·ω̇ + ω × I·ω
Inward, i = 6 → 1:
  fᵢ = R·fᵢ₊₁ + Fᵢ
  nᵢ = Nᵢ + R·nᵢ₊₁ + P_C × Fᵢ + P × R·fᵢ₊₁ ,   τᵢ = nᵢ·Ẑ
Gravity trick: ⁰v̇₀ = g·Ẑ (base accelerating up = gravity on every link)
Split:  G = NE(q, 0, 0) ,  V = NE(q, q̇, 0, g = 0) ,  column j of M = NE(q, 0, eⱼ, g = 0)</div>
<p><b>Checks:</b> G equals the gradient of the potential energy (finite differences), M is symmetric, and M·q̈ + V + G reproduces τ. With I = 0 (exam), link 6's CoM lies on joint 6's axis, so τ6 = 0. Switch to the UR3 inertia tensors and τ6 becomes non-zero.</p>
<p class="note">UR3 3D model: Universal Robots ROS 2 description, BSD-3-Clause licence.</p>`;

// ---------- update ----------
function trajAt(t) {
  const T = S.T, A = S.A.map(rad), B = S.B.map(rad);
  let tt = t % (2 * T);
  let sgn = 1;
  if (S.loop && tt > T) { tt -= T; sgn = -1; }
  if (!S.loop) tt = Math.min(t, T);
  const from = sgn > 0 ? A : B, to = sgn > 0 ? B : A;
  const s = (1 - Math.cos((Math.PI * tt) / T)) / 2;
  const sd = ((Math.PI / T) * Math.sin((Math.PI * tt) / T)) / 2;
  const sdd = ((Math.PI / T) ** 2 * Math.cos((Math.PI * tt) / T)) / 2;
  return {
    q: from.map((v, i) => v + (to[i] - v) * s),
    qd: from.map((v, i) => (to[i] - v) * sd),
    qdd: from.map((v, i) => (to[i] - v) * sdd),
  };
}

let lastP = null;
function refresh() {
  let q, qd, qdd;
  if (S.mode === 'traj') {
    const tr = trajAt(S.t);
    q = tr.q; qd = tr.qd; qdd = tr.qdd;
    tr.q.forEach((v, i) => { S.q[i] = deg(v); qS[i].set(+deg(v).toFixed(2), true); });
    tr.qd.forEach((v, i) => { S.qd[i] = v; qdS[i].set(+v.toFixed(3), true); });
    tr.qdd.forEach((v, i) => { S.qdd[i] = v; qddS[i].set(+v.toFixed(3), true); });
  } else {
    q = S.q.map(rad); qd = S.qd.slice(); qdd = S.qdd.slice();
  }
  abNote.innerHTML = `A = [${S.A.map((v) => v.toFixed(0)).join(', ')}]°<br>B = [${S.B.map((v) => v.toFixed(0)).join(', ')}]°`;
  const reqDeg = q.map(deg);
  const out = reqDeg.map((v, i) => Math.abs(v) > S.qlim[i] + 1e-9);
  qS.forEach((s, i) => s.flag(out[i]));
  const qc = q.map((v, i) => la.clamp(v, -rad(S.qlim[i]), rad(S.qlim[i])));

  const tau = NE(qc, qd, qdd, S.g);
  const G = G_of(qc), Vv = V_of(qc, qd), M = M_of(qc);
  const Mq = la.mv(M, qdd);
  const recon = Mq.map((v, i) => v + Vv[i] + G[i]);
  const Gc = G_check(qc);

  // draw robot on the Craig frames
  const Ts = fk(qc).map((H) => la.mul(BASE, H));
  for (let i = 0; i < 6; i++) setPose(linkGroups[i], Ts[i + 1]);
  Ts.forEach((H, i) => {
    setPose(frames[i], H); frames[i].visible = VIS.frames;
    const p = la.pof(H); flabels[i].position.set(p[0], p[1], p[2] + 0.04); flabels[i].visible = VIS.frames && VIS.labels;
  });
  worldFrame.visible = VIS.frames;
  // centres of mass (size ~ mass)
  coms.forEach((s, i) => {
    const p = la.mv(Ts[i + 1], [...COM[i], 1]);
    s.position.set(p[0], p[1], p[2]);
    s.scale.setScalar(0.007 + 0.0045 * Math.cbrt(S.m[i]));
    s.visible = VIS.com;
  });
  const pp = la.mv(Ts[6], [0, 0, S.payloadZ, 1]);
  payloadM.visible = S.payload > 0;
  payloadM.position.set(pp[0], pp[1], pp[2]);
  payloadM.scale.setScalar(0.5 + 0.5 * Math.cbrt(S.payload));
  setPose(payloadM, la.mul(Ts[6], la.hom(la.eye(3), [0, 0, S.payloadZ])));
  payloadM.scale.setScalar(0.5 + 0.5 * Math.cbrt(S.payload));
  // ghost = requested pose when a joint is past its limit
  const anyOut = out.some(Boolean);
  ghostRobot.visible = anyOut;
  if (anyOut) { const Tg = fk(q).map((H) => la.mul(BASE, H)); for (let i = 0; i < 6; i++) setPose(ghostGroups[i], Tg[i + 1]); }
  // collision with the table: any frame origin or CoM below z = 0
  const lowest = Math.min(...Ts.slice(2).map((H) => H[2][3]), ...coms.map((s) => s.position.z));
  const hit = lowest < 0.0;
  // trail of the flange
  const pf = la.pof(Ts[6]);
  if (VIS.trail && (!lastP || la.norm(la.sub(pf, lastP)) > 5e-4)) trail.add(pf);
  lastP = pf;

  const over = tau.map((v, i) => Math.abs(v) > S.tlim[i]);
  bad.set([
    meshesReady < 7 && loading,
    { t: S.mode === 'traj' ? `Trajectory t = ${S.t.toFixed(2)} s ${S.playing ? '▶' : '❚❚'}` : 'Manual q, q̇, q̈' },
    anyOut && { t: 'Joint past its limit: red ghost = requested pose', cls: 'bad' },
    hit && { t: 'Collision: arm below the table', cls: 'bad' },
    over.some(Boolean) && { t: 'Over torque rating: ' + over.map((o, i) => (o ? 'τ' + (i + 1) : '')).filter(Boolean).join(', '), cls: 'bad' },
    S.inertia === 'ur' && { t: 'Inertia ON (UR3 tensors)', cls: 'warn' },
  ]);
  if (hit) robot.traverse((o) => { if (o.isMesh && o.material && o.material.emissive) { o.material.emissive.setHex(0x550000); } });
  else robot.traverse((o) => { if (o.isMesh && o.material && o.material.emissive) { o.material.emissive.setHex(0x000000); } });

  // readouts
  rTau.innerHTML = ui.matHTML(tau.map((v, i) => [Mq[i], Vv[i], G[i], v, S.tlim[i]]),
    { rows: names.map((n, i) => `τ${i + 1} ${n}`), cols: ['M·q̈', 'V (cent.+Cor.)', 'G (gravity)', 'τ total', '|limit|'], d: 4, hot: (i, j) => j === 3 && over[i] })
    + ui.barsHTML(tau.map((v, i) => ({ k: 'τ' + (i + 1), v, hot: over[i] })), Math.max(1, ...tau.map(Math.abs)));
  rM.innerHTML = ui.matHTML(M, { rows: ['1', '2', '3', '4', '5', '6'], cols: ['1', '2', '3', '4', '5', '6'], d: 4 });
  const symErr = Math.max(...M.map((r, i) => Math.max(...r.map((x, j) => Math.abs(x - M[j][i])))));
  const recErr = Math.max(...tau.map((v, i) => Math.abs(v - recon[i])));
  const gErr = Math.max(...G.map((v, i) => Math.abs(v - Gc[i])));
  rChk.innerHTML = ui.matHTML(G.map((v, i) => [v, Gc[i]]), { rows: ['G1', 'G2', 'G3', 'G4', 'G5', 'G6'], cols: ['G (Newton-Euler)', 'dU/dq (energy)'], d: 5 })
    + `<div class="check ${gErr < 1e-5 ? '' : 'bad'}">${gErr < 1e-5 ? '✓' : '✗'} gravity = energy gradient (max diff ${gErr.toExponential(1)})</div>`
    + `<div class="check ${symErr < 1e-9 ? '' : 'bad'}">${symErr < 1e-9 ? '✓' : '✗'} M symmetric (max |Mᵢⱼ − Mⱼᵢ| = ${symErr.toExponential(1)})</div>`
    + `<div class="check ${recErr < 1e-9 ? '' : 'bad'}">${recErr < 1e-9 ? '✓' : '✗'} M·q̈ + V + G = τ (max diff ${recErr.toExponential(1)})</div>`
    + `<dl class="kv" style="margin-top:8px"><dt>flange position</dt><dd>[${pf.map((v) => v.toFixed(4)).join(', ')}] m</dd><dt>lowest point</dt><dd>${lowest.toFixed(4)} m</dd></dl>`;
  rDH.innerHTML = ui.matHTML([0, 1, 2, 3, 4, 5].map((i) => [deg(alphaC[i]), aC[i], dC[i], deg(qc[i]), ...COM[i]]),
    { rows: ['1', '2', '3', '4', '5', '6'], cols: ['α [°]', 'a [m]', 'd [m]', 'θ [°]', 'CoM x', 'y', 'z'], d: 4 });
  return tau;
}

let tChart = 0;
V.onFrame((dt) => {
  if (S.mode === 'traj' && S.playing) {
    S.t += dt;
    const tau = refresh();
    tChart += dt;
    chart.push(+S.t.toFixed(3), tau);
    chart.draw();
  }
});
refresh();
