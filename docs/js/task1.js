// Task 1 - iSoRA 4-DoF arm: statics (force propagation = J^T F), FK, IK, Jacobian
import * as la from './la.js';
import * as ui from './ui.js';
import { createViewer, frameAxes, setPose, Trail, Arrow, mat, label, THREE } from './viewer.js';

const { rad, deg } = la;
const L = ui.layout({
  page: 'task1.html', code: 'task1_isora_statics',
  kicker: 'Task 1 · Lecture 10 · Statics',
  title: 'iSoRA arm: static forces and the Jacobian',
  text: 'A 4-DoF arm (shoulder pitch, shoulder roll, upper-arm yaw, elbow) holds a force at its tool. The joint torques are found two ways, by propagating the force from the tool to the base and by τ = ⁵Jᵀ·F, and both are recomputed live. Move the joints, drag a target (IK) or change the load.',
  chips: ['Craig DH', 'force propagation', 'τ = Jᵀ F', 'FK · IK (DLS)', 'manipulability'],
  legend: [ui.legendItem('#f59e0b', 'force at tool'), ui.legendItem('#8b5cf6', 'moment at tool'), ui.legendItem('#7c3aed', 'tool path'),
    ui.legendItem('#ef4444', 'out of limits / unreachable')].join(''),
});

// ---------- state ----------
const S = {
  mode: 'fk', L1: 0.30, L2: 0.25,
  q: [30, 20, -15, 45],                      // requested angles [deg]
  lim: [[-180, 180], [-100, 100], [-180, 180], [-5, 150]],
  F: [10, 5, -2], N: [0, 0, 0], frame: '5',   // load and the frame it is written in
  target: [0.2, -0.1, -0.35], path: { r: 0.12, c: [0.25, 0, -0.3], plane: 'xz', speed: 0.6, t: 0 },
  arrowScale: 0.012, playing: false,
};

// ---------- kinematics (same DH as the Python code) ----------
function links(qr) {
  return [
    la.dhCraig(rad(90), 0, 0, qr[0] - Math.PI / 2),
    la.dhCraig(rad(-90), 0, 0, qr[1] + Math.PI / 2),
    la.dhCraig(rad(90), 0, S.L1, qr[2] + Math.PI / 2),
    la.dhCraig(rad(-90), 0, 0, qr[3] - Math.PI / 2),
    la.dhCraig(0, S.L2, 0, 0),
  ];
}
function chain(lk) {
  const Ts = [la.eye(4)];
  for (const A of lk) Ts.push(la.mul(Ts[Ts.length - 1], A));
  return Ts; // Ts[i] = 0T_i , i = 0..5
}
function jacobian(Ts) {
  const p5 = la.pof(Ts[5]);
  const J = la.zeros(6, 4);
  for (let i = 0; i < 4; i++) {
    const z = [Ts[i + 1][0][2], Ts[i + 1][1][2], Ts[i + 1][2][2]];
    const lin = la.cross(z, la.sub(p5, la.pof(Ts[i + 1])));
    for (let r = 0; r < 3; r++) { J[r][i] = lin[r]; J[r + 3][i] = z[r]; }
  }
  return J; // 0J (6x4): rows vx vy vz wx wy wz
}
function statics(lk, F5, N5) {
  // method A: from the tool (frame 5) inwards to joint 1
  let f = F5.slice(), n = N5.slice();
  const tau = [0, 0, 0, 0];
  for (let i = 4; i >= 1; i--) {
    const R = la.Rof(lk[i]), P = la.pof(lk[i]);
    f = la.mv(R, f);
    n = la.add(la.mv(R, n), la.cross(P, f));
    tau[i - 1] = n[2];
  }
  return tau;
}
const clampQ = (q) => q.map((v, i) => la.clamp(v, S.lim[i][0], S.lim[i][1]));
const outOf = (q) => q.map((v, i) => v < S.lim[i][0] - 1e-9 || v > S.lim[i][1] + 1e-9);

// DLS inverse kinematics for the tool position (4 joints, 3 coordinates -> redundant)
function ik(target, q0) {
  let q = q0.map(rad);
  const lo = S.lim.map((l) => rad(l[0])), hi = S.lim.map((l) => rad(l[1]));
  let err = 1e9;
  for (let it = 0; it < 150; it++) {
    const Ts = chain(links(q));
    const e = la.sub(target, la.pof(Ts[5]));
    err = la.norm(e);
    if (err < 1e-7) break;
    const Jv = jacobian(Ts).slice(0, 3);
    const lam = 0.02;
    const A = la.madd(la.mul(Jv, la.T(Jv)), la.mscale(la.eye(3), lam * lam));
    const y = la.solve(A, e);
    if (!y) break;
    const dq = la.mv(la.T(Jv), y);
    const st = Math.min(1, 0.4 / Math.max(1e-9, Math.max(...dq.map(Math.abs))));
    q = q.map((v, i) => la.clamp(v + dq[i] * st, lo[i], hi[i]));
  }
  return { q: q.map(deg), err };
}

// ---------- 3D scene ----------
const V = createViewer(L.view, { cam: [1.15, -1.35, 0.55], target: [0.05, 0, -0.18], floorZ: -0.7, grid: 1.2, gridStep: 0.1 });
const BASE_Z = 0; // base frame 0 at the shoulder, floor below
const world = new THREE.Group();
V.scene.add(world);

const white = mat.paint(0xeef0f3, 0.38), dark = mat.dark(), blue = mat.paint(0x2563eb, 0.35), steel = mat.metal();
function capsule(r, m) {
  const g = new THREE.Group();
  const body = new THREE.Mesh(new THREE.CylinderGeometry(r, r, 1, 28), m);
  const a = new THREE.Mesh(new THREE.SphereGeometry(r, 24, 16), m);
  const b = a.clone();
  g.add(body, a, b);
  g.userData = { body, a, b };
  g.traverse((o) => { if (o.isMesh) o.castShadow = true; });
  return g;
}
function placeCapsule(g, p, q) {
  const v = new THREE.Vector3(q[0] - p[0], q[1] - p[1], q[2] - p[2]);
  const len = v.length();
  g.position.set(...p);
  g.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), len > 1e-9 ? v.clone().normalize() : new THREE.Vector3(0, 1, 0));
  g.userData.body.scale.set(1, len, 1);
  g.userData.body.position.set(0, len / 2, 0);
  g.userData.a.position.set(0, 0, 0);
  g.userData.b.position.set(0, len, 0);
}
function jointHousing(r, h, m, ringM) {
  const g = new THREE.Group();
  const c = new THREE.Mesh(new THREE.CylinderGeometry(r, r, h, 36), m);
  const ring = new THREE.Mesh(new THREE.TorusGeometry(r * 1.01, r * 0.09, 10, 48), ringM);
  ring.rotation.x = Math.PI / 2;
  ring.position.y = h * 0.32;
  const ring2 = ring.clone(); ring2.position.y = -h * 0.32;
  g.add(c, ring, ring2);
  g.traverse((o) => { if (o.isMesh) o.castShadow = true; });
  return g;
}
function axisAlign(obj, origin, z) {
  obj.position.set(...origin);
  obj.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), new THREE.Vector3(...z).normalize());
}

// build one arm (real or ghost)
function buildArm(ghost) {
  const gm = ghost ? mat.ghost() : null;
  const m = (x) => gm || x;
  const g = new THREE.Group();
  const parts = {
    upper: capsule(0.032, m(white)),
    fore: capsule(0.026, m(white)),
    j1: jointHousing(0.05, 0.075, m(dark), m(blue)),
    j2: jointHousing(0.046, 0.07, m(dark), m(blue)),
    j3: jointHousing(0.04, 0.06, m(dark), m(blue)),
    j4: jointHousing(0.04, 0.07, m(dark), m(blue)),
    tool: new THREE.Mesh(new THREE.ConeGeometry(0.018, 0.05, 24), m(steel)),
  };
  Object.values(parts).forEach((p) => g.add(p));
  if (ghost) g.traverse((o) => { if (o.isMesh) { o.castShadow = false; o.renderOrder = 6; } });
  g.update = (Ts) => {
    const P = Ts.map(la.pof), Z = Ts.map((H) => [H[0][2], H[1][2], H[2][2]]);
    placeCapsule(parts.upper, P[2], P[4]);
    placeCapsule(parts.fore, P[4], P[5]);
    axisAlign(parts.j1, P[1], Z[1]);
    axisAlign(parts.j2, la.add(P[2], la.scale(Z[2], 0.0)), Z[2]);
    const mid = la.add(P[2], la.scale(la.sub(P[4], P[2]), 0.42));
    axisAlign(parts.j3, mid, Z[3]);
    axisAlign(parts.j4, P[4], Z[4]);
    const x5 = [Ts[5][0][0], Ts[5][1][0], Ts[5][2][0]];
    axisAlign(parts.tool, la.add(P[5], la.scale(x5, 0.022)), x5);
  };
  return g;
}

// fixed stand: column next to the shoulder + bracket
const stand = new THREE.Group();
const col = new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.035, 0.7, 32), mat.metal(0x9aa3ad, 0.4));
col.rotation.x = Math.PI / 2; col.position.set(0, 0.16, -0.35);
const foot = new THREE.Mesh(new THREE.CylinderGeometry(0.14, 0.16, 0.025, 48), mat.dark());
foot.rotation.x = Math.PI / 2; foot.position.set(0, 0.16, -0.69);
const bracket = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.13, 0.05), mat.metal(0x9aa3ad, 0.4));
bracket.position.set(0, 0.1, 0);
stand.add(col, foot, bracket);
stand.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
world.add(stand);

const arm = buildArm(false), ghost = buildArm(true);
world.add(arm, ghost);
const frames = [], frameLabels = [];
for (let i = 0; i <= 5; i++) {
  const f = frameAxes(0.045);
  const lb = label('{' + i + '}', { size: 0.022 });
  frames.push(f); frameLabels.push(lb);
  world.add(f, lb);
}
const fArrow = new Arrow(0xf59e0b, 0.0045), nArrow = new Arrow(0x8b5cf6, 0.0035);
world.add(fArrow.g, nArrow.g);
const trail = new Trail(world, { color: 0x7c3aed });
const targetMark = new THREE.Mesh(new THREE.SphereGeometry(0.012, 24, 16), mat.glow(0x2563eb));
const missMark = new THREE.Mesh(new THREE.SphereGeometry(0.016, 24, 16), mat.ghost());
const missLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
  new THREE.LineDashedMaterial({ color: 0xef4444, dashSize: 0.012, gapSize: 0.008 }));
world.add(targetMark, missMark, missLine);
const pathLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineDashedMaterial({ color: 0x94a3b8, dashSize: 0.01, gapSize: 0.007 }));
world.add(pathLine);
// torque rings around each joint axis (colour/size ~ torque)
const tRings = [];
for (let i = 0; i < 4; i++) {
  const r = new THREE.Mesh(new THREE.TorusGeometry(0.075, 0.004, 8, 64, Math.PI * 1.5),
    new THREE.MeshBasicMaterial({ color: 0x2563eb, transparent: true, opacity: 0.85, depthTest: false }));
  r.renderOrder = 15;
  tRings.push(r); world.add(r);
}

const VIS = { frames: true, labels: true, trail: true, torque: true, ghost: true };
ui.viewToggles(L.card, [
  { label: 'Frames', value: true, onChange: (v) => { VIS.frames = v; refresh(); } },
  { label: 'Labels', value: true, onChange: (v) => { VIS.labels = v; refresh(); } },
  { label: 'Torque rings', value: true, onChange: (v) => { VIS.torque = v; refresh(); } },
  { label: 'Trail', value: true, onChange: (v) => { VIS.trail = v; trail.visible = v; } },
  { label: 'Clear trail', action: () => trail.clear() },
  { label: 'Front', action: () => V.view([1.5, 0, -0.15], [0, 0, -0.2]) },
  { label: 'Side', action: () => V.view([0, -1.6, -0.15], [0, 0, -0.2]) },
  { label: '3D', action: () => V.view([1.15, -1.35, 0.55], [0.05, 0, -0.18]) },
]);
const bad = ui.badges(L.badges);

// ---------- controls ----------
const P = L.panel;
const gMode = ui.group(P, 'Mode');
ui.segmented(gMode, { options: [['fk', 'Joints (FK)'], ['ik', 'Target (IK)'], ['path', 'Path']], value: S.mode, onChange: (v) => { S.mode = v; S.playing = v === 'path'; trail.clear(); refresh(); } });
ui.note(gMode, '<b>FK</b>: you set the joints. <b>IK</b>: you set where the tool should be. <b>Path</b>: the tool follows a circle (IK at every step). Typing a value outside a joint limit shows a <span style="color:var(--bad)">red ghost</span>.');

const gQ = ui.group(P, 'Joint angles q [deg]');
const qs = [0, 1, 2, 3].map((i) => ui.slider(gQ, { label: `q${i + 1}`, min: -180, max: 180, step: 0.5, value: S.q[i], unit: ['shoulder pitch', 'shoulder roll', 'upper-arm yaw', 'elbow'][i],
  onChange: (v) => { S.q[i] = v; if (S.mode !== 'fk') { S.mode = 'fk'; } refresh(); } }));
ui.buttons(gQ, [
  ['ex', 'Exam example', () => { S.L1 = 0.30; S.L2 = 0.25; lens[0].set(0.3, true); lens[1].set(0.25, true); setQ([30, 20, -15, 45]); setF([10, 5, -2], [0, 0, 0], '5'); }, true],
  ['zero', 'q = 0 (hanging)', () => setQ([0, 0, 0, 0])],
  ['sing', 'Straight arm', () => setQ([40, 10, 30, 0])],
]);

const gT = ui.group(P, 'Target for IK / path [m, base frame]', false);
const ts = ['x', 'y', 'z'].map((a, i) => ui.slider(gT, { label: a, min: -0.6, max: 0.6, step: 0.005, value: S.target[i], unit: 'm',
  onChange: (v) => { S.target[i] = v; S.mode = 'ik'; refresh(); } }));
ui.note(gT, 'Path = circle around the target point:');
const pr = ui.slider(gT, { label: 'circle radius', min: 0.01, max: 0.3, step: 0.005, value: S.path.r, unit: 'm', onChange: (v) => { S.path.r = v; trail.clear(); } });
const ps = ui.slider(gT, { label: 'speed', min: 0.05, max: 3, step: 0.05, value: S.path.speed, unit: 'rad/s', onChange: (v) => { S.path.speed = v; } });
ui.select(gT, { label: 'circle plane', options: [['xz', 'x-z (vertical)'], ['xy', 'x-y (horizontal)'], ['yz', 'y-z']], value: 'xz', onChange: (v) => { S.path.plane = v; trail.clear(); } });

const gF = ui.group(P, 'Load at the tool');
const frameSel = ui.select(gF, { label: 'written in frame', options: [['5', '{5} tool frame (exam)'], ['0', '{0} base frame']], value: S.frame, onChange: (v) => { S.frame = v; refresh(); } });
const fs = ['fx', 'fy', 'fz'].map((a, i) => ui.slider(gF, { label: a, min: -50, max: 50, step: 0.5, value: S.F[i], unit: 'N', onChange: (v) => { S.F[i] = v; refresh(); } }));
const ns = ['nx', 'ny', 'nz'].map((a, i) => ui.slider(gF, { label: a, min: -10, max: 10, step: 0.1, value: S.N[i], unit: 'N·m', onChange: (v) => { S.N[i] = v; refresh(); } }));
ui.slider(gF, { label: 'arrow scale', min: 0.002, max: 0.03, step: 0.001, value: S.arrowScale, unit: 'm/N', onChange: (v) => { S.arrowScale = v; refresh(); } });

const gR = ui.group(P, 'Robot geometry + joint limits', false);
const lens = [
  ui.slider(gR, { label: 'L1 upper arm', min: 0.1, max: 0.6, step: 0.005, value: S.L1, unit: 'm', onChange: (v) => { S.L1 = v; trail.clear(); refresh(); } }),
  ui.slider(gR, { label: 'L2 forearm', min: 0.1, max: 0.6, step: 0.005, value: S.L2, unit: 'm', onChange: (v) => { S.L2 = v; trail.clear(); refresh(); } }),
];
for (let i = 0; i < 4; i++) {
  const row = document.createElement('div'); row.className = 'row2'; gR.append(row);
  ui.numField(row, { label: `q${i + 1} min [deg]`, value: S.lim[i][0], step: 1, onChange: (v) => { S.lim[i][0] = v; refresh(); } });
  ui.numField(row, { label: `q${i + 1} max [deg]`, value: S.lim[i][1], step: 1, onChange: (v) => { S.lim[i][1] = v; refresh(); } });
}
ui.note(gR, 'The exam slide gives no lengths or limits: these are example values. Change them freely.');

function setQ(q) { q.forEach((v, i) => { S.q[i] = v; qs[i].set(v, true); }); S.mode = 'fk'; trail.clear(); refresh(); }
function setF(F, N, fr) { F.forEach((v, i) => { S.F[i] = v; fs[i].set(v, true); }); N.forEach((v, i) => { S.N[i] = v; ns[i].set(v, true); }); S.frame = fr; frameSel.set(fr); refresh(); }

// ---------- readouts ----------
const R = L.readouts;
const rTau = ui.rcard(R, 'Joint torques τ', 'method A (propagation) vs B (Jᵀ·F)', false);
const rJT = ui.rcard(R, '⁵Jᵀ: Jacobian transpose in tool frame', '4×3 · row i = joint i', false);
const rJ0 = ui.rcard(R, '⁰J: full Jacobian in base frame', '6×4 · linear (v) + angular (ω)', false);
const rT = ui.rcard(R, 'Transforms', 'pick one', false);
const tSel = ui.select(rT.parentElement, { label: '', options: [['05', '⁰T₅ (base → tool)'], ['01', '⁰T₁'], ['12', '¹T₂'], ['23', '²T₃'], ['34', '³T₄'], ['45', '⁴T₅']], value: '05', onChange: () => refresh() });
rT.parentElement.insertBefore(tSel.el, rT);
const rDH = ui.rcard(R, 'DH table (Craig) with current θ', 'α(i−1), a(i−1), dᵢ, θᵢ');
const rTool = ui.rcard(R, 'Tool + singularity', 'position, force in base frame, manipulability');

// ---------- theory ----------
L.theory.innerHTML = `
<h2>What is computed</h2>
<p>Frames follow Craig (modified) DH: <span class="mono">ⁱ⁻¹Tᵢ = Rx(α)·Dx(a)·Rz(θ)·Dz(d)</span>. The ±90° offsets make q = 0 the drawn pose (arm hanging down).</p>
<div class="eq">Method A (inward propagation, i = 4 … 1):
  ⁱfᵢ = ⁱRᵢ₊₁ · ⁱ⁺¹fᵢ₊₁
  ⁱnᵢ = ⁱRᵢ₊₁ · ⁱ⁺¹nᵢ₊₁ + ⁱPᵢ₊₁ × ⁱfᵢ
  τᵢ  = ⁱnᵢ · Ẑᵢ

Method B (virtual work):  τ = ⁵Jᵀ · [⁵F; ⁵N],   ⁵J = diag(⁵R₀, ⁵R₀) · ⁰J
  column i of ⁰J:  linear = Zᵢ × (P_tool − Pᵢ),  angular = Zᵢ

Closed forms (⁵N = 0):  τ₄ = L2·fy ,  τ₃ = L2·fz·sin q4</div>
<p><b>Why ⁵J?</b> The force is written in the tool frame, and τ = ⁰Jᵀ⁰F = ⁵Jᵀ⁵F because rotating both leaves the work unchanged. <b>Singularity:</b> where J loses rank (e.g. q4 = 0, arm straight) a direction can neither be moved nor resisted by the motors, so the structure carries the load. The manipulability √det(J·Jᵀ) drops to 0 there.</p>
<p><b>IK</b> (extra, not in the exam): damped least squares <span class="mono">Δq = Jᵀ(JJᵀ + λ²I)⁻¹·e</span>, joint limits enforced. The arm has 4 joints for 3 position coordinates, so it is redundant. If the target can't be reached, the closest pose is shown and the target turns red.</p>`;

// ---------- main update ----------
let lastTool = null;
function refresh() {
  // 1) requested angles: from sliders (FK) or IK
  let ikErr = 0;
  if (S.mode === 'ik' || S.mode === 'path') {
    const tgt = S.mode === 'path' ? pathPoint(S.path.t) : S.target;
    const sol = ik(tgt, S.q);
    ikErr = sol.err;
    sol.q.forEach((v, i) => { S.q[i] = v; qs[i].set(+v.toFixed(2), true); });
  }
  const req = S.q.slice(), out = outOf(req), qc = clampQ(req);
  qs.forEach((s, i) => s.flag(out[i]));
  const anyOut = out.some((x) => x);
  const lk = links(qc.map(rad)), Ts = chain(lk);

  // 2) load in frame 5
  const R05 = la.Rof(Ts[5]);
  const F5 = S.frame === '5' ? S.F.slice() : la.mv(la.T(R05), S.F);
  const N5 = S.frame === '5' ? S.N.slice() : la.mv(la.T(R05), S.N);
  const tauA = statics(lk, F5, N5);
  const J0 = jacobian(Ts);
  const RR = la.zeros(6, 6);
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) { RR[r][c] = R05[c][r]; RR[r + 3][c + 3] = R05[c][r]; }
  const J5 = la.mul(RR, J0);
  const tauB = la.mv(la.T(J5), [...F5, ...N5]);
  const J5T = la.T(J5.slice(0, 3)); // 4x3 linear part, as asked in the exam

  // 3) draw
  const W = (H) => H; // base frame = world (floor drawn below)
  arm.update(Ts.map(W));
  ghost.visible = anyOut && VIS.ghost;
  if (ghost.visible) ghost.update(chain(links(req.map(rad))));
  Ts.forEach((H, i) => {
    setPose(frames[i], H); frames[i].visible = VIS.frames;
    const p = la.pof(H);
    frameLabels[i].position.set(p[0] + 0.03, p[1] - 0.03, p[2] + 0.03); frameLabels[i].visible = VIS.frames && VIS.labels;
  });
  const p5 = la.pof(Ts[5]);
  const F0 = la.mv(R05, F5), N0 = la.mv(R05, N5);
  fArrow.set(p5, la.scale(F0, S.arrowScale));
  nArrow.set(p5, la.scale(N0, S.arrowScale * 4));
  const tmax = Math.max(1e-6, ...tauA.map(Math.abs));
  tRings.forEach((r, i) => {
    const H = Ts[i + 1];
    const z = new THREE.Vector3(H[0][2], H[1][2], H[2][2]);
    const at = i === 2 ? la.add(la.pof(Ts[2]), la.scale(la.sub(la.pof(Ts[4]), la.pof(Ts[2])), 0.42)) : la.pof(H);
    r.position.set(...at);
    r.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), z);
    const k = Math.abs(tauA[i]) / tmax;
    r.scale.setScalar(0.6 + 0.6 * k);
    r.material.color.set(tauA[i] >= 0 ? 0x2563eb : 0xef4444);
    r.material.opacity = 0.25 + 0.7 * k;
    r.rotation.z += 0; r.visible = VIS.torque && Math.abs(tauA[i]) > 1e-9;
    if (tauA[i] < 0) r.quaternion.multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI));
  });
  if (VIS.trail && (!lastTool || la.norm(la.sub(p5, lastTool)) > 1e-4)) trail.add(p5);
  lastTool = p5;

  // IK target marks
  const tgt = S.mode === 'path' ? pathPoint(S.path.t) : S.target;
  const ikMode = S.mode !== 'fk';
  const miss = ikMode && ikErr > 1e-3;
  targetMark.visible = ikMode && !miss; targetMark.position.set(...tgt);
  missMark.visible = miss; missMark.position.set(...tgt);
  missLine.visible = miss;
  if (miss) { missLine.geometry.setFromPoints([new THREE.Vector3(...p5), new THREE.Vector3(...tgt)]); missLine.computeLineDistances(); }
  pathLine.visible = S.mode === 'path';

  // 4) readouts
  const Jv = J0.slice(0, 3);
  const sv = la.svals(Jv);
  const manip = Math.sqrt(Math.max(0, la.eigSym(la.mul(Jv, la.T(Jv))).reduce((a, b) => a * b, 1)));
  const singular = sv[2] < 0.02 * Math.max(S.L1, S.L2);
  bad.set([
    { t: S.mode === 'fk' ? 'Mode: joints → FK' : S.mode === 'ik' ? 'Mode: target → IK' : 'Mode: path (IK every step)' },
    anyOut && { t: `Out of joint limits: ${out.map((o, i) => (o ? 'q' + (i + 1) : '')).filter(Boolean).join(', ')} (red ghost = requested)`, cls: 'bad' },
    miss && { t: `Target unreachable: ${(ikErr * 1000).toFixed(1)} mm short`, cls: 'bad' },
    singular && { t: 'Near singular: J loses rank', cls: 'warn' },
  ]);

  const diff = Math.max(...tauA.map((v, i) => Math.abs(v - tauB[i])));
  const closed = la.norm(N5) < 1e-12;
  const s4 = Math.sin(rad(qc[3]));
  rTau.innerHTML = ui.matHTML(tauA.map((v, i) => [v, tauB[i], Math.abs(v - tauB[i])]), { rows: ['τ1', 'τ2', 'τ3', 'τ4'], cols: ['A: propagation', 'B: ⁵Jᵀ·F', '|A−B|'], d: 4 })
    + ui.barsHTML(tauA.map((v, i) => ({ k: 'τ' + (i + 1), v, d: 3 })))
    + `<div class="check ${diff < 1e-9 ? '' : 'bad'}">${diff < 1e-9 ? '✓' : '✗'} methods agree (max difference ${diff.toExponential(1)} N·m)</div>`
    + (closed ? `<div class="check">✓ closed forms: τ4 = L2·fy = ${ui.fmt(S.L2 * F5[1], 4)}, τ3 = L2·fz·sin q4 = ${ui.fmt(S.L2 * F5[2] * s4, 4)}</div>` : '<p class="note">Closed forms τ3, τ4 hold only for ⁵N = 0.</p>');
  rJT.innerHTML = ui.matHTML(J5T, { rows: ['q1', 'q2', 'q3', 'q4'], cols: ['fx', 'fy', 'fz'], d: 4 })
    + '<p class="note">τ = ⁵Jᵀ·⁵F. Units: m (torque per newton).</p>';
  rJ0.innerHTML = ui.matHTML(J0, { rows: ['vx', 'vy', 'vz', 'ωx', 'ωy', 'ωz'], cols: ['q1', 'q2', 'q3', 'q4'], d: 4 });
  const pick = tSel.get();
  const Tm = pick === '05' ? Ts[5] : lk[+pick[0]];
  rT.innerHTML = ui.matHTML(Tm, { d: 4 });
  const th = [qc[0] - 90, qc[1] + 90, qc[2] + 90, qc[3] - 90, 0];
  rDH.innerHTML = ui.matHTML([[90, 0, 0, th[0]], [-90, 0, 0, th[1]], [90, 0, S.L1, th[2]], [-90, 0, 0, th[3]], [0, S.L2, 0, 0]],
    { rows: ['1', '2', '3', '4', '5 (tool)'], cols: ['α [°]', 'a [m]', 'd [m]', 'θ [°]'], d: 2 });
  rTool.innerHTML = ui.statsHTML([
    { k: 'x [m]', v: ui.fmt(p5[0], 4) }, { k: 'y [m]', v: ui.fmt(p5[1], 4) }, { k: 'z [m]', v: ui.fmt(p5[2], 4) },
    { k: '|F| [N]', v: ui.fmt(la.norm(F0), 2) },
    { k: 'manipulability', v: ui.fmt(manip, 5), cls: singular ? 'bad' : '' },
    { k: 'σ min of Jv', v: ui.fmt(sv[2], 4), cls: singular ? 'bad' : '' },
  ]) + `<dl class="kv" style="margin-top:8px"><dt>⁰F (base frame)</dt><dd>[${F0.map((v) => ui.fmt(v, 3)).join(', ')}] N</dd>
  <dt>⁵F (tool frame)</dt><dd>[${F5.map((v) => ui.fmt(v, 3)).join(', ')}] N</dd>
  <dt>reach L1+L2</dt><dd>${ui.fmt(S.L1 + S.L2, 3)} m</dd></dl>`;
}

function pathPoint(t) {
  const c = S.target, r = S.path.r;
  const a = r * Math.cos(t), b = r * Math.sin(t);
  if (S.path.plane === 'xy') return [c[0] + a, c[1] + b, c[2]];
  if (S.path.plane === 'yz') return [c[0], c[1] + a, c[2] + b];
  return [c[0] + a, c[1], c[2] + b];
}
function drawPathPreview() {
  const pts = [];
  for (let k = 0; k <= 96; k++) pts.push(new THREE.Vector3(...pathPoint((k / 96) * Math.PI * 2)));
  pathLine.geometry.setFromPoints(pts);
  pathLine.computeLineDistances();
}
V.onFrame((dt) => {
  if (S.mode === 'path') {
    S.path.t += dt * S.path.speed;
    drawPathPreview();
    refresh();
  }
});
refresh();
