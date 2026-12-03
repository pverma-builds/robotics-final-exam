// Task 4 - inverted Delta robot: FK (3 spheres), IK (per leg), Jacobian, workspace, paths
import * as la from './la.js';
import * as ui from './ui.js';
import { createViewer, frameAxes, setPose, Trail, mat, strut, placeStrut, label, THREE } from './viewer.js';

const { rad, deg } = la;
const L = ui.layout({
  page: 'task4.html', code: 'task4_delta_robot',
  kicker: 'Task 4 · Lecture 8 · Parallel robots',
  title: 'Inverted Delta robot: FK, IK and workspace',
  text: 'Three motors on the base turn the upper arms. Parallelogram forearms keep the platform level, so it can only translate. FK intersects three spheres, IK solves each leg in closed form, and the workspace is the cloud of all reachable points. Move the motors, drag the platform, or play a trefoil or sandglass path.',
  chips: ['3-sphere FK', 'A cos θ + B sin θ = K', 'Jacobian ∂P/∂θ', 'workspace cloud', 'mechanism 1 · 2 · custom'],
  legend: [ui.legendItem('#2563eb', 'upper arms (L1)'), ui.legendItem('#9aa3ad', 'forearm parallelograms (L2)'), ui.legendItem('#7c3aed', 'platform path'),
    ui.legendItem('#ef4444', 'unreachable / outside joint limits')].join(''),
});

const MECH = {
  1: { ring: 100, L1: 60, L2: 108, ra: 134.46, rc: 29.45, tmin: 0, tmax: 90, z: -32, tre: 50, hr: 18, hh: 55 },
  2: { ring: 37.5, L1: 35, L2: 45, ra: 56, rc: 9, tmin: 5, tmax: 120, z: -4, tre: 28, hr: 22, hh: 30 },
};
const S = {
  mech: '1', ...JSON.parse(JSON.stringify(MECH[1])),
  mode: 'fk', th: [30, 45, 20], target: [10, -5, -50],
  path: 'trefoil', speed: 120, turns: 4, circleR: 30, wsN: 22, showWS: true, playing: true, pi: 0,
};
const SC = 0.001; // mm -> scene metres
const legAng = [-90, 30, 150].map(rad);
const u = legAng.map((a) => [Math.cos(a), Math.sin(a), 0]);
const w = legAng.map((a) => [-Math.sin(a), Math.cos(a), 0]);
const Z = [0, 0, 1];
const A = () => u.map((ui_) => la.scale(ui_, S.ra));
const elbow = (i, t) => la.add(A()[i], la.scale(la.add(la.scale(u[i], -Math.cos(t)), la.scale(Z, Math.sin(t))), S.L1));

// ---------- FK: 3 spheres -> 2 planes -> line -> quadratic -> lower root ----------
function fk(th) {
  const Sp = [0, 1, 2].map((i) => la.sub(elbow(i, th[i]), la.scale(u[i], S.rc)));
  const [S1, S2, S3] = Sp;
  const n1 = la.scale(la.sub(S2, S1), 2), n2 = la.scale(la.sub(S3, S1), 2);
  const b1 = la.dot(S2, S2) - la.dot(S1, S1), b2 = la.dot(S3, S3) - la.dot(S1, S1);
  const dir = la.cross(n1, n2);
  if (la.norm(dir) < 1e-9) return null;
  // least-squares point on both planes: p0 = N^T (N N^T)^-1 b
  const N = [n1, n2], NNt = la.mul(N, la.T(N));
  const y = la.solve(NNt, [b1, b2]);
  if (!y) return null;
  const p0 = la.mv(la.T(N), y);
  const k = la.sub(p0, S1);
  const qa = la.dot(dir, dir), qb = la.dot(dir, k), qc = la.dot(k, k) - S.L2 * S.L2;
  const disc = qb * qb - qa * qc;
  if (disc < 0) return null;
  const P1 = la.add(p0, la.scale(dir, (-qb + Math.sqrt(disc)) / qa));
  const P2 = la.add(p0, la.scale(dir, (-qb - Math.sqrt(disc)) / qa));
  return P1[2] < P2[2] ? P1 : P2;
}
// ---------- IK per leg ----------
function ikLeg(P, i) {
  const C = la.add(P, la.scale(u[i], S.rc));
  const cu = la.dot(C, u[i]), cw = la.dot(C, w[i]), h = C[2];
  const D = S.ra - cu, Aa = 2 * D * S.L1, Bb = 2 * h * S.L1;
  const K = D * D + S.L1 * S.L1 + cw * cw + h * h - S.L2 * S.L2;
  const r = Math.hypot(Aa, Bb);
  const info = { A: Aa, B: Bb, K, r, ratio: Math.abs(K) / r, roots: [], ok: [] };
  if (Math.abs(K) > r) return info;
  const base = Math.atan2(Bb, Aa), off = Math.acos(K / r);
  for (const t0 of [base + off, base - off]) {
    const t = Math.atan2(Math.sin(t0), Math.cos(t0));
    info.roots.push(t);
    const inside = t >= rad(S.tmin) - 1e-9 && t <= rad(S.tmax) + 1e-9;
    const above = S.L1 * Math.sin(t) >= h - 1e-9;
    info.ok.push(inside && above);
  }
  return info;
}
function ik(P, prev) {
  const th = [0, 0, 0], legs = [];
  let fail = false;
  for (let i = 0; i < 3; i++) {
    const inf = ikLeg(P, i);
    legs.push(inf);
    const good = inf.roots.filter((_, k) => inf.ok[k]);
    if (!good.length) { fail = true; continue; }
    let pick = good[0];
    if (prev && good.length === 2 && Math.abs(good[1] - prev[i]) < Math.abs(good[0] - prev[i])) pick = good[1];
    th[i] = pick;
    inf.pick = pick;
  }
  return { th: fail ? null : th, legs };
}
function jac(th) { // J = dP/dtheta (central differences of FK)
  const J = la.zeros(3, 3), e = 1e-6;
  for (let j = 0; j < 3; j++) {
    const a = th.slice(), b = th.slice(); a[j] += e; b[j] -= e;
    const Pa = fk(a), Pb = fk(b);
    if (!Pa || !Pb) return null;
    for (let i = 0; i < 3; i++) J[i][j] = (Pa[i] - Pb[i]) / (2 * e);
  }
  return J;
}
// ---------- paths (mm) ----------
function pathPoints() {
  const pts = [];
  if (S.path === 'trefoil') for (let k = 0; k < 600; k++) { const t = (k / 600) * 2 * Math.PI, r = S.tre * Math.cos(3 * t); pts.push([r * Math.cos(t), r * Math.sin(t), S.z]); }
  else if (S.path === 'sandglass') for (let k = 0; k < 800; k++) { const s = k / 799, z = S.z + (s - 0.5) * S.hh, r = S.hr * (0.15 + 0.85 * Math.abs(2 * s - 1)), a = 2 * Math.PI * S.turns * s; pts.push([r * Math.cos(a), r * Math.sin(a), z]); }
  else if (S.path === 'circle') for (let k = 0; k < 400; k++) { const t = (k / 400) * 2 * Math.PI; pts.push([S.circleR * Math.cos(t), S.circleR * Math.sin(t), S.z]); }
  else if (S.path === 'helix') for (let k = 0; k < 800; k++) { const s = k / 799, a = 2 * Math.PI * S.turns * s; pts.push([S.circleR * Math.cos(a), S.circleR * Math.sin(a), S.z + (s - 0.5) * S.hh]); }
  else for (let k = 0; k < 600; k++) { const t = (k / 600) * 2 * Math.PI; pts.push([S.tre * Math.sin(t), S.tre * Math.sin(t) * Math.cos(t), S.z + 8 * Math.sin(2 * t)]); }
  return pts;
}

// ---------- 3D ----------
const V = createViewer(L.view, { cam: [0.36, -0.34, 0.14], target: [0, 0, -0.04], floorZ: -0.16, grid: 0.3, gridStep: 0.02, near: 0.002 });
const G = new THREE.Group();
V.scene.add(G);
const blue = mat.paint(0x2563eb, 0.35), alu = mat.metal(0xb9c0c8, 0.3), darkM = mat.dark(), plat = mat.paint(0xf59e0b, 0.4);
const ringMesh = new THREE.Mesh(new THREE.TorusGeometry(1, 0.035, 16, 96), mat.metal(0x9aa3ad, 0.35));
const plate = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 3), new THREE.MeshPhysicalMaterial({ color: 0xdbe4ee, transparent: true, opacity: 0.22, roughness: 0.1, metalness: 0, depthWrite: false }));
plate.rotation.x = Math.PI / 2;
G.add(ringMesh, plate);
// stand legs under the base plate
const stands = [0, 1, 2].map(() => { const s = strut([0, 0, 0], [0, 0, -1], 0.004, mat.metal(0x8b939c, 0.4)); G.add(s); return s; });
function buildDelta(ghost) {
  const gm = ghost ? mat.ghost() : null, m = (x) => gm || x;
  const g = new THREE.Group();
  const parts = { motors: [], arms: [], fa: [], fb: [], bars: [], cbars: [], plat: null, tool: null, joints: [] };
  for (let i = 0; i < 3; i++) {
    const mo = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 28), m(darkM)); g.add(mo); parts.motors.push(mo);
    const ar = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), m(blue)); g.add(ar); parts.arms.push(ar);
    const fa = strut([0, 0, 0], [0, 0, 1], 0.0022, m(alu)), fb = strut([0, 0, 0], [0, 0, 1], 0.0022, m(alu));
    const b1 = strut([0, 0, 0], [0, 0, 1], 0.0018, m(alu)), b2 = strut([0, 0, 0], [0, 0, 1], 0.0018, m(alu));
    g.add(fa, fb, b1, b2); parts.fa.push(fa); parts.fb.push(fb); parts.bars.push(b1); parts.cbars.push(b2);
    const jt = new THREE.Mesh(new THREE.SphereGeometry(0.0035, 14, 10), m(darkM)); g.add(jt); parts.joints.push(jt);
  }
  parts.plat = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 3), m(plat)); parts.plat.rotation.x = Math.PI / 2;
  parts.tool = new THREE.Mesh(new THREE.ConeGeometry(0.004, 0.014, 20), m(darkM)); parts.tool.rotation.x = -Math.PI / 2;
  g.add(parts.plat, parts.tool);
  if (ghost) g.traverse((o) => { if (o.isMesh) { o.castShadow = false; o.renderOrder = 6; } });
  else g.traverse((o) => { if (o.isMesh) o.castShadow = true; });
  g.update = (th, P) => {
    const As = A();
    const hw = Math.max(4, S.L1 * 0.12); // half width of the parallelogram [mm]
    for (let i = 0; i < 3; i++) {
      const a = As[i], B = elbow(i, th[i]), C = la.add(P, la.scale(u[i], S.rc));
      const mo = parts.motors[i];
      mo.position.set(...la.scale(a, SC));
      mo.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), new THREE.Vector3(...w[i]));
      mo.scale.set(S.L1 * 0.16 * SC, S.L1 * 0.32 * SC, S.L1 * 0.16 * SC);
      const ar = parts.arms[i];
      const dirv = la.sub(B, a), len = la.norm(dirv);
      ar.position.set(...la.scale(la.add(a, la.scale(dirv, 0.5)), SC));
      const xA = new THREE.Vector3(...la.scale(dirv, 1 / len)), yA = new THREE.Vector3(...w[i]), zA = new THREE.Vector3().crossVectors(xA, yA);
      ar.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(xA, yA, zA));
      ar.scale.set(len * SC, S.L1 * 0.12 * SC, S.L1 * 0.08 * SC);
      const off = la.scale(w[i], hw);
      placeStrut(parts.fa[i], la.scale(la.add(B, off), SC), la.scale(la.add(C, off), SC));
      placeStrut(parts.fb[i], la.scale(la.sub(B, off), SC), la.scale(la.sub(C, off), SC));
      placeStrut(parts.bars[i], la.scale(la.add(B, off), SC), la.scale(la.sub(B, off), SC));
      placeStrut(parts.cbars[i], la.scale(la.add(C, off), SC), la.scale(la.sub(C, off), SC));
      parts.joints[i].position.set(...la.scale(B, SC));
    }
    parts.plat.position.set(...la.scale(P, SC));
    parts.plat.scale.set(S.rc * 1.15 * SC, S.rc * 0.08 * SC, S.rc * 1.15 * SC);
    parts.plat.rotation.set(Math.PI / 2, rad(-90) + Math.PI / 6 * 0, 0);
    parts.tool.position.set(P[0] * SC, P[1] * SC, (P[2] - S.rc * 0.04 - 7) * SC);
  };
  return g;
}
const robot = buildDelta(false), ghost = buildDelta(true);
G.add(robot, ghost);
const baseFrame = frameAxes(0.03), platFrame = frameAxes(0.02);
const motorFrames = [0, 1, 2].map(() => frameAxes(0.014));
const mLabels = [0, 1, 2].map((i) => label('A' + (i + 1), { size: 0.008 }));
G.add(baseFrame, platFrame, ...motorFrames, ...mLabels);
const trail = new Trail(G, { color: 0x7c3aed, max: 4000 });
let wsPoints = null, pathLine = null;
const targetMark = new THREE.Mesh(new THREE.SphereGeometry(0.0035, 18, 12), mat.glow(0x2563eb));
const missMark = new THREE.Mesh(new THREE.SphereGeometry(0.005, 18, 12), mat.ghost());
G.add(targetMark, missMark);

function rebuildStatic() {
  ringMesh.scale.set(S.ring * SC, S.ring * SC, S.ring * SC * 0.5);
  plate.scale.set(S.ra * 0.62 * SC, 0.004, S.ra * 0.62 * SC);
  plate.position.z = -0.003;
  plate.rotation.set(Math.PI / 2, Math.PI / 2, 0);
  const floorZ = -(S.L1 + S.L2 + S.rc) * 1.05 * SC;
  V.setFloor(floorZ);
  A().forEach((a, i) => {
    placeStrut(stands[i], [a[0] * 0.85 * SC, a[1] * 0.85 * SC, -0.003], [a[0] * 1.05 * SC, a[1] * 1.05 * SC, floorZ]);
    const H = la.hom([la.scale(u[i], -1), w[i], Z].reduce((M, c, j) => { for (let r = 0; r < 3; r++) M[r][j] = c[r]; return M; }, la.zeros(3, 3)), la.scale(a, SC));
    setPose(motorFrames[i], H);
    mLabels[i].position.set(a[0] * SC * 1.15, a[1] * SC * 1.15, 0.012);
  });
  // workspace cloud
  if (wsPoints) G.remove(wsPoints);
  const pts = [], n = Math.max(4, Math.min(45, Math.round(S.wsN)));
  for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) for (let k = 0; k < n; k++) {
    const f = (x) => rad(S.tmin + ((S.tmax - S.tmin) * x) / (n - 1));
    const P = fk([f(i), f(j), f(k)]);
    if (P) pts.push(P);
  }
  wsStats = pts;
  const geo = new THREE.BufferGeometry();
  const pos = new Float32Array(pts.length * 3), col = new Float32Array(pts.length * 3);
  let zlo = Infinity, zhi = -Infinity;
  pts.forEach((p) => { zlo = Math.min(zlo, p[2]); zhi = Math.max(zhi, p[2]); });
  const c = new THREE.Color();
  pts.forEach((p, i) => {
    pos.set([p[0] * SC, p[1] * SC, p[2] * SC], i * 3);
    c.setHSL(0.62 - 0.55 * ((p[2] - zlo) / Math.max(1e-9, zhi - zlo)), 0.75, 0.55);
    col.set([c.r, c.g, c.b], i * 3);
  });
  geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  geo.setAttribute('color', new THREE.BufferAttribute(col, 3));
  wsPoints = new THREE.Points(geo, new THREE.PointsMaterial({ size: 0.0016, vertexColors: true, transparent: true, opacity: 0.55, depthWrite: false }));
  wsPoints.visible = S.showWS;
  G.add(wsPoints);
  rebuildPath();
}
let wsStats = [];
function rebuildPath() {
  if (pathLine) G.remove(pathLine);
  pathPts = pathPoints();
  pathOK = pathPts.map((p) => !!ik(p).th);
  const geo = new THREE.BufferGeometry().setFromPoints(pathPts.map((p) => new THREE.Vector3(...la.scale(p, SC))));
  const col = new Float32Array(pathPts.length * 3);
  pathOK.forEach((ok, i) => col.set(ok ? [0.58, 0.64, 0.72] : [0.94, 0.27, 0.27], i * 3));
  geo.setAttribute('color', new THREE.BufferAttribute(col, 3));
  pathLine = new THREE.Line(geo, new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.9 }));
  pathLine.visible = S.mode === 'path';
  G.add(pathLine);
  S.pi = 0;
  trail.clear();
}
let pathPts = [], pathOK = [];

const VIS = { frames: true, trail: true };
ui.viewToggles(L.card, [
  { label: 'Workspace', value: true, onChange: (v) => { S.showWS = v; wsPoints.visible = v; } },
  { label: 'Frames', value: true, onChange: (v) => { VIS.frames = v; } },
  { label: 'Trail', value: true, onChange: (v) => { VIS.trail = v; trail.visible = v; } },
  { label: 'Clear trail', action: () => trail.clear() },
  { label: 'Top', action: () => V.view([0.0001, -0.0001, 0.42], [0, 0, -0.04]) },
  { label: 'Side', action: () => V.view([0, -0.42, -0.04], [0, 0, -0.04]) },
  { label: '3D', action: () => V.view([0.36, -0.34, 0.14], [0, 0, -0.04]) },
]);
const bad = ui.badges(L.badges);

// ---------- controls ----------
const P = L.panel;
const gM = ui.group(P, 'Mode');
const modeSeg = ui.segmented(gM, { options: [['fk', 'Motors (FK)'], ['ik', 'Platform (IK)'], ['path', 'Path']], value: S.mode, onChange: (v) => { S.mode = v; pathLine.visible = v === 'path'; trail.clear(); refresh(); } });
ui.note(gM, 'Type an angle outside the joint range, or a point outside the workspace: the robot stops and a <span style="color:var(--bad)">red ghost</span> shows what you asked for.');
const gT = ui.group(P, 'Motor angles θ [deg]');
const thS = [0, 1, 2].map((i) => ui.slider(gT, { label: `θ${i + 1}`, min: -30, max: 150, step: 0.25, value: S.th[i], unit: `leg at ${[-90, 30, 150][i]}°`, onChange: (v) => { S.th[i] = v; setMode('fk'); refresh(); } }));
const gP = ui.group(P, 'Platform position [mm]');
const pS = ['x', 'y', 'z'].map((a, i) => ui.slider(gP, { label: a, min: i < 2 ? -120 : -180, max: i < 2 ? 120 : 80, step: 0.5, value: S.target[i], unit: 'mm', onChange: (v) => { S.target[i] = v; setMode('ik'); refresh(); } }));
const gPath = ui.group(P, 'Path', false);
ui.select(gPath, { label: 'shape', options: [['trefoil', '2D: trefoil r = s·cos 3t (exam 4.2)'], ['sandglass', '3D: helix sandglass (exam 4.3)'], ['circle', '2D: circle'], ['helix', '3D: helix'], ['eight', '3D: wavy figure eight']], value: S.path, onChange: (v) => { S.path = v; setMode('path'); rebuildPath(); refresh(); } });
const pp = (lab, key, min, max, step) => ui.slider(gPath, { label: lab, min, max, step, value: S[key], unit: 'mm', onChange: (v) => { S[key] = v; rebuildPath(); refresh(); } });
const pz = pp('height z', 'z', -150, 50, 0.5), ptre = pp('trefoil / eight size', 'tre', 5, 120, 0.5), phr = pp('sandglass r max', 'hr', 2, 80, 0.5), phh = pp('helix height', 'hh', 2, 120, 0.5);
pp('circle / helix radius', 'circleR', 2, 100, 0.5);
ui.slider(gPath, { label: 'helix turns', min: 1, max: 10, step: 1, value: S.turns, onChange: (v) => { S.turns = v; rebuildPath(); } });
ui.slider(gPath, { label: 'speed', min: 10, max: 600, step: 5, value: S.speed, unit: 'points/s', onChange: (v) => { S.speed = v; } });
ui.buttons(gPath, [['p', '▶ / ❚❚', () => { S.playing = !S.playing; setMode('path'); }, true]]);

const gR = ui.group(P, 'Mechanism parameters [mm, deg]', false);
const mechSel = ui.select(gR, { label: 'preset', options: [['1', 'Mechanism 1 (exam choice)'], ['2', 'Mechanism 2'], ['custom', 'Custom']], value: '1', onChange: (v) => { if (v !== 'custom') loadMech(v); } });
const geo = {};
[['ring', 'base ring radius'], ['ra', 'r_a: motor radius'], ['rc', 'r_c: platform radius'], ['L1', 'L1: upper arm'], ['L2', 'L2: forearm'], ['tmin', 'θ min [°]'], ['tmax', 'θ max [°]']].forEach(([k, lab]) => {
  geo[k] = ui.numField(gR, { label: lab, value: S[k], step: 0.5, onChange: (v) => { S[k] = v; mechSel.set('custom'); rebuildStatic(); refresh(); } });
});
ui.slider(gR, { label: 'workspace grid n (n³ FK)', min: 6, max: 40, step: 1, value: S.wsN, onChange: (v) => { S.wsN = v; rebuildStatic(); refresh(); } });

function setMode(m) { if (S.mode !== m) { S.mode = m; modeSeg.set(m); pathLine.visible = m === 'path'; trail.clear(); } }
function loadMech(k) {
  Object.assign(S, JSON.parse(JSON.stringify(MECH[k])));
  Object.keys(geo).forEach((g) => geo[g].set(S[g]));
  pz.set(S.z, true); ptre.set(S.tre, true); phr.set(S.hr, true); phh.set(S.hh, true);
  rebuildStatic(); refresh();
}

// ---------- readouts ----------
const R = L.readouts;
const rP = ui.rcard(R, 'Pose', 'motor angles ↔ platform position');
const rLeg = ui.rcard(R, 'IK per leg: A·cos θ + B·sin θ = K', 'θ = atan2(B, A) ± acos(K/√(A²+B²))', true);
const rJ = ui.rcard(R, 'Jacobian J = ∂P/∂θ', 'mm/rad · singularity check');
const rWS = ui.rcard(R, 'Workspace + path', 'from the FK grid');
const rChart = ui.rcard(R, 'Joint angles along the path', '', true);
rChart.innerHTML = '<canvas class="chart"></canvas>';
const chart = new ui.Chart(rChart.querySelector('canvas'), { series: [0, 1, 2].map((i) => ({ name: 'θ' + (i + 1), color: ui.SERIES[i] })), yLabel: 'deg vs path point', window: 900 });

L.theory.innerHTML = `
<h2>What is computed</h2>
<div class="eq">leg i (angle −90°, 30°, 150°):  Aᵢ = r_a·uᵢ ,  Bᵢ = Aᵢ + L1·(cos θᵢ·(−uᵢ) + sin θᵢ·Ẑ) ,  Cᵢ = P + r_c·uᵢ ,  |Bᵢ − Cᵢ| = L2

FK: shift the spheres Sᵢ = Bᵢ − r_c·uᵢ  →  |P − Sᵢ| = L2 for i = 1,2,3
    sphere 2 − sphere 1, sphere 3 − sphere 1  →  2 planes  2(Sᵢ − S₁)·P = |Sᵢ|² − |S₁|²
    planes meet in a line P = p0 + t·(n1 × n2)  →  into sphere 1  →  quadratic in t  →  keep the LOWER root

IK: leg frame (along uᵢ, along wᵢ, height):  (r_a − L1 cos θ − c_u)² + c_w² + (L1 sin θ − h)² = L2²
    →  A cos θ + B sin θ = K ,  A = 2 D L1 ,  B = 2 h L1 ,  K = D² + L1² + c_w² + h² − L2² ,  D = r_a − c_u
    →  θ = atan2(B, A) ± acos(K / √(A² + B²))      (|K| > √(A²+B²): unreachable)</div>
<p><b>Which root?</b> Inside the joint limits, on the same branch as the FK (elbow above the platform joint), and closest to the previous angle so the motion doesn't jump. <b>Workspace:</b> every combination of n motor angles in the range → FK → the reachable points (a 3-fold symmetric dome). <b>Jacobian:</b> J = ∂P/∂θ; when det J → 0 the platform gains a free direction (a parallel singularity).</p>`;

// ---------- update ----------
let lastP = null;
function refresh() {
  let th = S.th.map(rad), Pp = null, legs = null, out = [false, false, false], unreachable = false, reqP = null;
  if (S.mode === 'fk') {
    out = S.th.map((t) => t < S.tmin - 1e-9 || t > S.tmax + 1e-9);
    const thc = S.th.map((t) => la.clamp(t, S.tmin, S.tmax)).map(rad);
    Pp = fk(thc);
    const Pg = out.some(Boolean) ? fk(th) : null;
    ghost.visible = !!Pg; if (Pg) ghost.update(th, Pg);
    th = thc;
    if (!Pp) { unreachable = true; }
    legs = Pp ? ik(Pp, th).legs : null;
    if (Pp) { S.target = Pp.slice(); pS.forEach((s, i) => s.set(+Pp[i].toFixed(2), true)); }
  } else {
    reqP = S.mode === 'path' ? pathPts[S.pi] : S.target;
    const sol = ik(reqP, th);
    legs = sol.legs;
    if (sol.th) { th = sol.th; Pp = reqP; S.th = th.map(deg); thS.forEach((s, i) => s.set(+deg(th[i]).toFixed(2), true)); ghost.visible = false; }
    else {
      unreachable = true;
      Pp = fk(th); // stay where we were
      ghost.visible = true;
      // ghost: the platform alone at the requested point
      ghost.update(th, reqP);
    }
  }
  thS.forEach((s, i) => s.flag(out[i]));
  if (Pp) robot.update(th, Pp);
  robot.visible = !!Pp;
  targetMark.visible = S.mode !== 'fk' && !unreachable; missMark.visible = unreachable && !!reqP;
  if (reqP) { targetMark.position.set(...la.scale(reqP, SC)); missMark.position.set(...la.scale(reqP, SC)); }
  if (Pp) {
    setPose(platFrame, la.hom(la.eye(3), la.scale(Pp, SC)));
    if (VIS.trail && (!lastP || la.norm(la.sub(Pp, lastP)) > 0.3)) trail.add(la.scale(Pp, SC));
    lastP = Pp;
  }
  baseFrame.visible = platFrame.visible = VIS.frames;
  motorFrames.forEach((f) => { f.visible = VIS.frames; });
  mLabels.forEach((l) => { l.visible = VIS.frames; });

  // readouts
  const J = Pp ? jac(th) : null;
  const dt = J ? la.det3(J) : NaN;
  const sv = J ? la.svals(J) : [NaN, NaN, NaN];
  const cond = sv[0] / sv[2];
  const nearSing = J && (cond > 60 || Math.abs(dt) < 1e-6);
  bad.set([
    { t: S.mode === 'fk' ? 'Motors → FK' : S.mode === 'ik' ? 'Platform → IK' : `Path point ${S.pi + 1}/${pathPts.length}` },
    out.some(Boolean) && { t: `θ outside [${S.tmin}°, ${S.tmax}°]: red ghost = requested pose`, cls: 'bad' },
    unreachable && { t: 'Point not reachable (IK has no valid root): red ghost', cls: 'bad' },
    S.mode === 'path' && pathOK.some((x) => !x) && { t: `${pathOK.filter((x) => !x).length} path points outside the workspace (red on the path)`, cls: 'warn' },
    nearSing && { t: `Near a singularity (cond J = ${cond.toFixed(0)})`, cls: 'warn' },
  ]);
  rP.innerHTML = ui.statsHTML([
    { k: 'θ1 [°]', v: ui.fmt(deg(th[0]), 2), cls: out[0] ? 'bad' : '' }, { k: 'θ2 [°]', v: ui.fmt(deg(th[1]), 2), cls: out[1] ? 'bad' : '' }, { k: 'θ3 [°]', v: ui.fmt(deg(th[2]), 2), cls: out[2] ? 'bad' : '' },
    { k: 'x [mm]', v: Pp ? ui.fmt(Pp[0], 2) : '—' }, { k: 'y [mm]', v: Pp ? ui.fmt(Pp[1], 2) : '—' }, { k: 'z [mm]', v: Pp ? ui.fmt(Pp[2], 2) : '—' },
  ]) + (Pp ? (() => { const back = ik(Pp, th).th; const e = back ? Math.max(...back.map((v, i) => Math.abs(v - th[i]))) : NaN; return `<div class="check ${e < 1e-8 ? '' : 'bad'}">${e < 1e-8 ? '✓' : '✗'} FK → IK round trip: ${deg(e).toExponential(1)}°</div>`; })() : '');
  if (legs) {
    rLeg.innerHTML = ui.matHTML(legs.map((l, i) => [l.A, l.B, l.K, l.r, l.ratio, l.roots[0] !== undefined ? deg(l.roots[0]) : NaN, l.roots[1] !== undefined ? deg(l.roots[1]) : NaN, l.pick !== undefined ? deg(l.pick) : NaN]),
      { rows: ['leg 1', 'leg 2', 'leg 3'], cols: ['A', 'B', 'K', '√(A²+B²)', '|K|/√', 'root +', 'root −', 'chosen'], d: 2, hot: (i, j, x) => j === 4 && x > 1 })
      + '<p class="note">|K|/√(A²+B²) > 1 means that leg cannot reach. A root is kept only if it is inside the limits and the elbow is above the platform joint.</p>';
  }
  rJ.innerHTML = J ? ui.matHTML(J, { rows: ['x', 'y', 'z'], cols: ['θ1', 'θ2', 'θ3'], d: 2 })
    + `<dl class="kv" style="margin-top:8px"><dt>det J</dt><dd>${dt.toExponential(3)}</dd><dt>singular values</dt><dd>${sv.map((v) => v.toFixed(2)).join(', ')}</dd><dt>condition number</dt><dd>${cond.toFixed(2)}</dd></dl>` : '<p class="note">No pose.</p>';
  const xs = wsStats.map((p) => p[0]), ys = wsStats.map((p) => p[1]), zs = wsStats.map((p) => p[2]);
  const mm = (a) => a.length ? `${Math.min(...a).toFixed(1)} … ${Math.max(...a).toFixed(1)}` : '—';
  rWS.innerHTML = `<dl class="kv"><dt>FK samples kept</dt><dd>${wsStats.length} / ${Math.round(S.wsN) ** 3}</dd><dt>x range</dt><dd>${mm(xs)} mm</dd><dt>y range</dt><dd>${mm(ys)} mm</dd><dt>z range</dt><dd>${mm(zs)} mm</dd>
    <dt>path points reachable</dt><dd>${pathOK.filter(Boolean).length} / ${pathOK.length}</dd></dl>`;
}

let accP = 0;
V.onFrame((dt) => {
  if (S.mode === 'path' && S.playing && pathPts.length) {
    accP += dt * S.speed;
    let moved = false;
    while (accP >= 1) {
      accP -= 1; S.pi = (S.pi + 1) % pathPts.length; moved = true;
      if (S.pi === 0) chart.clear();
      const r = ik(pathPts[S.pi], S.th.map(rad));
      chart.push(S.pi, r.th ? r.th.map(deg) : [NaN, NaN, NaN]);
    }
    if (moved) { refresh(); chart.draw(); }
  }
});
rebuildStatic();
refresh();
