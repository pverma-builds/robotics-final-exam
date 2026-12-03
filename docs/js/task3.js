// Task 3 - 3-wheel omni robot: IK / FK, path following, odometry (with optional wheel slip)
import * as la from './la.js';
import * as ui from './ui.js';
import { createViewer, frameAxes, Trail, mat, ghostify, label, THREE } from './viewer.js';

const { rad, deg, wrap } = la;
const L = ui.layout({
  page: 'task3.html', code: 'task3_omni_robot',
  kicker: 'Task 3 · Lecture 12 · Mobile robots',
  title: 'Omni robot: inverse and forward kinematics',
  text: 'Three omni wheels, 120° apart, let the robot drive in any direction while turning (holonomic). Each step, the path velocity is rotated into the robot frame, IK gives the three wheel speeds, and FK turns them back into motion (odometry). Change the path, the robot geometry, the wheel limits or add wheel slip and watch odometry drift.',
  chips: ['vᵢ = sin aᵢ·Vx − cos aᵢ·Vy − L·ω', 'FK = R·J⁻¹', 'world ↔ body frame', 'odometry', 'slip + feedback'],
  legend: [ui.legendItem('#94a3b8', 'desired path'), ui.legendItem('#7c3aed', 'true path'), ui.legendItem('#38bdf8', 'odometry (what the robot believes)'),
    ui.legendItem('#ef4444', 'wheel limit hit: red ghost = where it should be')].join(''),
});

const S = {
  mode: 'path', path: 'circle', heading: 'follow',
  circleR: 1.0, rectW: 2.0, rectH: 1.2, zzLegs: 4, zzLen: 0.8, zzAmp: 0.6, f8: 1.0,
  speed: 0.25, turnRate: 60, R: 0.0156 * Math.sqrt(3), Lr: 0, ang: [60, 180, -60], wmax: 20,
  slip: 0, enc: 0, feedback: false, K: 1.5, simSpeed: 1, vis: 1.6,
  vel: [0.2, 0.0, 0.0], whl: [5, 0, -5], running: true,
};
S.Lr = S.R / (3 * 0.0524);
const DT = 0.05;

// ---------- kinematics ----------
const Jmat = () => S.ang.map((a) => [Math.sin(rad(a)), -Math.cos(rad(a)), -S.Lr]);
const ik = (b) => la.mv(Jmat(), b).map((v) => v / S.R);
function fk(w) { const Ji = la.inv(Jmat()); return Ji ? la.mv(Ji, w.map((v) => v * S.R)) : [0, 0, 0]; }

// ---------- paths: list of poses every DT, closed into a loop ----------
function spin(p, ang) { const n = Math.max(1, Math.floor(Math.abs(ang) / (rad(S.turnRate) * DT))); const o = []; for (let i = 0; i < n; i++) o.push([p[0], p[1], p[2] + (ang * i) / n]); return o; }
function polyline(c) {
  const out = [];
  let [x, y] = c[0];
  let th = S.heading === 'follow' ? Math.atan2(c[1][1] - y, c[1][0] - x) : 0;
  for (let k = 1; k < c.length; k++) {
    const [gx, gy] = c[k];
    if (S.heading === 'follow') { const turn = wrap(Math.atan2(gy - y, gx - x) - th); out.push(...spin([x, y, th], turn)); th += turn; }
    const n = Math.max(1, Math.floor(Math.hypot(gx - x, gy - y) / (S.speed * DT)));
    for (let i = 0; i < n; i++) out.push([x + ((gx - x) * i) / n, y + ((gy - y) * i) / n, th]);
    x = gx; y = gy;
  }
  out.push([x, y, th]);
  return out;
}
function curve(fn, len) { // smooth closed curve, heading = tangent or fixed
  const n = Math.max(20, Math.floor(len / (S.speed * DT))), out = [];
  for (let i = 0; i < n; i++) {
    const t = (i / n) * Math.PI * 2, p = fn(t), q = fn(t + 1e-4);
    out.push([p[0], p[1], S.heading === 'follow' ? Math.atan2(q[1] - p[1], q[0] - p[0]) : 0]);
  }
  return out;
}
function makeLoop(p) { // same idea as the ROS node: one lap that ends where it starts
  const a = p[0], b = p[p.length - 1];
  if (Math.hypot(b[0] - a[0], b[1] - a[1]) > 0.01) {
    const back = p.slice().reverse().map((q) => [q[0], q[1], S.heading === 'follow' ? q[2] + Math.PI : q[2]]);
    const t1 = S.heading === 'follow' ? spin(b, Math.PI) : [];
    const t2 = S.heading === 'follow' ? spin(back[back.length - 1], Math.PI) : [];
    return [...p, ...t1, ...back, ...t2];
  }
  return [...p, ...spin(b, wrap(a[2] - b[2]))];
}
function buildPath() {
  let p;
  if (S.path === 'circle') {
    const r = S.circleR;
    p = curve((t) => [r * Math.cos(t), r * Math.sin(t)], 2 * Math.PI * r);
  } else if (S.path === 'rect') {
    const w = S.rectW / 2, h = S.rectH / 2;
    p = polyline([[-w, -h], [w, -h], [w, h], [-w, h], [-w, -h]]);
  } else if (S.path === 'zigzag') {
    const c = [];
    const n = Math.max(1, Math.round(S.zzLegs)), x0 = (-n * S.zzLen) / 2;
    for (let i = 0; i <= n; i++) c.push([x0 + i * S.zzLen, i % 2 ? S.zzAmp / 2 : -S.zzAmp / 2]);
    p = polyline(c);
  } else {
    const a = S.f8;
    p = curve((t) => [a * Math.sin(t), a * Math.sin(t) * Math.cos(t)], 6.1 * a);
  }
  return makeLoop(p);
}

// ---------- 3D ----------
const V = createViewer(L.view, { cam: [0.2, -3.6, 2.9], target: [0, 0, 0], floorZ: 0, grid: 3, gridStep: 0.25 });
function omniWheel() {
  const g = new THREE.Group();
  const rim = new THREE.Group(); // spins about local y (axle)
  const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.62, 0.62, 0.55, 28), mat.metal(0x9aa3ad, 0.35));
  rim.add(hub);
  const rollerM = mat.paint(0x1f2328, 0.7);
  for (let row = 0; row < 2; row++) for (let k = 0; k < 9; k++) {
    const a = (k / 9) * Math.PI * 2 + row * (Math.PI / 9);
    const r = new THREE.Mesh(new THREE.CapsuleGeometry(0.17, 0.32, 4, 10), rollerM);
    r.position.set(0.85 * Math.cos(a), (row - 0.5) * 0.3, 0.85 * Math.sin(a));
    r.rotation.y = -a; // roller axis tangent to the rim
    r.rotation.x = 0;
    r.lookAt(new THREE.Vector3(r.position.x - Math.sin(a), r.position.y, r.position.z + Math.cos(a)).add(new THREE.Vector3()));
    rim.add(r);
  }
  g.add(rim);
  g.userData.rim = rim;
  g.traverse((o) => { if (o.isMesh) o.castShadow = true; });
  return g;
}
function buildRobot(color, ghost) {
  const g = new THREE.Group();
  const body = new THREE.Group();
  const deck = new THREE.Mesh(new THREE.CylinderGeometry(0.8, 0.8, 0.06, 6), mat.paint(color, 0.35));
  deck.rotation.x = Math.PI / 2; deck.position.z = 0.055;
  const top = new THREE.Mesh(new THREE.CylinderGeometry(0.5, 0.56, 0.05, 48), mat.paint(0xf1f3f5, 0.4));
  top.rotation.x = Math.PI / 2; top.position.z = 0.11;
  const nose = new THREE.Mesh(new THREE.ConeGeometry(0.11, 0.3, 3), mat.paint(0xffffff, 0.3));
  nose.rotation.z = -Math.PI / 2; nose.position.set(0.42, 0, 0.15);
  body.add(deck, top, nose);
  g.add(body);
  const wheels = [];
  for (let i = 0; i < 3; i++) { const w = omniWheel(); g.add(w); wheels.push(w); }
  g.userData = { deck, wheels };
  g.traverse((o) => { if (o.isMesh) o.castShadow = true; });
  if (ghost) ghostify(g);
  return g;
}
const robot = buildRobot(0x2563eb, false), ghostBot = buildRobot(0, true), odoBot = buildRobot(0x38bdf8, false);
ghostify(odoBot, new THREE.MeshStandardMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.22, depthWrite: false }));
V.scene.add(robot, ghostBot, odoBot);
const bodyFrame = frameAxes(0.25); const worldFrame = frameAxes(0.4);
const wheelFrames = [0, 1, 2].map(() => frameAxes(0.09));
const wLabels = [0, 1, 2].map((i) => label('w' + (i + 1), { size: 0.08 }));
V.scene.add(bodyFrame, worldFrame, ...wheelFrames, ...wLabels);
const trueTrail = new Trail(V.scene, { color: 0x7c3aed, max: 6000 });
const odoTrail = new Trail(V.scene, { color: 0x38bdf8, max: 6000, opacity: 0.8 });
let pathLine = null;

function layoutRobot(g, pose, scale) {
  const s = S.Lr * scale; // body radius ~ L
  g.position.set(pose[0], pose[1], 0);
  g.rotation.set(0, 0, pose[2]);
  const deck = g.userData.deck;
  deck.parent.scale.set(s, s, s * 1.2);
  g.userData.wheels.forEach((w, i) => {
    const a = rad(S.ang[i]);
    const wr = Math.max(S.R * scale, 0.02);
    w.position.set(S.Lr * scale * Math.cos(a), S.Lr * scale * Math.sin(a), wr);
    w.rotation.set(0, 0, a - Math.PI / 2); // axle (local y) radial -> wheel rolls tangentially
    w.scale.setScalar(wr);
  });
}

// ---------- simulation state ----------
let path = buildPath(), k = 0, tSim = 0, lap = 1;
let truth = path[0].slice(), odo = path[0].slice(), phi = [0, 0, 0];
let wCmd = [0, 0, 0], body = [0, 0, 0], world = [0, 0, 0], sat = false;
const rng = la.makeRng(7);
function resetSim() {
  path = buildPath(); k = 0; tSim = 0; lap = 1;
  truth = S.mode === 'path' ? path[0].slice() : [0, 0, 0]; odo = truth.slice();
  trueTrail.clear(); odoTrail.clear(); chart.clear();
  if (pathLine) V.scene.remove(pathLine);
  const pts = path.map((p) => new THREE.Vector3(p[0], p[1], 0.003));
  pathLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints([...pts, pts[0]]), new THREE.LineDashedMaterial({ color: 0x94a3b8, dashSize: 0.05, gapSize: 0.035 }));
  pathLine.computeLineDistances();
  pathLine.visible = S.mode === 'path';
  V.scene.add(pathLine);
}
function step() {
  if (S.mode === 'path') {
    const cur = path[k], nxt = path[(k + 1) % path.length];
    world = [(nxt[0] - cur[0]) / DT, (nxt[1] - cur[1]) / DT, wrap(nxt[2] - cur[2]) / DT];
    if (S.feedback) world = world.map((v, i) => v + S.K * (i === 2 ? wrap(cur[2] - odo[2]) : cur[i] - odo[i]));
    body = la.mv(la.T(la.rotz(odo[2])), world);
    wCmd = ik(body);
  } else if (S.mode === 'vel') {
    body = S.vel.slice(); wCmd = ik(body); world = la.mv(la.rotz(odo[2]), body);
  } else {
    wCmd = S.whl.slice(); body = fk(wCmd); world = la.mv(la.rotz(odo[2]), body);
  }
  const mx = Math.max(...wCmd.map(Math.abs));
  sat = mx > S.wmax;
  const wReal = sat ? wCmd.map((v) => (v * S.wmax) / mx) : wCmd.slice(); // motors saturate
  const wTrue = wReal.map((v) => v * (1 + rng.normal(0, S.slip / 100)));      // wheel slip
  const wMeas = wTrue.map((v) => v + rng.normal(0, S.enc));                   // encoder noise
  const bT = fk(wTrue), bM = fk(S.slip > 0 || S.enc > 0 ? wMeas : wReal);
  const wT = la.mv(la.rotz(truth[2]), bT), wM = la.mv(la.rotz(odo[2]), bM);
  truth = [truth[0] + wT[0] * DT, truth[1] + wT[1] * DT, wrap(truth[2] + wT[2] * DT)];
  odo = [odo[0] + wM[0] * DT, odo[1] + wM[1] * DT, wrap(odo[2] + wM[2] * DT)];
  phi = phi.map((p, i) => p + wTrue[i] * DT);
  tSim += DT;
  if (S.mode === 'path') { k++; if (k >= path.length) { k = 0; lap++; } }
  chart.push(+tSim.toFixed(2), wCmd);
}

// ---------- controls ----------
const P = L.panel;
const gM = ui.group(P, 'Mode');
ui.segmented(gM, { options: [['path', 'Follow path'], ['vel', 'Drive (Vx,Vy,ω)'], ['wheels', 'Wheels (FK)']], value: S.mode, onChange: (v) => { S.mode = v; resetSim(); } });
ui.buttons(gM, [['run', '▶ / ❚❚', () => { S.running = !S.running; }, true], ['rst', 'Restart', () => resetSim()]]);
ui.slider(gM, { label: 'simulation speed', min: 0.1, max: 8, step: 0.1, value: 1, unit: '×', onChange: (v) => { S.simSpeed = v; } });

const gP = ui.group(P, 'Path');
ui.select(gP, { label: 'shape', options: [['circle', 'Circle'], ['rect', 'Rectangle'], ['zigzag', 'Zig-zag (there and back)'], ['f8', 'Figure eight']], value: S.path, onChange: (v) => { S.path = v; resetSim(); } });
ui.select(gP, { label: 'heading', options: [['follow', 'faces the driving direction (exam)'], ['fixed', 'fixed heading (holonomic: slides sideways)']], value: S.heading, onChange: (v) => { S.heading = v; resetSim(); } });
const pr = (lab, key, min, max, step, unit) => ui.slider(gP, { label: lab, min, max, step, value: S[key], unit, onChange: (v) => { S[key] = v; resetSim(); } });
pr('circle radius', 'circleR', 0.2, 2.5, 0.05, 'm');
pr('rectangle width', 'rectW', 0.4, 4, 0.05, 'm'); pr('rectangle height', 'rectH', 0.4, 3, 0.05, 'm');
pr('zig-zag legs', 'zzLegs', 1, 8, 1, ''); pr('zig-zag leg dx', 'zzLen', 0.2, 1.5, 0.05, 'm'); pr('zig-zag amplitude', 'zzAmp', 0.1, 1.5, 0.05, 'm');
pr('figure-eight size', 'f8', 0.3, 2, 0.05, 'm');
pr('driving speed', 'speed', 0.05, 1.5, 0.01, 'm/s'); pr('turn rate (corners)', 'turnRate', 10, 360, 5, '°/s');

const gD = ui.group(P, 'Drive by hand', false);
['Vx (forward)', 'Vy (left)', 'ω (turn)'].forEach((lab, i) => ui.slider(gD, { label: lab, min: i < 2 ? -1 : -3, max: i < 2 ? 1 : 3, step: 0.01, value: S.vel[i], unit: i < 2 ? 'm/s' : 'rad/s', onChange: (v) => { S.vel[i] = v; if (S.mode !== 'vel') { S.mode = 'vel'; } } }));
ui.note(gD, 'Set a body velocity: the panel shows the IK wheel speeds. Pure Vy = sliding sideways, impossible for a car.');
const gW = ui.group(P, 'Wheel speeds by hand (FK)', false);
[0, 1, 2].forEach((i) => ui.slider(gW, { label: `ω${i + 1}`, min: -40, max: 40, step: 0.1, value: S.whl[i], unit: 'rad/s', onChange: (v) => { S.whl[i] = v; if (S.mode !== 'wheels') S.mode = 'wheels'; } }));
ui.note(gW, 'Try ω = (+8, 0, −8): forward. (−6.4, −6.4, −6.4): spin on the spot.');

const gR = ui.group(P, 'Robot geometry + limits', false);
ui.slider(gR, { label: 'wheel radius R', min: 0.01, max: 0.1, step: 0.001, value: +S.R.toFixed(4), unit: 'm', onChange: (v) => { S.R = v; } });
ui.slider(gR, { label: 'centre → wheel L', min: 0.05, max: 0.5, step: 0.001, value: +S.Lr.toFixed(4), unit: 'm', onChange: (v) => { S.Lr = v; } });
const r3 = document.createElement('div'); r3.className = 'row3'; gR.append(r3);
S.ang.forEach((a, i) => ui.numField(r3, { label: `wheel ${i + 1} angle [°]`, value: a, step: 1, onChange: (v) => { S.ang[i] = v; } }));
ui.slider(gR, { label: 'max wheel speed', min: 1, max: 60, step: 0.5, value: S.wmax, unit: 'rad/s', onChange: (v) => { S.wmax = v; } });
ui.note(gR, 'R = 0.027 m and L = 0.172 m are recovered from the lecture FK matrix (slide 21). Wheel angles 60/180/−60° give the lecture J.');

const gN = ui.group(P, 'Real-world effects', false);
ui.slider(gN, { label: 'wheel slip (random)', min: 0, max: 20, step: 0.5, value: 0, unit: '% std', onChange: (v) => { S.slip = v; } });
ui.slider(gN, { label: 'encoder noise', min: 0, max: 3, step: 0.05, value: 0, unit: 'rad/s std', onChange: (v) => { S.enc = v; } });
ui.toggle(gN, { label: 'odometry feedback (P-control, like the Gazebo node)', value: false, onChange: (v) => { S.feedback = v; } });
ui.slider(gN, { label: 'feedback gain K', min: 0, max: 5, step: 0.1, value: S.K, unit: '1/s', onChange: (v) => { S.K = v; } });
ui.note(gN, 'Slip makes the <b>true</b> robot (solid) differ from what <b>odometry</b> believes (light blue). Feedback can only correct what odometry can see.');

const VIS = { frames: true, trails: true, odo: true };
ui.viewToggles(L.card, [
  { label: 'Frames', value: true, onChange: (v) => { VIS.frames = v; } },
  { label: 'Trails', value: true, onChange: (v) => { VIS.trails = v; trueTrail.visible = v; odoTrail.visible = v; } },
  { label: 'Odometry robot', value: true, onChange: (v) => { VIS.odo = v; } },
  { label: 'Bigger robot', value: true, onChange: (v) => { S.vis = v ? 1.6 : 1; } },
  { label: 'Top', action: () => V.view([0.001, -0.001, 5.5], [0, 0, 0]) },
  { label: '3D', action: () => V.view([0.2, -3.6, 2.9], [0, 0, 0]) },
  { label: 'Follow', action: () => { follow = !follow; } },
]);
let follow = false;
const bad = ui.badges(L.badges);

// ---------- readouts ----------
const R = L.readouts;
const rW = ui.rcard(R, 'Wheel speeds (IK output)', 'rad/s, commanded');
const rC = ui.rcard(R, 'Wheel speeds over time', '', true);
rC.innerHTML = '<canvas class="chart"></canvas>';
const chart = new ui.Chart(rC.querySelector('canvas'), { series: [0, 1, 2].map((i) => ({ name: 'ω' + (i + 1), color: ui.SERIES[i] })), yLabel: 'rad/s vs t [s]', window: 400 });
const rJ = ui.rcard(R, 'IK matrix J and FK matrix R·J⁻¹', 'v = J·[Vx, Vy, ω], ωᵢ = vᵢ/R');
const rV = ui.rcard(R, 'Velocities + pose', 'body (robot) frame vs world frame');

L.theory.innerHTML = `
<h2>What is computed</h2>
<div class="eq">wheel i at angle aᵢ, distance L:   vᵢ = (V + ω × rᵢ) · (sin aᵢ, −cos aᵢ) = sin aᵢ·Vx − cos aᵢ·Vy − L·ω
IK:  [v1 v2 v3]ᵀ = J · [Vx Vy ω]ᵀ ,   ωᵢ = vᵢ / R        J = [[ cos30, −cos60, −L], [0, 1, −L], [−cos30, −cos60, −L]]
FK:  [Vx Vy ω]ᵀ = R · J⁻¹ · [ω1 ω2 ω3]ᵀ                    (slide 21: 0.0156 / −0.009 / 0.018 / −0.0524)
each step:  world velocity from the path → body = Rz(θ)ᵀ·world → IK → FK → world = Rz(θ)·body → pose += world·Δt</div>
<p><b>Why rotate?</b> J is fixed to the robot, so it needs body-frame velocities. <b>Why is the odometry exact without slip?</b> FK is the exact inverse of IK. With slip the real wheels do something else: odometry drifts, and the robot needs feedback from another sensor (or SLAM, Task 5) to stay on the path.</p>
<p><b>Heading:</b> on curves the heading is the tangent; at corners the robot turns on the spot, then drives straight. With "fixed heading" it keeps facing one way and slides sideways, which only a holonomic robot can do. <b>Wheel limit:</b> if a wheel would exceed its maximum speed, all three are scaled down together (the direction is kept, the robot gets slower) and the red ghost shows where it should be.</p>`;

// ---------- frame loop ----------
let acc = 0;
resetSim();
V.onFrame((dt) => {
  if (S.running) {
    acc += dt * S.simSpeed;
    let n = 0;
    while (acc >= DT && n < 200) { step(); acc -= DT; n++; }
    if (n) chart.draw();
  }
  // draw
  layoutRobot(robot, truth, S.vis);
  layoutRobot(odoBot, odo, S.vis);
  odoBot.visible = VIS.odo && (S.slip > 0 || S.enc > 0);
  robot.userData.wheels.forEach((w, i) => { w.userData.rim.rotation.y = -phi[i]; });
  const goal = S.mode === 'path' ? path[k] : null;
  ghostBot.visible = sat && !!goal;
  if (ghostBot.visible) layoutRobot(ghostBot, goal, S.vis);
  bodyFrame.position.set(truth[0], truth[1], 0.02 + 0.13 * S.Lr * S.vis); bodyFrame.rotation.set(0, 0, truth[2]);
  bodyFrame.visible = VIS.frames; worldFrame.visible = VIS.frames;
  wheelFrames.forEach((f, i) => {
    const a = rad(S.ang[i]) + truth[2];
    f.position.set(truth[0] + S.Lr * S.vis * Math.cos(a), truth[1] + S.Lr * S.vis * Math.sin(a), 0.06 * S.vis);
    f.rotation.set(0, 0, a - Math.PI / 2); // x = rolling direction, y = axle (outward)
    f.visible = VIS.frames;
    wLabels[i].position.set(truth[0] + 1.6 * S.Lr * S.vis * Math.cos(a), truth[1] + 1.6 * S.Lr * S.vis * Math.sin(a), 0.12);
    wLabels[i].visible = VIS.frames;
  });
  if (VIS.trails) { trueTrail.add([truth[0], truth[1], 0.006], 0.004); odoTrail.add([odo[0], odo[1], 0.008], 0.004); }
  if (follow) { V.controls.target.set(truth[0], truth[1], 0); }

  // readouts (throttled)
  if ((frameN++ & 3) !== 0) return;
  const J = Jmat(), Fk = la.inv(J) ? la.mscale(la.inv(J), S.R) : la.zeros(3, 3);
  const round = la.sub(fk(ik(body)), body);
  const drift = Math.hypot(truth[0] - odo[0], truth[1] - odo[1]);
  const pathErr = goal ? Math.hypot(truth[0] - goal[0], truth[1] - goal[1]) : 0;
  bad.set([
    { t: S.mode === 'path' ? `Path · lap ${lap} · t = ${tSim.toFixed(1)} s` : S.mode === 'vel' ? 'Driving by hand (IK)' : 'Wheel speeds by hand (FK)' },
    sat && { t: `Wheel limit ${S.wmax} rad/s hit: motors saturated (red ghost = where it should be)`, cls: 'bad' },
    (S.slip > 0 || S.enc > 0) && { t: `Odometry drift: ${(drift * 1000).toFixed(0)} mm`, cls: drift > 0.05 ? 'warn' : '' },
  ]);
  rW.innerHTML = ui.barsHTML(wCmd.map((v, i) => ({ k: 'ω' + (i + 1), v, d: 2, hot: Math.abs(v) > S.wmax })), Math.max(S.wmax, ...wCmd.map(Math.abs)))
    + `<dl class="kv" style="margin-top:8px"><dt>limit</dt><dd>±${S.wmax} rad/s</dd><dt>rim speeds R·ω</dt><dd>[${wCmd.map((v) => (v * S.R).toFixed(3)).join(', ')}] m/s</dd></dl>`
    + `<div class="check ${la.norm(round) < 1e-9 ? '' : 'bad'}">${la.norm(round) < 1e-9 ? '✓' : '✗'} FK(IK(v)) = v (error ${la.norm(round).toExponential(1)})</div>`;
  rJ.innerHTML = '<p class="note" style="margin-bottom:4px">J (IK)</p>' + ui.matHTML(J, { rows: ['w1', 'w2', 'w3'], cols: ['Vx', 'Vy', 'ω'], d: 4 })
    + '<p class="note" style="margin:8px 0 4px">R·J⁻¹ (FK)</p>' + ui.matHTML(Fk, { rows: ['Vx', 'Vy', 'ω'], cols: ['ω1', 'ω2', 'ω3'], d: 4 })
    + `<dl class="kv" style="margin-top:8px"><dt>R</dt><dd>${S.R.toFixed(4)} m</dd><dt>L</dt><dd>${S.Lr.toFixed(4)} m</dd><dt>det J</dt><dd>${la.det3(J).toFixed(4)}</dd></dl>`;
  rV.innerHTML = ui.matHTML([[...body.slice(0, 2), body[2]], [...world.slice(0, 2), world[2]]], { rows: ['body (robot)', 'world'], cols: ['Vx / ẋ [m/s]', 'Vy / ẏ [m/s]', 'ω [rad/s]'], d: 3 })
    + ui.matHTML([[truth[0], truth[1], deg(truth[2])], [odo[0], odo[1], deg(odo[2])], goal ? [goal[0], goal[1], deg(wrap(goal[2]))] : [NaN, NaN, NaN]], { rows: ['true pose', 'odometry', 'path pose'], cols: ['x [m]', 'y [m]', 'θ [°]'], d: 3 })
    + `<dl class="kv" style="margin-top:8px"><dt>distance to path pose</dt><dd>${(pathErr * 1000).toFixed(1)} mm</dd><dt>odometry drift</dt><dd>${(drift * 1000).toFixed(1)} mm</dd></dl>`;
});
let frameN = 0;
