// viewer.js - shared three.js scene: Z-up world, orbit camera, soft lights, floor grid,
// tiny RGB coordinate frames, trails, red ghost material, arrows
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { isDark, onTheme } from './ui.js';

THREE.Object3D.DEFAULT_UP.set(0, 0, 1); // robotics convention: Z up

export function createViewer(el, { cam = [1.2, -1.4, 1.0], target = [0, 0, 0.3], floorZ = 0, grid = 2, gridStep = 0.1, near = 0.005, far = 200 } = {}) {
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.0;
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  el.append(renderer.domElement);

  const scene = new THREE.Scene();
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;

  const camera = new THREE.PerspectiveCamera(40, 1, near, far);
  camera.position.set(...cam);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(...target);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.update();

  scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8f99, 0.55));
  const sun = new THREE.DirectionalLight(0xffffff, 1.6);
  sun.position.set(grid * 0.8, -grid * 0.6, grid * 1.6);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  const sc = sun.shadow.camera;
  sc.left = -grid; sc.right = grid; sc.top = grid; sc.bottom = -grid; sc.near = 0.01; sc.far = grid * 6;
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.01;
  sun.target.position.set(target[0], target[1], floorZ);
  scene.add(sun, sun.target);

  // floor: shadow catcher + grid
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(grid * 4, grid * 4), new THREE.ShadowMaterial({ opacity: 0.18 }));
  floor.position.z = floorZ;
  floor.receiveShadow = true;
  scene.add(floor);
  let gridObj = null;
  const makeGrid = () => {
    if (gridObj) scene.remove(gridObj);
    const n = Math.round((grid * 2) / gridStep);
    const dark = isDark();
    gridObj = new THREE.GridHelper(grid * 2, n, dark ? 0x3a414d : 0xc3c9d2, dark ? 0x232832 : 0xdde1e7);
    gridObj.rotation.x = Math.PI / 2;
    gridObj.position.z = floorZ + 0.0005;
    gridObj.material.transparent = true;
    gridObj.material.opacity = 0.85;
    scene.add(gridObj);
  };
  makeGrid();
  onTheme(makeGrid);

  const resize = () => {
    const w = el.clientWidth, h = el.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    renderer.domElement.style.width = w + 'px';
    renderer.domElement.style.height = h + 'px';
    camera.aspect = w / h;
    camera.fov = w / h < 1 ? Math.min(75, 40 / Math.pow(w / h, 0.8)) : 40; // tall views (phones): widen
    camera.updateProjectionMatrix();
  };
  new ResizeObserver(resize).observe(el);
  resize();

  const tickers = [];
  const clock = new THREE.Clock();
  renderer.setAnimationLoop(() => {
    const dt = Math.min(0.1, clock.getDelta());
    tickers.forEach((f) => f(dt));
    controls.update();
    renderer.render(scene, camera);
  });

  return {
    THREE, scene, camera, renderer, controls, floor,
    onFrame: (f) => tickers.push(f),
    setFloor: (z) => { floor.position.z = z; if (gridObj) gridObj.position.z = z + 0.0005; sun.target.position.z = z; },
    view: (pos, tgt) => { camera.position.set(...pos); controls.target.set(...tgt); controls.update(); },
  };
}

// ---------- materials ----------
export const mat = {
  metal: (c = 0xb8bec8, r = 0.32) => new THREE.MeshStandardMaterial({ color: c, metalness: 0.75, roughness: r }),
  paint: (c, r = 0.45) => new THREE.MeshStandardMaterial({ color: c, metalness: 0.1, roughness: r }),
  dark: () => new THREE.MeshStandardMaterial({ color: 0x2b2f36, metalness: 0.3, roughness: 0.55 }),
  ghost: () => new THREE.MeshStandardMaterial({ color: 0xff2a2a, emissive: 0x7a0000, transparent: true, opacity: 0.32, depthWrite: false, roughness: 0.6 }),
  glow: (c) => new THREE.MeshBasicMaterial({ color: c }),
};

// paint every mesh of an object with one material (used to make red ghosts from a real model)
export function ghostify(obj, m = mat.ghost()) {
  obj.traverse((o) => { if (o.isMesh) { o.material = m; o.castShadow = false; o.receiveShadow = false; o.renderOrder = 5; } });
  return obj;
}
export function shadows(obj, cast = true, recv = true) {
  obj.traverse((o) => { if (o.isMesh) { o.castShadow = cast; o.receiveShadow = recv; } });
  return obj;
}

// ---------- tiny RGB coordinate frame (X red, Y green, Z blue), visible through parts ----------
const AX = [0xe5484d, 0x30a46c, 0x3e63dd];
export function frameAxes(size = 0.05, { see = true, thick = 0.035 } = {}) {
  const g = new THREE.Group();
  const r = size * thick;
  for (let k = 0; k < 3; k++) {
    const m = new THREE.MeshBasicMaterial({ color: AX[k], depthTest: !see, transparent: true, opacity: 0.95 });
    const shaft = new THREE.Mesh(new THREE.CylinderGeometry(r, r, size * 0.78, 8), m);
    const tip = new THREE.Mesh(new THREE.ConeGeometry(r * 2.6, size * 0.22, 10), m);
    shaft.position.y = size * 0.39;
    tip.position.y = size * 0.89;
    const a = new THREE.Group();
    a.add(shaft, tip);
    if (k === 0) a.rotation.z = -Math.PI / 2;
    if (k === 2) a.rotation.x = Math.PI / 2;
    shaft.renderOrder = tip.renderOrder = 20;
    g.add(a);
  }
  const dot = new THREE.Mesh(new THREE.SphereGeometry(r * 1.6, 10, 8), new THREE.MeshBasicMaterial({ color: 0x777777, depthTest: !see }));
  dot.renderOrder = 20;
  g.add(dot);
  return g;
}

// set an Object3D from a 4x4 row-major array (our maths) -> three.js
export function setPose(obj, H) {
  const m = new THREE.Matrix4();
  m.set(H[0][0], H[0][1], H[0][2], H[0][3], H[1][0], H[1][1], H[1][2], H[1][3], H[2][0], H[2][1], H[2][2], H[2][3], 0, 0, 0, 1);
  obj.matrixAutoUpdate = false;
  obj.matrix.copy(m);
  obj.matrixWorldNeedsUpdate = true;
}

// ---------- trail of a moving point (ring buffer line) ----------
export class Trail {
  constructor(scene, { max = 3000, color = 0x7c3aed, opacity = 0.9 } = {}) {
    this.max = max;
    this.pos = new Float32Array(max * 3);
    this.n = 0;
    this.geo = new THREE.BufferGeometry();
    this.geo.setAttribute('position', new THREE.BufferAttribute(this.pos, 3));
    this.geo.setDrawRange(0, 0);
    this.line = new THREE.Line(this.geo, new THREE.LineBasicMaterial({ color, transparent: true, opacity }));
    this.line.frustumCulled = false;
    scene.add(this.line);
    this.last = null;
  }
  add(p, minStep = 1e-4) {
    if (this.last && Math.hypot(p[0] - this.last[0], p[1] - this.last[1], p[2] - this.last[2]) < minStep) return;
    if (this.n >= this.max) { this.pos.copyWithin(0, 3); this.n = this.max - 1; }
    this.pos.set(p, this.n * 3);
    this.n++;
    this.last = p.slice();
    this.geo.setDrawRange(0, this.n);
    this.geo.attributes.position.needsUpdate = true;
    this.geo.computeBoundingSphere();
  }
  clear() { this.n = 0; this.last = null; this.geo.setDrawRange(0, 0); }
  set visible(v) { this.line.visible = v; }
}

// static polyline (for desired paths)
export function polyline(points, color = 0x94a3b8, { dashed = false, opacity = 0.9, closed = false } = {}) {
  const pts = points.map((p) => new THREE.Vector3(...p));
  if (closed && pts.length) pts.push(pts[0].clone());
  const geo = new THREE.BufferGeometry().setFromPoints(pts);
  const m = dashed
    ? new THREE.LineDashedMaterial({ color, dashSize: 0.01, gapSize: 0.008, transparent: true, opacity })
    : new THREE.LineBasicMaterial({ color, transparent: true, opacity });
  const l = new THREE.Line(geo, m);
  if (dashed) l.computeLineDistances();
  return l;
}

// ---------- arrow made of meshes (looks better than ArrowHelper) ----------
export class Arrow {
  constructor(color = 0xf59e0b, radius = 0.006) {
    this.g = new THREE.Group();
    const m = new THREE.MeshStandardMaterial({ color, emissive: color, emissiveIntensity: 0.25, roughness: 0.4 });
    this.shaft = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, 1, 12), m);
    this.head = new THREE.Mesh(new THREE.ConeGeometry(radius * 2.6, radius * 7, 16), m);
    this.g.add(this.shaft, this.head);
    this.r = radius;
  }
  // from point p, along vector v (world units)
  set(p, v) {
    const len = Math.hypot(v[0], v[1], v[2]);
    this.g.visible = len > 1e-6;
    if (!this.g.visible) return;
    const head = Math.min(this.r * 7, len * 0.5);
    const dir = new THREE.Vector3(v[0] / len, v[1] / len, v[2] / len);
    this.g.position.set(...p);
    this.g.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
    this.shaft.scale.set(1, len - head, 1);
    this.shaft.position.set(0, (len - head) / 2, 0);
    this.head.scale.set(1, head / (this.r * 7), 1);
    this.head.position.set(0, len - head / 2, 0);
  }
}

// cylinder between two points
export function strut(a, b, radius, material) {
  const m = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, 1, 20), material);
  m.castShadow = true;
  placeStrut(m, a, b);
  return m;
}
export function placeStrut(m, a, b) {
  const v = new THREE.Vector3(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
  const len = v.length();
  m.visible = len > 1e-9;
  if (!m.visible) return;
  m.position.set((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2);
  m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), v.normalize());
  m.scale.set(1, len, 1);
}

// small text label sprite
export function label(text, { size = 0.03, color = '#5d6573' } = {}) {
  const c = document.createElement('canvas');
  const g = c.getContext('2d');
  g.font = '600 48px Inter, sans-serif';
  const w = g.measureText(text).width + 16;
  c.width = w; c.height = 64;
  g.font = '600 48px Inter, sans-serif';
  g.fillStyle = color;
  g.fillText(text, 8, 48);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: t, depthTest: false, transparent: true }));
  s.scale.set((size * w) / 64, size, 1);
  s.renderOrder = 30;
  return s;
}

export { THREE };
