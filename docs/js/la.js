// la.js - tiny linear algebra on plain JS arrays (row-major)
// vectors = [a, b, c], matrices = [[...], [...]]

export const deg = (r) => (r * 180) / Math.PI;
export const rad = (d) => (d * Math.PI) / 180;
export const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
export const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

export function zeros(r, c) {
  const M = [];
  for (let i = 0; i < r; i++) M.push(new Array(c).fill(0));
  return M;
}
export function eye(n) {
  const M = zeros(n, n);
  for (let i = 0; i < n; i++) M[i][i] = 1;
  return M;
}
export function T(A) {
  const r = A.length, c = A[0].length, B = zeros(c, r);
  for (let i = 0; i < r; i++) for (let j = 0; j < c; j++) B[j][i] = A[i][j];
  return B;
}
export function mul(A, B) {
  const r = A.length, n = B.length, c = B[0].length, C = zeros(r, c);
  for (let i = 0; i < r; i++) {
    const Ai = A[i], Ci = C[i];
    for (let k = 0; k < n; k++) {
      const a = Ai[k];
      if (a === 0) continue;
      const Bk = B[k];
      for (let j = 0; j < c; j++) Ci[j] += a * Bk[j];
    }
  }
  return C;
}
export function mv(A, v) {
  const r = A.length, out = new Array(r).fill(0);
  for (let i = 0; i < r; i++) {
    let s = 0;
    const Ai = A[i];
    for (let j = 0; j < v.length; j++) s += Ai[j] * v[j];
    out[i] = s;
  }
  return out;
}
export const add = (a, b) => a.map((x, i) => x + b[i]);
export const sub = (a, b) => a.map((x, i) => x - b[i]);
export const scale = (a, s) => a.map((x) => x * s);
export const dot = (a, b) => a.reduce((s, x, i) => s + x * b[i], 0);
export const norm = (a) => Math.sqrt(dot(a, a));
export const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
export const madd = (A, B) => A.map((r, i) => r.map((x, j) => x + B[i][j]));
export const msub = (A, B) => A.map((r, i) => r.map((x, j) => x - B[i][j]));
export const mscale = (A, s) => A.map((r) => r.map((x) => x * s));

export function rotx(t) {
  const c = Math.cos(t), s = Math.sin(t);
  return [[1, 0, 0], [0, c, -s], [0, s, c]];
}
export function roty(t) {
  const c = Math.cos(t), s = Math.sin(t);
  return [[c, 0, s], [0, 1, 0], [-s, 0, c]];
}
export function rotz(t) {
  const c = Math.cos(t), s = Math.sin(t);
  return [[c, -s, 0], [s, c, 0], [0, 0, 1]];
}
export function rot2(t) {
  const c = Math.cos(t), s = Math.sin(t);
  return [[c, -s], [s, c]];
}

// 4x4 homogeneous helpers
export function hom(R, p) {
  return [
    [R[0][0], R[0][1], R[0][2], p[0]],
    [R[1][0], R[1][1], R[1][2], p[1]],
    [R[2][0], R[2][1], R[2][2], p[2]],
    [0, 0, 0, 1],
  ];
}
export const Rof = (H) => [H[0].slice(0, 3), H[1].slice(0, 3), H[2].slice(0, 3)];
export const pof = (H) => [H[0][3], H[1][3], H[2][3]];

// Craig (modified) DH: Rx(alpha) Dx(a) Rz(theta) Dz(d)
export function dhCraig(alpha, a, d, theta) {
  const ca = Math.cos(alpha), sa = Math.sin(alpha), ct = Math.cos(theta), st = Math.sin(theta);
  return [
    [ct, -st, 0, a],
    [st * ca, ct * ca, -sa, -sa * d],
    [st * sa, ct * sa, ca, ca * d],
    [0, 0, 0, 1],
  ];
}

// solve A x = b (Gaussian elimination, partial pivoting). returns null if singular
export function solve(A, b) {
  const n = b.length;
  const M = A.map((r, i) => [...r, b[i]]);
  for (let col = 0; col < n; col++) {
    let piv = col, best = Math.abs(M[col][col]);
    for (let r = col + 1; r < n; r++) {
      const v = Math.abs(M[r][col]);
      if (v > best) { best = v; piv = r; }
    }
    if (best < 1e-300) return null;
    if (piv !== col) { const t = M[piv]; M[piv] = M[col]; M[col] = t; }
    const Mc = M[col], p = Mc[col];
    for (let r = col + 1; r < n; r++) {
      const Mr = M[r], f = Mr[col] / p;
      if (f === 0) continue;
      for (let k = col; k <= n; k++) Mr[k] -= f * Mc[k];
    }
  }
  const x = new Array(n).fill(0);
  for (let i = n - 1; i >= 0; i--) {
    let s = M[i][n];
    for (let k = i + 1; k < n; k++) s -= M[i][k] * x[k];
    x[i] = s / M[i][i];
  }
  return x;
}
export function inv(A) {
  const n = A.length, I = eye(n), cols = [];
  for (let j = 0; j < n; j++) {
    const x = solve(A, I.map((r) => r[j]));
    if (!x) return null;
    cols.push(x);
  }
  return T(cols);
}
export function det3(A) {
  return (
    A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) -
    A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) +
    A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0])
  );
}
// eigenvalues of a symmetric matrix (Jacobi). used for singular values / condition numbers
export function eigSym(A) {
  const n = A.length, a = A.map((r) => r.slice());
  for (let sweep = 0; sweep < 60; sweep++) {
    let off = 0;
    for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) off += a[i][j] * a[i][j];
    if (off < 1e-22) break;
    for (let p = 0; p < n; p++) for (let q = p + 1; q < n; q++) {
      if (Math.abs(a[p][q]) < 1e-300) continue;
      const th = (a[q][q] - a[p][p]) / (2 * a[p][q]);
      const t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1));
      const c = 1 / Math.sqrt(t * t + 1), s = t * c;
      for (let k = 0; k < n; k++) {
        const akp = a[k][p], akq = a[k][q];
        a[k][p] = c * akp - s * akq;
        a[k][q] = s * akp + c * akq;
      }
      for (let k = 0; k < n; k++) {
        const apk = a[p][k], aqk = a[q][k];
        a[p][k] = c * apk - s * aqk;
        a[q][k] = s * apk + c * aqk;
      }
    }
  }
  return a.map((r, i) => r[i]).sort((x, y) => y - x);
}
// singular values of any matrix (sqrt of eig of A A^T or A^T A, the smaller one)
export function svals(A) {
  const AAt = A.length <= A[0].length ? mul(A, T(A)) : mul(T(A), A);
  return eigSym(AAt).map((v) => Math.sqrt(Math.max(0, v)));
}

// seeded random numbers (mulberry32) + normal (Box-Muller)
export function makeRng(seed) {
  let s = seed >>> 0;
  const uni = () => {
    s = (s + 0x6d2b79f5) >>> 0;
    let t = s;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  let spare = null;
  const normal = (mu = 0, sd = 1) => {
    if (spare !== null) { const v = spare; spare = null; return mu + sd * v; }
    let u = 0, v = 0;
    while (u === 0) u = uni();
    v = uni();
    const r = Math.sqrt(-2 * Math.log(u));
    spare = r * Math.sin(2 * Math.PI * v);
    return mu + sd * r * Math.cos(2 * Math.PI * v);
  };
  return { uni, normal };
}
