// ui.js - shared page chrome + control widgets + readout formatting + small charts

export const REPO = 'https://github.com/pverma-builds/robotics-final-exam';

const TASKS = [
  ['index.html', 'Overview'],
  ['task1.html', '1 · iSoRA statics'],
  ['task2.html', '2 · UR3 dynamics'],
  ['task3.html', '3 · Omni robot'],
  ['task4.html', '4 · Delta robot'],
  ['task5.html', '5 · Graph SLAM'],
];

// ---------- theme ----------
function applyTheme(t) {
  if (t) document.documentElement.setAttribute('data-theme', t);
  else document.documentElement.removeAttribute('data-theme');
}
try { applyTheme(localStorage.getItem('theme')); } catch (e) { /* private mode */ }
export function isDark() {
  const t = document.documentElement.getAttribute('data-theme');
  if (t) return t === 'dark';
  return window.matchMedia('(prefers-color-scheme: dark)').matches;
}
const themeListeners = [];
export function onTheme(fn) { themeListeners.push(fn); }
window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => themeListeners.forEach((f) => f()));

// ---------- header + footer ----------
export function chrome(active, codePath) {
  const top = document.createElement('header');
  top.className = 'topbar';
  top.innerHTML = `
    <a class="brand" href="index.html"><span class="logo">R</span><span>Robotics · Final Exam</span></a>
    <nav class="nav">${TASKS.map(([h, t]) => `<a href="${h}" class="${h === active ? 'active' : ''}">${t}</a>`).join('')}</nav>
    <div class="top-actions">
      <a class="icon-btn" href="${REPO}${codePath ? '/tree/main/' + codePath : ''}" target="_blank" rel="noopener" title="Source code on GitHub">
        <svg width="15" height="15" viewBox="0 0 16 16" fill="currentColor" aria-hidden="true"><path d="M8 0C3.58 0 0 3.58 0 8c0 3.54 2.29 6.53 5.47 7.59.4.07.55-.17.55-.38 0-.19-.01-.82-.01-1.49-2.01.37-2.53-.49-2.69-.94-.09-.23-.48-.94-.82-1.13-.28-.15-.68-.52-.01-.53.63-.01 1.08.58 1.23.82.72 1.21 1.87.87 2.33.66.07-.52.28-.87.51-1.07-1.78-.2-3.64-.89-3.64-3.95 0-.87.31-1.59.82-2.15-.08-.2-.36-1.02.08-2.12 0 0 .67-.21 2.2.82.64-.18 1.32-.27 2-.27.68 0 1.36.09 2 .27 1.53-1.04 2.2-.82 2.2-.82.44 1.1.16 1.92.08 2.12.51.56.82 1.27.82 2.15 0 3.07-1.87 3.75-3.65 3.95.29.25.54.73.54 1.48 0 1.07-.01 1.93-.01 2.2 0 .21.15.46.55.38A8.013 8.013 0 0016 8c0-4.42-3.58-8-8-8z"/></svg>
        <span>Code</span></a>
      <button class="icon-btn" id="themeBtn" title="Light / dark">◐</button>
    </div>`;
  document.body.prepend(top);
  top.querySelector('#themeBtn').onclick = () => {
    const next = isDark() ? 'light' : 'dark';
    applyTheme(next);
    try { localStorage.setItem('theme', next); } catch (e) { /* ignore */ }
    themeListeners.forEach((f) => f());
  };
  const foot = document.createElement('footer');
  foot.innerHTML = `MA060050 Robotics · Skoltech · Final exam 2026 · interactive versions of the Python solutions ·
    <a href="${REPO}" target="_blank" rel="noopener">source on GitHub</a>`;
  document.body.append(foot);
}

// ---------- widgets ----------
export function group(panel, title, open = true) {
  const d = document.createElement('details');
  d.className = 'group';
  d.open = open;
  d.innerHTML = `<summary>${title}</summary><div class="body"></div>`;
  panel.append(d);
  return d.querySelector('.body');
}

// slider + typed number. the typed number may go OUTSIDE the slider range on purpose (shows ghosts)
export function slider(parent, { label, min, max, step = 0.01, value, unit = '', onChange, allowOutside = true }) {
  const w = document.createElement('div');
  w.className = 'ctl';
  w.innerHTML = `<label>${label}<span class="unit">${unit}</span></label>
    <input type="range" min="${min}" max="${max}" step="${step}" value="${value}">
    <input type="number" step="${step}" value="${value}">`;
  parent.append(w);
  const r = w.querySelector('input[type=range]'), n = w.querySelector('input[type=number]');
  let v = value;
  const fire = () => onChange && onChange(v);
  r.addEventListener('input', () => { v = +r.value; n.value = r.value; fire(); });
  n.addEventListener('input', () => {
    if (n.value === '' || isNaN(+n.value)) return;
    v = +n.value;
    if (!allowOutside) v = Math.min(+r.max, Math.max(+r.min, v));
    r.value = String(v);
    fire();
  });
  return {
    el: w,
    get: () => v,
    set: (x, silent = false) => {
      v = x;
      r.value = String(x);
      n.value = String(+(+x).toFixed(4));
      if (!silent) fire();
    },
    setRange: (a, b) => { r.min = a; r.max = b; },
    flag: (bad) => w.classList.toggle('bad', !!bad),
  };
}

export function numField(parent, { label, value, step = 0.01, onChange }) {
  const f = document.createElement('label');
  f.className = 'field';
  f.innerHTML = `<span>${label}</span><input type="number" step="${step}" value="${value}">`;
  parent.append(f);
  const inp = f.querySelector('input');
  inp.addEventListener('input', () => { if (inp.value !== '' && !isNaN(+inp.value)) onChange && onChange(+inp.value); });
  return { el: f, get: () => +inp.value, set: (x) => { inp.value = String(x); } };
}

export function select(parent, { label, options, value, onChange }) {
  const f = document.createElement('label');
  f.className = 'field';
  f.innerHTML = `<span>${label}</span><select>${options.map(([v, t]) => `<option value="${v}">${t}</option>`).join('')}</select>`;
  parent.append(f);
  const s = f.querySelector('select');
  s.value = value;
  s.addEventListener('change', () => onChange && onChange(s.value));
  return { el: f, get: () => s.value, set: (x) => { s.value = x; } };
}

export function toggle(parent, { label, value, onChange }) {
  const f = document.createElement('label');
  f.className = 'toggle';
  f.innerHTML = `<span>${label}</span><input type="checkbox" ${value ? 'checked' : ''}>`;
  parent.append(f);
  const c = f.querySelector('input');
  c.addEventListener('change', () => onChange && onChange(c.checked));
  return { el: f, get: () => c.checked, set: (x) => { c.checked = x; } };
}

export function segmented(parent, { options, value, onChange }) {
  const s = document.createElement('div');
  s.className = 'seg';
  s.innerHTML = options.map(([v, t]) => `<button data-v="${v}">${t}</button>`).join('');
  parent.append(s);
  let cur = value;
  const paint = () => s.querySelectorAll('button').forEach((b) => b.classList.toggle('on', b.dataset.v === cur));
  s.querySelectorAll('button').forEach((b) => b.addEventListener('click', () => { cur = b.dataset.v; paint(); onChange && onChange(cur); }));
  paint();
  return { el: s, get: () => cur, set: (x) => { cur = x; paint(); } };
}

export function buttons(parent, list) {
  const d = document.createElement('div');
  d.className = 'btns';
  parent.append(d);
  const out = {};
  for (const [key, text, fn, primary] of list) {
    const b = document.createElement('button');
    b.className = 'btn' + (primary ? ' primary' : '');
    b.textContent = text;
    b.addEventListener('click', fn);
    d.append(b);
    out[key] = b;
  }
  return out;
}

export function note(parent, html) {
  const p = document.createElement('p');
  p.className = 'note';
  p.innerHTML = html;
  parent.append(p);
  return p;
}

// view toolbar toggle buttons (top-right of the 3D view)
export function viewToggles(card, list) {
  const bar = document.createElement('div');
  bar.className = 'view-toolbar';
  card.append(bar);
  for (const t of list) {
    const b = document.createElement('button');
    b.className = 'tbtn' + (t.value ? ' on' : '');
    b.textContent = t.label;
    b.title = t.title || '';
    b.addEventListener('click', () => {
      if (t.action) { t.action(); return; }
      t.value = !t.value;
      b.classList.toggle('on', t.value);
      t.onChange(t.value);
    });
    bar.append(b);
  }
  return bar;
}

// ---------- readout formatting ----------
export function fmt(x, d = 3) {
  if (x === null || x === undefined || Number.isNaN(x)) return '—';
  if (Math.abs(x) < 0.5 * Math.pow(10, -d)) x = 0;
  return x.toFixed(d);
}
export function matHTML(M, { rows, cols, d = 3, hot } = {}) {
  let h = '<div class="mat-wrap"><table class="mat">';
  if (cols) h += '<thead><tr>' + (rows ? '<th></th>' : '') + cols.map((c) => `<th>${c}</th>`).join('') + '</tr></thead>';
  h += '<tbody>';
  M.forEach((r, i) => {
    h += '<tr>' + (rows ? `<th>${rows[i]}</th>` : '');
    r.forEach((x, j) => {
      const cls = hot && hot(i, j, x) ? 'hot' : x < 0 ? 'neg' : '';
      h += `<td class="${cls}">${fmt(x, d)}</td>`;
    });
    h += '</tr>';
  });
  return h + '</tbody></table></div>';
}
export function statsHTML(items) {
  return '<div class="big">' + items.map((s) => `<div class="stat"><div class="k">${s.k}</div><div class="v ${s.cls || ''}">${s.v}</div></div>`).join('') + '</div>';
}
// horizontal +/- bars around a centre line
export function barsHTML(items, maxAbs) {
  return '<div class="bars">' + items.map((it) => {
    const m = maxAbs || Math.max(1e-9, ...items.map((t) => Math.abs(t.v)));
    const f = Math.min(1, Math.abs(it.v) / m) * 50;
    const left = it.v >= 0 ? 50 : 50 - f;
    return `<div class="bar ${it.hot ? 'hot' : ''}"><span>${it.k}</span><div class="track"><div class="mid"></div>
      <div class="fill" style="left:${left}%;width:${f}%;${it.color ? 'background:' + it.color : ''}"></div></div>
      <span class="val">${fmt(it.v, it.d ?? 3)}</span></div>`;
  }).join('') + '</div>';
}

// ---------- small line chart on a canvas ----------
export class Chart {
  constructor(canvas, { series, yLabel = '', window = 300, logY = false }) {
    this.c = canvas;
    this.series = series; // [{name, color}]
    this.data = series.map(() => []);
    this.x = [];
    this.window = window;
    this.yLabel = yLabel;
    this.logY = logY;
    this.markers = [];
    onTheme(() => this.draw());
    new ResizeObserver(() => this.draw()).observe(canvas);
  }
  clear() { this.data = this.series.map(() => []); this.x = []; this.draw(); }
  push(x, values) {
    this.x.push(x);
    values.forEach((v, i) => this.data[i].push(v));
    if (this.window && this.x.length > this.window) { this.x.shift(); this.data.forEach((d) => d.shift()); }
  }
  setAll(x, data) { this.x = x; this.data = data; this.draw(); }
  draw() {
    const c = this.c, dpr = Math.min(2, window.devicePixelRatio || 1);
    const W = c.clientWidth, H = c.clientHeight;
    if (!W || !H) return;
    c.width = W * dpr; c.height = H * dpr;
    const g = c.getContext('2d');
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    const css = getComputedStyle(document.documentElement);
    const muted = css.getPropertyValue('--faint').trim(), border = css.getPropertyValue('--border').trim();
    g.clearRect(0, 0, W, H);
    const L = 46, R = 8, Tp = 8, B = 20;
    const tf = (v) => (this.logY ? Math.log10(Math.max(v, 1e-12)) : v);
    let lo = Infinity, hi = -Infinity;
    this.data.forEach((d) => d.forEach((v) => { if (isFinite(v)) { const t = tf(v); lo = Math.min(lo, t); hi = Math.max(hi, t); } }));
    if (!isFinite(lo)) { lo = -1; hi = 1; }
    if (hi - lo < 1e-9) { hi += 0.5; lo -= 0.5; }
    const pad = (hi - lo) * 0.08; lo -= pad; hi += pad;
    const n = this.x.length;
    const x0 = n ? this.x[0] : 0, x1 = n ? this.x[n - 1] : 1;
    const X = (x) => L + ((x - x0) / Math.max(1e-9, x1 - x0)) * (W - L - R);
    const Y = (v) => Tp + (1 - (tf(v) - lo) / (hi - lo)) * (H - Tp - B);
    g.strokeStyle = border; g.lineWidth = 1; g.fillStyle = muted; g.font = '10.5px Inter, sans-serif';
    for (let k = 0; k <= 4; k++) {
      const t = lo + ((hi - lo) * k) / 4, y = Tp + (1 - k / 4) * (H - Tp - B);
      g.beginPath(); g.moveTo(L, y); g.lineTo(W - R, y); g.stroke();
      const lab = this.logY ? '1e' + t.toFixed(1) : Math.abs(t) >= 100 ? t.toFixed(0) : t.toFixed(2);
      g.fillText(lab, 4, y + 3);
    }
    if (!this.logY && lo < 0 && hi > 0) { g.strokeStyle = muted; g.beginPath(); g.moveTo(L, Y(0)); g.lineTo(W - R, Y(0)); g.stroke(); }
    g.fillText(this.yLabel, L, H - 5);
    this.series.forEach((s, i) => {
      const d = this.data[i];
      if (!d.length) return;
      g.strokeStyle = s.color; g.lineWidth = 1.6; g.beginPath();
      d.forEach((v, k) => { const px = X(this.x[k]), py = Y(v); k ? g.lineTo(px, py) : g.moveTo(px, py); });
      g.stroke();
      if (s.dots) { g.fillStyle = s.color; d.forEach((v, k) => { g.beginPath(); g.arc(X(this.x[k]), Y(v), 2.2, 0, 7); g.fill(); }); }
    });
    // legend
    let lx = W - R - 4;
    g.font = '11px Inter, sans-serif';
    [...this.series].reverse().forEach((s) => {
      const w = g.measureText(s.name).width;
      lx -= w + 18;
      g.fillStyle = s.color; g.fillRect(lx, 6, 9, 9);
      g.fillStyle = muted; g.fillText(s.name, lx + 12, 14);
    });
  }
}

export const SERIES = ['#2563eb', '#e5484d', '#30a46c', '#f59e0b', '#8b5cf6', '#06b6d4'];

// ---------- page layout: intro + 3D view + control panel + readout cards + theory ----------
export function layout({ page, code, kicker, title, text, chips = [], legend = '', hint = 'drag = rotate · right-drag = pan · scroll = zoom' }) {
  chrome(page, code);
  const main = document.createElement('main');
  main.className = 'page';
  main.innerHTML = `
    <section class="intro">
      <div><div class="kicker">${kicker}</div><h1>${title}</h1><p>${text}</p></div>
      <div class="chips">${chips.map((c) => `<span class="chip">${c}</span>`).join('')}</div>
    </section>
    <section class="workspace">
      <div class="card viewport-card">
        <div class="view" id="view"></div>
        <div class="view-overlay" id="badges"></div>
        ${legend ? `<div class="legend-box">${legend}</div>` : ''}
        <div class="hint">${hint}</div>
      </div>
      <aside class="card panel" id="panel"></aside>
    </section>
    <section class="readouts" id="readouts"></section>
    <section class="card theory" id="theory"></section>`;
  document.querySelector('header').after(main);
  return {
    view: main.querySelector('#view'),
    card: main.querySelector('.viewport-card'),
    badges: main.querySelector('#badges'),
    panel: main.querySelector('#panel'),
    readouts: main.querySelector('#readouts'),
    theory: main.querySelector('#theory'),
  };
}

// readout card: returns the body element to fill with innerHTML
export function rcard(parent, title, sub = '', wide = false) {
  const c = document.createElement('div');
  c.className = 'card rcard' + (wide ? ' wide' : '');
  c.innerHTML = `<h3><span>${title}</span><small>${sub}</small></h3><div class="rb"></div>`;
  parent.append(c);
  return c.querySelector('.rb');
}

// status badges in the top-left of the 3D view
export function badges(el) {
  return {
    set(list) {
      el.innerHTML = list.filter(Boolean).map((b) => `<div class="badge ${b.cls || ''}">${b.t}</div>`).join('');
    },
  };
}

export function legendItem(color, text) {
  return `<span><span class="sw" style="background:${color}"></span>${text}</span>`;
}

export function pageHTML(title) {
  return title;
}
