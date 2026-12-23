// Moves the joints of the model and the eyes behind it. Units: cm and degrees.
// rig.json is measured from the CAD model: joint axes in the stand pose, the points
// that can touch the floor, and the servo angles and body tilt of every pose.
const rig = await (await fetch(new URL('rig.json', import.meta.url))).json();
const L = window.landmark, calm = matchMedia('(prefers-reduced-motion: reduce)'), D = Math.PI / 180;

// --- small matrix kit: 3x4 rows [r r r t] ------------------------------------
const mul = (a, b) => { const o = Array(12); for (let r = 0; r < 3; r++) for (let c = 0; c < 4; c++) o[r * 4 + c] = a[r * 4] * b[c] + a[r * 4 + 1] * b[4 + c] + a[r * 4 + 2] * b[8 + c] + (c === 3 ? a[r * 4 + 3] : 0); return o; };
const put = (m, p) => [0, 4, 8].map(i => m[i] * p[0] + m[i + 1] * p[1] + m[i + 2] * p[2] + m[i + 3]);
const move = (x, y, z) => [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z];
function turn([px, py, pz], [x, y, z], deg) {
  const c = Math.cos(deg * D), s = Math.sin(deg * D), k = 1 - c;
  const m = [c + x * x * k, x * y * k - z * s, x * z * k + y * s, 0, y * x * k + z * s, c + y * y * k, y * z * k - x * s, 0, z * x * k - y * s, z * y * k + x * s, c + z * z * k, 0];
  const q = put(m, [px, py, pz]); m[3] = px - q[0]; m[7] = py - q[1]; m[11] = pz - q[2]; return m;
}
const lean = v => { const a = Math.hypot(...v); return a < 1e-6 ? move(0, 0, 0) : turn([0, 0, 0], v.map(x => x / a), a / D); };

// --- state: 8 joint angles, body tilt, how far the parts are pulled apart ------
const zero = { a: Array(8).fill(0), tilt: [0, 0, 0] };
const now = { a: [...zero.a], tilt: [0, 0, 0], lift: 0, apart: 0 };
let from = null, to = { ...zero, lift: 0, apart: 0 }, t0 = 0, span = 1, loop = null, beat = 0, running = false, tickN = 0;
const ease = t => t < .5 ? 4 * t ** 3 : 1 - (2 - 2 * t) ** 3 / 2;
const copy = s => ({ a: [...s.a], tilt: [...s.tilt], lift: s.lift, apart: s.apart });

function place(name, m) {
  const l = L.layers[name]; if (!l?.group) return;
  const k = .001; l.group.matrixAutoUpdate = false;
  l.group.matrix.set(m[0] * k, m[1] * k, m[2] * k, m[3], m[4] * k, m[5] * k, m[6] * k, m[7], m[8] * k, m[9] * k, m[10] * k, m[11], 0, 0, 0, 1);
  l.group.matrixWorldNeedsUpdate = true;
}
function apply() {
  const tilt = lean(now.tilt), links = rig.legs.map((g, i) => { const hip = turn(...g.hip, now.a[i * 2]); return { hip, foot: mul(hip, turn(...g.knee, now.a[i * 2 + 1])) }; });
  // The lowest toe or belly point rests on the floor.
  let low = Infinity; for (const p of rig.belly) low = Math.min(low, put(tilt, p)[2]);
  rig.legs.forEach((g, i) => { const m = mul(tilt, links[i].foot); for (const p of g.toes) low = Math.min(low, put(m, p)[2]); });
  const body = mul(move(0, 0, -low + now.apart * 4), tilt), x = now.apart;
  place('frame', body); place('screws', body); place('electronics', body); place('shell', mul(body, move(0, 0, now.lift * 5.2 + x * 4.5)));
  rig.legs.forEach((g, i) => {
    const [hx, hy] = g.hip[0], sx = Math.sign(hx), sy = Math.sign(hy), out = d => move(sx * d, sy * d, 0);
    place('hip_' + g.id, body);
    const f = mul(mul(body, out(x * 1.7)), links[i].hip), t = mul(mul(body, mul(out(x * 3.9), move(0, 0, -x * 1.2))), links[i].foot);
    place('femur_' + g.id, f); place(`femur_${g.id}_kit`, f); place('foot_' + g.id, t); place(`foot_${g.id}_kit`, t);
  });
  // A closed cut plane that changes every frame asks the engine for fresh shadows.
  const s = L.layers.frame; if (s.cutGoal >= 1e5) s.cutGoal = s.planes[1].constant = 1e5 + (tickN++ % 1000);
  L.wake();
}
function frame(t) {
  running = false; let k = Math.min((t - t0) / span, 1); if (calm.matches) k = 1;
  const e = ease(Math.max(k, 0)), mix = (a, b) => a + (b - a) * e;
  now.a = from.a.map((v, i) => mix(v, to.a[i])); now.tilt = from.tilt.map((v, i) => mix(v, to.tilt[i])); now.lift = mix(from.lift, to.lift); now.apart = mix(from.apart, to.apart);
  apply();
  if (k < 1) return run();
  if (loop && !calm.matches && !document.documentElement.classList.contains('past')) { beat = (beat + 1) % loop.length; aim(loop[beat][0], loop[beat][1]); }
}
const run = () => { if (!running) { running = true; requestAnimationFrame(frame); } };
function aim(goal, ms) { from = copy(now); to = { ...to, ...goal }; t0 = performance.now(); span = ms; run(); }

const P = rig.poses, only = (name, i, deg) => { const a = [...P[name].a]; a[i] = deg; return { a, tilt: P[name].tilt }; };
const acts = {
  walk: [0, 1, 2, 3].map(i => [P['walk' + i], 300]),
  wave: [[P.wave, 380], [only('wave', 1, 135), 380]],
  pushup: [[P.pushup, 650], [P.stand, 650]],
  knee: [[only('stand', 3, 70), 1300], [P.stand, 1300]],
};
function act(name, extra = {}) {
  loop = null; beat = 0; const base = { lift: 0, apart: 0, ...extra }, list = acts[name];
  aim({ ...(list ? list[0][0] : P[name]), ...base }, 950);
  if (list) loop = list;
  document.querySelectorAll('[data-pose]').forEach(b => b.setAttribute('aria-pressed', b.dataset.pose === name));
}

// --- eyes: two shapes on a coarse pixel grid, like the display on its face -----
const cv = document.getElementById('eyes'), g = cv.getContext('2d'), eye = { shape: 'open', lid: 1, x: 0, y: 0, tx: 0, ty: 0, strong: 1, color: '255,255,255' };
const feel = { stand: 'open', rest: 'shut', wave: 'happy', bow: 'happy', pushup: 'effort', crab: 'wide', shrug: 'uneven', dead: 'cross', walk: 'open' };
function inside(shape, u, v, side) { // u, v in -1..1
  const a = Math.abs(u), r = (h, w = 1) => a <= w && Math.abs(v) <= h && !(a > w - .16 && Math.abs(v) > h - .1);
  switch (shape) {
    case 'happy': { const d = Math.hypot(u, (v - .35) * 1.25); return v < .35 && d < 1.02 && d > .58; }
    case 'shut': return v > .3 && v < .5 && a < 1;
    case 'wide': return r(1, 1) && !(Math.abs(u) < .34 && Math.abs(v) < .24);
    case 'effort': return a < 1 && Math.abs(v - .1 + side * u * .28) < .2;
    case 'uneven': return side < 0 ? r(1) : a <= 1 && v > 0 && v < .62;
    case 'cross': return Math.abs(v) < .78 && (Math.abs(u - v * 1.1) < .24 || Math.abs(u + v * 1.1) < .24);
    default: return r(1);
  }
}
let drawn = '';
function eyes() {
  const w = innerWidth, h = innerHeight, wide = w > 860, c = Math.max(6, Math.round((wide ? h : w) / (wide ? 74 : 52)));
  const key = [w, h, eye.shape, eye.lid.toFixed(2), Math.round(eye.x * 40), Math.round(eye.y * 40), eye.strong, eye.color].join(); if (key === drawn) return; drawn = key;
  if (cv.width !== w || cv.height !== h) { cv.width = w; cv.height = h; }
  g.clearRect(0, 0, w, h); if (!eye.strong) return; g.fillStyle = `rgba(${eye.color},${eye.strong})`;
  const cx = w * (wide ? .67 : .5), cy = h * (wide ? .3 : .19), gap = wide ? 15 : 12, ew = wide ? 7 : 6, eh = wide ? 13 : 10, dx = Math.round(eye.x * 3), dy = Math.round(eye.y * 2);
  for (const side of [-1, 1]) for (let i = -ew; i <= ew; i++) for (let j = -eh; j <= eh; j++) {
    const v = j / eh / Math.max(eye.lid, .08); if (Math.abs(v) > 1.001 || !inside(eye.shape, i / ew, v, side)) continue;
    g.fillRect(Math.round(cx + (side * gap + i + dx) * c), Math.round(cy + (j + dy) * c), c - 1, c - 1);
  }
}
function blink() {
  if (calm.matches || document.hidden || !['open', 'wide', 'uneven'].includes(eye.shape)) return; const t = performance.now();
  const f = n => { const k = (n - t) / 220; eye.lid = k >= 1 ? 1 : Math.max(.08, Math.abs(1 - 2 * k)); eyes(); if (k < 1) requestAnimationFrame(f); }; requestAnimationFrame(f);
}
setInterval(blink, 3800);
let looking = false;
function look() { looking = false; const d = [eye.tx - eye.x, eye.ty - eye.y]; eye.x += d[0] * .14; eye.y += d[1] * .14; eyes(); if (Math.hypot(...d) > .01) { looking = true; requestAnimationFrame(look); } }
addEventListener('pointermove', e => { if (calm.matches || e.pointerType === 'touch') return; eye.tx = e.clientX / innerWidth * 2 - 1.34; eye.ty = e.clientY / innerHeight * 2 - .7; if (!looking) { looking = true; requestAnimationFrame(look); } }, { passive: true });
addEventListener('resize', eyes);
function mood(shape, strong, color) { eye.shape = shape; if (strong !== undefined) eye.strong = strong; if (color) eye.color = color; eye.lid = 1; eyes(); }

// --- the page --------------------------------------------------------------------
function enter(v) { act(v.pose ?? 'stand', { lift: v.lift ?? 0, apart: v.apart ?? 0 }); mood(v.face ?? 'open', v.eyes ?? .5, v.eyeColor ?? '255,255,255'); }
mood('open', .62);
if (L) {
  addEventListener('chapter', e => enter(e.detail.view));
  document.querySelectorAll('[data-pose]').forEach(b => b.addEventListener('click', () => { act(b.dataset.pose); mood(feel[b.dataset.pose]); }));
  // Layers arrive one by one: place each as soon as it is there.
  // A part that fails to download is asked for again, up to four times.
  const all = Object.values(L.layers), step = () => [...document.querySelectorAll('[data-view]')].findIndex(n => n.classList.contains('on'));
  let tries = 0, again = 0;
  const wait = setInterval(() => {
    apply(); if (all.every(l => l.group)) return clearInterval(wait);
    const lost = all.filter(l => l.state === 'failed'); if (!lost.length || performance.now() < again) return;
    if (tries++ >= 4) return clearInterval(wait);
    again = performance.now() + 700 * tries; for (const l of lost) l.state = 'idle'; L.enter(Math.max(step(), 0));
  }, 60);
  addEventListener('scroll', () => { if (loop && !running && !document.documentElement.classList.contains('past')) aim(loop[beat][0], loop[beat][1]); }, { passive: true });
  enter(JSON.parse((document.querySelector('[data-view].on') ?? document.querySelector('[data-view]')).dataset.view));
  window.sesame = { now, act, rig, apply };
}
