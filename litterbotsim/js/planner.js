// Path planning: a local occupancy grid round the robot (what the map allows plus what the sensors
// have seen), A* over it, then pure pursuit with a speed limit from the stopping distance.
import { clamp, wrapAngle } from './util.js?v=13';
import { ASSUME } from './robot.js?v=13';

// keep-out round an obstacle: a hard core (its radius + the robot's half width) and a soft band beyond it
export const PLAN = { cell: 0.2, size: 30, robotR: 0.45, hardR: 0.36, margin: 0.15, pedPredict: 1.5, edgeCost: 2.0, lookahead: 0.9, hz: 5 };

export class Planner {
  constructor(world) {
    this.world = world; this.N = Math.round(PLAN.size / PLAN.cell);
    const n = this.N * this.N; this.cost = new Float32Array(n); this.block = new Uint8Array(n); this.dist = new Float32Array(n);
    this.g = new Float32Array(n); this.from = new Int32Array(n); this.closed = new Uint8Array(n); this.heap = new Heap(n);
    this.ox = 0; this.oz = 0; this.path = null; this.stats = { expanded: 0, ms: 0, len: 0, ok: false, cells: n };
  }
  idx(x, z) { const i = Math.floor((x - this.ox) / PLAN.cell), j = Math.floor((z - this.oz) / PLAN.cell); return i < 0 || j < 0 || i >= this.N || j >= this.N ? -1 : j * this.N + i; }
  centre(k) { return [this.ox + (k % this.N + 0.5) * PLAN.cell, this.oz + (Math.floor(k / this.N) + 0.5) * PLAN.cell]; }
  // build the grid centred on (x, z)
  build(x, z, sensed, peds, robot, ignore) {
    const N = this.N, c = PLAN.cell; this.ox = x - PLAN.size / 2; this.oz = z - PLAN.size / 2; const W = this.world;
    const bl = this.block; const cost = this.cost;
    for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) { const s = W.surfaceAt(this.ox + (i + 0.5) * c, this.oz + (j + 0.5) * c); const k = j * N + i; bl[k] = s.drivable ? 0 : 1; cost[k] = s.cost || 1; }
    const stamp = (ox, oz, r) => { const rr = r + PLAN.robotR + PLAN.margin; const i0 = Math.floor((ox - rr - this.ox) / c), i1 = Math.floor((ox + rr - this.ox) / c), j0 = Math.floor((oz - rr - this.oz) / c), j1 = Math.floor((oz + rr - this.oz) / c);
      for (let j = Math.max(0, j0); j <= Math.min(N - 1, j1); j++) for (let i = Math.max(0, i0); i <= Math.min(N - 1, i1); i++) { const cx = this.ox + (i + 0.5) * c, cz = this.oz + (j + 0.5) * c; const d = Math.hypot(cx - ox, cz - oz); if (d < r + PLAN.hardR) bl[j * N + i] = 4; else if (d < rr && bl[j * N + i] !== 4) bl[j * N + i] = 2; } };
    // distance to the nearest map edge (two-pass chamfer), so the robot keeps to the middle and away from curbs
    const D = this.dist; const INF = 1e6; for (let k = 0; k < N * N; k++) D[k] = bl[k] ? 0 : INF;
    const d1 = c, d2 = c * Math.SQRT2;
    for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) { const k = j * N + i; if (!D[k]) continue; let v = D[k]; if (i > 0) v = Math.min(v, D[k - 1] + d1); if (j > 0) { v = Math.min(v, D[k - N] + d1); if (i > 0) v = Math.min(v, D[k - N - 1] + d2); if (i < N - 1) v = Math.min(v, D[k - N + 1] + d2); } D[k] = v; }
    for (let j = N - 1; j >= 0; j--) for (let i = N - 1; i >= 0; i--) { const k = j * N + i; if (!D[k]) continue; let v = D[k]; if (i < N - 1) v = Math.min(v, D[k + 1] + d1); if (j < N - 1) { v = Math.min(v, D[k + N] + d1); if (i < N - 1) v = Math.min(v, D[k + N + 1] + d2); if (i > 0) v = Math.min(v, D[k + N - 1] + d2); } D[k] = v; }
    for (let k = 0; k < N * N; k++) { if (!bl[k] && D[k] < PLAN.robotR) bl[k] = 3; else if (!bl[k]) cost[k] += PLAN.edgeCost * Math.max(0, 1 - (D[k] - PLAN.robotR) / 0.5); }
    for (const o of sensed) { if (ignore && ignore(o)) continue; stamp(o.x, o.z, o.r); }
    for (const p of peds) { stamp(p.x, p.z, p.r); stamp(p.x + p.vx * PLAN.pedPredict, p.z + p.vz * PLAN.pedPredict, p.r); }
    this.builtAt = { x, z };
  }
  free(x, z) { const k = this.idx(x, z); return k >= 0 && !this.block[k]; }
  nearestFree(x, z, maxR = 3) { if (this.free(x, z)) return [x, z]; for (let r = PLAN.cell; r <= maxR; r += PLAN.cell) for (let a = 0; a < 16; a++) { const t = a / 16 * Math.PI * 2; const px = x + Math.cos(t) * r, pz = z + Math.sin(t) * r; if (this.free(px, pz)) return [px, pz]; } return null; }
  astar(sx, sz, gx, gz) {
    const t0 = performance.now(); const N = this.N; let s = this.idx(sx, sz), goal = this.idx(gx, gz);
    if (s < 0 || goal < 0) { this.stats.ok = false; return null; }
    // a start inside an inflated cell (the robot is already close to something): allow leaving it
    const startBlocked = this.block[s];
    this.g.fill(Infinity); this.closed.fill(0); this.heap.clear(); this.g[s] = 0; this.from[s] = -1; const gi = goal % N, gj = Math.floor(goal / N);
    const h = (k) => Math.hypot(k % N - gi, Math.floor(k / N) - gj) * PLAN.cell; this.heap.push(s, h(s)); let exp = 0;
    const nb = [[1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1], [1, 1, Math.SQRT2], [-1, 1, Math.SQRT2], [1, -1, Math.SQRT2], [-1, -1, Math.SQRT2]];
    while (this.heap.size) {
      const k = this.heap.pop(); if (this.closed[k]) continue; this.closed[k] = 1; exp++; if (k === goal) break;
      const i = k % N, j = Math.floor(k / N);
      for (const [di, dj, w] of nb) { const ni = i + di, nj = j + dj; if (ni < 0 || nj < 0 || ni >= N || nj >= N) continue; const q = nj * N + ni;
        if (this.block[q] && !(startBlocked && this.g[k] < 1.0 && (this.block[q] === 2 || this.block[q] === 3))) continue; // leaving a start that is already too close: soft cells only
        const ng = this.g[k] + w * PLAN.cell * this.cost[q]; if (ng < this.g[q]) { this.g[q] = ng; this.from[q] = k; this.heap.push(q, ng + h(q)); } }
    }
    this.stats.expanded = exp; this.stats.ms = performance.now() - t0;
    if (!this.closed[goal]) { this.stats.ok = false; return null; }
    const cells = []; for (let k = goal; k !== -1; k = this.from[k]) cells.push(this.centre(k)); cells.reverse(); cells[cells.length - 1] = [gx, gz];
    const path = this.shortcut(cells); this.stats.ok = true; this.stats.len = path.reduce((s, p, i) => i ? s + Math.hypot(p[0] - path[i - 1][0], p[1] - path[i - 1][1]) : 0, 0); this.stats.cost = this.g[goal];
    return path;
  }
  lineFree(a, b) { const L = Math.hypot(b[0] - a[0], b[1] - a[1]); const n = Math.ceil(L / (PLAN.cell * 0.5)); for (let i = 1; i < n; i++) { const t = i / n; const k = this.idx(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t); if (k < 0 || this.block[k] || this.cost[k] > 1.6) return false; } return true; }
  shortcut(p) { if (p.length < 3) return p; const out = [p[0]]; let i = 0; while (i < p.length - 1) { let j = p.length - 1; while (j > i + 1 && !this.lineFree(p[i], p[j])) j--; out.push(p[j]); i = j; }
    // resample to 0.25 m for smooth following
    const r = [out[0]]; for (let k = 1; k < out.length; k++) { const a = out[k - 1], b = out[k]; const L = Math.hypot(b[0] - a[0], b[1] - a[1]); const n = Math.max(1, Math.ceil(L / 0.25)); for (let q = 1; q <= n; q++) r.push([a[0] + (b[0] - a[0]) * q / n, a[1] + (b[1] - a[1]) * q / n]); } return r; }
}

// pure pursuit: steer to a point a lookahead ahead on the path; speed from curvature, clearance and the goal
export function pursue(robot, path, opts) {
  const out = { v: 0, w: 0, idx: 0, target: null, why: 'no path', dStop: 0, vLimit: {} };
  if (!path || path.length < 2) return out;
  let best = 0, bd = Infinity; for (let i = 0; i < path.length; i++) { const d = Math.hypot(path[i][0] - robot.x, path[i][1] - robot.z); if (d < bd) { bd = d; best = i; } }
  const Ld = opts.lookahead ?? PLAN.lookahead; let t = best; while (t < path.length - 1 && Math.hypot(path[t][0] - robot.x, path[t][1] - robot.z) < Ld) t++;
  const tg = path[t]; out.idx = best; out.target = tg;
  const ang = wrapAngle(Math.atan2(tg[0] - robot.x, tg[1] - robot.z) - robot.heading);
  let remain = 0; for (let i = best; i < path.length - 1; i++) remain += Math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1]); remain += bd;
  const vCap = opts.vMax ?? ASSUME.vCruise; const A = ASSUME;
  // stopping distance limit: v t_react + v^2 / (2 a_brake) <= free distance ahead - margin
  const free = Math.max(0, (opts.freeAhead ?? 99) - 0.35); const vFree = Math.max(0, -A.aBrake * A.tReact + Math.sqrt((A.aBrake * A.tReact) ** 2 + 2 * A.aBrake * free));
  const vGoal = opts.stopAtEnd === false ? vCap : Math.sqrt(2 * 0.5 * Math.max(0, remain - (opts.stopShort ?? 0)));
  const curv = 2 * Math.sin(ang) / Math.max(0.3, Math.hypot(tg[0] - robot.x, tg[1] - robot.z));
  const vCurv = Math.sqrt(0.35 * 9.81 * 0.3 / Math.max(Math.abs(curv), 0.01)); // lateral accel <= 0.1 g (comfort, tipping margin)
  out.vLimit = { cap: vCap, free: vFree, goal: vGoal, curve: vCurv };
  let v = Math.min(vCap, vFree, vGoal, vCurv);
  if (Math.abs(ang) > 1.0) { v = 0; out.why = 'turning on the spot'; } else out.why = v === vFree ? 'stopping distance' : v === vGoal ? 'slowing for the goal' : v === vCurv ? 'curve' : 'cruise';
  out.v = v; out.w = clamp(Math.abs(ang) > 1.0 ? Math.sign(ang) * 1.2 : 2.2 * ang, -1.4, 1.4);
  out.remain = remain; out.ang = ang; out.dStop = v * A.tReact + v * v / (2 * A.aBrake); out.free = free; out.curv = curv;
  return out;
}

class Heap { // binary min-heap of (key, priority)
  constructor(n) { this.k = new Int32Array(n * 4); this.p = new Float32Array(n * 4); this.size = 0; }
  clear() { this.size = 0; }
  push(key, pri) { if (this.size >= this.k.length) return; let i = this.size++; this.k[i] = key; this.p[i] = pri; while (i > 0) { const par = (i - 1) >> 1; if (this.p[par] <= this.p[i]) break; this.swap(i, par); i = par; } }
  pop() { const top = this.k[0]; const last = --this.size; this.k[0] = this.k[last]; this.p[0] = this.p[last]; let i = 0;
    for (;;) { const l = i * 2 + 1, r = l + 1; let m = i; if (l < this.size && this.p[l] < this.p[m]) m = l; if (r < this.size && this.p[r] < this.p[m]) m = r; if (m === i) break; this.swap(i, m); i = m; } return top; }
  swap(a, b) { const k = this.k[a]; this.k[a] = this.k[b]; this.k[b] = k; const p = this.p[a]; this.p[a] = this.p[b]; this.p[b] = p; }
}
