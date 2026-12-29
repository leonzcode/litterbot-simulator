// Small shared helpers: seeded random numbers, 2D geometry, a spatial hash.
export function rng(seed) { // mulberry32
  let a = seed >>> 0;
  const f = () => { a |= 0; a = (a + 0x6D2B79F5) | 0; let t = Math.imul(a ^ (a >>> 15), 1 | a); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
  f.range = (lo, hi) => lo + (hi - lo) * f();
  f.int = (lo, hi) => Math.floor(lo + (hi - lo + 1) * f());
  f.pick = (arr) => arr[Math.floor(f() * arr.length)];
  f.normal = () => { let u = 0, v = 0; while (u === 0) u = f(); while (v === 0) v = f(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); };
  f.weighted = (items, w) => { const s = w.reduce((a, b) => a + b, 0); let r = f() * s; for (let i = 0; i < items.length; i++) { r -= w[i]; if (r <= 0) return items[i]; } return items[items.length - 1]; };
  return f;
}
export const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
export const lerp = (a, b, t) => a + (b - a) * t;
export const wrapAngle = (a) => { a = (a + Math.PI) % (2 * Math.PI); if (a < 0) a += 2 * Math.PI; return a - Math.PI; };
export const hypot = Math.hypot;
// distance from point to segment, with the parameter along it
export function segDist(px, pz, ax, az, bx, bz) {
  const dx = bx - ax, dz = bz - az; const l2 = dx * dx + dz * dz || 1e-12;
  let t = ((px - ax) * dx + (pz - az) * dz) / l2; t = t < 0 ? 0 : t > 1 ? 1 : t;
  const qx = ax + dx * t, qz = az + dz * t; return { d: Math.hypot(px - qx, pz - qz), t, qx, qz };
}
// ray (ox,oz)+t(dx,dz) against a circle; returns t or Infinity
export function rayCircle(ox, oz, dx, dz, cx, cz, r) {
  const fx = ox - cx, fz = oz - cz; const b = fx * dx + fz * dz; const c = fx * fx + fz * fz - r * r;
  const disc = b * b - c; if (disc < 0) return Infinity; const s = Math.sqrt(disc); const t1 = -b - s; if (t1 > 0) return t1; const t2 = -b + s; return t2 > 0 ? t2 : Infinity;
}
export function raySeg(ox, oz, dx, dz, ax, az, bx, bz) {
  const ex = bx - ax, ez = bz - az; const den = dx * ez - dz * ex; if (Math.abs(den) < 1e-12) return Infinity;
  const t = ((ax - ox) * ez - (az - oz) * ex) / den; const u = ((ax - ox) * dz - (az - oz) * dx) / den;
  return t > 0 && u >= 0 && u <= 1 ? t : Infinity;
}
// uniform grid of items with an (x,z) position and a radius, for neighbour queries
export class Grid {
  constructor(cell = 4) { this.cell = cell; this.map = new Map(); }
  key(ix, iz) { return ix * 73856093 ^ iz * 19349663; }
  add(item, x, z, r = 0) {
    const c = this.cell; const x0 = Math.floor((x - r) / c), x1 = Math.floor((x + r) / c), z0 = Math.floor((z - r) / c), z1 = Math.floor((z + r) / c);
    for (let i = x0; i <= x1; i++) for (let j = z0; j <= z1; j++) { const k = this.key(i, j); let a = this.map.get(k); if (!a) this.map.set(k, a = []); a.push(item); }
  }
  query(x, z, r, out = new Set()) {
    const c = this.cell; const x0 = Math.floor((x - r) / c), x1 = Math.floor((x + r) / c), z0 = Math.floor((z - r) / c), z1 = Math.floor((z + r) / c);
    for (let i = x0; i <= x1; i++) for (let j = z0; j <= z1; j++) { const a = this.map.get(this.key(i, j)); if (a) for (const it of a) out.add(it); }
    return out;
  }
  remove(item) { for (const a of this.map.values()) { const i = a.indexOf(item); if (i >= 0) a.splice(i, 1); } }
}
// polyline helpers (points as [x, z])
export function polyLength(pts) { let s = 0; for (let i = 1; i < pts.length; i++) s += Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]); return s; }
export function resample(pts, step, closed = false) {
  const P = closed ? [...pts, pts[0]] : pts; const out = [P[0].slice()]; let carry = 0;
  for (let i = 1; i < P.length; i++) { let [ax, az] = P[i - 1]; const [bx, bz] = P[i]; let seg = Math.hypot(bx - ax, bz - az); let pos = step - carry;
    while (pos <= seg) { const t = pos / seg; out.push([ax + (bx - ax) * t, az + (bz - az) * t]); pos += step; } carry = seg - (pos - step); }
  if (closed && out.length > 1 && Math.hypot(out[0][0] - out[out.length - 1][0], out[0][1] - out[out.length - 1][1]) < step * 0.5) out.pop();
  return out;
}
export function offsetPolyline(pts, d, closed = false) { // left offset (positive d to the left of travel, x east z south)
  const n = pts.length; const out = [];
  for (let i = 0; i < n; i++) { const a = pts[closed ? (i - 1 + n) % n : Math.max(0, i - 1)], b = pts[closed ? (i + 1) % n : Math.min(n - 1, i + 1)];
    let tx = b[0] - a[0], tz = b[1] - a[1]; const l = Math.hypot(tx, tz) || 1; tx /= l; tz /= l; out.push([pts[i][0] + tz * d, pts[i][1] - tx * d]); }
  return out;
}
export function nearestOnPolyline(pts, x, z, closed = false) {
  let best = { d: Infinity, i: 0, t: 0, qx: 0, qz: 0, s: 0 }; let acc = 0; const n = pts.length; const m = closed ? n : n - 1;
  for (let i = 0; i < m; i++) { const a = pts[i], b = pts[(i + 1) % n]; const r = segDist(x, z, a[0], a[1], b[0], b[1]); const L = Math.hypot(b[0] - a[0], b[1] - a[1]);
    if (r.d < best.d) best = { d: r.d, i, t: r.t, qx: r.qx, qz: r.qz, s: acc + r.t * L }; acc += L; }
  return best;
}
export const fmt = (v, d = 2) => (v === null || v === undefined || !Number.isFinite(v)) ? '-' : v.toFixed(d);
// whether OpenStreetMap's street server failed to answer this computer in time within the last day (kept by the browser)
export function overpassSlow(set) {
  try { if (set !== undefined) { if (set) localStorage.setItem('lbsim_ov_slow', String(Date.now())); else localStorage.removeItem('lbsim_ov_slow'); }
    return Date.now() - +(localStorage.getItem('lbsim_ov_slow') || 0) < 864e5; } catch { return false; }
}
