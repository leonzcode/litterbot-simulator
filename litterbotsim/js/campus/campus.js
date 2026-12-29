// One campus in the world: its baked data, its ground, and its buildings (columbia.js or mit.js, built with kit.js), put
// into the frame Earth Drive's world uses. The simulator's world_earth.js calls it; a test page can use it alone.
import * as THREE from 'three';
import { Kit, M, orient } from './kit.js?v=13';
import { fetchGround, CLS } from './ground.js?v=13';
import { CAMPUSES } from './places.js?v=13';
const V = 12, sleep = (ms) => new Promise(r => setTimeout(r, ms));
const A = 6378137.0, F = 1 / 298.257223563, E2 = F * (2 - F), RAD = Math.PI / 180;

export class Campus {
  // everything downloaded: ground, map data and the building module
  static async load(id, opts = {}) { const c = new Campus(); c.id = id; const o = CAMPUSES[id], base = new URL(`../../campus/${id}/`, import.meta.url).href; c.lat = o.lat; c.lon = o.lon; c.opts = opts; const s = Math.sin(o.lat * RAD), N = A / Math.sqrt(1 - E2 * s * s), Mm = A * (1 - E2) / Math.pow(1 - E2 * s * s, 1.5); c.kx = RAD * N * Math.cos(o.lat * RAD); c.kz = RAD * Mm;
    const [ground, osm, mod] = await Promise.all([fetchGround(base, V), fetch(base + 'osm.json?v=' + V).then(r => { if (!r.ok) throw new Error('campus map ' + r.status); return r.json(); }), id === 'mit' ? import('./mit.js?v=13') : import('./columbia.js?v=13')]); c.ground = ground; c.osm = osm; c.mod = mod; c._outlines(); c.off = [0, 0]; c.h = 0; return c; }
  local(lat, lon) { return [(lon - this.lon) * this.kx, -(lat - this.lat) * this.kz]; }
  _outlines() { const N = new Map(), W = new Map(), R = new Map(); for (const e of this.osm.elements) { if (e.type === 'node') N.set(e.id, e); else if (e.type === 'way') { if (!W.has(e.id) || e.tags) W.set(e.id, e); } else R.set(e.id, e); } this.N = N; this.W = W; this.R = R; }
  // ---------- what the building modules use ----------
  // the mapped outline of a building (OpenStreetMap way or relation number) in the campus's metres, the outside on the left hand
  ring(id) { const pts = (ids) => { const p = ids.map(i => this.N.get(i)).filter(Boolean).map(n => this.local(n.lat, n.lon)); if (p.length > 1 && Math.hypot(p[0][0] - p[p.length - 1][0], p[0][1] - p[p.length - 1][1]) < 0.01) p.pop(); return p; }; const w = this.W.get(id); if (w) return orient(pts(w.nodes)); const r = this.R.get(id); if (!r) throw new Error('campus: no outline ' + id); let ways = r.members.filter(m => m.role !== 'inner').map(m => this.W.get(m.ref)).filter(Boolean).map(q => q.nodes.slice()), cur = ways.shift(), g = 0; while (cur[0] !== cur[cur.length - 1] && g++ < 99) { const e = cur[cur.length - 1], k = ways.findIndex(q => q[0] === e || q[q.length - 1] === e); if (k < 0) break; const q = ways.splice(k, 1)[0]; if (q[0] !== e) q.reverse(); cur = cur.concat(q.slice(1)); } return orient(pts(cur)); }
  holes(id) { const r = this.R.get(id); return r ? r.members.filter(m => m.role === 'inner').map(m => this.W.get(m.ref)).filter(Boolean).map(w => orient(w.nodes.map(i => this.N.get(i)).filter(Boolean).map(n => this.local(n.lat, n.lon)).slice(0, -1))) : []; }
  tags(id) { const w = this.W.get(id) || this.R.get(id); return (w && w.tags) || {}; }
  // the real elevation of the ground (m); under a building, what the lidar's ground is carried across to
  g(x, z) { const y = this.ground.y(x, z); return y === null ? this.ground.meta.y0 : y; }
  // the lowest and highest ground along a ring, a metre outside it
  span(ring, d = 1) { const r = orient(ring); let a = Infinity, b = -Infinity; r.forEach((p, i) => { const q = r[(i + 1) % r.length], L = Math.hypot(q[0] - p[0], q[1] - p[1]); for (let s = 0; s <= L; s += 2) { const x = p[0] + (q[0] - p[0]) * s / (L || 1) + (q[1] - p[1]) / (L || 1) * d, z = p[1] + (q[1] - p[1]) * s / (L || 1) - (q[0] - p[0]) / (L || 1) * d, y = this.ground.y(x, z); if (y !== null) { a = Math.min(a, y); b = Math.max(b, y); } } }); return [a, b]; }
  // ---------- building it ----------
  async build(say = () => {}, renderer = null) {
    const g = this.group = new THREE.Group(); g.name = 'campus'; const K = this.kit = new Kit({ low: !!this.opts.low }), mod = this.mod, G = mod.GROUND || {}; this.modelled = new Set(mod.MODELLED || []); g.add(this.ground.build(G)); let t = performance.now(); const breathe = async () => { if (performance.now() - t > 24) { await sleep(0); t = performance.now(); } };
    this.skipSteps = new Set(mod.OWN_STEPS || []); K.begin('steps'); for (const s of this.ground.meta.steps) if (!this.skipSteps.has(s.id)) this._steps(K, s); K.end(); await breathe();
    const it = mod.build(K, this); if (it && it.next) for (let r = it.next(); !r.done; r = it.next()) { if (typeof r.value === 'string') say(r.value); await breathe(); }
    for (const m of [...K.meshes, ...K.fineMeshes]) g.add(m); this.stats = { ...K.finish(renderer), triangles: Object.values(K.stats).reduce((a, b) => a + b, 0), meshes: g.children.length, ground: this.ground.m }; return g;
  }
  _steps(K, s) { const p = s.pts, a = p[0], b = p[p.length - 1], L = Math.hypot(b[0] - a[0], b[1] - a[1]); if (L < 0.5) return; const ux = (b[0] - a[0]) / L, uz = (b[1] - a[1]) / L, e = 0.35, ya = this.ground.y(a[0] - ux * e, a[1] - uz * e) ?? s.y[0], yb = this.ground.y(b[0] + ux * e, b[1] + uz * e) ?? s.y[1]; if (Math.abs(yb - ya) < 0.18) return; const up = yb > ya; K.stairs(up ? a : b, up ? b : a, s.w, Math.min(ya, yb), Math.max(ya, yb), { m: M.stone, c: (this.mod.GROUND && this.mod.GROUND.steps) || 0xaaa59b }); }
  // the campus put where the world's frame has it: x, z of its own zero, and the elevation the world calls 0
  place(x, z, h) { this.off = [x, z]; this.h = h; this.group.position.set(x, -h, z); this.group.updateMatrixWorld(true); }
  // near parts (balusters, mullions) only within reach of the camera
  frame(cam) { const R = this.opts.low ? 60 : 130; for (const m of this.kit.fineMeshes) { const b = m.geometry.boundingSphere; m.visible = Math.hypot(b.center.x + this.off[0] - cam.x, b.center.z + this.off[1] - cam.z) < R + b.radius; } }
}
export { CLS };
