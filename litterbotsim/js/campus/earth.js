// A hand-made campus put into the world the simulator builds with Earth Drive's modules (world_earth.js calls this; Earth
// Drive's own files are not changed). Inside the campus: the ground is the campus's own lidar mesh (Earth Drive's
// groundAt is asked through it, so streets, trees, people and the robot all stand on it), the satellite terrain under it
// is cut away with Earth Drive's own mask, the modelled buildings take the place of the generated ones, and the walks,
// benches and walls Earth Drive would draw there from the map are left to the campus.
import { Campus } from './campus.js?v=13';
import { campusAt, PLACES, CAMPUSES } from './places.js?v=13';
import { CLS } from './ground.js?v=13';
import { project, frame } from '/car/js/geo.js?v=54';
import { under } from '/car/js/under.js?v=54';

const inside = (p, r) => { let c = false; for (let i = 0, j = r.length - 1; i < r.length; j = i++) if ((r[i][1] > p[1]) !== (r[j][1] > p[1]) && p[0] < (r[j][0] - r[i][0]) * (p[1] - r[i][1]) / (r[j][1] - r[i][1]) + r[i][0]) c = !c; return c; };
const STREET = /^(motorway|trunk|primary|secondary|tertiary|residential|unclassified|living_street)(_link)?$/;
const OWN_WAY = /^(footway|path|steps|corridor|pedestrian|cycleway|service|elevator|construction|track|proposed)$/;
const KEEP_POINT = /^(fire_hydrant|traffic_signals|stop|give_way|crossing|bus_stop|tree)$/;

// The streets kerb to kerb, measured on aerial pictures of them: [width, how far the middle lies to the right of the map's line,
// the way that right is meant along (none: each way's own direction)] by way id or by name. In Cambridge the map's own width tag
// is the whole street between the property lines (60, 80, 100 ft), and in New York it gives none.
const KERBS = {
  mit: { 138788977: [9.2, 1], 149924232: [9.2, 1], 812712469: [9.2, 1], 827754612: [7.2, 0], 8615650: [7.2, 0], 426625057: [10.5, 0], 8615381: [12, 0.7], 1446720612: [6.4, 0], 370197761: [8.5, 0], 591217337: [8.5, 0], 426493107: [8.5, 0], 29328400: null, 961263635: null, 1329523286: null, 1264679769: null, 1264679770: null, 1417967613: null, 138789021: null, 138789031: null, 426625084: null, 132601296: null,
    'Vassar Street': [8.7, -1.3, 758187788], 'Massachusetts Avenue': [18.4, -0.6, 1092687153], 'Amherst Street': [12.3, 0], 'Amherst Alley': [5.2, 0], 'Ames Street': [10.6, 1.9, 42769910], 'Albany Street': [9.4, 0.6, 442971020], 'Main Street': [16.3, 0.9, 1317036721], 'Danforth Street': [9.9, 0.2, 8615096], 'Endicott Street': [9.9, 0], 'Fowler Street': [8, 0] },
  columbia: { 'Broadway': [12.2, 0.8], 'Amsterdam Avenue': [18, 0], 'West 114th Street': [10, 0], 'West 116th Street': [14.6, 0], 'West 120th Street': [17.6, 1.2, 196117064], 'Claremont Avenue': [12.5, -1, 511673770], 'Morningside Drive': [12.2, 0], 'West 115th Street': [9, 0.7, 5671452], 'West 121st Street': [8.8, 1, 309956783] },
};

export class CampusEarth {
  static at(lat, lon, G, low) { const id = campusAt(lat, lon); return id ? new CampusEarth(id, lat, lon, G, low) : null; }
  constructor(id, lat, lon, G, low) { this.id = id; this.G = G; this.lat = lat; this.lon = lon; this.ready = Campus.load(id, { low }).then(c => { this.C = c; this.map = this._map(); return this; }); this.ready.catch(() => {}); }
  // the place's name for the simulator's panel: the nearest of its named spots
  get name() { let b = null, bd = Infinity; for (const p of PLACES) if (p.campus === this.id) { const d = Math.hypot((p.lat - this.lat) * 111132, (p.lon - this.lon) * 82000); if (d < bd) { bd = d; b = p; } } return `${bd < 160 ? b.name : this.id === 'mit' ? 'MIT campus' : 'Columbia University campus'}, ${b.where}`; }
  // ---------- the map without what the campus draws itself ----------
  _map() {
    const C = this.C, ext = C.ground.meta.extent, N = new Map(), out = [], at = (id) => N.get(id); for (const e of C.osm.elements) if (e.type === 'node' && !N.has(e.id)) N.set(e.id, C.local(e.lat, e.lon));
    const near = []; for (const e of C.osm.elements) if (e.type === 'way' && e.tags && STREET.test(e.tags.highway || '') && !(e.tags.tunnel && e.tags.tunnel !== 'no')) for (let i = 1; i < e.nodes.length; i++) { const a = at(e.nodes[i - 1]), b = at(e.nodes[i]); if (a && b) near.push([a, b]); }
    const { width, shift } = this._kerbs(at);
    const street = (p, r) => { for (const [a, b] of near) { const dx = b[0] - a[0], dz = b[1] - a[1], l = dx * dx + dz * dz || 1, t = Math.max(0, Math.min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dz) / l)); if (Math.hypot(p[0] - a[0] - dx * t, p[1] - a[1] - dz * t) < r) return true; } return false; };
    const share = (ids) => { let n = 0, k = 0; for (const i of ids) { const p = at(i); if (!p) continue; n++; if (inside(p, ext)) k++; } return n ? k / n : 0; };
    this.stats = { ways: 0, points: 0, walls: 0, parts: 0 }; this.walks = [];
    // (a building the map also gives in parts: Earth Drive would draw the parts over the campus's model of the whole)
    const own = new Set(C.mod.NOT_BUILDINGS || []), rings = (C.mod.MODELLED || []).map(id => { try { return C.ring(id); } catch { return null; } }).filter(Boolean), within = (ids) => { const p = ids.map(at).filter(Boolean); let n = 0, k = 0; for (let i = 1; i < p.length; i++) { const a = p[i - 1], b = p[i], l = Math.hypot(b[0] - a[0], b[1] - a[1]); if (l < 0.5) continue; const m = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2], q = [-(b[1] - a[1]) / l * 0.6, (b[0] - a[0]) / l * 0.6]; let c = [m[0] + q[0], m[1] + q[1]]; if (!inside(c, p)) c = [m[0] - q[0], m[1] - q[1]]; n++; if (rings.some(r => inside(c, r))) k++; } return n ? k / n : 0; };
    for (let e of C.osm.elements) { let t = e.tags; if (e.type === 'node' && shift.has(e.id)) { const q = shift.get(e.id); e = { ...e, lat: e.lat - q[1] / 111060, lon: e.lon + q[0] / (111320 * Math.cos(C.lat * Math.PI / 180)) }; } if (e.type === 'way' && width.has(e.id)) t = (e = { ...e, tags: { ...t, width: String(width.get(e.id)) } }).tags;
      if (!t) { out.push(e); continue; }
      // (the avenue under the campus's own bridge is an open street, not a tunnel: Earth Drive's lining would come up through the plaza)
      if (this.id === 'columbia' && t.tunnel && t.name === 'Amsterdam Avenue') { t = { ...t }; delete t.tunnel; delete t.layer; delete t.covered; e = { ...e, tags: t }; }
      if (e.type === 'node') { const p = at(e.id), kind = t.highway || t.natural || t.amenity || t.emergency || t.barrier || t.man_made || t.historic || t.tourism || t.leisure; if (kind && !KEEP_POINT.test(kind) && inside(p, ext) && !street(p, 11)) { this.stats.points++; out.push({ ...e, tags: undefined }); continue; } out.push(e); continue; }
      const ids = e.type === 'way' ? e.nodes : (e.members || []).flatMap(m => { const w = C.W.get(m.ref); return m.type === 'way' && w ? w.nodes : []; }), k = ids.length ? share(ids) : 0;
      if (own.has(e.id) || (t['building:part'] && !t.building && k > 0.5 && within(ids) > 0.6)) { this.stats.parts++; out.push({ ...e, tags: undefined }); continue; }
      if (t.highway) {
        if (e.type === 'way' && /^(footway|pedestrian|path)$/.test(t.highway) && t.area !== 'yes' && k > 0.5 && t.indoor !== 'yes' && !t.tunnel && t.footway !== 'crossing') this.walks.push(e.nodes.filter(i => at(i)).map(i => [i, ...at(i)]));
        if (OWN_WAY.test(t.highway) && k > 0.5 && t.footway !== 'crossing') { this.stats.ways++; out.push({ ...e, tags: undefined }); continue; }
        // (Earth Drive widens a town pavement to the building line; the campus has its own ground there)
        if (STREET.test(t.highway) && !t['sidewalk:both:width'] && !t['sidewalk:width'] && ids.some(i => { const p = at(i); return p && Math.hypot(p[0], p[1]) < CAMPUSES[this.id].reach + 80; })) { out.push({ ...e, tags: { ...t, 'sidewalk:both:width': '3.2' } }); continue; } }
      if ((t.barrier || t.man_made || (t.natural === 'water' && k > 0.95) || t.leisure === 'swimming_pool' || t.amenity === 'fountain' || t.area === 'yes' && t.highway) && !t.building && k > 0.6 && !(e.type === 'way' && ids.some(i => { const p = at(i); return p && street(p, 9); }))) { this.stats.walls++; out.push({ ...e, tags: undefined }); continue; }
      out.push(e); }
    return { ...C.osm, elements: out };
  }
  // every street's width kerb to kerb, and how far its points move so that its kerbs lie where they are
  _kerbs(at) {
    const C = this.C, T = KERBS[this.id] || {}, width = new Map(), by = new Map(), way = new Map(); for (const e of C.osm.elements) if (e.type === 'way' && e.tags && STREET.test(e.tags.highway || '')) way.set(e.id, e);
    const dir = (e) => { const a = at(e.nodes[0]), b = at(e.nodes[e.nodes.length - 1]); return a && b ? [b[0] - a[0], b[1] - a[1]] : null; };
    for (const e of way.values()) { const t = e.tags, k = e.id in T ? T[e.id] : T[t.name]; if (k === null) continue; if (!k) { const w = parseFloat(t.width); if (this.id === 'mit' && w > 0) width.set(e.id, +Math.max((/'/.test(t.width) ? w * 0.305 : w) * 0.62, (parseFloat(t.lanes) || 1) * 2.9).toFixed(1)); continue; }
      width.set(e.id, k[0]); let o = k[1]; if (!o) continue; if (k[2]) { const r = way.get(k[2]), a = r && dir(r), b = dir(e); if (a && b && a[0] * b[0] + a[1] * b[1] < 0) o = -o; }
      e.nodes.forEach((id, i) => { const p = at(e.nodes[Math.max(0, i - 1)]), q = at(e.nodes[Math.min(e.nodes.length - 1, i + 1)]); if (!p || !q) return; const l = Math.hypot(q[0] - p[0], q[1] - p[1]) || 1, key = id + '|' + (t.name || e.id); let v = by.get(key); if (!v) by.set(key, v = [0, 0, 0, id]); v[0] -= (q[1] - p[1]) / l * o; v[1] += (q[0] - p[0]) / l * o; v[2]++; }); }
    const shift = new Map(); for (const [x, z, n, id] of by.values()) { const v = shift.get(id) || [0, 0]; shift.set(id, [v[0] + x / n, v[1] + z / n]); } return { width, shift };
  }
  // the streets round the campus, read by Earth Drive's own reader from the campus's saved map
  load(O, lat, lon, radius) { O.setFetcher(() => Promise.resolve(this.map)); return O.load(lat, lon, radius); }
  // ---------- the ground ----------
  install() {
    const C = this.C, g = C.ground, W = this.G.world, [ox, oz] = project(C.lat, C.lon), h = frame.h, base = W.groundAt.bind(W); this.ox = ox; this.oz = oz; this.h = h; this.base = base;
    // how far inside the mesh each 2 m cell is (metres, up to 20): its rim is brought to the terrain round it
    const S = 2, w = Math.ceil((g.box[2] - g.box[0]) / S) + 1, n = Math.ceil((g.box[3] - g.box[1]) / S) + 1, D = new Float32Array(w * n); for (let j = 0; j < n; j++) for (let i = 0; i < w; i++) D[j * w + i] = i && j && i < w - 1 && j < n - 1 && g.tri(g.box[0] + (i + 0.5) * S, g.box[1] + (j + 0.5) * S) >= 0 ? 99 : 0;
    for (let j = 1; j < n; j++) for (let i = 1; i < w - 1; i++) { const k = j * w + i; D[k] = Math.min(D[k], D[k - 1] + 2, D[k - w] + 2, D[k - w - 1] + 2.83, D[k - w + 1] + 2.83); } for (let j = n - 2; j >= 0; j--) for (let i = w - 2; i > 0; i--) { const k = j * w + i; D[k] = Math.min(D[k], D[k + 1] + 2, D[k + w] + 2, D[k + w + 1] + 2.83, D[k + w - 1] + 2.83); }
    this.rim = (x, z) => { const i = Math.floor((x - g.box[0]) / S), j = Math.floor((z - g.box[1]) / S); return i < 0 || j < 0 || i >= w || j >= n ? 0 : D[j * w + i]; };
    g.move((x, z, y) => { const d = this.rim(x, z); if (d >= 14) return y; const t = Math.max(0, Math.min(1, (d - 1) / 12)), s = t * t * (3 - 2 * t), b = base(x + ox, z + oz); return b === null ? y : (b + h) * (1 - s) + y * s; });
    W.groundAt = (x, z, yHint) => { const y = g.y(x - ox, z - oz); return y === null ? base(x, z, yHint) : y - h; };
    // Earth Drive pushes its terrain down under the shapes in this list (a tunnel's cutting, a lake's bed): the campus is one
    const shape = { pts: C.ground.meta.extent.map(p => [p[0] + ox, p[1] + oz]), holes: [], top: 25 }; let m = under.mask || []; Object.defineProperty(under, 'mask', { configurable: true, enumerable: true, get: () => [shape, ...m], set: (v) => { m = v || []; } });
  }
  async build(say, renderer) { const C = this.C; await C.build(say, renderer); C.place(this.ox, this.oz, this.h); this.rings = [...C.modelled].map(id => { try { return C.ring(id); } catch (e) { console.warn('campus', e.message); return null; } }).filter(Boolean).map(r => ({ r, c: [r.reduce((t, p) => t + p[0], 0) / r.length, r.reduce((t, p) => t + p[1], 0) / r.length] })); return C.group; }
  // (footprints Earth Drive takes from other sources where the map has no building: old outlines and steps read as roofs stood
  // on the plazas; the campus has every building it should, so inside it none are added)
  async _onlyOurs() { try { const V = (await import('/car/js/overture.js?v=54')).default; if (V.enrich.campus) { V.enrich.campus = this; return; } const own = V.enrich, w = async (...a) => { const r = await own(...a), C = w.campus, e = C.C.ground.meta.extent; const n = r.add.length; r.add = r.add.filter(b => { let x = 0, z = 0; for (const p of b.outer) { x += p[0]; z += p[1]; } return !inside([x / b.outer.length - C.ox, z / b.outer.length - C.oz], e); }); C.stats.others = n - r.add.length; return r; }; w.campus = this; V.enrich = w; } catch (e) { console.warn('campus', e); } }
  // Earth Drive's own buildings where the campus has a modelled one: planned (their outline blocks), not drawn
  covers(x, z) { const p = [x - this.ox, z - this.oz]; for (const q of this.rings || []) if (Math.hypot(q.c[0] - p[0], q.c[1] - p[1]) < 3 || inside(p, q.r)) return true; return false; }
  mods(M) { const B = M.buildings, T = M.trees; return { ...M, buildings: B && { ...B, build: async (list, ctx) => { await Promise.all([this.built, this._onlyOurs()]); return B.build(list, { ...ctx, realAt: (x, z) => this.covers(x, z) }); } }, trees: T && { ...T, build: (d, ctx) => T.build(d, { ...ctx, fromImagery: false }) } }; }
  // ---------- once Earth Drive's streets stand ----------
  // the ground brought to their pavements' level where they meet, and not drawn where a street or pavement lies on it
  async fit(Rd, breathe) {
    const g = this.C.ground, { ox, oz, h } = this, S = 0.5, x0 = g.box[0], z0 = g.box[1], w = Math.ceil((g.box[2] - x0) / S), n = Math.ceil((g.box[3] - z0) / S), LV = Rd._debug ? Rd._debug() : null, mark = new Uint8Array(Math.ceil(w / 16) * Math.ceil(n / 16)), mw = Math.ceil(w / 16), mh = Math.ceil(n / 16);
    for (const e of (LV && LV.edges) || []) { if (!e.px) continue; for (let i = 1; i < e.px.length; i++) { const L = Math.hypot(e.px[i] - e.px[i - 1], e.pz[i] - e.pz[i - 1]), k = Math.max(1, Math.ceil(L / 6)); for (let q = 0; q <= k; q++) { const x = e.px[i - 1] + (e.px[i] - e.px[i - 1]) * q / k - ox, z = e.pz[i - 1] + (e.pz[i] - e.pz[i - 1]) * q / k - oz, a = Math.floor((x - x0) / 8), b = Math.floor((z - z0) / 8); for (let v = -2; v <= 2; v++) for (let u = -2; u <= 2; u++) if (a + u >= 0 && b + v >= 0 && a + u < mw && b + v < mh) mark[(b + v) * mw + a + u] = 1; } } }
    const cov = new Uint8Array(w * n), C9 = new Uint8Array(81); let asked = 0; const on = (i, j) => { const r = Rd.surfaceAt(x0 + (i + 0.5) * S + ox, z0 + (j + 0.5) * S + oz, undefined, 1); asked++; return (r.onRoad || r.curbH > 0) && Number.isFinite(r.h) ? 1 : 0; };
    for (let b = 0; b < mh; b++) { for (let a = 0; a < mw; a++) { if (!mark[b * mw + a]) continue; 
      // (every metre first; the half metres only where a metre's corners differ: an edge)
      for (let j = 0; j <= 16; j += 2) for (let i = 0; i <= 16; i += 2) C9[(j >> 1) * 9 + (i >> 1)] = on(a * 16 + i, b * 16 + j);
      for (let j = 0; j < 8; j++) for (let i = 0; i < 8; i++) { const c = C9[j * 9 + i], same = c === C9[j * 9 + i + 1] && c === C9[j * 9 + i + 9] && c === C9[j * 9 + i + 10]; for (let v = 0; v < 2; v++) for (let u = 0; u < 2; u++) { const X = a * 16 + i * 2 + u, Y = b * 16 + j * 2 + v; if (X < w && Y < n) cov[Y * w + X] = same || (!u && !v) ? c : on(X, Y); } } } if (breathe) await breathe(); }
    const ero = new Uint8Array(w * n * 2); for (let j = 1; j < n - 1; j++) for (let i = 1; i < w - 1; i++) { const k = j * w + i; if (cov[k] && cov[k - 1] && cov[k + 1] && cov[k - w] && cov[k + w]) ero[k * 2] = 255; } if (breathe) await breathe();
    // (and within 3 m of a street: a drop to it is a wall there, not a lawn stood on end)
    const far = 6, row = new Uint8Array(w * n); for (let j = 0; j < n; j++) { let q = -99; for (let i = 0; i < w; i++) { if (cov[j * w + i]) q = i; if (i - q <= far) row[j * w + i] = 1; } q = 1e9; for (let i = w - 1; i >= 0; i--) { if (cov[j * w + i]) q = i; if (q - i <= far) row[j * w + i] = 1; } } if (breathe) await breathe();
    for (let i = 0; i < w; i++) { let q = -99; for (let j = 0; j < n; j++) { const k = j * w + i; if (row[k]) q = j; if (j - q <= far) ero[k * 2 + 1] = 255; } q = 1e9; for (let j = n - 1; j >= 0; j--) { const k = j * w + i; if (row[k]) q = j; if (q - j <= far) ero[k * 2 + 1] = 255; } } if (breathe) await breathe();
    g.cover(ero, w, n, [x0, z0, w * S, n * S]); let moved = 0;
    g.move((x, z, y) => { const a = Math.floor((x - x0) / 8), b = Math.floor((z - z0) / 8); if (a < 0 || b < 0 || a >= mw || b >= mh || !mark[b * mw + a]) return y; const r = Rd.surfaceAt(x + ox, z + oz, undefined, 1); if ((r.onRoad || r.curbH > 0) && Number.isFinite(r.h)) { moved++; return r.h + h - 0.05; } if (Number.isFinite(r.nearH) && r.nearD < 3 && Math.abs(r.nearH + h - y) < 0.8) { moved++; const t = Math.max(0, r.nearD) / 3; return (r.nearH + h - 0.005) * (1 - t) + y * t; } return y; }); this.stats.asked = asked; this.stats.moved = moved;
  }
  // what stops the robot and the lidar sees, into Earth Drive's collision world
  collide(CO) { const { ox, oz, h, C } = this, gr = C.ground, ring = (r) => r.map(p => [p[0] + ox, p[1] + oz]); this.steps = []; let n = 0; for (const s of C.kit.solids) { if (s.steps) { this.steps.push(ring(s.ring)); continue; } if (s.ring) { let low = false; for (const p of s.ring) { const y = gr.y(p[0], p[1]); if (y === null || s.y0 < y + 0.8) { low = true; break; } } if (!low || s.y1 - s.y0 < 0.1) continue; const q = CO.addPolygon(ring(s.ring), s.y0 - h, s.y1 - h, 'building'); if (q) { n++; q.roof = q.roof || { eave: s.y1 - h, top: s.y1 - h }; } } else CO.addSegment([s.seg[0][0] + ox, s.seg[0][1] + oz], [s.seg[1][0] + ox, s.seg[1][1] + oz], s.th || 0.2, s.y0 - h, s.y1 - h, 'wall'); } for (const p of C.kit.posts) CO.addCircle(p.x + ox, p.z + oz, p.r, (p.y0 ?? -1e4) - h, (p.y1 ?? 1e4) - h, 'post'); this.stats.solids = n; this.stats.posts = C.kit.posts.length; }
  // the robot's map: what the ground is at (x, z) in the simulator's own codes, or -1 outside the campus
  kind(x, z, K) { const c = this.C.ground.kind(x - this.ox, z - this.oz); if (c < 0) return -1; return c === CLS.lawn || c === CLS.turf ? K.GRASS : c === CLS.planting || c === CLS.steps ? K.STEP : c === CLS.water ? K.WATER : c === CLS.asphalt ? K.PATH : K.WALK; }
  // a cleaning loop on the campus's walks near the picked point, as way points (the simulator finds the way between them)
  loop() { let b = null, bd = 170; for (const L of (this.C.mod.LOOPS || LOOPS[this.id] || [])) for (const p of L.pts) { const d = Math.hypot(p[0] + this.ox, p[1] + this.oz); if (d < bd) { bd = d; b = L; } } const at = (p) => [p[0] + this.ox, p[1] + this.oz]; return b ? { name: b.name, pts: b.pts.map(at), start: b.start ? at(b.start) : null, face: b.face ? at(b.face) : null } : null; }
  // the campus's walks for Earth Drive's pedestrians
  people(PD) { const { ox, oz } = this, use = new Map(), S = []; for (const w of this.walks) w.forEach((p, i) => use.set(p[0], (use.get(p[0]) || 0) + (i === 0 || i === w.length - 1 ? 2 : 1))); const blocked = (x, z) => { for (const r of this.steps) if (inside([x, z], r)) return true; return false; };
    for (const w of this.walks) { let cur = [w[0]]; for (let i = 1; i < w.length; i++) { cur.push(w[i]); if (i === w.length - 1 || use.get(w[i][0]) > 1) { S.push(cur); cur = [w[i]]; } } }
    const ends = new Map(), made = []; for (const s of S) { const px = [], pz = [], cum = []; let L = 0, bad = false; for (const p of s) { const x = p[1] + ox, z = p[2] + oz; if (px.length) L += Math.hypot(x - px[px.length - 1], z - pz[pz.length - 1]); px.push(x); pz.push(z); cum.push(L); if (blocked(x, z)) bad = true; } if (L < 4 || bad) continue; const p = { id: PD.paths.length + made.length, px, pz, cum, len: L, side: 1, edge: -1, urban: true, w: 2.4, cx: (px[0] + px[px.length - 1]) / 2, cz: (pz[0] + pz[pz.length - 1]) / 2, links: [[], []] }; made.push(p); for (const [e, id] of [[0, s[0][0]], [1, s[s.length - 1][0]]]) { const l = ends.get(id) || []; for (const [q, f] of l) { p.links[e].push([q, f, 0]); q.links[f].push([p, e, 0]); } l.push([p, e]); ends.set(id, l); } }
    PD.paths.push(...made); PD.busy = Math.max(PD.busy || 0, 0.8); this.stats.walks = made.length; return made.length; }
  frame(cam) { this.C.frame(cam.position); }
}
// way points of the cleaning loops, in each campus's own metres (near the named spots of places.js); start: where the robot
// is put down when the picked point is out on the lawn and not on one of the walks; face: what the first view looks at then
export const LOOPS = {
  columbia: [
    { name: 'College Walk, round the lawns below Low Library', pts: [[-27.1, -25.3], [13.1, -3], [51.6, 18.3], [37.5, 43.7], [-0.9, 22.3], [-41.2, 0]] },
    { name: 'South Lawn, the walks to Butler Library', pts: [[-10.3, 30], [-27, 59], [-44.3, 88.3], [-33.7, 96], [-17, 66], [-0.3, 36]] },
  ],
  mit: [
    { name: 'Killian Court, round the great lawn', start: [76.9, -3.4] /* the foot of the Great Dome's steps, in the middle */, face: [61, -39] /* the dome */, pts: [[32.3, 11], [77, -10], [121.7, -30.7], [134, 1], [157.3, 61.7], [172, 104], [95, 136], [69, 98.3], [45.7, 44.3]] },
    { name: 'Kresge Oval, round the chapel', pts: [[-128, 88], [-112, 82], [-91, 98], [-80, 127], [-105, 141], [-124, 120], [-131, 110]] },
    { name: 'North Court, by the Stata Center', pts: [[252.7, -286], [322.7, -280.3], [320, -240], [317.7, -197.7], [267.7, -197.7], [259, -240]] },
  ],
};
