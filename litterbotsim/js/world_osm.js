// The "real map" world: streets, sidewalks, curbs, crossings, grass, buildings, trees and street furniture from
// OpenStreetMap round a picked point, with the same interface as world_random.js.
// Local metres at the picked point: x east, z south, y up. The ground is taken as flat: road surface y = 0,
// sidewalks, curbs and grass y = CURB. Every surface is drawn at load into a 0.25 m grid, so surfaceAt() is one
// array read. Map data: OpenStreetMap contributors (ODbL). Map picture: Esri World Imagery.
import * as THREE from 'three';
import { rng, resample, polyLength, Grid, segDist, offsetPolyline, clamp } from './util.js?v=13';
import { makeItem, pickType } from './litter.js?v=13';
import { buildDockSite } from './station.js?v=13'; // (station)

export const CURB = 0.15;
const CELL = 0.25, INV = 4;
// public Overpass servers, tried in turn (any one of them is often busy)
const OVERPASS = ['https://maps.mail.ru/osm/tools/overpass/api/interpreter', 'https://overpass-api.de/api/interpreter', 'https://overpass.private.coffee/api/interpreter', 'https://overpass.kumi.systems/api/interpreter'];
const CACHE = 'lbsim-osm-v1';
const IMAGERY = 'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/';

// raster codes, and which wins where two things overlap (higher priority wins, so painting order does not matter)
const GROUND = 0, BUILDING = 1, ROAD = 2, GUTTER = 3, CURBC = 4, WALK = 5, CROSS = 6, PATH = 7, GRASS = 8, WATER = 9, PARKING = 10, SERVICE = 11, VERGE = 12;
const PRI = Uint8Array.of(0, 75, 60, 59, 50, 40, 80, 30, 10, 12, 15, 20, 9);
const S = (kind, h, drivable, extra) => Object.assign({ kind, h, drivable, d: 0 }, extra);
const SURF = [S('ground', CURB, false), S('building', CURB, false), S('road', 0, false), S('gutter', 0, false), S('curb', CURB, false), S('sidewalk', CURB, true),
  S('crossing', 0, true), S('path', CURB, true), S('grass', CURB, true, { cost: 3 }), S('ground', CURB, false, { water: true }), S('ground', 0, false, { parking: true }),
  S('road', 0, false, { service: true }), null];
SURF[VERGE] = SURF[GRASS];
const OUT = S('ground', CURB, false, { outside: true });
const flags = (list) => { const a = new Uint8Array(13); for (const c of list) a[c] = 1; return a; };
const LOW = flags([ROAD, GUTTER, CROSS, PARKING, SERVICE]), DRIVE = flags([WALK, CROSS, PATH, GRASS, VERGE]), SOLID = flags([BUILDING, GROUND, WATER, PARKING]);
const XON = flags([ROAD, GUTTER, CURBC, SERVICE, PARKING, CROSS]), LITTER_OK = flags([GUTTER, WALK, PATH, GRASS, VERGE, CROSS]), PEDWALK = flags([WALK, PATH, CROSS]);
const RGB = [0x8e8a7c, 0xb8b2a8, 0x55585c, 0x4c4f53, 0xa9a6a0, 0xc9c5bc, 0x55585c, 0xbdb39f, 0x8fae6b, 0x5b8db8, 0x6b6e71, 0x606367, 0x93ab6c];
const COL = { trunk: 0x6b4f35, leaf: 0x4f7a3a, bld: 0xb8b2a8, roof: 0x8c8780, curb: 0xa9a6a0, pole: 0x4b5157, bench: 0x7a5a3c, bin: 0x2f4f3f };

// highway classes: carriageway width (m) when OSM gives no width or lanes, and a sidewalk width when one is added
const MOTOR = { motorway: 11, trunk: 10, primary: 10, secondary: 8.5, tertiary: 7.5, unclassified: 6, residential: 6.5, living_street: 5.5, road: 6, busway: 6.5,
  motorway_link: 5, trunk_link: 5, primary_link: 5.5, secondary_link: 5.5, tertiary_link: 5 };
const SWW = { primary: 2.5, secondary: 2.4, tertiary: 2.2, residential: 1.9, unclassified: 1.8, service: 1.8 };
const INFER = /^(primary|secondary|tertiary|residential|unclassified)$/;
const FOOTW = { footway: 2, path: 1.6, pedestrian: 5, cycleway: 2, bridleway: 1.6, track: 2.5 };
const PARKV = /^(lane|parallel|diagonal|perpendicular|yes|marked|half_on_kerb|on_kerb|street_side|painted_area_only)$/;
// countries that drive on the left (rough boxes: lat0, lat1, lon0, lon1), for the cars
const LEFT_HAND = [[49.8, 60.9, -10.7, 1.9], [24, 46, 122.9, 146], [-44, -10, 112, 154], [-47.5, -34, 166, 179], [6, 35.5, 68, 97.5], [-35, -22, 16, 33], [-11, 6, 95, 141], [5.5, 20.5, 97.5, 105.7], [1.1, 7, 99.5, 104.5], [22.1, 22.6, 113.8, 114.5]];

const num = (v) => { if (v == null) return null; const m = /^\s*(-?[\d.]+)\s*(m|ft|')?/.exec(String(v)); if (!m) return null; const x = parseFloat(m[1]); return isFinite(x) ? (m[2] && m[2] !== 'm' ? x * 0.3048 : x) : null; };
const sleep = (ms) => new Promise(r => setTimeout(r, ms));

// equirectangular frame at the picked point, metres per degree for the WGS84 ellipsoid at that latitude
function makeGeo(lat0, lon0) {
  const f = lat0 * Math.PI / 180;
  const mLat = 111132.954 - 559.822 * Math.cos(2 * f) + 1.175 * Math.cos(4 * f), mLon = 111412.84 * Math.cos(f) - 93.5 * Math.cos(3 * f) + 0.118 * Math.cos(5 * f);
  return { lat: lat0, lon: lon0, mLat, mLon, fromLatLon: (la, lo) => [(lo - lon0) * mLon, (lat0 - la) * mLat], toLatLon: (x, z) => [lat0 - z / mLat, lon0 + x / mLon] };
}

// ---------- download (Overpass through the mail.ru mirror), kept in Cache Storage ----------
async function cacheGet(key) { try { const c = await caches.open(CACHE); const r = await c.match(key); return r ? await r.text() : null; } catch (e) { return null; } }
async function cachePut(key, text) { try { const c = await caches.open(CACHE); await c.put(key, new Response(text, { headers: { 'content-type': 'application/json' } })); } catch (e) { /* no cache: fine */ } }
const QUERY = (s, w, n, e) => { const b = `(${s},${w},${n},${e})`; return `[out:json][timeout:25];
(
way["highway"]${b};
way["building"]${b};
relation["type"="multipolygon"]["building"]${b};
way["landuse"~"^(grass|meadow|village_green|recreation_ground|cemetery|allotments|flowerbed|greenfield|basin|reservoir)$"]${b};
way["leisure"~"^(park|garden|playground|pitch|dog_park|common)$"]${b};
relation["type"="multipolygon"]["leisure"~"^(park|garden)$"]${b};
way["natural"~"^(tree_row|grassland|scrub|wood|water|heath)$"]${b};
way["amenity"="parking"]${b};
way["area:highway"]${b};
node["natural"="tree"]${b};
node["amenity"~"^(bench|waste_basket|waste_disposal|bicycle_parking|post_box|recycling)$"]${b};
node["highway"~"^(bus_stop|street_lamp|crossing)$"]${b};
node["barrier"~"^(bollard|post|block)$"]${b};
node["emergency"="fire_hydrant"]${b};
);
out body qt;
>;
out skel qt;`; };

async function fetchOsm(geo, rad, say) {
  const la = Math.round(geo.lat * 1e4) / 1e4, lo = Math.round(geo.lon * 1e4) / 1e4, pad = rad + 40; // rounded to about 11 m so a second visit finds the copy
  const s = (la - pad / geo.mLat).toFixed(6), n = (la + pad / geo.mLat).toFixed(6), w = (lo - pad / geo.mLon).toFixed(6), e = (lo + pad / geo.mLon).toFixed(6);
  const key = `https://lbsim.cache/osm/${rad}/${la.toFixed(4)}/${lo.toFixed(4)}`;
  const hit = await cacheGet(key);
  if (hit) { try { const json = JSON.parse(hit); say('Map data: using the copy saved in this browser'); return { json, cached: true }; } catch (e) { /* fetch again */ } }
  const q = QUERY(s, w, n, e); let last = null;
  for (let k = 0; k < OVERPASS.length * 2; k++) {
    const url = OVERPASS[k % OVERPASS.length]; const host = new URL(url).host;
    if (k === OVERPASS.length) { say('No map server answered: trying them all once more'); await sleep(3000); }
    say(`Downloading OpenStreetMap data (about 480 m across) from ${host}`);
    const ctl = new AbortController(), timer = setTimeout(() => ctl.abort(), 20000);
    try {
      const r = await fetch(url, { method: 'POST', body: 'data=' + encodeURIComponent(q), headers: { 'Content-Type': 'application/x-www-form-urlencoded' }, signal: ctl.signal });
      if (!r.ok) throw new Error(host + ' answered ' + r.status);
      const text = await r.text(); let json; try { json = JSON.parse(text); } catch (er) { throw new Error(host + ' sent something that is not map data'); }
      if (json.remark && /error|timed out|out of memory|too busy/i.test(json.remark)) throw new Error(host + ' said: ' + json.remark.slice(0, 120));
      await cachePut(key, text); return { json, cached: false };
    } catch (er) { last = er.name === 'AbortError' ? new Error(host + ' took longer than 20 s') : er; }
    finally { clearTimeout(timer); }
  }
  throw new Error('Could not download map data from OpenStreetMap: ' + (last ? last.message : 'no answer') + '. Check the connection and try again.');
}

// a short place name from Nominatim (optional; a generic request, cached)
async function placeName(lat, lon) {
  const key = `https://lbsim.cache/name/${lat.toFixed(4)}/${lon.toFixed(4)}`; const hit = await cacheGet(key); if (hit != null) return hit || null;
  const ctl = new AbortController(), timer = setTimeout(() => ctl.abort(), 6000);
  try {
    const r = await fetch(`https://nominatim.openstreetmap.org/reverse?format=json&lat=${lat.toFixed(5)}&lon=${lon.toFixed(5)}&zoom=16`, { signal: ctl.signal });
    if (!r.ok) return null; const j = await r.json(); const a = j.address || {};
    const parts = [a.road || a.pedestrian || a.footway, a.neighbourhood || a.suburb || a.quarter || a.city_district, a.city || a.town || a.village || a.municipality].filter(v => typeof v === 'string' && v);
    const name = ([...new Set(parts)].join(', ') || String(j.display_name || '').split(',').slice(0, 3).join(',')).slice(0, 90);
    await cachePut(key, name); return name || null;
  } catch (e) { return null; } finally { clearTimeout(timer); }
}

// ---------- parsing ----------
function joinRings(lists) { // member ways (node id lists) joined into closed rings
  const rings = [], open = lists.filter(w => w && w.length > 1).map(w => w.slice());
  while (open.length) { let cur = open.pop(), guard = 0;
    while (cur[0] !== cur[cur.length - 1] && guard++ < 1000) { const end = cur[cur.length - 1]; let k = -1, rev = false;
      for (let i = 0; i < open.length; i++) { if (open[i][0] === end) { k = i; break; } if (open[i][open[i].length - 1] === end) { k = i; rev = true; break; } }
      if (k < 0) break; const nx = open.splice(k, 1)[0]; if (rev) nx.reverse(); cur = cur.concat(nx.slice(1)); }
    if (cur.length >= 4 && cur[0] === cur[cur.length - 1]) rings.push(cur); }
  return rings;
}
function areaKind(t) {
  if (/^(pedestrian|footway|path)$/.test(t.highway || '') && t.area === 'yes') return 'path';
  if (t['area:highway'] === 'footway' || t['area:highway'] === 'pedestrian') return 'path';
  if (t.amenity === 'parking' && !t.building && !/^(underground|multi-storey|rooftop)$/.test(t.parking || '')) return 'parking';
  if (t.natural === 'water' || t.landuse === 'basin' || t.landuse === 'reservoir') return 'water';
  if (t.leisure === 'pitch') return /grass|turf/.test(t.surface || '') ? 'grass' : null;
  if (/^(grass|meadow|village_green|recreation_ground|cemetery|allotments|flowerbed|greenfield)$/.test(t.landuse || '') || /^(park|garden|playground|dog_park|common)$/.test(t.leisure || '') || /^(grassland|scrub|wood|heath)$/.test(t.natural || '')) return 'grass';
  return null;
}
function pointKind(t) {
  if (t.natural === 'tree') return 'tree';
  if (t.highway === 'street_lamp') return 'lamp';
  if (t.highway === 'bus_stop') return 'bus stop';
  if ((t.highway === 'crossing' || (t.crossing && !t.railway)) && t.crossing !== 'no') return 'crossing';
  if (t.amenity === 'bench') return 'bench';
  if (t.amenity === 'waste_basket' || t.amenity === 'waste_disposal') return 'bin';
  if (t.amenity === 'recycling') return 'recycling';
  if (t.amenity === 'post_box') return 'post box';
  if (t.amenity === 'bicycle_parking') return 'bike rack';
  if (t.emergency === 'fire_hydrant') return 'hydrant';
  if (t.barrier === 'bollard' || t.barrier === 'post') return 'bollard';
  if (t.barrier === 'block') return 'block';
  return null;
}
function parseOsm(json, geo) {
  const nodes = new Map(), ways = new Map(), rels = [];
  for (const el of json.elements || []) {
    if (el.type === 'node') { const p = nodes.get(el.id); if (!p || (el.tags && !p.tags)) nodes.set(el.id, el); }
    else if (el.type === 'way') { const p = ways.get(el.id); if (!p || (el.tags && !p.tags)) ways.set(el.id, el); }
    else if (el.type === 'relation') rels.push(el);
  }
  const P = new Map(); for (const [id, n] of nodes) P.set(id, geo.fromLatLon(n.lat, n.lon));
  const pts = (ids) => { const a = []; for (const id of ids) { const p = P.get(id); if (p && (!a.length || p[0] !== a[a.length - 1][0] || p[1] !== a[a.length - 1][1])) a.push(p); } return a; };
  const out = { highways: [], buildings: [], areas: [], treeRows: [], points: [] };
  for (const n of nodes.values()) if (n.tags) { const k = pointKind(n.tags); if (k) { const p = P.get(n.id); out.points.push({ id: n.id, kind: k, x: p[0], z: p[1], tags: n.tags }); } }
  for (const w of ways.values()) {
    const t = w.tags; if (!t || !w.nodes) continue; const closed = w.nodes.length > 3 && w.nodes[0] === w.nodes[w.nodes.length - 1];
    if (t.highway && t.area !== 'yes') { out.highways.push({ id: w.id, nodes: w.nodes, pts: pts(w.nodes), tags: t }); continue; }
    if (t.building && closed) { out.buildings.push({ outers: [pts(w.nodes)], holes: [], tags: t }); continue; }
    if (t.natural === 'tree_row') { out.treeRows.push(pts(w.nodes)); continue; }
    const k = areaKind(t); if (k && closed) out.areas.push({ kind: k, rings: [pts(w.nodes)] });
  }
  for (const r of rels) {
    const t = r.tags || {}; const kind = t.building ? 'building' : areaKind(t); if (!kind) continue; const outer = [], inner = [];
    for (const m of r.members || []) { if (m.type !== 'way') continue; const w = ways.get(m.ref); if (w && w.nodes) (m.role === 'inner' ? inner : outer).push(w.nodes); }
    const o = joinRings(outer).map(pts), h = joinRings(inner).map(pts); if (!o.length) continue;
    if (kind === 'building') out.buildings.push({ outers: o, holes: h, tags: t }); else out.areas.push({ kind, rings: [...o, ...h] });
  }
  return out;
}

// sidewalk tags of a road: [left, right], each 'yes' | 'separate' | 'no' | null (not tagged); left/right of the way's direction
function swTags(t) {
  const norm = (s) => s == null ? null : s === 'separate' ? 'separate' : /^(no|none|false)$/.test(s) ? 'no' : 'yes';
  let L = null, Rt = null; const s = t.sidewalk;
  if (s) { if (s === 'both' || s === 'yes') L = Rt = 'yes'; else if (s === 'left') { L = 'yes'; Rt = 'no'; } else if (s === 'right') { L = 'no'; Rt = 'yes'; } else L = Rt = norm(s); }
  if (t['sidewalk:both']) L = Rt = norm(t['sidewalk:both']);
  if (t['sidewalk:left']) L = norm(t['sidewalk:left']); if (t['sidewalk:right']) Rt = norm(t['sidewalk:right']);
  return [L, Rt];
}
function parkSides(t) { const g = (k) => t['parking:' + k] ?? t['parking:lane:' + k]; const b = g('both'); const L = g('left') ?? b, Rt = g('right') ?? b;
  return { tagged: L != null || Rt != null, side: [PARKV.test(L || '') ? 1 : 0, PARKV.test(Rt || '') ? 1 : 0] }; }
const segX = (a, b, c, d) => { // proper crossing of segments ab and cd
  const o = (p, q, r) => (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
  const d1 = o(a, b, c), d2 = o(a, b, d), d3 = o(c, d, a), d4 = o(c, d, b); return d1 * d2 < -1e-9 && d3 * d4 < -1e-9; };
const shoelace = (r) => { let a = 0; for (let i = 0, n = r.length; i < n; i++) { const p = r[i], q = r[(i + 1) % n]; a += p[0] * q[1] - q[0] * p[1]; } return a / 2; };
function simplify(ring, tol) { // Douglas-Peucker on an open ring (first point kept)
  if (ring.length < 5) return ring; const keep = new Uint8Array(ring.length); keep[0] = 1; let far = 0, fd = -1;
  for (let i = 1; i < ring.length; i++) { const d = Math.hypot(ring[i][0] - ring[0][0], ring[i][1] - ring[0][1]); if (d > fd) { fd = d; far = i; } } keep[far] = 1;
  const rec = (a, b) => { let m = -1, md = tol; for (let i = a + 1; i < b; i++) { const d = segDist(ring[i][0], ring[i][1], ring[a][0], ring[a][1], ring[b % ring.length][0], ring[b % ring.length][1]).d; if (d > md) { md = d; m = i; } } if (m > 0) { keep[m] = 1; rec(a, m); rec(m, b); } };
  rec(0, far); rec(far, ring.length); return ring.filter((_, i) => keep[i]);
}
// one row of the exact squared Euclidean distance transform (Felzenszwalb and Huttenlocher)
function dt1(f, d, v, z, n) {
  let k = 0; v[0] = 0; z[0] = -1e20; z[1] = 1e20;
  for (let q = 1; q < n; q++) { let s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k]);
    while (s <= z[k]) { k--; s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k]); }
    k++; v[k] = q; z[k] = s; z[k + 1] = 1e20; }
  k = 0; for (let q = 0; q < n; q++) { while (z[k + 1] < q) k++; const r = q - v[k]; d[q] = r * r + f[v[k]]; }
}

export async function makeOsmWorld(lat, lon, seed, opts = {}, say = () => {}) {
  const T0 = performance.now(), yieldUI = () => sleep(0);
  const RAD = opts.radius ?? 200, geo = makeGeo(lat, lon), Rn = rng(seed), R2 = rng((seed ^ 0x5bd1e995) >>> 0);
  const namePr = opts.placeName === false ? Promise.resolve(null) : placeName(lat, lon);
  const { json, cached } = await fetchOsm(geo, RAD, say);
  say('Reading the map'); await yieldUI();
  const D = parseOsm(json, geo);
  if (!D.highways.length) throw new Error('No streets, sidewalks or footpaths are mapped in OpenStreetMap within 200 m of this point. Pick a place in a town or city.');
  const tLoad = performance.now();

  // ---------- sort the highways ----------
  const motor = [], svc = [], foot = [], walks = [], xings = [];
  for (const h of D.highways) {
    const t = h.tags, k = t.highway; if (h.pts.length < 2) continue;
    if ((t.tunnel && t.tunnel !== 'no' && t.tunnel !== 'building_passage') || t.indoor === 'yes' || /^(construction|proposed|platform|raceway|elevator|steps|bus_stop|rest_area|services|abandoned|razed|corridor)$/.test(k)) continue;
    h.bridge = (t.bridge && t.bridge !== 'no') || (num(t.layer) || 0) > 0;
    if (MOTOR[k] || (k === 'service' && /^(yes|both|left|right)$/.test(t.sidewalk || ''))) motor.push(h);
    else if (k === 'service') svc.push(h);
    else if (t.footway === 'crossing' || t.cycleway === 'crossing' || t.path === 'crossing') xings.push(h);
    else if (t.footway === 'sidewalk' || t.path === 'sidewalk' || t.cycleway === 'sidewalk') walks.push(h);
    else if (FOOTW[k]) foot.push(h);
  }
  // a bridge over another street or path is up in the air: leave it out of the ground
  { const g = new Grid(10); for (const h of [...motor, ...svc, ...foot, ...walks, ...xings]) if (!h.bridge) for (let i = 1; i < h.pts.length; i++) { const a = h.pts[i - 1], b = h.pts[i]; g.add([a, b], (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, Math.hypot(b[0] - a[0], b[1] - a[1]) / 2); }
    const over = (h) => { for (let i = 1; i < h.pts.length; i++) { const a = h.pts[i - 1], b = h.pts[i]; for (const s of g.query((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, Math.hypot(b[0] - a[0], b[1] - a[1]) / 2 + 1)) if (segX(a, b, s[0], s[1])) return true; } return false; };
    for (const L of [motor, svc, foot, walks, xings]) { const keep = L.filter(h => !h.bridge || !over(h)); L.length = 0; L.push(...keep); } }
  const blds = D.buildings.filter(b => b.outers[0].length >= 3 && !/^(roof|carport|canopy)$/.test(b.tags.building) && !(num(b.tags.min_height) > 0) && !(num(b.tags['building:min_level']) > 0)
    && !((num(b.tags.layer) || 0) < 0) && !/underground|underwater/.test(b.tags.location || '')
    && b.outers[0].some(p => Math.abs(p[0]) < RAD + 20 && Math.abs(p[1]) < RAD + 20));
  const bGrid = new Grid(25); for (const b of blds) { const o = b.outers[0]; let x = 0, z = 0; for (const p of o) { x += p[0]; z += p[1]; } bGrid.add(b, x / o.length, z / o.length, 0); }
  // separate sidewalks next to each road: parallel footways within the road's half width + 12 m
  const fGrid = new Grid(8); for (const h of [...walks, ...foot]) for (let i = 1; i < h.pts.length; i++) { const a = h.pts[i - 1], b = h.pts[i]; const L = Math.hypot(b[0] - a[0], b[1] - a[1]); if (L < 0.5) continue;
    fGrid.add({ a, b, ux: (b[0] - a[0]) / L, uz: (b[1] - a[1]) / L }, (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, L / 2); }
  function sideWalks(pts, hw) {
    const found = [[], []]; let samples = 0;
    for (let k = 1; k < pts.length; k++) { const a = pts[k - 1], b = pts[k]; const L = Math.hypot(b[0] - a[0], b[1] - a[1]); if (L < 1) continue; const dx = (b[0] - a[0]) / L, dz = (b[1] - a[1]) / L;
      for (let s = Math.min(3, L / 2); s < L; s += 6) { const px = a[0] + dx * s, pz = a[1] + dz * s; if (Math.abs(px) > RAD + 10 || Math.abs(pz) > RAD + 10) continue; samples++; const best = [Infinity, Infinity];
        for (const f of fGrid.query(px, pz, hw + 12)) { if (Math.abs(f.ux * dx + f.uz * dz) < 0.8) continue; const r = segDist(px, pz, f.a[0], f.a[1], f.b[0], f.b[1]); const vx = r.qx - px, vz = r.qz - pz;
          if (Math.abs(vx * dx + vz * dz) > 4) continue; const sd = dx * vz - dz * vx, ad = Math.abs(sd); if (ad < hw * 0.6 || ad > hw + 12) continue; const side = sd < 0 ? 0 : 1; if (ad < best[side]) best[side] = ad; }
        for (const s2 of [0, 1]) if (best[s2] < Infinity) found[s2].push(best[s2]); } }
    return found.map(f => { if (!f.length || f.length < samples * 0.35) return null; f.sort((p, q) => p - q); return f[f.length >> 1]; });
  }
  const W = Math.round(2 * RAD * INV), H = W, X0 = -RAD, Z0 = -RAD, X1 = RAD, Z1 = RAD, NC = W * H;
  const code = new Uint8Array(NC), stripe = new Uint8Array(NC);
  const idx = (x, z) => (x < X0 || z < Z0 || x >= X1 || z >= Z1) ? -1 : ((z - Z0) * INV | 0) * W + ((x - X0) * INV | 0);
  const cx = (i) => X0 + ((i % W) + 0.5) * CELL, cz = (i) => Z0 + (((i / W) | 0) + 0.5) * CELL;
  const put = (i, c) => { if (PRI[c] >= PRI[code[i]]) code[i] = c; };
  const bmask = new Uint8Array(NC); for (const b of blds) fillRings([...b.outers, ...b.holes], i => { bmask[i] = 1; });
  function facade(pts, hw) { // per side, how far the building fronts stand from the centre line (30th percentile), or null where few buildings face the street
    const got = [[], []]; let n = 0;
    for (const p of resample(pts, 6).slice(1, -1)) { if (Math.abs(p[0]) > RAD - 5 || Math.abs(p[1]) > RAD - 5) continue; const q = segAt(pts, p); if (!q) continue; n++;
      for (const s of [0, 1]) { const sg = s ? -1 : 1; for (let d = hw * 0.6; d <= hw + 0.3 + 2.4; d += 0.25) { const i = idx(p[0] + q[1] * sg * d, p[1] - q[0] * sg * d); if (i >= 0 && bmask[i]) { got[s].push(d); break; } } } }
    return got.map(f => { if (n < 2 || f.length < n * 0.4) return null; f.sort((a, b) => a - b); return f[Math.floor(f.length * 0.3)]; }); }
  function segAt(pts, p) { let bd = Infinity, u = null; for (let k = 1; k < pts.length; k++) { const a = pts[k - 1], b = pts[k], L = Math.hypot(b[0] - a[0], b[1] - a[1]); if (L < 0.1) continue; const d = segDist(p[0], p[1], a[0], a[1], b[0], b[1]).d; if (d < bd) { bd = d; u = [(b[0] - a[0]) / L, (b[1] - a[1]) / L]; } } return u; }
  const nodeUse = new Map(); for (const h of motor) for (const id of h.nodes) { let l = nodeUse.get(id); if (!l) nodeUse.set(id, l = []); l.push(h); }
  const sameRoad = (a, b) => (a.tags.name && a.tags.name === b.tags.name) || (!a.tags.name && !b.tags.name && a.tags.highway === b.tags.highway);
  let nSepSides = 0, nBandSides = 0, nNarrowed = 0;
  for (const h of motor) {
    const t = h.tags, cls = t.highway, pk = parkSides(t); let w = num(t.width) || num(t['width:carriageway']); if (w && (w < 2.5 || w > 32)) w = null;
    if (!w) { const L = num(t.lanes); w = L ? Math.max(3.5, L * 3.2) + 2.2 * (pk.side[0] + pk.side[1]) : (MOTOR[cls] || 6); }
    let hw = w / 2; const sep = sideWalks(h.pts, hw), tg = swTags(t);
    for (const s of [0, 1]) if (sep[s] != null) { hw = Math.min(hw, sep[s] - 1.3); nSepSides++; } // never paint the road over a mapped sidewalk
    hw = Math.max(2.0, hw);
    let fc = null; if (!num(t.width)) { fc = facade(h.pts, hw); const floor = Math.max(/^(yes|1|-1|true)$/.test(t.oneway || '') ? 2.2 : 2.75, 0.7 * w / 2); // a guessed width gives way so a 1.8 m sidewalk fits in front of the buildings
      for (const s of [0, 1]) if (fc[s] != null && sep[s] == null && fc[s] - 2.1 < hw) { const nh = Math.max(floor, fc[s] - 2.1); if (nh < hw) { hw = nh; nNarrowed++; } } }
    let built = false; for (const p of resample(h.pts, 30)) if (Math.abs(p[0]) < RAD + 10 && Math.abs(p[1]) < RAD + 10 && bGrid.query(p[0], p[1], 60).size >= 4) { built = true; break; } // built-up, judged inside the map
    const sw = [0, 0];
    for (const s of [0, 1]) { const tag = tg[s]; const want = tag === 'yes' ? sep[s] == null : tag == null ? (INFER.test(cls) && built && sep[s] == null) : false;
      if (want) { sw[s] = clamp(num(t[`sidewalk:${s ? 'right' : 'left'}:width`]) || num(t['sidewalk:both:width']) || num(t['sidewalk:width']) || SWW[cls] || 2, 1.5, 5); nBandSides++; } }
    const ends = [h.nodes[0], h.nodes[h.nodes.length - 1]].map(id => !(nodeUse.get(id) || []).some(o => o !== h && !sameRoad(o, h)));
    Object.assign(h, { hw, sw, sep, fc, park: pk, built, capA: ends[0], capB: ends[1], oneway: /^(yes|1|-1|true)$/.test(t.oneway || '') || /roundabout/.test(t.junction || '') });
  }

  // ---------- the raster ----------
  say('Drawing streets, sidewalks and curbs'); await yieldUI();
  // calls fn(cell, distance, t along the piece, signed side distance (< 0 left), distance along the line, first, last) for cells within r of a polyline
  function sweep(pts, r, fn) {
    let acc = 0; const n = pts.length;
    for (let k = 0; k < n - 1; k++) { const ax0 = pts[k][0], az0 = pts[k][1], bx0 = pts[k + 1][0], bz0 = pts[k + 1][1]; const L = Math.hypot(bx0 - ax0, bz0 - az0); if (L < 1e-6) continue; const m = Math.ceil(L / 3);
      for (let q = 0; q < m; q++) {
        const ax = ax0 + (bx0 - ax0) * q / m, az = az0 + (bz0 - az0) * q / m, bx = ax0 + (bx0 - ax0) * (q + 1) / m, bz = az0 + (bz0 - az0) * (q + 1) / m;
        const dx = bx - ax, dz = bz - az, l2 = dx * dx + dz * dz, ll = Math.sqrt(l2), first = k === 0 && q === 0, last = k === n - 2 && q === m - 1, r2 = r * r;
        const i0 = Math.max(0, Math.floor((Math.min(ax, bx) - r - X0) * INV)), i1 = Math.min(W - 1, Math.floor((Math.max(ax, bx) + r - X0) * INV));
        const j0 = Math.max(0, Math.floor((Math.min(az, bz) - r - Z0) * INV)), j1 = Math.min(H - 1, Math.floor((Math.max(az, bz) + r - Z0) * INV));
        for (let j = j0; j <= j1; j++) { const pz = Z0 + (j + 0.5) * CELL - az;
          for (let i = i0; i <= i1; i++) { const px = X0 + (i + 0.5) * CELL - ax; const t = (px * dx + pz * dz) / l2, tc = t < 0 ? 0 : t > 1 ? 1 : t;
            const ex = px - dx * tc, ez = pz - dz * tc, d2 = ex * ex + ez * ez; if (d2 > r2) continue;
            fn(j * W + i, Math.sqrt(d2), t, (dx * pz - dz * px) / ll, acc + tc * ll, first, last); } }
        acc += ll; } }
  }
  function fillRings(rings, fn) { // even-odd scanline fill at cell centres
    let zmin = Infinity, zmax = -Infinity; for (const rg of rings) for (const p of rg) { if (p[1] < zmin) zmin = p[1]; if (p[1] > zmax) zmax = p[1]; }
    const j0 = Math.max(0, Math.ceil((zmin - Z0) * INV - 0.5)), j1 = Math.min(H - 1, Math.floor((zmax - Z0) * INV - 0.5)); const xs = [];
    for (let j = j0; j <= j1; j++) { const zc = Z0 + (j + 0.5) * CELL; xs.length = 0;
      for (const rg of rings) for (let a = 0, b = rg.length - 1; a < rg.length; b = a++) { const p = rg[a], q = rg[b]; if ((p[1] > zc) !== (q[1] > zc)) xs.push(p[0] + (zc - p[1]) * (q[0] - p[0]) / (q[1] - p[1])); }
      xs.sort((u, v) => u - v);
      for (let k = 0; k + 1 < xs.length; k += 2) { const i0 = Math.max(0, Math.ceil((xs[k] - X0) * INV - 0.5)), i1 = Math.min(W - 1, Math.floor((xs[k + 1] - X0) * INV - 0.5)); for (let i = i0; i <= i1; i++) fn(j * W + i); } }
  }
  for (const a of D.areas) { const c = { grass: GRASS, water: WATER, parking: PARKING, path: PATH }[a.kind]; if (c != null) fillRings(a.rings, i => put(i, c)); }
  const edgeD = new Float32Array(NC).fill(9); // distance outside (+) or inside (-) the nearest carriageway edge, for smooth curbs
  for (const h of svc) { const t = h.tags; const r = (num(t.width) || { driveway: 3, parking_aisle: 5, alley: 4, 'drive-through': 3 }[t.service] || 4) / 2;
    sweep(h.pts, r + 0.5, (i, d) => { if (d - r < edgeD[i]) edgeD[i] = d - r; if (d <= r) put(i, SERVICE); }); }
  for (const h of foot) sweep(h.pts, clamp(num(h.tags.width) || FOOTW[h.tags.highway], 1.2, 12) / 2, i => put(i, PATH));
  for (const h of walks) sweep(h.pts, clamp(num(h.tags.width) || 2, 1.2, 6) / 2, i => put(i, WALK));
  for (const h of motor) { const hw = h.hw, sw = h.sw;
    sweep(h.pts, hw + 0.3 + Math.max(sw[0], sw[1]), (i, d, t, sd, al, first, last) => {
      if ((t < 0 && first && !h.capA) || (t > 1 && last && !h.capB)) return; // square ends at junctions
      if (d - hw < edgeD[i]) edgeD[i] = d - hw;
      if (d <= hw - 0.6) put(i, ROAD); else if (d <= hw) put(i, GUTTER); else if (d <= hw + 0.3) put(i, CURBC);
      else { const s = sd < 0 ? 0 : 1; if (sw[s] && d <= hw + 0.3 + sw[s]) put(i, WALK); } }); }
  for (const b of blds) fillRings([...b.outers, ...b.holes], i => put(i, BUILDING));
  await yieldUI();
  // crossings: mapped crossing ways, then crossing nodes on roads that have no crossing way
  const cross = (pts, r) => sweep(pts, r, (i, d, t, sd, al) => { if (XON[code[i]]) { code[i] = CROSS; stripe[i] = Math.floor(al / 0.5) & 1; } });
  const LAND = flags([WALK, PATH, GRASS, VERGE]), STREETC = flags([ROAD, GUTTER, CURBC, SERVICE]);
  const toPave = (p, q) => { // a crossing end left in the road (our carriageway can be a little wider than the real one) is carried on to the pavement, up to 5 m
    const L = Math.hypot(p[0] - q[0], p[1] - q[1]); if (L < 0.1) return p; const ux = (p[0] - q[0]) / L, uz = (p[1] - q[1]) / L; const i0 = idx(p[0], p[1]); if (i0 < 0 || !STREETC[code[i0]]) return p;
    for (let s = 0.25; s <= 5; s += 0.25) { const i = idx(p[0] + ux * s, p[1] + uz * s); if (i < 0 || code[i] === BUILDING) return p; if (LAND[code[i]]) return [p[0] + ux * (s + 0.6), p[1] + uz * (s + 0.6)]; } return p; };
  const xNodes = new Set(); for (const h of xings) { const n = h.pts.length; const pts = n < 2 ? h.pts : [toPave(h.pts[0], h.pts[1]), ...h.pts.slice(1, -1), toPave(h.pts[n - 1], h.pts[n - 2])]; cross(pts, 1.5); for (const id of h.nodes) xNodes.add(id); }
  let nCross = xings.length;
  for (const p of D.points) { if (p.kind !== 'crossing' || xNodes.has(p.id)) continue; const ws = nodeUse.get(p.id); if (!ws) continue; const h = ws[0];
    let a = null, b = null, bd = Infinity; for (let k = 1; k < h.pts.length; k++) { const d = segDist(p.x, p.z, h.pts[k - 1][0], h.pts[k - 1][1], h.pts[k][0], h.pts[k][1]).d; if (d < bd) { bd = d; a = h.pts[k - 1]; b = h.pts[k]; } }
    if (!a) continue; const L = Math.hypot(b[0] - a[0], b[1] - a[1]); if (L < 0.1) continue;
    const nx = -(b[1] - a[1]) / L, nz = (b[0] - a[0]) / L, e = h.hw + 0.6; cross([[p.x - nx * e, p.z - nz * e], [p.x + nx * e, p.z + nz * e]], 1.5); nCross++; }
  // verge: open ground within 6 m of a sidewalk, reached without passing a building, counts as grass
  { const q = new Int32Array(NC), dep = new Uint8Array(NC); let qh = 0, qt = 0; for (let i = 0; i < NC; i++) if (code[i] === WALK) { q[qt++] = i; dep[i] = 1; }
    while (qh < qt) { const i = q[qh++], d = dep[i]; if (d > 24) continue; const x = i % W;
      for (const j of [x > 0 ? i - 1 : -1, x < W - 1 ? i + 1 : -1, i - W, i + W]) if (j >= 0 && j < NC && !dep[j] && code[j] === GROUND) { code[j] = VERGE; dep[j] = d + 1; q[qt++] = j; } } }
  // where buildings cover a third or more of the ground round about (a town centre), that open ground is paving, not grass
  let nPaved = 0;
  { const B = 16, GW = Math.ceil(W / B), cnt = new Float64Array((GW + 1) * (GW + 1)); // summed area table of building cells per 4 m block
    for (let j = 0; j < H; j++) for (let i = 0; i < W; i++) if (code[j * W + i] === BUILDING) cnt[(((j / B) | 0) + 1) * (GW + 1) + ((i / B) | 0) + 1]++;
    for (let j = 1; j <= GW; j++) for (let i = 1; i <= GW; i++) cnt[j * (GW + 1) + i] += cnt[(j - 1) * (GW + 1) + i] + cnt[j * (GW + 1) + i - 1] - cnt[(j - 1) * (GW + 1) + i - 1];
    const frac = (bi, bj) => { const a = Math.max(0, bi - 4), b = Math.max(0, bj - 4), c = Math.min(GW, bi + 5), d = Math.min(GW, bj + 5); return (cnt[d * (GW + 1) + c] - cnt[b * (GW + 1) + c] - cnt[d * (GW + 1) + a] + cnt[b * (GW + 1) + a]) / ((c - a) * (d - b) * B * B); };
    for (let i = 0; i < NC; i++) if (code[i] === VERGE && frac(((i % W) / B) | 0, ((i / W) / B) | 0) >= 0.33) { code[i] = WALK; nPaved++; } }
  const surfaceAt = (x, z) => { if (x < X0 || z < Z0 || x >= X1 || z >= Z1) return OUT; return SURF[code[((z - Z0) * INV | 0) * W + ((x - X0) * INV | 0)]]; };
  const heightAt = (x, z) => surfaceAt(x, z).h;
  const nWalkCells = code.reduce((s, c) => s + (c === WALK ? 1 : 0), 0);

  // ---------- clearance: distance from each cell to the nearest cell the robot may not drive on ----------
  say('Working out how much room there is on the sidewalks'); await yieldUI();
  const clr = new Float32Array(NC);
  { const n = Math.max(W, H), f = new Float64Array(n), d = new Float64Array(n), v = new Int32Array(n), zz = new Float64Array(n + 1);
    for (let i = 0; i < W; i++) { for (let j = 0; j < H; j++) f[j] = DRIVE[code[j * W + i]] ? 1e10 : 0; dt1(f, d, v, zz, H); for (let j = 0; j < H; j++) clr[j * W + i] = d[j]; }
    for (let j = 0; j < H; j++) { const o = j * W; for (let i = 0; i < W; i++) f[i] = clr[o + i]; dt1(f, d, v, zz, W); for (let i = 0; i < W; i++) clr[o + i] = DRIVE[code[o + i]] ? Math.sqrt(d[i]) * CELL - CELL / 2 : -1; } }
  const clrAt = (x, z) => { const i = idx(x, z); return i < 0 ? -1 : clr[i]; };

  // ---------- static things from the map ----------
  say('Placing trees, lamp posts, benches and bins'); await yieldUI();
  const obstacles = [], obsGrid = new Grid(4), furniture = [], items = { cyl: [], box: [], crown: [] };
  const addObs = (x, z, r, h, kind) => { const o = { x, z, r, h, kind }; obstacles.push(o); obsGrid.add(o, x, z, r); return o; };
  const near = (x, z, r) => { for (const o of obsGrid.query(x, z, r + 1)) if (Math.hypot(o.x - x, o.z - z) < o.r + r) return o; return null; };
  const y0 = (x, z) => heightAt(x, z);
  const cyl = (x, z, r, h, color, kind) => { items.cyl.push({ x, y: y0(x, z), z, sx: r, sy: h, sz: r, ry: 0, color }); if (kind) addObs(x, z, r, h, kind); };
  const boxP = (x, z, w, h, d, ry, color) => items.box.push({ x, y: y0(x, z), z, sx: w, sy: h, sz: d, ry, color });
  const segAll = new Grid(10); for (const h of [...motor, ...foot, ...walks]) for (let i = 1; i < h.pts.length; i++) { const a = h.pts[i - 1], b = h.pts[i]; segAll.add([a, b], (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, Math.hypot(b[0] - a[0], b[1] - a[1]) / 2); }
  const dirAt = (x, z) => { let best = Infinity, ang = 0; for (const s of segAll.query(x, z, 12)) { const r = segDist(x, z, s[0][0], s[0][1], s[1][0], s[1][1]); if (r.d < best) { best = r.d; ang = Math.atan2(s[1][0] - s[0][0], s[1][1] - s[0][1]); } } return ang; };
  const snap = (x, z, ok, rmax = 6) => { // nearest cell whose code passes ok, within rmax
    const i0 = idx(x, z); if (i0 >= 0 && ok[code[i0]]) return [x, z];
    for (let r = 1; r <= rmax * INV; r++) for (let a = 0; a < 16; a++) { const px = x + Math.cos(a / 16 * 6.283) * r * CELL, pz = z + Math.sin(a / 16 * 6.283) * r * CELL, i = idx(px, pz); if (i >= 0 && ok[code[i]]) return [px, pz]; }
    return null; };
  const STAND = flags([WALK, PATH, GRASS, VERGE, CURBC, GROUND]), TREEOK = flags([WALK, PATH, GRASS, VERGE, CURBC, GROUND, WATER, PARKING]);
  let nTree = 0, nLamp = 0, nLampAdded = 0;
  const addTree = (x, z, s = 1) => { if (nTree > 2500) return; const i = idx(x, z); if (i < 0 || !TREEOK[code[i]] || near(x, z, 0.3)) return;
    nTree++; items.cyl.push({ x, y: y0(x, z), z, sx: 0.16, sy: 2.6, sz: 0.16, ry: 0, color: COL.trunk }); items.crown.push({ x, y: y0(x, z) + 3.4 * s, z, s: 1.6 * s * Rn.range(0.85, 1.2) }); addObs(x, z, 0.2, 2.6, 'tree'); };
  for (const p of D.points) if (p.kind === 'tree') addTree(p.x, p.z, clamp((num(p.tags.height) || 8) / 8, 0.7, 1.6));
  for (const row of D.treeRows) { const r = resample(row, 7); for (const p of r) addTree(p[0], p[1], Rn.range(0.85, 1.15)); }
  for (const p of D.points) {
    if (p.kind === 'tree' || p.kind === 'crossing' || idx(p.x, p.z) < 0) continue;
    const at = p.kind === 'bollard' || p.kind === 'block' ? (idx(p.x, p.z) >= 0 && code[idx(p.x, p.z)] !== BUILDING ? [p.x, p.z] : null) : snap(p.x, p.z, STAND); if (!at) continue; const [x, z] = at;
    if (near(x, z, 0.1)) continue; const a = dirAt(x, z);
    switch (p.kind) {
      case 'lamp': cyl(x, z, 0.09, 5.5, COL.pole, 'lamp post'); nLamp++; break;
      case 'bus stop': cyl(x, z, 0.05, 2.6, 0x9aa0a6, 'bus stop sign'); boxP(x, z, 0.5, 0.45, 0.04, a, 0x2a6fbf); items.box[items.box.length - 1].y += 2.1; furniture.push({ x, z, kind: 'bus stop' }); break;
      case 'bench': { boxP(x, z, 1.6, 0.45, 0.45, a, COL.bench); items.box[items.box.length - 1].y += 0.22; for (const u of [-0.5, 0.5]) addObs(x + Math.sin(a) * u, z + Math.cos(a) * u, 0.3, 0.9, 'bench'); furniture.push({ x, z, kind: 'bench' }); break; }
      case 'bin': cyl(x, z, 0.28, 0.95, COL.bin, 'public bin'); furniture.push({ x, z, kind: 'public bin' }); break;
      case 'recycling': boxP(x, z, 1.4, 1.4, 1.0, a, 0x3a77c4); addObs(x, z, 0.75, 1.4, 'recycling container'); break;
      case 'post box': boxP(x, z, 0.5, 1.2, 0.5, a, 0x3355aa); addObs(x, z, 0.32, 1.2, 'post box'); break;
      case 'bike rack': boxP(x, z, 1.2, 0.8, 0.08, a, 0x8a8f94); for (const u of [-0.4, 0.4]) addObs(x + Math.sin(a) * u, z + Math.cos(a) * u, 0.2, 0.8, 'bike rack'); break;
      case 'hydrant': cyl(x, z, 0.14, 0.7, 0xb0302a, 'fire hydrant'); break;
      case 'bollard': cyl(x, z, 0.1, 0.9, 0x55595e, 'bollard'); break;
      case 'block': boxP(x, z, 0.8, 0.6, 0.8, a, 0x9a978f); addObs(x, z, 0.45, 0.6, 'concrete block'); break;
    } }
  // street lamps where the map has (almost) none: one every ~32 m at the curb edge of the added sidewalks
  const LAMPOK = flags([WALK, GRASS, VERGE]);
  if (nLamp < 6) for (const h of motor) for (const s of [0, 1]) { const line = resample(offsetPolyline(h.pts, (s ? -1 : 1) * (h.hw + 0.3 + 0.35)), 32);
    for (const p of line.slice(1)) { const i = idx(p[0], p[1]); if (i < 0 || !LAMPOK[code[i]] || near(p[0], p[1], 2.5) || nLampAdded > 220) continue; cyl(p[0], p[1], 0.09, 5.5, COL.pole, 'lamp post'); nLampAdded++; } }
  // parked cars along the curb where the map says there is parking, or on built-up residential streets
  const carCols = [0x8a1f1f, 0x1f3f8a, 0xdddddd, 0x222222, 0x6f6f6f, 0x9a9a9a, 0x2f5f3a];
  let nParked = 0;
  for (const h of motor) { if (!/^(residential|tertiary|unclassified|secondary|living_street)$/.test(h.tags.highway) || h.hw < 3.4) continue;
    for (const s of [0, 1]) { const has = h.park.tagged ? h.park.side[s] : (h.built && h.tags.highway !== 'secondary' && Rn() < 0.45); if (!has) continue;
      const line = resample(offsetPolyline(h.pts, (s ? -1 : 1) * (h.hw - 1.1)), 1); const n = line.length;
      for (let k = 12; k < n - 12 && nParked < 90; k += Rn.int(6, 8)) { if (Rn() < 0.35) continue; const a = line[k - 2], b = line[k + 2], p = line[k]; const ang = Math.atan2(b[0] - a[0], b[1] - a[1]);
        const pts3 = [-1.4, 0, 1.4].map(u => [p[0] + Math.sin(ang) * u, p[1] + Math.cos(ang) * u]); if (pts3.some(q => { const i = idx(q[0], q[1]); return i < 0 || (code[i] !== ROAD && code[i] !== GUTTER); })) continue;
        if (pts3.some(q => near(q[0], q[1], 1.0))) continue; items.box.push({ x: p[0], y: 0, z: p[1], sx: 1.8, sy: 1.4, sz: 4.4, ry: ang, color: Rn.pick(carCols) }); nParked++;
        for (const q of pts3) addObs(q[0], q[1], 0.95, 1.4, 'parked car'); } } }

  // ---------- route: the shortest loop round the block that holds (or is next to) the picked point ----------
  say('Finding a route round the block'); await yieldUI();
  const G = W >> 1, GN = G * G, CC = 0.5; // routing grid, 0.5 m cells
  const cclr = new Float32Array(GN), fac = new Uint16Array(GN), solid = new Uint8Array(GN), nearObs = new Uint8Array(GN);
  for (const o of obstacles) { const r = o.r + 0.45; for (let gj = Math.floor((o.z - r - Z0) / CC); gj <= Math.floor((o.z + r - Z0) / CC); gj++) for (let gi = Math.floor((o.x - r - X0) / CC); gi <= Math.floor((o.x + r - X0) / CC); gi++) {
    if (gi < 0 || gj < 0 || gi >= G || gj >= G) continue; if (Math.hypot(X0 + (gi + 0.5) * CC - o.x, Z0 + (gj + 0.5) * CC - o.z) <= r) nearObs[gj * G + gi] = 1; } }
  const dRoad = new Float32Array(GN); { const f = new Float64Array(G), d = new Float64Array(G), v = new Int32Array(G), zz = new Float64Array(G + 1), RD = flags([ROAD, GUTTER, CURBC]); // distance to the curb, coarse
    for (let i = 0; i < G; i++) { for (let j = 0; j < G; j++) f[j] = RD[code[2 * j * W + 2 * i]] ? 0 : 1e10; dt1(f, d, v, zz, G); for (let j = 0; j < G; j++) dRoad[j * G + i] = d[j]; }
    for (let j = 0; j < G; j++) { for (let i = 0; i < G; i++) f[i] = dRoad[j * G + i]; dt1(f, d, v, zz, G); for (let i = 0; i < G; i++) dRoad[j * G + i] = Math.sqrt(d[i]) * CC; } }
  for (let gj = 0; gj < G; gj++) for (let gi = 0; gi < G; gi++) { const f0 = 2 * gj * W + 2 * gi; const a4 = clr[f0], b4 = clr[f0 + 1], c4 = clr[f0 + W], d4 = clr[f0 + W + 1], m0 = Math.min(a4, b4, c4, d4), m = m0 < 0 ? m0 : (a4 + b4 + c4 + d4) / 4; const c = gj * G + gi; cclr[c] = m;
    const k = code[f0]; solid[c] = SOLID[k]; // cost per step: about 1.1 m in from the curb (the arm reaches the gutter), sidewalk over path, crossing and grass, off street furniture
    fac[c] = Math.min(400, Math.round(10 * (1 + 2 * clamp(1 - m, 0, 1) + 0.7 * clamp(dRoad[c] - 1.4, 0, 3)) * (k === GRASS || k === VERGE ? 3 : k === PATH ? 1.15 : k === CROSS ? 6 : 1) * (nearObs[c] ? 4 : 1))); }
  const dist = new Int32Array(GN * 2), prev = new Int32Array(GN * 2), BIG = 0x7fffffff, DI = [1, -1, 0, 0, 1, 1, -1, -1], DJ = [0, 0, 1, -1, 1, -1, 1, -1];
  // Dijkstra on (cell, parity); crossing the ray from the anchor (row aj, towards +x if dir > 0) flips the parity,
  // so a path from (s, 0) to (s, 1) is a loop that goes round the anchor. dir = 0: no ray (plain search).
  function search(si, sj, safe, ai, aj, dir, capCost, target) {
    dist.fill(BIG); prev.fill(-1); const B = 2048, bk = Array.from({ length: B }, () => []); const s0 = (sj * G + si) * 2; dist[s0] = 0; bk[0].push(s0); let cur = 0, pend = 1;
    while (pend > 0 && cur <= capCost) { const b = bk[cur & (B - 1)]; if (!b.length) { cur++; continue; } const s = b.pop(); pend--; if (dist[s] !== cur) continue; if (s === target) return true;
      const c = s >> 1, par = s & 1, i = c % G, j = (c / G) | 0;
      for (let k = 0; k < 8; k++) { const ni = i + DI[k], nj = j + DJ[k]; if (ni < 0 || nj < 0 || ni >= G || nj >= G) continue; const nc = nj * G + ni; if (!safe[nc]) continue;
        if (k > 3 && (!safe[j * G + ni] || !safe[nj * G + i])) continue; let np = par;
        if (dir && (j <= aj) !== (nj <= aj) && (dir > 0 ? i + ni > 2 * ai : i + ni < 2 * ai)) np ^= 1;
        const ns = nc * 2 + np, nd = cur + (k < 4 ? (fac[c] + fac[nc]) >> 1 : ((fac[c] + fac[nc]) * 0.7071) | 0); if (nd < dist[ns]) { dist[ns] = nd; prev[ns] = s; bk[nd & (B - 1)].push(ns); pend++; } } }
    return false;
  }
  const trace = (t) => { const out = []; let s = t; while (s >= 0) { out.push(s >> 1); s = prev[s]; } return out.reverse(); };
  const cellXZ = (c) => [X0 + ((c % G) + 0.5) * CC, Z0 + (((c / G) | 0) + 0.5) * CC];
  const pathLen = (cells) => { let L = 0; for (let k = 1; k < cells.length; k++) { const a = cells[k - 1], b = cells[k]; L += (a % G !== b % G && ((a / G) | 0) !== ((b / G) | 0)) ? 0.7071 : 0.5; } return L; };
  // anchors: block interiors (buildings, plots, water, parking) nearest the picked point, in the order a flood from it meets them
  const lab = new Int32Array(GN).fill(-1), sizes = []; { const st = new Int32Array(GN); for (let c0 = 0; c0 < GN; c0++) { if (!solid[c0] || lab[c0] >= 0) continue; const L = sizes.length; let sp = 0, n = 0; st[sp++] = c0; lab[c0] = L;
    while (sp) { const c = st[--sp]; n++; const i = c % G; for (const d of [i > 0 ? c - 1 : -1, i < G - 1 ? c + 1 : -1, c - G, c + G]) if (d >= 0 && d < GN && solid[d] && lab[d] < 0) { lab[d] = L; st[sp++] = d; } } sizes.push(n); } }
  const pc = Math.floor((0 - Z0) / CC) * G + Math.floor((0 - X0) / CC); const anchors = [];
  { const seen = new Uint8Array(GN), q = new Int32Array(GN), got = new Set(); let qh = 0, qt = 0; q[qt++] = pc; seen[pc] = 1;
    while (qh < qt && anchors.length < 4) { const c = q[qh++]; const L = lab[c]; if (L >= 0 && !got.has(L)) { got.add(L); if (sizes[L] >= 400) anchors.push(c); }
      const i = c % G; for (const d of [i > 0 ? c - 1 : -1, i < G - 1 ? c + 1 : -1, c - G, c + G]) if (d >= 0 && d < GN && !seen[d]) { seen[d] = 1; q[qt++] = d; } } }
  let loop = null, routeNote = '', runs = 0; const rlog = [], tRoute = performance.now();
  const safeAt = (thr, off) => { const s = new Uint8Array(GN); for (let c = 0; c < GN; c++) s[c] = cclr[c] >= thr && !(off && off[c]) ? 1 : 0; return s; };
  const compOf = (safe) => { if (safe.comp) return safe.comp; const comp = new Int32Array(GN).fill(-1), size = [], st = new Int32Array(GN); // 4-connected pieces of safe ground
    for (let c0 = 0; c0 < GN; c0++) { if (!safe[c0] || comp[c0] >= 0) continue; const L = size.length; let sp = 0, n = 0; st[sp++] = c0; comp[c0] = L;
      while (sp) { const c = st[--sp]; n++; const i = c % G; for (const d of [i > 0 ? c - 1 : -1, i < G - 1 ? c + 1 : -1, c - G, c + G]) if (d >= 0 && d < GN && safe[d] && comp[d] < 0) { comp[d] = L; st[sp++] = d; } } size.push(n); }
    safe.comp = comp; safe.size = size; return comp; };
  const tryLoop = (safe, ai, aj, minL) => { const comp = compOf(safe); for (const dir of [1, -1]) { if (runs >= 16) return null; // start at the roomiest cell of the first safe stretch along the ray that is part of a big piece
    let best = -1, i = ai; for (;;) { while (i >= 0 && i < G && !safe[aj * G + i]) i += dir; if (i < 0 || i >= G || safe.size[comp[aj * G + i]] >= 300) break; while (i >= 0 && i < G && safe[aj * G + i]) i += dir; }
    if (i < 0 || i >= G) continue;
    for (let bc = -1; i >= 0 && i < G && safe[aj * G + i]; i += dir) if (cclr[aj * G + i] > bc) { bc = cclr[aj * G + i]; best = i; }
    runs++; const s = aj * G + best; if (!search(best, aj, safe, ai, aj, dir, 400000, s * 2 + 1)) continue;
    const cells = trace(s * 2 + 1); cells.pop(); const L = pathLen(cells); if (L >= minL && L <= 3200) return cells; } return null; };
  const crossings = (cells) => { let n = 0, was = false; for (const c of [...cells, cells[0]]) { const on = code[2 * ((c / G) | 0) * W + 2 * (c % G)] === CROSS; if (on && !was) n++; was = on; } return n; };
  // first choice: a block (ground bounded by carriageways and curbs) next to the point, its middle kept off so the loop follows its rim.
  // Blocks are tried in the order a flood from the point meets them; the point's own block wins unless its loop has to cross streets.
  { const ST = flags([ROAD, GUTTER, CURBC, CROSS]), street = new Uint8Array(GN);
    for (let c = 0; c < GN; c++) { const f0 = 2 * ((c / G) | 0) * W + 2 * (c % G); street[c] = ST[code[f0]] | ST[code[f0 + 1]] | ST[code[f0 + W]] | ST[code[f0 + W + 1]]; }
    const blk = new Int32Array(GN).fill(-1), bEdge = [], bSize = [], st = new Int32Array(GN);
    for (let c0 = 0; c0 < GN; c0++) { if (street[c0] || blk[c0] >= 0) continue; const L = bSize.length; let sp = 0, n = 0, edge = false; st[sp++] = c0; blk[c0] = L;
      while (sp) { const c = st[--sp]; n++; const i = c % G, j = (c / G) | 0; if (i === 0 || j === 0 || i === G - 1 || j === G - 1) edge = true;
        for (const d of [i > 0 ? c - 1 : -1, i < G - 1 ? c + 1 : -1, c - G, c + G]) if (d >= 0 && d < GN && !street[d] && blk[d] < 0) { blk[d] = L; st[sp++] = d; } }
      bSize.push(n); bEdge.push(edge); }
    const cands = []; { const seen = new Uint8Array(GN), q = new Int32Array(GN), got = new Set(); let qh = 0, qt = 0; q[qt++] = pc; seen[pc] = 1;
      while (qh < qt && cands.length < 4) { const c = q[qh++]; const L = blk[c]; if (L >= 0 && !got.has(L)) { got.add(L); if (!bEdge[L] && bSize[L] >= 800) cands.push(L); }
        const i = c % G; for (const d of [i > 0 ? c - 1 : -1, i < G - 1 ? c + 1 : -1, c - G, c + G]) if (d >= 0 && d < GN && !seen[d]) { seen[d] = 1; q[qt++] = d; } } }
    let pick = null; if (opts.debug) rlog.blk = { blk, G, cclr, street, dRoad, L0: cands[0], search, safeAt, dist, fac, compOf }; rlog.push({ blocks: bSize.length, met: [...cands].map(L => ({ L, size: bSize[L] })) });
    // the rim is the first 3 m in from the curb; where trees or beds fill that (wide avenues), it is let out to 7 and then 12 m
    for (const L of cands) { if (runs >= 10) break; let a = -1, ad = 0; for (let c = 0; c < GN; c++) if (blk[c] === L && dRoad[c] > ad) { ad = dRoad[c]; a = c; }
      if (ad <= 3) { rlog.push({ L, skip: 'no middle' }); continue; } let cells = null, thr = 0.6;
      for (const [rim, t] of [[3, 0.6], [7, 0.6], [12, 0.6], [3, 0.45]]) { if (rim >= ad - 1 || runs >= 10) continue; const mid = new Uint8Array(GN); for (let c = 0; c < GN; c++) if (blk[c] === L && dRoad[c] > rim) mid[c] = 1;
        cells = tryLoop(safeAt(t, mid), a % G, (a / G) | 0, 60); rlog.push({ L, rim, t, found: cells ? Math.round(pathLen(cells)) : 0, runs }); if (cells) { thr = t; break; } }
      if (!cells) continue; const cand = { cells, thr, cross: crossings(cells), len: pathLen(cells), own: L === cands[0] };
      if (!pick || (pick.cross > 0 && cand.cross === 0 && cand.len >= 150) || (pick.len < 150 && cand.len >= 150 && cand.cross <= pick.cross)) pick = cand;
      if (pick.cross === 0 && pick.len >= 150) break; }
    if (pick) { loop = pick.cells; routeNote = 'loop round the block' + (pick.own ? '' : ' next to the point') + (pick.thr < 0.6 ? ' (narrow in places)' : ''); } }
  // otherwise: round the nearest buildings or plots that lie wholly inside the map, at least 200 m
  const edgeLab = new Uint8Array(sizes.length); for (let c = 0; c < GN; c++) { const i = c % G, j = (c / G) | 0; if (lab[c] >= 0 && (i === 0 || j === 0 || i === G - 1 || j === G - 1)) edgeLab[lab[c]] = 1; }
  for (const thr of [0.6, 0.45, 0.38]) { if (loop || runs >= 16) break; const safe = safeAt(thr);
    for (const a of anchors) { if (loop || runs >= 16) break; if (edgeLab[lab[a]]) continue; loop = tryLoop(safe, a % G, (a / G) | 0, 200); if (loop) routeNote = 'loop round the nearest buildings' + (thr < 0.6 ? ' (narrow in places)' : ''); } }
  const tRouteEnd = performance.now(); let routePts, closed = true;
  const smooth = (p, cl) => { const n = p.length, out = []; for (let i = 0; i < n; i++) { let x = 0, z = 0, w = 0; for (let k = -2; k <= 2; k++) { const j = cl ? (i + k + n) % n : clamp(i + k, 0, n - 1); x += p[j][0]; z += p[j][1]; w++; } out.push([x / w, z / w]); } return out; };
  if (loop) routePts = resample(smooth(loop.map(cellXZ), true), 1.0, true);
  else { // fallback: out and back along the sidewalks from the nearest roomy cell
    const safe = new Uint8Array(GN); for (let c = 0; c < GN; c++) safe[c] = cclr[c] >= 0.45 ? 1 : 0; let s = -1, bd = Infinity;
    for (let c = 0; c < GN; c++) if (safe[c]) { const [x, z] = cellXZ(c); const d = x * x + z * z; if (d < bd) { bd = d; s = c; } }
    if (s < 0 || bd > 150 * 150) throw new Error('No sidewalks or footpaths wide enough for the robot were found near this point. Try a place in a town or city centre.');
    search(s % G, (s / G) | 0, safe, 0, 0, 0, 14000, -1); let far = -1, fd = -1; const [sx, sz] = cellXZ(s);
    for (let c = 0; c < GN; c++) if (dist[c * 2] < BIG) { const [x, z] = cellXZ(c); const d = Math.hypot(x - sx, z - sz); if (d > fd) { fd = d; far = c; } }
    let cells = trace(far * 2); const there = resample(smooth(cells.map(cellXZ), false), 1.0); const one = there.slice(0, 400);
    if (one.length < 40) throw new Error('The sidewalks near this point are too short or too broken up to make a robot route. Try another spot.');
    routePts = [...one, ...one.slice(0, -1).reverse()]; closed = false; routeNote = 'out and back (no loop found)'; }
  // keep every point on drivable ground with room for the robot
  let tight = 0;
  for (const p of routePts) { if (clrAt(p[0], p[1]) >= 0.55) continue; let bx = p[0], bz = p[1], bc = clrAt(p[0], p[1]);
    for (let dj = -4; dj <= 4; dj++) for (let di = -4; di <= 4; di++) { const x = p[0] + di * CELL, z = p[1] + dj * CELL, c = clrAt(x, z); if (c > bc + 1e-6) { bc = c; bx = x; bz = z; } }
    p[0] = bx; p[1] = bz; if (bc < 0.6) tight++; }
  { const out = []; const n = routePts.length; // a nudged point can leave a gap: fill it back to about 1 m spacing where the ground between is drivable
    for (let k = 0; k < n; k++) { const a = routePts[k], b = routePts[(k + 1) % n]; out.push(a); if (!closed && k === n - 1) break; const g = Math.hypot(b[0] - a[0], b[1] - a[1]);
      for (let m = 1, q = Math.ceil(g) ; g > 1.5 && m < q; m++) { const x = a[0] + (b[0] - a[0]) * m / q, z = a[1] + (b[1] - a[1]) * m / q; if (clrAt(x, z) >= 0.25) out.push([x, z]); } }
    routePts = out; }
  if (closed) { // start nearest the picked point; road on the same side as in world_random (the [fz, -fx] side)
    let k0 = 0, kd = Infinity; routePts.forEach((p, k) => { const d = p[0] * p[0] + p[1] * p[1]; if (d < kd) { kd = d; k0 = k; } }); routePts = [...routePts.slice(k0), ...routePts.slice(0, k0)];
    if (shoelace(routePts) < 0) routePts = [routePts[0], ...routePts.slice(1).reverse()]; }
  const mainLen = polyLength(closed ? [...routePts, routePts[0]] : routePts);
  const routes = closed ? [{ name: 'Loop round the block', pts: routePts, closed: true, length: mainLen }, { name: 'Loop, other way round', pts: [routePts[0], ...routePts.slice(1).reverse()], closed: true, length: mainLen }]
    : [{ name: 'Out and back', pts: routePts, closed: false, length: mainLen }, { name: 'Out only', pts: routePts.slice(0, Math.ceil(routePts.length / 2)), closed: false, length: mainLen / 2 }];
  const r0 = routePts[0], r3 = routePts[Math.min(3, routePts.length - 1)], heading0 = Math.atan2(r3[0] - r0[0], r3[1] - r0[1]);
  const start = { x: r0[0], z: r0[1], h: heightAt(r0[0], r0[1]), heading: heading0 };

  // ---------- dock (collection point and charger) and drop zone, on drivable ground joined to the route ----------
  const reach = new Uint8Array(NC); { const q = new Int32Array(NC); let qh = 0, qt = 0; const s0 = idx(r0[0], r0[1]); if (s0 >= 0) { q[qt++] = s0; reach[s0] = 1; }
    while (qh < qt) { const i = q[qh++], x = i % W; for (const j of [x > 0 ? i - 1 : -1, x < W - 1 ? i + 1 : -1, i - W, i + W]) if (j >= 0 && j < NC && !reach[j] && DRIVE[code[j]]) { reach[j] = 1; q[qt++] = j; } } }
  const nearRoute = routePts.filter((_, k) => k < 25 || k > routePts.length - 25);
  const offRoute = (x, z) => { let m = Infinity; for (const p of nearRoute) m = Math.min(m, Math.hypot(p[0] - x, p[1] - z)); return m; };
  let dock = null, best = -Infinity;
  for (const need of [0.6, 0.42]) { if (dock) break;
    for (let dz = -14; dz <= 14; dz += 0.5) for (let dx = -14; dx <= 14; dx += 0.5) { if (dx * dx + dz * dz > 196) continue; const x = r0[0] + dx, z = r0[1] + dz, i = idx(x, z); if (i < 0 || !reach[i] || clr[i] < need) continue;
      const ex = x + Math.sin(heading0) * 2.6, ez = z + Math.cos(heading0) * 2.6, j = idx(ex, ez); if (j < 0 || !reach[j] || clr[j] < need) continue; if (near(x, z, 1.0) || near(ex, ez, 0.9)) continue;
      const sc = Math.min(offRoute(x, z), offRoute(ex, ez), 1.6) * 3 + Math.min(clr[i], 1.2) * 1.5 + Math.min(clr[j], 1.2) - Math.hypot(dx, dz) * 0.15; if (sc > best) { best = sc; dock = { x, z, h: heightAt(x, z), heading: heading0 }; } } }
  if (!dock) dock = { x: r0[0], z: r0[1], h: heightAt(r0[0], r0[1]), heading: heading0 };
  const dropZone = { x: dock.x + Math.sin(heading0) * 2.6, z: dock.z + Math.cos(heading0) * 2.6 };

  // ---------- things left in the robot's way on the sidewalk along the route ----------
  const group = new THREE.Group(), props = new THREE.Group(); group.add(props);
  const tMat = new THREE.MeshStandardMaterial({ color: COL.trunk }), coneGeo = new THREE.ConeGeometry(0.18, 0.7, 12), coneMat = new THREE.MeshStandardMaterial({ color: 0xff6a13 });
  const blockers = [], nBlock = opts.obstacles ?? 10, BLOCKOK = flags([WALK, PATH]);
  for (let k = 0, tries = 0; k < nBlock && tries < nBlock * 20; tries++) {
    const n = routePts.length; const ri = Rn.int(0, n - 1); if (closed ? Math.min(ri, n - ri) < 12 : ri < 12) continue; const p = routePts[ri], q2 = routePts[(ri + 1) % n];
    const a = Math.atan2(q2[0] - p[0], q2[1] - p[1]), off = Rn() < 0.15 ? Rn.range(-0.4, 0.4) : (Rn() < 0.5 ? -1 : 1) * Rn.range(0.6, 0.95), // most to one side, leaving a way past
       x = p[0] + Math.cos(a) * off, z = p[1] - Math.sin(a) * off, i = idx(x, z);
    if (i < 0 || !BLOCKOK[code[i]] || near(x, z, 0.6) || Math.hypot(x - dock.x, z - dock.z) < 4.5 || Math.hypot(x - dropZone.x, z - dropZone.z) < 4.5) continue; const y = heightAt(x, z);
    const kind = Rn.weighted(['cone', 'cones', 'barrier', 'branch', 'scooter', 'sign'], [3, 2, 2, 2, 2, 1]);
    if (kind === 'cone' || kind === 'cones') { const m = kind === 'cones' ? 3 : 1; for (let q = 0; q < m; q++) { const ox = x + Math.sin(a) * q * 0.9, oz = z + Math.cos(a) * q * 0.9; const c = new THREE.Mesh(coneGeo, coneMat); c.position.set(ox, y + 0.35, oz); c.castShadow = true; props.add(c); addObs(ox, oz, 0.2, 0.7, 'traffic cone'); } }
    else if (kind === 'barrier') { const g = new THREE.Mesh(new THREE.BoxGeometry(1.4, 0.9, 0.08), new THREE.MeshStandardMaterial({ color: 0xf2f2f2 })); g.position.set(x, y + 0.45, z); g.rotation.y = a + Math.PI / 2 + Rn.range(-0.3, 0.3); g.castShadow = true; props.add(g);
      const s2 = Math.cos(g.rotation.y), c2 = Math.sin(g.rotation.y); for (const u of [-0.5, 0, 0.5]) addObs(x + u * s2, z - u * c2, 0.2, 0.9, 'A-frame barrier'); }
    else if (kind === 'branch') { const g = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.1, 2.2, 6), tMat); g.rotation.z = Math.PI / 2; g.rotation.y = a + Rn.range(-1, 1); g.position.set(x, y + 0.1, z); props.add(g);
      for (const u of [-0.8, 0, 0.8]) addObs(x + u * Math.cos(g.rotation.y), z - u * Math.sin(g.rotation.y), 0.15, 0.2, 'fallen branch'); }
    else if (kind === 'scooter') { const g = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.15, 1.1), new THREE.MeshStandardMaterial({ color: 0x2a9d6a })); g.position.set(x, y + 0.12, z); g.rotation.y = Rn.range(0, 6.28); props.add(g);
      for (const u of [-0.4, 0, 0.4]) addObs(x + u * Math.sin(g.rotation.y), z + u * Math.cos(g.rotation.y), 0.18, 0.3, 'e-scooter (lying)'); }
    else { const g = new THREE.Mesh(new THREE.BoxGeometry(0.7, 1.1, 0.06), new THREE.MeshStandardMaterial({ color: 0xffb000 })); g.position.set(x, y + 0.55, z); g.rotation.y = a + Math.PI / 2; props.add(g); addObs(x, z, 0.38, 1.1, 'sidewalk sign'); }
    blockers.push({ x, z, kind }); k++; }

  // ---------- 3D scene ----------
  say('Building the 3D scene'); await yieldUI();
  const rgba = new Uint8Array(NC * 4), mask = new Uint8Array(NC * 2), F = new Float32Array(NC); // F: signed distance into raised ground (m), exact near carriageway edges
  for (let i = 0; i < NC; i++) { const c = code[i]; let col = RGB[c]; if (c === CROSS && stripe[i]) col = 0xe9e9e4; const nz = ((((i * 2654435761) >>> 0) >>> 27) - 16) * (c === GRASS || c === VERGE ? 1.6 : 0.6);
    const r = (col >> 16) + nz, g = ((col >> 8) & 255) + nz, b = (col & 255) + nz; rgba[i * 4] = r < 0 ? 0 : r > 255 ? 255 : r; rgba[i * 4 + 1] = g < 0 ? 0 : g > 255 ? 255 : g; rgba[i * 4 + 2] = b < 0 ? 0 : b > 255 ? 255 : b; rgba[i * 4 + 3] = 255;
    const up = !LOW[c], e = edgeD[i]; const f = (e > -0.45 && e < 0.45 && (e > 0) === up) ? e : up ? 0.125 : -0.125; F[i] = f; mask[i * 2 + 1] = Math.round(128 + f * 255); }
  const tex = new THREE.DataTexture(rgba, W, H, THREE.RGBAFormat); tex.colorSpace = THREE.SRGBColorSpace; tex.minFilter = THREE.LinearMipmapLinearFilter; tex.magFilter = THREE.LinearFilter; tex.generateMipmaps = true; tex.anisotropy = 8; tex.needsUpdate = true;
  const am = new THREE.DataTexture(mask, W, H, THREE.RGFormat); am.minFilter = THREE.LinearMipmapLinearFilter; am.magFilter = THREE.LinearFilter; am.generateMipmaps = true; am.needsUpdate = true;
  const quad = (y) => { const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute([X0, y, Z0, X0, y, Z1, X1, y, Z1, X1, y, Z0], 3));
    g.setAttribute('normal', new THREE.Float32BufferAttribute([0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0], 3)); g.setAttribute('uv', new THREE.Float32BufferAttribute([0, 0, 0, 1, 1, 1, 1, 0], 2)); g.setIndex([0, 1, 2, 0, 2, 3]); return g; };
  const low = new THREE.Mesh(quad(0), new THREE.MeshStandardMaterial({ map: tex, roughness: 0.95 })); low.receiveShadow = true; group.add(low);
  const high = new THREE.Mesh(quad(CURB), new THREE.MeshStandardMaterial({ map: tex, alphaMap: am, alphaTest: 0.5, roughness: 0.95 })); high.receiveShadow = true; group.add(high);
  // curb faces: marching squares on F (its zero contour is the edge the alpha test draws), one mesh
  { const pos = []; const ME = [[], [[3, 0]], [[0, 1]], [[3, 1]], [[1, 2]], [[3, 0], [1, 2]], [[0, 2]], [[3, 2]], [[2, 3]], [[0, 2]], [[0, 1], [2, 3]], [[1, 2]], [[1, 3]], [[0, 1]], [[3, 0]], []];
    for (let j = 0; j < H - 1; j++) for (let i = 0; i < W - 1; i++) { const a = j * W + i, f0 = F[a], f1 = F[a + 1], f2 = F[a + W + 1], f3 = F[a + W]; const c = (f0 > 0 ? 1 : 0) | (f1 > 0 ? 2 : 0) | (f2 > 0 ? 4 : 0) | (f3 > 0 ? 8 : 0); if (c === 0 || c === 15) continue;
      const x = X0 + (i + 0.5) * CELL, z = Z0 + (j + 0.5) * CELL, t = (p, q) => p / (p - q);
      const e = [[x + CELL * t(f0, f1), z], [x + CELL, z + CELL * t(f1, f2)], [x + CELL * t(f3, f2), z + CELL], [x, z + CELL * t(f0, f3)]];
      for (const [p, q] of ME[c]) { const P = e[p], Q = e[q]; pos.push(P[0], 0, P[1], Q[0], 0, Q[1], Q[0], CURB, Q[1], P[0], 0, P[1], Q[0], CURB, Q[1], P[0], CURB, P[1]); } }
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.computeVertexNormals();
    const m = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ color: COL.curb, roughness: 0.9, side: THREE.DoubleSide })); m.receiveShadow = true; group.add(m); }
  // dashed centre lines on two-way streets
  { const pts = [], yellow = lon < -30; for (const h of motor) { if (h.oneway || h.hw < 2.8) continue; const r = resample(h.pts, 1);
      for (let k = 0; k + 1 < r.length; k++) { if (k % 6 >= 3) continue; const a = r[k], b = r[k + 1], i = idx((a[0] + b[0]) / 2, (a[1] + b[1]) / 2); if (i < 0 || code[i] !== ROAD) continue; pts.push(a[0], 0.01, a[1], b[0], 0.01, b[1]); } }
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3)); group.add(new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color: yellow ? 0xe8d36a : 0xeeeeee }))); }
  // buildings: extruded footprints in one mesh; walls (outer edges only) for the lidar and collisions
  const segments = [];
  { const pos = [], nor = [], col = []; const c0 = new THREE.Color(COL.bld), cr = new THREE.Color(COL.roof), cc = new THREE.Color();
    for (const b of blds) { const t = b.tags; const hgt = clamp(num(t.height) || (num(t['building:levels']) ? num(t['building:levels']) * 3.2 : 8), 2.5, 320), top = CURB + hgt; const tint = 0.9 + R2() * 0.18;
      const rings = [...b.outers.map(r => [r, false]), ...b.holes.map(r => [r, true])];
      for (const [r, hole] of rings) { const A = shoelace(r), air = (A > 0 ? 1 : -1) * (hole ? -1 : 1); cc.copy(c0).multiplyScalar(tint);
        for (let k = 0; k < r.length; k++) { const p = r[k], q = r[(k + 1) % r.length]; const dx = q[0] - p[0], dz = q[1] - p[1], L = Math.hypot(dx, dz); if (L < 1e-3) continue; const nx = dz / L * air, nz = -dx / L * air;
          const quadV = (-dz * nx + dx * nz) > 0 ? [p, q] : [q, p]; const [u, v] = quadV; // wind so the face looks out
          pos.push(u[0], 0, u[1], v[0], 0, v[1], v[0], top, v[1], u[0], 0, u[1], v[0], top, v[1], u[0], top, u[1]); for (let m = 0; m < 6; m++) { nor.push(nx, 0, nz); col.push(cc.r, cc.g, cc.b); } }
        const sr = simplify(r, 0.15); for (let k = 0; k < sr.length; k++) { const p = sr[k], q = sr[(k + 1) % sr.length]; const mx = (p[0] + q[0]) / 2, mz = (p[1] + q[1]) / 2, L = Math.hypot(q[0] - p[0], q[1] - p[1]); if (L < 0.2 || Math.abs(mx) > RAD + 5 || Math.abs(mz) > RAD + 5) continue;
          const nx = (q[1] - p[1]) / L * 0.5, nz = -(q[0] - p[0]) / L * 0.5, i1 = idx(mx + nx, mz + nz), i2 = idx(mx - nx, mz - nz); if (i1 >= 0 && i2 >= 0 && code[i1] === BUILDING && code[i2] === BUILDING) continue; // party wall inside a block
          segments.push([p[0], p[1], q[0], q[1], hgt]); } }
      for (const outer of b.outers) { const v2 = (r) => r.map(p => new THREE.Vector2(p[0], p[1])); const holes = outer === b.outers[0] ? b.holes : []; let tri; try { tri = THREE.ShapeUtils.triangulateShape(v2(outer), holes.map(v2)); } catch (e) { continue; }
        const all = [outer, ...holes].flat(); cc.copy(cr).multiplyScalar(tint);
        for (const [a, b2, c] of tri) { const A = all[a], B = all[b2], C = all[c]; const up = (B[1] - A[1]) * (C[0] - A[0]) - (B[0] - A[0]) * (C[1] - A[1]) > 0; const [p, q, r] = up ? [A, B, C] : [A, C, B];
          pos.push(p[0], top, p[1], q[0], top, q[1], r[0], top, r[1]); for (let m = 0; m < 3; m++) { nor.push(0, 1, 0); col.push(cc.r, cc.g, cc.b); } } } }
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3)); g.setAttribute('color', new THREE.Float32BufferAttribute(col, 3));
    const m = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.9 })); m.castShadow = true; m.receiveShadow = true; group.add(m); }
  // small things as a few instanced meshes
  { const cylG = new THREE.CylinderGeometry(0.8, 1, 1, 8).translate(0, 0.5, 0), boxG = new THREE.BoxGeometry(1, 1, 1).translate(0, 0.5, 0), crownG = new THREE.IcosahedronGeometry(1, 0);
    const mk = (geo, list, mat, fn) => { if (!list.length) return; const im = new THREE.InstancedMesh(geo, mat, list.length); const m4 = new THREE.Matrix4(), q = new THREE.Quaternion(), e = new THREE.Euler(), cl = new THREE.Color();
      list.forEach((it, k) => { fn(it, m4, q, e); im.setMatrixAt(k, m4); if (it.color != null) im.setColorAt(k, cl.set(it.color)); }); im.castShadow = true; im.receiveShadow = true; props.add(im); };
    const std = (it, m4, q, e) => m4.compose(new THREE.Vector3(it.x, it.y, it.z), q.setFromEuler(e.set(0, it.ry, 0)), new THREE.Vector3(it.sx, it.sy, it.sz));
    mk(cylG, items.cyl, new THREE.MeshStandardMaterial({ roughness: 0.7 }), std); mk(boxG, items.box, new THREE.MeshStandardMaterial({ roughness: 0.6 }), std);
    mk(crownG, items.crown, new THREE.MeshStandardMaterial({ color: COL.leaf, flatShading: true }), (it, m4, q, e) => m4.compose(new THREE.Vector3(it.x, it.y, it.z), q.setFromEuler(e.set(0, it.s * 7, 0)), new THREE.Vector3(it.s, it.s, it.s))); }
  { // (station) the collection station and charger at the dock (station.js), turned so the station stands on free ground
    const site = buildDockSite({ dock, surfaceAt, heightAt, route: routePts, obstacles, segments, dropZone }); props.add(site.group); for (const o of site.obstacles) addObs(o.x, o.z, o.r, o.h, o.kind); dock.station = site; dock.park = site.parkPose;  }

  // ---------- people on the sidewalks and cars on the streets ----------
  const walkRuns = (line) => { const out = []; let cur = []; for (const p of line) { const i = idx(p[0], p[1]); if (i >= 0 && PEDWALK[code[i]] && clr[i] >= 0.3) cur.push(p); else { if (cur.length >= 25) out.push(cur); cur = []; } } if (cur.length >= 25) out.push(cur); return out; };
  const pingPong = (p) => [...p, ...p.slice(1, -1).reverse()];
  const pedPaths = [];
  for (const h of [...walks, ...foot]) for (const r of walkRuns(resample(h.pts, 1))) pedPaths.push(pingPong(r));
  for (const h of motor) for (const s of [0, 1]) if (h.sw[s]) for (const r of walkRuns(resample(offsetPolyline(h.pts, (s ? -1 : 1) * (h.hw + 0.3 + h.sw[s] / 2)), 1))) pedPaths.push(pingPong(r));
  const peds = []; const pedMat = [0x2b4c7e, 0x7e2b2b, 0x3b3b3b, 0x6b5b95, 0x88b04b, 0xb07a3b].map(c => new THREE.MeshStandardMaterial({ color: c })), skin = new THREE.MeshStandardMaterial({ color: 0xd9b08c });
  const bodyG = new THREE.CapsuleGeometry(0.2, 1.1, 4, 8), headG = new THREE.SphereGeometry(0.12, 8, 6);
  for (let k = 0, n = opts.people ?? Rn.int(8, 16); k < n; k++) {
    const path = (Rn() < 0.35 || !pedPaths.length) ? (closed ? routePts : routePts) : Rn.pick(pedPaths); const g = new THREE.Group(); const body = new THREE.Mesh(bodyG, Rn.pick(pedMat)); body.position.y = 0.75; g.add(body);
    const head = new THREE.Mesh(headG, skin); head.position.y = 1.55; g.add(head); g.traverse(o => o.castShadow = true); props.add(g);
    let s = Rn.range(0, path.length); if (path === routePts) for (let t = 0; t < 20 && Math.hypot(path[Math.floor(s)][0] - r0[0], path[Math.floor(s)][1] - r0[1]) < 8; t++) s = Rn.range(0, path.length);
    const p = { g, path, s, v: Rn.range(1.1, 1.5) * (Rn() < 0.5 ? 1 : -1), pause: 0, x: 0, z: 0, r: 0.3, h: 1.7, kind: 'pedestrian', dyn: true, vx: 0, vz: 0 }; peds.push(p); obstacles.push(p); }
  // cars: along the longest streets (ways of one road joined end to end), out in one lane and back in the other
  const chains = []; { const used = new Set(), ends = new Map(); for (const h of motor) for (const id of [h.nodes[0], h.nodes[h.nodes.length - 1]]) { let l = ends.get(id); if (!l) ends.set(id, l = []); l.push(h); }
    for (const h of motor) { if (used.has(h)) continue; used.add(h); let pts = h.pts.slice(), ids = [h.nodes[0], h.nodes[h.nodes.length - 1]], one = h.oneway, hw = h.hw;
      for (const side of [1, 0]) for (let guard = 0; guard < 50; guard++) { const end = ids[side]; const nx = (ends.get(end) || []).find(o => !used.has(o) && sameRoad(o, h) && !o.oneway === !one); if (!nx) break; used.add(nx);
        let p2 = nx.pts.slice(), a = nx.nodes[0], b = nx.nodes[nx.nodes.length - 1]; if ((side === 1 && a !== end) || (side === 0 && b !== end)) { p2.reverse(); [a, b] = [b, a]; }
        if (side === 1) { pts = pts.concat(p2.slice(1)); ids[1] = b; } else { pts = p2.concat(pts.slice(1)); ids[0] = a; } hw = Math.min(hw, nx.hw); }
      const inBox = pts.filter(p => Math.abs(p[0]) < RAD + 30 && Math.abs(p[1]) < RAD + 30); const L = polyLength(inBox); if (L >= 80 && !/link/.test(h.tags.highway)) chains.push({ pts: inBox, L, one, hw, park: h.park.side[0] || h.park.side[1] || (h.built && !h.park.tagged) }); } }
  chains.sort((a, b) => (a.one - b.one) || (b.L - a.L));
  const leftHand = LEFT_HAND.some(([a, b, c, d]) => lat >= a && lat <= b && lon >= c && lon <= d);
  const cars = []; const carMats = carCols.map(c => new THREE.MeshStandardMaterial({ color: c, roughness: 0.5 })), carG = new THREE.BoxGeometry(1.8, 1.4, 4.4);
  for (let k = 0, n = Math.min(opts.cars ?? Rn.int(3, 6), chains.length * 2); k < n; k++) { const ch = chains[k % chains.length]; const lane = ch.one ? 0 : Math.max(1.0, ch.park ? (ch.hw - 2.2) / 2 : ch.hw / 2) * (leftHand ? 1 : -1);
    const back = ch.pts.slice().reverse(); const path = resample([...offsetPolyline(ch.pts, lane), ...offsetPolyline(back, lane)], 1, true);
    const m = new THREE.Mesh(carG, Rn.pick(carMats)); m.castShadow = true; props.add(m); cars.push({ m, path, s: Rn.range(0, path.length), v: Rn.range(7, 11), x: 0, z: 0, kind: 'car', vx: 0, vz: 0 }); }

  function update(dt, robot) {
    for (const p of peds) {
      const N = p.path.length; if (p.pause > 0) { p.pause -= dt; p.vx = p.vz = 0; continue; }
      let v = p.v; if (robot) { const d = Math.hypot(robot.x - p.x, robot.z - p.z); if (d < 1.6) v *= 0.4; }
      p.s = (p.s + v * dt + N) % N; const i = Math.floor(p.s), t = p.s - i; const a = p.path[i], b = p.path[(i + 1) % N];
      const x = a[0] + (b[0] - a[0]) * t, z = a[1] + (b[1] - a[1]) * t; p.vx = (x - p.x) / dt; p.vz = (z - p.z) / dt; p.x = x; p.z = z;
      p.g.position.set(x, heightAt(x, z), z); if (Math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-6) p.g.rotation.y = Math.atan2(b[0] - a[0], b[1] - a[1]) + (v < 0 ? Math.PI : 0);
      if (R2() < dt * 0.01) p.pause = R2.range(2, 8);
    }
    for (const c of cars) { const N = c.path.length; c.s = (c.s + c.v * dt + N) % N; const i = Math.floor(c.s), t = c.s - i; const a = c.path[i], b = c.path[(i + 1) % N];
      const x = a[0] + (b[0] - a[0]) * t, z = a[1] + (b[1] - a[1]) * t; c.vx = (x - c.x) / dt; c.vz = (z - c.z) / dt; c.x = x; c.z = z; c.m.position.set(x, 0.7, z); c.m.rotation.y = Math.atan2(b[0] - a[0], b[1] - a[1]); }
  }
  update(0.016);

  // ---------- litter: sidewalk, gutter and verge cells within 6 m of the route, and round benches, bins and bus stops ----------
  const corridor = new Uint8Array(NC); { const offs = []; for (let dj = -24; dj <= 24; dj++) for (let di = -24; di <= 24; di++) if (di * di + dj * dj <= 576) offs.push([di, dj]);
    for (const p of routePts) { const i0 = Math.floor((p[0] - X0) * INV), j0 = Math.floor((p[1] - Z0) * INV); for (const [di, dj] of offs) { const i = i0 + di, j = j0 + dj; if (i >= 0 && j >= 0 && i < W && j < H) corridor[j * W + i] = 1; } } }
  const Lg = [], Lw = [], Lgr = []; for (let i = 0; i < NC; i++) { if (!corridor[i]) continue; const c = code[i]; if (c === GUTTER) Lg.push(i); else if (c === WALK || c === PATH) Lw.push(i); else if (c === GRASS || c === VERGE) Lgr.push(i); }
  const hots = [...furniture, ...blockers.slice(0, 3)].filter(h => { const i = idx(h.x, h.z); return i >= 0 && corridor[i]; });
  const litter = [];
  const blocked = (x, z, r) => { for (const o of obsGrid.query(x, z, r + 1)) if (!o.dyn && Math.hypot(o.x - x, o.z - z) < o.r + r) return true; return false; };
  function spawnLitter(perHundred = 30, r = Rn) {
    const count = Math.round(mainLen / 100 * perHundred), kinds = ['gutter', 'walk', 'grass', 'hotspot'], lists = { gutter: Lg, walk: Lw, grass: Lgr };
    const wts = [Lg.length ? 3 : 0, Lw.length ? 4 : 0, Lgr.length ? 2 : 0, hots.length ? 2 : 0]; if (!wts.some(w => w)) return 0; let made = 0;
    for (let tries = 0; made < count && tries < count * 40 + 100; tries++) {
      const where = r.weighted(kinds, wts); let x, z;
      if (where === 'hotspot') { const h = r.pick(hots); const a = r.range(0, 6.28), rr = r.range(0.4, 2.2); x = h.x + Math.cos(a) * rr; z = h.z + Math.sin(a) * rr; }
      else { const L = lists[where]; const i = L[Math.floor(r() * L.length)]; x = X0 + ((i % W) + r()) * CELL; z = Z0 + (((i / W) | 0) + r()) * CELL; }
      const i = idx(x, z); if (i < 0 || !LITTER_OK[code[i]] || blocked(x, z, 0.15)) continue;
      const it = makeItem(pickType(r, opts.shares), x, z, r.range(0, 6.28), SURF[code[i]].h); litter.push(it); group.add(it.mesh); made++; }
    return made;
  }
  say('Spreading litter'); spawnLitter(opts.density ?? 30);

  // ---------- top-down picture for the phone app: the raster's colours, then satellite tiles over them as they arrive ----------
  function mapCanvas(px = 3) {
    let p = px; if (2 * RAD * p > 2048) p = 2048 / (2 * RAD); const Wc = Math.round(2 * RAD * p), Hc = Wc;
    const cv = document.createElement('canvas'); cv.width = Wc; cv.height = Hc; const c = cv.getContext('2d');
    const off = document.createElement('canvas'); off.width = W; off.height = H; off.getContext('2d').putImageData(new ImageData(new Uint8ClampedArray(rgba.buffer), W, H), 0, 0);
    c.imageSmoothingEnabled = true; c.drawImage(off, 0, 0, Wc, Hc);
    const zl = clamp(Math.round(Math.log2(156543.03 * Math.cos(lat * Math.PI / 180) * p)), 1, 19), Z2 = 2 ** zl;
    const tx = (lo) => (lo + 180) / 360 * Z2, ty = (la) => { const r = la * Math.PI / 180; return (1 - Math.log(Math.tan(r) + 1 / Math.cos(r)) / Math.PI) / 2 * Z2; };
    const lo2 = (x) => x / Z2 * 360 - 180, la2 = (y) => Math.atan(Math.sinh(Math.PI * (1 - 2 * y / Z2))) * 180 / Math.PI;
    const [nwLa, nwLo] = geo.toLatLon(X0, Z0), [seLa, seLo] = geo.toLatLon(X1, Z1); let nt = 0;
    for (let y = Math.floor(ty(nwLa)); y <= Math.floor(ty(seLa)); y++) for (let x = Math.floor(tx(nwLo)); x <= Math.floor(tx(seLo)); x++) { if (nt++ > 160) break;
      const img = new Image(); img.crossOrigin = 'anonymous'; const [ax, az] = geo.fromLatLon(la2(y), lo2(x)), [bx, bz] = geo.fromLatLon(la2(y + 1), lo2(x + 1));
      img.onload = () => { c.drawImage(img, (ax - X0) * p, (az - Z0) * p, (bx - ax) * p, (bz - az) * p); cv.dispatchEvent(new Event('tile')); }; img.src = `${IMAGERY}${zl}/${y}/${x}`; }
    return { canvas: cv, minX: X0, minZ: Z0, px: p, W: Wc, H: Hc };
  }

  const name = await Promise.race([namePr, sleep(1500).then(() => null)]);
  let crossed = 0; { const route = routes[0].pts, n = route.length; let was = code[idx(...route[n - 1])] === CROSS; for (const p of route) { const on = code[idx(p[0], p[1])] === CROSS; if (on && !was) crossed++; was = on; } if (!closed) crossed = Math.round(crossed / 2); }
  const info = {
    Place: name || `${lat.toFixed(5)}, ${lon.toFixed(5)}`,
    Streets: `${motor.length} street pieces, ${svc.length} service roads, ${nCross} crossings`,
    Sidewalks: `${walks.length} mapped sidewalk pieces, ${nSepSides} street sides with mapped sidewalks, ${nBandSides} sides added from street tags${nNarrowed ? `, ${nNarrowed} guessed street widths narrowed to leave room in front of buildings` : ""}`,
    Buildings: String(blds.length), Trees: String(nTree), 'Street lamps': nLampAdded ? `${nLamp} mapped, ${nLampAdded} added` : String(nLamp),
    Route: `${mainLen.toFixed(0)} m, ${routeNote}, ${crossed ? `crosses ${crossed} street${crossed > 1 ? 's' : ''}` : 'no street crossings'}${tight ? `, ${tight} points with under 0.6 m to spare` : ''}`,
    Ground: 'taken as flat', 'Map data': 'OpenStreetMap contributors (ODbL)', 'Map picture': 'Esri World Imagery',
  };
  say(`Ready: ${mainLen.toFixed(0)} m route, ${litter.length} pieces of litter`);
  return {
    kind: 'osm', seed, group, bounds: { minX: X0, maxX: X1, minZ: Z0, maxZ: Z1 }, surfaceAt, heightAt, obstacles, segments, peds, cars, litter, spawnLitter,
    start, dock, dropZone, routes, info, update, mapCanvas, geo: { lat, lon, toLatLon: geo.toLatLon, fromLatLon: geo.fromLatLon },
    stats: { cached, fetchMs: Math.round(tLoad - T0), buildMs: Math.round(performance.now() - tLoad), walkCells: nWalkCells, routeMs: Math.round(tRouteEnd - tRoute), searches: runs, segments: segments.length, obstacles: obstacles.length },
    _debug: opts.debug ? { rlog, streets: motor.map(h => ({ id: h.id, name: h.tags.name, hw: h.highway, cls: h.tags.highway, half: +h.hw.toFixed(2), sw: h.sw, built: h.built, sep: h.sep, tags: swTags(h.tags), fc: h.fc, mid: h.pts[h.pts.length >> 1].map(v => Math.round(v)) })) } : undefined,
  };
}
