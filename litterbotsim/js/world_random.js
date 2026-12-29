// A street generated from a seed: a closed loop road with raised sidewalks, curbs, a gutter,
// grass verges, trees, lamp posts, benches, bins, parked cars, people and things left in the way.
// x east, z south, metres. Road surface y = 0, sidewalks and grass y = CURB.
import * as THREE from 'three';
import { rng, resample, offsetPolyline, nearestOnPolyline, polyLength, Grid, segDist } from './util.js?v=13';
import { makeItem, pickType, TYPES } from './litter.js?v=13';
import { buildDockSite } from './station.js?v=13'; // (station)

export const CURB = 0.15;
const COL = { road: 0x55585c, mark: 0xe8d36a, walk: 0xc9c5bc, grass: 0x8fae6b, curb: 0xa9a6a0, trunk: 0x6b4f35, leaf: 0x4f7a3a, bld: 0xb8b2a8, roof: 0x8c8780 };

const glass = new THREE.MeshStandardMaterial({ color: 0x2b3640, roughness: 0.2 });
const bodyGeo = new THREE.BoxGeometry(1.8, 0.75, 4.4).translate(0, 0.55, 0), cabGeo = new THREE.BoxGeometry(1.6, 0.6, 2.3).translate(0, 1.2, -0.2), wheelGeo = new THREE.CylinderGeometry(0.32, 0.32, 0.22, 12).rotateZ(Math.PI / 2);
const tyre = new THREE.MeshStandardMaterial({ color: 0x1c1c1c });
export function carMesh(mat) { const g = new THREE.Group(); const b = new THREE.Mesh(bodyGeo, mat), c = new THREE.Mesh(cabGeo, glass); g.add(b, c); for (const [x, z] of [[-0.82, 1.35], [0.82, 1.35], [-0.82, -1.35], [0.82, -1.35]]) { const w = new THREE.Mesh(wheelGeo, tyre); w.position.set(x, 0.32, z); g.add(w); } g.traverse(o => { o.castShadow = true; }); return g; }
export function makeRandomWorld(seed, opts = {}) {
  const R = rng(seed); const group = new THREE.Group();
  // ---- centre line: a wobbly closed loop ----
  const R0 = R.range(55, 75); const terms = [2, 3, 4, 5].map(k => ({ k, a: R.range(0.03, 0.14) / (k * 0.6), b: R.range(0, Math.PI * 2) }));
  const raw = []; for (let i = 0; i < 720; i++) { const f = i / 720 * Math.PI * 2; let r = R0; for (const t of terms) r += R0 * t.a * Math.cos(t.k * f + t.b); raw.push([Math.cos(f) * r, Math.sin(f) * r]); }
  const centre = resample(raw, 1.0, true); const n = centre.length;
  const hw = R.pick([3.2, 3.5, 3.7]); const sw = R.range(2.4, 3.4); const verge = R.range(1.5, 3.0);
  const cx = centre.reduce((s, p) => s + p[0], 0) / n, cz = centre.reduce((s, p) => s + p[1], 0) / n;
  // make the offsets positive outward
  const test = offsetPolyline(centre, 1, true)[0]; const outSign = Math.hypot(test[0] - cx, test[1] - cz) > Math.hypot(centre[0][0] - cx, centre[0][1] - cz) ? 1 : -1;
  const off = (d) => offsetPolyline(centre, d * outSign, true);
  // signed distance from the centre line (+ outward), via a grid of segments
  const segGrid = new Grid(6); for (let i = 0; i < n; i++) { const a = centre[i], b = centre[(i + 1) % n]; segGrid.add(i, (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, 1); }
  function signedDist(x, z) {
    let best = Infinity, bi = 0, bq = null; const near = segGrid.query(x, z, 24);
    const list = near.size ? near : centre.map((_, i) => i);
    for (const i of list) { const a = centre[i], b = centre[(i + 1) % n]; const r = segDist(x, z, a[0], a[1], b[0], b[1]); if (r.d < best) { best = r.d; bi = i; bq = r; } }
    if (!bq) return { d: 99, i: 0 };
    const sgn = Math.hypot(x - cx, z - cz) > Math.hypot(bq.qx - cx, bq.qz - cz) ? 1 : -1; return { d: best * sgn, i: bi, qx: bq.qx, qz: bq.qz };
  }
  const walkIn = hw + 0.15, walkOut = hw + 0.15 + sw; // sidewalk band (outer side) |d| in [walkIn, walkOut]
  function surfaceSlow(x, z) {
    const s = signedDist(x, z); const a = Math.abs(s.d);
    if (a < hw - 0.6) return { kind: 'road', h: 0, drivable: false, d: s.d };
    if (a < hw) return { kind: 'gutter', h: 0, drivable: false, d: s.d };
    if (a < walkIn) return { kind: 'curb', h: CURB, drivable: false, d: s.d };
    if (a < walkOut) return { kind: 'sidewalk', h: CURB, drivable: true, d: s.d };
    if (a < walkOut + verge) return { kind: 'grass', h: CURB, drivable: true, cost: 3, d: s.d };
    return { kind: 'ground', h: CURB, drivable: false, d: s.d };
  }
  // ---- the same bands drawn into a raster once, for O(1) lookups ----
  const RES = 0.2, RX0 = cx - R0 * 2.2, RZ0 = cz - R0 * 2.2, RW = Math.ceil(R0 * 4.4 / RES);
  const kinds = new Uint8Array(RW * RW); const KINDS = [null,
    { kind: 'road', h: 0, drivable: false }, { kind: 'gutter', h: 0, drivable: false }, { kind: 'curb', h: CURB, drivable: false },
    { kind: 'sidewalk', h: CURB, drivable: true, cost: 1 }, { kind: 'grass', h: CURB, drivable: true, cost: 3 }, { kind: 'ground', h: CURB, drivable: false }];
  {
    // exact distance from each cell to the centre line, segment by segment (no drawing, so no blended edges)
    const dist = new Float32Array(RW * RW).fill(1e9); const M = walkOut + verge + 1;
    for (let s = 0; s < n; s++) {
      const a = centre[s], b = centre[(s + 1) % n]; const ex = b[0] - a[0], ez = b[1] - a[1]; const l2 = ex * ex + ez * ez || 1e-9;
      const i0 = Math.max(0, Math.floor((Math.min(a[0], b[0]) - M - RX0) / RES)), i1 = Math.min(RW - 1, Math.ceil((Math.max(a[0], b[0]) + M - RX0) / RES));
      const j0 = Math.max(0, Math.floor((Math.min(a[1], b[1]) - M - RZ0) / RES)), j1 = Math.min(RW - 1, Math.ceil((Math.max(a[1], b[1]) + M - RZ0) / RES));
      for (let j = j0; j <= j1; j++) { const pz = RZ0 + (j + 0.5) * RES; for (let i = i0; i <= i1; i++) { const px = RX0 + (i + 0.5) * RES;
        let t = ((px - a[0]) * ex + (pz - a[1]) * ez) / l2; t = t < 0 ? 0 : t > 1 ? 1 : t; const dx = px - a[0] - ex * t, dz = pz - a[1] - ez * t; const d = dx * dx + dz * dz; const k = j * RW + i; if (d < dist[k]) dist[k] = d; } }
    }
    for (let k = 0; k < kinds.length; k++) { const a = Math.sqrt(dist[k]); kinds[k] = a < hw - 0.6 ? 1 : a < hw ? 2 : a < walkIn ? 3 : a < walkOut ? 4 : a < walkOut + verge ? 5 : 6; }
  }
  function surfaceAt(x, z) { const i = Math.floor((x - RX0) / RES), j = Math.floor((z - RZ0) / RES); if (i < 0 || j < 0 || i >= RW || j >= RW) return KINDS[6]; return KINDS[kinds[j * RW + i]]; }
  // ---- ground meshes ----
  const ribbon =(a, b, y, color, y2 = y) => { const pos = [], idx = []; for (let i = 0; i < a.length; i++) { pos.push(a[i][0], y, a[i][1], b[i][0], y2, b[i][1]); const j = (i + 1) % a.length; idx.push(i * 2, j * 2, i * 2 + 1, i * 2 + 1, j * 2, j * 2 + 1); }
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setIndex(idx); g.computeVertexNormals();
    const m = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ color, roughness: 0.95, side: THREE.DoubleSide })); m.receiveShadow = true; return m; };
  const L = (d) => off(d);
  group.add(ribbon(L(-hw), L(hw), 0, COL.road));
  group.add(ribbon(L(hw), L(hw), 0, COL.curb, CURB)); group.add(ribbon(L(-hw), L(-hw), 0, COL.curb, CURB));
  group.add(ribbon(L(hw), L(walkIn), CURB + 0.001, COL.curb)); group.add(ribbon(L(-hw), L(-walkIn), CURB + 0.001, COL.curb));
  group.add(ribbon(L(walkIn), L(walkOut), CURB + 0.002, COL.walk)); group.add(ribbon(L(-walkIn), L(-walkOut), CURB + 0.002, COL.walk));
  // grass: inside the loop and outside it
  const toShape = (pts) => new THREE.Shape(pts.map(p => new THREE.Vector2(p[0], -p[1])));
  const inner = new THREE.Mesh(new THREE.ShapeGeometry(toShape(L(-hw)), 1), new THREE.MeshStandardMaterial({ color: COL.grass, roughness: 1 }));
  inner.rotation.x = -Math.PI / 2; inner.position.y = CURB; inner.receiveShadow = true; group.add(inner);
  const B = R0 * 2.2; const outerShape = new THREE.Shape([new THREE.Vector2(-B, -B), new THREE.Vector2(B, -B), new THREE.Vector2(B, B), new THREE.Vector2(-B, B)]);
  outerShape.holes.push(new THREE.Path(L(hw).map(p => new THREE.Vector2(p[0], -p[1]))));
  const outer = new THREE.Mesh(new THREE.ShapeGeometry(outerShape, 1), inner.material); outer.rotation.x = -Math.PI / 2; outer.position.y = CURB; outer.receiveShadow = true; group.add(outer);
  // centre line, dashed
  { const pts = []; for (let i = 0; i < n; i += 1) if (i % 6 < 3) { const a = centre[i], b = centre[(i + 1) % n]; pts.push(a[0], 0.01, a[1], b[0], 0.01, b[1]); }
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3)); group.add(new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color: COL.mark }))); }
  // ---- route: middle of the outer sidewalk, travelling with the road on the right (the arm side) ----
  let route = resample(L(walkIn + Math.min(1.0, sw / 2)), 1.0, true);
  { const a = route[0], b = route[1]; const fx = b[0] - a[0], fz = b[1] - a[1]; const right = [fz, -fx]; if (right[0] * (cx - a[0]) + right[1] * (cz - a[1]) < 0) route = route.reverse(); }
  const routeLen = polyLength([...route, route[0]]);
  // ---- dock: collection point and charger, beside the route start; nothing is put within 3 m of it ----
  const s0 = route[0], s1 = route[3]; const heading0 = Math.atan2(s1[0] - s0[0], s1[1] - s0[1]);
  const dockP = off(walkOut + verge * 0.6)[nearestOnPolyline(centre, s0[0], s0[1], true).i];
  const dock = { x: dockP[0], z: dockP[1], h: CURB, heading: heading0 };
  const dropZone = { x: dock.x + Math.sin(heading0) * 2.6, z: dock.z + Math.cos(heading0) * 2.6 };
  const nearDock = (x, z) => Math.hypot(x - dock.x, z - dock.z) < 3 || Math.hypot(x - dropZone.x, z - dropZone.z) < 2.6;
  // ---- static things ----
  const obstacles = []; const segments = []; const props = new THREE.Group(); group.add(props);
  const at = (d, i) => { const p = off(d)[i % n]; return p; };
  const tang = (i) => { const a = centre[i % n], b = centre[(i + 1) % n]; return Math.atan2(b[0] - a[0], b[1] - a[1]); };
  const trunkGeo = new THREE.CylinderGeometry(0.12, 0.16, 2.6, 7), leafGeo = new THREE.IcosahedronGeometry(1.6, 0);
  const tMat = new THREE.MeshStandardMaterial({ color: COL.trunk }), lMat = new THREE.MeshStandardMaterial({ color: COL.leaf, flatShading: true });
  const addTree = (x, z) => { if (nearDock(x, z)) return; const t = new THREE.Mesh(trunkGeo, tMat); t.position.set(x, CURB + 1.3, z); t.castShadow = true; const l = new THREE.Mesh(leafGeo, lMat); l.position.set(x, CURB + 3.4, z); l.scale.setScalar(R.range(0.8, 1.25)); l.castShadow = true; props.add(t, l); obstacles.push({ x, z, r: 0.2, h: 2.6, kind: 'tree' }); };
  const poleGeo = new THREE.CylinderGeometry(0.07, 0.09, 5.5, 6), poleMat = new THREE.MeshStandardMaterial({ color: 0x4b5157 });
  const benchMat = new THREE.MeshStandardMaterial({ color: 0x7a5a3c }), canMat = new THREE.MeshStandardMaterial({ color: 0x2f4f3f });
  for (let i = 0; i < n; i += R.int(9, 15)) addTree(...at(walkOut + verge * 0.5, i));
  for (let i = 0; i < n; i += R.int(18, 30)) { const p = at(-(walkOut + R.range(1, 8)), i); if (Math.hypot(p[0] - cx, p[1] - cz) > 8) addTree(p[0], p[1]); }
  const furniture = [];
  for (let i = 5; i < n; i += 30) { const [x, z] = at(walkOut - 0.25, i); if (nearDock(x, z)) continue; const m = new THREE.Mesh(poleGeo, poleMat); m.position.set(x, CURB + 2.75, z); m.castShadow = true; props.add(m); obstacles.push({ x, z, r: 0.12, h: 5.5, kind: 'lamp post' }); }
  for (let i = 17; i < n; i += R.int(45, 70)) { const [x, z] = at(walkOut - 0.4, i); if (nearDock(x, z)) continue; const m = new THREE.Mesh(new THREE.BoxGeometry(1.6, 0.45, 0.45), benchMat); m.position.set(x, CURB + 0.45, z); m.rotation.y = tang(i); m.castShadow = true; props.add(m);
    const a = tang(i); obstacles.push({ x: x + Math.sin(a) * 0.5, z: z + Math.cos(a) * 0.5, r: 0.3, h: 0.9, kind: 'bench' }, { x: x - Math.sin(a) * 0.5, z: z - Math.cos(a) * 0.5, r: 0.3, h: 0.9, kind: 'bench' }); furniture.push({ x, z, kind: 'bench' }); }
  for (let i = 40; i < n; i += R.int(55, 85)) { const [x, z] = at(walkOut - 0.35, i); if (nearDock(x, z)) continue; const m = new THREE.Mesh(new THREE.CylinderGeometry(0.28, 0.25, 0.95, 10), canMat); m.position.set(x, CURB + 0.48, z); m.castShadow = true; props.add(m); obstacles.push({ x, z, r: 0.3, h: 0.95, kind: 'public bin' }); furniture.push({ x, z, kind: 'public bin' }); }
  // buildings outside the verge
  const bMat = new THREE.MeshStandardMaterial({ color: COL.bld, roughness: 0.9 });
  for (let i = 0; i < n; i += R.int(14, 22)) { const d = walkOut + verge + R.range(4, 7); const [x, z] = at(d + 4, i); const w = R.range(8, 14), dd = R.range(7, 11), h = R.range(5, 14);
    const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, dd), bMat); m.position.set(x, CURB + h / 2, z); m.rotation.y = tang(i); m.castShadow = true; m.receiveShadow = true; props.add(m);
    const a = tang(i), c = Math.cos(a), s = Math.sin(a); const corner = (u, v) => [x + u * c + v * s, z - u * s + v * c];
    const pts = [corner(-dd / 2, -w / 2), corner(-dd / 2, w / 2), corner(dd / 2, w / 2), corner(dd / 2, -w / 2)];
    for (let k = 0; k < 4; k++) segments.push([...pts[k], ...pts[(k + 1) % 4], h]); }
  // parked cars in the outer lane
  const carMat = [0x9a2a2a, 0x2a4f9a, 0xdedede, 0x4a4d52, 0x8a8f94, 0xc9b27a].map(c => new THREE.MeshStandardMaterial({ color: c, roughness: 0.5 }));
  for (let i = R.int(0, 40); i < n; i += R.int(25, 60)) { const [x, z] = at(hw - 1.2, i); const m = carMesh(R.pick(carMat)); m.position.set(x, 0, z); m.rotation.y = tang(i); props.add(m);
    const a = tang(i); for (const k of [-1.4, 0, 1.4]) obstacles.push({ x: x + Math.sin(a) * k, z: z + Math.cos(a) * k, r: 0.95, h: 1.4, kind: 'parked car' }); }
  // things left in the robot's way on the sidewalk (and a few on the road)
  const coneGeo = new THREE.ConeGeometry(0.18, 0.7, 12), coneMat = new THREE.MeshStandardMaterial({ color: 0xff6a13 });
  const blockers = [];
  const nBlock = opts.obstacles ?? R.int(8, 14);
  for (let k = 0; k < nBlock; k++) {
    const i = R.int(0, n - 1); if (Math.min(i, n - i) < 12) continue; const kind = R.weighted(['cone', 'cones', 'barrier', 'branch', 'scooter', 'sign'], [3, 2, 2, 2, 2, 1]);
    // most clutter sits towards the curb, leaving a way round; one in six is anywhere (sometimes the sidewalk is shut)
    const d = R() < 0.83 ? walkIn + R.range(0.3, 0.7) : walkIn + R.range(0.5, sw - 0.5); const [x, z] = at(d, i); const a = tang(i); if (nearDock(x, z) || Math.hypot(x - s0[0], z - s0[1]) < 6) continue;
    if (kind === 'cone' || kind === 'cones') { const m = kind === 'cones' ? 3 : 1; for (let q = 0; q < m; q++) { const ox = x + Math.sin(a) * q * 0.9, oz = z + Math.cos(a) * q * 0.9; const c = new THREE.Mesh(coneGeo, coneMat); c.position.set(ox, CURB + 0.35, oz); c.castShadow = true; props.add(c); obstacles.push({ x: ox, z: oz, r: 0.2, h: 0.7, kind: 'traffic cone' }); } }
    else if (kind === 'barrier') { const g = new THREE.Mesh(new THREE.BoxGeometry(1.4, 0.9, 0.08), new THREE.MeshStandardMaterial({ color: 0xf2f2f2 })); g.position.set(x, CURB + 0.45, z); g.rotation.y = a + Math.PI / 2 + R.range(-0.3, 0.3); g.castShadow = true; props.add(g);
      const s2 = Math.cos(g.rotation.y), c2 = Math.sin(g.rotation.y); for (const u of [-0.5, 0, 0.5]) obstacles.push({ x: x + u * s2, z: z - u * c2, r: 0.2, h: 0.9, kind: 'A-frame barrier' }); }
    else if (kind === 'branch') { const g = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.1, 2.2, 6), tMat); g.rotation.z = Math.PI / 2; g.rotation.y = a + R.range(-1, 1); g.position.set(x, CURB + 0.1, z); props.add(g);
      for (const u of [-0.8, 0, 0.8]) obstacles.push({ x: x + u * Math.cos(g.rotation.y), z: z - u * Math.sin(g.rotation.y), r: 0.15, h: 0.2, kind: 'fallen branch' }); }
    else if (kind === 'scooter') { const g = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.15, 1.1), new THREE.MeshStandardMaterial({ color: 0x2a9d6a })); g.position.set(x, CURB + 0.12, z); g.rotation.y = R.range(0, 6.28); props.add(g);
      for (const u of [-0.4, 0, 0.4]) obstacles.push({ x: x + u * Math.sin(g.rotation.y), z: z + u * Math.cos(g.rotation.y), r: 0.18, h: 0.3, kind: 'e-scooter (lying)' }); }
    else { const g = new THREE.Mesh(new THREE.BoxGeometry(0.7, 1.1, 0.06), new THREE.MeshStandardMaterial({ color: 0xffb000 })); g.position.set(x, CURB + 0.55, z); g.rotation.y = a + Math.PI / 2; props.add(g); obstacles.push({ x, z, r: 0.38, h: 1.1, kind: 'sidewalk sign' }); }
    blockers.push({ x, z, kind });
  }
  // (station) the collection station and charger at the dock (station.js), turned so the station stands on free ground
  { const site = buildDockSite({ dock, surfaceAt, heightAt: (x, z) => surfaceAt(x, z).h, route, obstacles, segments, dropZone }); props.add(site.group); obstacles.push(...site.obstacles); dock.station = site; dock.park = site.parkPose; }
  // ---- people walking on the sidewalks ----
  const peds = []; const pedMat = [0x2b4c7e, 0x7e2b2b, 0x3b3b3b, 0x6b5b95, 0x88b04b].map(c => new THREE.MeshStandardMaterial({ color: c }));
  const sideRoutes = [resample(L(walkIn + sw * 0.35), 1, true), resample(L(walkIn + sw * 0.7), 1, true), resample(L(-(walkIn + sw * 0.5)), 1, true)];
  for (let k = 0; k < (opts.people ?? 10); k++) { const path = R.pick(sideRoutes); const g = new THREE.Group(); const body = new THREE.Mesh(new THREE.CapsuleGeometry(0.2, 1.1, 4, 8), R.pick(pedMat)); body.position.y = 0.75; g.add(body);
    const head = new THREE.Mesh(new THREE.SphereGeometry(0.12, 8, 6), new THREE.MeshStandardMaterial({ color: 0xd9b08c })); head.position.y = 1.55; g.add(head); g.traverse(o => o.castShadow = true); props.add(g);
    const p = { g, path, s: R.range(0, path.length), v: R.range(1.1, 1.5) * (R() < 0.5 ? 1 : -1), pause: 0, x: 0, z: 0, r: 0.3, h: 1.7, kind: 'pedestrian', dyn: true, vx: 0, vz: 0 }; peds.push(p); obstacles.push(p); }
  // cars on the road (for the radar)
  const cars = []; for (let k = 0; k < (opts.cars ?? 3); k++) { const m = carMesh(R.pick(carMat)); props.add(m);
    const lane = R() < 0.5 ? 1 : -1; cars.push({ m, path: resample(L(-lane * hw / 2), 1, true), s: R.range(0, n), v: R.range(7, 11) * (lane > 0 ? 1 : -1), x: 0, z: 0, kind: 'car', vx: 0, vz: 0 }); }
  const keptOut = (x, z, r) => { const B = 0.26;
    if (r) { const c = Math.cos(r.heading), sn = Math.sin(r.heading), dx = x - r.x, dz = z - r.z, lx = dx * c - dz * sn, lz = dx * sn + dz * c;
      if (Math.hypot(lx - Math.max(-r.width / 2, Math.min(r.width / 2, lx)), lz - Math.max(-r.length / 2, Math.min(r.length / 2, lz))) < B + 0.08) return true; }
    const st = dock.station; if (st && st.obstacles) for (const o of st.obstacles) if (Math.hypot(o.x - x, o.z - z) < o.r + B) return true; return false; };
  function update(dt, robot) {
    for (const p of peds) {
      const N = p.path.length; if (p.pause > 0) { p.pause -= dt; p.vx = p.vz = 0; continue; }
      // people give way to the robot a little and stop now and then
      // people slow down near the robot and step to the side to walk round it
      let v = p.v; let want = 0; if (robot) { const d = Math.hypot(robot.x - p.x, robot.z - p.z); if (d < 2.2) { v *= 0.55; const i0 = Math.floor(p.s), a0 = p.path[i0], b0 = p.path[(i0 + 1) % N]; const tx = b0[0] - a0[0], tz = b0[1] - a0[1]; const L = Math.hypot(tx, tz) || 1; const side = ((robot.x - p.x) * tz - (robot.z - p.z) * tx) / L; want = side > 0 ? -1.0 : 1.0; } }
      p.off = (p.off || 0) + (want - (p.off || 0)) * Math.min(1, dt * 1.5);
      const s0 = p.s; p.s = (p.s + v * dt + N) % N; const i = Math.floor(p.s), t = p.s - i; const a = p.path[i], b = p.path[(i + 1) % N];
      const tl = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1; const nx = (b[1] - a[1]) / tl, nz = -(b[0] - a[0]) / tl;
      const x = a[0] + (b[0] - a[0]) * t + nx * p.off, z = a[1] + (b[1] - a[1]) * t + nz * p.off;
      // a step into the robot's box or the collection station: wait a moment where they are
      if (keptOut(x, z, robot) && !keptOut(p.x, p.z, robot)) { p.s = s0; p.pause = 0.6; p.vx = p.vz = 0; continue; }
      p.vx = (x - p.x) / dt; p.vz = (z - p.z) / dt; p.x = x; p.z = z;
      p.g.position.set(x, CURB, z); p.g.rotation.y = Math.atan2(b[0] - a[0], b[1] - a[1]) + (v < 0 ? Math.PI : 0);
      if (R() < dt * 0.01) p.pause = R.range(2, 8);
    }
    for (const c of cars) { const N = c.path.length; c.s = (c.s + c.v * dt + N) % N; const i = Math.floor(c.s), t = c.s - i; const a = c.path[i], b = c.path[(i + 1) % N];
      const x = a[0] + (b[0] - a[0]) * t, z = a[1] + (b[1] - a[1]) * t; c.vx = (x - c.x) / dt; c.vz = (z - c.z) / dt; c.x = x; c.z = z; c.m.position.set(x, 0, z); c.m.rotation.y = Math.atan2(b[0] - a[0], b[1] - a[1]); }
  }
  update(0.016);
  // ---- litter ----
  const litter = [];
  const blocked = (x, z, r) => obstacles.some(o => !o.dyn && Math.hypot(o.x - x, o.z - z) < o.r + r);
  function spawnLitter(perHundred = 30, extraR = R) {
    const count = Math.round(routeLen / 100 * perHundred);
    const hot = [...furniture, ...blockers.slice(0, 3)];
    for (let k = 0; k < count; k++) {
      const where = extraR.weighted(['gutter', 'walk', 'grass', 'hotspot'], [3, 4, 2, 2]); let x, z;
      if (where === 'hotspot' && hot.length) { const h = extraR.pick(hot); const a = extraR.range(0, 6.28), rr = extraR.range(0.3, 2.2); x = h.x + Math.cos(a) * rr; z = h.z + Math.sin(a) * rr; }
      else { const i = extraR.int(0, n - 1); const d = where === 'gutter' ? extraR.range(hw - 0.55, hw - 0.08) : where === 'walk' ? extraR.range(walkIn + 0.15, walkOut - 0.15) : extraR.range(walkOut + 0.1, walkOut + Math.min(verge, 1.2)); [x, z] = at(d, i); }
      const s = surfaceSlow(x, z); if (s.kind === 'road' || s.kind === 'curb' || s.kind === 'ground' || s.d < 0) continue; if (blocked(x, z, 0.15)) continue;
      const type = pickType(extraR, opts.shares); const it = makeItem(type, x, z, extraR.range(0, 6.28), s.h); litter.push(it); group.add(it.mesh);
    }
  }
  spawnLitter(opts.density ?? 30);
  // ---- top-down picture for the app's map ----
  function mapCanvas(px = 3) {
    const xs = route.map(p => p[0]), zs = route.map(p => p[1]); const pad = 30; const minX = Math.min(...xs) - pad, maxX = Math.max(...xs) + pad, minZ = Math.min(...zs) - pad, maxZ = Math.max(...zs) + pad;
    const W = Math.ceil((maxX - minX) * px), H = Math.ceil((maxZ - minZ) * px); const cv = document.createElement('canvas'); cv.width = W; cv.height = H; const c = cv.getContext('2d');
    const P = (x, z) => [(x - minX) * px, (z - minZ) * px]; c.fillStyle = '#6f8f55'; c.fillRect(0, 0, W, H);
    const poly = (pts, fill) => { c.beginPath(); pts.forEach((p, i) => { const [a, b] = P(p[0], p[1]); i ? c.lineTo(a, b) : c.moveTo(a, b); }); c.closePath(); c.fillStyle = fill; c.fill(); };
    const band = (d0, d1, fill) => { const a = L(d0), b = L(d1).reverse(); poly([...a, a[0], b[b.length - 1], ...b], fill); };
    band(-walkOut, walkOut, '#bdb8ae'); band(-hw, hw, '#4b4e52');
    for (const o of obstacles) if (o.kind === 'tree') { const [a, b] = P(o.x, o.z); c.fillStyle = '#3e6a32'; c.beginPath(); c.arc(a, b, 1.8 * px, 0, 7); c.fill(); }
    for (const s of segments) { const [a, b] = P(s[0], s[1]), [e, f] = P(s[2], s[3]); c.strokeStyle = '#8d8a85'; c.lineWidth = px * 1.2; c.beginPath(); c.moveTo(a, b); c.lineTo(e, f); c.stroke(); }
    return { canvas: cv, minX, minZ, px, W, H };
  }
  const bounds = { minX: cx - R0 * 2, maxX: cx + R0 * 2, minZ: cz - R0 * 2, maxZ: cz + R0 * 2 };
  return {
    kind: 'random', seed, group, bounds, surfaceAt, heightAt: (x, z) => surfaceAt(x, z).h, obstacles, segments, peds, cars, litter, spawnLitter,
    start: { x: route[0][0], z: route[0][1], h: CURB, heading: heading0 }, dock, dropZone,
    routes: [{ name: 'Full loop', pts: route, closed: true, length: routeLen }, { name: 'Half loop', pts: route.slice(0, Math.floor(route.length / 2)), closed: false, length: routeLen / 2 }],
    info: { 'Road width': (hw * 2).toFixed(1) + ' m', 'Sidewalk width': sw.toFixed(2) + ' m', 'Curb height': CURB.toFixed(2) + ' m', 'Loop length': routeLen.toFixed(0) + ' m', 'Grass verge': verge.toFixed(1) + ' m' },
    update, mapCanvas, geo: null,
  };
}
