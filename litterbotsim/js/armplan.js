// Arm moves that stay clear of the robot's own body.
// The body (chassis, suspension arms and wheels from the CAD) becomes a voxel solid with a distance field.
// The arm's links (and anything it holds) become sample points. A move is checked by conservative
// advancement: at each pose the clearance says how far the arm may move before anything could touch,
// so no part of a move is skipped. When a straight move would hit, a joint-space A* finds a way round.
import * as THREE from 'three';

const H = 0.015;          // voxel size, m
export const MARGIN = 0.01; // clearance kept between the arm and the body, m
const STEP = 0.15;        // A* grid step in joint angle, rad (last resort only)
const BODY = ['chassis', 'suspLF', 'suspRF', 'suspLB', 'suspRB', 'wheelLF', 'wheelRF', 'wheelLB', 'wheelRB'];

// a ground grid's height at (x, z), between its four nearest points; null outside it
function gridAt(G, x, z) { const fx = (x - G.x0) / G.d, fz = (z - G.z0) / G.d; if (fx < 0 || fz < 0 || fx >= G.nx - 1 || fz >= G.nz - 1) return null;
  const i = fx | 0, j = fz | 0, u = fx - i, v = fz - j, H = G.H, n = G.nx; return (H[j * n + i] * (1 - u) + H[j * n + i + 1] * u) * (1 - v) + (H[(j + 1) * n + i] * (1 - u) + H[(j + 1) * n + i + 1] * u) * v; }

export class ArmPlanner {
  constructor(rig, limits) {
    const t0 = performance.now();
    this.rig = rig; this.limits = limits; this.nodeCache = new Map();
    this.buildField(); this.buildPoints(); this.buildClaw();
    this.stats = { buildMs: performance.now() - t0, plans: 0, straight: 0, searched: 0, expanded: 0, failed: 0, ms: 0, worst: 0 };
  }
  // ---------- the body as a solid ----------
  buildField() {
    const geo = this.rig.geo; const box = new THREE.Box3();
    for (const n of BODY) { geo[n].computeBoundingBox(); box.union(geo[n].boundingBox); }
    box.expandByScalar(0.05); this.box = box;
    const nx = Math.ceil((box.max.x - box.min.x) / H), ny = Math.ceil((box.max.y - box.min.y) / H), nz = Math.ceil((box.max.z - box.min.z) / H);
    this.n = [nx, ny, nz]; const N = nx * ny * nz; const ox = box.min.x, oy = box.min.y, oz = box.min.z;
    const surf = new Uint8Array(N); const id = (i, j, k) => (k * ny + j) * nx + i;
    const a = new THREE.Vector3(), b = new THREE.Vector3(), c = new THREE.Vector3();
    for (const n of BODY) { // rasterise every triangle densely enough that no voxel it crosses is missed
      const p = geo[n].attributes.position, ix = geo[n].index;
      for (let t = 0; t < ix.count; t += 3) {
        a.fromBufferAttribute(p, ix.getX(t)); b.fromBufferAttribute(p, ix.getX(t + 1)); c.fromBufferAttribute(p, ix.getX(t + 2));
        const m = Math.max(1, Math.ceil(Math.max(a.distanceTo(b), b.distanceTo(c), c.distanceTo(a)) / (H * 0.5)));
        for (let u = 0; u <= m; u++) for (let v = 0; v <= m - u; v++) {
          const s = u / m, w = v / m; const x = a.x + (b.x - a.x) * s + (c.x - a.x) * w, y = a.y + (b.y - a.y) * s + (c.y - a.y) * w, z = a.z + (b.z - a.z) * s + (c.z - a.z) * w;
          const i = Math.floor((x - ox) / H), j = Math.floor((y - oy) / H), k = Math.floor((z - oz) / H);
          if (i >= 0 && j >= 0 && k >= 0 && i < nx && j < ny && k < nz) surf[id(i, j, k)] = 1;
        }
      }
    }
    // pad by one voxel (closes small gaps in the CAD shell), then everything not reachable from outside is solid;
    // the bins are open at the top, so their insides stay free for the claw
    const pad = surf.slice();
    for (let k = 1; k < nz - 1; k++) for (let j = 1; j < ny - 1; j++) for (let i = 1; i < nx - 1; i++) { const q = id(i, j, k); if (surf[q]) continue;
      if (surf[q - 1] || surf[q + 1] || surf[q - nx] || surf[q + nx] || surf[q - nx * ny] || surf[q + nx * ny]) pad[q] = 1; }
    const outside = new Uint8Array(N); const queue = new Int32Array(N); let qh = 0, qt = 0;
    for (let k = 0; k < nz; k++) for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) if (i === 0 || j === 0 || k === 0 || i === nx - 1 || j === ny - 1 || k === nz - 1) { const q = id(i, j, k); if (!pad[q]) { outside[q] = 1; queue[qt++] = q; } }
    while (qh < qt) { const q = queue[qh++]; const i = q % nx, j = ((q / nx) | 0) % ny, k = (q / (nx * ny)) | 0;
      const nb = [i > 0 ? q - 1 : -1, i < nx - 1 ? q + 1 : -1, j > 0 ? q - nx : -1, j < ny - 1 ? q + nx : -1, k > 0 ? q - nx * ny : -1, k < nz - 1 ? q + nx * ny : -1];
      for (const r of nb) if (r >= 0 && !outside[r] && !pad[r]) { outside[r] = 1; queue[qt++] = r; } }
    // distance to the nearest solid voxel (two-pass chamfer, 26 neighbours), metres
    const D = new Float32Array(N); let solid = 0; for (let q = 0; q < N; q++) { if (!outside[q]) { D[q] = 0; solid++; } else D[q] = 1e9; }
    const w1 = H, w2 = H * Math.SQRT2, w3 = H * Math.sqrt(3);
    const pass = (dir) => {
      const ks = dir > 0 ? 0 : nz - 1, ke = dir > 0 ? nz : -1, js = dir > 0 ? 0 : ny - 1, je = dir > 0 ? ny : -1, is = dir > 0 ? 0 : nx - 1, ie = dir > 0 ? nx : -1;
      for (let k = ks; k !== ke; k += dir) for (let j = js; j !== je; j += dir) for (let i = is; i !== ie; i += dir) {
        const q = id(i, j, k); let best = D[q]; if (best === 0) continue;
        for (let dk = -1; dk <= 0; dk++) for (let dj = -1; dj <= 1; dj++) for (let di = -1; di <= 1; di++) {
          // neighbours already visited in this raster direction
          if (dk === 0 && (dj > 0 || (dj === 0 && di >= 0))) continue;
          const I = i + di * dir, J = j + dj * dir, K = k + dk * dir; if (I < 0 || J < 0 || K < 0 || I >= nx || J >= ny || K >= nz) continue;
          const nn = (di !== 0) + (dj !== 0) + (dk !== 0); const v = D[id(I, J, K)] + (nn === 1 ? w1 : nn === 2 ? w2 : w3); if (v < best) best = v; }
        D[q] = best; }
    };
    pass(1); pass(-1); pass(1); pass(-1);
    this.D = D; this.o = [ox, oy, oz]; this.solidShare = solid / N;
  }
  // clearance from a body-frame point to the body. The solid is padded by a voxel, so the distance between
  // voxel centres, less the two half diagonals that do not cancel with the padding, is a lower bound.
  clear(x, y, z) {
    const [ox, oy, oz] = this.o, [nx, ny, nz] = this.n; const i = Math.floor((x - ox) / H), j = Math.floor((y - oy) / H), k = Math.floor((z - oz) / H);
    if (i < 0 || j < 0 || k < 0 || i >= nx || j >= ny || k >= nz) { const B = this.box; const dx = Math.max(B.min.x - x, 0, x - B.max.x), dy = Math.max(B.min.y - y, 0, y - B.max.y), dz = Math.max(B.min.z - z, 0, z - B.max.z); return Math.hypot(dx, dy, dz) + 0.05 - 0.011; }
    return this.D[(k * ny + j) * nx + i] - 0.011;
  }
  // ---------- the arm as sample points ----------
  buildPoints() {
    const R = this.rig, J = [R.arm.j1, R.arm.j2, R.arm.j3, R.arm.j4];
    this.piv = J.map(j => j.userData.pivot.clone()); this.ax = J.map(j => j.userData.axis.clone());
    const claw = [...R.meta.claw.A.links, ...R.meta.claw.B.links].map(l => l.name);
    const groups = [null, ['upperArm'], ['forearm'], ['wrist', ...claw, 'clawJawA', 'clawJawB', ...(R.geo.clawPadA ? ['clawPadA', 'clawPadB'] : [])]];
    this.pts = [null, null, null, null];
    for (let k = 1; k <= 3; k++) { const seen = new Set(); const out = [];
      for (const n of groups[k]) { const p = R.geo[n].attributes.position; for (let i = 0; i < p.count; i++) { const x = p.getX(i), y = p.getY(i), z = p.getZ(i);
        const key = Math.round(x / 0.018) + ',' + Math.round(y / 0.018) + ',' + Math.round(z / 0.018); if (seen.has(key)) continue; seen.add(key);
        out.push(x - this.piv[k].x, y - this.piv[k].y, z - this.piv[k].z); } }
      this.pts[k] = new Float32Array(out); }
    // where the upper arm sits in the clevis next to the body: those points are the mount, not a collision
    const zero = this.frames([0, 0, 0, 0]); const P = this.pts[1]; const keep = []; let dropped = 0;
    for (let i = 0; i < P.length; i += 3) { const w = this.xf(zero, 1, P[i], P[i + 1], P[i + 2]); const dp = Math.hypot(P[i], P[i + 1], P[i + 2]);
      if (this.clear(w[0], w[1], w[2]) < MARGIN && dp < 0.16) { dropped++; continue; } keep.push(P[i], P[i + 1], P[i + 2]); }
    this.pts[1] = new Float32Array(keep); this.mountDropped = dropped;
    this.links = [0, 1, 2].map(k => this.piv[k + 1].distanceTo(this.piv[k]));
    this.setHeld(null);
  }
  // points put in order by 7 cm cells, with each cell's middle and radius: [x, y, z, r, from, to] a cell
  groups(P) { if (P.groups) return P.groups; const C = new Map(); for (let i = 0; i < P.length; i += 3) { const k = Math.floor(P[i] / 0.07) + ',' + Math.floor(P[i + 1] / 0.07) + ',' + Math.floor(P[i + 2] / 0.07); let l = C.get(k); if (!l) C.set(k, l = []); l.push(P[i], P[i + 1], P[i + 2]); }
    const S = new Float32Array(P.length), G = []; let n = 0; for (const l of C.values()) { let x = 0, y = 0, z = 0; const m = l.length / 3; for (let i = 0; i < l.length; i += 3) { x += l[i] / m; y += l[i + 1] / m; z += l[i + 2] / m; } let r = 0; for (let i = 0; i < l.length; i += 3) r = Math.max(r, Math.hypot(l[i] - x, l[i + 1] - y, l[i + 2] - z)); S.set(l, n); G.push([x, y, z, r, n, n + l.length]); n += l.length; }
    P.set(S); P.groups = G; return G; }
  // the held item's box, as points in the wrist (j4) frame
  setHeld(mesh) {
    this.heldPts = null; this.heldKey = mesh ? mesh.uuid : null;
    if (mesh) { const bb = mesh.geometry.boundingBox || (mesh.geometry.computeBoundingBox(), mesh.geometry.boundingBox); const out = []; const v = new THREE.Vector3();
      mesh.updateMatrix(); const tip = this.rig.tip; const M = new THREE.Matrix4().compose(tip.position, tip.quaternion, tip.scale).multiply(mesh.matrix);
      for (const a of [0, 0.5, 1]) for (const b of [0, 0.5, 1]) for (const c of [0, 0.5, 1]) { v.set(bb.min.x + (bb.max.x - bb.min.x) * a, bb.min.y + (bb.max.y - bb.min.y) * b, bb.min.z + (bb.max.z - bb.min.z) * c).applyMatrix4(M); out.push(v.x, v.y, v.z); }
      this.heldPts = new Float32Array(out); }
    // how far any point can move per radian of each joint: an upper bound from the chain's lengths
    const rad = [0, 0, 0, 0]; const far = (P) => { let m = 0; for (let i = 0; i < P.length; i += 3) m = Math.max(m, Math.hypot(P[i], P[i + 1], P[i + 2])); return m; };
    const reach = [0, far(this.pts[1]), far(this.pts[2]), Math.max(far(this.pts[3]), this.heldPts ? far(this.heldPts) : 0)];
    for (let k = 0; k < 4; k++) for (let j = Math.max(1, k); j <= 3; j++) { let L = reach[j]; for (let m = k; m < j; m++) L += this.links[m]; rad[k] = Math.max(rad[k], L); }
    this.rad = rad; this.nodeCache.clear();
  }
  // joint frames for a pose: rotation (row-major 3x3) and translation of each link, body frame
  frames(q) {
    const F = []; let R = [1, 0, 0, 0, 1, 0, 0, 0, 1], t = [0, 0, 0];
    for (let k = 0; k < 4; k++) {
      const d = k ? this.piv[k].clone().sub(this.piv[k - 1]) : this.piv[0];
      t = [t[0] + R[0] * d.x + R[1] * d.y + R[2] * d.z, t[1] + R[3] * d.x + R[4] * d.y + R[5] * d.z, t[2] + R[6] * d.x + R[7] * d.y + R[8] * d.z];
      const a = this.ax[k], c = Math.cos(q[k]), s = Math.sin(q[k]), C = 1 - c;
      const r = [c + a.x * a.x * C, a.x * a.y * C - a.z * s, a.x * a.z * C + a.y * s, a.y * a.x * C + a.z * s, c + a.y * a.y * C, a.y * a.z * C - a.x * s, a.z * a.x * C - a.y * s, a.z * a.y * C + a.x * s, c + a.z * a.z * C];
      R = [R[0] * r[0] + R[1] * r[3] + R[2] * r[6], R[0] * r[1] + R[1] * r[4] + R[2] * r[7], R[0] * r[2] + R[1] * r[5] + R[2] * r[8],
           R[3] * r[0] + R[4] * r[3] + R[5] * r[6], R[3] * r[1] + R[4] * r[4] + R[5] * r[7], R[3] * r[2] + R[4] * r[5] + R[5] * r[8],
           R[6] * r[0] + R[7] * r[3] + R[8] * r[6], R[6] * r[1] + R[7] * r[4] + R[8] * r[7], R[6] * r[2] + R[7] * r[5] + R[8] * r[8]];
      F.push({ R, t });
    }
    return F;
  }
  xf(F, k, x, y, z) { const { R, t } = F[k]; return [R[0] * x + R[1] * y + R[2] * z + t[0], R[3] * x + R[4] * y + R[5] * z + t[1], R[6] * x + R[7] * y + R[8] * z + t[2]]; }
  // least clearance of the arm (and what it holds) to the body for a pose; stops early under `floor`
  clearance(q, floor = -Infinity) {
    const F = this.frames(q); let m = Infinity;
    const sets = [[1, this.pts[1]], [2, this.pts[2]], [3, this.pts[3]]]; if (this.heldPts) sets.push([3, this.heldPts]);
    for (const [k, P] of sets) { const { R, t } = F[k];
      // (a group is passed over when its middle's clearance, less its radius and 5 cm, is no less than the least so far; off the grid a point reads less than it is, so this can only come out nearer the truth)
      for (const g of this.groups(P)) { { const x = g[0], y = g[1], z = g[2]; if (this.clear(R[0] * x + R[1] * y + R[2] * z + t[0], R[3] * x + R[4] * y + R[5] * z + t[1], R[6] * x + R[7] * y + R[8] * z + t[2]) - g[3] - 0.05 >= m) continue; }
        for (let i = g[4]; i < g[5]; i += 3) { const x = P[i], y = P[i + 1], z = P[i + 2];
          const c = this.clear(R[0] * x + R[1] * y + R[2] * z + t[0], R[3] * x + R[4] * y + R[5] * z + t[1], R[6] * x + R[7] * y + R[8] * z + t[2]);
          if (c < m) { m = c; if (m < floor) return m; } } } }
    return m;
  }
  // ---------- the claw at each opening ----------
  // The claw is a parallel linkage: as it opens its pads swing down and out, as it closes they rise. For openings
  // 0, 0.1 .. 1 this keeps the wrist, claw links and jaws as points in the wrist's frame (as pts[3]), and where the
  // middle between the two pads is, so the ground check and the grip use the claw as it really is at that opening.
  buildClaw() {
    const R = this.rig, j4 = R.arm.j4, keep = R.arm.clawState.open;
    const names = new Set(['wrist', ...R.meta.claw.A.links.map(l => l.name), ...R.meta.claw.B.links.map(l => l.name), 'clawJawA', 'clawJawB', 'clawPadA', 'clawPadB']);
    const meshes = []; R.root.traverse(o => { if (o.isMesh && names.has(o.name)) meshes.push(o); });
    const inv = new THREE.Matrix4(), M = new THREE.Matrix4(), v = new THREE.Vector3(); this.clawPts = []; this.clawMid = [];
    for (let k = 0; k <= 10; k++) {
      R.arm.setClaw(k / 10); R.root.updateMatrixWorld(true); inv.copy(j4.matrixWorld).invert(); const seen = new Set(), out = []; const cA = new THREE.Vector3(), cB = new THREE.Vector3(); let nA = 0, nB = 0;
      for (const m of meshes) { M.multiplyMatrices(inv, m.matrixWorld); const p = m.geometry.attributes.position;
        for (let i = 0; i < p.count; i++) { v.fromBufferAttribute(p, i).applyMatrix4(M);
          if (m.name === 'clawJawA') { cA.add(v); nA++; } else if (m.name === 'clawJawB') { cB.add(v); nB++; }
          const key = Math.round(v.x / 0.012) + ',' + Math.round(v.y / 0.012) + ',' + Math.round(v.z / 0.012); if (seen.has(key)) continue; seen.add(key); out.push(v.x, v.y, v.z); } }
      // the middle between the two gripping faces (the pads), where an item is held; the jaws' middles were well above it
      this.clawPts.push(new Float32Array(out)); this.clawMid.push(R.arm.pads ? R.arm.pads.midAt(k / 10) : cA.divideScalar(nA || 1).add(cB.divideScalar(nB || 1)).multiplyScalar(0.5)); }
    R.arm.setClaw(keep); R.root.updateMatrixWorld(true); this.tipLocal = R.tip.position.clone(); this.claws = [keep];
  }
  // where the middle between the pads is for an opening, from the claw's tip point, in the wrist's frame
  padOffset(open) { const f = Math.max(0, Math.min(10, open * 10)), i = Math.min(9, Math.floor(f)), u = f - i; return this.clawMid[i].clone().lerp(this.clawMid[i + 1], u).sub(this.tipLocal); }
  // ---------- the ground ----------
  // a grid of ground heights round the arm in the robot's frame, made again when the robot has moved
  ensureGround() {
    const src = this.groundOf && this.groundOf(); if (!src) { this.G = null; return; }
    const p = src.p || 0, r = src.r || 0, k = this.Gkey; if (k && Math.hypot(k.x - src.x, k.z - src.z) < 0.02 && Math.abs(k.h - src.h) < 0.01 && Math.abs(k.y - src.y) < 0.002 && Math.abs(k.p - p) < 0.002 && Math.abs(k.r - r) < 0.002) return;
    const c = Math.cos(src.h), s = Math.sin(src.h), cp = Math.cos(p), sp = Math.sin(p), cr = Math.cos(r), sr = Math.sin(r);
    // in the arm's frame (the body, tilted with the suspension): the ground height under each point of the grid; the
    // grid point at the body's floor level is taken to the world through the tilt, and the height found turned back.
    // A 4 cm grid over all the arm reaches and a 2 cm one where the claw picks: across a kerb's edge a coarse grid
    // reads the step part way and let the claw dip a few cm into the kerb's top
    const grid = (x0, x1, z0, z1, d) => { const nx = Math.round((x1 - x0) / d) + 1, nz = Math.round((z1 - z0) / d) + 1, H = new Float32Array(nx * nz);
      for (let j = 0; j < nz; j++) for (let i = 0; i < nx; i++) { const lx = x0 + i * d, lz = z0 + j * d;
        const ox = lx * cr, oz = lx * sr * sp + lz * cp; // fromBody(lx, 0, lz)
        const dy = src.at(src.x + ox * c + oz * s, src.z - ox * s + oz * c) - src.y;
        H[j * nx + i] = ((dy - lz * sp) / cp + lx * sr) / cr; }
      return { x0, z0, d, nx, nz, H, top: H.reduce((a, b) => Math.max(a, b), -9) }; };
    this.G = grid(-0.6, 1.6, -0.9, 1.1, 0.04); this.G2 = grid(0.44, 1.36, -0.56, 0.66, 0.02); this.Gkey = { x: src.x, z: src.z, h: src.h, y: src.y, p, r }; this.nodeCache.clear();
  }
  groundAt(x, z) { if (!this.G) return -9; const h = this.G2 ? gridAt(this.G2, x, z) : null; return h !== null ? h : (gridAt(this.G, x, z) ?? -9); }
  // least height of the arm over the ground: the claw may come within 3 mm, the rest of the arm 2 cm, a held item rests on it
  // (floor: stop at the first point under it)
  groundClear(q, open, floor = -Infinity) {
    if (!this.G) return 1; const F = this.frames(q); let m = Infinity;
    const sets = [[1, this.pts[1], 0.02], [2, this.pts[2], 0.02]]; for (const o of (open === undefined ? this.claws : [open])) sets.push([3, this.clawPts[Math.round(Math.max(0, Math.min(1, o)) * 10)], 0.002]); if (this.heldPts) sets.push([3, this.heldPts, -0.004]);
    for (const [k, P, keep] of sets) { const { R, t } = F[k];
      for (let i = 0; i < P.length; i += 3) { const x = P[i], y = P[i + 1], z = P[i + 2]; const wx = R[0] * x + R[1] * y + R[2] * z + t[0], wy = R[3] * x + R[4] * y + R[5] * z + t[1], wz = R[6] * x + R[7] * y + R[8] * z + t[2];
        const c = wy - this.groundAt(wx, wz) - keep; if (c < m) { m = c; if (m < floor) return m; } } }
    return m;
  }
  // a lower bound of groundClear without looking the ground up: the arm over the highest ground in its reach
  groundOver(q, open) {
    const F = this.frames(q), top = Math.max(this.G.top, this.G2 ? this.G2.top : -9); let m = Infinity;
    const sets = [[1, this.pts[1], 0.02], [2, this.pts[2], 0.02], [3, this.clawPts[Math.round(Math.max(0, Math.min(1, open)) * 10)], 0.002]]; if (this.heldPts) sets.push([3, this.heldPts, -0.004]);
    for (const [k, P, keep] of sets) { const { R, t } = F[k]; for (const g of this.groups(P)) { const c = R[3] * g[0] + R[4] * g[1] + R[5] * g[2] + t[1] - g[3] - keep - top; if (c < m) m = c; } }
    return m;
  }
  // which body part a pose touches, for messages and tests
  touches(q) { return this.clearance(q) < MARGIN; }
  // a straight joint move is safe if, step by step, no point can reach the body before the next check
  segmentOk(a, b, cA) {
    const dq = [0, 1, 2, 3].map(k => b[k] - a[k]); const D = dq.reduce((s, v, k) => s + Math.abs(v) * this.rad[k], 0); if (D < 1e-6) return this.clearance(b) >= MARGIN;
    let t = 0; const q = a.slice(); let n = 0;
    while (true) { const c = (t === 0 && cA !== undefined ? cA : this.clearance(q, MARGIN)) - MARGIN; if (c < 0) return false; if (t >= 1) break;
      const st = c / D; if (st < 0.002 || ++n > 400) return false; t = Math.min(1, t + st); for (let k = 0; k < 4; k++) q[k] = a[k] + dq[k] * t; }
    if (this.G) { const m = Math.max(1, Math.ceil(D / 0.01)), c0 = this.claws[0], c1 = this.claws[this.claws.length - 1]; const floor = Math.min(0, this.groundClear(a, c0)) - 0.001;
      // (well over all the ground in reach: no point can come down to it before that much of the move is made; the claw's
      // opening changes its points too, so then each step is looked at)
      for (let i = 1; i <= m; i++) { for (let k = 0; k < 4; k++) q[k] = a[k] + dq[k] * i / m; const o = c0 + (c1 - c0) * i / m, over = this.groundOver(q, o) - floor; if (over > 0) { if (c0 === c1) i += Math.floor(over / (D / m)); continue; } if (this.groundClear(q, o, floor) < floor) return false; } }
    return true;
  }
  // ---------- planning ----------
  // poses well clear of the body, spread over the joint space: moves that cannot go straight go through one or two of them
  buildHubs() {
    const L = this.limits, cand = [];
    for (let a = L[0][0]; a <= L[0][1]; a += 0.3) for (let b = L[1][0]; b <= L[1][1]; b += 0.3) for (let c = L[2][0]; c <= L[2][1]; c += 0.3) {
      const q = [a, b, c, 0]; const cl = this.clearance(q, 0.035); if (cl >= 0.035 && this.tipHigh(q)) cand.push(q); }
    // farthest-point sampling, weighted by how far the arm moves per radian
    const hubs = [[0, 0.3, -0.4, 0]].filter(q => this.clearance(q) >= 0.035); if (!hubs.length) hubs.push(cand[0]);
    const dmin = cand.map(q => Math.min(...hubs.map(h => this.dist(q, h))));
    while (hubs.length < 36 && cand.length) { let bi = 0; for (let i = 1; i < cand.length; i++) if (dmin[i] > dmin[bi]) bi = i; const h = cand[bi]; hubs.push(h);
      for (let i = 0; i < cand.length; i++) dmin[i] = Math.min(dmin[i], this.dist(cand[i], h)); }
    this.hubs = hubs;
  }
  // waypoint poses keep the whole arm above the robot's own floor level (0.15 m up), so they are clear of the ground anywhere
  tipHigh(q) { const F = this.frames(q); for (const k of [1, 2, 3]) { const P = this.pts[k], { R, t } = F[k]; for (let i = 0; i < P.length; i += 3) if (R[3] * P[i] + R[4] * P[i + 1] + R[5] * P[i + 2] + t[1] < 0.15) return false; } return true; }
  dist(p, q) { return Math.abs(p[0] - q[0]) * this.rad[0] + Math.abs(p[1] - q[1]) * this.rad[1] + Math.abs(p[2] - q[2]) * this.rad[2] + Math.abs((p[3] ?? 0) - (q[3] ?? 0)) * this.rad[3]; }
  plan(a, b) {
    if (!this._noGround) this.ensureGround();
    // already touching (should not happen): first get out by the shortest way to a clear pose, then plan from there
    if (this.clearance(a) < MARGIN) { const esc = this.escape(a); if (esc) { this.stats.escapes = (this.stats.escapes || 0) + 1; const rest = this.plan(esc, b); return [a.slice(), ...rest]; } }
    const t0 = performance.now(); this.stats.plans++; let path = null;
    if (this.segmentOk(a, b)) { path = [a.slice(), b.slice()]; this.stats.straight++; }
    if (!path) { if (!this.hubs) this.buildHubs(); const H = this.hubs.map(h => [h[0], h[1], h[2], b[3]]);
      const fromA = H.map((h, i) => ({ h, i, d: this.dist(a, h) })).sort((x, y) => x.d - y.d), toB = H.map((h, i) => ({ h, i, d: this.dist(h, b) })).sort((x, y) => x.d - y.d);
      // one hub
      const one = H.map(h => ({ h, d: this.dist(a, h) + this.dist(h, b) })).sort((x, y) => x.d - y.d);
      for (const { h } of one.slice(0, 14)) if (this.segmentOk(a, h) && this.segmentOk(h, b)) { path = [a.slice(), h, b.slice()]; this.stats.hub1 = (this.stats.hub1 || 0) + 1; break; }
      // two hubs
      if (!path) { const A = fromA.slice(0, 10).filter(x => this.segmentOk(a, x.h)), B = toB.slice(0, 10).filter(x => this.segmentOk(x.h, b)); let best = null;
        for (const x of A) for (const y of B) { const d = x.d + this.dist(x.h, y.h) + y.d; if ((!best || d < best.d) && this.segmentOk(x.h, y.h)) best = { d, x, y }; }
        if (best) { path = [a.slice(), best.x.h, best.y.h, b.slice()]; this.stats.hub2 = (this.stats.hub2 || 0) + 1; } }
      if (!path) { path = this.search(a, b); if (path) this.stats.searched++; }
      if (path) path = this.shortcut(path);
      else if (this.G && !this._noGround) { // nothing clear of the ground too: keep the body clear at least (the ground check is the softer rule)
        const G = this.G; this.G = null; this._noGround = true; try { path = this.plan(a, b); } finally { this.G = G; this._noGround = false; } this.stats.groundOff = (this.stats.groundOff || 0) + 1; }
      else { this.stats.failed++; path = [a.slice(), b.slice()]; } }
    const ms = performance.now() - t0; this.stats.ms += ms; this.stats.worst = Math.max(this.stats.worst, ms); this.lastPath = path; return path;
  }
  escape(a) { for (let r = 0.05; r <= 0.8; r *= 1.5) { let best = null; for (let i = 0; i < 40; i++) { const q = a.map((v, k) => k < 3 ? v + (Math.random() * 2 - 1) * r : v);
      if (q.some((v, k) => k < 3 && (v < this.limits[k][0] || v > this.limits[k][1]))) continue; const c = this.clearance(q); if (c >= MARGIN + 0.01 && (!best || this.dist(a, q) < this.dist(a, best))) best = q; } if (best) return best; } return null; }
  search(a, b) {
    const L = this.limits, s = STEP; const n = [0, 1, 2].map(k => Math.floor((L[k][1] - L[k][0]) / s) + 1);
    const key = (i) => i[0] + n[0] * (i[1] + n[1] * i[2]); const qOf = (i, w) => [L[0][0] + i[0] * s, L[1][0] + i[1] * s, L[2][0] + i[2] * s, w];
    const w4 = [a[3], b[3]];
    const nodeClear = (i) => { const k = key(i) * 2 + (w4[0] === w4[1] ? 0 : 1); let c = this.nodeCache.get(k); if (c === undefined) { c = Math.min(this.clearance(qOf(i, w4[0]), MARGIN), w4[0] === w4[1] ? Infinity : this.clearance(qOf(i, w4[1]), MARGIN)); this.nodeCache.set(k, c); } return c; };
    const cell = (q) => [0, 1, 2].map(k => Math.max(0, Math.min(n[k] - 1, Math.round((q[k] - L[k][0]) / s))));
    const near = (q, w) => { const c0 = cell(q); const out = []; for (let d0 = -1; d0 <= 1; d0++) for (let d1 = -1; d1 <= 1; d1++) for (let d2 = -1; d2 <= 1; d2++) { const i = [c0[0] + d0, c0[1] + d1, c0[2] + d2]; if (i.some((v, k) => v < 0 || v >= n[k])) continue; out.push(i); }
      out.sort((x, y) => dist(qOf(x, w), q) - dist(qOf(y, w), q)); return out; };
    const dist = (p, q) => Math.abs(p[0] - q[0]) * this.rad[0] + Math.abs(p[1] - q[1]) * this.rad[1] + Math.abs(p[2] - q[2]) * this.rad[2];
    // join the start and goal to the grid
    let si = null; for (const i of near(a, a[3])) { if (nodeClear(i) >= MARGIN && this.segmentOk(a, qOf(i, a[3]))) { si = i; break; } }
    if (!si) { const i = near(a, a[3]).find(i => nodeClear(i) >= MARGIN); if (!i) return null; si = i; } // the arm already touches: leave by the nearest clear node
    let gi = null; for (const i of near(b, b[3])) { if (nodeClear(i) >= MARGIN && this.segmentOk(qOf(i, b[3]), b)) { gi = i; break; } }
    if (!gi) return null;
    const goal = qOf(gi, b[3]); const gk = key(gi);
    const open = new Heap(); const g = new Map(), from = new Map(), closed = new Set(); const sk = key(si);
    g.set(sk, 0); from.set(sk, -1); open.push(sk, dist(qOf(si, 0), goal)); const idx = new Map([[sk, si]]);
    let expanded = 0;
    while (open.size) { const k = open.pop(); if (closed.has(k)) continue; closed.add(k); expanded++; if (expanded > 6000) break;
      const i = idx.get(k); const q = qOf(i, w4[0]);
      if (k !== sk) { const p = from.get(k); const qp = qOf(idx.get(p), w4[0]); const cp = nodeClear(idx.get(p)), cq = nodeClear(i);
        // certified if the two ends' clearances cover the worst point movement, else checked step by step
        const D = dist(qp, q) + 0; if (!(cq >= MARGIN && (cp + cq - 2 * MARGIN > D || this.segmentOk(qp, q)))) { closed.delete(k); g.delete(k); continue; } }
      if (k === gk) { this.stats.expanded += expanded; const path = [b.slice()]; let c = k; while (c !== -1) { const qq = qOf(idx.get(c), 0); path.push(qq); c = from.get(c); } path.push(a.slice()); path.reverse();
        const T = path.length; for (let m = 1; m < T - 1; m++) path[m][3] = a[3] + (b[3] - a[3]) * (m / (T - 1)); return path; }
      for (let d0 = -1; d0 <= 1; d0++) for (let d1 = -1; d1 <= 1; d1++) for (let d2 = -1; d2 <= 1; d2++) { if (!d0 && !d1 && !d2) continue;
        const j = [i[0] + d0, i[1] + d1, i[2] + d2]; if (j.some((v, m) => v < 0 || v >= n[m])) continue; const kj = key(j); if (closed.has(kj)) continue;
        const ng = g.get(k) + dist(q, qOf(j, 0)); if (ng < (g.get(kj) ?? Infinity)) { g.set(kj, ng); from.set(kj, k); idx.set(kj, j); open.push(kj, ng + dist(qOf(j, 0), goal)); } }
    }
    this.stats.expanded += expanded; return null;
  }
  shortcut(path) {
    const out = [path[0]]; let i = 0;
    while (i < path.length - 1) { let j = path.length - 1; while (j > i + 1 && !this.segmentOk(path[i], path[j])) j--; out.push(path[j]); i = j; }
    return out;
  }
}

class Heap {
  constructor() { this.k = []; this.p = []; }
  get size() { return this.k.length; }
  push(key, pri) { const k = this.k, p = this.p; k.push(key); p.push(pri); let i = k.length - 1; while (i > 0) { const a = (i - 1) >> 1; if (p[a] <= p[i]) break; [k[a], k[i]] = [k[i], k[a]]; [p[a], p[i]] = [p[i], p[a]]; i = a; } }
  pop() { const k = this.k, p = this.p; const top = k[0]; const lk = k.pop(), lp = p.pop(); if (k.length) { k[0] = lk; p[0] = lp; let i = 0; const n = k.length;
    while (true) { const l = 2 * i + 1, r = l + 1; let m = i; if (l < n && p[l] < p[m]) m = l; if (r < n && p[r] < p[m]) m = r; if (m === i) break; [k[m], k[i]] = [k[i], k[m]]; [p[m], p[i]] = [p[i], p[m]]; i = m; } }
    return top; }
}
