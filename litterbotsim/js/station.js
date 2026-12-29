// The collection point at the dock: a curbside station with one compartment for each of LitterBot's bins and a
// small hoist that lifts the sealed bags out of the robot, plus the charging bay and post. Everything is built in
// code in LitterBot's own style (light grey rounded panels, dark grey trim, the bin colours, the arm's blue).
//
// Why a hoist and not the robot's arm: the arm is a ground-picking arm. Over the bins, at the height a bag must be
// lifted to clear the rim (knot 1.1 m up), every clear arm pose found has the claw pointing up (claw direction
// 0.7 to 0.9 upward; it only points down within about 0.2 m of the ground), so a bag held by it would hang through
// the claw and forearm. A hoist on the station hangs the bag from a cable, which reads right and is believable for
// a full bag.
//
// Station frame: origin on the ground under the robot's middle when it is parked, +z the way it faces, +x its arm
// side, y up; the same axes as the robot frame. The bag change runs on the simulator's own clock, in step with the
// three phases in robot.js (ASSUME.seal, .dispense, .newBag), and does not move the robot.
import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import * as RB from './robot.js?v=13';

const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const sstep = (a, b, x) => { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); };
const ease = (t) => t < 0.5 ? 4 * t * t * t : 1 - (-2 * t + 2) ** 3 / 2;
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

export const LAYOUT = {
  pad: { x0: -0.65, x1: 0.65, z0: -0.75, z1: 0.75 },
  cab: { x0: 0.74, x1: 1.58, z0: -0.86, z1: 0.86, top: 0.74, floor: 0.10 },
  hop: { x0: 0.84, x1: 1.16, half: 0.165 }, win: { x0: 1.21, x1: 1.50, half: 0.165 },
  mast: { x: 0.80, z: 0, top: 1.47 }, boomY: 1.56, carry: 1.30, home: { th: -Math.PI / 2, rho: 0.34, y: 1.40 },
  post: { x: 1.03, z: 1.10 },
};
const C = LAYOUT.cab, H = LAYOUT.hop, WN = LAYOUT.win, MA = LAYOUT.mast;
const FAS = { d: 0.064, h0: 0.014, h1: 0.06 }; // display fascia: depth, low (robot side) and high edge
// compartments from the back (-z) to the front; each takes 4 bags in its two cells, two high
export const COMPARTMENTS = ['compost', 'recycling', 'trash', 'review'];
const CAPACITY = 4;
const compZ = (k) => C.z0 + (k + 0.5) * (C.z1 - C.z0) / 4;

const COL = { body: 0xe3e4e2, bodyHi: 0xeeeeec, trim: 0x4b4e51, dark: 0x2b2e32, interior: 0x7a8087, blue: 0x3b61b4, sky: 0x9dcfed, padTop: 0xc6cacd, rubber: 0x3d4043 };
export const BIN_COL = { trash: 0x3c3f43, review: 0xd29a2c, recycling: 0x3a77c4, compost: 0x4f8a3a };
const BAG_COL = { trash: 0x2d3135, review: 0xd9a23a, recycling: 0x4a8ad4, compost: 0x66a34a };
const CSS = (c) => '#' + c.toString(16).padStart(6, '0');

let MATS = null;
function mats() {
  if (MATS) return MATS; const S = (color, roughness = 0.55, extra) => new THREE.MeshStandardMaterial({ color, roughness, metalness: 0.02, ...extra });
  MATS = {
    body: S(COL.body, 0.5), bodyHi: S(COL.bodyHi, 0.45), trim: S(COL.trim, 0.65), dark: S(COL.dark, 0.4), interior: S(COL.interior, 0.9), blue: S(COL.blue, 0.4), sky: S(COL.sky, 0.45),
    padTop: S(COL.padTop, 0.8), rubber: S(COL.rubber, 0.95), steel: new THREE.MeshStandardMaterial({ color: 0x5d6166, roughness: 0.35, metalness: 0.7 }),
    copper: new THREE.MeshStandardMaterial({ color: 0xc8874a, roughness: 0.3, metalness: 0.85 }), screen: S(0x15191d, 0.22),
    glass: new THREE.MeshPhysicalMaterial({ color: 0x2a3a46, roughness: 0.08, metalness: 0, transparent: true, opacity: 0.26, depthWrite: false }),
    lidGlass: new THREE.MeshPhysicalMaterial({ color: 0x22313b, roughness: 0.1, metalness: 0, transparent: true, opacity: 0.5, depthWrite: false, side: THREE.DoubleSide }),
    cable: S(0x26292c, 0.6), bin: {}, bag: {}, tie: S(0xf1f2f0, 0.5), loop: S(COL.sky, 0.4),
  };
  for (const b of Object.keys(BIN_COL)) { MATS.bin[b] = S(BIN_COL[b], 0.45); MATS.bag[b] = new THREE.MeshStandardMaterial({ color: BAG_COL[b], roughness: b === 'trash' ? 0.3 : 0.42, metalness: 0, side: THREE.DoubleSide }); }
  return MATS;
}
const glow = (color, k = 1.4) => new THREE.MeshStandardMaterial({ color: 0x111111, emissive: color, emissiveIntensity: k, roughness: 0.4 });

// ---------- geometry helpers ----------
// geometries of one material are merged into a single mesh: position and normal only, not indexed
function norm(g) { const h = g.index ? g.toNonIndexed() : g; for (const k of Object.keys(h.attributes)) if (k !== 'position' && k !== 'normal') h.deleteAttribute(k); if (!h.attributes.normal) h.computeVertexNormals(); h.clearGroups(); return h; }
class Kit {
  constructor() { this.byMat = new Map(); }
  add(mat, geo, x = 0, y = 0, z = 0, rx = 0, ry = 0, rz = 0) { const g = norm(geo); if (rx || ry || rz) g.applyMatrix4(new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(rx, ry, rz))); g.translate(x, y, z);
    if (!this.byMat.has(mat)) this.byMat.set(mat, []); this.byMat.get(mat).push(g); return g; }
  build(parent, shadow = true) { const out = []; for (const [mat, list] of this.byMat) { const m = new THREE.Mesh(mergeGeometries(list), mat); m.castShadow = shadow && !mat.transparent; m.receiveShadow = !mat.transparent; parent.add(m); out.push(m); } return out; }
}
function rrect(p, x0, y0, x1, y1, r) {
  r = Math.max(0.0005, Math.min(r, (x1 - x0) / 2 - 1e-4, (y1 - y0) / 2 - 1e-4));
  p.moveTo(x0 + r, y0); p.lineTo(x1 - r, y0); p.absarc(x1 - r, y0 + r, r, -Math.PI / 2, 0); p.lineTo(x1, y1 - r); p.absarc(x1 - r, y1 - r, r, 0, Math.PI / 2);
  p.lineTo(x0 + r, y1); p.absarc(x0 + r, y1 - r, r, Math.PI / 2, Math.PI); p.lineTo(x0, y0 + r); p.absarc(x0 + r, y0 + r, r, Math.PI, Math.PI * 1.5); return p;
}
// a flat plate in the xz plane from y0 to y0 + t with rounded corners and holes, its edges bevelled as a moulded part
function plate(x0, z0, x1, z1, r, y0, t, holes = [], b = 0.004) {
  const s = rrect(new THREE.Shape(), x0 + b, -(z1 - b), x1 - b, -(z0 + b), r - b);
  for (const h of holes) s.holes.push(rrect(new THREE.Path(), h.x0 - b, -(h.z1 + b), h.x1 + b, -(h.z0 - b), (h.r ?? 0.02) + b));
  const g = new THREE.ExtrudeGeometry(s, { depth: Math.max(0.0005, t - 2 * b), bevelEnabled: b > 0, bevelThickness: b, bevelSize: b, bevelSegments: 2, curveSegments: 6 });
  g.rotateX(-Math.PI / 2); g.translate(0, y0 + b, 0); return g;
}
const rbox = (w, h, d, r = 0.01, seg = 2) => new RoundedBoxGeometry(w, h, d, seg, Math.min(r, w / 2 - 1e-4, h / 2 - 1e-4, d / 2 - 1e-4));
const cyl = (r, h, n = 16) => new THREE.CylinderGeometry(r, r, h, n);

// ---------- pictures drawn with shapes ----------
function canvas(w, h) { const c = document.createElement('canvas'); c.width = w; c.height = h; return [c, c.getContext('2d')]; }
function rr2(g, x, y, w, h, r) { g.beginPath(); g.moveTo(x + r, y); g.arcTo(x + w, y, x + w, y + h, r); g.arcTo(x + w, y + h, x, y + h, r); g.arcTo(x, y + h, x, y, r); g.arcTo(x, y, x + w, y, r); g.closePath(); }
// the LitterBot mark: a blue badge with the robot drawn in white (body, bins on top, wheels, the arm with its claw)
function markTexture() {
  const [c, g] = canvas(256, 256); g.scale(2.56, 2.56);
  g.fillStyle = CSS(COL.blue); rr2(g, 4, 4, 92, 92, 20); g.fill();
  g.fillStyle = '#ffffff'; rr2(g, 16, 40, 52, 26, 8); g.fill();
  ['#3c3f43', '#3a77c4', '#4f8a3a', '#d29a2c'].forEach((col, i) => { g.fillStyle = col; rr2(g, 21 + i * 11.5, 44, 9, 8, 2); g.fill(); });
  for (const x of [27, 57]) { g.fillStyle = '#ffffff'; g.beginPath(); g.arc(x, 70, 9, 0, 7); g.fill(); g.fillStyle = CSS(COL.blue); g.beginPath(); g.arc(x, 70, 3.5, 0, 7); g.fill(); }
  g.strokeStyle = '#ffffff'; g.lineCap = 'round'; g.lineJoin = 'round'; g.lineWidth = 5; g.beginPath(); g.moveTo(64, 46); g.lineTo(74, 24); g.lineTo(84, 40); g.stroke();
  g.lineWidth = 3; g.beginPath(); g.moveTo(80, 44); g.lineTo(84, 52); g.moveTo(88, 42); g.lineTo(88, 51); g.stroke();
  g.fillStyle = CSS(COL.sky); g.beginPath(); g.arc(86, 58, 3, 0, 7); g.fill();
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 4; return t;
}
// small pictures for each bin, in white
function binIcon(g, bin, x, y, s) {
  g.save(); g.translate(x, y); g.scale(s, s); g.fillStyle = '#ffffff'; g.strokeStyle = '#ffffff'; g.lineWidth = 2.2; g.lineCap = 'round'; g.lineJoin = 'round';
  if (bin === 'trash') { g.beginPath(); g.moveTo(-9, -4); g.quadraticCurveTo(-11, 12, 0, 12); g.quadraticCurveTo(11, 12, 9, -4); g.quadraticCurveTo(0, -8, -9, -4); g.fill(); g.beginPath(); g.moveTo(-4, -7); g.lineTo(0, -11); g.lineTo(4, -7); g.stroke(); }
  else if (bin === 'recycling') { rr2(g, -6, -4, 12, 16, 3); g.fill(); g.fillRect(-3, -9, 6, 6); g.fillRect(-4, -12, 8, 3); }
  else if (bin === 'compost') { g.beginPath(); g.moveTo(-9, 10); g.quadraticCurveTo(-10, -9, 10, -11); g.quadraticCurveTo(10, 9, -9, 10); g.fill(); g.strokeStyle = CSS(BIN_COL.compost); g.beginPath(); g.moveTo(-7, 8); g.lineTo(6, -6); g.stroke(); }
  else { g.beginPath(); g.arc(-2, -2, 7, 0, 7); g.stroke(); g.lineWidth = 3.5; g.beginPath(); g.moveTo(3, 3); g.lineTo(9, 9); g.stroke(); }
  g.restore();
}
// seven-segment digits drawn as polygons (no font)
const SEG = { a: [[1, 0], [9, 0], [8, 1.6], [2, 1.6]], b: [[9.4, 0.6], [9.4, 8.6], [8, 7.8], [8, 1.9]], c: [[9.4, 9.4], [9.4, 17.4], [8, 16.1], [8, 10.2]], d: [[1, 18], [9, 18], [8, 16.4], [2, 16.4]], e: [[0.6, 9.4], [0.6, 17.4], [2, 16.1], [2, 10.2]], f: [[0.6, 0.6], [0.6, 8.6], [2, 7.8], [2, 1.9]], g: [[1, 9], [2.2, 8.2], [7.8, 8.2], [9, 9], [7.8, 9.8], [2.2, 9.8]] };
const DIG = ['abcdef', 'bc', 'abged', 'abgcd', 'fgbc', 'afgcd', 'afgedc', 'abc', 'abcdefg', 'abcdfg'];
function digit(g, n, x, y, s, on, off) { for (const k of 'abcdefg') { g.fillStyle = n !== null && DIG[n].includes(k) ? on : off; g.beginPath(); SEG[k].forEach(([u, v], i) => (i ? g.lineTo : g.moveTo).call(g, x + u * s, y + v * s)); g.closePath(); g.fill(); } }

// ---------- the bag: a lofted soft shape that can be an open liner, a sealed bag or a folded new liner ----------
const RS = 26, SS = 24;
// ring control points [v, y, sx, sz, p, wrinkle]: y up from the bag's bottom, sx/sz half widths, p the superellipse exponent
function interp(P, v) { let i = 1; while (i < P.length - 1 && P[i][0] < v) i++; const a = P[i - 1], b = P[i], f = clamp((v - a[0]) / (b[0] - a[0] || 1), 0, 1); return a.map((x, k) => x + (b[k] - x) * f); }
class Bag {
  constructor(bin, tub, depth) {
    this.bin = bin; this.W = tub.W; this.D = tub.D; this.depth = depth; this.seed = Math.random() * 10;
    this.p = { open: 1, seal: 0, twist: 0, tie: 0, hang: 0, slack: 0, fade: 1 }; this.dirty = true; this.setFill(0.5);
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(RS * SS * 3), 3)); const idx = [];
    for (let i = 0; i < RS - 1; i++) for (let j = 0; j < SS; j++) { const a = i * SS + j, b = i * SS + (j + 1) % SS, c = (i + 1) * SS + j, d = (i + 1) * SS + (j + 1) % SS; idx.push(a, c, b, b, c, d); }
    g.setIndex(idx); this.geo = g;
    const M = mats(); this.mat = M.bag[bin];
    this.group = new THREE.Group(); this.mesh = new THREE.Mesh(g, this.mat); this.mesh.castShadow = true; this.mesh.receiveShadow = true; this.mesh.frustumCulled = false; this.group.add(this.mesh);
    this.mesh.onBeforeRender = () => { if (this.dirty) this.reshape(); };
    // the tie: a band round the neck and a loop handle the hoist's hook takes (its hole faces x, so the hook goes in along x)
    this.band = new THREE.Mesh(cyl(0.016, 0.013, 14), M.tie); this.loop = new THREE.Mesh(new THREE.TorusGeometry(0.028, 0.0042, 8, 24), M.loop); this.loop.rotation.y = Math.PI / 2;
    for (const m of [this.band, this.loop]) { m.castShadow = true; m.visible = false; this.group.add(m); }
    this.reshape();
  }
  // the sealed bag: contents settle in the bottom, the empty rest of the bag is gathered into a twisted neck
  setFill(f) { const d = this.depth; this.hb = clamp(f, 0.12, 1) * d; this.H = Math.max(d + 0.05, this.hb + 0.085); this.hp = this.H + 0.06; this.dirty = true; }
  // the neck's top with the slack film folded down (a bag lying in a compartment), and how far the knot is then
  get top() { const y0 = this.hb + 0.02, L = this.H - y0; return y0 + L * (1 - this.p.slack * (1 - Math.min(1, 0.1 / L))); }
  set(o) { for (const k in o) if (Math.abs((this.p[k] ?? -1) - o[k]) > 1e-4) { this.p[k] = o[k]; this.dirty = true; } }
  profiles() {
    const W = this.W, D = this.D, d = this.depth, hb = this.hb, H = this.H, r = 0.013, sh = clamp(H - hb - 0.05, 0.025, 0.07);
    const sealed = [[0, 0, 0, 0, 3, 0], [0.04, 0.001, W * 0.55, D * 0.55, 3.5, 0.02], [0.09, 0.008, W * 0.9, D * 0.9, 4, 0.03], [0.14, 0.028, W, D, 4, 0.03],
      [0.45, Math.max(0.03, hb * 0.52), W * 1.02, D * 1.03, 4, 0.04], [0.58, Math.max(0.035, hb - 0.012), W * 0.96, D * 0.97, 3.4, 0.05], [0.66, hb + sh * 0.5, W * 0.52, D * 0.55, 2.4, 0.12],
      [0.72, hb + sh, r * 1.6, r * 1.6, 2, 0.28], [0.88, H - 0.036, r, r, 2, 0.28], [0.93, H - 0.02, r * 1.75, r * 1.75, 2, 0.14], [0.97, H - 0.006, r * 1.35, r * 1.35, 2, 0.2], [1, H, 0, 0, 2, 0]];
    const open = [[0, 0, 0, 0, 3, 0], [0.04, 0.001, W * 0.55, D * 0.55, 3.5, 0.01], [0.09, 0.006, W * 0.93, D * 0.93, 5, 0.01], [0.14, 0.022, W, D, 6, 0.01],
      [0.45, d * 0.45, W, D, 6, 0.012], [0.58, d * 0.62, W, D, 6, 0.012], [0.66, d * 0.75, W, D, 6, 0.012], [0.72, d * 0.86, W, D, 6, 0.012], [0.88, d - 0.004, W, D, 6, 0.01],
      [0.93, d + 0.01, W + 0.002, D + 0.002, 6, 0.01], [0.97, d + 0.006, W + 0.003, D + 0.003, 6, 0.01], [1, d - 0.03, W + 0.003, D + 0.003, 6, 0.012]];
    const flat = open.map(([v, , sx, sz, p]) => [v, 0.002 + v * 0.012, Math.min(sx, W * (0.35 + v * 0.6)), Math.min(sz, D * (0.35 + v * 0.6)), p, 0.05]);
    return { sealed, open, flat };
  }
  reshape() {
    this.dirty = false; const P = this.profiles(), p = this.p, out = this.geo.attributes.position.array; const hang = p.hang;
    for (let i = 0; i < RS; i++) {
      const v = i / (RS - 1);
      const wo = sstep(0.45 * v, 0.45 * v + 0.55, p.open), ws = sstep(0.35 * (1 - v), 0.35 * (1 - v) + 0.55, p.seal);
      const A = interp(P.flat, v), B = interp(P.open, v), S = interp(P.sealed, v);
      const q = A.map((x, k) => { const o = x + (B[k] - x) * wo; return o + (S[k] - o) * ws; });
      let [, y, sx, sz, e, wr] = q;
      if (hang > 0) { // hanging from its loop: the contents round the bottom out, the body narrows and stretches, the slack top tapers into the neck
        if (v < 0.66) { const m = Math.min(sx, sz), k = 1 - 0.16 * hang; sx = (sx + (m - sx) * 0.35 * hang) * k; sz = (sz + (m - sz) * 0.35 * hang) * k; e += (2.2 - e) * hang; y = y * (1 + 0.08 * hang) - 0.012 * hang * (1 - v / 0.66); }
        else if (v < 0.88) { const f = 1 - (v - 0.66) / 0.22, m = Math.min(this.W, this.D) * 0.5 * f * f * hang; sx = Math.max(sx, m); sz = Math.max(sz, m); } }
      if (p.slack > 0) { const y0 = this.hb + 0.02; if (y > y0) y = y0 + (y - y0) * (this.top - y0) / (this.H - y0); if (v < 0.66) { sx *= 1 + 0.12 * p.slack; sz *= 1 + 0.12 * p.slack; } }
      const tw = p.twist * Math.max(0, (v - 0.66) / 0.34) * Math.PI * 3;
      for (let j = 0; j < SS; j++) {
        const a = j / SS * Math.PI * 2 + tw, c = Math.cos(a), s = Math.sin(a), ex = 2 / e;
        const n = 1 + wr * (0.55 * Math.sin(a * 7 + this.seed + v * 11) + 0.45 * Math.sin(a * 3 - this.seed * 2 + v * 23));
        const k = (i * SS + j) * 3; out[k] = sx * Math.sign(c) * Math.abs(c) ** ex * n; out[k + 1] = y; out[k + 2] = sz * Math.sign(s) * Math.abs(s) ** ex * n;
      }
    }
    this.geo.attributes.position.needsUpdate = true; this.geo.computeVertexNormals();
    const t = sstep(0, 1, p.tie); for (const m of [this.band, this.loop]) { m.visible = t > 0.01; m.scale.setScalar(Math.max(0.01, t)); }
    const Ht = this.top; this.band.position.set(0, Ht - 0.05 * (Ht - this.hb) / (this.H - this.hb), 0); this.loop.position.set(0, Ht + 0.004 + 0.028, 0);
    if (p.fade < 1) { if (!this.mesh.material.transparent) { this.mesh.material = this.mat.clone(); this.mesh.material.transparent = true; } this.mesh.material.opacity = p.fade; }
    else if (this.mesh.material !== this.mat) { this.mesh.material.dispose(); this.mesh.material = this.mat; }
  }
  dispose() { this.group.removeFromParent(); this.geo.dispose(); if (this.mesh.material !== this.mat) this.mesh.material.dispose(); this.band.geometry.dispose(); this.loop.geometry.dispose(); }
}

// ---------- the collection station: cabinet, compartments, lids, displays and the hoist ----------
export function makeCollectionStation() {
  const M = mats(); const group = new THREE.Group(); group.name = 'collection station'; const kit = new Kit(), glassKit = new Kit();
  const W = C.x1 - C.x0, L = C.z1 - C.z0, cx = (C.x0 + C.x1) / 2, wallH = C.top - 0.03 - 0.06, wy = 0.06 + wallH / 2;
  // plinth, with a skirt that reaches into the ground so uneven ground leaves no gap
  kit.add(M.trim, rbox(W - 0.04, 0.32, L - 0.04, 0.02), cx, -0.09, 0);
  // walls: light grey outside, dark inside, rounded corner posts
  kit.add(M.body, rbox(0.04, wallH, L - 0.06, 0.012), C.x0 + 0.02, wy, 0); kit.add(M.body, rbox(0.04, wallH, L - 0.06, 0.012), C.x1 - 0.02, wy, 0);
  for (const s of [-1, 1]) kit.add(M.body, rbox(W - 0.06, wallH, 0.04, 0.012), cx, wy, s * (L / 2 - 0.02));
  for (const x of [C.x0 + 0.045, C.x1 - 0.045]) for (const z of [C.z0 + 0.045, C.z1 - 0.045]) kit.add(M.body, cyl(0.045, wallH, 20), x, wy, z);
  kit.add(M.interior, new THREE.BoxGeometry(0.004, wallH - 0.02, L - 0.1), C.x0 + 0.042, wy, 0); kit.add(M.interior, new THREE.BoxGeometry(0.004, wallH - 0.02, L - 0.1), C.x1 - 0.042, wy, 0);
  for (const s of [-1, 1]) kit.add(M.interior, new THREE.BoxGeometry(W - 0.1, wallH - 0.02, 0.004), cx, wy, s * (L / 2 - 0.042));
  kit.add(M.interior, new THREE.BoxGeometry(W - 0.08, 0.02, L - 0.08), cx, C.floor - 0.01, 0);
  for (let k = 1; k < 4; k++) kit.add(M.interior, new THREE.BoxGeometry(W - 0.08, wallH - 0.03, 0.012), cx, wy, C.z0 + k * L / 4);
  // the top deck with a hopper and a window over each compartment
  const holes = []; for (let k = 0; k < 4; k++) { const zc = compZ(k); holes.push({ x0: H.x0, x1: H.x1, z0: zc - H.half, z1: zc + H.half, r: 0.028 }, { x0: WN.x0, x1: WN.x1, z0: zc - WN.half, z1: zc + WN.half, r: 0.02 }); }
  kit.add(M.body, plate(C.x0, C.z0, C.x1, C.z1, 0.05, C.top - 0.032, 0.032, holes, 0.007));
  // a light blue line under the deck's lip on the robot's side, a kick plate and vents below
  kit.add(M.sky, new THREE.BoxGeometry(0.004, 0.012, L - 0.12), C.x0 - 0.001, C.top - 0.05, 0);
  kit.add(M.trim, new THREE.BoxGeometry(0.006, 0.06, L - 0.1), C.x0 - 0.001, 0.09, 0);
  const M_ = mats();
  for (let k = 0; k < 4; k++) {
    const zc = compZ(k), bin = COMPARTMENTS[k];
    for (let r = 0; r < 3; r++) kit.add(M.dark, rbox(0.006, 0.01, 0.16, 0.004), C.x0 - 0.002, 0.16 + r * 0.025, zc);
    // hopper: a coloured rim and a dark throat
    kit.add(M_.bin[bin], plate(H.x0 - 0.022, zc - H.half - 0.022, H.x1 + 0.022, zc + H.half + 0.022, 0.045, C.top - 0.002, 0.016, [{ x0: H.x0, x1: H.x1, z0: zc - H.half, z1: zc + H.half, r: 0.028 }], 0.004));
    for (const s of [-1, 1]) { kit.add(M.interior, new THREE.BoxGeometry(H.x1 - H.x0, 0.14, 0.004), (H.x0 + H.x1) / 2, C.top - 0.1, zc + s * H.half); kit.add(M.interior, new THREE.BoxGeometry(0.004, 0.14, 2 * H.half), s < 0 ? H.x0 : H.x1, C.top - 0.1, zc); }
    // window: a dark frame and smoked glass
    kit.add(M.trim, plate(WN.x0 - 0.012, zc - WN.half - 0.012, WN.x1 + 0.012, zc + WN.half + 0.012, 0.03, C.top - 0.002, 0.006, [{ x0: WN.x0, x1: WN.x1, z0: zc - WN.half, z1: zc + WN.half, r: 0.02 }], 0.002));
    glassKit.add(M.glass, rbox(WN.x1 - WN.x0 + 0.012, 0.006, 2 * WN.half + 0.012, 0.003), (WN.x0 + WN.x1) / 2, C.top - 0.016, zc);
    // hinge barrels for the lid along the hopper's outer edge
    for (const s of [-1, 1]) kit.add(M.trim, cyl(0.008, 0.06, 10), H.x1 + 0.03, C.top + 0.018, zc + s * 0.11, Math.PI / 2, 0, 0);
    // door on the outer face for the collectors: a panel, a band in the bin's colour, a handle, hinges and a lock
    kit.add(M.bodyHi, rbox(0.012, 0.5, 0.39, 0.006), C.x1 + 0.004, 0.38, zc); kit.add(M_.bin[bin], new THREE.BoxGeometry(0.006, 0.05, 0.39), C.x1 + 0.009, 0.565, zc);
    kit.add(M.trim, rbox(0.03, 0.035, 0.14, 0.01), C.x1 + 0.02, 0.44, zc); for (const y of [0.2, 0.56]) kit.add(M.trim, cyl(0.008, 0.05, 10), C.x1 + 0.012, y, zc - 0.2);
    kit.add(M.steel, cyl(0.009, 0.008, 12), C.x1 + 0.012, 0.32, zc + 0.15, 0, 0, Math.PI / 2);
    // display fascia on the robot's side of the deck, tilted up towards it
    const prof = new THREE.Shape(); prof.moveTo(0, 0); prof.lineTo(FAS.d, 0); prof.lineTo(FAS.d, FAS.h1); prof.lineTo(0, FAS.h0); prof.closePath();
    const wedge = new THREE.ExtrudeGeometry(prof, { depth: 0.22, bevelEnabled: true, bevelThickness: 0.004, bevelSize: 0.004, bevelSegments: 2 }); wedge.translate(0, 0, -0.11);
    kit.add(M.trim, wedge, C.x0 + 0.008, C.top, zc);
  }
  kit.build(group); glassKit.build(group, false);
  // the LitterBot mark on the end facing back and on the outer face
  const mark = new THREE.MeshBasicMaterial({ map: markTexture(), transparent: true, toneMapped: false });
  const m1 = new THREE.Mesh(new THREE.PlaneGeometry(0.2, 0.2), mark); m1.position.set(cx, 0.42, C.z0 - 0.003); m1.rotation.y = Math.PI; group.add(m1);
  const m2 = new THREE.Mesh(new THREE.PlaneGeometry(0.14, 0.14), mark); m2.position.set(C.x1 + 0.011, 0.42, C.z1 - 0.05); m2.rotation.y = Math.PI / 2; group.add(m2);
  // displays and status lights
  const slope = Math.atan2(FAS.h1 - FAS.h0, FAS.d), dispW = 0.17, dispH = 0.068;
  const slots = {}, lids = {};
  COMPARTMENTS.forEach((bin, k) => {
    const zc = compZ(k);
    const [cv, g] = canvas(256, 104); const tex = new THREE.CanvasTexture(cv); tex.colorSpace = THREE.SRGBColorSpace; tex.anisotropy = 4;
    const dm = new THREE.Mesh(new THREE.PlaneGeometry(dispW, dispH), new THREE.MeshBasicMaterial({ map: tex, toneMapped: false }));
    dm.matrixAutoUpdate = false; dm.matrix.makeBasis(new THREE.Vector3(0, 0, 1), new THREE.Vector3(Math.cos(slope), Math.sin(slope), 0), new THREE.Vector3(-Math.sin(slope), Math.cos(slope), 0));
    const mid = new THREE.Vector3(C.x0 + 0.008 + FAS.d / 2, C.top + (FAS.h0 + FAS.h1) / 2, zc).addScaledVector(new THREE.Vector3(-Math.sin(slope), Math.cos(slope), 0), 0.0048); dm.matrix.setPosition(mid); group.add(dm);
    const led = new THREE.Mesh(new THREE.SphereGeometry(0.011, 12, 8, 0, Math.PI * 2, 0, Math.PI / 2), glow(COL.sky, 1.2)); led.position.set(C.x0 + 0.04, C.top, zc + 0.138); group.add(led);
    // lid: a frame in the bin's colour holding smoked glass, hinged at the hopper's outer edge
    const lid = new THREE.Group(); lid.position.set(H.x1 + 0.03, C.top + 0.018, zc); group.add(lid);
    const lw = H.x1 - H.x0 + 0.05, lh = 2 * H.half + 0.05;
    const fr = new THREE.Mesh(norm(plate(-lw - 0.012, -lh / 2, -0.012, lh / 2, 0.03, -0.006, 0.014, [{ x0: -lw + 0.012, x1: -0.036, z0: -lh / 2 + 0.024, z1: lh / 2 - 0.024, r: 0.018 }], 0.004)), M_.bin[bin]); fr.castShadow = true;
    const pane = new THREE.Mesh(rbox(lw - 0.04, 0.005, lh - 0.04, 0.002), M.lidGlass); pane.position.set(-lw / 2 - 0.012, 0.001, 0);
    const knob = new THREE.Mesh(rbox(0.016, 0.012, 0.07, 0.005), M.trim); knob.position.set(-lw - 0.008, 0.012, 0);
    lid.add(fr, pane, knob); lids[bin] = lid;
    slots[bin] = { bin, k, point: new THREE.Vector3((H.x0 + H.x1) / 2, C.top, zc), dir: new THREE.Vector3(0, -1, 0), capacity: CAPACITY, count: 0, bags: [], canvas: cv, ctx: g, tex, led, open: 0 };
  });
  // ---- the hoist: a mast between the middle compartments, a slewing boom with a trolley, a cable and a hook ----
  const hk = new Kit();
  hk.add(M.body, new THREE.CylinderGeometry(0.034, 0.038, MA.top - C.top, 20), MA.x, (MA.top + C.top) / 2, MA.z);
  hk.add(M.trim, new THREE.CylinderGeometry(0.044, 0.05, 0.05, 20), MA.x, C.top + 0.025, MA.z); hk.add(M.sky, cyl(0.036, 0.022, 20), MA.x, MA.top - 0.09, MA.z);
  hk.build(group);
  const slew = new THREE.Group(); slew.position.set(MA.x, MA.top, MA.z); group.add(slew); const sk = new Kit(); const by = LAYOUT.boomY - MA.top;
  sk.add(M.trim, cyl(0.058, 0.07, 22), 0, 0.035, 0); sk.add(M.blue, new THREE.TorusGeometry(0.058, 0.007, 8, 26), 0, 0.004, 0, Math.PI / 2);
  sk.add(M.body, rbox(1.34, 0.056, 0.05, 0.014), 0.40, by, 0);
  for (const s of [-1, 1]) sk.add(M.blue, new THREE.BoxGeometry(1.08, 0.012, 0.004), 0.47, by, s * 0.0262);
  sk.add(M.trim, rbox(0.03, 0.062, 0.056, 0.01), 1.07, by, 0); sk.add(M.trim, rbox(0.17, 0.092, 0.086, 0.018), -0.19, by - 0.005, 0);
  sk.add(M.steel, new THREE.BoxGeometry(1.0, 0.006, 0.03), 0.52, by - 0.031, 0);
  sk.build(slew);
  const trolley = new THREE.Group(); slew.add(trolley); const tk = new Kit();
  tk.add(M.trim, rbox(0.085, 0.032, 0.068, 0.008), 0, by - 0.05, 0); for (const x of [-0.028, 0.028]) for (const z of [-0.03, 0.03]) tk.add(M.steel, cyl(0.009, 0.006, 10), x, by - 0.034, z, Math.PI / 2);
  tk.add(M.steel, cyl(0.012, 0.012, 12), 0, by - 0.072, 0, Math.PI / 2); tk.build(trolley);
  const cable = new THREE.Mesh(new THREE.CylinderGeometry(0.0032, 0.0032, 1, 6).translate(0, -0.5, 0), M.cable); cable.castShadow = true; group.add(cable);
  // hook: blue block, a steel shank and a J; its inner bottom (where a loop hangs) is the hook point, the group's origin
  const hook = new THREE.Group(); group.add(hook); const jk = new Kit(); const R = 0.017, tb = 0.0045, cy = R - tb - 0.0042;
  jk.add(M.blue, rbox(0.044, 0.046, 0.034, 0.01), 0, 0.075, 0); jk.add(M.steel, cyl(0.007, 0.012, 10), 0, 0.105, 0); jk.build(hook);
  const jaw = new THREE.Group(); jaw.position.set(0, 0.052, 0); hook.add(jaw); const jj = new Kit();
  jj.add(M.steel, cyl(0.0045, 0.052 - cy, 8), -R, -(0.052 - cy) / 2, 0); jj.add(M.steel, new THREE.TorusGeometry(R, tb, 6, 16, Math.PI * 1.3).rotateZ(Math.PI), 0, cy - 0.052, 0);
  jj.add(M.steel, new THREE.SphereGeometry(0.0055, 8, 6), R * Math.cos(Math.PI * 0.3), cy - 0.052 + R * Math.sin(Math.PI * 0.3), 0); jj.build(jaw);
  const hoist = { slew, trolley, cable, hook, jaw, th: LAYOUT.home.th, rho: LAYOUT.home.rho, y: LAYOUT.home.y, tip: 0,
    // put the hook point at (th, rho, y): the boom turns to th, the trolley runs out to rho, the cable pays out to y
    set(th, rho, y, tip = 0) { this.th = th; this.rho = rho; this.y = y; this.tip = tip; slew.rotation.y = th; trolley.position.x = rho;
      const x = MA.x + rho * Math.cos(th), z = MA.z - rho * Math.sin(th); hook.position.set(x, y, z); jaw.rotation.z = -tip * 1.05;
      const top = LAYOUT.boomY - 0.085, bot = y + 0.098; cable.position.set(x, top, z); cable.scale.y = Math.max(0.001, top - bot); },
    point() { return new THREE.Vector3(MA.x + this.rho * Math.cos(this.th), this.y, MA.z - this.rho * Math.sin(this.th)); },
  };
  hoist.set(LAYOUT.home.th, LAYOUT.home.rho, LAYOUT.home.y);
  const st = {
    group, slots, lids, hoist,
    setLid(bin, a) { const s = slots[bin]; if (Math.abs(s.open - a) < 1e-4) return; s.open = a; lids[bin].rotation.z = -ease(clamp(a, 0, 1)) * 1.78; },
    setCount(bin, n) { const s = slots[bin]; s.count = n; drawDisplay(s); },
    // where a bag stored in a compartment lies: two cells along x, two layers; past the fourth, on top of the pile
    cell(bin, n) { const s = slots[bin], zc = compZ(s.k); const layer = n >= 4 ? 1 : Math.floor(n / 2); return { x: [1.33, 0.99][n % 2] + (n >= 4 ? (n % 2 ? 0.03 : -0.03) : 0), y: C.floor + layer * 0.3 + (n >= 4 ? 0.02 : 0), z: zc + (n >= 4 ? 0.05 * ((n % 3) - 1) : 0), layer }; },
  };
  for (const b of COMPARTMENTS) drawDisplay(slots[b]);
  return st;
}
function drawDisplay(s) {
  const g = s.ctx, n = s.count; g.fillStyle = '#0f1316'; g.fillRect(0, 0, 256, 104);
  g.fillStyle = CSS(BIN_COL[s.bin]); rr2(g, 8, 10, 84, 84, 14); g.fill(); binIcon(g, s.bin, 50, 52, 2.6);
  const on = '#e6f3ff', off = '#1f2a33'; const v = Math.min(99, n); digit(g, v >= 10 ? Math.floor(v / 10) : null, 112, 14, 3.9, on, off); digit(g, v % 10, 160, 14, 3.9, on, off);
  for (let i = 0; i < CAPACITY; i++) { g.fillStyle = i < n ? (n >= CAPACITY ? '#ff6a4d' : '#7fe0a0') : '#24313a'; rr2(g, 214, 14 + i * 20, 30, 13, 4); g.fill(); }
  s.tex.needsUpdate = true;
  const col = n >= CAPACITY ? 0xff4a2a : n >= CAPACITY - 1 ? 0xffb020 : n > 0 ? 0x3be27a : COL.sky; s.led.material.emissive.setHex(col);
}

// ---------- markings painted on the ground ----------
// Everything flat on the ground here is paint: a fine grid of points laid on the ground as it is drawn (groundAt), a
// couple of millimetres up, so it follows any slope or edge and wheels roll over it. It was a level slab, which on a slope
// stood out of the ground at one end and was driven through at the other.
const PAINT_UP = 0.002; // m
class Paint {
  // toW: a point (x, z) of the marking to the world; toL: the world to the group the mesh is put in; at: ground height
  constructor(toW, toL, at) { this.toW = toW; this.toL = toL; this.at = at; this.list = []; }
  // a grid over x0..x1, z0..z1 with the picture upright for someone standing at the -z end and looking along +z
  sheet(x0, z0, x1, z1, mat, step = 0.04) {
    const nx = Math.max(1, Math.round((x1 - x0) / step)), nz = Math.max(1, Math.round((z1 - z0) / step)), P = [], uv = [], ix = [];
    for (let j = 0; j <= nz; j++) for (let i = 0; i <= nx; i++) { P.push([x0 + (x1 - x0) * i / nx, z0 + (z1 - z0) * j / nz]); uv.push(1 - i / nx, j / nz); }
    for (let j = 0; j < nz; j++) for (let i = 0; i < nx; i++) { const a = j * (nx + 1) + i, b = a + nx + 1; ix.push(a, b, a + 1, b, b + 1, a + 1); }
    return this.mesh(P, uv, ix, mat);
  }
  // a line of width w from a to b
  lines(L, w, mat, step = 0.04) {
    const P = [], uv = [], ix = [];
    for (const [ax, az, bx, bz] of L) { const len = Math.hypot(bx - ax, bz - az), n = Math.max(1, Math.round(len / step)), sx = -(bz - az) / len * w / 2, sz = (bx - ax) / len * w / 2, o = P.length;
      for (let k = 0; k <= n; k++) { const x = ax + (bx - ax) * k / n, z = az + (bz - az) * k / n; P.push([x + sx, z + sz], [x - sx, z - sz]); uv.push(0, k / n, 1, k / n); }
      for (let k = 0; k < n; k++) { const a = o + k * 2; ix.push(a, a + 2, a + 1, a + 2, a + 3, a + 1); } }
    return this.mesh(P, uv, ix, mat);
  }
  mesh(P, uv, ix, mat) {
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(P.length * 3), 3)); g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2)); g.setIndex(ix);
    const m = new THREE.Mesh(g, mat); m.receiveShadow = true; const e = { g, W: P.map(p => this.toW(p[0], p[1])), H: new Float32Array(P.length).fill(NaN) }; this.list.push(e); this.lay(e); return m;
  }
  lay(e) { const a = e.g.attributes.position; e.W.forEach((w, i) => { const h = this.at(w.x, w.z); e.H[i] = h; const l = this.toL(w.x, h + PAINT_UP, w.z); a.setXYZ(i, l.x, l.y, l.z); }); a.needsUpdate = true; e.g.computeVertexNormals(); e.g.computeBoundingSphere(); }
  // the ground can still get finer after the start: a few points are read again now and then
  check() { for (const e of this.list) { const n = e.W.length, d = Math.max(1, Math.floor(n / 9)); for (let i = 0; i < n; i += d) if (Math.abs(this.at(e.W[i].x, e.W[i].z) - e.H[i]) > 0.002) { this.lay(e); break; } } }
}
const PX = 640; // picture points a metre
function paintMat(c, rough = 0.85) { const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8;
  return new THREE.MeshStandardMaterial({ map: t, transparent: true, roughness: rough, metalness: 0, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -8 }); }
// the same words at both ends, each upright for someone standing at that end
function bothEnds(g, w, h, fn) { g.save(); fn(); g.restore(); g.save(); g.translate(w, h); g.rotate(Math.PI); fn(); g.restore(); }
function word(g, txt, x, y, maxW, size, col) { g.fillStyle = col; g.textAlign = 'center'; g.textBaseline = 'middle'; g.font = `800 ${size}px Inter, "Segoe UI", system-ui, sans-serif`; const k = Math.min(1, maxW / g.measureText(txt).width); g.save(); g.translate(x, y); g.scale(k, 1); g.fillText(txt, 0, 0); g.restore(); }
function bolt(g, x, y, s, col) { g.fillStyle = col; g.beginPath(); [[0.12, -0.5], [-0.3, 0.08], [-0.03, 0.08], [-0.12, 0.5], [0.3, -0.1], [0.03, -0.1]].forEach(([a, b], i) => i ? g.lineTo(x + a * s, y + b * s) : g.moveTo(x + a * s, y + b * s)); g.closePath(); g.fill(); }
function chargeBay(w, d) { const W = Math.round(w * PX), H = Math.round(d * PX), [c, g] = canvas(W, H), m = 0.03 * PX;
  g.fillStyle = CSS(COL.blue); rr2(g, 2, 2, W - 4, H - 4, 0.07 * PX); g.fill(); g.strokeStyle = '#ffffff'; g.lineWidth = 0.022 * PX; rr2(g, m, m, W - 2 * m, H - 2 * m, 0.05 * PX); g.stroke();
  bothEnds(g, W, H, () => { word(g, 'CHARGING', W / 2, H - 0.15 * PX, W - 0.2 * PX, 0.19 * PX, '#ffffff'); bolt(g, W / 2, H - 0.39 * PX, 0.24 * PX, '#ffffff'); });
  for (const s of [-1, 1]) { g.fillStyle = CSS(COL.trim); rr2(g, W / 2 + s * 0.09 * PX - 0.028 * PX, H / 2 - 0.165 * PX, 0.056 * PX, 0.33 * PX, 0.012 * PX); g.fill(); g.fillStyle = '#c8874a'; rr2(g, W / 2 + s * 0.09 * PX - 0.017 * PX, H / 2 - 0.15 * PX, 0.034 * PX, 0.3 * PX, 0.006 * PX); g.fill(); } // the contacts, let in flush
  return c; }
function largeItems(w, d) { const W = Math.round(w * PX), H = Math.round(d * PX), [c, g] = canvas(W, H), A = '#e0a526', K = '#1f2124', b = 0.26 * PX, e = 0.05 * PX;
  g.fillStyle = 'rgba(224,165,38,0.22)'; g.fillRect(0, 0, W, H); g.fillStyle = A; g.fillRect(0, 0, e, H); g.fillRect(W - e, 0, e, H);
  bothEnds(g, W, H, () => { g.fillStyle = A; g.fillRect(0, H - b, W, b); word(g, 'LARGE ITEMS', W / 2, H - b / 2 + 0.008 * PX, W - 0.2 * PX, 0.18 * PX, K); });
  // a carton with an arrow down to it
  const x = W / 2, y = H / 2 + 0.06 * PX, k = 0.23 * PX; g.fillStyle = A; g.strokeStyle = K; g.lineWidth = 0.022 * PX; g.lineJoin = 'round'; g.beginPath(); g.rect(x - k, y - k * 0.55, 2 * k, k * 1.75); g.fill(); g.stroke();
  g.beginPath(); g.moveTo(x - k, y - k * 0.05); g.lineTo(x + k, y - k * 0.05); g.moveTo(x, y - k * 0.55); g.lineTo(x, y + k * 0.4); g.stroke();
  g.fillStyle = K; g.beginPath(); const t = y - k * 0.75; g.moveTo(x, t); g.lineTo(x - 0.1 * PX, t - 0.11 * PX); g.lineTo(x - 0.04 * PX, t - 0.11 * PX); g.lineTo(x - 0.04 * PX, t - 0.24 * PX); g.lineTo(x + 0.04 * PX, t - 0.24 * PX); g.lineTo(x + 0.04 * PX, t - 0.11 * PX); g.lineTo(x + 0.1 * PX, t - 0.11 * PX); g.closePath(); g.fill();
  return c; }
export const DROP_SIZE = 1.6;
const SHOE_DOWN = -0.001, SHOE_UP = 0.104; // the contacts' height over the ground, down and up

// ---------- the charging bay and post ----------
// opts.paint: a Paint in the station's own frame
export function makeCharger(opts) {
  const M = mats(); const group = new THREE.Group(); group.name = 'charger'; const kit = new Kit(); const P = opts.post || LAYOUT.post, D = LAYOUT.pad;
  const w = D.x1 - D.x0, d = D.z1 - D.z0;
  // the bay is painted on the ground: blue, with its name at both ends
  group.add(opts.paint.sheet(D.x0, D.z0, D.x1, D.z1, paintMat(chargeBay(w, d))));
  // the post: plinth, rounded body, a dark front panel with a light ring and a battery bar, a blue cap, a door
  kit.add(M.trim, rbox(0.3, 0.06, 0.26, 0.016), P.x, 0.03, P.z); kit.add(M.trim, rbox(0.28, 0.25, 0.24, 0.02), P.x, -0.1, P.z);
  kit.add(M.body, rbox(0.22, 0.98, 0.18, 0.04, 3), P.x, 0.55, P.z); kit.add(M.blue, rbox(0.236, 0.03, 0.196, 0.012), P.x, 1.045, P.z);
  kit.add(M.screen, rbox(0.012, 0.6, 0.13, 0.005), P.x - 0.11, 0.62, P.z);
  kit.add(M.dark, new THREE.BoxGeometry(0.004, 0.62, 0.003), P.x + 0.111, 0.5, P.z - 0.06); kit.add(M.dark, new THREE.BoxGeometry(0.004, 0.62, 0.003), P.x + 0.111, 0.5, P.z + 0.06);
  kit.add(M.dark, new THREE.BoxGeometry(0.004, 0.003, 0.12), P.x + 0.111, 0.81, P.z); kit.add(M.dark, new THREE.BoxGeometry(0.004, 0.003, 0.12), P.x + 0.111, 0.19, P.z);
  for (let r = 0; r < 4; r++) kit.add(M.dark, rbox(0.006, 0.008, 0.1, 0.003), P.x + 0.112, 0.3 + r * 0.02, P.z);
  // the cable's cover from the post to the bay lies on the ground too
  group.add(opts.paint.lines([[P.x - 0.13, P.z - 0.05, D.x1, D.z1 - 0.12]], 0.05, new THREE.MeshStandardMaterial({ color: COL.trim, roughness: 0.8, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -8 })));
  kit.build(group);
  const mark = new THREE.MeshBasicMaterial({ map: markTexture(), transparent: true, toneMapped: false });
  const pm2 = new THREE.Mesh(new THREE.PlaneGeometry(0.11, 0.11), mark); pm2.position.set(P.x, 0.9, P.z - 0.091); pm2.rotation.y = Math.PI; group.add(pm2);
  // things that light up or move
  const ringMat = glow(COL.sky, 1.1), padMat = glow(COL.sky, 0.6), barOn = glow(0x3be27a, 1.5), barOff = new THREE.MeshStandardMaterial({ color: 0x1c2328, roughness: 0.4 });
  const ring = new THREE.Mesh(new THREE.TorusGeometry(0.036, 0.006, 8, 28), ringMat); ring.position.set(P.x - 0.117, 0.82, P.z); ring.rotation.y = Math.PI / 2; group.add(ring);
  const ringDot = new THREE.Mesh(new THREE.CircleGeometry(0.02, 20), ringMat); ringDot.position.set(P.x - 0.117, 0.82, P.z); ringDot.rotation.y = -Math.PI / 2; group.add(ringDot);
  const bars = []; for (let i = 0; i < 10; i++) { const m = new THREE.Mesh(rbox(0.004, 0.018, 0.06, 0.002), barOff); m.position.set(P.x - 0.117, 0.4 + i * 0.026, P.z); group.add(m); bars.push(m); }
  // a thin light round the bay, light blue, green while charging
  padMat.polygonOffset = true; padMat.polygonOffsetFactor = -6; padMat.polygonOffsetUnits = -12; const q = 0.012;
  const edgeMesh = opts.paint.lines([[D.x0 + q, D.z0, D.x0 + q, D.z1], [D.x1 - q, D.z0, D.x1 - q, D.z1], [D.x0, D.z0 + q, D.x1, D.z0 + q], [D.x0, D.z1 - q, D.x1, D.z1 - q]], 0.024, padMat); group.add(edgeMesh);
  // two contacts let into the ground between the wheel tracks, level with it; they rise to the robot's belly to charge
  const at = opts.paint.at, tw = opts.paint.toW, H0 = (x, z) => { const p = tw(x, z); return at(p.x, p.z); }, y0 = H0(0, 0), l0 = opts.paint.toL(tw(0, 0).x, y0, tw(0, 0).z).y;
  const lift = new THREE.Group(); lift.position.y = l0; lift.rotation.set(-Math.atan((H0(0, 0.3) - H0(0, -0.3)) / 0.6), 0, Math.atan((H0(0.3, 0) - H0(-0.3, 0)) / 0.6)); group.add(lift);
  const shoes = []; for (const s of [-1, 1]) { const m = new THREE.Mesh(rbox(0.034, 0.012, 0.3, 0.004), M.copper), leg = new THREE.Mesh(new THREE.BoxGeometry(0.026, 0.11, 0.28), M.trim); leg.position.y = -0.058; m.add(leg); m.position.set(s * 0.09, SHOE_DOWN, 0); m.castShadow = leg.castShadow = true; lift.add(m); shoes.push(m); }
  const state = { on: null, lit: -1, lift: 0, t: null };
  return { group, contactPoint: new THREE.Vector3(0, 0.035, 0), edgeMesh, post: P,
    // charging: the ring breathes green, the bar shows the battery, the shoes rise to the robot; idle: steady light blue
    show(on, soc, t) {
      const dt = state.t === null ? 0 : clamp(t - state.t, 0, 1); state.t = t; state.lift = clamp(state.lift + (on ? 1 : -1) * dt / 0.8, 0, 1);
      for (const m of shoes) m.position.y = SHOE_DOWN + ease(state.lift) * (SHOE_UP - SHOE_DOWN);
      if (on) { const k = 0.5 + 0.5 * Math.sin(t * 2.2); ringMat.emissive.setHex(0x3be27a); ringMat.emissiveIntensity = 0.5 + 1.3 * k; padMat.emissive.setHex(0x3be27a); padMat.emissiveIntensity = 0.3 + 0.7 * k; }
      else if (state.on !== false) { ringMat.emissive.setHex(COL.sky); ringMat.emissiveIntensity = 1.1; padMat.emissive.setHex(COL.sky); padMat.emissiveIntensity = 0.55; }
      const n = on ? Math.max(1, Math.ceil(clamp(soc, 0, 1) * 10)) : 0; const blink = on && soc < 0.995 && (t % 1.2) < 0.6; const lit = n * 2 + (blink ? 1 : 0);
      if (lit !== state.lit) { state.lit = lit; bars.forEach((m, i) => { m.material = i < n - (blink ? 1 : 0) ? barOn : barOff; }); }
      state.on = on;
    } };
}

// ---------- placing the station at the dock ----------
// the station stands on the robot's arm side of the pad. Of eight ways to face, take the one where the cabinet and
// post stand on ground that can take them (not road, kerb, building or water), clear of things and walls, away from
// the route (the robot must still pass) and from the drop zone.
function chooseHeading(o) {
  const { dock, surfaceAt, heightAt, route = [], obstacles = [], segments = [], dropZone } = o;
  const BAD = new Set(['road', 'gutter', 'curb', 'building', 'wall', 'crossing']);
  const near = obstacles.filter(ob => !ob.dyn && Math.hypot(ob.x - dock.x, ob.z - dock.z) < 3.5);
  const segs = segments.filter(s => Math.min(Math.hypot(s[0] - dock.x, s[1] - dock.z), Math.hypot(s[2] - dock.x, s[3] - dock.z)) < 3.5 + Math.hypot(s[2] - s[0], s[3] - s[1]));
  const routeNear = route.filter(p => Math.hypot(p[0] - dock.x, p[1] - dock.z) < 4.5);
  const pts = []; for (let x = C.x0; x <= C.x1 + 1e-6; x += 0.12) for (let z = C.z0; z <= C.z1 + 1e-6; z += 0.12) pts.push([x, z]);
  for (const [dx, dz] of [[0, 0], [-0.12, -0.1], [0.12, -0.1], [-0.12, 0.1], [0.12, 0.1]]) pts.push([LAYOUT.post.x + dx, LAYOUT.post.z + dz]);
  const segD = (x, z, s) => { const dx = s[2] - s[0], dz = s[3] - s[1]; const t = clamp(((x - s[0]) * dx + (z - s[1]) * dz) / (dx * dx + dz * dz || 1), 0, 1); return Math.hypot(x - s[0] - dx * t, z - s[1] - dz * t); };
  let best = null;
  for (let k = 0; k < 8; k++) {
    const h = dock.heading + k * Math.PI / 4, c = Math.cos(h), s = Math.sin(h);
    const toW = (x, z) => [dock.x + x * c + z * s, dock.z - x * s + z * c], toL = (wx, wz) => { const dx = wx - dock.x, dz = wz - dock.z; return [dx * c - dz * s, dx * s + dz * c]; };
    let sc = k % 2 ? 0.8 : 0;
    for (const [x, z] of pts) { const [wx, wz] = toW(x, z); const S = surfaceAt(wx, wz);
      if (!S || BAD.has(S.kind) || S.water || S.parking || S.outside || S.step) sc += 1;
      const hh = heightAt(wx, wz); if (!(Math.abs(hh - dock.h) < 0.12)) sc += 0.5;
      if (near.some(ob => Math.hypot(ob.x - wx, ob.z - wz) < ob.r + 0.06)) sc += 1;
      if (segs.some(g => segD(wx, wz, g) < 0.08)) sc += 1; }
    for (const p of routeNear) { const [lx, lz] = toL(p[0], p[1]); const dx = Math.max(C.x0 - lx, 0, lx - C.x1), dz = Math.max(C.z0 - lz, 0, lz - (LAYOUT.post.z + 0.15)); if (Math.hypot(dx, dz) < 0.9) sc += 3; }
    if (dropZone) { const [lx, lz] = toL(dropZone.x, dropZone.z); const dx = Math.max(C.x0 - lx, 0, lx - C.x1), dz = Math.max(C.z0 - lz, 0, lz - (LAYOUT.post.z + 0.15)); if (Math.hypot(dx, dz) < 1.3) sc += 8; }
    for (let x = LAYOUT.pad.x0 + 0.1; x < LAYOUT.pad.x1; x += 0.3) for (let z = LAYOUT.pad.z0 + 0.1; z < LAYOUT.pad.z1; z += 0.3) { const [wx, wz] = toW(x, z); const S = surfaceAt(wx, wz); if (!S || !S.drivable) sc += 0.15; }
    if (!best || sc < best.sc - 1e-9) best = { sc, h, k };
  }
  return best;
}

// the whole collection point: charging bay and post, station, the marking for large items, and the bag change. World files call this in place of
// the old flat pad and add `obstacles` to their own list.
export function buildDockSite(o) {
  const best = chooseHeading(o); const dock = o.dock;
  const pose = { x: dock.x, z: dock.z, h: dock.h, heading: wrap(best.h) };
  return new DockSite(pose, best, o);
}
const dockHeading = (o) => o.dock.heading; // the drop zone lies straight ahead of the dock, along the pavement
class DockSite {
  constructor(park, choice, o) {
    this.parkPose = park; this.choice = choice; this.group = new THREE.Group(); this.group.name = 'collection point';
    this.group.position.set(park.x, park.h, park.z); this.group.rotation.y = park.heading;
    // the markings: the charging bay in the station's frame, and the place for large items in its own
    const at = o.groundAt || o.heightAt, turn = (p, h) => { const c = Math.cos(h), s = Math.sin(h); return (x, z) => ({ x: p.x + x * c + z * s, z: p.z - x * s + z * c }); };
    const pc = Math.cos(park.heading), ps = Math.sin(park.heading), toL = (x, y, z) => { const dx = x - park.x, dz = z - park.z; return { x: dx * pc - dz * ps, y: y - park.h, z: dx * ps + dz * pc }; };
    this.paints = [new Paint(turn(park, park.heading), toL, at)];
    this.charger = makeCharger({ paint: this.paints[0] }); this.station = makeCollectionStation(); this.group.add(this.charger.group, this.station.group);
    if (o.dropZone) { const P = new Paint(turn(o.dropZone, dockHeading(o)), toL, at), h = DROP_SIZE / 2; this.paints.push(P); const m = P.sheet(-h, -h, h, h, paintMat(largeItems(DROP_SIZE, DROP_SIZE))); m.name = 'large items'; this.group.add(m); }
    this.liners = new Map(); this.job = null; this.records = []; this.sim = null;
    // obstacles for the robot's planner and lidar: the cabinet as two rows of circles, and the post
    const c = Math.cos(park.heading), s = Math.sin(park.heading); const W = (x, z) => ({ x: park.x + x * c + z * s, z: park.z - x * s + z * c });
    this.obstacles = [];
    for (const x of [1.04, 1.28]) for (const z of [-0.62, -0.31, 0, 0.31, 0.62]) this.obstacles.push({ ...W(x, z), r: 0.3, h: 0.75, kind: 'collection station' });
    this.obstacles.push({ ...W(LAYOUT.post.x, LAYOUT.post.z), r: 0.16, h: 1.05, kind: 'charging post' });
    // lights and displays follow the simulator's clock: updated as the pad's light strip is drawn
    this.charger.edgeMesh.frustumCulled = false; this.charger.edgeMesh.onBeforeRender = () => this.frame();
  }
  get sim_() { return this.sim || globalThis.__lb || null; }
  frame() { const S = this.sim_; if (!S || !S.robot || S.t === this._t) return; this._t = S.t; const r = S.robot, P = this.parkPose; const now = performance.now(); if (!(now - this._laid < 2000)) { this._laid = now; for (const p of this.paints) p.check(); }
    if (r.binGroup) for (const b of COMPARTMENTS) if (!(this.job && !this.job.done && this.job.bin === b)) this.liner(r, b); // a liner in every robot bin, from the start
    // a bag change left part way (Stop, manual driving, a new mission): put things back as they were
    const j = this.job; if (j && !j.done && S.auto && (S.auto.state !== 'service' || S.auto.serviceQueue?.[0] !== j.bin)) { j.abort(); this.job = null; }
    this.charger.show(!!S.charging && Math.hypot(r.x - P.x, r.z - P.z) < 0.6, r.soc, S.t); }
  attach(sim) { this.sim = sim; }
  // a point in the station frame to the world
  toWorld(v) { this.group.updateMatrixWorld(true); return this.group.localToWorld(v.clone()); }
  parked(robot) { const P = this.parkPose; return Math.hypot(robot.x - P.x, robot.z - P.z) < 0.06 && Math.abs(wrap(P.heading - robot.heading)) < 0.05; }
  // drive onto the pad's marks and turn to face along it (once per state of the autonomy); true when parked
  parkOn(auto, dt) {
    const r = auto.robot, P = this.parkPose, S = auto.sim; this.attach(S); const key = auto.stateT;
    if (this.parkKey === key) return true;
    if (!this.parkFrom || this.parkFrom.key !== key) this.parkFrom = { key, t: S.t };
    const d = Math.hypot(P.x - r.x, P.z - r.z), e = wrap(P.heading - r.heading); auto.lastWhy = 'parking in the charging bay';
    if (S.t - this.parkFrom.t > 30) { this.parkKey = key; S.log?.('Could not park exactly in the charging bay: working from here.'); return true; }
    if (d > 0.025) { auto.creep(P); return false; }
    if (Math.abs(e) > 0.015) { r.vCmd = 0; r.wCmd = Math.sign(e) * clamp(Math.abs(e) * 2.5, 0.06, 0.6); return false; }
    r.vCmd = 0; r.wCmd = 0; if (Math.abs(r.v) > 0.006 || Math.abs(r.w) > 0.01) return false;
    this.parkKey = key; return true;
  }
  // the open liner drawn in a robot bin (made the first time it is needed)
  binGeom(robot, bin) {
    const T = RB.BIN_TUB?.[bin]; const B = T && T.x0 !== undefined ? T : RB.BIN_BOX[bin]; const top = RB.BIN_TOP ?? 0.65;
    const floor = T?.y0 ?? RB.BIN_FLOOR ?? (top - (RB.BIN_DEPTH ?? 0.33));
    return { cx: (B.x0 + B.x1) / 2, cz: (B.z0 + B.z1) / 2, W: (B.x1 - B.x0) / 2 - 0.004, D: (B.z1 - B.z0) / 2 - 0.004, floor, depth: top - floor };
  }
  liner(robot, bin) {
    let L = this.liners.get(bin); if (L && L.group.parent === robot.binGroup) return L;
    const g = this.binGeom(robot, bin); L = new Bag(bin, g, g.depth); L.group.position.set(g.cx, g.floor, g.cz); robot.binGroup.add(L.group); this.liners.set(bin, L); return L;
  }
  // called by the autonomy every step of a bag change, with its own timer for this bin
  emptying(sim, bin, T) {
    this.attach(sim);
    // a new job when the bin changes or the timer starts again; a finished job stays put until then (the autonomy's
    // own end check can come a step after the job's, as the timer crosses the total in floating point)
    if (this.job && (this.job.bin !== bin || T < this.job.T - 1e-6)) { if (!this.job.done) this.job.abort(); this.job = null; }
    if (this.job?.done) return this.job;
    if (!this.job) { for (const b of COMPARTMENTS) this.liner(sim.robot, b); this.job = new Emptying(this, sim, bin); }
    this.job.update(T); return this.job;
  }
  logBag(bag) { this.records.push(bag); const s = this.station.slots[bag.bin]; if (s && s.bags.length) s.bags[s.bags.length - 1].info = bag; }
  slotWorld(bin) { return this.toWorld(this.station.slots[bin].point); }
}

// ---------- one bag change, as a function of the autonomy's timer for this bin ----------
// seal (robot): the liner's mouth is drawn up and closed, twisted and tied with a loop handle; near the end the
// hoist swings over the robot. dispense: the hook goes down beside the loop, takes it, lifts the bag out, swings
// over the bin's compartment, whose lid opens; the bag is lowered into the hopper and let go; the lid closes.
// new bag (robot): the hoist goes home and a fresh liner unfolds from the bottom of the robot's compartment.
class Emptying {
  constructor(site, sim, bin) {
    this.site = site; this.sim = sim; this.bin = bin; this.r = sim.robot; this.T = -1; this.done = false; this.ev = {};
    const r = this.r, B = r.bins[bin]; this.items = B.items.slice(); this.fill = clamp(B.vol / (r.capL?.[bin] || 1), 0, 1);
    this.bag = site.liner(r, bin); site.liners.delete(bin); this.bag.setFill(this.fill); this.geom = site.binGeom(r, bin);
    this.pend = { phi: 0, psi: 0, vphi: 0, vpsi: 0, hist: [] };
  }
  get A() { return RB.ASSUME; }
  // hang point of the sealed bag in the robot's bin, in the station frame (robot as it stands now)
  hangPoint() { const r = this.r, st = this.site.station; r.pose(); r.rig.root.updateMatrixWorld(true); st.group.updateMatrixWorld(true);
    const g = this.geom; const w = r.binGroup.localToWorld(new THREE.Vector3(g.cx, g.floor + this.bag.hp, g.cz)); return st.group.worldToLocal(w); }
  keys() {
    const A = this.A, S = A.seal, D = A.dispense, N = A.newBag, hop = this.site.station.slots[this.bin].point, hang = this.hang, hp = this.bag.hp, L = LAYOUT;
    const P = (p, y, dx = 0) => { const ex = p.x + dx - MA.x, ez = p.z - MA.z; return { th: Math.atan2(-ez, ex), rho: Math.hypot(ex, ez), y }; };
    const home = { ...L.home }, carry = Math.max(L.carry, C.top + 0.12 + hp, hang.y + 0.08), drop = C.top - 0.12 + hp;
    return [[0, home], [S - 3.4, home], [S - 0.5, P(hang, carry, -0.036)], [S, P(hang, carry, -0.036)],
      [S + 0.13 * D, P(hang, hang.y - 0.034, -0.036)], [S + 0.19 * D, P(hang, hang.y - 0.034)], [S + 0.23 * D, P(hang, hang.y)],
      [S + 0.40 * D, P(hang, carry)], [S + 0.61 * D, P(hop, carry)], [S + 0.73 * D, P(hop, drop)], [S + 0.78 * D, P(hop, drop)],
      [S + 0.88 * D, P(hop, carry)], [S + D, P(hop, carry)], [S + D + 0.22 * N, home], [S + D + N, home]];
  }
  pose(T) { const K = this.kf; let i = 1; while (i < K.length - 1 && K[i][0] <= T) i++; const [t0, a] = K[i - 1], [t1, b] = K[i]; const f = ease(clamp((T - t0) / (t1 - t0 || 1), 0, 1));
    return { th: a.th + wrap(b.th - a.th) * f, rho: a.rho + (b.rho - a.rho) * f, y: a.y + (b.y - a.y) * f }; }
  update(T) {
    const A = this.A, S = A.seal, D = A.dispense, N = A.newBag, total = S + D + N, st = this.site.station, bag = this.bag, bin = this.bin, r = this.r;
    const dt = this.T < 0 ? 0 : Math.max(0, T - this.T); this.T = T;
    if (!this.kf) { this.hang = this.hangPoint(); this.kf = this.keys(); }
    // ---- the robot seals the bag ----
    const u = clamp(T / S, 0, 1);
    if (!this.ev.caught) bag.set({ open: 1, seal: sstep(0.04, 0.62, u), twist: sstep(0.6, 0.9, u), tie: sstep(0.66, 0.76, u), hang: 0 });
    if (!this.ev.hidden && bag.p.seal > 0.55) { this.ev.hidden = true; for (const it of this.items) if (it.mesh) it.mesh.visible = false; if (r.binLevel?.[bin]) r.binLevel[bin].visible = false; }
    // ---- the hoist ----
    const ps = this.pose(T); const tip = sstep(S + 0.74 * D, S + 0.765 * D, T) * (1 - sstep(S + 0.8 * D, S + 0.87 * D, T));
    st.hoist.set(ps.th, ps.rho, ps.y, tip);
    st.setLid(bin, sstep(S + 0.44 * D, S + 0.57 * D, T) * (1 - sstep(S + 0.87 * D, S + 0.99 * D, T)));
    if (!this.ev.caught && T >= S + 0.23 * D) this.catch();
    if (this.ev.caught && !this.ev.released) {
      const p = st.hoist.point(); this.swing(p, dt); bag.set({ hang: sstep(S + 0.23 * D, S + 0.33 * D, T) });
      if (T >= S + 0.755 * D) this.release();
    }
    if (this.ev.released && !this.ev.landed) this.fall(T);
    // ---- the robot puts in a new liner ----
    const w = clamp((T - S - D) / N, 0, 1);
    if (T >= S + D + 0.06 * N && !this.fresh) { const g = this.geom; this.fresh = new Bag(bin, g, g.depth); this.fresh.group.position.set(g.cx, g.floor, g.cz); r.binGroup.add(this.fresh.group); }
    if (this.fresh) this.fresh.set({ open: sstep(0.1, 0.72, w), seal: 0, twist: 0, tie: 0, fade: sstep(0.06, 0.12, w) });
    if (T >= total - 1e-9) this.finish();
  }
  // the hook takes the loop: from now the bag hangs from the hook, in the station's frame
  catch() {
    this.ev.caught = true; const st = this.site.station, bag = this.bag; const pv = new THREE.Object3D(); pv.position.copy(st.hoist.point()); st.group.add(pv); st.group.updateMatrixWorld(true);
    this.r.pose(); this.r.rig.root.updateMatrixWorld(true); bag.set({ open: 1, seal: 1, twist: 1, tie: 1 });
    pv.attach(bag.group); bag.group.position.set(0, -bag.hp, 0); this.pivot = pv; this.pend.hist = [];
  }
  // the bag swings a little under the hook as it starts and stops (a damped pendulum from the hook's acceleration)
  swing(p, dt) {
    const P = this.pend, pv = this.pivot; pv.position.copy(p); if (dt <= 0) return; P.hist.push(p.clone()); if (P.hist.length > 3) P.hist.shift();
    let ax = 0, az = 0; if (P.hist.length === 3) { const [a, b, c] = P.hist; ax = (c.x - 2 * b.x + a.x) / (dt * dt); az = (c.z - 2 * b.z + a.z) / (dt * dt); ax = clamp(ax, -6, 6); az = clamp(az, -6, 6); }
    const L = this.bag.hp * 0.75, g = 9.81, k = 3.0;
    P.vphi += (-(g / L) * Math.sin(P.phi) - (ax / L) * Math.cos(P.phi) - k * P.vphi) * dt; P.phi = clamp(P.phi + P.vphi * dt, -0.3, 0.3);
    P.vpsi += (-(g / L) * Math.sin(P.psi) + (az / L) * Math.cos(P.psi) - k * P.vpsi) * dt; P.psi = clamp(P.psi + P.vpsi * dt, -0.3, 0.3);
    pv.rotation.set(P.psi, 0, P.phi);
  }
  // the hook tips, the loop slides off and the bag drops into the compartment
  release() {
    this.ev.released = true; const st = this.site.station, slot = st.slots[this.bin], bag = this.bag; st.group.updateMatrixWorld(true); st.group.attach(bag.group); this.pivot.removeFromParent();
    bag.set({ slack: 1 }); const Ht = bag.top + 0.06; bag.set({ slack: 0 });
    const n = slot.bags.length; const cell = st.cell(this.bin, n); const k = Math.min(1, 0.34 / Ht, 0.36 / (2 * Math.max(bag.W, bag.D)), 0.27 / (2 * Math.min(bag.W, bag.D)));
    const qy = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), (bag.W > bag.D ? Math.PI / 2 : 0) + (Math.random() - 0.5) * 0.3);
    const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2 + (Math.random() - 0.5) * 0.1).multiply(qy);
    const thick = 2 * Math.min(bag.W, bag.D) * k; const pos = new THREE.Vector3(cell.x + Ht * k / 2, cell.y + thick / 2, cell.z);
    this.drop = { t0: this.T, p0: bag.group.position.clone(), q0: bag.group.quaternion.clone(), s0: bag.group.scale.x, p1: pos, q1: q, s1: k, n };
    slot.bags.push(bag);
  }
  fall(T) {
    const d = this.drop, f = clamp((T - d.t0) / 0.6, 0, 1), g = this.bag.group; const fy = f * f, fx = sstep(0, 1, f);
    g.position.set(d.p0.x + (d.p1.x - d.p0.x) * fx, d.p0.y + (d.p1.y - d.p0.y) * fy + Math.sin(Math.PI * Math.min(1, f * 1.15)) * 0.02, d.p0.z + (d.p1.z - d.p0.z) * fx);
    g.quaternion.slerpQuaternions(d.q0, d.q1, sstep(0.1, 0.85, f)); g.scale.setScalar(d.s0 + (d.s1 - d.s0) * f); this.bag.set({ seal: 1, twist: 1, tie: 1, hang: 1, slack: sstep(0, 0.9, f) });
    if (f >= 1) { this.ev.landed = true; this.site.station.setCount(this.bin, this.site.station.slots[this.bin].bags.length); }
  }
  finish() {
    if (this.done) return; this.done = true; const st = this.site.station, r = this.r;
    if (!this.ev.caught) this.catch(); if (!this.ev.released) this.release(); if (!this.ev.landed) this.fall(this.drop.t0 + 1);
    st.setLid(this.bin, 0); st.hoist.set(LAYOUT.home.th, LAYOUT.home.rho, LAYOUT.home.y, 0);
    if (!this.fresh) { const g = this.geom; this.fresh = new Bag(this.bin, g, g.depth); this.fresh.group.position.set(g.cx, g.floor, g.cz); r.binGroup.add(this.fresh.group); }
    this.fresh.set({ open: 1, fade: 1 }); this.site.liners.set(this.bin, this.fresh);
    if (r.binLevel?.[this.bin]) r.binLevel[this.bin].visible = true;
  }
  restore() { const r = this.r; for (const it of this.items) if (it.mesh) it.mesh.visible = true; if (r.binLevel?.[this.bin]) r.binLevel[this.bin].visible = true; }
  // stopped part way (the mission was stopped, manual control): put the bin back as it was and the hoist home
  abort() {
    const st = this.site.station, r = this.r;
    // the robot's bin still holds its litter (the autonomy empties it only at the end), so a bag already in the station comes back out of it
    if (this.ev.released) { const slot = st.slots[this.bin], i = slot.bags.indexOf(this.bag); if (i >= 0) slot.bags.splice(i, 1); this.bag.dispose(); st.setCount(this.bin, slot.bags.length); this.restore(); }
    else if (!this.ev.caught) { const g = this.geom; this.bag.set({ open: 1, seal: 0, twist: 0, tie: 0, hang: 0 }); this.bag.group.position.set(g.cx, g.floor, g.cz); this.site.liners.set(this.bin, this.bag); this.restore(); }
    else { this.bag.dispose(); this.pivot?.removeFromParent(); this.restore(); }
    this.fresh?.dispose(); st.setLid(this.bin, 0); st.hoist.set(LAYOUT.home.th, LAYOUT.home.rho, LAYOUT.home.y, 0); this.done = true;
  }
}
