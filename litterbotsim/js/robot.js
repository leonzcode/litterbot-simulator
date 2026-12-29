// LitterBot's physics: skid-steer drive, motors, battery, solar, suspension, arm and bins.
// Numbers marked SPEC come from LitterBot's own documents; ASSUME marks engineering guesses,
// all of them listed on screen.
import * as THREE from 'three';
import { clamp, wrapAngle } from './util.js?v=13';
import { BINS, TYPES } from './litter.js?v=13';
import { ArmPlanner, MARGIN } from './armplan.js?v=13';

export const G = 9.81;
export const SPEC = {
  lengthIn: 35, capacityGal: 70, maxTrashLb: 50, ratePerHour: 180, runtimeH: 10, uptimeH: 18, threshold: 0.80, bagsPerRoll: 12, buildCost: 12000,
};
export const ASSUME = {
  massEmpty: 40,      // kg: battery 9, motors 4.8, frame and shell 12, arm 3.6, wheels 4, electronics 2, solar 2, bins 2.6
  crr: 0.025,         // rolling resistance, knobby rubber on concrete
  muLong: 0.70,       // tyre to dry concrete
  muLat: 0.50,        // sideways scrub when skid-steering
  etaDrive: 0.75,     // battery to wheel, motor x gearbox x controller
  vMax: 1.5, vCruise: 1.0, vApproach: 0.35, // m/s
  aMax: 0.8, aBrake: 1.5, alphaMax: 1.5,     // m/s^2, rad/s^2
  tReact: 0.15,       // s, sensing + planning latency
  battWh: 960,        // 48 V x 20 Ah LiFePO4
  pBase: { compute: 25, lidar: 8, camera: 3, radar: 5, controller: 4, screen: 3 }, // W
  solarArea: 0.30, solarEff: 0.21, clearness: 0.75,
  armMass: { clevis: 0.5, upperArm: 1.4, forearm: 1.1, wrist: 0.6 }, // kg
  jointSpeed: 1.2, jointAccel: 3.0, clawTime: 0.6, // rad/s, rad/s^2, s
  etaArm: 0.6, armHold: 6, // W per joint holding
  gripMu: 0.6,
  springSag: 0.02,    // m static sag per corner
  charger: 400,       // W
  seal: 20, dispense: 10, newBag: 15, // s at the collection point
};

// The CAD body has one tub (floor at 0.296 m, inner walls x -0.241..0.156, z -0.312..0.245 under a lip that ends at
// 0.555 m) with three cells at the top whose dividers stop at 0.563 m; the simulator carries the dividers down to the
// floor (and splits the front cell for trash / review), so each bin is a full-depth compartment. Measured by rays on the CAD.
export const BIN_TOP = 0.650, BIN_FLOOR = 0.296, BIN_LIP = 0.555;
export const BIN_DEPTH = BIN_TOP - BIN_FLOOR;
// openings at the top, robot frame
export const BIN_BOX = {
  trash: { x0: -0.181, x1: -0.045, z0: 0.090, z1: 0.304 },
  review: { x0: -0.033, x1: 0.103, z0: 0.090, z1: 0.304 },
  recycling: { x0: -0.181, x1: 0.103, z0: -0.146, z1: 0.061 },
  compost: { x0: -0.176, x1: 0.105, z0: -0.302, z1: -0.168 },
};
// the same compartments below the lip, where the tub is wider
export const BIN_TUB = {
  trash: { x0: -0.241, x1: -0.045, z0: 0.090, z1: 0.245 },
  review: { x0: -0.033, x1: 0.156, z0: 0.090, z1: 0.245 },
  recycling: { x0: -0.241, x1: 0.156, z0: -0.146, z1: 0.061 },
  compost: { x0: -0.241, x1: 0.156, z0: -0.312, z1: -0.168 },
};
const area = (B) => (B.x1 - B.x0) * (B.z1 - B.z0);
const binLitres = (b) => (area(BIN_TUB[b]) * (BIN_LIP - BIN_FLOOR) + area(BIN_BOX[b]) * (BIN_TOP - BIN_LIP)) * 1000;
// litres per bin: the compartments' own volume in the CAD, or the slides' 70 gallons split in the same shares
export function binCapacityL(source) {
  const cad = Object.fromEntries(BINS.map(b => [b, binLitres(b)])); if (source === 'cad') return cad;
  const sum = BINS.reduce((s, b) => s + cad[b], 0), total = SPEC.capacityGal * 3.785; return Object.fromEntries(BINS.map(b => [b, total * cad[b] / sum]));
}
// height of the pile for a share of the bin filled (the tub first, then the narrower part under the opening)
export function pileHeight(b, share) {
  const v = Math.min(1, share) * binLitres(b) / 1000, A1 = area(BIN_TUB[b]), h1 = BIN_LIP - BIN_FLOOR;
  return v <= A1 * h1 ? BIN_FLOOR + v / A1 : Math.min(BIN_TOP, BIN_LIP + (v - A1 * h1) / area(BIN_BOX[b]));
}

export class Robot {
  constructor(rig, world) {
    this.rig = rig; this.world = world; const d = rig.dims;
    this.T = d.track; this.L = d.wheelbase; this.r = d.wheelR; this.width = d.width; this.length = d.length;
    this.x = world.start.x; this.z = world.start.z; this.heading = world.start.heading; this.y = world.start.h;
    this.v = 0; this.w = 0; this.a = 0; this.alpha = 0; this.vCmd = 0; this.wCmd = 0;
    this.pitch = 0; this.roll = 0; this.wheelAng = { LF: 0, RF: 0, LB: 0, RB: 0 }; this.susp = { LF: 0, RF: 0, LB: 0, RB: 0 };
    this.energy = ASSUME.battWh; this.capacityWh = ASSUME.battWh;
    this.odometer = 0; this.bumps = 0; this.blockedT = 0;
    this.f = {}; // last forces and powers, for the calculations panel
    this.powerAvg = 0; this.energyUsed = 0; this.solarWh = 0;
    this.capSource = 'cad'; this.capL = binCapacityL('cad');
    this.bins = Object.fromEntries(BINS.map(b => [b, { vol: 0, mass: 0, items: [], bagsLeft: SPEC.bagsPerRoll, bagsUsed: 0 }]));
    this.held = null; this.contacts = 0; this.falls = []; // items falling into a bin or back to the ground
    this.arm = new Arm(rig);
    // the ground as drawn (fineAt: Earth Drive's own road, kerb and pavement surface; the other worlds' ground is heightAt)
    this.groundAt = world.fineAt || world.heightAt;
    // where each tyre meets the ground with the suspension at rest, in the body's frame
    this.contact = {}; for (const c of Object.keys(rig.corners)) { const C = rig.corners[c]; this.contact[c] = new THREE.Vector3(C.centre.x, C.centre.y - C.radius, C.centre.z); }
    this.y = this.restOn(this.x, this.z, this.heading).y;
    this.arm.planner.groundOf = () => ({ x: this.x, z: this.z, h: this.heading, y: this.y, p: this.pitch, r: this.roll, at: (x, z) => this.groundAt(x, z) }); // the ground under the arm
    // items in the bins, the fill level in each, and the dividers carried down to the floor
    this.binGroup = new THREE.Group(); rig.body.add(this.binGroup);
    this.binLevel = {}; for (const b of BINS) { const mat = new THREE.MeshStandardMaterial({ color: { trash: 0x3b3b3b, recycling: 0x3a77c4, compost: 0x4f8a3a, review: 0xc08a2a }[b], transparent: true, opacity: 0.55 });
      const lo = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), mat), hi = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), mat); lo.visible = hi.visible = false; this.binGroup.add(lo, hi); this.binLevel[b] = { lo, hi }; }
    this.binGroup.add(dividers());
  }
  // The body's tilt: pitch > 0 lifts the front (+z), roll > 0 lifts the left side (-x); drawn as rotation.x = -pitch,
  // rotation.z = -roll (YXZ). fromBody turns a point of the body's frame into an offset from the robot's origin in its
  // heading frame (x across, z ahead, y up); toBody is the inverse.
  fromBody(bx, by, bz, out = new THREE.Vector3()) { const cp = Math.cos(this.pitch), sp = Math.sin(this.pitch), cr = Math.cos(this.roll), sr = Math.sin(this.roll);
    const x1 = bx * cr + by * sr, y1 = -bx * sr + by * cr; return out.set(x1, y1 * cp + bz * sp, -y1 * sp + bz * cp); }
  toBody(lx, ly, lz, out = new THREE.Vector3()) { const cp = Math.cos(this.pitch), sp = Math.sin(this.pitch), cr = Math.cos(this.roll), sr = Math.sin(this.roll);
    const y1 = ly * cp - lz * sp, z1 = ly * sp + lz * cp; return out.set(lx * cr - y1 * sr, lx * sr + y1 * cr, z1); }
  // world point <-> body frame
  worldToBody(x, y, z, out = new THREE.Vector3()) { const dx = x - this.x, dz = z - this.z, c = Math.cos(this.heading), s = Math.sin(this.heading); return this.toBody(dx * c - dz * s, y - this.y, dx * s + dz * c, out); }
  bodyToWorld(bx, by, bz, out = new THREE.Vector3()) { const o = this.fromBody(bx, by, bz, out), c = Math.cos(this.heading), s = Math.sin(this.heading); return out.set(this.x + o.x * c + o.z * s, this.y + o.y, this.z - o.x * s + o.z * c); }
  // The robot standing on its four wheels at (x, z, h) with its present tilt: the ground under each tyre, the origin's
  // height that puts the tyres on it on average, and each wheel's suspension taking up the rest within its travel; where
  // the ground would be over a wheel by more than the travel, the whole body is lifted, so no tyre is ever in the ground
  // (one left over a dip just hangs, as a real wheel does at the end of its travel).
  restOn(x, z, h, out = {}) {
    const c = Math.cos(h), s = Math.sin(h), TRAVEL = 0.04, hs = out.hs || (out.hs = {}), res = {}; let sum = 0, n = 0;
    const cp = Math.cos(this.pitch), cr = Math.cos(this.roll), o = new THREE.Vector3();
    for (const k of Object.keys(this.contact)) { const p = this.contact[k]; this.fromBody(p.x, p.y, p.z, o);
      hs[k] = this.groundAt(x + o.x * c + o.z * s, z - o.x * s + o.z * c); res[k] = hs[k] - o.y; sum += res[k]; n++; }
    const y0 = sum / n; let lift = 0; for (const k in res) lift = Math.max(lift, res[k] - y0 - TRAVEL);
    out.y = y0 + lift; out.susp = out.susp || {}; for (const k in res) out.susp[k] = clamp(res[k] - out.y, -TRAVEL, TRAVEL) / (cp * cr);
    return out;
  }
  // the height an item lying at (x, z) rests at: on the highest of the ground under its middle and the ends of its
  // longest side, so no part of it is in the ground (lying across a kerb's edge, it rests on the kerb)
  restY(it, x, z) { const h = (it.longest || 0.1) / 2, g = this.groundAt; return Math.max(g(x, z), g(x + h, z), g(x - h, z), g(x, z + h), g(x, z - h)); }
  get payload() { let m = 0; for (const b of BINS) m += this.bins[b].mass; return m + (this.held ? this.held.mass : 0); }
  get mass() { return ASSUME.massEmpty + this.payload; }
  get soc() { return this.energy / this.capacityWh; }
  footprint(x = this.x, z = this.z, h = this.heading) { // three circles along the body
    const fx = Math.sin(h), fz = Math.cos(h); const r = this.width / 2 * 0.98; const k = (this.length / 2 - r);
    return [[x + fx * k, z + fz * k, r], [x, z, r], [x - fx * k, z - fz * k, r]];
  }
  // obstacles: a list to test against (default: the real ones near the pose, people included)
  // Objects, people and walls are tested against the robot's whole outline on the ground, one box round the body and
  // the wheels (the wheels are its corners: three circles along the body left them out); the ground's kind is read
  // along the middle as before (a curb edge is a drop, not something the wheels go into)
  collides(x, z, h, obstacles) {
    const W = this.world; const obs = obstacles ?? [...W.obsGrid.query(x, z, 1.5), ...W.peds]; const walls = W.wallGrid.query(x, z, 1.5);
    const c = Math.cos(h), s = Math.sin(h), hw = this.width / 2, hl = this.length / 2;
    for (const o of obs) { const dx = o.x - x, dz = o.z - z, lx = dx * c - dz * s, lz = dx * s + dz * c; if (Math.hypot(lx - clamp(lx, -hw, hw), lz - clamp(lz, -hl, hl)) < o.r) return o; }
    for (const sg of walls) if (segInBox(sg, x, z, c, s, hw, hl)) return { kind: 'wall' };
    for (const [cx, cz] of this.footprint(x, z, h)) { const g = W.surfaceAt(cx, cz); if (!g.drivable) return { kind: g.kind === 'curb' || g.kind === 'gutter' || g.kind === 'road' ? 'curb edge' : g.kind, surface: true }; }
    return null;
  }
  // litter under the robot's outline is pushed out of the way, the short way out of the box (it does not drive over it)
  pushLitter() {
    const W = this.world; if (!W.litterGrid) return; const c = Math.cos(this.heading), s = Math.sin(this.heading), hw = this.width / 2, hl = this.length / 2;
    for (const it of W.litterGrid.query(this.x, this.z, 1.2)) {
      if (it.state !== 'ground') continue; const rr = Math.min(0.25, it.longest * 0.4); const dx = it.x - this.x, dz = it.z - this.z; let lx = dx * c - dz * s, lz = dx * s + dz * c;
      const ex = hw + rr - Math.abs(lx), ez = hl + rr - Math.abs(lz); if (ex <= 0 || ez <= 0) continue;
      if (ex < ez) lx = Math.sign(lx || 1) * (hw + rr + 0.005); else lz = Math.sign(lz || 1) * (hl + rr + 0.005);
      const nx = this.x + lx * c + lz * s, nz = this.z - lx * s + lz * c; const y = this.restY(it, nx, nz);
      it.mesh.position.x += nx - it.x; it.mesh.position.z += nz - it.z; it.mesh.position.y += y - it.y; it.x = nx; it.z = nz; it.y = y; W.litterGrid.remove(it); W.litterGrid.add(it, nx, nz, 0); this.pushed = (this.pushed || 0) + 1;
    }
  }
  step(dt, env) {
    const A = ASSUME; const m = this.mass;
    // command -> acceleration within limits (motor, traction, comfort)
    const vC = clamp(this.vCmd, -0.6, A.vMax), wC = clamp(this.wCmd, -1.6, 1.6);
    const aTrac = A.muLong * G; let a = (vC - this.v) / dt; a = clamp(a, -Math.min(A.aBrake, aTrac), Math.min(A.aMax, aTrac));
    let al = (wC - this.w) / dt; al = clamp(al, -A.alphaMax, A.alphaMax);
    let v = this.v + a * dt, w = this.w + al * dt;
    // wheel speed limit: the faster side may not pass vMax
    const side = Math.abs(v) + Math.abs(w) * this.T / 2; if (side > A.vMax) { const k = A.vMax / side; v *= k; w *= k; }
    const nh = this.heading + w * dt; const nx = this.x + Math.sin(nh) * v * dt, nz = this.z + Math.cos(nh) * v * dt;
    const hit = env.noCollide ? null : this.collides(nx, nz, nh);
    // blocked only counts while trying to move (someone walking into a robot standing still is not a reason to back up)
    if (hit) { this.lastHit = hit; if (Math.abs(this.v) > 0.05) this.bumps++; a = -this.v / dt; al = -this.w / dt; v = 0; w = 0; if (Math.abs(vC) > 0.02 || Math.abs(wC) > 0.02) this.blockedT += dt; }
    else { this.x = nx; this.z = nz; this.heading = wrapAngle(nh); this.blockedT = 0; if (Math.abs(v) > 1e-3 || Math.abs(w) > 1e-3) this.pushLitter(); }
    // ---- the body on its wheels: tilt to the plane through the ground under the four tyres, then the height and the
    // suspension for that tilt (restOn), so the drawn tyres stand on the drawn ground ----
    const hs = {}; { const c = Math.cos(this.heading), s = Math.sin(this.heading); for (const k of Object.keys(this.contact)) { const p = this.contact[k]; hs[k] = this.groundAt(this.x + p.x * c + p.z * s, this.z - p.x * s + p.z * c); } }
    const front = (hs.LF + hs.RF) / 2, back = (hs.LB + hs.RB) / 2, left = (hs.LF + hs.LB) / 2, right = (hs.RF + hs.RB) / 2;
    const pitchT = Math.atan2(front - back, this.L) - this.a * 0.004, rollT = Math.atan2(left - right, this.T) + this.v * this.w * 0.004;
    this.pitch += (pitchT - this.pitch) * Math.min(1, dt * 12); this.roll += (rollT - this.roll) * Math.min(1, dt * 12);
    const h0 = this.y; const rest = this.restOn(this.x, this.z, this.heading, this._rest || (this._rest = {})); this.y = rest.y;
    const ds = Math.abs(v) * dt; const grade = ds > 1e-4 ? clamp((this.y - h0) / ds, -0.3, 0.3) : 0;
    this.a = (v - this.v) / dt; this.alpha = (w - this.w) / dt; this.v = v; this.w = w; this.odometer += ds;
    // ---- forces (inverse dynamics) ----
    const Froll = A.crr * m * G * Math.sign(v || 0);
    const Facc = m * this.a; const Fgrade = m * G * Math.sin(Math.atan(grade));
    const F = Froll + Facc + Fgrade;
    const Mscrub = Math.abs(w) > 0.01 ? A.muLat * m * G * this.L / 4 * Math.sign(w) : 0; // skid-steer turning resistance
    const Iz = m * (this.L ** 2 + this.T ** 2) / 12; const M = Mscrub + Iz * this.alpha;
    const FL = F / 2 + M / this.T, FR = F / 2 - M / this.T; // a right turn (w > 0) drives the left side harder
    const vL = v + w * this.T / 2, vR = v - w * this.T / 2;
    const tauWheel = { L: FL * this.r / 2, R: FR * this.r / 2 };
    const Pmech = FL * vL + FR * vR; const Pdrive = Pmech > 0 ? Pmech / A.etaDrive : 0;
    const Parm = this.arm.power(); const Pbase = Object.values(A.pBase).reduce((s, x) => s + x, 0);
    const Psolar = env.irradiance * A.solarArea * A.solarEff;
    const Pcharge = env.charging ? A.charger : 0;
    const Pnet = Pdrive + Parm + Pbase - Psolar - Pcharge;
    this.energy = clamp(this.energy - Pnet * dt / 3600, 0, this.capacityWh);
    this.energyUsed += Math.max(0, Pdrive + Parm + Pbase) * dt / 3600; this.solarWh += Psolar * dt / 3600;
    const use = Pdrive + Parm + Pbase; this.powerAvg = this.powerAvg ? this.powerAvg + (use - this.powerAvg) * Math.min(1, dt / 120) : use;
    // wheels
    for (const c of ['LF', 'LB']) this.wheelAng[c] += vL / this.r * dt; for (const c of ['RF', 'RB']) this.wheelAng[c] += vR / this.r * dt;
    // ---- suspension: each wheel's travel from restOn (drawn exactly, so the tyre meets the ground), spring loads with
    // the pavement's small cracks and lips (a few mm, felt in the loads, too small to draw) ----
    const k = m * G / 4 / A.springSag; const cs = this.rig.corners; const loads = {}; let rough0 = 0; const rough = {};
    for (const c of Object.keys(cs)) { const p = cs[c].centre; const wx = this.x + Math.cos(this.heading) * p.x + Math.sin(this.heading) * p.z, wz = this.z - Math.sin(this.heading) * p.x + Math.cos(this.heading) * p.z; rough[c] = roughness(wx, wz); rough0 += rough[c] / 4; }
    for (const c of Object.keys(cs)) { const p = cs[c].centre; this.susp[c] = rest.susp[c];
      // load transfer: braking/accel moves weight front/back, turning moves it side to side
      const cgH = 0.42; const dFz = m * this.a * cgH / this.L / 2 * (p.z > 0 ? -1 : 1) + m * this.v * this.w * cgH / this.T / 2 * (p.x > 0 ? 1 : -1);
      loads[c] = m * G / 4 + dFz + k * (this.susp[c] + rough[c] - rough0); }
    this.f = { m, Froll, Facc, Fgrade, F, Mscrub, Iz, M, FL, FR, vL, vR, tauWheel, Pmech, Pdrive, Parm, Pbase, Psolar, Pcharge, Pnet, grade, loads, k, aTrac };
  }
  // pose the drawn model
  pose() {
    const R = this.rig; R.root.position.set(this.x, this.y, this.z); R.root.rotation.set(0, this.heading, 0);
    R.body.rotation.set(-this.pitch, 0, -this.roll, 'YXZ');
    for (const c of Object.keys(R.corners)) { const C = R.corners[c]; R.arm.setQ(C.wheel, this.wheelAng[c]);
      const armLen = Math.abs(C.centre.x - C.pivot.x) || 0.1; R.arm.setQ(C.susp, Math.asin(clamp(this.susp[c] / armLen, -0.5, 0.5)) * (C.centre.x > 0 ? 1 : -1)); }
    this.arm.apply();
  }
  // bins: an item let go over a bin falls straight down in the robot's frame (so it goes with the robot) onto the pile
  pileTop(bin) { return pileHeight(bin, this.bins[bin].vol / this.capL[bin]); }
  dropInto(it, bin) { this.binGroup.attach(it.mesh); const rest = restPose(it, bin); this.falls.push({ it, bin, vy: 0, rest }); }
  dropToGround(it) { this.rig.root.parent.attach(it.mesh); this.falls.push({ it, ground: true, vy: 0, spin: (Math.random() - 0.5) * 4 }); }
  stepFalls(dt) {
    for (let i = this.falls.length - 1; i >= 0; i--) { const f = this.falls[i], m = f.it.mesh; f.vy -= G * dt; m.position.y += f.vy * dt;
      if (f.ground) { // tumble towards lying flat as it falls
        m.rotation.x *= Math.max(0, 1 - dt * 6); m.rotation.z *= Math.max(0, 1 - dt * 6); m.rotation.y += f.spin * dt; const g = this.groundAt(m.position.x, m.position.z); if (m.position.y > g) continue;
        const it = f.it; this.falls.splice(i, 1); const e = new THREE.Euler().setFromQuaternion(m.quaternion, 'YXZ'); m.rotation.set(0, e.y, 0); const gy = this.restY(it, m.position.x, m.position.z); m.position.y = gy; const g2 = gy;
        it.x = m.position.x; it.z = m.position.z; it.y = g2; it.yaw = e.y; it.state = 'ground'; this.world.litterGrid?.add(it, it.x, it.z, 0); continue; }
      // into a bin: it turns towards the way it will lie, stays inside its compartment's walls (the opening and the tub
      // below it) once it reaches the rim, and rests on the rim until it is turned enough to go through
      m.quaternion.slerp(f.rest.q, Math.min(1, dt * 9)); if (f.rest.s) m.scale.lerp(f.rest.s, Math.min(1, dt * 9)); const e = extentsOf(m, m.quaternion, m.scale), P = passage(f.bin), bottom = m.position.y + e.y0;
      if (bottom < BIN_TOP + 0.04) { const fitX = e.x1 - e.x0 <= P.x1 - P.x0 - 0.004, fitZ = e.z1 - e.z0 <= P.z1 - P.z0 - 0.004;
        const tx = fitX ? clamp(m.position.x, P.x0 - e.x0 + 0.002, P.x1 - e.x1 - 0.002) : (P.x0 + P.x1) / 2 - (e.x0 + e.x1) / 2, tz = fitZ ? clamp(m.position.z, P.z0 - e.z0 + 0.002, P.z1 - e.z1 - 0.002) : (P.z0 + P.z1) / 2 - (e.z0 + e.z1) / 2;
        const k = bottom < BIN_TOP ? 1 : Math.min(1, dt * 30); m.position.x += (tx - m.position.x) * k; m.position.z += (tz - m.position.z) * k;
        // (on the rim a short while at most: what has not gone through by then is pushed in as it is)
        if ((!fitX || !fitZ) && bottom < BIN_TOP + 0.002 && (f.rim = (f.rim || 0) + dt) < 1.5) { m.position.y = BIN_TOP + 0.002 - e.y0; f.vy = 0; m.quaternion.slerp(f.rest.q, Math.min(1, dt * 6)); } }
      if (m.position.y + extentsOf(m, m.quaternion, m.scale).y0 > this.pileTop(f.bin)) continue; this.falls.splice(i, 1); f.it.state = 'binned'; this.deposit(f.it, f.bin, f.rest); }
  }
  deposit(item, bin, rest = restPose(item, bin)) {
    const B = this.bins[bin]; const floor = this.pileTop(bin); B.vol += item.vol; B.mass += item.mass; B.items.push(item);
    const P = passage(bin); const mesh = item.mesh; if (mesh.parent !== this.binGroup) { mesh.removeFromParent(); this.binGroup.add(mesh); mesh.position.set((P.x0 + P.x1) / 2, floor, (P.z0 + P.z1) / 2); }
    // on the pile where it fell, lying the way restPose found it fits (items keep their own size), wholly inside its
    // compartment: the box round it in that pose kept inside the opening and the tub under it
    mesh.quaternion.copy(rest.q); if (rest.s) mesh.scale.copy(rest.s); else mesh.scale.setScalar(1); const e = rest.e;
    const cx = (x0, x1, lo, hi) => (hi - lo <= x1 - x0 - 0.004 ? clamp(mesh.position[x0 === P.x0 ? 'x' : 'z'], x0 - lo + 0.002, x1 - hi - 0.002) : (x0 + x1) / 2 - (lo + hi) / 2);
    mesh.position.set(cx(P.x0, P.x1, e.x0, e.x1), floor - e.y0, cx(P.z0, P.z1, e.z0, e.z1));
    this.updateBinLevels();
  }
  // the fill drawn in each compartment: the tub part, then the part under the opening above the lip
  updateBinLevels() { for (const b of BINS) { const y = this.pileTop(b), L = this.binLevel[b], T = BIN_TUB[b], O = BIN_BOX[b];
    const yl = Math.min(y, BIN_LIP); L.lo.visible = yl > BIN_FLOOR + 0.001; L.lo.scale.set(T.x1 - T.x0 - 0.006, Math.max(0.001, yl - BIN_FLOOR), T.z1 - T.z0 - 0.006); L.lo.position.set((T.x0 + T.x1) / 2, (BIN_FLOOR + yl) / 2, (T.z0 + T.z1) / 2);
    L.hi.visible = y > BIN_LIP + 0.001; L.hi.scale.set(O.x1 - O.x0 - 0.006, Math.max(0.001, y - BIN_LIP), O.z1 - O.z0 - 0.006); L.hi.position.set((O.x0 + O.x1) / 2, (BIN_LIP + y) / 2, (O.z0 + O.z1) / 2); } }
  fullness() { let worst = 0, which = null; for (const b of BINS) { const f = this.bins[b].vol / this.capL[b]; if (f > worst) { worst = f; which = b; } } return { worst, which, massFrac: this.payload / (SPEC.maxTrashLb * 0.4536) }; }
  emptyBin(b) { const B = this.bins[b]; const bag = { bin: b, vol: B.vol, mass: B.mass, items: B.items.length }; for (const it of B.items) it.mesh.removeFromParent(); B.items = []; B.vol = 0; B.mass = 0; B.bagsLeft--; B.bagsUsed++; this.updateBinLevels(); return bag; }
}

// the way through a compartment: under its opening and inside its part of the tub (both, as an item passes both)
function passage(b) { const O = BIN_BOX[b], T = BIN_TUB[b]; return { x0: Math.max(O.x0, T.x0), x1: Math.min(O.x1, T.x1), z0: Math.max(O.z0, T.z0), z1: Math.min(O.z1, T.z1) }; }
// the box round an item's mesh turned by q, from its origin (its own box's eight corners)
const _c = new THREE.Vector3();
function extentsOf(mesh, q, s = null) { const g = mesh.geometry; if (!g.boundingBox) g.computeBoundingBox(); const b = g.boundingBox; const e = { x0: 9, x1: -9, y0: 9, y1: -9, z0: 9, z1: -9 };
  for (let k = 0; k < 8; k++) { _c.set(k & 1 ? b.max.x : b.min.x, k & 2 ? b.max.y : b.min.y, k & 4 ? b.max.z : b.min.z); if (s) _c.multiply(s); _c.applyQuaternion(q);
    e.x0 = Math.min(e.x0, _c.x); e.x1 = Math.max(e.x1, _c.x); e.y0 = Math.min(e.y0, _c.y); e.y1 = Math.max(e.y1, _c.y); e.z0 = Math.min(e.z0, _c.z); e.z1 = Math.max(e.z1, _c.z); }
  return e; }
// How an item comes to rest in a compartment: lying flat if it fits through the opening and into the tub, else on its
// side or on end, whichever fits (the lowest that does); a little turn about the vertical, kept only if it still fits
function restPose(it, bin) {
  const P = passage(bin), W = P.x1 - P.x0 - 0.006, D = P.z1 - P.z0 - 0.006; let best = null, bs = Infinity;
  const soft = ['flat', 'bag', 'lump'].includes(it.t.shape) && it.mass < 0.1; // (a soft item lies flat, crumpled if need be)
  for (const up of soft ? ['y'] : ['y', 'x', 'z']) for (const yaw of [0, Math.PI / 2]) {
    const q = new THREE.Quaternion().setFromEuler(new THREE.Euler(up === 'z' ? -Math.PI / 2 : 0, yaw, up === 'x' ? Math.PI / 2 : 0, 'YXZ')); const e = extentsOf(it.mesh, q);
    const over = Math.max(0, e.x1 - e.x0 - W) + Math.max(0, e.z1 - e.z0 - D); const sc = over * 100 + (e.y1 - e.y0) + (up === 'y' ? 0 : 0.01); if (sc < bs) { bs = sc; best = { q, e, up, yaw }; } }
  if (soft && bs >= 1e-3 && best.up === 'y') { const fx = best.e.x1 - best.e.x0, fz = best.e.z1 - best.e.z0, ax = best.yaw ? 'z' : 'x', az = best.yaw ? 'x' : 'z';
    const kx = Math.min(1, W / fx), kz = Math.min(1, D / fz), s = new THREE.Vector3(1, Math.min(4, 1 / (kx * kz)), 1); s[ax] = kx; s[az] = kz;
    return { q: best.q, e: extentsOf(it.mesh, best.q, s), s }; }
  const j = (Math.random() - 0.5) * 0.3, q2 = new THREE.Quaternion().setFromEuler(new THREE.Euler(best.up === 'z' ? -Math.PI / 2 : 0, best.yaw + j, best.up === 'x' ? Math.PI / 2 : 0, 'YXZ')), e2 = extentsOf(it.mesh, q2);
  if (e2.x1 - e2.x0 <= Math.max(W, best.e.x1 - best.e.x0) && e2.z1 - e2.z0 <= Math.max(D, best.e.z1 - best.e.z0)) return { q: q2, e: e2 };
  return { q: best.q, e: best.e };
}
// the CAD's dividers end 0.563 m up; these panels carry them down to the tub floor, each face in its cell's liner colour
// (green compost, blue recycling, dark front cell, from the CAD's vertex colours), plus the trash / review divider
function dividers() {
  const g = new THREE.Group(); const col = { compost: 0xa7d293, recycling: 0x9dcfed, front: 0x4d4a43 };
  const panel = (x0, x1, y0, y1, z0, z1, c) => { const m = new THREE.Mesh(new THREE.BoxGeometry(x1 - x0, y1 - y0, z1 - z0), new THREE.MeshStandardMaterial({ color: c, roughness: 0.75 })); m.position.set((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2); m.castShadow = m.receiveShadow = true; g.add(m); };
  const X0 = -0.241, X1 = 0.156, Y0 = BIN_FLOOR, Y1 = 0.566;
  panel(X0, X1, Y0, Y1, -0.168, -0.157, col.compost); panel(X0, X1, Y0, Y1, -0.157, -0.146, col.recycling); // compost | recycling
  panel(X0, X1, Y0, Y1, 0.061, 0.0755, col.recycling); panel(X0, X1, Y0, Y1, 0.0755, 0.090, col.front); // recycling | front cell
  panel(-0.045, -0.033, Y0, BIN_TOP - 0.006, 0.090, 0.245, col.front); panel(-0.045, -0.033, BIN_LIP - 0.002, BIN_TOP - 0.006, 0.245, 0.304, col.front); // trash | review
  return g;
}
// small uneven ground: cracks and lips (a few mm), the same everywhere for a place
function roughness(x, z) { const s = Math.sin(x * 1.7 + Math.sin(z * 0.9)) * 0.003 + Math.sin(z * 2.3 + x * 0.4) * 0.002; const crack = Math.abs(Math.sin(z * 0.66 + x * 0.21)) > 0.995 ? 0.008 : 0; return s + crack; }

// ---------------- arm ----------------
export class Arm {
  constructor(rig) {
    this.rig = rig; const a = rig.arm; this.j = [a.j1, a.j2, a.j3, a.j4];
    this.q = [0, 0, 0, 0]; this.qd = [0, 0, 0, 0]; this.claw = 0.5; this.clawTarget = 0.5;
    this.limits = [[-Math.PI, Math.PI], [-1.9, 1.9], [-2.6, 2.6], [-Math.PI, Math.PI]];
    this.plan = null; this.tau = [0, 0, 0]; this.reach = 0;
    // stowed: rolled back flat along the right side above the rear wheel, forearm folded, 5.5 cm clear of the body
    // and with straight clear moves out to the pick side and up (found by search with armplan.js)
    this.stow = [-1.54, 0.1, -1.5, 0];
    this.q = this.stow.slice();
    this.planner = new ArmPlanner(rig, this.limits);
    // the gap between the two jaw pads for each claw opening, measured on the CAD jaws (for closing on an item)
    this.padGap = padGaps(rig);
    // link mass centres in their own (CAD) pose, robot frame
    const cen = (g) => { const p = g.attributes.position; const c = new THREE.Vector3(); for (let i = 0; i < p.count; i++) c.add(new THREE.Vector3(p.getX(i), p.getY(i), p.getZ(i))); return c.divideScalar(p.count); };
    this.com = { clevis: cen(rig.geo.clevis), upperArm: cen(rig.geo.upperArm), forearm: cen(rig.geo.forearm), wrist: cen(rig.geo.wrist) };
    this._v = new THREE.Vector3(); this.apply();
  }
  apply() { const s = this.rig.arm.setQ; for (let i = 0; i < 4; i++) s(this.j[i], this.q[i]); this.rig.arm.setClaw(this.claw); }
  // tip position in the robot body frame for given joint angles (uses the real rig)
  // tip position in the robot body frame for given joint angles: rotations composed joint by joint
  // (each joint's axis is in its parent's frame, as in the rig), so no scene graph update is needed
  tipFor(q) {
    if (!this._fk) { const j = this.j; this._fk = { piv: j.map(x => x.userData.pivot.clone()), ax: j.map(x => x.userData.axis.clone()), tip: this.rig.tip.position.clone() }; }
    const F = this._fk; const v = F.tip.clone();
    for (let k = 3; k >= 0; k--) { v.applyAxisAngle(F.ax[k], q[k]); if (k > 0) v.add(F.piv[k]).sub(F.piv[k - 1]); else v.add(F.piv[0]); }
    return v;
  }
  // damped least squares on the first three joints; returns {q, err}
  ik(target, q0 = this.q) {
    let q = q0.slice(); const lam = 0.05; let err = Infinity;
    for (let it = 0; it < 60; it++) {
      const p = this.tipFor(q); const e = target.clone().sub(p); err = e.length(); if (err < 0.004) break;
      const Jc = []; const h = 1e-3; for (let k = 0; k < 3; k++) { const qq = q.slice(); qq[k] += h; Jc.push(this.tipFor(qq).sub(p).divideScalar(h)); }
      // solve (J^T J + lam^2 I) dq = J^T e
      const JT = Jc.map(c => [c.x, c.y, c.z]); const A = [[0, 0, 0], [0, 0, 0], [0, 0, 0]], b = [0, 0, 0];
      for (let i = 0; i < 3; i++) { for (let j = 0; j < 3; j++) A[i][j] = JT[i][0] * JT[j][0] + JT[i][1] * JT[j][1] + JT[i][2] * JT[j][2] + (i === j ? lam * lam : 0); b[i] = JT[i][0] * e.x + JT[i][1] * e.y + JT[i][2] * e.z; }
      const dq = solve3(A, b); const sc = Math.min(1, 0.4 / Math.max(...dq.map(Math.abs)));
      for (let k = 0; k < 3; k++) q[k] = clamp(q[k] + dq[k] * sc, this.limits[k][0], this.limits[k][1]);
    }
    return { q, err };
  }
  // queue a list of joint-space moves; each {q, claw, hold, label}
  run(steps, onDone) { this.plan = { steps, i: 0, t: 0, from: this.q.slice(), dur: 0, onDone, clawFrom: this.claw }; this.beginStep(); }
  // each move goes along a path the planner found clear of the body: straight in joint space when that is clear,
  // else round by a joint-space search; one trapezoid speed profile over the whole path
  beginStep() { const P = this.plan; const s = P.steps[P.i]; P.from = this.q.slice(); P.clawFrom = this.claw; P.t = 0; if (s.qFn) s.q = s.qFn();
    this.planner.claws = s.claw !== undefined ? [this.claw, s.claw] : [this.claw]; // the claw as it is during the move, for the ground check
    if (s.q) { let wp = null; // a given way (the claw straight up or down) if it is clear, else the planner's
      if (s.via) { const c = [this.q.slice(), ...s.via, s.q.slice()]; if (c.every((q, i) => i === 0 || this.planner.segmentOk(c[i - 1], q))) wp = c; }
      if (!wp) wp = this.planner.plan(this.q.slice(), s.q.slice()); const cum = [0];
      for (let i = 1; i < wp.length; i++) cum.push(cum[i - 1] + Math.max(...[0, 1, 2, 3].map(k => Math.abs(wp[i][k] - wp[i - 1][k]))));
      P.wp = wp; P.cum = cum; const dmax = cum[cum.length - 1]; const vm = ASSUME.jointSpeed, am = ASSUME.jointAccel; // trapezoid time
      P.dur = dmax < vm * vm / am ? 2 * Math.sqrt(dmax / am) : dmax / vm + vm / am; } else P.dur = s.hold ?? (s.claw !== undefined ? ASSUME.clawTime : 0.3);
    P.label = s.label; s.start && s.start(); }
  busy() { return !!this.plan; }
  update(dt) {
    const prev = this.q.slice(); const P = this.plan;
    if (P) { P.t += dt; const s = P.steps[P.i]; const u = P.dur > 0 ? clamp(P.t / P.dur, 0, 1) : 1; const e = u < 0.5 ? 2 * u * u : 1 - 2 * (1 - u) * (1 - u);
      if (s.q) { const L = P.cum[P.cum.length - 1], d = L * e; let i = 1; while (i < P.cum.length - 1 && P.cum[i] < d) i++;
        const span = P.cum[i] - P.cum[i - 1], f = span > 1e-9 ? clamp((d - P.cum[i - 1]) / span, 0, 1) : 1; const a = P.wp[i - 1], b = P.wp[i];
        for (let k = 0; k < 4; k++) this.q[k] = a[k] + (b[k] - a[k]) * f; }
      if (s.during) s.during(u);
      if (s.claw !== undefined) this.claw = P.clawFrom + (s.claw - P.clawFrom) * e;
      if (u >= 1) { s.end && s.end(); P.i++; if (P.i >= P.steps.length) { const cb = P.onDone; this.plan = null; cb && cb(); } else this.beginStep(); } }
    for (let k = 0; k < 4; k++) this.qd[k] = (this.q[k] - prev[k]) / Math.max(dt, 1e-6);
  }
  // static joint torques from gravity on the links (masses assumed, positions from the CAD) and on the held item
  torques(heldMass) {
    const R = this.rig; R.root.updateMatrixWorld(true); const g = new THREE.Vector3(0, -G, 0); const out = [];
    const links = [['clevis', R.arm.j1], ['upperArm', R.arm.j2], ['forearm', R.arm.j3], ['wrist', R.arm.j4]];
    const comW = links.map(([n, j]) => ({ m: ASSUME.armMass[n], p: j.localToWorld(this.com[n].clone().sub(j.userData.pivot)) }));
    const tip = R.tip.getWorldPosition(new THREE.Vector3()); if (heldMass) comW.push({ m: heldMass, p: tip });
    for (let k = 0; k < 3; k++) { const j = this.j[k]; const piv = j.getWorldPosition(new THREE.Vector3()); const ax = j.userData.axis.clone().transformDirection(j.matrixWorld);
      let t = 0; for (let i = k; i < comW.length; i++) { if (i < k) continue; const r = comW[i].p.clone().sub(piv); t += r.cross(g.clone().multiplyScalar(comW[i].m)).dot(ax); } out.push(t); }
    this.tau = out; return out;
  }
  // claw opening (0..1) that leaves the given gap between the pads
  openFor(gap) { const T = this.padGap; if (gap <= T[0]) return 0; for (let i = 1; i < T.length; i++) if (T[i] >= gap) { const a = T[i - 1], b = T[i]; return (i - 1 + (gap - a) / (b - a)) / (T.length - 1); } return 1; }
  power() { let p = 0; for (let k = 0; k < 3; k++) p += Math.abs((this.tau[k] || 0) * this.qd[k]) / ASSUME.etaArm + (this.plan ? ASSUME.armHold : 0); return p; }
}
// does a wall segment cross the robot's box (Liang-Barsky clip of the segment in the robot's frame)
function segInBox(sg, x, z, c, s, hw, hl) {
  const ax = (sg[0] - x) * c - (sg[1] - z) * s, az = (sg[0] - x) * s + (sg[1] - z) * c, bx = (sg[2] - x) * c - (sg[3] - z) * s, bz = (sg[2] - x) * s + (sg[3] - z) * c;
  const dx = bx - ax, dz = bz - az; let t0 = 0, t1 = 1;
  const edge = (p, q) => { if (p === 0) return q >= 0; const t = q / p; if (p < 0) { if (t > t1) return false; if (t > t0) t0 = t; } else { if (t < t0) return false; if (t < t1) t1 = t; } return true; };
  return edge(-dx, ax + hw) && edge(dx, hw - ax) && edge(-dz, az + hl) && edge(dz, hl - az);
}
// the smallest distance between the two jaw pads for claw openings 0, 0.1 .. 1
function padGaps(rig) {
  if (rig.arm.pads) return [...Array(11)].map((_, k) => Math.max(0, rig.arm.pads.gapAt(k / 10)));
  const sub = (g) => { const p = g.attributes.position; const out = []; const st = Math.max(1, Math.floor(p.count / 220)); for (let i = 0; i < p.count; i += st) out.push(new THREE.Vector3(p.getX(i), p.getY(i), p.getZ(i))); return out; };
  const A = sub(rig.geo.clawJawA), B = sub(rig.geo.clawJawB); const jaws = rig.arm; const keep = jaws.clawState.open; const out = [];
  const jA = rig.root.getObjectByName('clawJawA').parent, jB = rig.root.getObjectByName('clawJawB').parent;
  for (let k = 0; k <= 10; k++) { jaws.setClaw(k / 10); const oa = jA.position, ob = jB.position; let m = Infinity;
    for (const a of A) for (const b of B) { const d = Math.hypot(a.x + oa.x - b.x - ob.x, a.y + oa.y - b.y - ob.y, a.z + oa.z - b.z - ob.z); if (d < m) m = d; } out.push(m); }
  jaws.setClaw(keep); return out;
}
function solve3(A, b) { const d = (m) => m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  const D = d(A) || 1e-12; const out = []; for (let c = 0; c < 3; c++) { const M = A.map((row, i) => row.map((v, j) => (j === c ? b[i] : v))); out.push(d(M) / D); } return out; }
