// LitterBot's behaviour: patrol the route, go to confirmed litter, pick it up, classify it close up,
// sort it into a bin (or the review bin below the confidence threshold), empty full bins at the
// collection point, carry items too large for the bins to the drop zone, and charge when low.
import * as THREE from 'three';
import { clamp, wrapAngle, nearestOnPolyline } from './util.js?v=13';
import { ASSUME, SPEC, BIN_BOX, BIN_TOP } from './robot.js?v=13';
import { MARGIN } from './armplan.js?v=13';
import { classify } from './perception.js?v=13';
import { CLASS_BIN, BINS } from './litter.js?v=13';
import { pursue, PLAN } from './planner.js?v=13';

// spot: where the item should sit in the robot frame (x right, z forward) for the arm to pick it between the wheels
// without touching the body; spots: other places it can also be picked from (checked with armplan.js)
const zoneFor = (it) => (it.longest < 0.05 || it.size[1] < 0.012 ? PICK.zoneSmall : PICK.zone);
export const PICK = { spot: { x: 0.90, z: 0.08 }, spots: [[0.90, 0.08], [0.86, 0.18], [0.96, 0.0], [0.84, 0.28], [1.0, 0.18], [0.92, -0.1], [0.80, 0.34]],
  zone: { x0: 0.72, x1: 1.08, z0: -0.22, z1: 0.42 }, search: 9, retries: 3, lookFor: 3.0,
  // a small item (a cigarette butt) is picked only where the claw comes down nearly upright (under about 25 degrees,
  // mapped with armplan.js): further back the fingers lean so far that their pads cannot get round it on the ground
  zoneSmall: { x0: 0.72, x1: 1.08, z0: 0.0, z1: 0.36 },
  grip: { rigid: 0.92, flat: 0.80, small: 0.85, edge: 0.65 }, // ASSUME: grip success per try by shape
  jawMax: 0.11, binFull: 0.92, socLow: 0.20, socDone: 0.95, routeAhead: 7 };

export class Autonomy {
  constructor(sim) {
    this.sim = sim; this.state = 'idle'; this.sub = ''; this.path = null; this.goal = null; this.planT = 0; this.cmd = { v: 0, w: 0 }; this.pp = null;
    this.mission = null; this.paused = false; this.manual = false; this.target = null; this.events = []; this.skip = new Map(); this.carry = null;
    this.timer = 0; this.serviceQueue = []; this.bagsAtDock = []; this.lastWhy = ''; this.stuckT = 0;
    this.threshold = SPEC.threshold;
    this.picks = []; // every pick attempt, for the statistics
    this.looked = new Map(); // seconds spent stopped looking at each possible piece
    this.gaveUp = new Map(); // how many times each piece was left
  }
  get robot() { return this.sim.robot; }
  log(msg) { this.sim.log(msg); }
  // ---------- commands from the app ----------
  start(routeIdx = 0, custom = null) {
    const W = this.sim.world; const route = custom || W.routes[routeIdx];
    const n = nearestOnPolyline(route.pts, this.robot.x, this.robot.z, route.closed);
    this.mission = { route, ri: n.i, startRi: n.i, travelled: 0, goalPts: route.closed ? route.pts.length * (this.sim.opts.laps || 1) : Infinity, dir: 1, startT: this.sim.t, laps: 0, done: false, wall: this.sim.clock(), odo0: this.robot.odometer };
    this.paused = false; this.manual = false; this.set('patrol'); this.log(`Mission started on "${route.name}" (${route.length.toFixed(0)} m).`);
  }
  // control given back after manual driving: carry on along the route from its nearest point (a mission is started on
  // the chosen route if none was running); an arm move under way finishes first and then goes on from there
  resume(routeIdx = 0) {
    const r = this.robot; this.manual = false; r.vCmd = 0; r.wCmd = 0; this.path = null; this.planT = 0; this.stuckT = 0; this.blockT = 0; this.blockLogged = false; this.backT = 0; r.blockedT = 0;
    if (!this.mission || this.mission.done) { this.start(routeIdx); return; }
    const m = this.mission; const n = nearestOnPolyline(m.route.pts, r.x, r.z, m.route.closed); m.ri = n.i; this.paused = false;
    if (r.arm.busy() && ['pick', 'drop'].includes(this.state)) { this.log('Autonomous control: finishing the arm move, then back to the route.'); return; }
    if (this.target && this.target.item.state === 'target') this.target.item.state = 'ground'; this.target = null;
    if (this.carry) this.set('toDrop'); else if (!['toDock', 'service', 'charge'].includes(this.state)) this.set('patrol');
    this.log('Autonomous control: back to the route.');
  }
  pause() { if (!this.mission) return; this.paused = !this.paused; this.log(this.paused ? 'Paused.' : 'Resumed.'); }
  stop() { if (!this.mission) { this.set('idle'); return; } this.mission.done = true; this.paused = false; this.goHome('stop'); this.log('Stopped: returning to the collection point.'); }
  set(s, sub = '') { if (s !== this.state) { this.state = s; this.stateT = this.sim.t; } this.sub = sub; }
  // ---------- each physics step ----------
  update(dt) {
    const r = this.robot; const S = this.sim;
    if (this.backT > 0) { this.backT -= dt; r.vCmd = this.backV ?? -0.25; r.wCmd = this.backW; this.arm(dt); if (this.backT <= 0) { this.path = null; this.planT = 0; } return; }
    if (r.blockedT > 1.2 && !this.manual && !['pick', 'drop', 'service', 'charge', 'done', 'idle'].includes(this.state)) { r.blockedT = 0; this.backT = 1.2; this.backV = -0.25; this.backW = S.R() < 0.5 ? 0.4 : -0.4; this.log(`Bumped into ${r.lastHit?.kind || 'something'}: backing up.`);
      // going for a piece and bumping into the same things again and again: leave it (it would try for ever)
      if (this.target && ['approach', 'align'].includes(this.state)) { const T = this.target; T.bumps = (T.bumps || 0) + 1; if (T.bumps >= 3) this.giveUp(T.item, `the way to it is blocked (bumped into ${r.lastHit?.kind || 'something'} ${T.bumps} times)`); }
      return; }
    if (this.manual) { this.arm(dt); return; }
    // held still by something close in front for 2 s (boxed in, or left there by hand): back away from it, or turn on
    // the spot if something is close behind too, then plan again
    if (this.freeStopT > 2 && ['patrol', 'approach', 'toDock', 'toDrop'].includes(this.state)) { this.freeStopT = 0; this.escapeFront(); this.arm(dt); return; }
    if (this.paused || this.state === 'idle') { r.vCmd = 0; r.wCmd = 0; this.arm(dt); return; }
    // safety layer: anything moving inside the stopping distance in front stops the robot
    const stopDist = r.v * ASSUME.tReact + r.v * r.v / (2 * ASSUME.aBrake) + 0.6;
    const danger = S.perception.radarTargets.find(t => t.d < stopDist + 0.5 && Math.abs(t.ang) < 35 && t.kind === 'pedestrian');
    this.safety = danger ? `pedestrian ${danger.d.toFixed(1)} m ahead` : '';
    // battery
    if (r.soc < PICK.socLow && !['toDock', 'charge', 'service', 'pick'].includes(this.state) && !this.carry) { this.log(`Battery at ${(r.soc * 100).toFixed(0)}%: going to charge.`); this.goHome('charge'); }
    switch (this.state) {
      case 'patrol': this.patrol(dt); break;
      case 'approach': this.approach(dt); break;
      case 'align': this.align(dt); break;
      case 'pick': r.vCmd = 0; r.wCmd = 0; break;
      case 'toDock': this.toDock(dt); break;
      case 'service': this.service(dt); break;
      case 'charge': this.charge(dt); break;
      case 'toDrop': this.toDrop(dt); break;
      case 'drop': r.vCmd = 0; r.wCmd = 0; break;
      case 'done': r.vCmd = 0; r.wCmd = 0; break;
    }
    if (danger && r.vCmd > 0) { r.vCmd = 0; this.lastWhy = 'stopped for a pedestrian'; }
    this.arm(dt);
  }
  arm(dt) { this.robot.arm.update(dt); }
  // ---------- route following with local A* ----------
  routeTarget(ahead = PICK.routeAhead) {
    const m = this.mission, pts = m.route.pts, n = pts.length; const r = this.robot; const dir = m.dir || 1;
    const at = (k) => m.route.closed ? ((k % n) + n) % n : Math.max(0, Math.min(n - 1, k));
    // progress = the nearest route point in a window ahead (the robot may have left the route to pick something up)
    let best = 0, bd = Infinity; for (let k = 0; k <= 40; k++) { const i = at(m.ri + dir * k); const d = Math.hypot(pts[i][0] - r.x, pts[i][1] - r.z); if (d < bd - 0.05) { bd = d; best = k; } }
    if (best > 0 && bd < 8) { m.ri = at(m.ri + dir * best); m.travelled += best; }
    else if (bd >= 8) { // far from the route window (back from the drop zone or the dock): carry on from the nearest route point
      const n = nearestOnPolyline(pts, r.x, r.z, m.route.closed); if (Math.hypot(pts[n.i][0] - r.x, pts[n.i][1] - r.z) < bd) m.ri = n.i; }
    const t = at(m.ri + dir * ahead);
    return { x: pts[t][0], z: pts[t][1], end: m.travelled >= m.goalPts || (!m.route.closed && (dir > 0 ? m.ri >= n - 2 : m.ri <= 1)) };
  }
  replan(goal, opts = {}) {
    const S = this.sim, r = this.robot, P = S.planner;
    if (S.planBudget !== undefined) { if (S.planBudget <= 0 && this.path) return this.path; S.planBudget--; }
    P.build(r.x, r.z, S.perception.seen, S.perception.radarTargets.map(t => ({ x: t.x, z: t.z, r: t.o.r, vx: t.vx, vz: t.vz })), r, opts.ignore);
    let g = [goal.x, goal.z]; if (!P.free(g[0], g[1])) g = P.nearestFree(goal.x, goal.z, opts.snap ?? 3);
    if (!g) { this.path = null; return null; }
    const path = P.astar(r.x, r.z, g[0], g[1]); this.path = path; this.goal = { x: g[0], z: g[1] }; return path;
  }
  drive(dt, opts = {}) {
    const r = this.robot; const free = this.freeAhead();
    const pp = pursue(r, this.path, { ...opts, freeAhead: free }); this.pp = pp; this.lastWhy = pp.why;
    if (pp.why === 'stopping distance' && Math.abs(r.v) < 0.05) this.freeStopT = (this.freeStopT || 0) + dt; else this.freeStopT = 0;
    r.vCmd = pp.v; r.wCmd = pp.w;
    if (Math.abs(r.v) < 0.03 && pp.v > 0.05) this.stuckT += dt; else this.stuckT = Math.max(0, this.stuckT - dt);
    return pp;
  }
  escapeFront() {
    const r = this.robot, all = this.sim.perception.lidarPts || []; const fx = Math.sin(r.heading), fz = Math.cos(r.heading), half = r.width / 2 + 0.05;
    let near = null, rear = false;
    for (let j = 0; j < all.length; j += 2) { const dx = all[j] - r.x, dz = all[j + 1] - r.z; const lon = dx * fx + dz * fz, lat = dx * fz - dz * fx;
      if (lon > 0 && lon < r.length / 2 + 0.8 && Math.abs(lat) < half + 0.6 && (!near || lon < near.lon)) near = { lon, lat };
      if (lon < -r.length / 2 + 0.05 && lon > -r.length / 2 - 0.45 && Math.abs(lat) < half) rear = true; }
    this.backW = near && near.lat > 0 ? -0.6 : 0.6; this.backV = rear ? 0 : -0.25; this.backT = rear ? 1.3 : 1.2; this.path = null; this.planT = 0;
    this.log(rear ? 'Boxed in close in front and behind: turning on the spot to find a way out.' : 'Something close in front: backing away to find a way round.');
  }
  // free distance along the planned path: the first lidar return within the robot's half width of it
  freeAhead() {
    const P = this.sim.perception, r = this.robot, path = this.path; const key = (P.scanId || 0) + ':' + (path ? path.length + ':' + path[0][0] : 'none');
    if (this._freeKey === key) return this._free; this._freeKey = key;
    const all = P.lidarPts || []; const half = r.width / 2 + 0.03; let free = 99; const fx0 = Math.sin(r.heading), fz0 = Math.cos(r.heading);
    // only returns ahead of the robot's front can be driven into; ones beside it are for the bump handling
    const pts = []; for (let j = 0; j < all.length; j += 2) { const lon = (all[j] - r.x) * fx0 + (all[j + 1] - r.z) * fz0; if (lon > r.length / 2 - 0.08) pts.push(all[j], all[j + 1]); }
    if (path && path.length > 1) {
      let k0 = 0, bd = Infinity; for (let i = 0; i < path.length; i++) { const d = Math.hypot(path[i][0] - r.x, path[i][1] - r.z); if (d < bd) { bd = d; k0 = i; } }
      let s = 0, px = r.x, pz = r.z;
      outer: for (let i = k0; i < path.length && s < 6; i++) { const qx = path[i][0], qz = path[i][1]; s += Math.hypot(qx - px, qz - pz); px = qx; pz = qz;
        for (let j = 0; j < pts.length; j += 2) { if (Math.abs(pts[j] - qx) < half && Math.abs(pts[j + 1] - qz) < half && Math.hypot(pts[j] - qx, pts[j + 1] - qz) < half) { free = Math.max(0, s - r.length / 2); break outer; } } }
    } else { const fx = Math.sin(r.heading), fz = Math.cos(r.heading); for (let j = 0; j < pts.length; j += 2) { const dx = pts[j] - r.x, dz = pts[j + 1] - r.z; const lon = dx * fx + dz * fz, lat = Math.abs(dx * fz - dz * fx); if (lon > 0 && lat < half) free = Math.min(free, Math.max(0, lon - r.length / 2)); } }
    this._free = free; return free;
  }
  patrol(dt) {
    const m = this.mission; if (!m) { this.robot.vCmd = 0; this.robot.wCmd = 0; this.set('idle'); return; } const tg = this.routeTarget();
    m.laps = Math.floor(m.travelled / m.route.pts.length);
    if (m.turned && this.blockedAt) { const dB = Math.hypot(this.robot.x - this.blockedAt.x, this.robot.z - this.blockedAt.z); if (dB > 25) m.leftBlock = true; if (m.leftBlock && dB < 8) tg.end = true; }
    if (tg.end) { this.log(m.dir < 0 ? 'Reached the blocked spot from the other side: route done.' : 'Route finished.'); m.done = true; this.goHome('stop'); return; }
    // litter worth going for? (checked 4 times a second)
    this.scanT = (this.scanT || 0) - dt;
    if (this.scanT <= 0 && !this.carry && this.robot.fullness().worst < PICK.binFull) { this.scanT = 0.25; const t = this.chooseTarget(); if (t) { this.target = t; this.set('approach'); this.planT = 0; return; } }
    // a possible piece the camera has boxed but not confirmed: slow down, and stop near it so the camera gets more frames
    const look = this.lookAt(); let vMax = ASSUME.vCruise;
    if (look) { vMax = ASSUME.vApproach; const spent = this.looked.get(look.T.item.id) || 0;
      if (look.l.z < 2.0 && spent < PICK.lookFor) { this.looked.set(look.T.item.id, spent + dt); this.robot.vCmd = 0; this.robot.wCmd = 0; this.lastWhy = 'stopped to look at a possible piece of litter'; this.sub = 'looking'; return; } }
    this.sub = '';
    this.planT -= dt; if (this.planT <= 0) { this.planT = 1 / PLAN.hz; const p = this.replan(tg); if (p) { this.blockT = 0; this.blockLogged = false; } }
    if (!this.path || this.stuckT > 3) { this.blockT = (this.blockT || 0) + dt; this.robot.vCmd = 0; this.robot.wCmd = 0;
      if (this.blockT > 2 && !this.blockLogged) { this.blockLogged = true; this.log('Sidewalk blocked ahead: waiting to see if it clears.'); }
      if (this.blockT > 20) { this.blockT = 0; this.stuckT = 0; this.blockLogged = false;
        if (m.route.closed && !m.turned) { m.turned = true; m.dir = -(m.dir || 1); m.goalPts = m.travelled + m.route.pts.length; this.blockedAt = { x: this.robot.x, z: this.robot.z }; this.log('Still blocked after 20 s: turning back to do the rest of the route the other way round.'); }
        else { m.done = true; this.log('Blocked again: going back to the collection point.'); this.goHome('stop'); } }
      return; }
    this.drive(dt, { vMax, stopAtEnd: false });
  }
  // the nearest track with boxes but no confirmation yet, in front of the camera and close to the robot's way
  lookAt() {
    const P = this.sim.perception, S = this.sim; let best = null;
    for (const T of P.tracks.values()) { if (T.false || T.confirmed || !T.item || T.item.state !== 'ground') continue; if (S.t - T.last > 1.0) continue;
      if ((this.skip.get(T.item.id) || 0) > S.t || (this.looked.get(T.item.id) || 0) >= PICK.lookFor) continue;
      const l = this.toRobot(T.item.x, T.item.y, T.item.z); if (l.z < 0.75 || l.z > 6 || Math.abs(l.x) > 2.6) continue;
      const d = Math.hypot(l.x, l.z); if (!best || d < best.d) best = { T, d, l }; }
    return best;
  }
  // ---------- choosing litter and a pose to pick it from ----------
  chooseTarget() {
    const S = this.sim, r = this.robot; let best = null;
    for (const T of S.perception.confirmedTargets()) {
      const it = T.item; const d = Math.hypot(it.x - r.x, it.z - r.z); if (d > PICK.search) continue; if ((this.skip.get(it.id) || 0) > S.t) continue;
      const pose = this.pickPose(it); if (!pose) { this.skip.set(it.id, S.t + 4); continue; }
      const c = pose.cost + d; if (!best || c < best.c) best = { c, item: it, pose, track: T };
    }
    if (best) { best.item.state = 'target'; this.log(`Going for ${best.item.t.name} (${best.item.t.cls}), ${Math.hypot(best.item.x - r.x, best.item.z - r.z).toFixed(1)} m away.`); }
    return best;
  }
  pickPose(it) {
    const S = this.sim, r = this.robot, P = S.planner; const base = this.mission ? routeHeadingAt(this.mission.route, it.x, it.z) : r.heading;
    if (!P.builtAt || Math.hypot(P.builtAt.x - r.x, P.builtAt.z - r.z) > 3) P.build(r.x, r.z, S.perception.seen, [], r);
    let best = null;
    const spots = zoneFor(it) === PICK.zoneSmall ? PICK.spots.filter(([, pz]) => pz >= 0.05) : PICK.spots;
    for (const dh of [0, 0.35, -0.35, 0.7, -0.7, 1.05, -1.05, 1.57, -1.57, 2.1, -2.1, 2.6, -2.6, Math.PI]) for (const [px, pz] of spots) {
      const h = base + dh; const c = Math.cos(h), s = Math.sin(h);
      // robot position so that the item sits at (px, pz) in the robot frame (x right, z forward)
      const x = it.x - (px * c + pz * s), z = it.z - (-px * s + pz * c);
      const cost = Math.abs(dh) * 1.5 + Math.abs(wrapAngle(h - r.heading)) * 0.3 + Math.hypot(px - PICK.spot.x, pz - PICK.spot.z) * 2; if (best && cost >= best.cost) continue;
      if (!P.free(x, z)) continue; if (r.collides(x, z, h, [...S.world.obsGrid.query(x, z, 1.5)].filter(o => S.perception.seen.has(o)))) continue;
      best = { x, z, h, cost };
    }
    return best;
  }
  approach(dt) {
    const T = this.target; const it = T.item; const r = this.robot;
    if (it.state !== 'target') { this.target = null; this.set('patrol'); return; }
    if (this.sim.t - this.stateT > 30) { this.giveUp(it, 'could not reach it in 30 s'); return; }
    this.planT -= dt; if (this.planT <= 0) { this.planT = 1 / PLAN.hz; const pose = this.pickPose(it) || T.pose; T.pose = pose;
      const path = this.replan(pose, { snap: 0.6 }); if (!path) { this.giveUp(it, 'no path to it'); return; } }
    // stop as soon as the item is inside the arm's working area on the right side
    const l = this.toRobot(it.x, it.y, it.z); const Z = zoneFor(it); const inZone = l.x > Z.x0 && l.x < Z.x1 && l.z > Z.z0 && l.z < Z.z1;
    if (inZone) { r.vCmd = 0; r.wCmd = 0; if (Math.abs(r.v) < 0.03 && Math.abs(r.w) < 0.05) this.startPick(); return; }
    // the last 0.6 m: drive straight to the pose (the grid is too coarse for it)
    const dP = Math.hypot(T.pose.x - r.x, T.pose.z - r.z);
    if (dP < 0.6 || (this.path && this.path.length < 2)) { this.creep(T.pose); if (dP < 0.08) this.set('align'); return; }
    const pp = this.drive(dt, { vMax: Math.hypot(it.x - r.x, it.z - r.z) < 3 ? ASSUME.vApproach : ASSUME.vCruise, stopShort: 0 });
    if (Math.hypot(T.pose.x - r.x, T.pose.z - r.z) < 0.15 || (pp.remain !== undefined && pp.remain < 0.15)) { this.set('align'); }
    if (this.sim.t - this.stateT > 30 || this.stuckT > 4) this.giveUp(it, 'could not reach it');
  }
  creep(p) {
    const r = this.robot; const dx = p.x - r.x, dz = p.z - r.z; const d = Math.hypot(dx, dz); let ang = wrapAngle(Math.atan2(dx, dz) - r.heading); let dir = 1;
    if (Math.abs(ang) > 2.0) { dir = -1; ang = wrapAngle(ang - Math.PI); } // behind: back up to it
    if (Math.abs(ang) > 0.35) { r.vCmd = 0; r.wCmd = Math.sign(ang) * 0.7; } else { r.vCmd = dir * Math.min(0.2, 0.6 * d + 0.03); r.wCmd = clamp(2 * ang * dir, -0.8, 0.8); }
    this.lastWhy = 'creeping to the pick pose';
  }
  align(dt) {
    const r = this.robot, T = this.target; const e = wrapAngle(T.pose.h - r.heading); r.vCmd = 0; r.wCmd = clamp(e * 2.5, -1, 1);
    const l = this.toRobot(T.item.x, T.item.y, T.item.z); const Z = zoneFor(T.item); if (Math.abs(r.w) < 0.05 && l.x > Z.x0 && l.x < Z.x1 && l.z > Z.z0 && l.z < Z.z1 && Math.abs(e) < 0.6) { r.wCmd = 0; this.startPick(); return; }
    if (Math.abs(e) < 0.04 && Math.abs(r.w) < 0.05) { r.wCmd = 0; this.startPick(); }
    if (this.sim.t - this.stateT > 8) this.startPick();
  }
  // leave a piece for a while; each time it is left again it waits longer, and after three it is left for the mission
  giveUp(it, why) { const n = (this.gaveUp.get(it.id) || 0) + 1; this.gaveUp.set(it.id, n); this.log(`Left ${it.t.name}: ${why}.${n >= 3 ? ' Not trying it again this mission.' : ''}`);
    it.state = 'ground'; this.skip.set(it.id, this.sim.t + (n >= 3 ? 1e9 : 60 * 2 ** (n - 1))); this.target = null; this.path = null; this.set('patrol'); }
  // ---------- the arm ----------
  // a world point in the arm's frame (the body, with its tilt on the suspension)
  toRobot(x, y, z) { return this.robot.worldToBody(x, y, z); }
  // of the joint solutions that reach the point, take one clear of the body (armplan.js) nearest the arm's present pose
  solve(p, seeds, from = this.robot.arm.q) { const A = this.robot.arm, PL = A.planner; let best = null, bestCost = Infinity;
    for (const s of seeds) { const r = A.ik(p, s); const swing = r.q.slice(0, 3).reduce((t, v, k) => t + Math.abs(v - from[k]), 0);
      const clear = PL.clearance(r.q); const ground = PL.groundClear(r.q); const cost = (r.err < 0.012 ? 0 : 100 + r.err * 1000) + (clear >= MARGIN + 0.004 ? 0 : 500) + (ground >= 0 ? 0 : 300) + swing;
      if (cost < bestCost) { bestCost = cost; best = r; r.clear = clear; } }
    return best; }
  // a point reached by moving the claw along a straight line from a known pose, solving a little at a time so the
  // arm keeps its shape (a single solve from far away can land on a very different, colliding arm shape)
  solveLine(q0, p0, p1, n = 6) { const A = this.robot.arm; let q = q0.slice(), err = 0; const path = [];
    for (let k = 1; k <= n; k++) { const r = A.ik(p0.clone().lerp(p1, k / n), q); q = r.q; err = r.err; path.push(q.slice()); if (err > 0.012) break; }
    return { q, err, clear: Math.min(A.planner.clearance(q), A.planner.groundClear(q) + MARGIN + 0.004), path }; }
  // the first of several moves away from the grasp (straight up, then up and outward) that keeps the arm clear
  awayFrom(qg, grasp, offsets) { let best = null, bs = -Infinity;
    offsets.forEach((o, i) => { const r = this.solveLine(qg, grasp, grasp.clone().add(new THREE.Vector3(...o))); const sc = (r.err <= 0.012 ? 0 : -1) + Math.min(r.clear, 0.05) - i * 0.004; if (sc > bs) { bs = sc; best = r; } });
    return best; }
  // the jaws' closing line and the claw's grip point for a pose, robot frame
  jawLine(q, open = 0.5) {
    const PL = this.robot.arm.planner; if (!this.jawAxis) this.wristFor(q, new THREE.Vector3(1, 0, 0));
    const R = PL.frames(q)[3].R, rot = (v) => new THREE.Vector3(R[0] * v.x + R[1] * v.y + R[2] * v.z, R[3] * v.x + R[4] * v.y + R[5] * v.z, R[6] * v.x + R[7] * v.y + R[8] * v.z);
    const pd = this.robot.rig.arm.pads; // the pads' closing line, their length along the fingers and their depth
    return { axis: rot(this.jawAxis).normalize(), tip: this.robot.arm.tipFor(q).add(rot(PL.padOffset(open))), along: pd ? rot(pd.L) : null, across: pd ? rot(pd.w) : null };
  }
  // an arm pose that puts the middle between the pads on a point, for a claw opening (the pads move with the opening),
  // the claw kept out of the ground at that opening by raising the point if needed
  // want: the direction the jaws should close along (robot frame): the arm can come out in another shape than the one
  // the wrist roll was chosen for (its base turned the other way), which turns the jaws with it, so the roll is put
  // right for the pose found and it is solved again
  solveGrip(p, open, seeds, from, want = null) {
    let r = this.solveGripOnce(p, open, seeds, from); if (!want || !r || r.err > 0.012) return r;
    if (Math.abs(this.jawLine(r.q, open).axis.dot(want)) > 0.97) return r;
    const a = this.wristFor(r.q, new THREE.Vector3(want.x, 0, want.z).normalize()), w = (q) => [q[0], q[1], q[2], a];
    const r2 = this.solveGripOnce(p, open, [w(r.q), ...seeds.map(w)], w(r.q)); return r2 && r2.err <= 0.012 && Math.abs(this.jawLine(r2.q, open).axis.dot(want)) > Math.abs(this.jawLine(r.q, open).axis.dot(want)) ? r2 : r;
  }
  solveGripOnce(p, open, seeds, from) {
    const PL = this.robot.arm.planner, keep = PL.claws; PL.claws = [open]; const at = p.clone(); let r = null;
    const pd = this.robot.rig.arm.pads;
    for (let lift = 0; lift < 8; lift++) {
      let q = from; for (let k = 0; k < 3; k++) { const R = PL.frames(q)[3].R, o = PL.padOffset(open); const t = at.clone().sub(new THREE.Vector3(R[0] * o.x + R[1] * o.y + R[2] * o.z, R[3] * o.x + R[4] * o.y + R[5] * o.z, R[6] * o.x + R[7] * o.y + R[8] * o.z));
        r = this.solve(t, [q, ...seeds], q); q = r.q; }
      const g = PL.groundClear(r.q); if (g >= 0 || r.err > 0.012) break;
      // the claw would be in the ground: the grip point slides back along the fingers (the pads then hold the item
      // nearer their tips and it stays between them; lifted straight up, a tilted claw's pads slid off a small item)
      const R = PL.frames(r.q)[3].R, L = pd ? new THREE.Vector3(R[0] * pd.L.x + R[1] * pd.L.y + R[2] * pd.L.z, R[3] * pd.L.x + R[4] * pd.L.y + R[5] * pd.L.z, R[6] * pd.L.x + R[7] * pd.L.y + R[8] * pd.L.z) : null;
      if (L && -L.y > 0.35 && lift < 5) at.addScaledVector(L, -(-g + 0.002) / -L.y); else at.y += -g + 0.002; }
    // still in the ground after that: not a pose to use (the caller moves the robot or leaves the item)
    if (r.err <= 0.012 && PL.groundClear(r.q) < -0.003) { r.err = Math.max(r.err, 0.05); r.inGround = true; }
    r.at = at; PL.claws = keep; return r;
  }
  // the item's own mesh, for measuring how wide it is between the jaws (pts kept as the argument name for the callers)
  itemPoints(it) { it.mesh.updateMatrixWorld(true); return it.mesh; }
  // how wide the item is along the jaws' closing line where the pads meet it, and where its middle is along that line:
  // rays along the line from each side, over the pads' faces (2.4 cm square), against the item's mesh; each pad stops
  // at its first touch. (cap: a width over this is of no use to the caller; every further ray can only find it wider, so
  // the measuring stops there)
  gripWidth(mesh, q, open = 0.5, through = null, cap = Infinity) {
    const { axis, tip: tip0, along, across } = this.jawLine(q, open); const tip = through || tip0; /* (through: measure across this point instead) */ const r = this.robot, c = Math.cos(r.heading), s = Math.sin(r.heading), pd = r.rig.arm.pads;
    const toW = (v, pt) => { if (pt) return r.bodyToWorld(v.x, v.y, v.z); const o = r.fromBody(v.x, v.y, v.z); return new THREE.Vector3(o.x * c + o.z * s, o.y, -o.x * s + o.z * c); };
    const aW = toW(axis, false).normalize(), tW = toW(tip, true); let u, v;
    if (along) { u = toW(along, false).normalize(); v = toW(across, false).normalize(); } else { u = new THREE.Vector3(0, 1, 0).cross(aW); if (u.lengthSq() < 1e-4) u.set(1, 0, 0).cross(aW); u.normalize(); v = aW.clone().cross(u).normalize(); }
    const hu = pd ? pd.len * 0.45 : 0.012, hv = pd ? pd.depth * 0.4 : 0.012; // over the whole gripping face
    const rc = this._rc || (this._rc = new THREE.Raycaster()); rc.far = 0.5; rc.firstHitOnly = true; const side = mesh.material.side; mesh.material.side = THREE.DoubleSide;
    let lo = Infinity, hi = -Infinity; const o = new THREE.Vector3(), d = new THREE.Vector3();
    for (const du of [0, -hu, hu, -hu / 2, hu / 2]) for (const dv of [0, -hv, hv]) { if (hi - lo > cap) { mesh.material.side = side; return { width: Infinity, center: 0, axis }; }
      o.copy(tW).addScaledVector(u, du).addScaledVector(v, dv);
      rc.set(d.copy(o).addScaledVector(aW, -0.25), aW); let h = rc.intersectObject(mesh, false)[0]; if (h) lo = Math.min(lo, h.distance - 0.25);
      rc.set(d.copy(o).addScaledVector(aW, 0.25), aW.clone().negate()); h = rc.intersectObject(mesh, false)[0]; if (h) hi = Math.max(hi, 0.25 - h.distance); }
    mesh.material.side = side;
    if (lo === Infinity || hi === -Infinity || hi <= lo) return { width: 0, center: 0, axis }; return { width: hi - lo, center: (hi + lo) / 2, axis };
  }
  // the wrist roll at which the item is narrowest between the pads
  // (a width under most of the item's own thinnest size is not a real one: rays almost along a round item's length miss
  // its walls and meet only a seam inside the model, from both sides at once)
  wristForItem(q, pts, through, minW = 0) { let best = null; for (let a = -Math.PI / 2; a < Math.PI / 2; a += Math.PI / 12) { const g = this.gripWidth(pts, [q[0], q[1], q[2], a], 0.5, through, best ? best.width - 0.002 : Infinity); if (g.width > minW && (!best || g.width < best.width - 0.002)) best = { ...g, q4: a }; } return best; }
  // where to hold an item that is too wide across its middle: lines through points over its top (a 5 x 5 grid over its
  // footprint, at half its height) at eight wrist rolls, measured by rays along the pads' faces; of the lines on which
  // it is between 2.5 cm and maxW wide, the one nearest its middle (a narrow end, or across a corner), the pads'
  // middle then put in the middle of what they close on
  narrowGrip(it, q, mesh, maxW) {
    const c = Math.cos(it.yaw), s = Math.sin(it.yaw), [sx, , sz] = it.size, g0 = it.mesh.geometry; if (!g0.boundingBox) g0.computeBoundingBox(); const yMid = it.y + (g0.boundingBox.min.y + g0.boundingBox.max.y) / 2;
    let best = null, bs = Infinity; const fr = [-0.45, -0.3, -0.15, 0, 0.15, 0.3, 0.45];
    // (from the middle outwards, and a place too far out to beat the best one so far is not measured)
    const at = []; for (const fx of fr) for (const fz of fr) at.push([fx, fz, Math.hypot(fx, fz)]); at.sort((a, b) => a[2] - b[2]);
    for (const [fx, fz, far] of at) { if (far - maxW * 2 >= bs) break; const ox = fx * sx, oz = fz * sz, p = this.toRobot(it.x + ox * c + oz * s, yMid, it.z - ox * s + oz * c);
      for (let a = -Math.PI / 2; a < Math.PI / 2 - 1e-6; a += Math.PI / 12) { const g = this.gripWidth(mesh, [q[0], q[1], q[2], a], 0.5, p, maxW); if (!(g.width >= 0.025 && g.width <= maxW)) continue;
        const sc = Math.hypot(fx, fz) - g.width * 2; if (sc < bs) { bs = sc; best = { p: p.clone().addScaledVector(g.axis, g.center), q4: a, width: g.width }; } } }
    return best;
  }
  // wrist roll that turns the jaws to close across the given horizontal direction (robot frame)
  wristFor(q, across) {
    const A = this.robot.arm, PL = A.planner; if (!this.jawAxis && this.robot.rig.arm.pads) this.jawAxis = this.robot.rig.arm.pads.u.clone().normalize(); // the pads' closing line
    if (!this.jawAxis) { const g = this.robot.rig.geo; g.clawJawA.computeBoundingBox(); g.clawJawB.computeBoundingBox();
      this.jawAxis = g.clawJawB.boundingBox.getCenter(new THREE.Vector3()).sub(g.clawJawA.boundingBox.getCenter(new THREE.Vector3())).normalize(); }
    let best = 0, bs = -1; const v = this.jawAxis;
    for (let a = -Math.PI; a < Math.PI; a += Math.PI / 24) { const R = PL.frames([q[0], q[1], q[2], a])[3].R; const x = R[0] * v.x + R[1] * v.y + R[2] * v.z, z = R[6] * v.x + R[7] * v.y + R[8] * v.z;
      const sc = Math.abs(x * across.x + z * across.z); if (sc > bs + 1e-6) { bs = sc; best = a; } }
    return best;
  }
  startPick() {
    const S = this.sim, r = this.robot, A = r.arm, PL = A.planner, it = this.target.item; this.set('pick', 'reach'); PL.setHeld(null); PL.ensureGround(); it.state = 'target';
    const bb = it.mesh.geometry.boundingBox; const hItem = bb.max.y - bb.min.y;
    const local = this.toRobot(it.x, it.y, it.z);
    // a small item outside the part of the arm's area where the claw comes down upright: drive to put it there (twice
    // at most, then the claw tries from here)
    const ZS = zoneFor(it); if (ZS === PICK.zoneSmall && (local.z < ZS.z0 - 0.02 || local.z > ZS.z1 + 0.02 || local.x < ZS.x0 - 0.02 || local.x > ZS.x1 + 0.02) && (this.target.upright || 0) < 2) {
      this.target.upright = (this.target.upright || 0) + 1; this.target.pose = this.pickPose(it) || this.target.pose; it.state = 'target'; this.log(`Moving so the claw comes down upright over the ${it.t.name.toLowerCase()}.`); this.set('approach'); this.stateT = S.t; this.planT = 0; this.path = null; return; }
    let grasp = local.clone().add(new THREE.Vector3(0, Math.max(0.008, hItem * 0.5), 0));
    if (it.t.large || it.vol > 8) { // a big box: by the top of its side nearest the robot
      const toward = new THREE.Vector3(-local.x, 0, -local.z).normalize(); const half = Math.min(it.size[0], it.size[2]) / 2;
      grasp = local.clone().addScaledVector(toward, Math.max(0, half - 0.03)).add(new THREE.Vector3(0, hItem - 0.025, 0)); }
    const low = [[0, 0.4, 1.2, 0], [-0.3, 0.2, 1.4, 0], [0.3, 0.2, 1.4, 0], [-0.6, 0.2, 1.4, 0], [-0.9, 0.4, 1.2, 0], [0, -0.9, 1.9, 0], [-0.3, -0.8, 1.9, 0], [0.3, 0.5, 0.9, 0], [-1.0, 0.6, 1.1, 0]];
    let qg = this.solve(grasp, [A.q, ...low], A.q);
    if (qg.err > 0.012 || qg.clear < MARGIN) { this.target.reach = (this.target.reach || 0) + 1; if (this.target.reach > 2) { this.giveUp(it, qg.err > 0.012 ? 'out of the arm\'s reach' : 'the arm would touch the robot reaching it'); return; }
      this.log(qg.err > 0.012 ? `Out of reach by ${(qg.err * 100).toFixed(0)} cm: moving closer.` : `The arm would touch the robot from here: moving.`); this.set('approach'); this.stateT = S.t; this.planT = 0; this.path = null; return; }
    // jaws across the item's narrow side; then grasp, above and lift with that wrist roll
    const d = it.yaw - r.heading; const sx = it.size[0], sz = it.size[2];
    const across = sx <= sz ? new THREE.Vector3(Math.cos(d), 0, -Math.sin(d)) : new THREE.Vector3(Math.sin(d), 0, Math.cos(d));
    const pts = this.itemPoints(it); const softish = ['flat', 'bag', 'lump'].includes(it.t.shape) && it.mass < 0.1;
    const fit = softish ? null : this.wristForItem(qg.q, pts, grasp, Math.min(...it.size) * 0.7); /* (measured across the item's middle at each roll) */ let q4 = fit ? fit.q4 : this.wristFor(qg.q, across); const w4 = (q) => [q[0], q[1], q[2], q4];
    // too wide for the pads across its middle (a paper cup, a folded box): held where it is narrow enough instead, a
    // cup by its narrow end, a box across a corner, so the pads close on it and not into it
    const gap1 = A.padGap[A.padGap.length - 1]; let pinched = false;
    const midW = fit ? fit.width : this.gripWidth(pts, w4(qg.q), 0.5, grasp).width; // (a soft item: across its narrow side)
    if (!it.t.large && it.vol <= 8 && midW > gap1 - 0.004) { const n = this.narrowGrip(it, qg.q, pts, gap1 - 0.006); if (n) { grasp = n.p; q4 = n.q4; pinched = n.width; } }
    qg = this.solve(grasp, [w4(qg.q), ...low.map(w4)], qg.q);
    if (qg.clear < MARGIN) { const q0 = this.solve(grasp, [A.q, ...low], A.q); if (q0.clear >= MARGIN) qg = q0; } // that wrist roll would touch: keep the claw as it was
    const width = Math.min(sx, sz); const big = it.t.large || it.vol > 8;
    // how wide it is between the pads, measured with the pads round it (wide open, their middle on the grip point, or
    // as low as the claw goes over the ground) along the whole of their gripping faces
    let want = this.jawLine(qg.q).axis; // the jaws' closing line as chosen
    const maxGap = A.padGap[A.padGap.length - 1]; const widthAt = () => { const qM = this.solveGrip(grasp, 1, low.map(w4), qg.q, want), g = this.gripWidth(pts, qM.err <= 0.012 ? qM.q : qg.q, qM.err <= 0.012 ? 1 : 0.5); return g.width > 0 ? g.width : width; };
    let rigidW = widthAt();
    // wider than the pads open where they really are (a cup measured across its middle came out narrower than it is):
    // look for a narrow place to hold it after all
    if (!pinched && !big && rigidW > maxGap - 0.004) { const n = this.narrowGrip(it, qg.q, pts, maxGap - 0.006); if (n) { grasp = n.p; q4 = n.q4; pinched = n.width; qg = this.solve(grasp, [w4(qg.q), ...low.map(w4)], qg.q); want = this.jawLine(qg.q).axis; rigidW = widthAt(); } }
    const soft = !pinched && ['flat', 'bag', 'lump'].includes(it.t.shape) && it.mass < 0.1; // pinched by a fold
    const edge = !pinched && ((it.t.shape === 'box' && it.size[1] <= 0.08) || it.t.shape === 'cup'); // gripped by an edge (a box's, a cup's rim)
    if (pinched && rigidW > maxGap - 0.002) rigidW = Math.min(pinched, maxGap - 0.002); // (held at a narrow place: the width found there)
    const tooWide = rigidW > maxGap + 0.002 && !soft && !edge && !big;
    // pads close on what they hold: the item's width as measured where the pads are (a soft one squeezed 4 mm more, a
    // soft one wider than the pads open pinched by a fold), the widest the pads open on a cup or flat box held by its
    // edge, a big box's wall
    const hold = soft ? (rigidW <= maxGap - 0.004 ? Math.max(0.004, rigidW - 0.004) : Math.max(0.006, it.size[1] * 0.8)) : big ? Math.min(0.03, it.size[1]) : Math.min(rigidW, maxGap);
    const closeTo = A.openFor(Math.max(0, hold - 0.001)), openTo = Math.max(0.55, A.openFor(Math.min(maxGap, hold + 0.035)));
    // lowered with the claw open, then closed while the arm follows the pads, so they meet in the middle of the item
    const qO = this.solveGrip(grasp, openTo, low.map(w4), qg.q, want), qC = this.solveGrip(grasp, closeTo, [qO.q, ...low.map(w4)], qO.q, want);
    const gripOk = qO.err <= 0.012 && qC.err <= 0.012 && Math.min(qO.clear, qC.clear) >= MARGIN; const graspO = gripOk ? qO.at : grasp; if (gripOk) { qg = qC; grasp = qC.at; }
    // no such pose: the plain one is used, but never with the claw in the ground (open or closed)
    else if (Math.min(PL.groundClear(qg.q, openTo), PL.groundClear(qg.q, closeTo)) < -0.003) { this.target.reach = (this.target.reach || 0) + 1;
      if (this.target.reach > 2) { this.giveUp(it, 'the claw would go into the ground reaching it from here'); return; }
      this.log(`The claw would go into the ground from here: moving.`); this.set('approach'); this.stateT = S.t; this.planT = 0; this.path = null; return; }
    // with the claw leaning far over, the pads can stop above a small item on the ground, short of it: left for now
    // (the robot comes back to it from another side) rather than closed on nothing
    const pdz = r.rig.arm.pads; if (pdz && gripOk && it.longest < 0.06) { const R = PL.frames(qC.q)[3].R, rot = (v) => new THREE.Vector3(R[0] * v.x + R[1] * v.y + R[2] * v.z, R[3] * v.x + R[4] * v.y + R[5] * v.z, R[6] * v.x + R[7] * v.y + R[8] * v.z);
      const mid = A.tipFor(qC.q).add(rot(PL.padOffset(closeTo))), c0 = this.toRobot(it.x, it.y + hItem / 2, it.z); const past = c0.sub(mid).dot(rot(pdz.L).normalize()) - pdz.len / 2; if (past > 0.002) { this.giveUp(it, `the claw cannot come down upright enough over it from here (its pads would stop ${(past * 1000).toFixed(0)} mm short)`); return; } }
    const grip = this.gripWidth(pts, qg.q, closeTo); this.gripShift = !soft && !edge && !big && grip.width > 0 ? grip.axis.clone().multiplyScalar(-grip.center) : null;
    const qOpen = qg === qC ? qO : qg;
    // the lines straight up from the grip are lines of the claw's tip point (where the arm solver aims), from where it is
    const tipO = A.tipFor(qOpen.q), tipC = A.tipFor(qg.q);
    const qa = this.awayFrom(qOpen.q, tipO, [[0, 0.16, 0], [0.06, 0.15, 0], [0.12, 0.12, 0], [0, 0.10, 0]]);
    const ql = this.awayFrom(qg.q, tipC, [[0, 0.30, 0], [0.08, 0.28, 0], [0.16, 0.24, 0], [0.22, 0.16, 0], [0, 0.18, 0]]);
    const qp = this.solveLine(qg.q, tipC, tipC.clone().add(new THREE.Vector3(0, 0.09, 0)), 3);
    const lift = tipC.clone().add(new THREE.Vector3(0, 0.30, 0)); grasp = tipC;
    const tries = this.target.tries = (this.target.tries || 0) + 1; const kind = soft || it.t.shape === 'flat' ? 'flat' : edge || big ? 'edge' : it.longest < 0.05 ? 'small' : 'rigid';
    const pGrip = tooWide ? 0 : PICK.grip[kind]; const gripped = S.R() < pGrip; const t0 = S.t;
    const clear = (r) => r && r.err <= 0.012 && r.clear >= MARGIN + 0.004;
    const steps = [
      ...(clear(qa) ? [{ q: qa.q, claw: openTo, label: 'reach above the item' }] : [{ claw: openTo, label: 'open the claw' }]),
      { q: qOpen.q, via: clear(qa) ? qa.path.slice(0, -1).reverse() : null, label: clear(qa) ? 'lower to the item' : 'reach the item' },
      { q: qg.q, claw: closeTo, label: 'close the claw', end: () => { if (!tooWide) this.attach(it); } },
    ];
    if (!gripped) { // the jaws close on it but it slips out as the arm lifts
      steps.push({ q: clear(qp) ? qp.q : qg.q, label: 'lift', end: () => { if (this.robot.held === it) this.slip(it); } }, ...(clear(ql) ? [{ q: ql.q, claw: openTo, label: 'lift (it slipped)' }] : []), { q: A.stow, claw: 0.5, label: 'stow', end: () => { this.picks.push({ t: S.t, item: it, ok: false, why: tooWide ? 'too wide for the claw' : 'grip slipped', tries }); } });
      A.run(steps, () => { if (tries <= PICK.retries && !tooWide && it.state === 'ground') { this.log(`${it.t.name} slipped out of the claw: trying again (${tries}/${PICK.retries + 1}).`); this.set('align'); this.stateT = S.t; this.startPick(); } else this.giveUp(it, tooWide ? 'too wide for the claw' : 'it slipped out ' + tries + ' times'); });
      return;
    }
    if (clear(ql)) steps.push({ q: ql.q, via: ql.path.slice(0, -1), label: 'lift' });
    if (big) { // too large for the bins: carry it to the drop zone
      const up = this.awayFrom(clear(ql) ? ql.q : qg.q, clear(ql) ? lift : grasp, [[0.05, 0.25, 0], [0.12, 0.2, 0], [0, 0.15, 0]]); if (!clear(up)) up.q = clear(ql) ? ql.q : qg.q;
      steps.push({ q: up.q, label: 'hold it up to carry', end: () => { this.carry = it; this.picks.push({ t: S.t, item: it, ok: true, big: true, tries, cycle: S.t - t0 }); this.log(`${it.t.name} is too large for the bins: taking it to the drop zone.`); } });
      A.run(steps, () => { this.target = null; this.set('toDrop'); this.planT = 0; });
      return;
    }
    let result = null; let bin = null; let released = false;
    steps.push({ hold: 0.3, label: 'classify (0.3 s per crop)', end: () => {
      result = classify(it, S.R); it.final = result; bin = result.p >= this.threshold ? CLASS_BIN[result.top] : 'review';
      this.log(`Classified ${it.t.name}: ${result.top} ${(result.p * 100).toFixed(0)}% → ${bin}${result.right ? '' : ' (wrong class)'}.`);
    } });
    steps.push({ qFn: () => this.overBin(bin, it), label: 'over the bin' });
    steps.push({ claw: openTo, label: 'release', during: (u) => { if (!released && u > 0.3) { released = true; this.release(it, bin, result); this.picks.push({ t: S.t, item: it, ok: true, bin, result, tries, cycle: S.t - t0, correct: bin === CLASS_BIN[it.t.cls], ruleOk: bin === it.t.bin }); } } });
    steps.push({ q: A.stow, claw: 0.5, label: 'stow' });
    A.run(steps, () => { this.target = null; this.path = null; this.set('patrol'); this.planT = 0;
      const f = r.fullness(); if (f.worst >= PICK.binFull || f.massFrac >= 1) { this.log(f.massFrac >= 1 ? `Load at ${(r.payload / 0.4536).toFixed(1)} lb of 50 lb: going to empty.` : `${f.which} bin ${(f.worst * 100).toFixed(0)}% full: going to empty.`); this.goHome('service'); } });
  }
  // a pose with the held item over the bin's opening: as low as the arm allows while it stays clear of the body,
  // with nothing of the arm under the item, so it falls straight in. The lowest clear poses reach in from outside
  // with the arm rolled over (found by a search of the joint space with armplan.js).
  overBin(bin, it) {
    const A = this.robot.arm, PL = A.planner; const B = BIN_BOX[bin]; const cx = (B.x0 + B.x1) / 2, cz = (B.z0 + B.z1) / 2;
    const seeds = [[2.96, 1.75, 1.5], [-3.04, 1.8, 1.45], [2.5, 1.7, 1.4], [2.75, 1.7, 1.45], [-2.8, 1.7, 1.45], [3.1, 1.6, 1.55], [0.46, 0.6, -2.6], [0, 0, -1.5], [0.3, 0.2, -1.8]];
    let fallback = null, tries = 0; const w0 = A.q[3];
    for (let y = BIN_TOP + 0.12; y <= BIN_TOP + 0.9 && tries < 700; y += 0.04) for (const dw of [0, Math.PI / 2, -Math.PI / 2, Math.PI / 4, -Math.PI / 4]) for (const [fx, fz] of [[0, 0], [0, 0.22], [0, -0.22], [0.22, 0], [-0.22, 0]]) {
      tries++; const t = new THREE.Vector3(cx + (B.x1 - B.x0) * fx, y, cz + (B.z1 - B.z0) * fz); const s = this.solve(t, seeds.map(q => [q[0], q[1], q[2], w0 + dw]), A.q);
      if (s.err > 0.012 || s.clear < MARGIN + 0.004) continue; if (!fallback) fallback = s;
      const F = PL.frames(s.q); const P = PL.heldPts; if (!P) return s.q;
      // the held item's footprint (box round its points) and its lowest point
      let x0 = 9, x1 = -9, z0 = 9, z1 = -9, iy = 9; for (let i = 0; i < P.length; i += 3) { const w = PL.xf(F, 3, P[i], P[i + 1], P[i + 2]); x0 = Math.min(x0, w[0]); x1 = Math.max(x1, w[0]); z0 = Math.min(z0, w[2]); z1 = Math.max(z1, w[2]); iy = Math.min(iy, w[1]); }
      const mx = (x0 + x1) / 2, mz = (z0 + z1) / 2, inset = Math.min(0.03, (x1 - x0) / 2, (z1 - z0) / 2);
      if (mx < B.x0 + inset || mx > B.x1 - inset || mz < B.z0 + inset || mz > B.z1 - inset) continue;
      let under = false; for (const k of [1, 2, 3]) { const Q = PL.pts[k]; for (let i = 0; i < Q.length && !under; i += 3) { const w = PL.xf(F, k, Q[i], Q[i + 1], Q[i + 2]);
        if (w[1] < iy - 0.005 && w[1] > iy - 0.16 && w[0] > x0 - 0.012 && w[0] < x1 + 0.012 && w[2] > z0 - 0.012 && w[2] < z1 + 0.012) under = true; } }
      if (under) continue; this.binErr = 0; return s.q;
    }
    this.binErr = 1; this.log(`No clear pose found right over the ${bin} opening: letting go from higher up.`); return (fallback || this.solve(new THREE.Vector3(cx, BIN_TOP + 0.7, cz), seeds.map(q => [q[0], q[1], q[2], w0]), A.q)).q;
  }
  // the jaws have closed on it: it now moves with the claw exactly where it was gripped
  attach(it) { const r = this.robot; r.pose(); r.rig.root.updateMatrixWorld(true); it.state = 'held'; r.held = it;
    if (this.gripShift) { const s = r.fromBody(this.gripShift.x, this.gripShift.y, this.gripShift.z), c = Math.cos(r.heading), n = Math.sin(r.heading); it.mesh.position.x += s.x * c + s.z * n; it.mesh.position.y += s.y; it.mesh.position.z += -s.x * n + s.z * c; this.gripShift = null; } // centred between the pads
    r.rig.tip.attach(it.mesh);
    r.arm.planner.setHeld(it.mesh); this.sim.world.litterGrid?.remove(it); }
  slip(it) { const r = this.robot; r.pose(); r.rig.root.updateMatrixWorld(true); r.held = null; r.arm.planner.setHeld(null); it.state = 'slipping'; r.dropToGround(it); }
  release(it, bin, result) { const r = this.robot; r.pose(); r.rig.root.updateMatrixWorld(true); r.held = null; r.arm.planner.setHeld(null); it.state = 'falling'; r.dropInto(it, bin); }
  // ---------- going home: bins, battery or end of the mission ----------
  goHome(why) { this.homeWhy = why; this.resumeRi = this.mission ? this.mission.ri : 0; this.set('toDock'); this.planT = 0; this.path = null; if (this.target) { this.target.item.state = 'ground'; this.target = null; } }
  travelToward(dt, goal, near) {
    const r = this.robot; const W = this.sim.world; const d = Math.hypot(goal.x - r.x, goal.z - r.z);
    let tg = goal; const route = this.mission?.route || W.routes[0];
    if (d > 12) { // follow the route the shorter way round to the goal
      const pts = route.pts, n = pts.length; const a = nearestOnPolyline(pts, r.x, r.z, route.closed).i, b = nearestOnPolyline(pts, goal.x, goal.z, route.closed).i;
      let fw = (b - a + n) % n, bw = (a - b + n) % n; if (!route.closed) { fw = b >= a ? b - a : Infinity; bw = a >= b ? a - b : Infinity; }
      if (this.homeDir === 1) bw = Infinity; else if (this.homeDir === -1) fw = Infinity;
      const step = Math.min(PICK.routeAhead, fw <= bw ? fw : bw); const k = fw <= bw ? (a + step) % n : (a - step + n) % n; tg = { x: pts[k][0], z: pts[k][1] };
    }
    this.planT -= dt; if (this.planT <= 0) { this.planT = 1 / PLAN.hz; this.replan(tg, { snap: d < 12 ? 0.8 : 3 }); }
    if (!this.path) { this.homeBlockT = (this.homeBlockT || 0) + dt; this.robot.vCmd = 0; this.robot.wCmd = 0; if (this.homeBlockT > 20) { this.homeBlockT = 0; this.homeDir = this.homeDir === 1 ? -1 : 1; this.log('Way home blocked: going round the other way.'); } return false; }
    this.homeBlockT = 0; this.drive(dt, { vMax: ASSUME.vCruise, stopAtEnd: d < 12 }); return d < near;
  }
  toDock(dt) {
    const D = this.sim.world.dock; if (this.travelToward(dt, D, 0.35)) {
      this.robot.vCmd = 0; this.robot.wCmd = 0;
      if (this.homeWhy === 'charge') { this.set('charge'); this.log('Docked: charging.'); }
      else if (this.homeWhy === 'service' || this.robot.payload > 0.05) { this.serviceQueue = BINS.filter(b => this.robot.bins[b].vol > 0.5 * this.robot.capL[b] || (this.homeWhy !== 'service' && this.robot.bins[b].items.length)); if (!this.serviceQueue.length) this.serviceQueue = BINS.filter(b => this.robot.bins[b].items.length); this.timer = 0; this.set('service', 'seal'); }
      else this.finish();
    }
  }
  service(dt) {
    const r = this.robot; r.vCmd = 0; r.wCmd = 0; const b = this.serviceQueue[0]; if (!b) { this.afterDock(); return; }
    const St = this.sim.world.dock?.station; if (St && !St.parkOn(this, dt)) { this.sub = 'parking on the pad'; return; } // (station) onto the pad's marks first
    this.timer += dt; const A = ASSUME; const phase = this.timer < A.seal ? 'seal' : this.timer < A.seal + A.dispense ? 'dispense' : 'new bag'; this.sub = `${b}: ${phase}`;
    if (St) St.emptying(this.sim, b, this.timer); // (station) the bag change drawn in step with this timer (station.js)
    if (this.timer >= A.seal + A.dispense + A.newBag) { const bag = r.emptyBin(b); this.sim.dropBag(bag); this.log(`${b} bag sealed and left at the collection point (${(bag.mass / 0.4536).toFixed(1)} lb, ${bag.items} pieces). ${r.bins[b].bagsLeft} bags left on the roll.`); this.serviceQueue.shift(); this.timer = 0; }
  }
  charge(dt) { const r = this.robot; r.vCmd = 0; r.wCmd = 0; const St = this.sim.world.dock?.station; if (St && !St.parkOn(this, dt)) return; // (station) onto the charging contacts first
    this.sim.charging = true; if (this.finishing) { this.finishing = false; this.finish(); return; } // (station) parked at the end of the mission
    if (r.soc >= PICK.socDone) { this.sim.charging = false; this.log('Charged.'); this.afterDock(); } }
  afterDock() { if (this.robot.payload > 0.05 && this.homeWhy === 'charge') { this.homeWhy = 'service'; this.serviceQueue = BINS.filter(b => this.robot.bins[b].items.length); this.set('service'); return; }
    if (this.mission && !this.mission.done) { this.mission.ri = this.resumeRi; this.set('patrol'); this.path = null; this.log('Going back to the route.'); } else this.finish(); }
  finish() {
    // (station) at the end, every bin with litter in it is emptied at the station, then the robot parks on the charging pad
    const r = this.robot, D = this.sim.world.dock, St = D?.station;
    if (St && Math.hypot(r.x - D.x, r.z - D.z) < 1.5) { const left = BINS.filter(b => r.bins[b].items.length);
      if (left.length) { this.serviceQueue = left; this.timer = 0; this.set('service', 'seal'); this.log(`Emptying ${left.join(', ')} at the collection station.`); return; }
      if (!St.parked(r)) { this.finishing = true; this.set('charge', 'parking'); return; } }
    this.finishing = false; this.set('done'); this.sim.charging = true; if (this.mission) { this.mission.endT = this.sim.t; this.log('Mission finished at the collection point.'); } }
  toDrop(dt) {
    const Z = this.sim.world.dropZone; const r0 = this.robot;
    if (this.stateT === this.sim.t || this._dropBumps0 === undefined) this._dropBumps0 = r0.bumps;
    if (r0.bumps - this._dropBumps0 > 6 || this.sim.t - this.stateT > 600) { this.log('Could not get to the drop zone: setting the large item down here, by the route.'); this.robot.vCmd = 0; this.robot.wCmd = 0; this.set('drop'); const A = this.robot.arm; A.planner.ensureGround(); const it = this.carry; const spot = this.toRobot(0, 0, 0); const q = this.solve(new THREE.Vector3(0.8, 0.25, 0.2), [A.q, [0, -0.6, 0.9, 0]], A.q); this._dropBumps0 = undefined;
      A.run([{ q: [q.q[0], q.q[1], q.q[2], A.q[3]], label: 'lower beside the robot' }, { claw: 1, label: 'release', end: () => { const w = it.mesh.getWorldPosition(new THREE.Vector3()); this.place(it, { x: w.x, z: w.z }); } }, { q: [0, 0, 0, 0], claw: 0.5, label: 'back up' }, { q: A.stow, label: 'stow' }], () => { this.carry = null; this.set('patrol'); this.path = null; }); return; }
    // the arm reaches down only on its own side: come up to 0.95 m from a free spot on the marking, then turn that side to it
    if (this._dropFor !== this.carry) { this._dropFor = this.carry; this._dropAt = null; }
    if (this._dropAt || this.travelToward(dt, Z, 1.6)) { const D = this._dropAt || (this._dropAt = { ...this.freeDropSpot(Z), t: this.sim.t, turn: false });
      const dx = D.x - r0.x, dz = D.z - r0.z, off = Math.hypot(dx, dz) - 0.95, e = wrapAngle(Math.atan2(dx, dz) - Math.PI / 2 - r0.heading), late = this.sim.t - D.t > 30;
      if (!late && !D.turn && Math.abs(off) > 0.03) { const a = Math.atan2(dx, dz); this.creep({ x: r0.x + Math.sin(a) * off, z: r0.z + Math.cos(a) * off }); this.lastWhy = 'coming up to the place for large items'; return; }
      D.turn = true; if (!late && Math.abs(e) > 0.04) { r0.vCmd = 0; r0.wCmd = Math.sign(e) * clamp(Math.abs(e) * 2.5, 0.06, 0.6); this.lastWhy = 'turning the arm to the place for large items'; return; }
      r0.vCmd = 0; r0.wCmd = 0; if (!late && (Math.abs(r0.v) > 0.006 || Math.abs(r0.w) > 0.01)) return;
      this._dropBumps0 = undefined; this._dropFor = null; this.set('drop'); const A = this.robot.arm; A.planner.ensureGround(); const it = this.carry;
      const local = this.toRobot(D.x, this.robot.groundAt(D.x, D.z) + 0.25, D.z); local.x = clamp(local.x, 0.8, 1.05); local.z = clamp(local.z, -0.15, 0.35);
      let q = null; for (const dy of [0, 0.08, 0.16, 0.26]) { const t = this.solve(local.clone().add(new THREE.Vector3(0, dy, 0)), [A.q, [-0.3, 0.2, 1.2, A.q[3]], [0, 0.4, 1.0, A.q[3]], [-0.6, 0.3, 1.1, A.q[3]]], A.q); if (t.err <= 0.012 && t.clear >= MARGIN + 0.004) { q = t; break; } if (!q) q = t; }
      A.run([{ q: [q.q[0], q.q[1], q.q[2], A.q[3]], label: 'lower onto the drop zone' }, { claw: 1, label: 'release', end: () => { this.place(it, Z); } }, { q: [0, 0, 0, 0], claw: 0.5, label: 'back up' }, { q: A.stow, label: 'stow' }],
        () => { this.carry = null; this.set('patrol'); this.path = null; });
    }
  }
  // a spot on the marking with nothing lying there yet, the furthest from the robot first, so it never has to pass one
  freeDropSpot(Z) { const h = this.sim.world.dock.heading, c = Math.cos(h), s = Math.sin(h), r = this.robot, half = (i) => (i?.longest || 0.3) / 2, S = [];
    for (const a of [0, -0.42, 0.42]) for (const b of [0, -0.42, 0.42]) { const x = Z.x + a * c + b * s, z = Z.z - a * s + b * c, near = Math.min(9, ...this.sim.dropped.map(i => Math.hypot(i.mesh.position.x - x, i.mesh.position.z - z) - half(i) - half(this.carry))); S.push({ x, z, near, d: Math.hypot(x - r.x, z - r.z) }); }
    const free = S.filter(p => p.near > 0.03).sort((p, q) => q.d - p.d); return free[0] || S.sort((p, q) => q.near - p.near)[0]; }
  place(it, Z) { const r = this.robot; r.pose(); r.rig.root.updateMatrixWorld(true); r.held = null; r.arm.planner.setHeld(null); it.state = 'dropzone'; const w = it.mesh.getWorldPosition(new THREE.Vector3()); const e = new THREE.Euler().setFromQuaternion(it.mesh.getWorldQuaternion(new THREE.Quaternion()), 'YXZ'); this.sim.scene.attach(it.mesh);
    it.mesh.position.set(w.x, this.robot.restY(it, w.x, w.z), w.z); it.mesh.rotation.set(0, e.y, 0); this.sim.dropped.push(it); this.log(`${it.t.name} left at the drop zone.`); }
}

function routeHeadingAt(route, x, z) { const n = nearestOnPolyline(route.pts, x, z, route.closed); const pts = route.pts, N = pts.length; const a = pts[n.i], b = pts[(n.i + 1) % N]; return Math.atan2(b[0] - a[0], b[1] - a[1]); }
