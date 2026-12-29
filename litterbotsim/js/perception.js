// What LitterBot senses: the camera (with the litter detector, a tracker and the classifier),
// a 2D lidar, a radar for moving things, and a ground mask from the camera ("detected shoulder").
// Detection and classification rates come from LitterBot's own measured models (github.com/leonzcode/litterbot-ai).
import * as THREE from 'three';
import { CLASSES, CLASS_ACC, CAL, DET_MATERIAL, CONFUSE } from './litter.js?v=13';
import { rayCircle, raySeg, clamp } from './util.js?v=13';

export const CAM = { w: 480, h: 270, fovV: 50, pitchDeg: 24, hz: 10, near: 0.05, far: 40 };
export const DET = { pTiny: 0.30, pBig: 0.671, aTiny: 0.002, aBig: 0.05, scoreMin: 0.25, falsePerTrue: 0.331 / 0.669, confirmHits: 3, confirmOf: 8, maxRange: 12, persist: 0 };
export const LIDAR = { rays: 360, range: 12, hz: 10, height: 0.42, sigma: 0.01 };
export const RADAR = { range: 30, fov: 120, hz: 20, sigmaV: 0.1 };
export const LOWCAM = { range: 6 }; // the camera's stereo/depth view of low things in the way

export class Perception {
  constructor(renderer, scene, robot, world, rand) {
    this.renderer = renderer; this.scene = scene; this.robot = robot; this.world = world; this.R = rand;
    this.cam = new THREE.PerspectiveCamera(CAM.fovV, CAM.w / CAM.h, CAM.near, CAM.far);
    this.cam.rotation.order = 'YXZ'; this.view = { yaw: 0, pitch: 0, zoom: 1 }; // the shown picture's turn and zoom (the user's)
    this.rt = new THREE.WebGLRenderTarget(CAM.w, CAM.h, { samples: 0 });
    this.pix = new Uint8Array(CAM.w * CAM.h * 4);
    this.canvas = document.createElement('canvas'); this.canvas.width = CAM.w; this.canvas.height = CAM.h; this.ctx = this.canvas.getContext('2d');
    this.img = this.ctx.createImageData(CAM.w, CAM.h);
    this.t = 0; this.camT = 0; this.lidarT = 0; this.radarT = 0; this.frame = 0;
    this.tracks = new Map(); this.falseBoxes = []; this.boxes = []; this.lidarHits = []; this.radarTargets = []; this.lowSeen = [];
    this.seen = new Set(); // static obstacles the robot has seen (lidar, camera), kept as a map
    this.stats = { frames: 0, trueBoxes: 0, falseBoxes: 0, confirmed: 0, missedPassed: 0, framesWithItem: 0 };
    this.mask = null; this.path3d = null; this.showMask = true;
    this.enabled = true;
  }
  camPose() { // camera on the sensor head, looking forward and down
    const rig = this.robot.rig; rig.root.updateMatrixWorld(true);
    const p = rig.body.localToWorld(rig.sensor.camera.clone()); this.cam.position.copy(p);
    this.cam.rotation.set(-CAM.pitchDeg * Math.PI / 180 - this.robot.pitch, this.robot.heading + Math.PI, 0);
    this.cam.updateMatrixWorld(true); return p;
  }
  update(dt, simT, options) {
    this.t = simT;
    this.lidarT += dt; if (this.lidarT >= 1 / LIDAR.hz) { this.lidarT = 0; this.lidar(); }
    this.radarT += dt; if (this.radarT >= 1 / RADAR.hz) { this.radarT = 0; this.radar(); }
    this.camT += dt; if (this.camT >= 1 / CAM.hz) { this.camT = 0; this.detectFrame(); }
  }
  // the picture is drawn at most ~12 times a real second; detection runs at 10 Hz of simulated time
  // the picture shown can be turned and zoomed by the user (drag, wheel) to look round; the detection still uses the
  // robot's own fixed camera, so the boxes are drawn again where the shown camera sees the same things
  get panned() { const V = this.view; return !!V && (Math.abs(V.yaw) > 1e-3 || Math.abs(V.pitch) > 1e-3 || Math.abs(V.zoom - 1) > 1e-3); }
  viewCamera() { const V = this.view, c = this.viewCam || (this.viewCam = new THREE.PerspectiveCamera(CAM.fovV, CAM.w / CAM.h, CAM.near, CAM.far)); c.rotation.order = 'YXZ';
    c.position.copy(this.cam.position); c.rotation.set(this.cam.rotation.x + V.pitch, this.cam.rotation.y + V.yaw, 0); c.fov = CAM.fovV / V.zoom; c.updateProjectionMatrix(); c.updateMatrixWorld(true); return c; }
  renderPicture(options) {
    this.camPose(); const real = this.cam; const panned = this.panned; if (panned) this.cam = this.viewCamera(); try { this.renderShown(options, panned); } finally { this.cam = real; }
  }
  renderShown(options, panned) {
    if (this.reading) return; // the last picture is still on its way back from the graphics card
    const ren = this.renderer; const old = ren.getRenderTarget(); const vis = (options.hideInCam || []).map(h => [h, h.visible]);
    for (const [h] of vis) h.visible = false;
    // (the screen's draw just before this one has put every object's place right: not worked out a second time)
    const auto = this.scene.matrixWorldAutoUpdate; this.scene.matrixWorldAutoUpdate = false;
    try { ren.setRenderTarget(this.rt); ren.render(this.scene, this.cam); } finally { ren.setRenderTarget(old); this.scene.matrixWorldAutoUpdate = auto; for (const [h, v] of vis) h.visible = v; }
    // The picture comes back from the graphics card when it is ready, a frame or two later: asking for it at once held
    // the whole page up until the card had finished drawing. The boxes and the path are drawn over it with the camera
    // as it was for this picture.
    const from = (this.shotCam || (this.shotCam = this.cam.clone())); from.copy(this.cam); from.rotation.order = 'YXZ'; from.updateMatrixWorld(true);
    const finish = () => {
      const d = this.img.data, W = CAM.w, H = CAM.h; for (let y = 0; y < H; y++) { const src = (H - 1 - y) * W * 4; d.set(this.pix.subarray(src, src + W * 4), y * W * 4); }
      const cam = this.cam; this.cam = from; try { this.draw(options, panned); } finally { this.cam = cam; }
    };
    if (!ren.readRenderTargetPixelsAsync) { ren.readRenderTargetPixels(this.rt, 0, 0, CAM.w, CAM.h, this.pix); finish(); return; }
    this.reading = true;
    ren.readRenderTargetPixelsAsync(this.rt, 0, 0, CAM.w, CAM.h, this.pix).then(finish).catch((e) => { if (!this.readErr) { this.readErr = true; console.warn('camera picture', e); } }).finally(() => { this.reading = false; });
  }
  // ---------- lidar: 2D scan at 0.42 m; sees only things taller than that ----------
  lidar() {
    const r = this.robot; const hits = []; const ox = r.x, oz = r.z; const near = [...this.world.obsGrid.query(ox, oz, LIDAR.range)];
    const walls = [...this.world.wallGrid.query(ox, oz, LIDAR.range)]; const dyn = this.world.peds;
    for (let i = 0; i < LIDAR.rays; i++) {
      const a = r.heading + (i / LIDAR.rays) * Math.PI * 2; const dx = Math.sin(a), dz = Math.cos(a); let best = LIDAR.range, who = null;
      for (const o of near) { if (o.h < LIDAR.height) continue; const t = rayCircle(ox, oz, dx, dz, o.x, o.z, o.r); if (t < best) { best = t; who = o; } }
      for (const o of dyn) { const t = rayCircle(ox, oz, dx, dz, o.x, o.z, o.r); if (t < best) { best = t; who = o; } }
      for (const s of walls) { const t = raySeg(ox, oz, dx, dz, s[0], s[1], s[2], s[3]); if (t < best) { best = t; who = s; } }
      if (who && !who.dyn && !Array.isArray(who)) this.seen.add(who);
      hits.push(best < LIDAR.range ? best + this.R.normal() * LIDAR.sigma : Infinity);
    }
    this.lidarHits = hits; this.scanId = (this.scanId || 0) + 1;
    // the same returns as points on the ground, for checking the planned path
    const pts = []; for (let i = 0; i < hits.length; i++) { const d = hits[i]; if (!isFinite(d) || d > 8) continue; const a = r.heading + (i / hits.length) * Math.PI * 2; pts.push(ox + Math.sin(a) * d, oz + Math.cos(a) * d); } this.lidarPts = pts;
  }
  // ---------- radar: range and closing speed of moving things ----------
  radar() {
    const r = this.robot; const out = []; const fx = Math.sin(r.heading), fz = Math.cos(r.heading);
    for (const o of [...this.world.peds, ...(this.world.cars || [])]) {
      const dx = o.x - r.x, dz = o.z - r.z; const d = Math.hypot(dx, dz); if (d > RADAR.range || d < 0.1) continue;
      const ang = Math.acos(clamp((dx * fx + dz * fz) / d, -1, 1)) * 180 / Math.PI; if (ang > RADAR.fov / 2) continue;
      const vr = ((o.vx || 0) * dx + (o.vz || 0) * dz) / d - (r.v * (dx * fx + dz * fz) / d);
      const vx = (o.vx || 0) + this.R.normal() * RADAR.sigmaV, vz = (o.vz || 0) + this.R.normal() * RADAR.sigmaV;
      out.push({ o, d, ang, vr, x: o.x, z: o.z, vx, vz, kind: o.kind, ttc: vr < -0.05 ? d / -vr : Infinity });
    }
    this.radarTargets = out;
  }
  // low things the lidar plane passes over (branches, lying scooters) seen by the camera's depth
  lowObstacles() {
    const r = this.robot; const fx = Math.sin(r.heading), fz = Math.cos(r.heading); const half = CAM.fovV * CAM.w / CAM.h / 2 * Math.PI / 180;
    for (const o of this.world.obsGrid.query(r.x, r.z, LOWCAM.range)) {
      if (o.h >= LIDAR.height) continue; const dx = o.x - r.x, dz = o.z - r.z; const d = Math.hypot(dx, dz); if (d > LOWCAM.range) continue;
      const ang = Math.acos(clamp((dx * fx + dz * fz) / (d || 1), -1, 1)); if (ang < half + 0.15 || d < 0.9) this.seen.add(o);
    }
  }
  // ---------- camera ----------
  detectFrame() {
    this.camPose(); this.lowObstacles(); this.frame++; this.stats.frames++; const W = CAM.w, H = CAM.h;
    // detection
    const boxes = []; const visible = this.visibleItems();
    let nTrue = 0;
    for (const v of visible) {
      const it = v.item; const a = v.area / (W * H);
      const pSize = DET.pTiny + (DET.pBig - DET.pTiny) * smooth(DET.aTiny, DET.aBig, a);
      const p = clamp(pSize * (DET_MATERIAL[it.t.cls] ?? 1) * (it.blur ?? 1), 0, 0.97);
      if (it.hard === undefined) it.hard = this.R();
      // each frame is its own draw: the camera moves, so the light and angle on the item change (DET.persist 0;
      // with a share kept per item, some items were never boxed in hundreds of frames)
      const u = DET.persist * it.hard + (1 - DET.persist) * this.R();
      v.p = p; if (u < p) { nTrue++; const score = clamp(0.25 + 0.7 * p * (0.6 + 0.4 * this.R()), DET.scoreMin, 0.97); boxes.push({ ...v, score, truth: true }); }
      this.stats.framesWithItem++;
    }
    this.stats.trueBoxes += nTrue;
    // boxes on nothing (leaves, cracks, shadows): on average 0.49 per true box (66.9% of boxes are on litter)
    const lam = visible.length ? Math.max(0.05, nTrue * DET.falsePerTrue) : 0.03; let k = poisson(lam, this.R);
    for (let i = 0; i < k; i++) { const bw = 8 + this.R() * 40, bh = bw * (0.4 + this.R() * 0.6); const x = this.R() * (W - bw), y = H * 0.45 + this.R() * (H * 0.55 - bh);
      boxes.push({ x0: x, y0: y, x1: x + bw, y1: y + bh, score: DET.scoreMin + this.R() * 0.3, truth: false }); if (visible.length) this.stats.falseBoxes++; else this.stats.emptyFalse = (this.stats.emptyFalse || 0) + 1; }
    this.boxes = boxes;
    // tracker: associate true boxes by item; false boxes land in random places, so they never reach 3 of 8 frames
    const seenNow = new Set();
    for (const b of boxes) {
      if (!b.truth) { if (this.R() < 0.04) { const id = 'f' + this.frame + ':' + Math.floor(this.R() * 1e6); this.tracks.set(id, { id, false: true, hits: [1], born: this.t, last: this.t, box: b, confirmed: false, life: 3 }); } continue; }
      const id = b.item.id; let T = this.tracks.get(id);
      if (!T) { T = { id, item: b.item, hits: [], born: this.t, last: this.t, confirmed: false, score: b.score, cls: null }; this.tracks.set(id, T); }
      T.hits.push(1); T.box = b; T.last = this.t; T.score = T.score * 0.7 + b.score * 0.3; T.dist = b.dist; seenNow.add(id);
    }
    for (const [id, T] of this.tracks) {
      if (T.false) { T.life--; if (T.life <= 0) this.tracks.delete(id); continue; }
      if (!seenNow.has(id)) { T.hits.push(0); T.box = null; }
      if (T.hits.length > DET.confirmOf) T.hits.shift();
      const h = T.hits.reduce((s, x) => s + x, 0);
      if (!T.confirmed && h >= DET.confirmHits) { T.confirmed = true; T.confirmedAt = this.t; this.stats.confirmed++; T.item.confirmedAt = this.t; }
      if (T.item.state !== 'ground' && T.item.state !== 'target') { this.tracks.delete(id); continue; }
      if (this.t - T.last > 4 && !T.confirmed) this.tracks.delete(id);
      // live class guess, sharpening as the box grows
      if (T.box) { const area = (T.box.x1 - T.box.x0) * (T.box.y1 - T.box.y0) / (W * H); T.cls = liveClass(T.item, this.R, smooth(0.0005, 0.03, area)); }
    }
  }
  visibleItems() {
    const out = []; const cam = this.cam; const r = this.robot; const W = CAM.w, H = CAM.h; const v = new THREE.Vector3();
    const near = this.world.litterGrid ? [...this.world.litterGrid.query(r.x, r.z, DET.maxRange)] : this.world.litter;
    for (const it of near) {
      if (it.state !== 'ground' && it.state !== 'target') continue; const d = Math.hypot(it.x - r.x, it.z - r.z); if (d > DET.maxRange) continue;
      const bb = it.mesh.geometry.boundingBox; let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity, behind = false; it.mesh.updateMatrixWorld();
      for (let c = 0; c < 8; c++) { v.set(c & 1 ? bb.max.x : bb.min.x, c & 2 ? bb.max.y : bb.min.y, c & 4 ? bb.max.z : bb.min.z).applyMatrix4(it.mesh.matrixWorld).project(cam);
        if (v.z > 1 || v.z < -1) { behind = true; break; } const px = (v.x + 1) / 2 * W, py = (1 - v.y) / 2 * H; x0 = Math.min(x0, px); x1 = Math.max(x1, px); y0 = Math.min(y0, py); y1 = Math.max(y1, py); }
      if (behind || x1 < 0 || y1 < 0 || x0 > W || y0 > H) continue;
      x0 = Math.max(0, x0); y0 = Math.max(0, y0); x1 = Math.min(W, x1); y1 = Math.min(H, y1); if (x1 - x0 < 1 || y1 - y0 < 1) continue;
      if (this.occluded(it)) continue;
      out.push({ item: it, x0, y0, x1, y1, area: (x1 - x0) * (y1 - y0), dist: d });
    }
    return out;
  }
  occluded(it) {
    const p = this.cam.position; const dx = it.x - p.x, dz = it.z - p.z; const L = Math.hypot(dx, dz); const ux = dx / L, uz = dz / L;
    for (const o of this.world.obsGrid.query((p.x + it.x) / 2, (p.z + it.z) / 2, L / 2 + 1)) { const t = rayCircle(p.x, p.z, ux, uz, o.x, o.z, o.r); if (t < L - 0.2) { const yAt = p.y + (it.y - p.y) * (t / L); if (yAt < (this.world.heightAt(o.x, o.z) + o.h)) return true; } }
    for (const o of this.world.peds) { const t = rayCircle(p.x, p.z, ux, uz, o.x, o.z, o.r); if (t < L - 0.2) return true; }
    return false;
  }
  // ---------- drawing the camera picture with what the software sees ----------
  draw(options, panned = false) {
    const c = this.ctx, W = CAM.w, H = CAM.h; c.putImageData(this.img, 0, 0);
    if (this.showMask) this.drawMask(c);
    if (options.path) this.drawPath(c, options.path, options.goal);
    c.lineWidth = 1.5; c.font = '11px ui-monospace, Consolas, monospace';
    // turned by the user: each box on litter drawn where the shown camera sees that item (boxes on nothing are left out)
    let boxes = this.boxes; if (panned) { const seen = new Map(this.visibleItems().map(v => [v.item.id, v])); boxes = this.boxes.filter(b => b.truth && seen.has(b.item.id)).map(b => ({ ...b, ...seen.get(b.item.id), score: b.score, truth: true })); }
    for (const b of boxes) {
      const T = b.truth ? this.tracks.get(b.item.id) : null; const conf = T && T.confirmed;
      const col = !b.truth ? '#ff4d4d' : conf ? (T.item.state === 'target' ? '#ffd23f' : '#3fe08a') : '#9fd3ff';
      c.strokeStyle = col; c.strokeRect(b.x0, b.y0, b.x1 - b.x0, b.y1 - b.y0);
      let label = `det ${b.score.toFixed(2)}`; if (T && T.cls) label = `${short(T.cls.top)} ${T.cls.p.toFixed(2)} · det ${b.score.toFixed(2)}`;
      const tw = c.measureText(label).width + 6; const ly = b.y0 > 14 ? b.y0 - 13 : b.y1 + 1;
      c.fillStyle = 'rgba(0,0,0,0.6)'; c.fillRect(b.x0, ly, tw, 13); c.fillStyle = col; c.fillText(label, b.x0 + 3, ly + 10);
      // confidence bar under the label
      if (T && T.cls) { c.fillStyle = 'rgba(0,0,0,0.6)'; c.fillRect(b.x0, ly + (b.y0 > 14 ? -4 : 13), tw, 4); c.fillStyle = col; c.fillRect(b.x0, ly + (b.y0 > 14 ? -4 : 13), tw * T.cls.p, 4); }
    }
    // frame info
    c.fillStyle = 'rgba(0,0,0,0.55)'; c.fillRect(0, H - 16, W, 16); c.fillStyle = '#e8e8e8';
    const nT = this.boxes.filter(b => b.truth).length, nF = this.boxes.length - nT;
    c.fillText(panned ? `looking round (${(-this.view.yaw * 180 / Math.PI).toFixed(0)}°, ${(this.view.pitch * 180 / Math.PI).toFixed(0)}°, ×${this.view.zoom.toFixed(1)}) · double-click to go back to the robot's camera` :
      `frame ${this.frame}  t=${this.t.toFixed(1)} s  ${CAM.hz} Hz  boxes ${this.boxes.length} (${nT} on litter, ${nF} on nothing)  tracks ${[...this.tracks.values()].filter(t => t.confirmed).length}  · drag to look round`, 4, H - 4);
  }
  drawMask(c) {
    const W = CAM.w, H = CAM.h; const step = 8; const ray = new THREE.Raycaster(); const v = new THREE.Vector2(); const o = this.cam.position;
    for (let y = Math.floor(H * 0.3); y < H - 16; y += step) for (let x = 0; x < W; x += step) {
      v.set((x + step / 2) / W * 2 - 1, -((y + step / 2) / H * 2 - 1)); ray.setFromCamera(v, this.cam); const dir = ray.ray.direction; if (dir.y >= -0.01) continue;
      const tg = (o.y - 0.15) / -dir.y; let gx = o.x + dir.x * tg, gz = o.z + dir.z * tg; let s = this.world.surfaceAt(gx, gz);
      if (s.h < 0.1) { const t0 = o.y / -dir.y; gx = o.x + dir.x * t0; gz = o.z + dir.z * t0; s = this.world.surfaceAt(gx, gz); }
      if (tg > 14) continue;
      if (s.drivable) { c.fillStyle = s.cost > 1 ? 'rgba(120,220,90,0.16)' : 'rgba(40,230,120,0.26)'; c.fillRect(x, y, step, step); }
      else if (s.kind === 'curb' || s.kind === 'gutter') { c.fillStyle = 'rgba(255,170,40,0.30)'; c.fillRect(x, y, step, step); }
    }
  }
  drawPath(c, path, goal) {
    const v = new THREE.Vector3(); const W = CAM.w, H = CAM.h; c.strokeStyle = '#33d6ff'; c.lineWidth = 2; c.beginPath(); let first = true;
    for (const p of path) { v.set(p[0], this.world.heightAt(p[0], p[1]) + 0.02, p[1]).project(this.cam); if (v.z > 1) { first = true; continue; } const x = (v.x + 1) / 2 * W, y = (1 - v.y) / 2 * H; if (first) c.moveTo(x, y); else c.lineTo(x, y); first = false; }
    c.stroke();
    if (goal) { v.set(goal.x, this.world.heightAt(goal.x, goal.z) + 0.02, goal.z).project(this.cam); if (v.z < 1) { const x = (v.x + 1) / 2 * W, y = (1 - v.y) / 2 * H; c.strokeStyle = '#ffd23f'; c.beginPath(); c.arc(x, y, 6, 0, 7); c.stroke(); } }
  }
  confirmedTargets() { return [...this.tracks.values()].filter(t => !t.false && t.confirmed && t.item.state === 'ground'); }
}

// classification at close range (the crop of the lifted item): right with the class's measured accuracy;
// the confidence is drawn so that it is calibrated as the measured validation buckets were
export function classify(item, R) {
  const cls = item.t.cls; const acc = CLASS_ACC[cls] ?? 0.8; const right = R() < acc;
  const counts = right ? CAL.right : CAL.wrong; const b = R.weighted([0, 1, 2, 3, 4], counts);
  const lo = CAL.edges[b], hi = CAL.hi[b]; const conf = lo + (hi - lo) * R() * 0.999;
  let top = cls; if (!right) top = R.pick(CONFUSE[cls] || CLASSES.filter(c => c !== cls));
  const probs = softmaxAround(top, conf, cls, R);
  return { top, p: conf, right, probs, bucket: b };
}
function softmaxAround(top, p, truth, R) { const rest = CLASSES.filter(c => c !== top); const out = { [top]: p }; let left = 1 - p; const second = truth !== top ? truth : R.pick(rest);
  out[second] = left * (0.5 + 0.3 * R()); left -= out[second]; for (const c of rest) if (c !== second) { const q = left / (rest.length - 1); out[c] = q; } return out; }
function liveClass(item, R, sharp) {
  if (!item.final) item.final = classify(item, R); const f = item.final; const p = 0.34 + (f.p - 0.34) * sharp; return { top: sharp < 0.25 && !f.right && R() < 0.5 ? item.t.cls : f.top, p };
}
const short = (c) => ({ 'Food Organics': 'Food', 'Miscellaneous Trash': 'Misc', 'Textile Trash': 'Textile' }[c] || c);
function smooth(a, b, x) { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); }
function poisson(l, R) { const L = Math.exp(-l); let k = 0, p = 1; do { k++; p *= R(); } while (p > L); return k - 1; }
