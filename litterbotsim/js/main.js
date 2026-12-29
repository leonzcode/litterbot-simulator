// LitterBot simulator: puts the model, the world, the physics, the sensors, the planner, the
// autonomy and the app together, and shows every calculation on screen.
import * as THREE from 'three';
import { loadRobot } from './model.js?v=13';
import { makeRandomWorld } from './world_random.js?v=13';
import { Robot, ASSUME, SPEC, BIN_BOX, binCapacityL, G } from './robot.js?v=13';
import { Perception, CAM, DET, LIDAR, RADAR } from './perception.js?v=13';
import { Planner, PLAN } from './planner.js?v=13';
import { Autonomy, PICK } from './autonomy.js?v=13';
import { App } from './app.js?v=13';
import { setupLayout } from './layout.js?v=13';
import { rng, Grid, fmt, clamp } from './util.js?v=13';
import { CAL, CLASS_ACC, CLASS_ACC_SRC, TYPES, BINS, CLASS_BIN } from './litter.js?v=13';

const Q = new URLSearchParams(location.search);
const $ = (s) => document.querySelector(s);
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const LOOK = { lo: (CAM.pitchDeg - 89) * Math.PI / 180, hi: (CAM.pitchDeg + 89) * Math.PI / 180 }; // how far the robot's camera view can be turned: straight down to straight up
const say = (t) => { const e = $('#loadmsg'); if (e) e.textContent = t; };
const EARTH = Q.get('simple') !== '1' && !Q.get('standin'); // (earth world) Earth Drive's world is the map, at the place in the address or the default one
const sim = window.__lb = { t: 0, speed: +(Q.get('speed') || 1), paused: false, opts: { laps: 1, density: +(Q.get('density') || 30) }, bags: [], dropped: [], falling: [], charging: false, logs: [] };

// a place that cannot be used: back to the start map, with the reason and the place marked. The page is loaded afresh, so
// nothing of the half-built place is left.
function backToMap(e, why) {
  console.error(e); const u = new URL(location.href), lat = +Q.get('lat'), lon = +Q.get('lon'); for (const k of ['lat', 'lon', 'seed']) u.searchParams.delete(k);
  try { sessionStorage.setItem('lb_failed', JSON.stringify({ lat, lon, why: why || e.message })); } catch { /* the map still opens, without the reason */ }
  location.replace(u);
}
async function boot() {
  // ---- no place chosen yet: the page starts on the map, where the user picks where LitterBot is deployed ----
  if (!(Q.get('lat') && Q.get('lon')) && !Q.get('standin')) {
    let failed = null; try { failed = JSON.parse(sessionStorage.getItem('lb_failed') || 'null'); sessionStorage.removeItem('lb_failed'); } catch { /* no storage */ }
    $('#loading').remove(); const { openPicker } = await import('./picker.js?v=13'); await openPicker(null, { start: true, failed }); return;
  }
  // ---- renderer and scene ----
  const view = $('#view');
  // (earth world) a real place is built and drawn by Earth Drive's own code (world_earth.js): its renderer, sky, light
  // and weather; ?simple=1 keeps the older flat real-map world (world_osm.js)
  let earth = null, E = null;
  if (EARTH) { try { say('Loading Earth Drive…'); earth = await import('./world_earth.js?v=13'); E = earth.setupView(view, { test: !!Q.get('test') }); sim.earth = E; } catch (e) { backToMap(e, 'The 3D view could not start on this device.'); return; } }
  const renderer = E ? E.renderer : new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: !!Q.get('test') });
  const scene = E ? E.scene : new THREE.Scene(); let sun = null;
  if (!E) {
    renderer.setPixelRatio(Math.min(devicePixelRatio, 2)); renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap; view.appendChild(renderer.domElement);
    scene.background = new THREE.Color(0xdfe6ec); scene.fog = new THREE.Fog(0xdfe6ec, 60, 220);
    scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8a80, 1.4)); sun = new THREE.DirectionalLight(0xffffff, 2.2); sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048); Object.assign(sun.shadow.camera, { left: -18, right: 18, top: 18, bottom: -18, near: 1, far: 80 }); sun.shadow.bias = -0.0004; scene.add(sun, sun.target);
  }
  const camera = E ? E.camera : new THREE.PerspectiveCamera(45, 1, 0.05, 500); sim.scene = scene; sim.renderer = renderer;
  // ---- the robot model ----
  say('Loading the LitterBot model (Onshape CAD, 24 parts)…'); let rig = null; const rigP = loadRobot('model/').then(r => { rig = r; scene.add(r.root); sim.rig = r; });
  // (litter models) open-licence models of each kind; ?plainlitter=1 keeps the plain shapes. The robot and these load
  // while a real place does; the place waits for them only before it spreads its litter
  const models = Promise.all([rigP, Q.get('plainlitter') !== '1' ? import('./litter.js?v=13').then(m => m.loadLitterModels()) : null]); models.catch(() => {});
  // ---- the world ----
  const seed = +(Q.get('seed') || Math.floor(Math.random() * 1e6)); sim.seed = seed; let world;
  // the place: Earth Drive's world is the only map, at the place picked on the start map (in the address)
  const LAT = +(Q.get('lat') || 37.7880), LON = +(Q.get('lon') || -122.4075);
  if (Q.get('standin')) { await models; world = makeRandomWorld(seed, { density: sim.opts.density, people: +(Q.get('people') || 0) }); } // tests only: the old stand-in street, no network
  else {
    try { if (E) world = await earth.makeEarthWorld(LAT, LON, seed, { density: sim.opts.density, models: models.catch(() => {}) }, say, E); // (earth world)
      else { const { makeOsmWorld } = await import('./world_osm.js?v=13'); await models; world = await makeOsmWorld(LAT, LON, seed, { density: sim.opts.density }, say); } }
    catch (e) { backToMap(e); return; } // never a made-up street: a half-built place would still be drawn under it
  }
  await models; // (a model that did not load stops here, said on the loading screen)
  scene.add(world.group); sim.world = world; indexWorld(world);
  // ---- robot, sensors, planner, autonomy, app ----
  const robot = new Robot(rig, world); sim.robot = robot; const R = rng(seed ^ 0x9e3779b9); sim.R = R;
  sim.perception = new Perception(renderer, scene, robot, world, R); sim.planner = new Planner(world); sim.auto = new Autonomy(sim);
  if (E) E.wrapPerception(sim.perception, world); // (earth world: the camera picture drawn as the screen is)
  sim.clock = () => new Date(sim.t0 + sim.t * 1000); sim.t0 = Q.get('time') ? Date.parse(Q.get('time')) : (() => { const d = new Date(); d.setHours(12, 22, 0, 0); return d.getTime(); })();
  // (earth world) 12:22 at the place (its time zone from the longitude, as Earth Drive's weather has it), so the sun
  // drawn and the sun on the solar panel are the same one wherever the browser is
  if (world.earth) { const z = Math.round(world.geo.lon / 15); sim.tz = z === 0 ? 'Etc/GMT' : 'Etc/GMT' + (z > 0 ? '-' : '+') + Math.abs(z); } // clocks shown in the place's time
  if (world.earth && !Q.get('time')) { const z = Math.round(world.geo.lon / 15), now = new Date(Date.now() + z * 3600000); sim.t0 = Date.UTC(now.getUTCFullYear(), now.getUTCMonth(), now.getUTCDate()) + (12 + 22 / 60 - z) * 3600000; }
  sim.log = (m) => { const tt = sim.t; sim.logs.unshift({ t: tt, m }); if (sim.logs.length > 200) sim.logs.pop(); drawLog(); };
  sim.setManual = (on) => { sim.auto.manual = on; if (on) { sim.robot.vCmd = 0; sim.robot.wCmd = 0; sim.log('Manual control: W A S D to drive, E to pick up, Q claw.'); } else sim.auto.resume(sim.app ? sim.app.routeIdx : 0); };
  sim.dropBag = (bag) => { const k = sim.bags.length; sim.bags.push(bag); const D = world.dock; if (D.station) { D.station.logBag(bag); return; } // (station) the bag is already in its compartment (station.js)
    const m = new THREE.Mesh(new THREE.SphereGeometry(0.28, 10, 8), new THREE.MeshStandardMaterial({ color: { trash: 0x222222, recycling: 0x2a5fa8, compost: 0x3f7a2a, review: 0x9a7a2a }[bag.bin], roughness: 0.6 }));
    const fx = Math.sin(D.heading + Math.PI / 2), fz = Math.cos(D.heading + Math.PI / 2); m.scale.set(1, 1.3, 1); m.position.set(D.x + fx * (1.3 + (k % 4) * 0.55), D.h + 0.33, D.z + fz * (1.3 + (k % 4) * 0.55) + Math.floor(k / 4) * 0.55); m.castShadow = true; scene.add(m); };
  robot.arm.q = robot.arm.stow.slice(); robot.pose(); if (!robot.arm.planner.hubs) robot.arm.planner.buildHubs(); // (made here, not in the middle of the first pickup)
  const app = new App($('#phone'), sim); sim.app = app;
  $('#cam').appendChild(sim.perception.canvas); sim.layout = setupLayout(); // panels the user can size
  // ---- looking round in the robot camera picture and moving round the sensor map: drag, wheel, double-click back ----
  { const pc = sim.perception.canvas, V = sim.perception.view; let d = null; pc.style.cursor = 'grab'; pc.style.touchAction = 'none';
    pc.addEventListener('pointerdown', (e) => { d = { x: e.clientX, y: e.clientY }; pc.setPointerCapture(e.pointerId); pc.style.cursor = 'grabbing'; });
    pc.addEventListener('pointermove', (e) => { if (!d) return; const k = (CAM.fovV / V.zoom) * Math.PI / 180 / pc.clientHeight; V.yaw = wrap(V.yaw + (e.clientX - d.x) * k); V.pitch = clamp(V.pitch + (e.clientY - d.y) * k, LOOK.lo, LOOK.hi); d = { x: e.clientX, y: e.clientY }; picT = 0; });
    pc.addEventListener('pointerup', () => { d = null; pc.style.cursor = 'grab'; });
    pc.addEventListener('wheel', (e) => { e.preventDefault(); V.zoom = clamp(V.zoom * Math.exp(-e.deltaY * 0.0015), 0.6, 6); picT = 0; }, { passive: false });
    pc.addEventListener('dblclick', () => { V.yaw = 0; V.pitch = 0; V.zoom = 1; picT = 0; }); }
  const mapView = { x: 0, z: 0, span: 20 }; sim.mapView = mapView;
  { const mc = $('#sensor canvas'); let d = null; mc.style.cursor = 'grab'; mc.style.touchAction = 'none';
    mc.addEventListener('pointerdown', (e) => { d = { x: e.clientX, y: e.clientY }; mc.setPointerCapture(e.pointerId); mc.style.cursor = 'grabbing'; });
    mc.addEventListener('pointermove', (e) => { if (!d) return; const m = mapView.span / Math.min(mc.clientWidth, mc.clientHeight); mapView.x -= (e.clientX - d.x) * m; mapView.z -= (e.clientY - d.y) * m; d = { x: e.clientX, y: e.clientY }; mapT = 0; });
    mc.addEventListener('pointerup', () => { d = null; mc.style.cursor = 'grab'; });
    mc.addEventListener('wheel', (e) => { e.preventDefault(); mapView.span = clamp(mapView.span * Math.exp(e.deltaY * 0.0015), 4, 160); mapT = 0; }, { passive: false });
    mc.addEventListener('dblclick', () => { mapView.x = 0; mapView.z = 0; mapView.span = 20; mapT = 0; }); }
  // ---- markers in the 3D view: planned path and goal ----
  const pathLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0x00a6d6 })); scene.add(pathLine);
  const routeLine = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(world.routes[0].pts.map(p => new THREE.Vector3(p[0], world.heightAt(p[0], p[1]) + 0.03, p[1]))), new THREE.LineDashedMaterial({ color: 0xffffff, dashSize: 0.8, gapSize: 0.6 })); routeLine.computeLineDistances(); scene.add(routeLine);
  const goalRing = new THREE.Mesh(new THREE.RingGeometry(0.22, 0.3, 24), new THREE.MeshBasicMaterial({ color: 0xffc400, side: THREE.DoubleSide })); goalRing.rotation.x = -Math.PI / 2; scene.add(goalRing);
  sim.overlays = [pathLine, routeLine, goalRing];
  // ---- view camera: follow, orbit, top, LitterBot's own ----
  // The orbit view has no limits: a drag goes all the way round the robot, down through the ground to look up at it from
  // under the street (the ground is only drawn from above, so it is clear from below), and on over the top or under the
  // bottom, where the picture is upside down and a drag sideways is turned round so it still follows the hand.
  const cam = { mode: 'follow', yaw: robot.heading + Math.PI + 0.35, pitch: 0.38, dist: 4.2, tx: 0, tz: 0 }; sim.cam = cam;
  // A start in front of a landmark opens on all of it from far back, then the view glides in behind the robot (five seconds;
  // any drag, wheel or view button ends it, and the view comes in by itself unless the wheel set the distance).
  // cam.up tilts the view up from the robot, cam.back is a distance being eased to.
  cam.up = 0; cam.fov = 45; cam.back = 0; const look = matchMedia('(prefers-reduced-motion: reduce)').matches ? null : world.start.look;
  if (look) { cam.yaw = look.yaw; cam.pitch = look.pitch; cam.dist = look.dist; cam.up = look.up; cam.fov = look.fov; cam.opening = { t: 0 }; }
  const endOpening = (wheel) => { if (cam.opening) { cam.opening = null; cam.back = 4.2; } if (wheel) cam.back = 0; };
  cam.povYaw = 0; cam.povPitch = 0; cam.povFov = 0; // the robot's-eye view turned and zoomed by the user
  let drag = null; view.addEventListener('pointerdown', (e) => { drag = { x: e.clientX, y: e.clientY, side: Math.cos(cam.pitch) < 0 ? -1 : 1 }; view.setPointerCapture(e.pointerId); endOpening(); if (cam.mode === 'follow') cam.mode = 'orbit'; syncCamButtons(); });
  view.addEventListener('pointermove', (e) => { if (!drag) return; const dx = e.clientX - drag.x, dy = e.clientY - drag.y; drag.x = e.clientX; drag.y = e.clientY;
    if (cam.mode === 'robot') { const k = (cam.povFov || CAM.fovV) * Math.PI / 180 / view.clientHeight; cam.povYaw = wrap(cam.povYaw + dx * k); cam.povPitch = clamp(cam.povPitch + dy * k, LOOK.lo, LOOK.hi); return; }
    if (cam.mode === 'top') { cam.yaw -= dx * 0.006; return; } // (from straight above a drag only turns)
    cam.yaw -= dx * 0.006 * drag.side; cam.pitch = wrap(cam.pitch + dy * 0.005); });
  view.addEventListener('pointerup', () => { drag = null; }); view.addEventListener('wheel', (e) => { e.preventDefault(); if (cam.mode !== 'robot') endOpening(true); if (cam.mode === 'robot') { cam.povFov = clamp((cam.povFov || CAM.fovV) * Math.exp(e.deltaY * 0.0012), 12, 100); return; } cam.dist = clamp(cam.dist * Math.exp(e.deltaY * 0.001), 1.2, 120); }, { passive: false });
  view.addEventListener('dblclick', () => { if (cam.mode === 'robot') { cam.povYaw = 0; cam.povPitch = 0; cam.povFov = 0; } });
  document.querySelectorAll('[data-cam]').forEach(b => b.onclick = () => { if (cam.opening && b.dataset.cam === 'top') cam.dist = 18; cam.mode = b.dataset.cam; endOpening(cam.mode === 'top'); if (cam.mode === 'top') cam.dist = Math.max(cam.dist, 18); syncCamButtons(); });
  function syncCamButtons() { document.querySelectorAll('[data-cam]').forEach(b => b.classList.toggle('on', b.dataset.cam === cam.mode)); }
  syncCamButtons();
  // ---- toolbar ----
  document.querySelectorAll('[data-speed]').forEach(b => b.onclick = () => { sim.speed = +b.dataset.speed; syncSpeed(); });
  function syncSpeed() { document.querySelectorAll('[data-speed]').forEach(b => b.classList.toggle('on', +b.dataset.speed === sim.speed)); }
  syncSpeed();
  $('#simpause').onclick = () => { sim.paused = !sim.paused; $('#simpause').textContent = sim.paused ? 'Run' : 'Freeze'; };
  $('#litter').onclick = () => { const r = rng(Math.floor(Math.random() * 1e9)); const n0 = world.litter.length; world.spawnLitter(sim.opts.density, r); indexLitter(world); sim.log(`Scattered ${world.litter.length - n0} more pieces.`); };
  $('#realmap').onclick = () => import('./picker.js?v=13').then(m => m.openPicker(world.geo));
  $('#mask').onchange = (e) => { sim.perception.showMask = e.target.checked; };
  // ---- keys: manual driving ----
  const keys = new Set(); addEventListener('keydown', (e) => { if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return; keys.add(e.code);
    if (e.code === 'KeyM') sim.setManual(!sim.auto.manual);
    if (sim.auto.manual && e.code === 'KeyE') manualPick(); if (sim.auto.manual && e.code === 'KeyQ' && !robot.arm.busy()) robot.arm.run([{ claw: robot.arm.claw > 0.5 ? 0 : 1, label: 'claw' }]);
    if (e.code === 'Space') { e.preventDefault(); sim.paused = !sim.paused; $('#simpause').textContent = sim.paused ? 'Run' : 'Freeze'; }
    if (['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'].includes(e.code) && sim.auto.manual) e.preventDefault(); });
  addEventListener('keyup', (e) => keys.delete(e.code));
  function manualPick() {
    if (robot.arm.busy()) return; let best = null;
    for (const it of world.litterGrid.query(robot.x, robot.z, 1.8)) { if (it.state !== 'ground') continue; const l = sim.auto.toRobot(it.x, it.y, it.z); if (l.x < PICK.zone.x0 - 0.15 || l.x > PICK.zone.x1 + 0.1 || l.z < PICK.zone.z0 - 0.15 || l.z > PICK.zone.z1 + 0.2) continue; const d = Math.hypot(l.x - PICK.spot.x, l.z - PICK.spot.z); if (!best || d < best.d) best = { d, it }; }
    if (!best) { sim.log(`Nothing in reach on the right side (${(PICK.zone.x0 - 0.15).toFixed(2)} to ${(PICK.zone.x1 + 0.1).toFixed(2)} m out, beside the middle of the robot).`); return; }
    best.it.state = 'target'; sim.auto.target = { item: best.it, pose: { x: robot.x, z: robot.z, h: robot.heading } }; sim.auto.startPick();
  }
  function manualDrive() {
    const f = (keys.has('KeyW') || keys.has('ArrowUp')) - (keys.has('KeyS') || keys.has('ArrowDown')); const t = (keys.has('KeyD') || keys.has('ArrowRight')) - (keys.has('KeyA') || keys.has('ArrowLeft'));
    const vmax = keys.has('ShiftLeft') || keys.has('ShiftRight') ? ASSUME.vMax : ASSUME.vCruise; robot.vCmd = f > 0 ? vmax : f < 0 ? -0.5 : 0; robot.wCmd = t * 1.0;
  }
  // ---- the picture's size on a slow computer ----
  // Under about 45 frames a second for a while the 3D view is drawn a little smaller (never under 0.6 of the screen's own
  // size) and enlarged; if a smaller picture did not make it quicker the graphics card was not what was slow, and the size
  // goes back and stays. ?pr= fixes the size.
  const size = { n: 0, t: performance.now(), wait: 4, before: 0, was: 0, fixed: Q.has('pr') };
  function fitSize(now) {
    if (size.fixed || document.hidden) { size.n = 0; size.t = now; return; } size.n++; if (now - size.t < 2000) return;
    const fps = size.n * 1000 / (now - size.t); size.n = 0; size.t = now; if (size.wait-- > 0) return; const pr = renderer.getPixelRatio();
    if (size.was) { if (fps < size.before * 1.08) { renderer.setPixelRatio(size.was); size.fixed = true; } size.was = 0; return; }
    if (fps < 45 && pr > 0.6) { size.was = pr; size.before = fps; size.wait = 1; renderer.setPixelRatio(Math.max(0.6, pr * (fps < 30 ? 0.7 : 0.82))); } }
  // ---- main loop ----
  const STEP = 1 / 120; let last = performance.now(), acc = 0, picT = 0, uiT = 0, mapT = 0; let frames = 0, fpsT = 0, uiN = 0; sim.fps = 0;
  function frame(now) {
    requestAnimationFrame(frame); fitSize(now); const real = clamp((now - last) / 1000, 0, 0.1); last = now; frames++; fpsT += real; if (fpsT > 1) { sim.fps = frames / fpsT; frames = 0; fpsT = 0; }
    if (!sim.paused) {
      acc += real * sim.speed; let n = 0; const maxSteps = 2400; sim.planBudget = 3;
      const t0 = performance.now(); while (acc >= STEP && n < maxSteps && performance.now() - t0 < 24) { acc -= STEP; n++; step(STEP); } prof('steps', t0);
      if (acc > STEP * 4) { sim.behind = acc; acc = 0; }
      sim.stepsLast = n;
    }
    robot.pose(); updateMarkers(); placeCamera(real); fadeOccluders(); if (sun) { sun.position.set(robot.x + 12, 22, robot.z + 6); sun.target.position.set(robot.x, 0, robot.z); }
    for (const f of sim.falling) f.it.mesh.position.y = f.y ?? f.it.mesh.position.y;
    let t1 = performance.now(); if (E) { E.frame(real, robot); prof('earth', t1); t1 = performance.now(); E.render(camera); } else renderer.render(scene, camera); prof('render', t1); // (earth world)
    picT -= real; t1 = performance.now(); if (picT <= 0) { picT = 1 / 12; sim.perception.renderPicture({ path: sim.auto.path, goal: sim.auto.target?.item?.state === 'target' ? sim.auto.target.item : sim.auto.goal, hideInCam: [pathLine, routeLine, goalRing] }); } prof('picture', t1);
    mapT -= real; t1 = performance.now(); if (mapT <= 0) { mapT = 1 / 10; drawSensorMap(); } prof('map', t1);
    // (the calculations, the phone and the status line each four times a second, on different frames)
    uiT -= real; t1 = performance.now(); if (uiT <= 0) { uiT = 0.25 / 3; [updateCalc, () => app.update(), updateStatus][uiN++ % 3](); } prof('ui', t1);
  }
  sim.prof = {}; function prof(k, t0) { const P = sim.prof[k] || (sim.prof[k] = { ms: 0, n: 0 }); P.ms += performance.now() - t0; P.n++; }
  function step(dt) {
    sim.t += dt; world.update(dt, robot);
    if (sim.auto.manual) manualDrive();
    sim.auto.update(dt);
    const env = { irradiance: irradiance(), charging: sim.charging && atDock() };
    robot.step(dt, env); sim.perception.update(dt, sim.t, {});
    // things falling into the bins (or back to the ground when they slip out of the claw)
    robot.stepFalls(dt);
    if (sim.auto.mission && !sim.auto.mission.done && sim.auto.state === 'done') sim.lastRun = sim.clock();
    if (sim.auto.state === 'done' && !sim.doneLogged) { sim.doneLogged = true; sim.lastRun = sim.clock(); } else if (sim.auto.state !== 'done') sim.doneLogged = false;
  }
  function atDock() { return Math.hypot(robot.x - world.dock.x, robot.z - world.dock.z) < 1.0; }
  function irradiance() { // clear-sky irradiance on the flat panels from the sun's height at the place and time
    const lat = (world.geo?.lat ?? 37.4) * Math.PI / 180; const d = sim.clock(); const doy = Math.floor((d - new Date(d.getFullYear(), 0, 0)) / 864e5);
    const dec = 23.44 * Math.PI / 180 * Math.sin(2 * Math.PI * (284 + doy) / 365); const lon = world.geo?.lon ?? -122.1; const solarH = d.getUTCHours() + d.getUTCMinutes() / 60 + lon / 15; const ha = (solarH - 12) * 15 * Math.PI / 180;
    const sinE = Math.sin(lat) * Math.sin(dec) + Math.cos(lat) * Math.cos(dec) * Math.cos(ha); sim.sunElev = Math.asin(clamp(sinE, -1, 1)) * 180 / Math.PI;
    return Math.max(0, 1000 * ASSUME.clearness * sinE);
  }
  function placeCamera(real) {
    const r = robot; let tx = r.x, ty = r.y + 0.45, tz = r.z;
    const fy = r.heading + Math.PI + 0.35, k = Math.min(1, real * 2); // behind the robot, a little to one side
    if (cam.opening) { const t = cam.opening.t += Math.min(real, 0.05), e = (a, b) => { const f = clamp((t - a) / (b - a), 0, 1); return f * f * (3 - 2 * f); }, f = e(1.5, 5);
      cam.yaw = look.yaw + wrap(fy - look.yaw) * e(1.5, 4); cam.pitch = look.pitch + (0.38 - look.pitch) * f; cam.dist = look.dist * (4.2 / look.dist) ** f; cam.up = look.up * (1 - f); cam.fov = look.fov + (45 - look.fov) * f; if (f >= 1) cam.opening = null; }
    else { cam.up -= cam.up * k; cam.fov += (45 - cam.fov) * k; if (cam.back) { cam.dist += (cam.back - cam.dist) * k; if (Math.abs(cam.back - cam.dist) < 0.02) cam.back = 0; }
      if (cam.mode === 'follow') { cam.yaw += wrap(fy - cam.yaw) * k; cam.pitch = wrap(cam.pitch + wrap(0.38 - cam.pitch) * k); } }
    const p = cam.mode === 'top' ? Math.PI / 2 : cam.pitch; camera.rotation.order = 'YXZ'; camera.position.set(tx + Math.sin(cam.yaw) * Math.cos(p) * cam.dist, ty + Math.sin(p) * cam.dist, tz + Math.cos(cam.yaw) * Math.cos(p) * cam.dist);
    if (cam.mode === 'robot') { const pc = sim.perception.cam; sim.perception.camPose(); camera.position.copy(pc.position); camera.rotation.set(pc.rotation.x + cam.povPitch, pc.rotation.y + cam.povYaw, 0); camera.fov = cam.povFov || CAM.fovV; }
    else { camera.rotation.set(cam.up - p, cam.yaw, 0); camera.fov = cam.fov; } // (turned by the angles, not lookAt, which flips straight above and below)
    const w = view.clientWidth, h = view.clientHeight; if (renderer.domElement.width !== Math.floor(w * renderer.getPixelRatio())) renderer.setSize(w, h, false); renderer.domElement.style.width = w + 'px'; renderer.domElement.style.height = h + 'px'; camera.aspect = w / h; camera.updateProjectionMatrix();
  }
  // things between the view camera and the robot are drawn see-through
  const ray = new THREE.Raycaster(); let faded = new Set(); const fadeTargets = world.group.children.flatMap(c => c.isGroup ? c.children : [c]).filter(o => o.isMesh || o.isGroup);
  let fadeN = 0;
  function fadeOccluders() {
    if (fadeN++ % 6) return; // (rays through the whole street: every sixth frame, about ten times a second)
    const now = new Set(); if (cam.mode !== 'robot') { const tgt = new THREE.Vector3(robot.x, robot.y + 0.4, robot.z); const dir = tgt.clone().sub(camera.position); const L = dir.length(); ray.set(camera.position, dir.normalize()); ray.far = L - 0.6;
      for (const h of ray.intersectObjects(fadeTargets, true)) { const o = h.object; if (!o.isMesh || o.geometry.type === 'ShapeGeometry' || o.receiveShadow && !o.castShadow) continue; now.add(o); } }
    for (const o of now) { if (!o.userData.ownMat) { o.material = o.material.clone(); o.userData.ownMat = true; } o.material.transparent = true; o.material.opacity = 0.22; o.material.depthWrite = false; }
    for (const o of faded) if (!now.has(o)) { o.material.opacity = 1; o.material.transparent = false; o.material.depthWrite = true; }
    faded = now;
  }
  function updateMarkers() {
    const p = sim.auto.path; if (p && p.length > 1) { pathLine.geometry.setFromPoints(p.map(q => new THREE.Vector3(q[0], world.heightAt(q[0], q[1]) + 0.05, q[1]))); pathLine.visible = true; } else pathLine.visible = false;
    // the yellow ring goes round the piece of litter the robot is going for; with none, a small ring marks where the path ends
    const tg = sim.auto.target?.item; const g = tg && tg.state === 'target' ? tg : sim.auto.goal;
    if (g) { const big = tg && g === tg ? Math.max(0.09, tg.longest * 0.62) : 0.12; goalRing.scale.setScalar(big / 0.26); goalRing.material.color.setHex(g === tg ? 0xffc400 : 0x58b6ff);
      goalRing.position.set(g.x, (g === tg ? tg.y : world.heightAt(g.x, g.z)) + 0.012, g.z); goalRing.visible = true; } else goalRing.visible = false;
  }
  // ---- the sensor map: what the robot knows, top down ----
  const sm = $('#sensor canvas'); const smc = sm.getContext('2d'); let smGround = null; const smPlan = { at: null, cv: null };
  function drawSensorMap() {
    const S = Math.round(sm.clientWidth * devicePixelRatio), H = Math.round(sm.clientHeight * devicePixelRatio); if (!S || !H) return; if (sm.width !== S || sm.height !== H) { sm.width = S; sm.height = H; } const span = mapView.span; const s = Math.min(S, H) / span; const r = robot; const c = smc;
    const cx = r.x + mapView.x, cz = r.z + mapView.z; const P = (x, z) => [S / 2 + (x - cx) * s, H / 2 + (z - cz) * s];
    c.fillStyle = '#f4f4f2'; c.fillRect(0, 0, S, H);
    // the ground: a small picture with one pixel a cell, kept while the view stays over it and drawn enlarged (it was
    // thousands of little squares painted one by one, ten times a second)
    const step = Math.max(0.25, span / 80), x0 = cx - S / s / 2, z0 = cz - H / s / 2, x1 = cx + S / s / 2, z1 = cz + H / s / 2; let g = smGround;
    if (!g || g.step !== step || x0 < g.x0 || z0 < g.z0 || x1 > g.x0 + g.nx * step || z1 > g.z0 + g.nz * step) {
      const m = Math.max(x1 - x0, z1 - z0) * 0.25, gx = Math.floor((x0 - m) / step) * step, gz = Math.floor((z0 - m) / step) * step, nx = Math.ceil((x1 + m - gx) / step), nz = Math.ceil((z1 + m - gz) / step);
      const cv = g ? g.cv : document.createElement('canvas'); cv.width = nx; cv.height = nz; const c2 = cv.getContext('2d'), im = c2.createImageData(nx, nz), u = new Uint32Array(im.data.buffer);
      for (let j = 0; j < nz; j++) for (let i = 0; i < nx; i++) u[j * nx + i] = SURF_PIX[world.surfaceAt(gx + (i + 0.5) * step, gz + (j + 0.5) * step).kind] || 0xffdddddd;
      c2.putImageData(im, 0, 0); g = smGround = { cv, step, x0: gx, z0: gz, nx, nz }; }
    c.imageSmoothingEnabled = false; c.drawImage(g.cv, ...P(g.x0, g.z0), g.nx * step * s, g.nz * step * s);
    // planner grid: inflated cells (a picture too, made again when the planner's grid is)
    const Pl = sim.planner; if (Pl.builtAt) { const N = Pl.N, cell = PLAN.cell;
      if (smPlan.at !== Pl.builtAt) { smPlan.at = Pl.builtAt; if (!smPlan.cv) smPlan.cv = document.createElement('canvas'); if (smPlan.cv.width !== N) smPlan.cv.width = smPlan.cv.height = N; const c2 = smPlan.cv.getContext('2d'), im = c2.createImageData(N, N), u = new Uint32Array(im.data.buffer);
        for (let k = 0; k < N * N; k++) if (Pl.block[k] >= 2) u[k] = 0x332828c8; c2.putImageData(im, 0, 0); }
      c.drawImage(smPlan.cv, ...P(Pl.ox, Pl.oz), N * cell * s, N * cell * s); }
    // seen obstacles
    for (const o of sim.perception.seen) { const [a, b] = P(o.x, o.z); c.strokeStyle = '#555'; c.lineWidth = 1; c.beginPath(); c.arc(a, b, Math.max(2, o.r * s), 0, 7); c.stroke(); }
    // lidar
    const hits = sim.perception.lidarHits; c.fillStyle = '#d0021b'; for (let i = 0; i < hits.length; i++) { const d = hits[i]; if (!isFinite(d)) continue; const a = r.heading + i / hits.length * Math.PI * 2; const [u, v] = P(r.x + Math.sin(a) * d, r.z + Math.cos(a) * d); c.fillRect(u - 1, v - 1, 2.5, 2.5); }
    // camera view wedge
    const half = Math.atan(Math.tan(CAM.fovV * Math.PI / 360) * CAM.w / CAM.h); c.fillStyle = 'rgba(0,120,255,0.07)'; c.beginPath(); c.moveTo(...P(r.x, r.z)); c.lineTo(...P(r.x + Math.sin(r.heading - half) * DET.maxRange, r.z + Math.cos(r.heading - half) * DET.maxRange)); c.lineTo(...P(r.x + Math.sin(r.heading + half) * DET.maxRange, r.z + Math.cos(r.heading + half) * DET.maxRange)); c.closePath(); c.fill();
    // radar
    for (const t of sim.perception.radarTargets) { const [a, b] = P(t.x, t.z); c.strokeStyle = '#7b2cbf'; c.lineWidth = 1.5; c.beginPath(); c.arc(a, b, 5, 0, 7); c.stroke(); c.beginPath(); c.moveTo(a, b); c.lineTo(a + t.vx * s, b + t.vz * s); c.stroke(); }
    // route, path, litter tracks
    if (sim.auto.mission) { c.strokeStyle = '#999'; c.setLineDash([4, 4]); c.lineWidth = 1; c.beginPath(); sim.auto.mission.route.pts.forEach((p, i) => i ? c.lineTo(...P(p[0], p[1])) : c.moveTo(...P(p[0], p[1]))); c.stroke(); c.setLineDash([]); }
    if (sim.auto.path) { c.strokeStyle = '#00a6d6'; c.lineWidth = 2.5; c.beginPath(); sim.auto.path.forEach((p, i) => i ? c.lineTo(...P(p[0], p[1])) : c.moveTo(...P(p[0], p[1]))); c.stroke(); }
    for (const T of sim.perception.tracks.values()) { if (T.false) continue; const [a, b] = P(T.item.x, T.item.z); c.fillStyle = T.confirmed ? (T.item.state === 'target' ? '#ffc400' : '#13a85a') : '#64a8e8'; c.fillRect(a - 3, b - 3, 6, 6); }
    // robot outline and arm reach
    c.save(); c.translate(...P(r.x, r.z)); c.rotate(-r.heading); c.strokeStyle = '#111'; c.lineWidth = 1.5; c.strokeRect(-r.width / 2 * s, -r.length / 2 * s, r.width * s, r.length * s);
    c.beginPath(); c.moveTo(0, 0); c.lineTo(0, r.length / 2 * s + 6); c.stroke(); c.strokeStyle = 'rgba(0,0,0,0.25)'; c.setLineDash([3, 3]); c.beginPath(); c.arc(0.315 * s, 0, 1.05 * s, -Math.PI / 2, Math.PI / 2); c.stroke(); c.restore();
    c.fillStyle = '#111'; c.font = `${11 * devicePixelRatio}px ui-monospace, Consolas, monospace`; c.fillText(`${span.toFixed(0)} m across · north up · red: lidar · purple: radar · shaded: planner keep-out · drag, wheel, double-click`, 6, H - 6);
  }
  const SURF_COL = { road: '#8e9196', gutter: '#a2a5a9', curb: '#c3c0ba', sidewalk: '#e6e3dc', crossing: '#d9d9d9', path: '#e3dccb', grass: '#cfe0bd', ground: '#d4d4cc', building: '#b5b0a8' };
  const SURF_PIX = Object.fromEntries(Object.entries(SURF_COL).map(([k, h]) => { const n = parseInt(h.slice(1), 16); return [k, (0xff000000 | (n & 255) << 16 | (n >> 8 & 255) << 8 | n >> 16) >>> 0]; })); // the same colours as pixels (0xAABBGGRR)
  // ---- the calculations panel ----
  const calc = $('#calcbody');
  function row(name, formula, value, cls = '') { return `<tr class="v ${cls}"><td>${name}</td><td>${value}</td></tr><tr class="f"><td colspan=2>${formula}</td></tr>`; }
  function updateCalc() {
    const r = robot, f = r.f, A = ASSUME, P = sim.perception, au = sim.auto; if (!f.m) return; const m = f.m;
    const picked = au.picks.filter(p => p.ok); const sorted = picked.filter(p => p.result); const tMission = au.mission ? (au.mission.endT ?? sim.t) - au.mission.startT : 0;
    const right = sorted.filter(p => p.result.right).length; const cyc = picked.filter(p => p.cycle).map(p => p.cycle); const cycAvg = cyc.length ? cyc.reduce((a, b) => a + b, 0) / cyc.length : 0;
    const pbase = Object.values(A.pBase).reduce((s, x) => s + x, 0); const eLeft = r.energy; const runtime = eLeft / Math.max(1, r.powerAvg);
    const missed = world.litter.filter(it => it.state === 'ground' && !it.confirmedAt && au.mission && passedBy(it)).length;
    const st = P.stats; const shareBoxed = st.framesWithItem ? st.trueBoxes / st.framesWithItem : 0; const shareOnLitter = st.trueBoxes + st.falseBoxes ? st.trueBoxes / (st.trueBoxes + st.falseBoxes) : 0;
    const tau = r.arm.torques(r.held?.mass || 0); const held = r.held; const gripF = held ? held.mass * G / (2 * A.gripMu) : 0;
    const kmh = Math.abs(r.v) * 3.6; const dStop = r.v * A.tReact + r.v * r.v / (2 * A.aBrake);
    const wh = r.energyUsed; const km = r.odometer / 1000;
    let h = `<table><thead><tr><th colspan=2>Drive · skid steer</th></tr></thead>`;
    h += row('mass', 'm = 40 kg + payload', `${fmt(m, 2)} kg`);
    h += row('speed', `v · ω`, `${fmt(r.v, 2)} m/s (${fmt(kmh, 1)} km/h) · ${fmt(r.w, 2)} rad/s`);
    h += row('wheel speeds', `v ± ω·T/2, T = ${fmt(r.T, 3)} m`, `L ${fmt(f.vL, 2)} · R ${fmt(f.vR, 2)} m/s`);
    h += row('wheel turn rate', `v / r, r = ${fmt(r.r, 4)} m`, `${fmt(Math.abs(r.v) / r.r * 60 / (2 * Math.PI), 0)} rpm`);
    h += row('rolling resistance', `C<sub>rr</sub>·m·g = ${A.crr}·${fmt(m, 1)}·9.81`, `${fmt(Math.abs(f.Froll), 1)} N`);
    h += row('accelerating', `m·a = ${fmt(m, 1)}·${fmt(r.a, 2)}`, `${fmt(f.Facc, 1)} N`);
    h += row('slope', `m·g·sin θ, grade ${fmt(f.grade * 100, 1)}%`, `${fmt(f.Fgrade, 1)} N`);
    h += row('turning scrub', `μ<sub>lat</sub>·m·g·L/4 = ${A.muLat}·${fmt(m, 1)}·9.81·${fmt(r.L, 3)}/4`, `${fmt(Math.abs(f.Mscrub), 1)} N·m`);
    h += row('side forces', `F/2 ± M/T`, `L ${fmt(f.FL, 1)} · R ${fmt(f.FR, 1)} N`);
    h += row('wheel torque', `F·r/2 per wheel`, `L ${fmt(f.tauWheel.L, 2)} · R ${fmt(f.tauWheel.R, 2)} N·m`);
    h += row('traction limit', `μ·g = ${A.muLong}·9.81`, `${fmt(f.aTrac, 2)} m/s² (using ${fmt(A.aMax, 1)})`);
    h += row('stopping distance', `v·t<sub>r</sub> + v²/(2a<sub>b</sub>), t<sub>r</sub>=${A.tReact} s, a<sub>b</sub>=${A.aBrake}`, `${fmt(dStop, 2)} m`);
    h += row('corner loads', 'm·g/4 + load transfer + spring', ['LF', 'RF', 'LB', 'RB'].map(c => `${c} ${fmt(f.loads[c], 0)}`).join(' · ') + ' N');
    h += `<tr><th colspan=2>Power · battery ${A.battWh} Wh (48 V × 20 Ah, assumed)</th></tr>`;
    h += row('drive', `(F<sub>L</sub>v<sub>L</sub> + F<sub>R</sub>v<sub>R</sub>)/η, η = ${A.etaDrive}`, `${fmt(f.Pdrive, 1)} W`);
    h += row('electronics', Object.entries(A.pBase).map(([k, v]) => `${k} ${v}`).join(' + '), `${pbase} W`);
    h += row('arm', '|τ·q̇|/η + holding', `${fmt(f.Parm, 1)} W`);
    h += row('solar', `G·A·η = ${fmt(env().irr, 0)}·${A.solarArea}·${A.solarEff} (sun ${fmt(sim.sunElev, 0)}°)`, `${fmt(f.Psolar, 1)} W`);
    h += row('net from battery', 'drive + electronics + arm − solar − charger', `${fmt(f.Pnet, 1)} W`);
    h += row('state of charge', `${fmt(eLeft, 0)} / ${A.battWh} Wh`, `${fmt(r.soc * 100, 1)}%`);
    h += row('energy per km', `${fmt(wh, 1)} Wh / ${fmt(km, 3)} km`, km > 0.01 ? `${fmt(wh / km, 0)} Wh/km` : '–');
    h += row('runtime left', `E / P̄, P̄ = ${fmt(r.powerAvg, 0)} W`, `${fmt(runtime, 1)} h (spec: ${SPEC.runtimeH} h)`, runtime < SPEC.runtimeH ? 'warn' : '');
    h += `<tr><th colspan=2>Perception</th></tr>`;
    h += row('camera', `${CAM.w}×${CAM.h}, ${CAM.fovV}° vertical, ${CAM.pitchDeg}° down, ${CAM.hz} Hz`, `frame ${P.frame}`);
    h += row('detector p(box)', `${DET.pTiny} + (${DET.pBig}−${DET.pTiny})·s(area 0.2%→5%) × material`, 'Base detection probabilities: 30% tiny, 67.1% large');
    h += row('boxed per frame', `${st.trueBoxes} boxes / ${st.framesWithItem} item-frames`, `${fmt(shareBoxed * 100, 1)}%`);
    h += row('boxes on litter', `${st.trueBoxes} / ${st.trueBoxes + st.falseBoxes}`, `${fmt(shareOnLitter * 100, 1)}% (measured 66.9%)`);
    h += row('confirmed tracks', `≥${DET.confirmHits} hits in ${DET.confirmOf} frames`, `${st.confirmed}`);
    h += row('lidar', `${LIDAR.rays} rays, ${LIDAR.range} m, ${LIDAR.height} m high, ${LIDAR.hz} Hz`, `${P.lidarHits.filter(isFinite).length} returns`);
    h += row('radar', `${RADAR.range} m, ±${RADAR.fov / 2}°`, `${P.radarTargets.length} moving · nearest ${P.radarTargets.length ? fmt(Math.min(...P.radarTargets.map(t => t.d)), 1) + ' m' : '–'}`);
    h += row('classifier', `right ${right}/${sorted.length}`, sorted.length ? `${fmt(right / sorted.length * 100, 1)}% (measured 82.5% on TACO)` : '–');
    h += row('confidence ≥ threshold', `threshold ${(au.threshold * 100).toFixed(0)}%`, `${sorted.filter(p => p.result.p >= au.threshold).length} sorted · ${sorted.filter(p => p.bin === 'review').length} to review`);
    h += row('missed (passed, never seen)', 'items within 2 m of the route behind the robot', `${missed}`);
    h += `<tr><th colspan=2>Planner · ${PLAN.size} m grid at ${PLAN.cell} m</th></tr>`;
    h += row('A*', `${sim.planner.stats.expanded} cells expanded of ${sim.planner.stats.cells}`, `${fmt(sim.planner.stats.ms, 1)} ms · ${sim.planner.stats.ok ? fmt(sim.planner.stats.len, 1) + ' m' : 'no path'}`);
    const pp = au.pp; if (pp && pp.vLimit) { const L = pp.vLimit; h += row('speed limit', `min(cap ${fmt(L.cap, 2)}, stop ${fmt(L.free, 2)}, goal ${fmt(L.goal, 2)}, curve ${fmt(L.curve, 2)})`, `${fmt(pp.v, 2)} m/s · ${pp.why}`); h += row('clear ahead (lidar)', `corridor ${fmt(r.width + 0.1, 2)} m wide`, `${fmt(pp.free + 0.35, 2)} m`); }
    h += row('inflation', `robot ${PLAN.robotR} + margin ${PLAN.margin} m; people moved ${PLAN.pedPredict} s ahead`, `${P.seen.size} obstacles seen`);
    h += `<tr><th colspan=2>Arm · 4 joints from the CAD</th></tr>`;
    h += row('joints q1..q4', 'shoulder roll, shoulder pitch, elbow, wrist', r.arm.q.map(v => fmt(v * 180 / Math.PI, 0) + '°').join(' · '));
    h += row('gravity torque', 'Σ (r × m g)·axis, masses assumed', tau.map(v => fmt(v, 2)).join(' · ') + ' N·m');
    h += row('claw', `opening ${fmt(r.arm.claw * 100, 0)}%`, held ? `${held.t.name} · ${fmt(held.mass * 1000, 0)} g · grip ≥ ${fmt(gripF, 2)} N (m g / 2μ)` : 'empty');
    h += row('step', au.robot.arm.plan ? au.robot.arm.plan.label : '–', au.robot.arm.plan ? `${fmt(au.robot.arm.plan.t, 1)} / ${fmt(au.robot.arm.plan.dur, 1)} s` : '');
    h += `<tr><th colspan=2>Bins · ${SPEC.capacityGal} gal total, ${SPEC.maxTrashLb} lb limit (slides)</th></tr>`;
    for (const b of BINS) { const B = r.bins[b]; h += row(b, `${fmt(B.vol, 1)} / ${fmt(r.capL[b], 1)} L`, `${fmt(B.vol / r.capL[b] * 100, 0)}% · ${fmt(B.mass * 1000, 0)} g · ${B.items.length} pcs · ${B.bagsLeft} bags left`, B.vol / r.capL[b] > 0.9 ? 'warn' : ''); }
    h += row('load', `${fmt(r.payload, 2)} kg of ${fmt(SPEC.maxTrashLb * 0.4536, 1)} kg`, `${fmt(r.payload / 0.4536, 1)} lb`);
    h += `<tr><th colspan=2>Mission</th></tr>`;
    h += row('state', au.manual ? 'manual' : au.paused ? 'paused' : au.state, `${au.sub || ''} ${au.lastWhy ? '· ' + au.lastWhy : ''}`);
    h += row('picked', `${picked.length} ok of ${au.picks.length} tries`, `${au.picks.length ? fmt(picked.length / au.picks.length * 100, 0) : 0}% grip success (assumed ${PICK.grip.rigid}/${PICK.grip.flat}/${PICK.grip.small})`);
    h += row('pieces per hour', `${picked.length} / ${fmt(tMission / 3600, 3)} h`, tMission > 60 ? `${fmt(picked.length / (tMission / 3600), 0)} (spec ${SPEC.ratePerHour})` : '–');
    h += row('pick cycle', 'stop, reach, grip, lift, classify, drop, stow', cycAvg ? `${fmt(cycAvg, 1)} s average` : '–');
    h += row('sorting', 'by true class · by local rules', sorted.length ? `${sorted.filter(p => p.correct).length}/${sorted.length} · ${sorted.filter(p => p.ruleOk).length}/${sorted.length}` : '–');
    h += row('distance', `odometer`, `${fmt(r.odometer, 1)} m · ${r.bumps} bumps`);
    h += row('litter left', `${world.litter.filter(i => i.state === 'ground').length} on the ground`, `${sim.dropped.length} at drop zone · ${sim.bags.length} bags at the collection point`);
    h += `<tr><th colspan=2>Simulation</th></tr>`;
    h += row('time', `${sim.speed}× · ${sim.stepsLast || 0} physics steps a frame at 120 Hz`, `${fmt(sim.t, 1)} s · ${fmt(sim.fps, 0)} fps`);
    h += `</table>` + SOURCES; calc.innerHTML = h;
  }
  const env = () => ({ irr: irradiance() });
  const li = (a, b) => `<li><span>${a}</span><b>${b}</b></li>`;
  const SOURCES = `<div class="src"><h5>From LitterBot's documents</h5><ul>${li('length', SPEC.lengthIn + ' in (slides); CAD scaled ×' + rig.dims.scale.toFixed(2) + ' to match')}${li('bins', '4: trash, recycling, compost, review (doc)')}${li('capacity', SPEC.capacityGal + ' gal, ' + SPEC.maxTrashLb + ' lb (slides)')}${li('runtime', SPEC.runtimeH + ' h per charge (doc)')}${li('rate', SPEC.ratePerHour + ' pieces per hour (slides)')}${li('confidence threshold', '80% (doc), 90% (script)')}${li('sensors', 'camera, lidar, radar (doc)')}</ul>` +
    `<h5>From LitterBot's measured models (<a href="https://github.com/leonzcode/litterbot-ai#results" target="_blank" rel="noopener">litterbot-ai results</a>)</h5><ul>${li('classifier', '82.5% on TACO crops; per class: ' + Object.entries(CLASS_ACC).map(([k, v]) => k.split(' ')[0] + ' ' + (v * 100).toFixed(0) + '%' + (CLASS_ACC_SRC[k] ? '*' : '')).join(', '))}${li('calibration', 'said ≥90%: 97.1% right · 80–90: 83.2% · 70–80: 79.7% · 50–70: 65.5% · <50: 54.7% (1070 pictures)')}${li('detector', '52.5% of pieces found, 66.9% of boxes right. The simulator uses approximate detection probabilities ranging from 30% for tiny items to 67.1% for larger items before adjusting for material.')}${li('timing', 'detector 0.10 s per photo, classifier 0.3 s per crop (CPU)')}</ul><p class="note">* no or one test crop for that class: assumed.</p>` +
    `<h5>From the CAD model</h5><ul>${li('wheels', 'r ' + (rig.dims.wheelR * 1000).toFixed(0) + ' mm, track ' + rig.dims.track.toFixed(3) + ' m, wheelbase ' + rig.dims.wheelbase.toFixed(3) + ' m')}${li('size', rig.dims.length.toFixed(2) + ' × ' + rig.dims.width.toFixed(2) + ' × ' + rig.dims.height.toFixed(2) + ' m')}${li('arm', '4 joints: shoulder roll, shoulder pitch, elbow, wrist roll; parallel claw')}${li('bin openings', Object.entries(BIN_BOX).map(([k, B]) => k + ' ' + ((B.x1 - B.x0) * 100).toFixed(0) + '×' + ((B.z1 - B.z0) * 100).toFixed(0) + ' cm').join(', '))}</ul>` +
    `<h5>Assumed (not in the documents)</h5><ul>${li('empty mass', ASSUME.massEmpty + ' kg')}${li('battery', ASSUME.battWh + ' Wh')}${li('speeds', 'cruise ' + ASSUME.vCruise + ', top ' + ASSUME.vMax + ', approach ' + ASSUME.vApproach + ' m/s')}${li('accel / brake', ASSUME.aMax + ' / ' + ASSUME.aBrake + ' m/s²')}${li('rolling resistance', 'C_rr ' + ASSUME.crr)}${li('tyre grip', 'μ ' + ASSUME.muLong + ' along, ' + ASSUME.muLat + ' sideways')}${li('drive efficiency', ASSUME.etaDrive)}${li('electronics', Object.values(ASSUME.pBase).reduce((a, b) => a + b, 0) + ' W')}${li('solar', ASSUME.solarArea + ' m² at ' + (ASSUME.solarEff * 100) + '%, clearness ' + ASSUME.clearness)}${li('arm', 'link masses ' + Object.values(ASSUME.armMass).join(' / ') + ' kg, ' + ASSUME.jointSpeed + ' rad/s')}${li('grip success', 'rigid ' + PICK.grip.rigid + ', flat ' + PICK.grip.flat + ', small ' + PICK.grip.small + ', edge ' + PICK.grip.edge)}${li('claw opening', (robot.arm.padGap[robot.arm.padGap.length - 1] * 100).toFixed(1) + ' cm between the pads (measured on the CAD jaws)')}${li('claw grip pads', 'rubber pads 1.8 cm thick on the inner edge of each finger (the CAD jaws are flat plates that meet at their tabs while the fingers are still 3.7 cm apart)')}${li('bin dividers', 'carried from 0.563 m down to the tub floor at 0.296 m (the CAD dividers stop short); trash / review split of the front cell')}${li('bag change', ASSUME.seal + ' + ' + ASSUME.dispense + ' + ' + ASSUME.newBag + ' s')}${li('detection frames', 'each frame drawn on its own; a box needs 3 hits in 8 frames to be confirmed')}${li('looking closer', 'boxed but unconfirmed litter: slow to ' + ASSUME.vApproach + ' m/s and stop up to ' + PICK.lookFor + ' s near it')}${li('arm clearance', 'every arm move kept ' + (1).toFixed(0) + ' cm or more off the CAD body (voxel check)')}${li('litter mix', 'shares by type in litter.js')}</ul></div>`;
  function passedBy(it) { const m = sim.auto.mission; if (!m) return false; const n = m.route.pts.length; const k = (m.ri - m.startRi + n) % n + m.laps * n; if (k < 5) return false;
    for (let j = 0; j < Math.min(k, n); j += 2) { const p = m.route.pts[(m.startRi + j) % n]; if (Math.hypot(p[0] - it.x, p[1] - it.z) < 2) return j < k - 6; } return false; }
  function drawLog() { $('#log').innerHTML = sim.logs.slice(0, 40).map(l => `<div><span>${fmtT(l.t)}</span> ${l.m}</div>`).join(''); }
  const fmtT = (t) => { const m = Math.floor(t / 60), s = Math.floor(t % 60); return `${String(m).padStart(2, '0')}:${String(s).padStart(2, '0')}`; };
  function updateStatus() {
    const r = robot; const items = [...P2()];
    $('#status').innerHTML = `<b>${sim.auto.manual ? 'MANUAL' : sim.auto.paused ? 'PAUSED' : sim.auto.state.toUpperCase()}</b> ${sim.auto.sub || ''} · ${fmt(r.v, 2)} m/s · battery ${fmt(r.soc * 100, 0)}% · t = ${fmtT(sim.t)} · ${sim.clock().toLocaleTimeString([], { hour: 'numeric', minute: '2-digit', timeZone: sim.tz })} · ${world.kind === 'osm' || world.earth ? (world.info.Place || 'real map') : 'generated street, seed ' + sim.seed}`;
    $('#tracks').innerHTML = items.length ? items.map(T => `<div class="trk ${T.confirmed ? 'c' : ''}"><span>${T.cls ? T.cls.top : '?'}</span><i><u style="width:${(T.cls ? T.cls.p : 0) * 100}%"></u></i><b>${T.cls ? (T.cls.p * 100).toFixed(0) + '%' : ''}</b><em>det ${T.score.toFixed(2)} · ${fmt(T.dist, 1)} m${T.item.state === 'target' ? ' · target' : ''}</em></div>`).join('') : '<p>No litter in view.</p>';
  }
  function* P2() { for (const T of sim.perception.tracks.values()) if (!T.false && T.box) yield T; }
  // ---- go ----
  $('#loading').remove(); document.body.classList.add('ready');
  for (const [k, v] of Object.entries(world.info)) $('#worldinfo').insertAdjacentHTML('beforeend', `<span>${k}: <b>${v}</b></span>`);
  if (sim.mapError) sim.log('Real map failed: ' + sim.mapError);
  sim.log(`Ready. ${world.litter.length} pieces of litter on ${world.routes[0].length.toFixed(0)} m of route. Press "Send out" in the app.`);
  if (Q.get('auto')) sim.auto.start(0);
  requestAnimationFrame(frame);
}
function indexWorld(world) {
  world.obsGrid = new Grid(4); for (const o of world.obstacles) if (!o.dyn) world.obsGrid.add(o, o.x, o.z, o.r);
  world.wallGrid = new Grid(6); for (const s of world.segments) { const mx = (s[0] + s[2]) / 2, mz = (s[1] + s[3]) / 2; world.wallGrid.add(s, mx, mz, Math.hypot(s[2] - s[0], s[3] - s[1]) / 2); }
  indexLitter(world);
}
function indexLitter(world) { world.litterGrid = new Grid(4); for (const it of world.litter) if (it.state === 'ground') world.litterGrid.add(it, it.x, it.z, 0); }
boot().catch(e => { console.error(e); say('Could not start: ' + e.message); $('#loading')?.classList.add('failed'); });
