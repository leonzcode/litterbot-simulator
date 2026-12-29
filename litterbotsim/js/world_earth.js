// The "real map" world, built and drawn by Earth Drive's own code (public/car/js, imported at the stamp /car uses,
// ?v=54): the open world's terrain under the Esri satellite picture, the OpenStreetMap roads with their kerbs,
// pavements, markings and crossings, the generated buildings with their facades and roofs, street furniture, trees,
// street name signs, parked cars, bridges, water, the sky and the weather, Earth Drive's traffic and its pedestrians,
// all as /car draws them. This file sets those modules up as /car's main.js and drive.js do (drive.js's own methods
// run on a stand-in "drive" that has no car, camera rig, HUD or keys) and reads back what the robot simulator needs,
// with world_osm.js's interface: a 0.25 m raster of surfaces read from the roads module's own surfaceAt, obstacles and
// walls from the car's collision world, a route round the block on the pavements, a dock, litter and things in the way.
// Frame: Earth Drive's, local metres at the picked point, x east, y up, z south (the simulator's too). Heights are
// real: the ground at the picked point is y 0, the streets go up and down with the terrain.
import * as THREE from 'three';
import { setOrigin, frame, toLocal, toLatLon, project, unproject } from '/car/js/geo.js?v=54';
import { World } from '/car/js/world.js?v=54';
import { syncBaked, bakedUniforms, makeDetail } from '/car/js/baked.js?v=54';
import { Sky, tidyCasters, hideShadowOnly, wrapShadowPass, steadySpots } from '/car/js/sky.js?v=54';
import { Drive } from '/car/js/drive.js?v=54';
import { CompileGate } from '/car/js/gate.js?v=54';
import { Weather } from '/car/js/weather.js?v=54';
import { quality } from '/car/js/quality.js?v=54';
import { setupPerf } from '/car/js/perf.js?v=54';
import { Collide } from '/car/js/collide.js?v=54';
import { StreetSigns } from '/car/js/streetsigns.js?v=54';
import * as SIG from '/car/js/signals.js?v=54';
import { rng, resample, polyLength, Grid, clamp, overpassSlow } from './util.js?v=13';
import { makeItem, pickType, TYPES } from './litter.js?v=13';
import { buildDockSite } from './station.js?v=13'; // (station)
import { campusAt } from './campus/places.js?v=13'; // (campus) MIT and Columbia, modelled by hand

const Q = new URLSearchParams(location.search), TRACE = Q.has('trace');
const sleep = (ms) => new Promise(r => setTimeout(r, ms));
const CELL = 0.25, INV = 4, CURB_H = 0.15;
const CACHE = 'lbsim-osm-v1';
const IMAGERY = 'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/';

// raster codes (world_osm.js's, plus STEP and DRIVE), and which wins where two overlap
const GROUND = 0, BUILDING = 1, ROAD = 2, GUTTER = 3, CURBC = 4, WALK = 5, CROSS = 6, PATH = 7, GRASS = 8, WATER = 9, PARKING = 10, SERVICE = 11, VERGE = 12, STEP = 13, DRIVE = 14, FENCE = 15;
const NCODE = 16;
const PRI = Uint8Array.of(0, 75, 60, 59, 50, 40, 80, 30, 10, 12, 15, 20, 9, 45, 58, 70);
// one object per kind of surface; its height is set at each call (read it at once)
const S = (kind, drivable, extra) => Object.assign({ kind, h: 0, drivable, d: 0 }, extra);
const SURF = [S('ground', false), S('building', false), S('road', false), S('gutter', false), S('curb', false), S('sidewalk', true),
  S('crossing', true), S('path', true), S('grass', true, { cost: 3 }), S('ground', false, { water: true }), S('ground', false, { parking: true }),
  S('road', false, { service: true }), null, S('ground', false, { step: true }), S('crossing', true, { cost: 4, service: true })];
SURF[VERGE] = SURF[GRASS]; SURF[FENCE] = S('wall', false, { fence: true });
const OUTS = S('ground', false, { outside: true });
const flags = (list) => { const a = new Uint8Array(NCODE); for (const c of list) a[c] = 1; return a; };
// (a step's one-cell line is no plot to loop round: a loop round one ran along a pavement and back along the grass
// below it, two legs a few metres apart that the robot's progress along the route took one for the other)
const DRIVEOK = flags([WALK, CROSS, PATH, GRASS, VERGE, DRIVE]), SOLID = flags([BUILDING, GROUND, WATER, PARKING]);
const LITTER_OK = flags([GUTTER, WALK, PATH, GRASS, VERGE, CROSS]), KEEP = flags([WALK, CROSS, DRIVE]);
// colours of the sensor and phone maps' raster (under the satellite picture)
const RGB = [0x8e8a7c, 0xb8b2a8, 0x55585c, 0x4c4f53, 0xa9a6a0, 0xc9c5bc, 0x55585c, 0xbdb39f, 0x8fae6b, 0x5b8db8, 0x6b6e71, 0x606367, 0x93ab6c, 0x8e8a7c, 0x6b6e71, 0x3d3f42];
const FOOTW = { footway: 2, path: 1.6, pedestrian: 4, cycleway: 2, bridleway: 1.6, track: 2.5 };
const GREEN = /^landuse:(grass|meadow|village_green|recreation_ground|cemetery|allotments|flowerbed|greenfield|orchard)$/;
// OpenStreetMap point kinds (osm.js) by name, to name the car's collision circles
const POINT_NAME = { fire_hydrant: 'fire hydrant', street_lamp: 'lamp post', traffic_signals: 'traffic signal', stop: 'stop sign', give_way: 'give way sign', bench: 'bench', waste_basket: 'public bin', bus_stop: 'bus stop', tree: 'tree', post_box: 'post box', bollard: 'bollard', recycling: 'recycling container', bicycle_parking: 'bike rack' };

const num = (v) => { if (v == null) return null; const m = /^\s*(-?[\d.]+)\s*(m|ft|')?/.exec(String(v)); if (!m) return null; const x = parseFloat(m[1]); return isFinite(x) ? (m[2] && m[2] !== 'm' ? x * 0.3048 : x) : null; };
const shoelace = (r) => { let a = 0; for (let i = 0, n = r.length; i < n; i++) { const p = r[i], q = r[(i + 1) % n]; a += p[0] * q[1] - q[0] * p[1]; } return a / 2; };
// countries that measure speed in miles an hour (drive.js's boxes: the speed limit signs)
function usesMph(lat, lon) {
  if (lat > 24 && lat < 50 && lon > -125 && lon < -66) return true;
  if (lat > 51 && lat < 72 && lon > -170 && lon < -129) return true;
  if (lat > 18.8 && lat < 22.4 && lon > -160.5 && lon < -154.7) return true;
  if (lat > 49.8 && lat < 61 && lon > -8.7 && lon < 2) return !(lon < -5.9 && lat < 55.4 && lat > 51.3 && lon > -10.6 && !(lat > 54 && lon > -8.2 && lon < -5.4));
  return false;
}
// one row of the exact squared Euclidean distance transform (Felzenszwalb and Huttenlocher)
function dt1(f, d, v, z, n) {
  let k = 0; v[0] = 0; z[0] = -1e20; z[1] = 1e20;
  for (let q = 1; q < n; q++) { let s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k]);
    while (s <= z[k]) { k--; s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k]); }
    k++; v[k] = q; z[k] = s; z[k + 1] = 1e20; }
  k = 0; for (let q = 0; q < n; q++) { while (z[k + 1] < q) k++; const r = q - v[k]; d[q] = r * r + f[v[k]]; }
}
async function cacheGet(key) { try { const c = await caches.open(CACHE); const r = await c.match(key); return r ? await r.text() : null; } catch (e) { return null; } }
async function cachePut(key, text) { try { const c = await caches.open(CACHE); await c.put(key, new Response(text, { headers: { 'content-type': 'application/json' } })); } catch (e) { /* fine */ } }
// a short place name from Nominatim (optional; a generic request, cached; the same key as world_osm.js)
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

// ======================================================================================================================
// The renderer, scene, sky, weather and Earth Drive's stand-in drive, as /car's main.js sets them up. Called by the
// simulator's main.js instead of making its own renderer when a real place is asked for.
// The simulator is about the robot, and it draws the street twice (for the screen and for the robot's camera) beside
// its own work: about half of Earth Drive's people and cars, with only drivers in the cars (this page's own copy of the
// settings; Earth Drive keeps its own).
for (const [tier, own] of Object.entries({ high: { traffic: 12, trafficSpacing: 1.6, peds: 16, occupants: 1, occupantReach: 24 }, medium: { traffic: 8, trafficSpacing: 1.8, peds: 10, occupants: 1, occupantReach: 18 } })) if (quality.PARAMS && quality.PARAMS[tier]) Object.assign(quality.PARAMS[tier], own);
// and the streets, buildings and trees out to 420 m (Earth Drive: 650): the robot's map reaches 283 m at its corners, and
// building the rest was about half of the wait
for (const tier of ['high', 'medium', 'low']) if (quality.PARAMS && quality.PARAMS[tier]) quality.PARAMS[tier].area = Math.min(quality.PARAMS[tier].area || 1, 0.65);
export function setupView(view, opts = {}) {
  // depth: reversed where the browser has EXT_clip_control, else logarithmic (car main.js)
  const clip = (() => { try { const c = document.createElement('canvas'), gl = c.getContext('webgl2'); try { quality.probe(gl); } catch (e) {} const ok = !!(gl && gl.getExtension('EXT_clip_control')); const lose = gl && gl.getExtension('WEBGL_lose_context'); if (lose) lose.loseContext(); return ok; } catch (e) { return false; } })();
  const RZ = Q.get('rz') === '1' || (Q.get('rz') !== '0' && clip);
  const renderer = new THREE.WebGLRenderer({ antialias: quality.p.antialias !== false, logarithmicDepthBuffer: !RZ, reversedDepthBuffer: RZ, powerPreference: 'high-performance', preserveDrawingBuffer: !!opts.test });
  if (RZ && renderer.capabilities.reversedDepthBuffer) { const gl = renderer.getContext(), po = gl.polygonOffset.bind(gl); gl.polygonOffset = (f, u) => po(-f, -u); }
  quality.lock();
  renderer.setPixelRatio(Math.min(devicePixelRatio, Q.has('pr') ? +Q.get('pr') : quality.p.prStart || 1.5));
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.NeutralToneMapping; renderer.toneMappingExposure = 0.9;
  renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.debug.checkShaderErrors = Q.has('debug');
  try { renderer.capabilities.getMaxAnisotropy(); } catch (e) {}
  view.appendChild(renderer.domElement); renderer.setSize(Math.round(innerWidth * 0.6), Math.round(innerHeight * 0.55), false); // about the view's size, for the tiles asked for while loading
  const scene = new THREE.Scene();
  // (the simulator's view camera: its near plane for close looks at the robot, Earth Drive's reach)
  const camera = new THREE.PerspectiveCamera(45, 1, 0.05, 200000);
  camera.position.set(0, 300, 200); camera.lookAt(0, 0, 0); scene.add(camera);
  const gate = new CompileGate(renderer, scene, camera);
  const sky = new Sky(renderer, scene);
  wrapShadowPass(renderer);
  bakedUniforms.uDetail.value = makeDetail(); bakedUniforms.uDetailOn.value = 1;
  const world = new World(renderer, scene, camera);
  const G = window.__car = { THREE, renderer, scene, camera, world, sky, frame, toLocal, toLatLon, setOrigin, state: 'boot', mods: {}, quality, keys: new Set(), litterbot: true };
  G.steadySpots = () => { const D = G.drive; steadySpots(scene, D && D.mods && D.mods.cars && D.mods.cars.BEAMS, null); };
  steadySpots(scene, null, null);
  G.gate = gate;
  if (!Q.has('noweather')) { try { G.weather = new Weather(G); } catch (e) { console.warn('weather', e); } }
  const D = G.drive = makeHost(G);
  try { setupPerf(G); } catch (e) { console.warn('perf setup', e); }
  G.pixelRatio = () => renderer.getPixelRatio();

  const E = { renderer, scene, camera, G, host: D, world: null, frames: 0, mainLoop: false };
  // while the world loads (the simulator's own loop has not started): the terrain's tiles and the compile gate
  const pump = () => { if (E.mainLoop) return; requestAnimationFrame(pump); try { world.update(); G.steadySpots(); gate.flush(); } catch (e) { console.warn('earth pump', e); } };
  requestAnimationFrame(pump);
  // every frame before the simulator draws: what Earth Drive's main loop and drive.update do round a draw
  E.frame = (real, robot) => {
    E.mainLoop = true;
    const W = E.world;
    try { if (W && W.frame) W.frame(real, robot, camera); } catch (e) { if (!E.err || performance.now() - E.err > 3000) { console.warn('earth frame', e); E.err = performance.now(); } }
    sky.update(camera, robot ? D.onfoot.pos : camera.position);
    world.update();
    bakedUniforms.uCamPos.value.copy(camera.position);
    // the sun's shadows are drawn on every second frame (the robot moves about a centimetre a frame at most); between, the
    // last ones are used with the place they were drawn for
    E.shadowNow = E.frames % 2 === 0 || E.frames < 30;
    if (E.shadowNow) { if (sky.sun.castShadow) { sky.sun.updateMatrixWorld(); sky.sun.target.updateMatrixWorld(); sky.sun.shadow.updateMatrices(sky.sun); } syncBaked(sky.sun); }
    G.steadySpots(); gate.flush();
    if (E.frames % 30 === 0) tidyCasters(scene);
    E.frames++; G.frames = E.frames;
    if (G.perf && G.perf.frame) { try { G.perf.frame(); } catch (e) {} }
  };
  E.render = (cam) => {
    G.steadySpots(); renderer.shadowMap.autoUpdate = E.shadowNow !== false; farTicks(scene, cam);
    // the view camera under the ground: the pavements and kerbs are drawn from both sides and would hide the robot from
    // below, so the streets are left out of this draw (the terrain is only drawn from above anyway)
    const W = E.world, low = W && cam.position.y < W.heightAt(cam.position.x, cam.position.z) ? E.streets || (E.streets = ['roads', 'kerb ramps'].map(n => scene.getObjectByName(n)).filter(Boolean)) : [], on = low.filter(o => o.visible);
    hideShadowOnly(true); for (const o of on) o.visible = false;
    try { renderer.render(scene, cam); } finally { hideShadowOnly(false); for (const o of on) o.visible = true; }
  };
  // The robot's camera picture (perception.js) drawn with the same tone mapping and output as the screen: three.js
  // draws a plain render target linear and without tone mapping, which needs every shader built again (and came out
  // dark). Marked as an XR target, three gives it the screen's tone mapping and its own colour space (sRGB, stored in
  // plain RGBA8 so the bytes read back are the screen's). The sun's shadow map drawn for the frame is reused.
  E.wrapPerception = (P, Wd) => {
    const rt = P.rt; rt.isXRRenderTarget = true; rt.texture.colorSpace = THREE.SRGBColorSpace; rt.texture.internalFormat = 'RGBA8';
    const rp = P.renderPicture.bind(P), cp = new THREE.Vector3();
    P.renderPicture = (o) => {
      const au = renderer.shadowMap.autoUpdate; cp.copy(bakedUniforms.uCamPos.value);
      P.camPose(); bakedUniforms.uCamPos.value.copy(P.cam.position);
      renderer.shadowMap.autoUpdate = false; hideShadowOnly(true);
      try { rp(o); } finally { hideShadowOnly(false); renderer.shadowMap.autoUpdate = au; bakedUniforms.uCamPos.value.copy(cp); }
    };
    // (perception.drawMask projects the picture onto the planes y = 0.15 and y = 0, the generated street's levels; here
    // the ground is real, so the camera and the surfaces are taken relative to the ground under the robot)
    const dm = P.drawMask && P.drawMask.bind(P);
    if (dm) P.drawMask = (c) => {
      const r = P.robot, g = Wd.heightAt(r.x, r.z) - CURB_H, sa = Wd.surfaceAt, tmp = {};
      P.cam.position.y -= g; P.cam.updateMatrixWorld(true);
      Wd.surfaceAt = (x, z) => { const s = sa(x, z); Object.assign(tmp, s); tmp.h = s.h - g; return tmp; };
      try { dm(c); } finally { Wd.surfaceAt = sa; P.cam.position.y += g; P.cam.updateMatrixWorld(true); }
    };
  };
  return E;
}

// People and cars that are far off or out of sight have their many parts (a person has about ninety bones and meshes) put
// in place every fourth frame, in turn, instead of every frame; near ones and cars in view every frame as before.
const _fr = new THREE.Frustum(), _fm = new THREE.Matrix4(), _fs = new THREE.Sphere(), _fc = new THREE.Vector3(); let tick = 0;
function farTicks(scene, cam) {
  tick++; cam.updateMatrixWorld(); _fc.setFromMatrixPosition(cam.matrixWorld); _fr.setFromProjectionMatrix(_fm.multiplyMatrices(cam.projectionMatrix, _fm.copy(cam.matrixWorld).invert()));
  for (const g of scene.children) { if (g.farTicks || (g.name !== 'pedestrians' && g.name !== 'traffic')) continue; g.farTicks = true; const car = g.name === 'traffic';
    g.updateMatrixWorld = function (force) {
      if (this.matrixAutoUpdate) this.updateMatrix(); if (this.matrixWorldNeedsUpdate || force) { this.matrixWorld.copy(this.matrix); this.matrixWorldNeedsUpdate = false; }
      for (let i = 0; i < this.children.length; i++) { const c = this.children[i], d = c.position.distanceTo(_fc); _fs.center.copy(c.position); _fs.radius = car ? 6 : 2.5;
        if (force || d < 14 || (i + tick) % 4 === 0 || (d < (car ? 400 : 30) && _fr.intersectsSphere(_fs))) c.updateMatrixWorld(force); } }; }
}

// Earth Drive's Drive without its constructor: no car, no camera rig, no HUD, no keys, no sound. Its own methods
// (fetchArea, buildArea, ground, compileScene, settle, waitGround, makeTraffic...) run on it unchanged. The person "on
// foot" is the robot: the pedestrians gather round it and step aside for it, as they do for a player on foot.
function makeHost(G) {
  const D = Object.create(Drive.prototype);
  Object.assign(D, { G, world: G.world, scene: G.scene, camera: G.camera, collide: new Collide(), cam: { introT: 0, ready: true }, acc: 0, car: null, active: false,
    mods: {}, signal: 0, headlights: false, lookBack: false, inputSteer: 0, cells: new Set(), carId: null, keys: G.keys, sound: null, skids: null,
    signs: new StreetSigns(G.scene), events: new THREE.EventDispatcher(), dirty: null, dirtyT: 0, mph: false, holdRender: true, holdSince: performance.now(), mode: 'open' });
  const pos = new THREE.Vector3();
  D.onfoot = { active: true, mode: 'foot', pos, vel: { x: 0, z: 0 }, parked: null, camOwned: false, robot: null,
    focus() { return pos; }, heading() { return this.robot ? (180 - this.robot.heading * 180 / Math.PI + 360) % 360 : 0; }, reset() {}, key() { return false; } };
  // the modules a drive uses (drive.js loadMods, without the player's car, flight, trailers, on-foot player and the rest)
  D.loadMods = async function () {
    const imp = p => import(p).catch(e => { console.warn('module missing or broken', p, e.message); return null; });
    const [cars, osm, roads, props, buildings, trees, traffic, imagery] = await Promise.all(['cars', 'osm', 'roads', 'props', 'buildings', 'trees', 'traffic', 'imagery'].map(n => imp('/car/js/' + n + '.js?v=54')));
    Object.assign(this.mods, { cars, osm, roads, props, buildings, trees, traffic, imagery });
    if (this.G.weather && this.G.weather.attach) { try { this.G.weather.attach(this); } catch (e) { console.warn('weather attach', e); } }
    // the street photo cars and glass reflect (drive.js)
    if (cars && cars.makeEnvironment && !this.carEnvP) this.carEnvP = this.envPrograms().then(() => cars.makeEnvironment(this.G.renderer)).then(t => (this.G.weather && this.G.weather.wrapEnv ? this.G.weather.wrapEnv(t) : t)).then(t => { this.carEnv = t; const M = this.bldgObj && this.bldgObj.material; if (M) { if (this.G.perf && this.G.perf.swapEnv) this.G.perf.swapEnv(M, t); else { M.envMap = t; M.needsUpdate = true; } } return t; }).catch(() => null);
    const ov = Q.get('overpass');
    if (ov && osm && osm.setFetcher) osm.setFetcher(q => fetch(ov + '?data=' + encodeURIComponent(q)).then(r => { if (!r.ok) throw new Error('overpass ' + r.status); return r.json(); }));
    this.G.mods = this.mods;
  };
  return D;
}

// /car main.js startWorld for the open world
async function startWorld(G, lat, lon) {
  const world = G.world;
  setOrigin(lat, lon, 0);
  await world.start('open', lat, lon, null);
  const e = world.heights.at(lat, lon) || 0;
  setOrigin(lat, lon, e);
  world.tiles.group.matrix.copy(frame.ecefToLocal); world.tiles.group.matrixWorldNeedsUpdate = true;
  // nothing is drawn while the place loads, so the tiles' place on the Earth has to be put through by hand: without it
  // they were looked for from the middle of the planet and none was fetched until the simulator was on the screen
  world.tiles.group.updateMatrixWorld(true);
  G.state = 'world'; G.mode = 'open';
}

// a point and its normal along one of the roads module's edges (roads.js at())
function edgeAt(e, s) {
  const ps = e.ps, n = ps.length; s = clamp(s, 0, e.len || ps[n - 1]);
  let lo = 0, hi = n - 1; while (hi - lo > 1) { const m = (lo + hi) >> 1; if (ps[m] <= s) lo = m; else hi = m; }
  const L = ps[hi] - ps[lo], t = L > 1e-6 ? (s - ps[lo]) / L : 0, dx = e.px[hi] - e.px[lo], dz = e.pz[hi] - e.pz[lo], l = Math.hypot(dx, dz) || 1;
  return { x: e.px[lo] + dx * t, z: e.pz[lo] + dz * t, nx: -dz / l, nz: dx / l };
}

// ======================================================================================================================
export async function makeEarthWorld(lat, lon, seed, opts = {}, say = () => {}, E) {
  const T0 = performance.now(), times = {}, mark = k => { times[k] = Math.round(performance.now() - T0); if (TRACE) console.debug('[lb] ' + k + ' ' + times[k] + ' ms'); };
  const D = E.host, G = E.G, R3 = E.renderer, scene = E.scene, camera = E.camera;
  const RAD = opts.radius ?? 200, Rn = rng(seed);
  const noTraffic = Q.has('notraffic'), noPeds = Q.has('nopeds');
  G.gate.fast = true; D.holdRender = true; D.holdSince = performance.now();
  // (campus) a point on a campus that has been modelled by hand: its ground, buildings and walks take the place of the
  // generated ones, and its streets come from its own saved map (campus/earth.js)
  let CW = null; if (campusAt(lat, lon) && !Q.has('nocampus')) { try { CW = (await import('./campus/earth.js?v=13')).CampusEarth.at(lat, lon, G, !!(quality.low)); } catch (e) { console.warn('campus', e); } }
  const namePr = opts.placeName === false ? Promise.resolve(null) : CW ? Promise.resolve(CW.name) : placeName(lat, lon);
  say('Loading Earth Drive (leonzhao.dev/car)');
  await D.loadMods(); mark('mods');
  setOrigin(lat, lon, 0); D.origin = { lat, lon }; D.mph = usesMph(lat, lon);
  const C = D.mods.cars, TM = D.mods.traffic;
  // the traffic's car models and the pedestrians' people, fetched while the world loads (drive.start)
  const tIds = !noTraffic && TM && TM.regionModels ? TM.regionModels(C) : [];
  const warm = C && tIds.length ? Promise.all(tIds.map(id => C.loadCar(id, { npc: true }).catch(() => null))) : null;
  const trafPre = warm && TM.preloadRigs ? Promise.all([warm, D.carEnvP]).then(() => TM.preloadRigs({ cars: C, renderer: R3, camera, scene, carEnv: D.carEnv })).catch(e => console.warn('traffic preload', e)) : null;
  if (D.mods.props && D.mods.props.preload) D.mods.props.preload().catch(e => console.warn('props preload', e));
  // the streets, from both sources at once. OpenStreetMap's own server (Overpass) has the most detail but often takes ten
  // seconds or never answers; the vector tiles take about one. The area is built once (the robot's map is read from it),
  // so Overpass gets 3 s, and none at all for a day after it did not answer in time (overpassSlow).
  if (CW) { say('Loading the campus'); try { await CW.ready; mark('campus'); } catch (e) { console.warn('campus: using the ordinary map', e); CW = null; } }
  const O = D.mods.osm, ovWait = CW ? 20000 : Q.has('ovwait') ? +Q.get('ovwait') : overpassSlow() ? 0 : 3000;
  const rOv = 650 * ((G.quality && G.quality.p.area) || 1), real = O && O.load && ovWait > 0 ? (CW ? CW.load(O, lat, lon, rOv) : O.load(lat, lon, rOv)) : null; if (real) real.catch(() => {});
  const timely = real ? Promise.race([real.then(d => { times.overpass = Math.round(performance.now() - T0); return d; }), sleep(ovWait).then(() => { throw new Error('the street server did not answer in time: using the map tiles'); })]) : Promise.reject(new Error('street server skipped'));
  timely.catch(() => { times.overpass = real ? 'slow' : 'skipped'; if (real) overpassSlow(true); });
  D.mods.osm = { ...O, load: () => timely }; const dataP = D.fetchArea(0, 0, true); D.mods.osm = O; // (fetchArea takes the module as it starts)
  // pictures sent to the graphics card a few a frame all through the load, not in one go at its end (drive.start)
  let texStop = false; if (D.sendTextures && D.loadRoots) D.sendTextures(() => D.loadRoots(), { capMs: 90000, budget: 8, until: () => texStop }).catch(e => console.warn('textures', e));
  const pedsP = noPeds ? Promise.resolve() : import('/car/js/peds.js?v=54').then(PD => { if (PD && PD.Peds) { D.peds = new PD.Peds(D); D.peds.bubbles.get = () => null; return D.peds.prepare(); } }).catch(e => { console.warn('peds', e); D.peds = null; });
  say('Loading the ground and the satellite picture');
  await startWorld(G, lat, lon); mark('world');
  if (CW) { CW.install(); CW.built = CW.build(say, R3); CW.built.then(() => mark('campus built'), () => {}); D.mods = CW.mods(D.mods); }
  // while the streets come and are built, the view goes round: from above first, then straight down on the place from
  // 130 m, so the satellite ground round the robot is asked for now, without everything out to the horizon
  { const g = G.world.groundAt(0, 0) || 0; camera.position.set(0, g + 260, 180); camera.lookAt(0, g, 0); camera.updateMatrixWorld(); }
  let lookN = 0; const looker = setInterval(() => { if (++lookN !== 3) return; const g = G.world.groundAt(0, 0) || 0; camera.position.set(0, g + 130, 0.5); camera.lookAt(0, g, 0); camera.updateMatrixWorld(); }, 300);
  say('Downloading the streets (OpenStreetMap, OpenFreeMap)');
  const data = await dataP; mark('data');
  if (!data || !data.roads || !data.roads.length) throw new Error('No streets could be loaded near this point.');
  say('Building the streets, buildings, trees and street furniture (Earth Drive)');
  await D.buildArea(data, 0, 0); mark('build');
  if (CW) { await CW.built; CW.collide(D.collide); }
  // (the area stays as built: Earth Drive builds it again when Overpass answers after the vector tiles were used, which
  // would move the streets under the robot's map; this keeps drive.js from doing that, as perf.js does)
  D.areaAt = { x: 1e5, z: 0 };
  const Rd = D.roadsObj;
  if (!Rd || !Rd.surfaceAt || !Rd.graph || !Rd.graph.lanes.length) throw new Error('There are no streets near this point.');
  // the shaders of what stands so far are built from now on, beside the reading of the streets
  if (CW) { await CW.fit(Rd, () => sleep(0)); scene.add(CW.C.group); mark('campus fitted'); }
  const shaders0 = D.compileScene(scene, null, 25000).catch(e => console.warn('compile', e));
  const nBld = () => { let n = 0; for (const s of D.collide.shapes) if (s.k === 0 && s.tag === 'building') n++; return n; }; let bN = nBld(), bT = performance.now();
  const OD = D.osmData || data, CO = D.collide;

  // ---------- the surfaces: Earth Drive's roads module asked every 0.5 m, then every 0.25 m where they change ----------
  say('Reading the streets, kerbs and pavements into the robot\'s map'); await sleep(0);
  const W = Math.round(2 * RAD * INV), H = W, X0 = -RAD, Z0 = -RAD, X1 = RAD, Z1 = RAD, NC = W * H;
  const code = new Uint8Array(NC), HT = new Float32Array(NC), stripe = new Uint8Array(NC);
  const idx = (x, z) => (x < X0 || z < Z0 || x >= X1 || z >= Z1) ? -1 : ((z - Z0) * INV | 0) * W + ((x - X0) * INV | 0);
  let tY = performance.now(); const breathe = async () => { if (performance.now() - tY > 40) { await sleep(0); tY = performance.now(); } };
  // the ground off the roads, kerbs and pavements as drive.ground gives it (the terrain, held at the road's height
  // in the first 1.6 m beside a road where they part)
  const groundOff = (r, x, z) => { let w = G.world.groundAt(x, z); if (w === null) return r.nearH ?? 0; if (r.nearH !== null && r.nearD < 1.6 && (w < r.nearH - 0.4 || (r.nearD < 1.0 && w > r.nearH + 0.4))) return r.nearH; return w; };
  const classOf = (r) => r.onRoad ? (r.edge > -0.5 ? GUTTER : ROAD) : r.curbH > 0 ? (r.edge >= 0 && r.edge <= 0.3 ? CURBC : WALK) : GROUND;
  const SC = 0.5, SN = Math.round(2 * RAD / SC) + 1, NS = SN * SN;
  const sCls = new Uint8Array(NS), sH = new Float32Array(NS), sE = new Float32Array(NS);
  let nCalls = 0, nExact = 0; const tS = performance.now();
  // (every long loop of this build is a small function of its own, called from here: in this long async function
  // V8's on-stack compilation of a hot loop held the page for good, then took the tab down)
  const latRow = (j) => { const z = Z0 + j * SC;
    for (let i = 0; i < SN; i++) { const x = X0 + i * SC, k = j * SN + i;
      const r = Rd.surfaceAt(x, z, undefined, 1); nCalls++;
      const c = classOf(r); sCls[k] = c; sE[k] = Number.isFinite(r.edge) ? clamp(r.edge, -60, 60) : 60;
      sH[k] = (r.onRoad || r.curbH > 0) && Number.isFinite(r.h) ? r.h : groundOff(r, x, z); } };
  const fineRow = (j) => { const v = (j + 0.5) / 2, j0 = Math.floor(v), fv = v - j0;
    for (let i = 0; i < W; i++) { const u = (i + 0.5) / 2, i0 = Math.floor(u), fu = u - i0, a = j0 * SN + i0, b = a + 1, c = a + SN, d = c + 1, n = j * W + i;
      const k0 = sCls[a];
      let uni = k0 === sCls[b] && k0 === sCls[c] && k0 === sCls[d];
      if (uni && k0 === ROAD) uni = Math.max(sE[a], sE[b], sE[c], sE[d]) < -0.9;
      else if (uni && k0 === WALK) uni = Math.min(sE[a], sE[b], sE[c], sE[d]) > 0.65;
      else if (uni && k0 !== GROUND) uni = false;
      if (uni) { code[n] = k0; HT[n] = (sH[a] * (1 - fu) + sH[b] * fu) * (1 - fv) + (sH[c] * (1 - fu) + sH[d] * fu) * fv; continue; }
      const x = X0 + (i + 0.5) * CELL, z = Z0 + (j + 0.5) * CELL, r = Rd.surfaceAt(x, z, undefined, 1); nCalls++; nExact++;
      code[n] = classOf(r); HT[n] = (r.onRoad || r.curbH > 0) && Number.isFinite(r.h) ? r.h : groundOff(r, x, z); } };
  for (let j = 0; j < SN; j++) { latRow(j); if (TRACE && (j & 63) === 0) console.debug(`[lb] lattice row ${j}/${SN}`); await breathe(); }
  const tLattice = performance.now() - tS;
  for (let j = 0; j < H; j++) { fineRow(j); await breathe(); }
  const tSurf = performance.now() - tS; mark('surfaces');
  // (Overture Maps' extra footprints join the buildings' collision shortly after the build: buildings.js; at most 3 s.
  // Nothing before this needs them)
  { const B = D.bldgObj, t0 = performance.now();
    while (performance.now() - t0 < 3000) { const n = nBld(); if (n !== bN) { bN = n; bT = performance.now(); } if (B && B.stats && B.stats.overture !== null && performance.now() - bT >= 250) break; await sleep(50); } }
  mark('buildings');

  // sweeps and fills over the raster (world_osm.js)
  function sweep(pts, r, fn) {
    let acc = 0; const n = pts.length;
    for (let k = 0; k < n - 1; k++) { const ax0 = pts[k][0], az0 = pts[k][1], bx0 = pts[k + 1][0], bz0 = pts[k + 1][1]; const L = Math.hypot(bx0 - ax0, bz0 - az0); if (L < 1e-6) continue; const m = Math.ceil(L / 3);
      for (let q = 0; q < m; q++) {
        const ax = ax0 + (bx0 - ax0) * q / m, az = az0 + (bz0 - az0) * q / m, bx = ax0 + (bx0 - ax0) * (q + 1) / m, bz = az0 + (bz0 - az0) * (q + 1) / m;
        const dx = bx - ax, dz = bz - az, l2 = dx * dx + dz * dz, ll = Math.sqrt(l2), r2 = r * r;
        const i0 = Math.max(0, Math.floor((Math.min(ax, bx) - r - X0) * INV)), i1 = Math.min(W - 1, Math.floor((Math.max(ax, bx) + r - X0) * INV));
        const j0 = Math.max(0, Math.floor((Math.min(az, bz) - r - Z0) * INV)), j1 = Math.min(H - 1, Math.floor((Math.max(az, bz) + r - Z0) * INV));
        for (let j = j0; j <= j1; j++) { const pz = Z0 + (j + 0.5) * CELL - az;
          for (let i = i0; i <= i1; i++) { const px = X0 + (i + 0.5) * CELL - ax; const t = (px * dx + pz * dz) / l2, tc = t < 0 ? 0 : t > 1 ? 1 : t;
            const ex = px - dx * tc, ez = pz - dz * tc; if (ex * ex + ez * ez > r2) continue; fn(j * W + i, acc + tc * ll); } }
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
  const inBox = (x, z, m = 0) => x > X0 - m && x < X1 + m && z > Z0 - m && z < Z1 + m;
  const LV = Rd._debug ? Rd._debug() : null, edges = (LV && LV.edges) || [];
  // driveways and alleys (service roads) across the pavement: the robot crosses them at their level, as at a crossing
  (() => { const svc = new Uint8Array(NC), main = new Uint8Array(NC);
    for (const e of edges) { const c = e.c; if (!c || !e.px || e.px.length < 2 || c.bridge || c.tunnel === 'bore') continue;
      const pts = []; for (let k = 0; k < e.px.length; k++) pts.push([e.px[k], e.pz[k]]);
      if (!pts.some(p => inBox(p[0], p[1], 30))) continue;
      if (c.cls === 'service') { const n = pts.length, a = pts[0], b = pts[1], y = pts[n - 1], z2 = pts[n - 2];
        const la = Math.hypot(a[0] - b[0], a[1] - b[1]) || 1, lz = Math.hypot(y[0] - z2[0], y[1] - z2[1]) || 1;
        pts.unshift([a[0] + (a[0] - b[0]) / la * 8, a[1] + (a[1] - b[1]) / la * 8]); pts.push([y[0] + (y[0] - z2[0]) / lz * 8, y[1] + (y[1] - z2[1]) / lz * 8]);
        sweep(pts, c.hw + 0.2, i => { svc[i] = 1; }); }
      else sweep(pts, Math.max(0.5, c.hw - 0.1), i => { main[i] = 1; }); }
    for (let i = 0; i < NC; i++) if (svc[i] && !main[i] && (code[i] === ROAD || code[i] === GUTTER)) code[i] = DRIVE; })();
  await breathe();
  // the zebra crossings Earth Drive paints (roads.js crossings): drivable, at the road's level, the kerb dropped
  let nCross = 0;
  (() => { for (const cr of (LV && LV.crossings) || []) { const e = cr.e; if (!e || !e.ps || cr.s0 == null || !e.c) continue; const p0 = edgeAt(e, (cr.s0 + cr.s1) / 2); if (!inBox(p0.x, p0.z, 10)) continue; nCross++;
    const hw = e.c.hw + 0.45;
    for (let s = cr.s0; s <= cr.s1 + 1e-6; s += 0.2) { const p = edgeAt(e, s);
      for (let t = -hw; t <= hw + 1e-6; t += 0.2) { const i = idx(p.x + p.nx * t, p.z + p.nz * t); if (i < 0) continue; const k = code[i];
        if (k === ROAD || k === GUTTER || k === CURBC || k === DRIVE) { if (k === CURBC) HT[i] -= CURB_H; code[i] = CROSS; stripe[i] = Math.floor((t + hw) / 0.5) & 1; } } } } })();
  // grass, parks, water and car parks from the map, where Earth Drive has no road or pavement
  (() => { for (const a of OD.areas || []) { if (!a.outer || a.outer.length < 3) continue; const k = a.kind;
    const c = k === 'water' ? WATER : k === 'parking' ? PARKING : (k === 'grass' || k === 'park' || k === 'wood' || k === 'scrub' || GREEN.test(k) || (k === 'pitch' && /grass|turf/.test((a.tags && a.tags.surface) || ''))) ? GRASS : -1;
    if (c < 0 || !a.outer.some(p => inBox(p[0], p[1], 20))) continue;
    fillRings([a.outer, ...(a.holes || [])], i => { if (code[i] === GROUND) code[i] = c; }); } })();
  // footpaths Earth Drive leaves to the satellite picture (it paves sidewalks and pedestrian areas only)
  let nPaths = 0;
  (() => { for (const w of OD.roads || []) { const t = w.tags || {}, k = w.highway; if (!FOOTW[k] || t.area === 'yes' || t.footway === 'sidewalk' || t.footway === 'crossing' || t.cycleway === 'crossing' || t.path === 'crossing') continue;
    if ((t.bridge && t.bridge !== 'no') || (t.tunnel && t.tunnel !== 'no') || t.indoor === 'yes' || !w.pts || w.pts.length < 2 || !w.pts.some(p => inBox(p[0], p[1], 10))) continue;
    nPaths++; sweep(w.pts, clamp(num(t.width) || FOOTW[k], 1.2, 8) / 2, i => { const c = code[i]; if (c === GROUND || c === GRASS) code[i] = PATH; }); } })();
  // (campus) its own ground: walks, lawns, planting, water and steps, wherever Earth Drive has no street or pavement
  if (CW) { const K = { GRASS, STEP, WATER, PATH, WALK }, keep = flags([ROAD, GUTTER, CURBC, WALK, CROSS, DRIVE]); for (let j = 0; j < H; j++) { for (let i = 0; i < W; i++) { const n = j * W + i; if (keep[code[n]]) continue; const k = CW.kind(X0 + (i + 0.5) * CELL, Z0 + (j + 0.5) * CELL, K); if (k >= 0) code[n] = k; } if ((j & 15) === 0) await breathe(); }
    for (const r of CW.steps) fillRings([r], i => { code[i] = STEP; }); }
  // the buildings as Earth Drive's collision world has them (the ones that block: buildings.js, landmarks.js)
  const bShapes = CO.shapes.filter(s => !s.dead && s.k === 0 && s.tag === 'building' && s.bb && s.bb[2] > X0 - 5 && s.bb[0] < X1 + 5 && s.bb[3] > Z0 - 5 && s.bb[1] < Z1 + 5);
  (() => { for (const s of bShapes) fillRings([s.p], i => { if (PRI[BUILDING] >= PRI[code[i]]) code[i] = BUILDING; }); })();
  // walls, fences, railings and parapets from the collision world (props.js, bridges.js, tunnels.js): a line the robot
  // cannot pass, so the route and the planner keep off it; only the ones standing at the robot's level
  const atLevel = (s, g) => !(s.y0 > -9e3 && s.y0 > g + 0.8) && !(s.y1 < 9e3 && s.y1 < g + 0.08);
  const wallShapes = CO.shapes.filter(s => !s.dead && s.k === 1 && (inBox(s.a[0], s.a[1], 2) || inBox(s.b[0], s.b[1], 2)));
  (() => { for (const s of wallShapes) { const mi = idx((s.a[0] + s.b[0]) / 2, (s.a[1] + s.b[1]) / 2), g = mi >= 0 ? HT[mi] : (G.world.groundAt((s.a[0] + s.b[0]) / 2, (s.a[1] + s.b[1]) / 2) ?? 0);
    s._lbAt = atLevel(s, g); if (!s._lbAt) continue;
    sweep([s.a, s.b], Math.max(0.12, s.r || 0), i => { if (code[i] !== BUILDING) code[i] = FENCE; }); } })();
  await breathe();
  // verge: open ground within 6 m of a pavement, reached without passing a building, counts as grass (world_osm.js)
  (() => { const q = new Int32Array(NC), dep = new Uint8Array(NC); let qh = 0, qt = 0; for (let i = 0; i < NC; i++) if (code[i] === WALK) { q[qt++] = i; dep[i] = 1; }
    while (qh < qt) { const i = q[qh++], d = dep[i]; if (d > 24) continue; const x = i % W;
      for (const j of [x > 0 ? i - 1 : -1, x < W - 1 ? i + 1 : -1, i - W, i + W]) if (j >= 0 && j < NC && !dep[j] && code[j] === GROUND) { code[j] = VERGE; dep[j] = d + 1; q[qt++] = j; } } })();
  // where buildings cover a third or more of the ground round about (a town centre), that open ground is paving
  let nPaved = 0;
  (() => { const B = 16, GW = Math.ceil(W / B), cnt = new Float64Array((GW + 1) * (GW + 1));
    for (let j = 0; j < H; j++) for (let i = 0; i < W; i++) if (code[j * W + i] === BUILDING) cnt[(((j / B) | 0) + 1) * (GW + 1) + ((i / B) | 0) + 1]++;
    for (let j = 1; j <= GW; j++) for (let i = 1; i <= GW; i++) cnt[j * (GW + 1) + i] += cnt[(j - 1) * (GW + 1) + i] + cnt[j * (GW + 1) + i - 1] - cnt[(j - 1) * (GW + 1) + i - 1];
    const frac = (bi, bj) => { const a = Math.max(0, bi - 4), b = Math.max(0, bj - 4), c = Math.min(GW, bi + 5), d = Math.min(GW, bj + 5); return (cnt[d * (GW + 1) + c] - cnt[b * (GW + 1) + c] - cnt[d * (GW + 1) + a] + cnt[b * (GW + 1) + a]) / ((c - a) * (d - b) * B * B); };
    for (let i = 0; i < NC; i++) if (code[i] === VERGE && frac(((i % W) / B) | 0, ((i / W) / B) | 0) >= 0.33) { code[i] = WALK; nPaved++; } })();
  // a step in the ground the robot cannot drive (the terrain beside a pavement a step above or below it): not drivable
  let nStep = 0;
  (() => { for (let j = 0; j < H; j++) for (let i = 0; i < W; i++) { const a = j * W + i;
    for (const b of [i < W - 1 ? a + 1 : -1, j < H - 1 ? a + W : -1]) { if (b < 0 || !DRIVEOK[code[a]] || !DRIVEOK[code[b]]) continue;
      if (Math.abs(HT[a] - HT[b]) <= 0.2) continue; const ka = KEEP[code[a]], kb = KEEP[code[b]];
      if (ka && kb) continue; const lose = ka ? b : kb ? a : (HT[a] > HT[b] ? a : b); code[lose] = STEP; nStep++; } } })();
  const surfaceAt = (x, z) => { const i = idx(x, z); if (i < 0) { const g = G.world.groundAt(x, z); OUTS.h = g === null ? 0 : g; return OUTS; } const s = SURF[code[i]]; s.h = HT[i]; return s; };
  // the height under (x, z): between the four nearest cell middles where they are about level, else the cell's own
  // (a kerb stays a step)
  const heightAt = (x, z) => {
    const u = (x - X0) * INV - 0.5, v = (z - Z0) * INV - 0.5, i0 = Math.floor(u), j0 = Math.floor(v);
    if (i0 < 0 || j0 < 0 || i0 >= W - 1 || j0 >= H - 1) { const i = idx(x, z); if (i >= 0) return HT[i]; const g = G.world.groundAt(x, z); return g === null ? 0 : g; }
    const a = j0 * W + i0, h00 = HT[a], h10 = HT[a + 1], h01 = HT[a + W], h11 = HT[a + W + 1];
    const lo = Math.min(h00, h10, h01, h11), hi = Math.max(h00, h10, h01, h11);
    if (hi - lo > 0.08) return HT[idx(x, z)];
    const fu = u - i0, fv = v - j0; return (h00 * (1 - fu) + h10 * fu) * (1 - fv) + (h01 * (1 - fu) + h11 * fu) * fv;
  };
  // ---------- kerb ramps at the crossings ----------
  // The robot crosses a street where Earth Drive paints a zebra crossing, and the raster above takes the kerb there as
  // dropped (CROSS); Earth Drive still draws the kerb, so a concrete ramp is laid in the gutter up to the kerb top at
  // both ends of every crossing (a portable kerb ramp), and the drawn surface under the robot (fineAt) follows it: the
  // wheels go up the ramp instead of through the kerb.
  const RAMP_L = 0.6, ramps = [], rampGrid = new Grid(2), rampVerts = [], rampWhy = { crossings: 0, inBox: 0, rows: 0, noFace: 0, noLow: 0, noKerb: 0, low: 0, ok: 0 };
  (() => { for (const cr of (LV && LV.crossings) || []) { rampWhy.crossings++; const e = cr.e; if (!e || !e.ps || cr.s0 == null || !e.c) continue; const pm = edgeAt(e, (cr.s0 + cr.s1) / 2); if (!inBox(pm.x, pm.z, 10)) continue; rampWhy.inBox++;
    for (const sg of [-1, 1]) { const rows = [];
      for (let s = cr.s0; s <= cr.s1 + 0.12; s += 0.25) { const p = edgeAt(e, Math.min(s, cr.s1)), ux = p.nx * sg, uz = p.nz * sg; const at = (t) => ({ ...Rd.surfaceAt(p.x + ux * t, p.z + uz * t, undefined, 1) }); // (a copy: Earth Drive reuses the object it answers with)
        let tf = null; for (let t = e.c.hw - 1.2; t <= e.c.hw + 1.2; t += 0.02) if (!at(t).onRoad) { tf = t; break; }
        const rLo = tf === null ? null : at(tf - RAMP_L), rTop = tf === null ? null : at(tf + 0.08), rFoot = tf === null ? null : at(tf - 0.02);
        rampWhy.rows++; if (tf === null) rampWhy.noFace++; else if (!rLo.onRoad || !Number.isFinite(rLo.h)) rampWhy.noLow++; else if (!(rTop.curbH > 0) || !Number.isFinite(rTop.h)) rampWhy.noKerb++; else if (rTop.h - rLo.h < 0.03) rampWhy.low++; else rampWhy.ok++;
        if (!rLo || !rLo.onRoad || !Number.isFinite(rLo.h) || !(rTop.curbH > 0) || !Number.isFinite(rTop.h) || rTop.h - rLo.h < 0.03 || !Number.isFinite(rFoot.h)) { rows.push(null); continue; }
        rows.push({ fx: p.x + ux * tf, fz: p.z + uz * tf, ox: -ux, oz: -uz, lo: rLo.h, top: rTop.h, foot: rFoot.h }); }
      for (let k = 0; k < rows.length - 1; k++) { const a = rows[k], b = rows[k + 1]; if (!a || !b) continue;
        const R = { a, b, len: Math.hypot(b.fx - a.fx, b.fz - a.fz) }; if (R.len < 0.05 || R.len > 0.6) continue; ramps.push(R);
        rampGrid.add(R, (a.fx + b.fx) / 2, (a.fz + b.fz) / 2, R.len / 2 + RAMP_L + 0.1);
        // the top (from the road up to the kerb's edge and 3 cm onto it), and the ends where the run starts or stops
        const P = (r, d) => [r.fx + r.ox * d, d > 0 ? r.lo + (r.top - r.lo) * (1 - d / RAMP_L) + 0.003 : r.top + 0.003, r.fz + r.oz * d];
        const q = (p0, p1, p2, p3) => rampVerts.push(...p0, ...p1, ...p2, ...p0, ...p2, ...p3);
        q(P(a, RAMP_L), P(b, RAMP_L), P(b, 0), P(a, 0)); q(P(a, 0), P(b, 0), P(b, -0.03), P(a, -0.03));
        const end = (r) => { const f = [r.fx, r.foot, r.fz]; rampVerts.push(...P(r, RAMP_L), ...f, ...P(r, 0), ...P(r, 0), ...f, ...P(r, RAMP_L)); };
        if (k === 0 || !rows[k - 1]) end(a); if (k + 2 >= rows.length || !rows[k + 2]) end(b); } } } })();
  // the ramp's height at (x, z), or null off every ramp
  const rampAt = (x, z) => { let best = null;
    for (const R of rampGrid.query(x, z, 0.1)) { const { a, b, len } = R, dx = b.fx - a.fx, dz = b.fz - a.fz, t = ((x - a.fx) * dx + (z - a.fz) * dz) / (len * len); if (t < -0.02 || t > 1.02) continue;
      const tc = clamp(t, 0, 1), fx = a.fx + dx * tc, fz = a.fz + dz * tc, ox = a.ox + (b.ox - a.ox) * tc, oz = a.oz + (b.oz - a.oz) * tc, d = (x - fx) * ox + (z - fz) * oz; if (d < -0.03 || d > RAMP_L) continue;
      const lo = a.lo + (b.lo - a.lo) * tc, top = a.top + (b.top - a.top) * tc, h = (d > 0 ? lo + (top - lo) * (1 - d / RAMP_L) : top) + 0.003; if (best === null || h > best) best = h; }
    return best; };
  // The surface the robot and the litter stand on, as it is drawn: Earth Drive's own surface where it draws a road,
  // kerb or pavement (the 25 cm raster above puts a kerb's step up to half a cell off, and the robot's wheels and the
  // litter sank into the kerb there), a kerb ramp where there is one, else the raster's ground
  const fineAt = (x, z) => { if (ramps.length) { const h = rampAt(x, z); if (h !== null) return h; }
    if (x < X0 || z < Z0 || x >= X1 || z >= Z1) return heightAt(x, z);
    const r = Rd.surfaceAt(x, z, undefined, 1), base = (r.onRoad || r.curbH > 0) && Number.isFinite(r.h) ? r.h : null;
    // Earth Drive's lookup and its drawn road and pavement meshes differ in a few places: pavement drawn a few cm over
    // the carriageway, a kerb's end drawn lower than the lookup says, or pavement drawn where the lookup has none (a strip past a kerb's end, a corner). The top of what is drawn
    // there, by a ray (remembered on a 5 cm grid); where the two agree within 3 mm, the lookup itself (exact)
    if (base !== null || (r.nearD !== null && r.nearD !== undefined && r.nearD < 4)) {
      const y = drawnRoadAt(x, z, (base !== null ? base : Number.isFinite(r.nearH) ? r.nearH : heightAt(x, z)) + 1.2);
      if (base !== null) return y !== null && Math.abs(y - base) > 0.003 && y < base + 0.12 && y > base - 0.6 ? y : base; // (the lookup itself can be off: 32 cm over a drawn kerb's end at one corner)
      if (y !== null) return y; }
    const g = G.world.groundAt(x, z); return g === null ? heightAt(x, z) : g; }; // off the streets: the terrain as drawn (the raster holds it at the road's height near a road)
  // the first drawn road or pavement surface under (x, yTop, z), the meshes given ray trees once (and again after Earth
  // Drive swaps them for a rebuilt area)
  // (each mesh's own box on the ground is kept, so a ray is only cast at the meshes whose box holds the point)
  const RAY = { memo: new Map(), sig: '', rc: new THREE.Raycaster(), o: new THREE.Vector3(), dn: new THREE.Vector3(0, -1, 0), boxes: [], hits: [], R: null, calls: 0, stats: { rays: 0, ms: 0 } }; RAY.rc.firstHitOnly = true; RAY.rc.far = 4;
  function drawnRoadAt(x, z, yTop) {
    // (the roads group looked up again only now and then, or when it has left the scene: a search of the whole scene
    // on every call was most of the time this took)
    if (!RAY.R || !RAY.R.parent || ++RAY.calls > 4000) { RAY.calls = 0; RAY.R = G.scene.getObjectByName('roads') || null; }
    const R = RAY.R; if (!R || !R.children.length) return null;
    const sig = R.children.length + ':' + R.children[0].id + ':' + R.children[R.children.length - 1].id;
    if (sig !== RAY.sig) { RAY.sig = sig; RAY.memo.clear(); RAY.boxes = []; R.updateMatrixWorld(true);
      for (const m of R.children) { if (!m.isMesh || !m.geometry || /paint/.test(m.name || '')) continue; if (!m.geometry.boundsTree && m.geometry.computeBoundsTree) m.geometry.computeBoundsTree({ maxLeafTris: 10 });
        if (!m.geometry.boundingBox) m.geometry.computeBoundingBox(); const bb = m.geometry.boundingBox.clone().applyMatrix4(m.matrixWorld); RAY.boxes.push({ m, x0: bb.min.x, x1: bb.max.x, z0: bb.min.z, z1: bb.max.z }); } }
    const k = Math.round(x * 20) * 1e6 + Math.round(z * 20); if (RAY.memo.has(k)) return RAY.memo.get(k);
    const t0 = performance.now(), px = Math.round(x * 20) / 20, pz = Math.round(z * 20) / 20; let y = null;
    const cast = (qx, qz) => { RAY.o.set(qx, yTop, qz); RAY.rc.set(RAY.o, RAY.dn); let top = null;
      for (const b of RAY.boxes) { if (qx < b.x0 || qx > b.x1 || qz < b.z0 || qz > b.z1 || !b.m.visible) continue; RAY.hits.length = 0; b.m.raycast(RAY.rc, RAY.hits); for (const h of RAY.hits) if (h.distance <= 4 && (top === null || h.point.y > top)) top = h.point.y; }
      return top; };
    y = cast(px, pz);
    // nothing drawn here but drawn all round (a pinhole between two pavement pieces): the drawn height round it
    if (y === null) { let n = 0, hi = null; for (const [ox, oz] of [[0.1, 0], [-0.1, 0], [0, 0.1], [0, -0.1]]) { const h = cast(px + ox, pz + oz); if (h !== null) { n++; if (hi === null || h > hi) hi = h; } } if (n >= 3) y = hi; }
    RAY.memo.set(k, y); RAY.stats.rays++; RAY.stats.ms += performance.now() - t0; return y;
  }
  const nWalkCells = code.reduce((s, c) => s + (c === WALK ? 1 : 0), 0);
  mark('raster');

  // ---------- clearance: distance from each cell to the nearest cell the robot may not drive on ----------
  say('Working out how much room there is on the pavements'); await sleep(0);
  const clr = new Float32Array(NC);
  (() => { const n = Math.max(W, H), f = new Float64Array(n), d = new Float64Array(n), v = new Int32Array(n), zz = new Float64Array(n + 1);
    for (let i = 0; i < W; i++) { for (let j = 0; j < H; j++) f[j] = DRIVEOK[code[j * W + i]] ? 1e10 : 0; dt1(f, d, v, zz, H); for (let j = 0; j < H; j++) clr[j * W + i] = d[j]; }
    for (let j = 0; j < H; j++) { const o = j * W; for (let i = 0; i < W; i++) f[i] = clr[o + i]; dt1(f, d, v, zz, W); for (let i = 0; i < W; i++) clr[o + i] = DRIVEOK[code[o + i]] ? Math.sqrt(d[i]) * CELL - CELL / 2 : -1; } })();
  const clrAt = (x, z) => { const i = idx(x, z); return i < 0 ? -1 : clr[i]; };

  // (the trees: trees.js adds their trunks to the collision world as it builds them, the ones found in the satellite
  // picture last; at most 8 s more)
  if (D.treesObj && D.treesObj.ready) { try { await Promise.race([D.treesObj.ready, sleep(8000)]); } catch (e) {} }
  mark('trees');

  // ---------- obstacles and walls: Earth Drive's collision world (props, trees, signs, parked cars, buildings) ----------
  say('Taking the street furniture, trees and walls from Earth Drive\'s collision world'); await sleep(0);
  const obstacles = [], obsGrid = new Grid(4), segments = [], furniture = [];
  const addObs = (x, z, r, h, kind) => { const o = { x, z, r, h, kind }; obstacles.push(o); obsGrid.add(o, x, z, r); return o; };
  const near = (x, z, r) => { for (const o of obsGrid.query(x, z, r + 1)) if (Math.hypot(o.x - x, o.z - z) < o.r + r) return o; return null; };
  const pGrid = new Grid(6); for (const p of OD.points || []) if (POINT_NAME[p.kind] && inBox(p.x, p.z, 10)) pGrid.add(p, p.x, p.z, 0);
  const pointNear = (x, z, r) => { let best = null, bd = r; for (const p of pGrid.query(x, z, r)) { const d = Math.hypot(p.x - x, p.z - z); if (d < bd) { bd = d; best = p; } } return best; };
  for (const p of OD.points || []) if ((p.kind === 'bench' || p.kind === 'waste_basket' || p.kind === 'bus_stop') && inBox(p.x, p.z)) furniture.push({ x: p.x, z: p.z, kind: POINT_NAME[p.kind] });
  const counts = {};
  (() => { for (const s of CO.shapes) {
    if (s.dead) continue;
    if (s.k === 2) { if (!inBox(s.x, s.z, 2)) continue;
      const g = heightAt(s.x, s.z); if (!atLevel(s, g)) continue; const h = s.y1 < 9e3 ? clamp(s.y1 - g, 0.2, 40) : 2;
      let kind = s.tag === 'tree' ? 'tree' : s.tag === 'sign' ? 'street name sign' : s.tag === 'pier' ? 'bridge pier' : null;
      if (!kind) { const p = pointNear(s.x, s.z, 1.5); kind = p ? POINT_NAME[p.kind] : s.r <= 0.13 && h >= 2.5 ? 'pole' : s.r <= 0.13 ? 'post' : 'street furniture'; }
      addObs(s.x, s.z, s.r, h, kind); counts[kind] = (counts[kind] || 0) + 1; }
    else if (s.k === 1) { const a = s.a, b = s.b; if (!s._lbAt || (!inBox(a[0], a[1], 2) && !inBox(b[0], b[1], 2))) continue;
      const g = heightAt((a[0] + b[0]) / 2, (a[1] + b[1]) / 2), h = s.y1 < 9e3 ? clamp(s.y1 - g, 0.2, 40) : 2;
      segments.push([a[0], a[1], b[0], b[1], h]); const kk = s.tag === 'prop' ? 'fence or railing' : s.tag === 'rail' || s.tag === 'wall' ? 'wall or parapet' : (s.tag || 'wall'); counts[kk] = (counts[kk] || 0) + 1; }
    else if (s.k === 0 && s.tag === 'parked' && s.p.length === 4) { const p = s.p, ox = (p[0][0] + p[1][0] + p[2][0] + p[3][0]) / 4, oz = (p[0][1] + p[1][1] + p[2][1] + p[3][1]) / 4; if (!inBox(ox, oz, 3)) continue;
      const lx = p[0][0] - p[3][0], lz = p[0][1] - p[3][1], len = Math.hypot(lx, lz) || 1, hw = Math.hypot(p[0][0] - p[1][0], p[0][1] - p[1][1]) / 2, hl = len / 2, fx = lx / len, fz = lz / len;
      const g = heightAt(ox, oz), h = s.y1 < 9e3 ? clamp(s.y1 - g, 0.5, 4) : 1.5;
      for (const u of [-(hl - hw), 0, hl - hw]) addObs(ox + fx * u, oz + fz * u, hw + 0.05, h, 'parked car'); counts['parked car'] = (counts['parked car'] || 0) + 1; }
  } })();
  // building walls for the lidar and the robot's bumper (inner walls inside a block left out)
  (() => { for (const s of bShapes) { const r = s.p, n = r.length, hgt = s.roof && Number.isFinite(s.roof.top) ? s.roof.top - heightAt(r[0][0], r[0][1]) : 12;
    for (let k = 0; k < n; k++) { const p = r[k], q = r[(k + 1) % n], mx = (p[0] + q[0]) / 2, mz = (p[1] + q[1]) / 2, L = Math.hypot(q[0] - p[0], q[1] - p[1]);
      if (L < 0.2 || !inBox(mx, mz, 3)) continue;
      const nx = (q[1] - p[1]) / L * 0.5, nz = -(q[0] - p[0]) / L * 0.5, i1 = idx(mx + nx, mz + nz), i2 = idx(mx - nx, mz - nz);
      if (i1 >= 0 && i2 >= 0 && code[i1] === BUILDING && code[i2] === BUILDING) continue;
      segments.push([p[0], p[1], q[0], q[1], clamp(hgt, 2.5, 300)]); } } })();
  mark('obstacles');

  // ---------- route: the shortest loop round the block that holds (or is next to) the picked point (world_osm.js) ----------
  say('Finding a route round the block'); await sleep(0);
  let faces = null; // the landmark the start is in front of, if it is
  const findRoute = () => {
  const GG = W >> 1, GN = GG * GG, CC = 0.5;
  const cclr = new Float32Array(GN), fac = new Uint16Array(GN), solid = new Uint8Array(GN), nearObs = new Uint8Array(GN);
  (() => { for (const o of obstacles) { const r = o.r + 0.45; for (let gj = Math.floor((o.z - r - Z0) / CC); gj <= Math.floor((o.z + r - Z0) / CC); gj++) for (let gi = Math.floor((o.x - r - X0) / CC); gi <= Math.floor((o.x + r - X0) / CC); gi++) {
    if (gi < 0 || gj < 0 || gi >= GG || gj >= GG) continue; if (Math.hypot(X0 + (gi + 0.5) * CC - o.x, Z0 + (gj + 0.5) * CC - o.z) <= r) nearObs[gj * GG + gi] = 1; } } })();
  const dRoad = new Float32Array(GN); (() => { const f = new Float64Array(GG), d = new Float64Array(GG), v = new Int32Array(GG), zz = new Float64Array(GG + 1), RD = flags([ROAD, GUTTER, CURBC]);
    for (let i = 0; i < GG; i++) { for (let j = 0; j < GG; j++) f[j] = RD[code[2 * j * W + 2 * i]] ? 0 : 1e10; dt1(f, d, v, zz, GG); for (let j = 0; j < GG; j++) dRoad[j * GG + i] = d[j]; }
    for (let j = 0; j < GG; j++) { for (let i = 0; i < GG; i++) f[i] = dRoad[j * GG + i]; dt1(f, d, v, zz, GG); for (let i = 0; i < GG; i++) dRoad[j * GG + i] = Math.sqrt(d[i]) * CC; } })();
  (() => { for (let gj = 0; gj < GG; gj++) for (let gi = 0; gi < GG; gi++) { const f0 = 2 * gj * W + 2 * gi; const a4 = clr[f0], b4 = clr[f0 + 1], c4 = clr[f0 + W], d4 = clr[f0 + W + 1], m0 = Math.min(a4, b4, c4, d4), m = m0 < 0 ? m0 : (a4 + b4 + c4 + d4) / 4; const c = gj * GG + gi; cclr[c] = m;
    const k = code[f0]; solid[c] = SOLID[k];
    fac[c] = Math.min(400, Math.round(10 * (1 + 2 * clamp(1 - m, 0, 1) + 0.7 * clamp(dRoad[c] - 1.4, 0, 3)) * (k === GRASS || k === VERGE ? 3 : k === PATH ? 1.15 : k === CROSS ? 6 : k === DRIVE ? 4 : 1) * (nearObs[c] ? 4 : 1))); } })();
  const dist = new Int32Array(GN * 2), prev = new Int32Array(GN * 2), BIG = 0x7fffffff, DI = [1, -1, 0, 0, 1, 1, -1, -1], DJ = [0, 0, 1, -1, 1, -1, 1, -1];
  // Dijkstra on (cell, parity); crossing the ray from the anchor flips the parity, so a path from (s, 0) to (s, 1) is a
  // loop round the anchor. dir = 0: no ray (plain search).
  function search(si, sj, safe, ai, aj, dir, capCost, target) {
    dist.fill(BIG); prev.fill(-1); const B = 2048, bk = Array.from({ length: B }, () => []); const s0 = (sj * GG + si) * 2; dist[s0] = 0; bk[0].push(s0); let cur = 0, pend = 1;
    while (pend > 0 && cur <= capCost) { const b = bk[cur & (B - 1)]; if (!b.length) { cur++; continue; } const s = b.pop(); pend--; if (dist[s] !== cur) continue; if (s === target) return true;
      const c = s >> 1, par = s & 1, i = c % GG, j = (c / GG) | 0;
      for (let k = 0; k < 8; k++) { const ni = i + DI[k], nj = j + DJ[k]; if (ni < 0 || nj < 0 || ni >= GG || nj >= GG) continue; const nc = nj * GG + ni; if (!safe[nc]) continue;
        if (k > 3 && (!safe[j * GG + ni] || !safe[nj * GG + i])) continue; let np = par;
        if (dir && (j <= aj) !== (nj <= aj) && (dir > 0 ? i + ni > 2 * ai : i + ni < 2 * ai)) np ^= 1;
        const ns = nc * 2 + np, nd = cur + (k < 4 ? (fac[c] + fac[nc]) >> 1 : ((fac[c] + fac[nc]) * 0.7071) | 0); if (nd < dist[ns]) { dist[ns] = nd; prev[ns] = s; bk[nd & (B - 1)].push(ns); pend++; } } }
    return false;
  }
  const trace = (t) => { const out = []; let s = t; while (s >= 0) { out.push(s >> 1); s = prev[s]; } return out.reverse(); };
  const cellXZ = (c) => [X0 + ((c % GG) + 0.5) * CC, Z0 + (((c / GG) | 0) + 0.5) * CC];
  const pathLen = (cells) => { let L = 0; for (let k = 1; k < cells.length; k++) { const a = cells[k - 1], b = cells[k]; L += (a % GG !== b % GG && ((a / GG) | 0) !== ((b / GG) | 0)) ? 0.7071 : 0.5; } return L; };
  const lab = new Int32Array(GN).fill(-1), sizes = []; (() => { const st = new Int32Array(GN); for (let c0 = 0; c0 < GN; c0++) { if (!solid[c0] || lab[c0] >= 0) continue; const L = sizes.length; let sp = 0, n = 0; st[sp++] = c0; lab[c0] = L;
    while (sp) { const c = st[--sp]; n++; const i = c % GG; for (const d of [i > 0 ? c - 1 : -1, i < GG - 1 ? c + 1 : -1, c - GG, c + GG]) if (d >= 0 && d < GN && solid[d] && lab[d] < 0) { lab[d] = L; st[sp++] = d; } } sizes.push(n); } })();
  const pc = Math.floor((0 - Z0) / CC) * GG + Math.floor((0 - X0) / CC); const anchors = [];
  (() => { const seen = new Uint8Array(GN), q = new Int32Array(GN), got = new Set(); let qh = 0, qt = 0; q[qt++] = pc; seen[pc] = 1;
    while (qh < qt && anchors.length < 4) { const c = q[qh++]; const L = lab[c]; if (L >= 0 && !got.has(L)) { got.add(L); if (sizes[L] >= 400) anchors.push(c); }
      const i = c % GG; for (const d of [i > 0 ? c - 1 : -1, i < GG - 1 ? c + 1 : -1, c - GG, c + GG]) if (d >= 0 && d < GN && !seen[d]) { seen[d] = 1; q[qt++] = d; } } })();
  let loop = null, routeNote = '', runs = 0; const tRoute = performance.now();
  const safeAt = (thr, off) => { const s = new Uint8Array(GN); for (let c = 0; c < GN; c++) s[c] = cclr[c] >= thr && !(off && off[c]) ? 1 : 0; return s; };
  const compOf = (safe) => { if (safe.comp) return safe.comp; const comp = new Int32Array(GN).fill(-1), size = [], st = new Int32Array(GN);
    for (let c0 = 0; c0 < GN; c0++) { if (!safe[c0] || comp[c0] >= 0) continue; const L = size.length; let sp = 0, n = 0; st[sp++] = c0; comp[c0] = L;
      while (sp) { const c = st[--sp]; n++; const i = c % GG; for (const d of [i > 0 ? c - 1 : -1, i < GG - 1 ? c + 1 : -1, c - GG, c + GG]) if (d >= 0 && d < GN && safe[d] && comp[d] < 0) { comp[d] = L; st[sp++] = d; } } size.push(n); }
    safe.comp = comp; safe.size = size; return comp; };
  const tryLoop = (safe, ai, aj, minL) => { const comp = compOf(safe); for (const dir of [1, -1]) { if (runs >= 16) return null;
    let best = -1, i = ai; for (;;) { while (i >= 0 && i < GG && !safe[aj * GG + i]) i += dir; if (i < 0 || i >= GG || safe.size[comp[aj * GG + i]] >= 300) break; while (i >= 0 && i < GG && safe[aj * GG + i]) i += dir; }
    if (i < 0 || i >= GG) continue;
    for (let bc = -1; i >= 0 && i < GG && safe[aj * GG + i]; i += dir) if (cclr[aj * GG + i] > bc) { bc = cclr[aj * GG + i]; best = i; }
    runs++; const s = aj * GG + best; if (!search(best, aj, safe, ai, aj, dir, 400000, s * 2 + 1)) continue;
    const cells = trace(s * 2 + 1); cells.pop(); const L = pathLen(cells); if (L >= minL && L <= 3200) return cells; } return null; };
  const crossings = (cells) => { let n = 0, was = false; for (const c of [...cells, cells[0]]) { const on = code[2 * ((c / GG) | 0) * W + 2 * (c % GG)] === CROSS; if (on && !was) n++; was = on; } return n; };
  // (campus) a loop on the campus's own walks near the point: the way between its way points, on the walks themselves
  const guide = CW && CW.loop(); if (guide) for (const thr of [0.6, 0.45]) { if (loop) break; const safe = safeAt(thr), comp = compOf(safe), votes = new Map(), near1 = (p, L) => { let b = -1, bd = 1e9; const ci = Math.floor((p[0] - X0) / CC), cj = Math.floor((p[1] - Z0) / CC); for (let dj = -16; dj <= 16; dj++) for (let di = -16; di <= 16; di++) { const i = ci + di, j = cj + dj; if (i < 0 || j < 0 || i >= GG || j >= GG) continue; const c = j * GG + i; if (!safe[c] || (L >= 0 && comp[c] !== L) || (L < 0 && safe.size[comp[c]] < 2000)) continue; const d = di * di + dj * dj - Math.min(2, cclr[c]) * 2; if (d < bd) { bd = d; b = c; } } return b; };
    const inB = guide.pts.filter(p => inBox(p[0], p[1], -3)); for (const p of inB) { const c = near1(p, -1); if (c >= 0) votes.set(comp[c], (votes.get(comp[c]) || 0) + 1); } const L = [...votes].sort((p, q) => q[1] - p[1])[0]; if (!L) continue; const at = inB.map(p => near1(p, L[0])).filter((c, k, a) => c >= 0 && c !== a[(k + 1) % a.length]); if (at.length < 3) continue;
    const cells = []; let ok = true; for (let k = 0; k < at.length && ok; k++) { const a = at[k], b = at[(k + 1) % at.length]; runs++; if (!search(a % GG, (a / GG) | 0, safe, 0, 0, 0, 400000, b * 2)) { ok = false; break; } const t = trace(b * 2); t.pop(); cells.push(...t); } if (ok && pathLen(cells) >= 60) { loop = cells; routeNote = guide.name + (thr < 0.6 ? ' (narrow in places)' : ''); } }
  // first choice: a block (ground bounded by carriageways and kerbs) next to the point, its middle kept off
  if (!loop) (() => { const ST = flags([ROAD, GUTTER, CURBC, CROSS]), street = new Uint8Array(GN);
    for (let c = 0; c < GN; c++) { const f0 = 2 * ((c / GG) | 0) * W + 2 * (c % GG); street[c] = ST[code[f0]] | ST[code[f0 + 1]] | ST[code[f0 + W]] | ST[code[f0 + W + 1]]; }
    const blk = new Int32Array(GN).fill(-1), bEdge = [], bSize = [], st = new Int32Array(GN);
    for (let c0 = 0; c0 < GN; c0++) { if (street[c0] || blk[c0] >= 0) continue; const L = bSize.length; let sp = 0, n = 0, edge = false; st[sp++] = c0; blk[c0] = L;
      while (sp) { const c = st[--sp]; n++; const i = c % GG, j = (c / GG) | 0; if (i === 0 || j === 0 || i === GG - 1 || j === GG - 1) edge = true;
        for (const d of [i > 0 ? c - 1 : -1, i < GG - 1 ? c + 1 : -1, c - GG, c + GG]) if (d >= 0 && d < GN && !street[d] && blk[d] < 0) { blk[d] = L; st[sp++] = d; } }
      bSize.push(n); bEdge.push(edge); }
    const cands = []; { const seen = new Uint8Array(GN), q = new Int32Array(GN), got = new Set(); let qh = 0, qt = 0; q[qt++] = pc; seen[pc] = 1;
      while (qh < qt && cands.length < 4) { const c = q[qh++]; const L = blk[c]; if (L >= 0 && !got.has(L)) { got.add(L); if (!bEdge[L] && bSize[L] >= 800) cands.push(L); }
        const i = c % GG; for (const d of [i > 0 ? c - 1 : -1, i < GG - 1 ? c + 1 : -1, c - GG, c + GG]) if (d >= 0 && d < GN && !seen[d]) { seen[d] = 1; q[qt++] = d; } } }
    let pick = null;
    for (const L of cands) { if (runs >= 10) break; let a = -1, ad = 0; for (let c = 0; c < GN; c++) if (blk[c] === L && dRoad[c] > ad) { ad = dRoad[c]; a = c; }
      if (ad <= 3) continue; let cells = null, thr = 0.6;
      for (const [rim, t] of [[3, 0.6], [7, 0.6], [12, 0.6], [3, 0.45]]) { if (rim >= ad - 1 || runs >= 10) continue; const mid = new Uint8Array(GN); for (let c = 0; c < GN; c++) if (blk[c] === L && dRoad[c] > rim) mid[c] = 1;
        cells = tryLoop(safeAt(t, mid), a % GG, (a / GG) | 0, 60); if (cells) { thr = t; break; } }
      if (!cells) continue; const cand = { cells, thr, cross: crossings(cells), len: pathLen(cells), own: L === cands[0] };
      if (!pick || (pick.cross > 0 && cand.cross === 0 && cand.len >= 150) || (pick.len < 150 && cand.len >= 150 && cand.cross <= pick.cross)) pick = cand;
      if (pick.cross === 0 && pick.len >= 150) break; }
    if (pick) { loop = pick.cells; routeNote = 'loop round the block' + (pick.own ? '' : ' next to the point') + (pick.thr < 0.6 ? ' (narrow in places)' : ''); } })();
  // otherwise: round the nearest buildings or plots that lie wholly inside the map, at least 200 m
  const edgeLab = new Uint8Array(sizes.length); (() => { for (let c = 0; c < GN; c++) { const i = c % GG, j = (c / GG) | 0; if (lab[c] >= 0 && (i === 0 || j === 0 || i === GG - 1 || j === GG - 1)) edgeLab[lab[c]] = 1; } })();
  for (const thr of [0.6, 0.45, 0.38]) { if (loop || runs >= 16) break; const safe = safeAt(thr);
    for (const a of anchors) { if (loop || runs >= 16) break; if (edgeLab[lab[a]]) continue; loop = tryLoop(safe, a % GG, (a / GG) | 0, 200); if (loop) routeNote = 'loop round the nearest buildings' + (thr < 0.6 ? ' (narrow in places)' : ''); } }
  const tRouteEnd = performance.now(); let routePts, closed = true;
  const smooth = (p, cl) => { const n = p.length, out = []; for (let i = 0; i < n; i++) { let x = 0, z = 0, w = 0; for (let k = -2; k <= 2; k++) { const j = cl ? (i + k + n) % n : clamp(i + k, 0, n - 1); x += p[j][0]; z += p[j][1]; w++; } out.push([x / w, z / w]); } return out; };
  if (loop) routePts = resample(smooth(loop.map(cellXZ), true), 1.0, true);
  else (() => { // fallback: out and back along the nearest pavement, path or grass long enough for it: the patch nearest the
    // point is often only a scrap between two driveways or trees, so the others round it are tried too
    let one = null, some = false;
    for (const thr of [0.45, 0.38]) { if (one) break; const safe = safeAt(thr), comp = compOf(safe), near0 = new Map();
      for (let c = 0; c < GN; c++) if (safe[c]) { const L = comp[c]; if (safe.size[L] < 60) continue; const [x, z] = cellXZ(c), d = x * x + z * z, e = near0.get(L); if (!e) near0.set(L, { c, d }); else if (d < e.d) { e.d = d; e.c = c; } }
      const L = [...near0.values()].filter(e => e.d < 190 * 190).sort((p, q) => p.d - q.d).slice(0, 14); if (L.length) some = true;
      for (const { c: s } of L) { search(s % GG, (s / GG) | 0, safe, 0, 0, 0, 14000, -1); let far = -1, fd = -1; const [sx, sz] = cellXZ(s);
        for (let c = 0; c < GN; c++) if (dist[c * 2] < BIG) { const [x, z] = cellXZ(c), d = Math.hypot(x - sx, z - sz); if (d > fd) { fd = d; far = c; } }
        if (far < 0) continue; const there = resample(smooth(trace(far * 2).map(cellXZ), false), 1.0); if (there.length >= 40) { one = there.slice(0, 400); break; } } }
    if (!one) throw new Error(some ? 'The sidewalks and paths near this point are too short for a cleaning route.' : 'There are no sidewalks or paths wide enough for the robot near this point.');
    routePts = [...one, ...one.slice(0, -1).reverse()]; closed = false; routeNote = 'out and back (no loop found)'; })();
  // keep every point on drivable ground with room for the robot
  let tight = 0;
  (() => { for (const p of routePts) { if (clrAt(p[0], p[1]) >= 0.55) continue; let bx = p[0], bz = p[1], bc = clrAt(p[0], p[1]);
    for (let dj = -4; dj <= 4; dj++) for (let di = -4; di <= 4; di++) { const x = p[0] + di * CELL, z = p[1] + dj * CELL, c = clrAt(x, z); if (c > bc + 1e-6) { bc = c; bx = x; bz = z; } }
    p[0] = bx; p[1] = bz; if (bc < 0.6) tight++; } })();
  (() => { const out = []; const n = routePts.length;
    for (let k = 0; k < n; k++) { const a = routePts[k], b = routePts[(k + 1) % n]; out.push(a); if (!closed && k === n - 1) break; const g = Math.hypot(b[0] - a[0], b[1] - a[1]);
      for (let m = 1, q = Math.ceil(g); g > 1.5 && m < q; m++) { const x = a[0] + (b[0] - a[0]) * m / q, z = a[1] + (b[1] - a[1]) * m / q; if (clrAt(x, z) >= 0.25) out.push([x, z]); } }
    routePts = out; })();
  if (closed) { // start nearest the picked point (a campus loop's own start when that point is over 20 m from the loop); the road on the robot's right (as world_random and world_osm have it)
    const nearest = (x, z) => { let k0 = 0, kd = Infinity; routePts.forEach((p, k) => { const d = Math.hypot(p[0] - x, p[1] - z); if (d < kd) { kd = d; k0 = k; } }); return [k0, kd]; };
    let [k0, kd] = nearest(0, 0); if (guide && guide.start && kd > 20 && routeNote.startsWith(guide.name)) { k0 = nearest(...guide.start)[0]; faces = guide.face; } routePts = [...routePts.slice(k0), ...routePts.slice(0, k0)];
    if (shoelace(routePts) < 0) routePts = [routePts[0], ...routePts.slice(1).reverse()]; }
  const mainLen = polyLength(closed ? [...routePts, routePts[0]] : routePts);
  const routes = closed ? [{ name: guide && routeNote.startsWith(guide.name) ? guide.name : 'Loop round the block', pts: routePts, closed: true, length: mainLen }, { name: 'Loop, other way round', pts: [routePts[0], ...routePts.slice(1).reverse()], closed: true, length: mainLen }]
    : [{ name: 'Out and back', pts: routePts, closed: false, length: mainLen }, { name: 'Out only', pts: routePts.slice(0, Math.ceil(routePts.length / 2)), closed: false, length: mainLen / 2 }];
  return { routePts, closed, routeNote, runs, tight, mainLen, routes, tRoute, tRouteEnd };
  };
  const { routePts, closed, routeNote, runs, tight, mainLen, routes, tRoute, tRouteEnd } = findRoute();
  const r0 = routePts[0], r3 = routePts[Math.min(3, routePts.length - 1)], heading0 = Math.atan2(r3[0] - r0[0], r3[1] - r0[1]);
  const start = { x: r0[0], z: r0[1], h: heightAt(r0[0], r0[1]), heading: heading0 };
  // the first view when the start is in front of a landmark: from well back on the other side of the robot, low, so all of it
  // shows (nearer, the front hides the dome); then the view glides in to the robot (main.js placeCamera)
  if (faces) start.look = { yaw: Math.atan2(start.x - faces[0], start.z - faces[1]), pitch: 0.03, dist: 84, up: 0.19, fov: 28 };
  mark('route');

  // ---------- dock (collection point and charger) and drop zone, on drivable ground joined to the route ----------
  const reach = new Uint8Array(NC); (() => { const q = new Int32Array(NC); let qh = 0, qt = 0; const s0 = idx(r0[0], r0[1]); if (s0 >= 0) { q[qt++] = s0; reach[s0] = 1; }
    while (qh < qt) { const i = q[qh++], x = i % W; for (const j of [x > 0 ? i - 1 : -1, x < W - 1 ? i + 1 : -1, i - W, i + W]) if (j >= 0 && j < NC && !reach[j] && DRIVEOK[code[j]]) { reach[j] = 1; q[qt++] = j; } } })();
  const nearRoute = routePts.filter((_, k) => k < 25 || k > routePts.length - 25);
  const offRoute = (x, z) => { let m = Infinity; for (const p of nearRoute) m = Math.min(m, Math.hypot(p[0] - x, p[1] - z)); return m; };
  let dock = null, best = -Infinity;
  (() => { for (const need of [0.6, 0.42]) { if (dock) break;
    for (let dz = -14; dz <= 14; dz += 0.5) for (let dx = -14; dx <= 14; dx += 0.5) { if (dx * dx + dz * dz > 196) continue; const x = r0[0] + dx, z = r0[1] + dz, i = idx(x, z); if (i < 0 || !reach[i] || clr[i] < need) continue;
      const ex = x + Math.sin(heading0) * 2.6, ez = z + Math.cos(heading0) * 2.6, j = idx(ex, ez); if (j < 0 || !reach[j] || clr[j] < need) continue; if (near(x, z, 1.0) || near(ex, ez, 0.9)) continue;
      if (Math.abs(HT[i] - HT[j]) > 0.25) continue;
      const sc = Math.min(offRoute(x, z), offRoute(ex, ez), 1.6) * 3 + Math.min(clr[i], 1.2) * 1.5 + Math.min(clr[j], 1.2) - Math.hypot(dx, dz) * 0.15; if (sc > best) { best = sc; dock = { x, z, h: heightAt(x, z), heading: heading0 }; } } } })();
  if (!dock) dock = { x: r0[0], z: r0[1], h: heightAt(r0[0], r0[1]), heading: heading0 };
  const dropZone = { x: dock.x + Math.sin(heading0) * 2.6, z: dock.z + Math.cos(heading0) * 2.6 };

  // ---------- things left in the robot's way on the pavement along the route (world_osm.js) ----------
  const group = new THREE.Group(), props = new THREE.Group(); group.name = 'litterbot world'; group.add(props);
  if (rampVerts.length) { const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(rampVerts, 3)); g.computeVertexNormals();
    const m = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ color: 0xb4b0a6, roughness: 0.92, side: THREE.DoubleSide })); m.name = 'kerb ramps'; m.receiveShadow = true; group.add(m); }
  const tMat = new THREE.MeshStandardMaterial({ color: 0x6b4f35 }), coneGeo = new THREE.ConeGeometry(0.18, 0.7, 12), coneMat = new THREE.MeshStandardMaterial({ color: 0xff6a13 });
  const blockers = [], nBlock = opts.obstacles ?? 10, BLOCKOK = flags([WALK, PATH]);
  for (let k = 0, tries = 0; k < nBlock && tries < nBlock * 20; tries++) {
    const n = routePts.length; const ri = Rn.int(0, n - 1); if (closed ? Math.min(ri, n - ri) < 12 : ri < 12) continue; const p = routePts[ri], q2 = routePts[(ri + 1) % n];
    const a = Math.atan2(q2[0] - p[0], q2[1] - p[1]), off = Rn() < 0.15 ? Rn.range(-0.4, 0.4) : (Rn() < 0.5 ? -1 : 1) * Rn.range(0.6, 0.95),
       x = p[0] + Math.cos(a) * off, z = p[1] - Math.sin(a) * off, i = idx(x, z);
    if (i < 0 || !BLOCKOK[code[i]] || near(x, z, 0.6) || Math.hypot(x - dock.x, z - dock.z) < 4.5 || Math.hypot(x - dropZone.x, z - dropZone.z) < 4.5) continue; const y = heightAt(x, z);
    const kind = Rn.weighted(['cone', 'cones', 'barrier', 'branch', 'scooter', 'sign'], [3, 2, 2, 2, 2, 1]);
    if (kind === 'cone' || kind === 'cones') { const m = kind === 'cones' ? 3 : 1; for (let q = 0; q < m; q++) { const ox = x + Math.sin(a) * q * 0.9, oz = z + Math.cos(a) * q * 0.9; const c = new THREE.Mesh(coneGeo, coneMat); c.position.set(ox, heightAt(ox, oz) + 0.35, oz); c.castShadow = true; props.add(c); addObs(ox, oz, 0.2, 0.7, 'traffic cone'); } }
    else if (kind === 'barrier') { const g = new THREE.Mesh(new THREE.BoxGeometry(1.4, 0.9, 0.08), new THREE.MeshStandardMaterial({ color: 0xf2f2f2 })); g.position.set(x, y + 0.45, z); g.rotation.y = a + Math.PI / 2 + Rn.range(-0.3, 0.3); g.castShadow = true; props.add(g);
      const s2 = Math.cos(g.rotation.y), c2 = Math.sin(g.rotation.y); for (const u of [-0.5, 0, 0.5]) addObs(x + u * s2, z - u * c2, 0.2, 0.9, 'A-frame barrier'); }
    else if (kind === 'branch') { const g = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.1, 2.2, 6), tMat); g.rotation.z = Math.PI / 2; g.rotation.y = a + Rn.range(-1, 1); g.position.set(x, y + 0.1, z); g.castShadow = true; props.add(g);
      for (const u of [-0.8, 0, 0.8]) addObs(x + u * Math.cos(g.rotation.y), z - u * Math.sin(g.rotation.y), 0.15, 0.2, 'fallen branch'); }
    else if (kind === 'scooter') { const g = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.15, 1.1), new THREE.MeshStandardMaterial({ color: 0x2a9d6a })); g.position.set(x, y + 0.12, z); g.rotation.y = Rn.range(0, 6.28); g.castShadow = true; props.add(g);
      for (const u of [-0.4, 0, 0.4]) addObs(x + u * Math.sin(g.rotation.y), z + u * Math.cos(g.rotation.y), 0.18, 0.3, 'e-scooter (lying)'); }
    else { const g = new THREE.Mesh(new THREE.BoxGeometry(0.7, 1.1, 0.06), new THREE.MeshStandardMaterial({ color: 0xffb000 })); g.position.set(x, y + 0.55, z); g.rotation.y = a + Math.PI / 2; g.castShadow = true; props.add(g); addObs(x, z, 0.38, 1.1, 'sidewalk sign'); }
    blockers.push({ x, z, kind }); k++; }
  { // (station) the collection station and charger at the dock (station.js), turned so the station stands on free ground
    const site = buildDockSite({ dock, surfaceAt, heightAt, route: routePts, obstacles, segments, dropZone, groundAt: fineAt }); props.add(site.group); for (const o of site.obstacles) addObs(o.x, o.z, o.r, o.h, o.kind); dock.station = site; dock.park = site.parkPose;  }

  // ---------- litter: pavement, gutter and verge cells within 6 m of the route, and round benches, bins and bus stops ----------
  const corridor = new Uint8Array(NC); (() => { const offs = []; for (let dj = -24; dj <= 24; dj++) for (let di = -24; di <= 24; di++) if (di * di + dj * dj <= 576) offs.push([di, dj]);
    for (const p of routePts) { const i0 = Math.floor((p[0] - X0) * INV), j0 = Math.floor((p[1] - Z0) * INV); for (const [di, dj] of offs) { const i = i0 + di, j = j0 + dj; if (i >= 0 && j >= 0 && i < W && j < H) corridor[j * W + i] = 1; } } })();
  const Lg = [], Lw = [], Lgr = []; (() => { for (let i = 0; i < NC; i++) { if (!corridor[i]) continue; const c = code[i]; if (c === GUTTER) Lg.push(i); else if (c === WALK || c === PATH) Lw.push(i); else if (c === GRASS || c === VERGE) Lgr.push(i); } })();
  const hots = [...furniture, ...blockers.slice(0, 3)].filter(h => { const i = idx(h.x, h.z); return i >= 0 && corridor[i]; });
  const litter = [];
  const blocked = (x, z, r) => { for (const o of obsGrid.query(x, z, r + 1)) if (!o.dyn && Math.hypot(o.x - x, o.z - z) < o.r + r) return true; return false; };
  // Earth Drive's traffic lanes: no litter where a car's body passes (a car never drives over a piece of litter)
  const laneGrid = new Grid(4);
  for (const Ln of Rd.graph.lanes) { const P = Ln.pts; if (!P) continue; for (let k = 1; k < P.length; k++) { const a = P[k - 1], b = P[k], mx = (a.x + b.x) / 2, mz = (a.z + b.z) / 2; if (!inBox(mx, mz, 6)) continue; laneGrid.add([a.x, a.z, b.x, b.z], mx, mz, Math.hypot(b.x - a.x, b.z - a.z) / 2 + 0.1); } }
  const onLane = (x, z, d) => { for (const g of laneGrid.query(x, z, d + 0.5)) { const dx = g[2] - g[0], dz = g[3] - g[1], l2 = dx * dx + dz * dz || 1, t = clamp(((x - g[0]) * dx + (z - g[1]) * dz) / l2, 0, 1); if (Math.hypot(x - g[0] - dx * t, z - g[1] - dz * t) < d) return true; } return false; };
  const LANE_CLEAR = 1.6; // m from a lane's middle: half a wide car, a car cutting a corner, the piece's own size
  function spawnLitter(perHundred = 30, r = Rn) {
    const count = Math.round(mainLen / 100 * perHundred), kinds = ['gutter', 'walk', 'grass', 'hotspot'], lists = { gutter: Lg, walk: Lw, grass: Lgr };
    const wts = [Lg.length ? 3 : 0, Lw.length ? 4 : 0, Lgr.length ? 2 : 0, hots.length ? 2 : 0]; if (!wts.some(w => w)) return 0; let made = 0;
    for (let tries = 0; made < count && tries < count * 40 + 100; tries++) {
      const where = r.weighted(kinds, wts); let x, z;
      if (where === 'hotspot') { const h = r.pick(hots); const a = r.range(0, 6.28), rr = r.range(0.4, 2.2); x = h.x + Math.cos(a) * rr; z = h.z + Math.sin(a) * rr; }
      else { const L = lists[where]; const i = L[Math.floor(r() * L.length)]; x = X0 + ((i % W) + r()) * CELL; z = Z0 + (((i / W) | 0) + r()) * CELL; }
      const i = idx(x, z); if (i < 0 || !LITTER_OK[code[i]] || blocked(x, z, 0.15) || onLane(x, z, LANE_CLEAR)) continue;
      // on the drawn surface, never across a kerb's edge or a ramp's (it would hang half in the air or half in the kerb):
      // the ground under its middle and the ends of its longest side within 1.2 cm, resting on the highest of them
      const type = pickType(r, opts.shares), yaw = r.range(0, 6.28), half = Math.max(...TYPES[type].size) / 2;
      const hs = [fineAt(x, z), fineAt(x + half, z), fineAt(x - half, z), fineAt(x, z + half), fineAt(x, z - half)];
      if (Math.max(...hs) - Math.min(...hs) > 0.012) continue;
      const it = makeItem(type, x, z, yaw, Math.max(...hs)); litter.push(it); group.add(it.mesh); made++; }
    return made;
  }
  if (opts.models) await opts.models; // the robot and the litter models, loaded meanwhile (main.js)
  say('Spreading litter'); spawnLitter(opts.density ?? 30);

  // ---------- Earth Drive's traffic and pedestrians, round the robot ----------
  say('Getting the traffic and the people ready (Earth Drive)');
  D.onfoot.pos.set(start.x, start.h, start.z);
  if (!noTraffic) { try { if (warm) await warm; if (D.carEnvP) await D.carEnvP; if (trafPre) await trafPre; D.makeTraffic(); if (D.traffic && D.traffic.preload) await D.traffic.preload(R3, camera); } catch (e) { console.warn('traffic', e); } }
  if (!noPeds) { try { await pedsP; if (D.peds) await D.peds.start(); if (CW && D.peds) CW.people(D.peds); } catch (e) { console.warn('peds', e); D.peds = null; } }
  // Earth Drive's people step aside for a person on foot by 0.75 m, which is not enough for a robot 0.7 m wide: here
  // they keep to the far side of their pavement when the robot is ahead of them, and someone standing about (on the
  // phone, waiting) right in front of it moves on (an instance wrap: peds.js itself is unchanged)
  if (D.peds) { const PD = D.peds, walk0 = PD.walk.bind(PD), stand0 = PD.stand.bind(PD), q = {};
    const robotNear = (P, reach) => { const r = D.onfoot.robot; if (!r) return null; const dx = r.x - P.x, dz = r.z - P.z; return dx * dx + dz * dz < reach * reach ? r : null; };
    // the things a person may not walk into: the robot's box (body and wheels) and the collection station's footprint
    const BODY = 0.26; // a person's half width
    const inside = (x, z) => {
      const r = D.onfoot.robot;
      if (r) { const c = Math.cos(r.heading), s = Math.sin(r.heading), dx = x - r.x, dz = z - r.z, lx = dx * c - dz * s, lz = dx * s + dz * c;
        if (Math.hypot(lx - clamp(lx, -r.width / 2, r.width / 2), lz - clamp(lz, -r.length / 2, r.length / 2)) < BODY + 0.08) return true; }
      const st = dock.station; if (st && st.obstacles) for (const o of st.obstacles) if (Math.hypot(o.x - x, o.z - z) < o.r + BODY) return true;
      return false;
    };
    const stationNear = (P) => { const st = dock.station; if (!st) return null; const dx = dock.x - P.x, dz = dock.z - P.z; return dx * dx + dz * dz < 25 ? { x: dock.x, z: dock.z } : null; };
    PD.walk = (P, dt, cars) => {
      for (const r of [P.path && robotNear(P, 4.5), P.path && stationNear(P)]) {
        if (!r) continue; const fx = Math.sin(P.yaw), fz = -Math.cos(P.yaw), dx = r.x - P.x, dz = r.z - P.z, ahead = dx * fx + dz * fz;
        if (ahead > -0.5 && Math.abs(dx * -fz + dz * fx) < 1.8) {
          PD.at(P.path, P.s, q); const l = Math.hypot(q.dx, q.dz) || 1, side = P.path.side || 1;
          const rl = (((r.x - q.x) * -q.dz + (r.z - q.z) * q.dx) / l) * side, wmax = Math.max(0.4, Math.min(1.8, (P.path.w || 2) * 0.5 - 0.2));
          P.lat = rl > 0 ? -wmax : wmax; } }
      const x0 = P.x, z0 = P.z, s0 = P.s, d0 = P.dir, path0 = P.path, wasIn = inside(x0, z0);
      const out = walk0(P, dt, cars);
      // the step would take them into the robot or the station: they stay where they were and wait a moment; after a
      // few waits they turn round (someone already inside, when the robot drove up to them, may walk on out of it)
      if (!wasIn && P.state === 'walk' && inside(P.x, P.z)) {
        P.x = x0; P.z = z0; P.s = s0; P.dir = d0; P.path = path0; P.waits = (P.waits || 0) + 1;
        if (P.waits >= 3) { P.waits = 0; P.dir = -P.dir; } else { P.state = 'stand'; P.t = 0.8 + Math.random() * 0.8; if (P.p && P.p.play) P.p.play('idle'); } }
      return out;
    };
    PD.stand = (P, dt, cars) => { if (!P.partner && P.path && P.t > 0.3 && robotNear(P, 2.6)) P.t = 0.3; return stand0(P, dt, cars); };
  }
  mark('traffic');
  // what the simulator sees of them: people as moving circles, cars as moving points for the radar
  const peds = [], cars = [], pedOf = new Map(), carOf = new Map();
  let pend = 0, robotRef = null;
  const player = { x: 0, z: 0, heading: 0, speed: 0, vehicle: null };
  function mirror(used) {
    const P = D.peds ? D.peds.list : [], T = D.traffic ? D.traffic.list : [];
    const seenP = new Set(); peds.length = 0;
    for (const p of P) { if (p.state === 'down') continue; let m = pedOf.get(p); if (!m) { m = { x: p.x, z: p.z, r: 0.3, h: 1.7, kind: 'pedestrian', dyn: true, vx: 0, vz: 0 }; pedOf.set(p, m); }
      else if (used > 1e-3) { m.vx = (p.x - m.x) / used; m.vz = (p.z - m.z) / used; }
      m.x = p.x; m.z = p.z; seenP.add(p); peds.push(m); }
    for (const k of pedOf.keys()) if (!seenP.has(k)) pedOf.delete(k);
    const seenC = new Set(); cars.length = 0;
    for (const c of T) { let m = carOf.get(c); if (!m) { m = { x: c.x, z: c.z, kind: 'car', vx: 0, vz: 0 }; carOf.set(c, m); }
      const fx = Math.sin(c.yaw), fz = -Math.cos(c.yaw); m.vx = fx * c.v; m.vz = fz * c.v; m.x = c.x; m.z = c.z; seenC.add(c); cars.push(m); }
    for (const k of carOf.keys()) if (!seenC.has(k)) carOf.delete(k);
  }
  mirror(0);
  function update(dt, robot) { pend += dt; robotRef = robot; }
  // every frame, before the draw (setupView's E.frame): the simulated time since the last frame in steps of 0.1 s
  function frameEarth(real, robot, cam) {
    if (robot) { D.onfoot.pos.set(robot.x, robot.y, robot.z); D.onfoot.robot = robot; player.x = robot.x; player.z = robot.z; player.heading = (180 - robot.heading * 180 / Math.PI + 360) % 360; player.speed = robot.v || 0; }
    const used = Math.min(pend, 1.0); let left = used, n = 0; pend = 0;
    while (left > 1e-4 && n < 10) { const d = Math.min(0.1, left); SIG.tick(d); if (D.traffic) D.traffic.update(d, player); if (D.peds) D.peds.update(d); left -= d; n++; }
    if (used > 0) mirror(used - left);
    if (D.propsObj && D.propsObj.update) D.propsObj.update(real, cam);
    if (D.parked) D.parked.update(cam);
    if (CW) CW.frame(cam);
    syncWeather();
  }
  // the sun where the simulator's clock has it (Earth Drive's weather.js, by the hour at the place); a time set by
  // hand in Earth Drive's settings (O) is left alone from then on
  let wxHour = null, wxOwn = false;
  function syncWeather() {
    const Wx = G.weather, sim = window.__lb; if (!Wx || !sim || !sim.clock || wxOwn) return;
    if (wxHour !== null && Math.abs(Wx.hour - wxHour) > 1e-3) { wxOwn = true; return; }
    const d = sim.clock(), z = Math.round(lon / 15), h = ((d.getUTCHours() + d.getUTCMinutes() / 60 + d.getUTCSeconds() / 3600 + z) % 24 + 24) % 24;
    if (wxHour === null || Math.abs(h - wxHour) > 0.05) { Wx.real = false; if (wxHour === null) Wx.weather = Q.get('weather') || 'clear'; Wx.hour = h; wxHour = Wx.hour; try { Wx.apply(false); } catch (e) { console.warn('weather', e); } }
  }

  // ---------- the camera at the start, its ground loaded, every shader built (drive.start) ----------
  say('Getting the pictures and shaders ready');
  clearInterval(looker); // the first view (main.js placeCamera), its ground asked for while the last shaders are built
  { const g = heightAt(start.x, start.z), a = heading0 + Math.PI + 0.35; camera.position.set(start.x + Math.sin(a) * 3.9, g + 2.0, start.z + Math.cos(a) * 3.9); camera.lookAt(start.x, g + 0.45, start.z);
    const k = start.look; if (k) { camera.position.set(start.x + Math.sin(k.yaw) * k.dist, g + 0.45 + Math.sin(k.pitch) * k.dist, start.z + Math.cos(k.yaw) * k.dist); camera.rotation.set(k.up - k.pitch, k.yaw, 0, 'YXZ'); } camera.updateMatrixWorld(); }
  scene.add(group);
  await shaders0; mark('shaders0'); await D.compileScene(scene, null, 25000); mark('compile');
  texStop = true; try { await D.settle(15000); } catch (e) { console.warn('settle', e); } mark('settle');
  // the satellite ground as the first view will show it, in before the loading screen goes (8 s at most)
  { const t0 = performance.now(), T = G.world.tiles; let quiet = 0; say('Loading the satellite ground');
    // (what is still on its way after 0.6 s is far off, as long as the ground under the robot is there in detail)
    const fine = () => { let ok = false; T.group.updateMatrixWorld(); T.group.traverse(o => { if (ok || !o.isMesh || !o.geometry || !o.visible) return; if (!o.geometry.boundingSphere) o.geometry.computeBoundingSphere(); const b = o.geometry.boundingSphere; if (b.radius > 260) return;
      const p = b.center.clone().applyMatrix4(o.matrixWorld); if (Math.hypot(p.x - start.x, p.z - start.z) < b.radius) ok = true; }); return ok; };
    while (T && T.stats && performance.now() - t0 < 8000 && quiet < 3) { await sleep(60); const st = T.stats; if (performance.now() - t0 > 600 && fine()) break; quiet = st.visible > 0 && st.downloading + st.parsing + (st.queued || 0) === 0 ? quiet + 1 : 0; } }
  mark('ground');
  try { await D.gpuIdle(8000); } catch (e) {}
  scene.remove(group);
  D.holdRender = false; G.gate.fast = false; D.active = true; D.activeAt = performance.now();
  mark('ready');

  // ---------- top-down picture for the phone app: the raster's colours, then satellite tiles over them as they arrive ----------
  const rgba = new Uint8Array(NC * 4);
  (() => { for (let i = 0; i < NC; i++) { const c = code[i]; let col = RGB[c]; if (c === CROSS && stripe[i]) col = 0xe9e9e4; const nz = ((((i * 2654435761) >>> 0) >>> 27) - 16) * (c === GRASS || c === VERGE ? 1.6 : 0.6);
    const r = (col >> 16) + nz, g = ((col >> 8) & 255) + nz, b = (col & 255) + nz; rgba[i * 4] = r < 0 ? 0 : r > 255 ? 255 : r; rgba[i * 4 + 1] = g < 0 ? 0 : g > 255 ? 255 : g; rgba[i * 4 + 2] = b < 0 ? 0 : b > 255 ? 255 : b; rgba[i * 4 + 3] = 255; } })();
  const geo = { lat, lon, toLatLon: (x, z) => { const g = unproject(x, z); return [g.lat, g.lon]; }, fromLatLon: (la, lo) => project(la, lo) };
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
  let crossed = 0; (() => { const route = routes[0].pts, n = route.length; let was = code[idx(...route[n - 1])] === CROSS; for (const p of route) { const on = code[idx(p[0], p[1])] === CROSS; if (on && !was) crossed++; was = on; } if (!closed) crossed = Math.round(crossed / 2); })();
  const B = D.bldgObj, bst = B && B.stats ? B.stats : {};
  const objCount = Object.entries(counts).sort((a, b) => b[1] - a[1]).slice(0, 6).map(([k, v]) => `${v} ${k}`).join(', ');
  const info = {
    Place: name || `${lat.toFixed(5)}, ${lon.toFixed(5)}`,
    World: CW ? 'The campus modelled from photographs, lidar and OpenStreetMap, in Earth Drive\'s open world (leonzhao.dev/car)' : 'Earth Drive\'s open world (leonzhao.dev/car): terrain, satellite picture, roads, pavements, buildings, props, trees, traffic and people',
    Streets: `${edges.length} street pieces, ${nCross} painted crossings, ${nPaths} footpaths`,
    Pavements: `${(nWalkCells * CELL * CELL).toFixed(0)} m² in the 400 × 400 m map${nPaved ? `, ${(nPaved * CELL * CELL).toFixed(0)} m² of open paving` : ''}`,
    Buildings: `${bShapes.length} in the map (Earth Drive built ${bst.buildings ?? '?'} round the point)`,
    'In the way': objCount || 'nothing mapped', People: `${D.peds ? D.peds.list.length : 0} pedestrians and Earth Drive's traffic (up to ${(G.quality && G.quality.p && G.quality.p.traffic) || 24} cars)`,
    Route: `${mainLen.toFixed(0)} m, ${routeNote}, ${crossed ? `crosses ${crossed} street${crossed > 1 ? 's' : ''}` : 'no street crossings'}${tight ? `, ${tight} points with under 0.6 m to spare` : ''}`,
    Ground: CW ? 'USGS 3DEP lidar on the campus, Terrarium elevation round it' : 'real heights (Terrarium elevation), street heights from Earth Drive',
    'Map data': 'OpenStreetMap contributors (ODbL), Overture Maps', 'Map picture': 'Esri, Maxar, Earthstar Geographics', Elevation: 'Mapzen, AWS Open Data',
    Models: 'cars and people: see CREDITS.md',
  };
  say(`Ready: ${mainLen.toFixed(0)} m route, ${litter.length} pieces of litter`);
  const map0 = mapCanvas(3); // the phone's map: its satellite picture starts coming in now
  const W0 = {
    kind: 'osm', earth: true, seed, group, bounds: { minX: X0, maxX: X1, minZ: Z0, maxZ: Z1 }, surfaceAt, heightAt, fineAt, ramps: ramps.length, rampWhy, rayStats: RAY.stats, obstacles, segments, peds, cars, litter, spawnLitter,
    start, dock, dropZone, routes, info, update, frame: frameEarth, mapCanvas: (px = 3) => px === 3 ? map0 : mapCanvas(px), geo,
    stats: { times, lattice: SN, latticeMs: Math.round(tLattice), surfaceMs: Math.round(tSurf), calls: nCalls, exact: nExact, walkCells: nWalkCells, steps: nStep, routeMs: Math.round(tRouteEnd - tRoute), searches: runs, segments: segments.length, obstacles: obstacles.length, counts },
    drive: D, campus: CW,
  };
  E.world = W0;
  return W0;
}
