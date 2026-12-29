// LitterBot X: the phone app from LitterBot's documents (Map, Stats, Trash Data, Settings), working
// against the simulated robot: send it out, pick or draw a route, pause, stop, take over by hand.
import { TYPES, BINS } from './litter.js?v=13';
import { SPEC, binCapacityL } from './robot.js?v=13';
import { resample, polyLength } from './util.js?v=13';

const LB = 0.453592; const MI = 1609.344;
const el = (tag, cls, html) => { const e = document.createElement(tag); if (cls) e.className = cls; if (html !== undefined) e.innerHTML = html; return e; };
const fmtTime = (d) => d.toLocaleTimeString([], { hour: 'numeric', minute: '2-digit', timeZone: window.__lb?.tz });

export class App {
  constructor(root, sim) {
    this.sim = sim; this.tab = 'map'; this.editing = false; this.draw = null; this.root = root;
    root.innerHTML = `
      <div class="ph-status"><span class="ph-clock">12:34</span><span class="ph-notch"></span><span class="ph-batt"><i></i><b>100%</b></span></div>
      <div class="ph-body">
        <section data-tab="map">
          <header class="ph-head"><span class="ph-logo"><svg viewBox="0 0 24 24"><rect x="3" y="5" width="18" height="15" rx="3"/><path d="M7 9h10M8 12.5h8" /></svg></span>LitterBot X</header>
          <div class="ph-map"><canvas></canvas><button class="ph-locate" title="Centre on LitterBot">➤</button><div class="ph-edit hidden"></div></div>
          <div class="ph-row"><b class="ph-dist">–</b><span class="ph-last"></span></div>
          <div class="ph-line"><span class="ph-clean"></span><span class="ph-mode"></span></div>
          <div class="ph-line ph-eta"></div>
          <div class="ph-btns"><button class="b-edit">Edit Route</button><button class="b-go green">Send out</button><button class="b-stop red">Stop</button></div>
          <div class="ph-est"><span>Estimated Trash</span><b class="est-lb">0.0 lbs</b></div><div class="ph-grad"><i class="est-bar"></i></div>
          <div class="ph-cards"><div class="ph-card"><small>Shoulder Cleanup</small><b class="c-shoulder">–</b></div><div class="ph-card"><small>Trash Hotspot</small><b class="c-hot">–</b></div></div>
          <div class="ph-warn"></div>
        </section>
        <section data-tab="stats" class="hidden">
          <h2>Analytics</h2>
          <div class="ph-box"><h3>Common Litter Types</h3><div class="rings"></div></div>
          <div class="ph-box"><h3>Frequent Trash Zones</h3><div class="zones"></div></div>
          <div class="ph-box"><h3>Sorting</h3><div class="sorting"></div></div>
        </section>
        <section data-tab="data" class="hidden">
          <div class="bags-head"><span class="bag-ico">●</span><b class="bags-n">12</b></div><div class="bags-sub">Trash Bags Remaining</div>
          <div class="ph-box"><small>Cleaning Time</small><div class="ct"><b class="ct-min">0 min</b><span class="ct-span"></span></div><div class="ph-grad thin"><i class="ct-bar"></i></div></div>
          <div class="ph-box"><small>Estimated Trash</small><b class="big est2">0.0 lbs</b></div>
          <div class="ph-box"><small>Bins</small><div class="binsv"></div></div>
          <div class="ph-box"><small>Weight by Trash Type</small><div class="wtype"></div></div>
          <div class="ph-btns two"><button class="b-go2 green">Pause</button><button class="b-stop2">Stop</button></div>
        </section>
        <section data-tab="settings" class="hidden">
          <h2>Settings</h2>
          <label class="set">Confidence threshold <b class="thr-v">80%</b><input class="thr" type="range" min="50" max="95" step="1" value="80"><small>Below this the item goes to the review bin (80% in LitterBot's product text, 90% in the pitch script).</small></label>
          <label class="set">Bin volume <select class="binsrc"><option value="cad">CAD model</option><option value="slide">Slides: 70 gal</option></select><small class="binsrc-note"></small></label>
          <label class="set">Laps per mission <select class="laps"><option>1</option><option>2</option><option>3</option><option>5</option></select></label>
          <label class="set">Manual override <button class="b-manual">Take control</button><small>W A S D or arrows to drive, E to pick up the nearest item in reach, Q to open or close the claw.</small></label>
          <label class="set">Theme <select class="theme"><option value="light">Light</option><option value="dark">Dark</option></select></label>
          <div class="set"><small>Robot ID LB-0001 · firmware sim-1 · ${SPEC.bagsPerRoll} bags per roll per bin</small></div>
        </section>
      </div>
      <nav class="ph-tabs"><button data-t="map" class="on">Map</button><button data-t="stats">Stats</button><button data-t="data">Trash Data</button><button data-t="settings">Settings</button></nav>`;
    this.$ = (s) => root.querySelector(s);
    root.querySelectorAll('.ph-tabs button').forEach(b => b.onclick = () => this.show(b.dataset.t));
    this.$('.b-go').onclick = () => this.goPressed(); this.$('.b-go2').onclick = () => this.goPressed();
    this.$('.b-stop').onclick = () => this.sim.auto.stop(); this.$('.b-stop2').onclick = () => this.sim.auto.stop();
    this.$('.b-edit').onclick = () => this.editRoute();
    this.$('.thr').oninput = (e) => { this.sim.auto.threshold = e.target.value / 100; this.$('.thr-v').textContent = e.target.value + '%'; };
    this.$('.laps').onchange = (e) => { this.sim.opts.laps = +e.target.value; };
    this.$('.binsrc').onchange = (e) => { const r = this.sim.robot; r.capSource = e.target.value; r.capL = binCapacityL(e.target.value); r.updateBinLevels(); this.binNote(); this.sim.log(`Bin volume set to ${e.target.value === 'cad' ? 'the CAD model' : 'the slides (70 gal)'}.`); }; this.binNote();
    this.$('.theme').onchange = (e) => root.classList.toggle('dark', e.target.value === 'dark');
    this.$('.b-manual').onclick = () => this.sim.setManual(!this.sim.auto.manual);
    this.$('.ph-locate').onclick = () => { this.follow = true; };
    this.mapCv = this.$('.ph-map canvas'); this.mapCtx = this.mapCv.getContext('2d');
    this.mapCv.addEventListener('click', (e) => this.mapClick(e));
    this.routeIdx = 0; this.custom = null; this.follow = false;
    this.setWorld(sim.world);
  }
  binNote() { const c = binCapacityL('cad'), s = binCapacityL('slide'); const sum = (o) => Object.values(o).reduce((a, b) => a + b, 0); this.$('.binsrc-note').textContent = `CAD compartments, floor to rim, dividers carried to the floor = ${sum(c).toFixed(0)} L (${(sum(c) / 3.785).toFixed(1)} gal). Slides: ${sum(s).toFixed(0)} L (70 gal).`; }
  setWorld(world) { this.world = world; this.base = world.mapCanvas(3); this.tilesIn = 0; this.base.canvas.addEventListener('tile', () => { this.tilesIn++; }); this.bgKey = null; this.custom = null; this.routeIdx = 0; this.density = null; }
  show(t) { this.tab = t; this.root.querySelectorAll('section').forEach(s => s.classList.toggle('hidden', s.dataset.tab !== t)); this.root.querySelectorAll('.ph-tabs button').forEach(b => b.classList.toggle('on', b.dataset.t === t)); this.update(true); }
  goPressed() { const A = this.sim.auto; if (!A.mission || A.mission.done || A.state === 'done' || A.state === 'idle') { this.sim.setManual(false); A.start(this.routeIdx, this.custom); } else A.pause(); this.update(true); }
  route() { return this.custom || this.world.routes[this.routeIdx]; }
  // ---------- route editing ----------
  editRoute() {
    const box = this.$('.ph-edit'); this.editing = !this.editing; box.classList.toggle('hidden', !this.editing); if (!this.editing) { this.draw = null; return; }
    box.innerHTML = `<div class="ed-title">Choose a route</div>` + this.world.routes.map((r, i) => `<button data-r="${i}" class="${!this.custom && i === this.routeIdx ? 'on' : ''}">${r.name} · ${(r.length / MI).toFixed(2)} mi</button>`).join('') +
      `<button data-r="draw" class="${this.custom ? 'on' : ''}">Draw a route on the map</button><div class="ed-hint hidden">Tap points along the sidewalk. <a data-a="undo">Undo</a> · <a data-a="done">Done</a></div>`;
    box.querySelectorAll('button').forEach(b => b.onclick = () => { if (b.dataset.r === 'draw') { this.draw = []; box.querySelector('.ed-hint').classList.remove('hidden'); box.querySelectorAll('button').forEach(x => x.classList.toggle('on', x === b)); } else { this.routeIdx = +b.dataset.r; this.custom = null; this.editing = false; box.classList.add('hidden'); this.sim.log(`Route set to "${this.route().name}".`); } });
    box.querySelector('[data-a=undo]').onclick = () => { this.draw?.pop(); }; box.querySelector('[data-a=done]').onclick = () => this.finishDraw();
  }
  finishDraw() {
    const d = this.draw; this.draw = null; this.editing = false; this.$('.ph-edit').classList.add('hidden'); if (!d || d.length < 2) return;
    const closed = d.length > 2 && Math.hypot(d[0][0] - d[d.length - 1][0], d[0][1] - d[d.length - 1][1]) < 15; const pts = resample(closed ? d.slice(0, -1) : d, 1, closed);
    this.custom = { name: 'Drawn route', pts, closed, length: polyLength(closed ? [...pts, pts[0]] : pts) }; this.sim.log(`Drawn route: ${this.custom.length.toFixed(0)} m, ${closed ? 'a loop' : 'one way'}.`);
  }
  mapClick(e) {
    if (!this.draw) return; const rect = this.mapCv.getBoundingClientRect(); const px = (e.clientX - rect.left) / rect.width * this.mapCv.width, py = (e.clientY - rect.top) / rect.height * this.mapCv.height;
    const v = this.view; const x = v.x0 + px / v.s, z = v.z0 + py / v.s; this.draw.push([x, z]);
  }
  // ---------- drawing ----------
  drawMap() {
    const cv = this.mapCv, c = this.mapCtx; const W = cv.clientWidth * devicePixelRatio | 0, H = cv.clientHeight * devicePixelRatio | 0; if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
    const B = this.base; const r = this.sim.robot; const route = this.route();
    // view: fit the route, or follow the robot zoomed in
    const xs = route.pts.map(p => p[0]), zs = route.pts.map(p => p[1]); let x0 = Math.min(...xs) - 12, x1 = Math.max(...xs) + 12, z0 = Math.min(...zs) - 12, z1 = Math.max(...zs) + 12;
    if (this.follow) { x0 = r.x - 30; x1 = r.x + 30; z0 = r.z - 30 * H / W; z1 = r.z + 30 * H / W; }
    const s = Math.min(W / (x1 - x0), H / (z1 - z0)); const cx = (x0 + x1) / 2, cz = (z0 + z1) / 2; const vx0 = cx - W / s / 2, vz0 = cz - H / s / 2; this.view = { x0: vx0, z0: vz0, s };
    const P = (x, z) => [(x - vx0) * s, (z - vz0) * s];
    // the ground and the coloured route are kept as one picture while the view and what was seen stay the same
    const dens = this.routeDensity(route), key = [W, H, vx0.toFixed(2), vz0.toFixed(2), s.toFixed(3), route.name, route.pts.length, this._densN, this.tilesIn].join('|');
    if (!this.bg) { this.bg = document.createElement('canvas'); this.bgCtx = this.bg.getContext('2d'); }
    if (this.bgKey !== key) { this.bgKey = key; if (this.bg.width !== W || this.bg.height !== H) { this.bg.width = W; this.bg.height = H; } this.drawMapBase(this.bgCtx, B, route, dens, W, H, s, vx0, vz0, P); }
    c.drawImage(this.bg, 0, 0);
    // done part of the route
    const A = this.sim.auto; if (A.mission && A.mission.route === route) { c.strokeStyle = 'rgba(255,255,255,0.9)'; c.lineWidth = 3; c.beginPath(); const st = A.mission.startRi, n = route.pts.length; const done = A.mission.laps > 0 ? n : (A.mission.ri - st + n) % n; for (let k = 0; k <= done; k++) { const p = route.pts[(st + k) % n]; k ? c.lineTo(...P(p[0], p[1])) : c.moveTo(...P(p[0], p[1])); } c.stroke(); }
    // markers: start, end, dock, drop zone, bags left there
    const mark = (x, z, col, txt) => { const [a, b] = P(x, z); c.fillStyle = col; c.beginPath(); c.arc(a, b, 7 * devicePixelRatio, 0, 7); c.fill(); c.fillStyle = '#fff'; c.font = `bold ${9 * devicePixelRatio}px system-ui`; c.textAlign = 'center'; c.fillText(txt, a, b + 3 * devicePixelRatio); };
    const st = route.pts[0], en = route.closed ? route.pts[0] : route.pts[route.pts.length - 1];
    mark(this.world.dropZone.x, this.world.dropZone.z, '#c98d16', 'L'); mark(this.world.dock.x, this.world.dock.z, '#3b61b4', 'C'); mark(st[0], st[1], '#2fbf71', 'S'); if (!route.closed) mark(en[0], en[1], '#e2483d', 'E');
    // litter LitterBot has seen and not picked (from its own camera)
    for (const T of this.sim.perception.tracks.values()) if (T.confirmed && !T.false && T.item.state === 'ground') { const [a, b] = P(T.item.x, T.item.z); c.fillStyle = '#ffd23f'; c.fillRect(a - 2, b - 2, 4, 4); }
    // drawing in progress
    if (this.draw) { c.strokeStyle = '#33d6ff'; c.lineWidth = 3; c.beginPath(); this.draw.forEach((p, i) => i ? c.lineTo(...P(p[0], p[1])) : c.moveTo(...P(p[0], p[1]))); c.stroke(); for (const p of this.draw) { const [a, b] = P(p[0], p[1]); c.fillStyle = '#33d6ff'; c.beginPath(); c.arc(a, b, 4, 0, 7); c.fill(); } }
    // the robot
    const [rx, rz] = P(r.x, r.z); const R = 11 * devicePixelRatio; c.fillStyle = 'rgba(41,121,255,0.25)'; c.beginPath(); c.arc(rx, rz, R * 1.8, 0, 7); c.fill();
    c.fillStyle = '#2979ff'; c.beginPath(); c.arc(rx, rz, R, 0, 7); c.fill(); c.strokeStyle = '#fff'; c.lineWidth = 2; c.stroke();
    c.save(); c.translate(rx, rz); c.rotate(-r.heading + Math.PI); c.fillStyle = '#fff'; c.beginPath(); c.moveTo(0, -R * 0.6); c.lineTo(R * 0.45, R * 0.4); c.lineTo(-R * 0.45, R * 0.4); c.closePath(); c.fill(); c.restore();
  }
  drawMapBase(c, B, route, dens, W, H, s, vx0, vz0, P) {
    c.fillStyle = '#6f8f55'; c.fillRect(0, 0, W, H);
    c.drawImage(B.canvas, (vx0 - B.minX) * B.px, (vz0 - B.minZ) * B.px, W / s * B.px, H / s * B.px, 0, 0, W, H);
    // route coloured by litter density seen on it (green light, yellow some, red a lot)
    c.lineWidth = Math.max(3, s * 1.6); c.lineCap = 'round';
    for (let i = 0; i < route.pts.length - (route.closed ? 0 : 1); i++) { const a = route.pts[i], b = route.pts[(i + 1) % route.pts.length]; const d = dens[Math.floor(i / 10)] || 0;
      c.strokeStyle = d > 2 ? '#e2483d' : d > 0.8 ? '#f0b429' : '#2fbf71'; c.globalAlpha = 0.85; c.beginPath(); c.moveTo(...P(a[0], a[1])); c.lineTo(...P(b[0], b[1])); c.stroke(); }
    c.globalAlpha = 1; c.setLineDash([6, 6]); c.strokeStyle = '#fff'; c.lineWidth = 1.5; c.beginPath(); route.pts.forEach((p, i) => i ? c.lineTo(...P(p[0], p[1])) : c.moveTo(...P(p[0], p[1]))); if (route.closed) c.closePath(); c.stroke(); c.setLineDash([]);
  }
  routeDensity(route) { // pieces per 10 m seen along the route (picked or seen)
    const n = Math.ceil(route.pts.length / 10); const d = new Array(n).fill(0); const add = (x, z) => { let bi = 0, bd = Infinity; for (let i = 0; i < route.pts.length; i += 2) { const q = route.pts[i]; const dd = (q[0] - x) ** 2 + (q[1] - z) ** 2; if (dd < bd) { bd = dd; bi = i; } } if (bd < 64) d[Math.floor(bi / 10)]++; };
    if (!this._dens || this._densN !== this.sim.auto.picks.length + this.sim.perception.stats.confirmed) { for (const p of this.sim.auto.picks) add(p.item.x, p.item.z); for (const T of this.sim.perception.tracks.values()) if (T.confirmed && !T.false) add(T.item.x, T.item.z); this._dens = d; this._densN = this.sim.auto.picks.length + this.sim.perception.stats.confirmed; }
    return this._dens;
  }
  // ---------- numbers ----------
  update(force) {
    const S = this.sim, A = S.auto, r = S.robot; const now = S.clock();
    this.$('.ph-clock').textContent = now.toLocaleTimeString([], { hour: 'numeric', minute: '2-digit', timeZone: window.__lb?.tz }).replace(/\s?[AP]M/, '');
    this.$('.ph-batt b').textContent = Math.round(r.soc * 100) + '%'; this.$('.ph-batt i').style.width = (r.soc * 100) + '%';
    const picked = A.picks.filter(p => p.ok); const binned = BINS.reduce((s, b) => s + r.bins[b].mass, 0); const bagged = S.bags.reduce((s, b) => s + b.mass, 0); const totalLb = (binned + bagged + S.dropped.reduce((s, i) => s + i.mass, 0)) / LB;
    if (this.tab === 'map') {
      this.drawMap(); const route = this.route();
      this.$('.ph-dist').innerHTML = `<span class="ico">⛶</span> ${(route.length / MI).toFixed(2)} miles`;
      const lastStart = A.mission ? A.mission.wall : S.lastRun; this.$('.ph-last').textContent = lastStart ? 'Last: ' + fmtTime(lastStart) : 'Last: never';
      const run = A.mission; const going = run && !run.done && A.state !== 'done';
      if (run) { const spd = Math.max(0.3, (r.odometer - (run.odo0 ?? 0)) / Math.max(1, S.t - run.startT)); const left = remainingOn(A, route); const eta = new Date(now.getTime() + left / spd * 1000);
        this.$('.ph-clean').textContent = `Cleaning: ${fmtTime(run.wall)} – ${going ? fmtTime(eta) : fmtTime(new Date(run.wall.getTime() + ((run.endT ?? S.t) - run.startT) * 1000))}`;
        this.$('.ph-eta').textContent = going ? `ETA: ${fmtTime(eta)} · ${(left / MI).toFixed(2)} mi left at ${(spd * 2.237).toFixed(2)} mph average` : 'Mission finished';
      } else { this.$('.ph-clean').textContent = 'Cleaning: not started'; this.$('.ph-eta').textContent = `Route: ${route.name}`; }
      this.$('.ph-mode').textContent = A.manual ? 'MANUAL' : A.paused ? 'PAUSED' : stateName(A);
      this.$('.b-go').textContent = !run || run.done || A.state === 'done' || A.state === 'idle' ? 'Send out' : A.paused ? 'Resume' : 'Pause';
      this.$('.est-lb').textContent = totalLb.toFixed(1) + ' lbs'; this.$('.est-bar').style.width = Math.min(100, (binned / LB) / SPEC.maxTrashLb * 100) + '%';
      this.$('.c-shoulder').textContent = going ? 'Cleaning now' : S.lastRun ? 'Last time: ' + ago(now - S.lastRun) : 'Last time: –';
      const hot = topTypes(picked, 1)[0]; this.$('.c-hot').textContent = hot ? TYPES[hot[0]].name.replace(/ \d+ mL/, '') : '–';
      const warn = []; const f = r.fullness(); if (f.worst > 0.8) warn.push(`${f.which} bin ${(f.worst * 100).toFixed(0)}% full`); if (r.soc < 0.25) warn.push(`battery ${(r.soc * 100).toFixed(0)}%`); if (A.safety) warn.push(A.safety); if (BINS.some(b => r.bins[b].bagsLeft <= 2)) warn.push('bag roll nearly empty');
      this.$('.ph-warn').textContent = warn.length ? '⚠ ' + warn.join(' · ') : '';
    } else if (this.tab === 'stats') {
      const top = topTypes(picked, 3); const n = picked.length || 1; const cols = ['#2f8fd8', '#47b36b', '#f0a429'];
      this.$('.rings').innerHTML = top.length ? top.map(([k, c], i) => { const pct = c / n * 100; return `<div class="ring"><svg viewBox="0 0 44 44"><circle cx="22" cy="22" r="18" class="bg"/><circle cx="22" cy="22" r="18" style="stroke:${cols[i]};stroke-dasharray:${pct * 1.131} 113.1"/></svg><b>${pct.toFixed(0)}%</b><span>${TYPES[k].name.replace(/ \d+ mL/, '').replace(/ \(.*\)/, '')}</span></div>`; }).join('') : '<p class="muted">Nothing picked up yet.</p>';
      const zones = zoneShares(picked, this.route()); this.$('.zones').innerHTML = zones.length ? zones.slice(0, 4).map(z => `<div class="zone"><span>${z.name}</span><i style="width:${z.share * 100}%"></i><b>${(z.share * 100).toFixed(0)}%</b></div>`).join('') : '<p class="muted">–</p>';
      const sorted = picked.filter(p => p.bin); const right = sorted.filter(p => p.correct).length, rule = sorted.filter(p => p.ruleOk).length, rev = sorted.filter(p => p.bin === 'review').length;
      this.$('.sorting').innerHTML = sorted.length ? `<div class="kv"><span>Sorted by its true class</span><b>${right}/${sorted.length}</b></div><div class="kv"><span>Right by local recycling rules</span><b>${rule}/${sorted.length}</b></div><div class="kv"><span>Sent to review (&lt; ${(A.threshold * 100).toFixed(0)}%)</span><b>${rev}</b></div><div class="kv"><span>Pieces per hour</span><b>${(picked.length / Math.max(1 / 60, (S.t - (A.mission?.startT ?? 0)) / 3600)).toFixed(0)} (target ${SPEC.ratePerHour})</b></div>` : '<p class="muted">–</p>';
    } else if (this.tab === 'data') {
      const left = BINS.reduce((s, b) => s + r.bins[b].bagsLeft, 0); this.$('.bags-n').textContent = left;
      const run = A.mission; const mins = run ? ((run.endT ?? S.t) - run.startT) / 60 : 0; this.$('.ct-min').textContent = mins.toFixed(0) + ' min';
      this.$('.ct-span').textContent = run ? `${fmtTime(run.wall)} – ${fmtTime(now)}` : ''; this.$('.ct-bar').style.width = Math.min(100, mins / (SPEC.runtimeH * 60) * 100) + '%';
      this.$('.est2').textContent = totalLb.toFixed(1) + ' lbs';
      this.$('.binsv').innerHTML = BINS.map(b => { const B = r.bins[b]; const f = B.vol / r.capL[b]; return `<div class="binrow"><span>${b}</span><i><u style="width:${Math.min(100, f * 100)}%;background:${f > 0.9 ? '#e2483d' : f > 0.6 ? '#f0b429' : '#2fbf71'}"></u></i><b>${(f * 100).toFixed(0)}% · ${(B.mass / LB).toFixed(1)} lb</b></div>`; }).join('');
      const byType = {}; for (const p of picked) byType[p.item.type] = (byType[p.item.type] || 0) + p.item.mass; const rows = Object.entries(byType).sort((a, b) => b[1] - a[1]).slice(0, 5); const mx = rows[0]?.[1] || 1;
      this.$('.wtype').innerHTML = rows.length ? rows.map(([k, m]) => `<div class="wt"><span>${TYPES[k].name.replace(/ \d+ mL/, '')}</span><b>${(m / LB).toFixed(2)} lbs</b><i><u style="width:${m / mx * 100}%"></u></i></div>`).join('') : '<p class="muted">–</p>';
      this.$('.b-go2').textContent = A.paused ? 'Resume' : A.mission && !A.mission.done ? 'Pause' : 'Send out';
    } else if (this.tab === 'settings') { this.$('.b-manual').textContent = A.manual ? 'Give control back' : 'Take control'; }
  }
}
function stateName(A) { return ({ idle: 'READY', patrol: 'CLEANING', approach: 'GOING TO LITTER', align: 'LINING UP', pick: 'PICKING UP', toDock: A.homeWhy === 'charge' ? 'GOING TO CHARGE' : A.homeWhy === 'service' ? 'GOING TO EMPTY' : 'RETURNING', service: 'CHANGING BAGS', charge: 'CHARGING', toDrop: 'TO DROP ZONE', drop: 'DROPPING', done: 'DONE' })[A.state] || A.state.toUpperCase(); }
function topTypes(picked, n) { const c = {}; for (const p of picked) c[p.item.type] = (c[p.item.type] || 0) + 1; return Object.entries(c).sort((a, b) => b[1] - a[1]).slice(0, n); }
function zoneShares(picked, route) { if (!picked.length) return []; const L = route.pts.length; const seg = Math.max(25, Math.ceil(L / 6)); const c = {};
  for (const p of picked) { let bi = 0, bd = Infinity; for (let i = 0; i < L; i += 2) { const q = route.pts[i]; const d = (q[0] - p.item.x) ** 2 + (q[1] - p.item.z) ** 2; if (d < bd) { bd = d; bi = i; } } const z = Math.floor(bi / seg); c[z] = (c[z] || 0) + 1; }
  return Object.entries(c).map(([z, n]) => ({ name: route.zoneName ? route.zoneName(+z * seg) : `${+z * seg}–${Math.min(L, (+z + 1) * seg)} m`, share: n / picked.length })).sort((a, b) => b.share - a.share); }
function remainingOn(A, route) { const m = A.mission; if (!m) return route.length; const n = route.pts.length; const laps = A.sim.opts.laps || 1; if (!route.closed) return Math.max(0, n - 1 - m.ri); const done = m.laps * n + (m.ri - m.startRi + n) % n; return Math.max(0, laps * n - done); }
function ago(ms) { const m = ms / 60000; return m < 1 ? 'just now' : m < 60 ? `${m.toFixed(0)} min ago` : m < 1440 ? `${(m / 60).toFixed(1)} h ago` : `${(m / 1440).toFixed(0)} days ago`; }
