// Choose a place on Earth to deploy LitterBot: satellite map, search, click, deploy.
import { overpassSlow } from './util.js?v=13';
import { PLACES, findPlaces, campusAt } from './campus/places.js?v=13';
// a head start on the place while it is being chosen: whether the detailed street server answers at all today (one empty
// question; if not, the simulator does not wait for it), and the street and height tiles round a clicked point, which the
// browser then has when the place is built
function probeStreets() { if (overpassSlow()) return; const t = setTimeout(() => overpassSlow(true), 3000);
  fetch('https://overpass-api.de/api/interpreter?data=' + encodeURIComponent('[out:json][timeout:5];out;')).then(r => { if (r.ok) clearTimeout(t); else throw 0; }).catch(() => { clearTimeout(t); overpassSlow(true); }); }
let streets = null;
async function warmPlace(lat, lon) {
  try { const n = 2 ** 14, la = lat * Math.PI / 180, fx = (lon + 180) / 360 * n, fy = (1 - Math.log(Math.tan(la) + 1 / Math.cos(la)) / Math.PI) / 2 * n, m = 430 / (40075016 * Math.cos(la) / n);
    streets = streets || fetch('https://tiles.openfreemap.org/planet').then(r => r.json()).then(j => j.tiles[0]); const T = await streets;
    for (let x = Math.floor(fx - m); x <= Math.floor(fx + m); x++) for (let y = Math.floor(fy - m); y <= Math.floor(fy + m); y++) for (const u of [T, 'https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png'])
      fetch(u.replace('{z}', 14).replace('{x}', x).replace('{y}', y)).catch(() => {}); } catch { streets = null; }
}
let L = null;
async function leaflet() {
  if (L) return L;
  await new Promise((res, rej) => { const css = document.createElement('link'); css.rel = 'stylesheet'; css.href = '/car/vendor/leaflet/leaflet.css'; document.head.appendChild(css);
    const s = document.createElement('script'); s.src = '/car/vendor/leaflet/leaflet.js'; s.onload = res; s.onerror = () => rej(new Error('Leaflet did not load')); document.head.appendChild(s); });
  L = window.L; return L;
}
export async function openPicker(geo, opts = {}) {
  const L = await leaflet(); let box = document.querySelector('#picker');
  if (!box) {
    box = document.createElement('div'); box.id = 'picker'; if (opts.start) box.classList.add('start'); box.innerHTML = `
      <div class="pk-card">
        ${opts.start ? `<div class="pk-head"><b>LitterBot simulator</b><span>Choose where to deploy LitterBot: search for a place or move the map, then click on a street anywhere in the world.</span></div>` : ''}
        <div class="pk-top"><div class="pk-find"><input class="pk-q" placeholder="Search a street or place" autocomplete="off" role="combobox" aria-expanded="false" aria-controls="pk-list" aria-autocomplete="list" aria-label="Search a street or place"><ul class="pk-list" id="pk-list" role="listbox" hidden></ul></div><button class="pk-go">Search</button><span class="pk-res" aria-live="polite"></span><span class="pk-camp">Modelled in detail: <button data-camp="mit">MIT</button><button data-camp="columbia">Columbia</button></span><button class="pk-x" title="Close">×</button></div>
        <div class="pk-map"></div>
        <div class="pk-bot"><span class="pk-pt">Click on a street to choose where LitterBot starts.</span><button class="pk-deploy" disabled>Deploy here</button></div>
        <div class="pk-note">The place is built and drawn by Earth Drive (leonzhao.dev/car): streets, sidewalks, buildings, street furniture, trees, traffic and people from OpenStreetMap (ODbL) and Overture Maps, the ground from open elevation data, under Esri World Imagery. The MIT and Columbia campuses are modelled from photographs, OpenStreetMap and USGS lidar. The robot's map covers about 400 × 400 m round the point.</div>
      </div>`;
    document.body.appendChild(box);
    // opens on the whole of California; the robot's present place is marked
    setTimeout(probeStreets, 600);
    const map = L.map(box.querySelector('.pk-map'), { zoomControl: true }); box._fit = () => map.fitBounds([[32.4, -124.6], [42.1, -114.0]]); box._fit();
    L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}', { maxZoom: 19, attribution: 'Imagery © Esri' }).addTo(map);
    L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/Reference/World_Transportation/MapServer/tile/{z}/{y}/{x}', { maxZoom: 19, opacity: 0.8 }).addTo(map);
    L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/Reference/World_Boundaries_and_Places/MapServer/tile/{z}/{y}/{x}', { maxZoom: 19 }).addTo(map);
    let mk = null, sq = null, pick = null;
    const choose = (at, label) => { pick = at; const w = pick.wrap ? pick.wrap() : pick; warmPlace(w.lat, w.lng); if (mk) mk.remove(); if (sq) sq.remove(); mk = L.circleMarker(pick, { radius: 7, color: '#fff', weight: 2, fillColor: '#2979ff', fillOpacity: 1 }).addTo(map);
      const dLat = 200 / 111320, dLon = 200 / (111320 * Math.cos(pick.lat * Math.PI / 180)); sq = L.rectangle([[pick.lat - dLat, pick.lng - dLon], [pick.lat + dLat, pick.lng + dLon]], { color: '#ffd23f', weight: 1.5, fill: false, dashArray: '6 4' }).addTo(map);
      const c = campusAt(w.lat, w.lng); box.querySelector('.pk-pt').textContent = label || `${pick.lat.toFixed(5)}, ${pick.lng.toFixed(5)}${c ? ` (${c === 'mit' ? 'MIT' : 'Columbia'} campus)` : ''}`; box.querySelector('.pk-deploy').disabled = false; };
    map.on('click', (e) => { closeList(); choose(e.latlng); });
    // the campuses on the map: a pin for each spot, its name beside it once there is room
    for (const p of PLACES) L.circleMarker([p.lat, p.lon], { radius: 6, color: '#fff', weight: 2, fillColor: '#1f7a4a', fillOpacity: 1, bubblingMouseEvents: false }).bindTooltip(p.name, { direction: 'top' }).on('click', () => goCampus(p)).addTo(map);
    const goCampus = (p) => { closeList(); map.setView([p.lat, p.lon], p.zoom); choose(L.latLng(p.lat, p.lon), p.name); box.querySelector('.pk-res').textContent = `${p.name}, ${p.where}`; };
    for (const e of box.querySelectorAll('[data-camp]')) e.onclick = () => goCampus(PLACES.find(p => p.campus === e.dataset.camp));
    box.querySelector('.pk-deploy').onclick = () => { if (!pick) return; const u = new URL(location.href); u.searchParams.set('lat', pick.lat.toFixed(6)); u.searchParams.set('lon', pick.lng.toFixed(6)); u.searchParams.delete('seed'); location.href = u; };
    // the search: the campuses that fit what is typed come first (at once, while typing), then what OpenStreetMap finds
    // (asked only when Search or Enter is pressed)
    const inp = box.querySelector('.pk-q'), list = box.querySelector('.pk-list'), res = box.querySelector('.pk-res'); let rows = [], sel = -1, asked = 0;
    const closeList = () => { list.hidden = true; inp.setAttribute('aria-expanded', 'false'); inp.removeAttribute('aria-activedescendant'); sel = -1; };
    const mark = (k) => { sel = k; [...list.children].forEach((e, i) => e.setAttribute('aria-selected', i === k ? 'true' : 'false')); if (k >= 0) { inp.setAttribute('aria-activedescendant', 'pk-o' + k); list.children[k].scrollIntoView({ block: 'nearest' }); } else inp.removeAttribute('aria-activedescendant'); };
    const go = (r) => { if (r.place) { goCampus(r.place); return; } closeList(); map.setView([r.lat, r.lon], 17); res.textContent = r.name + '. Click on a street to choose where LitterBot starts.'; };
    const show = (rs) => { rows = rs; list.textContent = ''; rs.forEach((r, i) => { const li = document.createElement('li'); li.id = 'pk-o' + i; li.setAttribute('role', 'option'); li.setAttribute('aria-selected', 'false'); if (r.place) li.className = 'pk-own'; const b = document.createElement('b'), t = document.createElement('span'); b.textContent = r.name; t.textContent = r.where; li.append(b, t); li.onmousedown = (e) => { e.preventDefault(); go(r); }; list.append(li); }); sel = -1; list.hidden = !rs.length; inp.setAttribute('aria-expanded', rs.length ? 'true' : 'false'); };
    const own = (q) => findPlaces(q).map(p => ({ place: p, name: p.name, where: p.where + ' · modelled in detail', lat: p.lat, lon: p.lon }));
    const search = async () => { const q = inp.value.trim(); if (!q) return; const mine = own(q), n = ++asked; if (mine.length) { goCampus(mine[0].place); show(mine); } else { closeList(); res.textContent = 'Searching…'; }
      try { const r = await fetch('https://nominatim.openstreetmap.org/search?format=json&limit=5&q=' + encodeURIComponent(q)); const j = await r.json(); if (n !== asked) return;
        const found = j.map(e => { const d = String(e.display_name).split(','); return { name: d.slice(0, 2).join(',').trim(), where: d.slice(2).join(',').trim(), lat: +e.lat, lon: +e.lon }; }).filter(e => !(mine.length && campusAt(e.lat, e.lon)));
        if (!found.length && !mine.length) { res.textContent = 'Not found'; return; } if (!mine.length) go(found[0]); if (mine.length + found.length > 1) show([...mine, ...found]); }
      catch (e) { if (!mine.length && n === asked) res.textContent = 'Search failed'; } };
    box.querySelector('.pk-go').onclick = search; inp.oninput = () => { asked++; show(own(inp.value)); }; inp.onfocus = () => { if (rows.length && inp.value.trim()) { list.hidden = false; inp.setAttribute('aria-expanded', 'true'); } }; inp.onblur = () => setTimeout(closeList, 120);
    inp.onkeydown = (e) => { if (e.key === 'Enter') { if (sel >= 0 && !list.hidden) go(rows[sel]); else search(); } else if (e.key === 'Escape') closeList(); else if ((e.key === 'ArrowDown' || e.key === 'ArrowUp') && !list.hidden) { e.preventDefault(); const k = rows.length; mark(e.key === 'ArrowDown' ? (sel + 1) % k : (sel - 1 + k) % k); } };
    if (geo) L.circleMarker([geo.lat, geo.lon], { radius: 5, color: '#ffd23f', weight: 2, fillColor: '#ffd23f', fillOpacity: 0.9 }).bindTooltip('LitterBot is here').addTo(map);
    box.querySelector('.pk-x').onclick = () => box.classList.add('hidden'); box._map = map;
  }
  // back from a place that could not be used: say why, and show it, so a spot nearby can be picked
  const F = opts.failed; if (F && Number.isFinite(F.lat) && Number.isFinite(F.lon)) {
    const n = document.createElement('div'); n.className = 'pk-fail'; n.setAttribute('role', 'alert'); n.textContent = F.why + ' Click another spot, such as a street with sidewalks.'; box.querySelector('.pk-map').before(n);
    L.circleMarker([F.lat, F.lon], { radius: 7, color: '#fff', weight: 2, fillColor: '#d23b2f', fillOpacity: 1 }).bindTooltip('This spot did not work').addTo(box._map); box._fit = () => box._map.setView([F.lat, F.lon], 16); }
  box.classList.remove('hidden'); setTimeout(() => { box._map.invalidateSize(); box._fit(); }, 50);
}
