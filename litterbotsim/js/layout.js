// Panels the user can size. A bar between two panels is dragged to make one larger and the other smaller; a double-
// click on a bar puts it back. Each panel's title has − (minimise it to a strip; again to bring it back) and ⤢ (enlarge
// it; again to go back). The 3D view's own ⤢ gives it the whole window. The sizes are kept for the next visit.
// Narrow windows keep separate panel sizes. Calculations start minimised to leave room for the 3D view and phone.
const SMALL = innerWidth < 1280, KEY = SMALL ? 'lbsim_layout_s1' : 'lbsim_layout_v1';
const DEF = SMALL ? { calcW: 320, phoneW: 368, belowH: 250, camW: 360, sensW: 260 } : { calcW: 430, phoneW: 368, belowH: 330, camW: 480, sensW: 300 };
const STRIP = 26, ROW = 34, MINW = 140, MINH = 110;

export function setupLayout() {
  const $ = (s) => document.querySelector(s); const root = document.documentElement;
  const L = { ...DEF, min: SMALL ? { calcW: true } : {}, big: {}, view: null };
  try { const o = JSON.parse(localStorage.getItem(KEY) || 'null'); if (o) Object.assign(L, o, { min: o.min || {}, big: o.big || {} }); } catch { /* none kept */ }
  const save = () => { try { localStorage.setItem(KEY, JSON.stringify(L)); } catch { /* storage full or off */ } };
  const panels = { calcW: '#calc', phoneW: '#phonecol', camW: '#campanel', sensW: '#sensor' };
  const size = (k) => L.min[k] ? (k === 'belowH' ? ROW : STRIP) : L[k];
  function apply() {
    for (const [k, sel] of Object.entries(panels)) $(sel).classList.toggle('collapsed', !!L.min[k]);
    $('#below').classList.toggle('mini', !!L.min.belowH);
    for (const k of Object.keys(DEF)) root.style.setProperty('--' + k, size(k) + 'px');
    for (const [k, b] of Object.entries(btns)) { b.min.textContent = L.min[k] ? '+' : '−'; b.min.title = L.min[k] ? 'Bring back' : 'Minimise'; b.max.classList.toggle('on', !!L.big[k]); b.max.title = L.big[k] ? 'Back to the size it was' : 'Enlarge'; }
    viewBtn.title = L.view ? 'Bring the panels back' : 'Give the 3D view the whole window'; save(); window.dispatchEvent(new Event('resize'));
  }
  // a size from a drag: below about half the smallest size the panel is minimised
  const set = (k, v, lo, hi) => { if (v < lo * 0.5) { L.min[k] = true; return; } L.min[k] = false; L[k] = Math.round(Math.min(hi ?? 1e9, Math.max(lo, v))); };
  const snap = () => JSON.parse(JSON.stringify({ calcW: L.calcW, phoneW: L.phoneW, belowH: L.belowH, camW: L.camW, sensW: L.sensW, min: L.min }));
  const restore = (s) => { Object.assign(L, s); L.min = { ...s.min }; };

  // ---- the bars ----
  function bar(id, horizontal, after, onMove, onReset) {
    const b = document.createElement('div'); b.id = id; b.className = 'split ' + (horizontal ? 'h' : 'v'); b.title = 'Drag to resize · double-click to put back';
    b.setAttribute('role', 'separator'); b.setAttribute('aria-orientation', horizontal ? 'horizontal' : 'vertical'); after.after(b);
    b.addEventListener('pointerdown', (e) => {
      if (e.button !== 0) return; e.preventDefault(); b.setPointerCapture(e.pointerId); b.classList.add('drag'); document.body.style.cursor = horizontal ? 'row-resize' : 'col-resize';
      const s0 = { x: e.clientX, y: e.clientY, sz: Object.fromEntries(Object.keys(DEF).map(k => [k, size(k)])) }; L.big = {}; L.view = null;
      const mv = (ev) => { onMove(ev.clientX - s0.x, ev.clientY - s0.y, s0.sz); apply(); };
      const up = () => { b.classList.remove('drag'); document.body.style.cursor = ''; b.removeEventListener('pointermove', mv); b.removeEventListener('pointerup', up); b.removeEventListener('pointercancel', up); };
      b.addEventListener('pointermove', mv); b.addEventListener('pointerup', up); b.addEventListener('pointercancel', up);
    });
    b.addEventListener('dblclick', () => { onReset(); L.big = {}; L.view = null; apply(); });
    return b;
  }
  const mainW = () => $('main').clientWidth, leftH = () => $('#left').clientHeight, belowW = () => $('#below').clientWidth;
  bar('sp-left', false, $('#left'), (dx, dy, s) => set('calcW', s.calcW - dx, MINW, mainW() - 320 - size('phoneW')), () => { L.calcW = DEF.calcW; L.min.calcW = false; });
  bar('sp-calc', false, $('#calc'), (dx, dy, s) => { if (L.min.calcW && dx < 0) return; set('calcW', s.calcW + dx, MINW, mainW() - 320 - STRIP); set('phoneW', s.phoneW - dx, MINW, mainW() - 320 - size('calcW')); },
    () => { L.phoneW = DEF.phoneW; L.min.phoneW = false; });
  bar('sp-view', true, $('#view'), (dx, dy, s) => set('belowH', s.belowH - dy, MINH, leftH() - 140), () => { L.belowH = DEF.belowH; L.min.belowH = false; });
  bar('sp-cam', false, $('#campanel'), (dx, dy, s) => set('camW', s.camW + dx, MINW, belowW() - 2 * STRIP - 20), () => { L.camW = DEF.camW; L.min.camW = false; });
  bar('sp-sens', false, $('#sensor'), (dx, dy, s) => set('sensW', s.sensW + dx, MINW, belowW() - size('camW') - STRIP - 20), () => { L.sensW = DEF.sensW; L.min.sensW = false; });
  // the bar between the 3D view and the bottom row also has a button that minimises the whole row
  const rowBtn = document.createElement('button'); rowBtn.className = 'pbtn rowbtn'; $('#sp-view').appendChild(rowBtn);
  rowBtn.addEventListener('pointerdown', (e) => e.stopPropagation()); rowBtn.addEventListener('dblclick', (e) => e.stopPropagation());
  rowBtn.onclick = () => { L.min.belowH = !L.min.belowH; L.big = {}; apply(); rowBtn.textContent = L.min.belowH ? '▴' : '▾'; };
  rowBtn.textContent = L.min.belowH ? '▴' : '▾'; rowBtn.title = 'Minimise or bring back the camera, sensor map and log row';

  // ---- − and ⤢ on each panel's title ----
  const btns = {};
  const enlarge = {
    calcW: () => { L.calcW = Math.round(Math.max(L.calcW, mainW() * 0.48)); },
    phoneW: () => { L.phoneW = Math.round(Math.max(L.phoneW, mainW() * 0.42)); },
    camW: () => { L.belowH = Math.round(Math.max(L.belowH, (leftH() + 6) * 0.62)); L.camW = Math.round(Math.max(L.camW, belowW() * 0.6)); },
    sensW: () => { L.belowH = Math.round(Math.max(L.belowH, (leftH() + 6) * 0.62)); L.sensW = Math.round(Math.max(L.sensW, belowW() * 0.5)); if (!L.min.camW) L.camW = Math.min(L.camW, Math.round(belowW() * 0.3)); },
  };
  for (const [k, sel] of Object.entries(panels)) {
    const t = $(sel).querySelector('.ptitle') || $(sel).querySelector('h4'); t.classList.add('ptitle');
    const box = document.createElement('span'); box.className = 'pbtns'; const mi = document.createElement('button'), ma = document.createElement('button');
    mi.className = 'pbtn min'; ma.className = 'pbtn max'; ma.textContent = '⤢'; box.append(mi, ma); t.appendChild(box); btns[k] = { min: mi, max: ma };
    mi.onclick = (e) => { e.preventDefault(); L.min[k] = !L.min[k]; delete L.big[k]; apply(); };
    ma.onclick = (e) => { e.preventDefault(); if (L.big[k]) { const s = L.big[k]; L.big = {}; restore(s); } else { const s = snap(); L.big = { [k]: s }; L.min[k] = false; enlarge[k](); if (k === 'camW' || k === 'sensW') L.min.belowH = false; } apply(); };
  }
  // the 3D view: the whole window, or back
  const viewBtn = document.createElement('button'); viewBtn.className = 'pbtn viewbtn'; viewBtn.textContent = '⤢'; $('#view').appendChild(viewBtn);
  viewBtn.addEventListener('pointerdown', (e) => e.stopPropagation()); viewBtn.addEventListener('dblclick', (e) => e.stopPropagation());
  viewBtn.onclick = () => { if (L.view) { const s = L.view; L.view = null; restore(s); } else { L.view = snap(); L.big = {}; Object.assign(L.min, { calcW: true, phoneW: true, belowH: true }); } apply(); };
  apply();
  return { reset: () => { Object.assign(L, DEF, { min: {}, big: {}, view: null }); apply(); }, state: L };
}
