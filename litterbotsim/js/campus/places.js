// The campuses modelled by hand from photographs, lidar and OpenStreetMap: what the start map's search and list offer,
// and which campus a point belongs to. (Small on purpose: the start map loads it.)
export const PLACES = [
  { campus: 'mit', name: 'MIT, Killian Court and the Great Dome', short: 'MIT', where: 'Cambridge, Massachusetts', lat: 42.35870, lon: -71.09160, zoom: 17,
    keys: ['mit', 'massachusetts institute of technology', 'mit campus', 'killian court', 'great dome', 'mit dome', 'maclaurin', '77 massachusetts avenue', 'infinite corridor', 'm.i.t.'] },
  { campus: 'mit', name: 'MIT, Kresge Oval and the chapel', short: 'MIT Kresge', where: 'Cambridge, Massachusetts', lat: 42.35850, lon: -71.09440, zoom: 17, keys: ['mit', 'massachusetts institute of technology', 'kresge', 'kresge oval', 'kresge auditorium', 'mit chapel', 'stratton student center'] },
  { campus: 'mit', name: 'MIT, Stata Center', short: 'MIT Stata', where: 'Cambridge, Massachusetts', lat: 42.36130, lon: -71.08975, zoom: 17, keys: ['mit', 'massachusetts institute of technology', 'stata', 'stata center', 'ray and maria stata center', 'csail', 'north court'] },
  { campus: 'columbia', name: 'Columbia University, College Walk and Low Library', short: 'Columbia', where: 'Morningside Heights, New York', lat: 40.80744, lon: -73.96230, zoom: 17,
    keys: ['columbia', 'columbia university', 'columbia campus', 'columbia college', 'low library', 'low memorial library', 'college walk', 'low plaza', 'alma mater', 'morningside heights campus'] },
  { campus: 'columbia', name: 'Columbia University, South Lawn and Butler Library', short: 'Columbia South', where: 'Morningside Heights, New York', lat: 40.80690, lon: -73.96275, zoom: 17, keys: ['columbia', 'columbia university', 'butler library', 'south lawn', 'south field', 'butler lawn'] },
];
// where each campus's own metres start, and how far its model reaches round that point
export const CAMPUSES = { mit: { lat: 42.3594, lon: -71.0928, reach: 560 }, columbia: { lat: 40.8075, lon: -73.9625, reach: 330 } };
export function campusAt(lat, lon) { for (const [id, c] of Object.entries(CAMPUSES)) { const z = (lat - c.lat) * 111132, x = (lon - c.lon) * 111320 * Math.cos(c.lat * Math.PI / 180); if (Math.hypot(x, z) < c.reach + 60) return id; } return null; }
const plain = (s) => String(s).toLowerCase().normalize('NFD').replace(/[^a-z0-9 ]+/g, ' ').replace(/\s+/g, ' ').trim();
// the campuses a search means, best first: the whole words typed begin one of its names (so "mit" is MIT, not Mitte)
export function findPlaces(q) { const t = plain(q); if (t.length < 2) return []; const out = []; PLACES.forEach((p, i) => { let s = 0; for (const k0 of [...p.keys, p.name]) { const k = plain(k0); if (k === t) s = Math.max(s, 4); else if (k.startsWith(t + ' ')) s = Math.max(s, 3); else if (t.startsWith(k + ' ') && k.length > 2) s = Math.max(s, 2.5); else if (t.length >= 3 && k.startsWith(t)) s = Math.max(s, 2); else if (t.length >= 4 && k.includes(' ' + t)) s = Math.max(s, 1.5); } if (s) out.push([s, i, p]); }); return out.sort((a, b) => b[0] - a[0] || a[1] - b[1]).map(e => e[2]); }
