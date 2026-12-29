// Litter items: real sizes and masses, the material class LitterBot's classifier would see,
// the bin they belong in, and plain shapes to draw them.
import * as THREE from 'three';

// classes of LitterBot's own classifier (RealWaste's nine)
export const CLASSES = ['Cardboard', 'Food Organics', 'Glass', 'Metal', 'Miscellaneous Trash', 'Paper', 'Plastic', 'Textile Trash', 'Vegetation'];
export const BINS = ['trash', 'recycling', 'compost', 'review'];
export const BIN_LABEL = { trash: 'Trash', recycling: 'Recycling', compost: 'Compost', review: 'Review (below threshold)' };
export const CLASS_BIN = { Cardboard: 'recycling', Glass: 'recycling', Metal: 'recycling', Paper: 'recycling', Plastic: 'recycling', 'Food Organics': 'compost', Vegetation: 'compost', 'Miscellaneous Trash': 'trash', 'Textile Trash': 'trash' };

// size [x, y, z] in m as it lies on the ground; mass kg; vol = volume it takes in a bag, litres
// share = assumed share of pieces in the litter mix (editable in Settings)
export const TYPES = {
  bottle:   { name: 'PET bottle 500 mL', cls: 'Plastic', bin: 'recycling', size: [0.065, 0.065, 0.21], mass: 0.021, vol: 0.55, share: 13, shape: 'bottle', color: 0xb9dff2 },
  can:      { name: 'Aluminium can 355 mL', cls: 'Metal', bin: 'recycling', size: [0.066, 0.066, 0.122], mass: 0.015, vol: 0.40, share: 8, shape: 'can', color: 0xc63a3a },
  glass:    { name: 'Glass bottle 330 mL', cls: 'Glass', bin: 'recycling', size: [0.06, 0.06, 0.23], mass: 0.20, vol: 0.45, share: 3, shape: 'bottle', color: 0x2f7a3a },
  cup:      { name: 'Paper coffee cup', cls: 'Paper', bin: 'trash', size: [0.09, 0.09, 0.11], mass: 0.012, vol: 0.35, share: 8, shape: 'cup', color: 0xf2efe6, note: 'plastic-lined, not recyclable' },
  carton:   { name: 'Cardboard box (folded)', cls: 'Cardboard', bin: 'recycling', size: [0.22, 0.04, 0.16], mass: 0.07, vol: 0.9, share: 4, shape: 'box', color: 0xb58a55 },
  wrapper:  { name: 'Snack wrapper', cls: 'Plastic', bin: 'trash', size: [0.16, 0.012, 0.11], mass: 0.004, vol: 0.06, share: 15, shape: 'flat', color: 0xe8b22a, note: 'film plastic, not curbside' },
  bag:      { name: 'Plastic bag', cls: 'Plastic', bin: 'trash', size: [0.28, 0.025, 0.22], mass: 0.006, vol: 0.1, share: 6, shape: 'bag', color: 0xf5f5f5, note: 'film plastic, not curbside' },
  butt:     { name: 'Cigarette butt', cls: 'Miscellaneous Trash', bin: 'trash', size: [0.008, 0.008, 0.03], mass: 0.0002, vol: 0.002, share: 20, shape: 'butt', color: 0xe7d2a6 },
  napkin:   { name: 'Used napkin', cls: 'Paper', bin: 'compost', size: [0.11, 0.025, 0.09], mass: 0.003, vol: 0.05, share: 6, shape: 'lump', color: 0xffffff, note: 'soiled paper' },
  paper:    { name: 'Paper flyer', cls: 'Paper', bin: 'recycling', size: [0.21, 0.004, 0.15], mass: 0.005, vol: 0.02, share: 4, shape: 'flat', color: 0xe9eef7 },
  apple:    { name: 'Apple core', cls: 'Food Organics', bin: 'compost', size: [0.05, 0.08, 0.05], mass: 0.035, vol: 0.08, share: 3, shape: 'lump', color: 0xd9c27a },
  peel:     { name: 'Banana peel', cls: 'Food Organics', bin: 'compost', size: [0.16, 0.03, 0.07], mass: 0.09, vol: 0.12, share: 2, shape: 'flat', color: 0xe6cf3c },
  foam:     { name: 'Foam takeout box', cls: 'Miscellaneous Trash', bin: 'trash', size: [0.20, 0.07, 0.15], mass: 0.012, vol: 1.6, share: 3, shape: 'box', color: 0xfafafa },
  sock:     { name: 'Sock', cls: 'Textile Trash', bin: 'trash', size: [0.22, 0.03, 0.08], mass: 0.04, vol: 0.12, share: 1, shape: 'lump', color: 0x3a4a6a },
  branch:   { name: 'Leaves and twigs', cls: 'Vegetation', bin: 'compost', size: [0.25, 0.05, 0.12], mass: 0.05, vol: 0.4, share: 2, shape: 'lump', color: 0x7a6a3a },
  bigbox:   { name: 'Large cardboard box', cls: 'Cardboard', bin: 'recycling', size: [0.55, 0.35, 0.40], mass: 0.6, vol: 30, share: 1, shape: 'box', color: 0xa77a45, large: true },
};

// LitterBot's measured classifier (github.com/leonzcode/litterbot-ai, TACO test crops): share right by class
export const CLASS_ACC = { Plastic: 275 / 298, Glass: 23 / 42, Metal: 28 / 41, 'Miscellaneous Trash': 15 / 19, Cardboard: 10 / 20, Paper: 10 / 18, 'Food Organics': 0.8, 'Textile Trash': 0.7, Vegetation: 0.8 };
export const CLASS_ACC_SRC = { 'Food Organics': 'assumed (1 test crop)', 'Textile Trash': 'assumed (no test crops)', Vegetation: 'assumed (no test crops)' };
// confidence calibration on 1070 validation pictures: buckets and how many were right / wrong
export const CAL = { edges: [0.9, 0.8, 0.7, 0.5, 0.0], hi: [1.0, 0.9, 0.8, 0.7, 0.5], right: [731, 94, 51, 57, 29], wrong: [22, 19, 13, 30, 24] };
// detector: share of pieces boxed in a photo, by material, relative to plastic
export const DET_MATERIAL = { Plastic: 1, Metal: 0.83, Cardboard: 0.92, Paper: 0.6, Glass: 0.21, 'Miscellaneous Trash': 1, 'Food Organics': 0.8, 'Textile Trash': 0.8, Vegetation: 0.6 };
// which wrong class a miss most likely becomes
export const CONFUSE = {
  Plastic: ['Metal', 'Glass', 'Paper', 'Miscellaneous Trash'], Glass: ['Plastic', 'Metal'], Metal: ['Plastic', 'Glass'], Paper: ['Cardboard', 'Plastic', 'Miscellaneous Trash'],
  Cardboard: ['Paper', 'Miscellaneous Trash'], 'Miscellaneous Trash': ['Plastic', 'Paper'], 'Food Organics': ['Vegetation', 'Miscellaneous Trash'], Vegetation: ['Food Organics', 'Miscellaneous Trash'], 'Textile Trash': ['Miscellaneous Trash', 'Plastic'],
};

// Models of each kind from open-licence 3D model sites (credits in CREDITS.md): one mesh, one material, metres, origin at
// the bottom centre, bounding box the TYPES size. Loaded once by loadLitterModels(); a kind whose file fails keeps the plain shape.
const modelGeo = {}, modelMat = {};
export async function loadLitterModels(base = new URL('../models/litter/', import.meta.url).href) {
  let GLTFLoader;
  try { ({ GLTFLoader } = await import('three/addons/loaders/GLTFLoader.js')); } catch (e) { console.warn('Litter models: no glTF loader, plain shapes kept.', e); return 0; }
  const loader = new GLTFLoader();
  await Promise.all(Object.keys(TYPES).map(async (type) => {
    try {
      const gltf = await loader.loadAsync(`${base}${type}.glb?v=2`); let mesh = null; gltf.scene.traverse(o => { if (o.isMesh && !mesh) mesh = o; });
      if (!mesh) throw new Error('no mesh');
      const g = mesh.geometry; g.computeBoundingBox(); g.computeBoundingSphere(); const m = mesh.material; m.name = m.name || type;
      if (type === 'bottle') { m.transparent = true; m.depthWrite = false; } // clear PET: see-through body, opaque cap and label (vertex alpha)
      // a ray tree for each model, made before it is first drawn: planning a pickup casts thousands of rays at one item,
      // and without a tree each one tried every triangle (the page stopped for up to 1.8 s)
      if (g.computeBoundsTree && !g.boundsTree) g.computeBoundsTree({ maxLeafTris: 6 });
      modelGeo[type] = g; modelMat[type] = m;
    } catch (e) { console.warn(`Litter model ${type} did not load (${e.message}): plain shape kept.`); }
  }));
  return Object.keys(modelGeo).length;
}
const typeOf = (t) => Object.keys(TYPES).find(k => TYPES[k] === t);
const geoCache = {};
function shapeGeometry(t) {
  const mg = modelGeo[typeOf(t)]; if (mg) return mg;
  const k = t.shape + t.size.join(); if (geoCache[k]) return geoCache[k];
  const [sx, sy, sz] = t.size; let g;
  switch (t.shape) {
    case 'bottle': { const r = sx / 2; const pts = [[0, -sz / 2], [r, -sz / 2], [r, sz * 0.15], [r * 0.45, sz * 0.32], [r * 0.4, sz / 2], [0, sz / 2]].map(([a, b]) => new THREE.Vector2(a, b));
      g = new THREE.LatheGeometry(pts, 12); g.rotateX(Math.PI / 2); g.translate(0, r, 0); break; }
    case 'can': g = new THREE.CylinderGeometry(sx / 2, sx / 2, sz, 14); g.rotateX(Math.PI / 2); g.translate(0, sx / 2, 0); break;
    case 'cup': g = new THREE.CylinderGeometry(sx / 2, sx * 0.36, sz, 12, 1, true); g.rotateX(Math.PI / 2); g.translate(0, sx * 0.42, 0); break;
    case 'butt': g = new THREE.CylinderGeometry(sx / 2, sx / 2, sz, 6); g.rotateX(Math.PI / 2); g.translate(0, sx / 2, 0); break;
    case 'box': g = new THREE.BoxGeometry(sx, sy, sz); g.translate(0, sy / 2, 0); break;
    case 'flat': g = new THREE.BoxGeometry(sx, sy, sz, 3, 1, 3); { const p = g.attributes.position; for (let i = 0; i < p.count; i++) p.setY(i, p.getY(i) + Math.sin(p.getX(i) * 40) * sy * 0.6 + sy / 2); } break;
    case 'bag': { g = new THREE.SphereGeometry(0.5, 8, 6); g.scale(sx, sy * 2.5, sz); const p = g.attributes.position; for (let i = 0; i < p.count; i++) p.setY(i, Math.max(0, p.getY(i)) + 0.002); break; }
    default: { g = new THREE.IcosahedronGeometry(0.5, 1); g.scale(sx, sy, sz); g.translate(0, sy / 2, 0); }
  }
  g.computeBoundingBox(); return (geoCache[k] = g);
}
const matCache = {};
export function litterMesh(type) {
  const t = TYPES[type]; const m = modelMat[type] || matCache[type] || (matCache[type] = new THREE.MeshStandardMaterial({ color: t.color, roughness: t.shape === 'bottle' || t.shape === 'can' ? 0.35 : 0.85, metalness: t.shape === 'can' ? 0.6 : 0, transparent: type === 'bottle', opacity: type === 'bottle' ? 0.75 : 1 }));
  const mesh = new THREE.Mesh(shapeGeometry(t), m); mesh.castShadow = true; return mesh;
}
let nextId = 1;
export function makeItem(type, x, z, yaw, y = 0) {
  const t = TYPES[type]; const mesh = litterMesh(type); mesh.position.set(x, y, z); mesh.rotation.y = yaw;
  return { id: nextId++, type, t, x, z, y, yaw, mesh, state: 'ground', mass: t.mass, vol: t.vol, size: t.size, longest: Math.max(...t.size), seenAt: null, track: null };
}
export function pickType(r, shares) { const keys = Object.keys(TYPES); return r.weighted(keys, keys.map(k => shares?.[k] ?? TYPES[k].share)); }
