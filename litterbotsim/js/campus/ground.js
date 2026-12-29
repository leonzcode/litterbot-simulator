// A campus's ground: one triangle mesh baked from lidar (tools/litterbotsim/campus/bake.py) whose edges are the real edges
// of its lawns, paths, plazas and terraces. Drawn a kind of surface at a time with one shader; the same triangles answer
// "how high is the ground here" and "what is it", so the robot, the litter and the trees stand on what is drawn.
import * as THREE from 'three';
import { NOISE } from './kit.js?v=13';
export const CLS = { pave: 0, lawn: 1, brick: 2, stone: 3, asphalt: 4, planting: 5, concrete: 6, steps: 7, gravel: 8, hex: 10, plaza: 11, water: 12, turf: 13, track: 14, wood: 15 };

export async function fetchGround(base, v) {
  const [meta, r] = await Promise.all([fetch(base + 'ground.json?v=' + v).then(r => r.json()), fetch(base + 'ground.bin?v=' + v)]); if (!r.ok) throw new Error('campus ground ' + r.status);
  const buf = await new Response(r.body.pipeThrough(new DecompressionStream('gzip'))).arrayBuffer(); return new Ground(meta, buf);
}
export class Ground {
  constructor(meta, buf) {
    const n = meta.points, m = meta.triangles, X = new Int16Array(buf, 0, n), Z = new Int16Array(buf, n * 2, n), Y = new Uint16Array(buf.slice(n * 4, n * 6)); this.idx = new Uint32Array(buf.slice(n * 6, n * 6 + m * 12)); this.meta = meta; this.n = n; this.m = m;
    const P = this.pos = new Float32Array(n * 3); let x0 = 1e9, z0 = 1e9, x1 = -1e9, z1 = -1e9; for (let i = 0; i < n; i++) { const x = X[i] * meta.unit[0], z = Z[i] * meta.unit[0]; P[i * 3] = x; P[i * 3 + 1] = meta.y0 + Y[i] * meta.unit[1]; P[i * 3 + 2] = z; if (x < x0) x0 = x; if (x > x1) x1 = x; if (z < z0) z0 = z; if (z > z1) z1 = z; }
    this.box = [x0, z0, x1, z1]; this.cls = new Uint8Array(m); for (const [c, s, k] of meta.groups) this.cls.fill(c, s, s + k); this._index();
  }
  _index() { // which triangle holds the middle of each half metre
    const [x0, z0, x1, z1] = this.box, I = this.idx, P = this.pos, C = this.c = 0.5, W = this.W = Math.ceil((x1 - x0) / C) + 1, H = this.H = Math.ceil((z1 - z0) / C) + 1, T = this.tid = new Int32Array(W * H).fill(-1);
    for (let t = 0; t < this.m; t++) { const a = I[t * 3] * 3, b = I[t * 3 + 1] * 3, c = I[t * 3 + 2] * 3, ax = P[a], az = P[a + 2], bx = P[b], bz = P[b + 2], cx = P[c], cz = P[c + 2]; const i0 = Math.max(0, Math.ceil((Math.min(ax, bx, cx) - x0) / C - 0.5)), i1 = Math.min(W - 1, Math.floor((Math.max(ax, bx, cx) - x0) / C - 0.5)), j0 = Math.max(0, Math.ceil((Math.min(az, bz, cz) - z0) / C - 0.5)), j1 = Math.min(H - 1, Math.floor((Math.max(az, bz, cz) - z0) / C - 0.5));
      for (let j = j0; j <= j1; j++) for (let i = i0; i <= i1; i++) { const x = x0 + (i + 0.5) * C, z = z0 + (j + 0.5) * C; const d1 = (bx - ax) * (z - az) - (bz - az) * (x - ax), d2 = (cx - bx) * (z - bz) - (cz - bz) * (x - bx), d3 = (ax - cx) * (z - cz) - (az - cz) * (x - cx); if ((d1 >= 0 && d2 >= 0 && d3 >= 0) || (d1 <= 0 && d2 <= 0 && d3 <= 0)) T[j * W + i] = t; } } }
  _in(t, x, z, e) { const I = this.idx, P = this.pos, a = I[t * 3] * 3, b = I[t * 3 + 1] * 3, c = I[t * 3 + 2] * 3, ax = P[a], az = P[a + 2], bx = P[b] - ax, bz = P[b + 2] - az, cx = P[c] - ax, cz = P[c + 2] - az, d = bx * cz - cx * bz; if (d === 0) return false; const px = x - ax, pz = z - az, u = this.u = (px * cz - cx * pz) / d, v = this.v = (bx * pz - px * bz) / d; return u >= -e && v >= -e && u + v <= 1 + e; }
  tri(x, z) { const i = ((x - this.box[0]) / this.c) | 0, j = ((z - this.box[1]) / this.c) | 0; if (x < this.box[0] || z < this.box[1] || i >= this.W || j >= this.H) return -1; const T = this.tid, W = this.W, t0 = T[j * W + i]; if (t0 >= 0 && this._in(t0, x, z, 1e-4)) return t0; let near = t0; for (let dj = -2; dj <= 2; dj++) for (let di = -2; di <= 2; di++) { const a = i + di, b = j + dj; if (a < 0 || b < 0 || a >= W || b >= this.H) continue; const t = T[b * W + a]; if (t < 0 || t === t0) continue; if (this._in(t, x, z, 1e-3)) return t; if (near < 0 && Math.abs(di) + Math.abs(dj) < 2) near = t; } if (t0 >= 0) { this._in(t0, x, z, 1); return t0; } return -1; }
  // the real elevation (m) at a point of the campus's own metres, or null outside it
  y(x, z) { const t = this.tri(x, z); if (t < 0) return null; const I = this.idx, P = this.pos, a = P[I[t * 3] * 3 + 1], b = P[I[t * 3 + 1] * 3 + 1], c = P[I[t * 3 + 2] * 3 + 1]; const u = Math.max(-0.5, Math.min(1.5, this.u)), v = Math.max(-0.5, Math.min(1.5, this.v)); return a + (b - a) * u + (c - a) * v; }
  kind(x, z) { const t = this.tri(x, z); return t < 0 ? -1 : this.cls[t]; }
  // every point's height through f(x, z, y): the rim brought to the terrain round it, the mesh laid under the streets
  move(f) { const P = this.pos; for (let i = 0; i < this.n; i++) P[i * 3 + 1] = f(P[i * 3], P[i * 3 + 2], P[i * 3 + 1], i); if (this.geo) { this.geo.p.needsUpdate = true; this._normals(); this.geo.n.needsUpdate = true; } }
  // where something else lies on the ground (the simulator's streets and pavements): not drawn there. d: w x h bytes over box [x0, z0, width, depth]
  cover(d, w, h, box) { const t = new THREE.DataTexture(d, w, h, THREE.RGFormat, THREE.UnsignedByteType); t.minFilter = t.magFilter = THREE.LinearFilter; t.unpackAlignment = 1; t.needsUpdate = true; COVER.uCov.value = t; COVER.uCovB.value.set(box[0], box[1], 1 / box[2], 1 / box[3]); }
  _normals() { const N = this.nor || (this.nor = new Float32Array(this.n * 3)), P = this.pos, I = this.idx; N.fill(0); for (let t = 0; t < this.m; t++) { const a = I[t * 3] * 3, b = I[t * 3 + 1] * 3, c = I[t * 3 + 2] * 3, ex = P[b] - P[a], ey = P[b + 1] - P[a + 1], ez = P[b + 2] - P[a + 2], fx = P[c] - P[a], fy = P[c + 1] - P[a + 1], fz = P[c + 2] - P[a + 2], x = ey * fz - ez * fy, y = ez * fx - ex * fz, z = ex * fy - ey * fx; for (const q of [a, b, c]) { N[q] += x; N[q + 1] += y; N[q + 2] += z; } } for (let i = 0; i < this.n; i++) { const l = Math.hypot(N[i * 3], N[i * 3 + 1], N[i * 3 + 2]) || 1; N[i * 3] /= l; N[i * 3 + 1] /= l; N[i * 3 + 2] /= l; } }
  // o: { axis: the way the paving runs (radians from east towards south), tint: { class: [r, g, b] } }
  build(o = {}) { this._normals(); const p = new THREE.BufferAttribute(this.pos, 3), n = new THREE.BufferAttribute(this.nor, 3); this.geo = { p, n }; const g = this.group = new THREE.Group(); g.name = 'campus ground'; for (const [c, s, k] of this.meta.groups) { const G = new THREE.BufferGeometry(); G.setAttribute('position', p); G.setAttribute('normal', n); G.setIndex(new THREE.BufferAttribute(this.idx.subarray(s * 3, (s + k) * 3), 1)); G.computeBoundingSphere(); const m = new THREE.Mesh(G, groundMaterial(c, o)); m.name = 'campus ground ' + c; m.receiveShadow = true; m.matrixAutoUpdate = false; g.add(m); } return g; }
}
const none = new THREE.DataTexture(new Uint8Array(2), 1, 1, THREE.RGFormat, THREE.UnsignedByteType); none.needsUpdate = true;
const COVER = { uCov: { value: none }, uCovB: { value: new THREE.Vector4(0, 0, 0, 0) } };
const COL = { 0: [0.37, 0.33, 0.285], 1: [0.165, 0.205, 0.046], 2: [0.285, 0.092, 0.058], 3: [0.52, 0.455, 0.375], 4: [0.115, 0.108, 0.10], 5: [0.105, 0.10, 0.046], 6: [0.50, 0.445, 0.375], 7: [0.47, 0.42, 0.355], 8: [0.35, 0.28, 0.20], 10: [0.215, 0.205, 0.195], 11: [0.52, 0.455, 0.375], 12: [0.03, 0.05, 0.05], 13: [0.085, 0.19, 0.045], 14: [0.085, 0.13, 0.22], 15: [0.28, 0.19, 0.115] };
export function groundMaterial(c, o = {}) {
  const m = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.95, metalness: 0, envMapIntensity: 0.35, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 }); m.name = 'campus ground'; const col = (o.tint && o.tint[c]) || COL[c] || COL[0], ax = o.axis || 0;
  const U = { uCls: { value: c }, uCol: { value: new THREE.Vector3(...col) }, uAx: { value: new THREE.Vector2(Math.cos(ax), Math.sin(ax)) } }; m.userData.U = U;
  m.onBeforeCompile = (s) => { Object.assign(s.uniforms, U, COVER);
    s.vertexShader = 'uniform vec2 uAx; varying vec2 vG, vGl; varying vec3 vGw;\n' + s.vertexShader.replace('#include <begin_vertex>', '#include <begin_vertex>\n vG = vec2( position.x * uAx.x + position.z * uAx.y, - position.x * uAx.y + position.z * uAx.x ); vGl = position.xz; vGw = ( modelMatrix * vec4( position, 1.0 ) ).xyz;');
    s.fragmentShader = 'uniform float uCls; uniform vec3 uCol; uniform sampler2D uCov; uniform vec4 uCovB; varying vec2 vG, vGl; varying vec3 vGw; float gR, gH;\n' + NOISE + /* glsl */`
// a 90 degree herringbone of l x w pavers: rgb shade, a the joint
vec4 herring( vec2 p, float w, float j, float px ) { vec2 q = p / w; float i = floor( q.x ), k = floor( q.y ), t = mod( i - k, 4.0 ); vec2 f = fract( q ), id; float e; if ( t < 0.5 ) { id = vec2( i, k ); e = min( min( f.x, 9.0 ), min( f.y, 1.0 - f.y ) ); } else if ( t < 1.5 ) { id = vec2( i - 1.0, k ); e = min( 1.0 - f.x, min( f.y, 1.0 - f.y ) ); } else if ( t < 2.5 ) { id = vec2( i, k ) + 0.5; e = min( 1.0 - f.y, min( f.x, 1.0 - f.x ) ); } else { id = vec2( i, k - 1.0 ) + 0.5; e = min( f.y, min( f.x, 1.0 - f.x ) ); } float K = clamp( 1.5 - px / ( w * 0.6 ), 0.0, 1.0 ), h = h21( id ); return vec4( mix( vec3( 1.0 ), vec3( 0.78 + 0.44 * h ), K ), ( 1.0 - smoothstep( j * 0.5 - px * 0.6, j * 0.5 + px * 0.6, e * w ) ) * K ); }
vec4 hexes( vec2 p, float s, float j, float px ) { vec2 r = vec2( 1.0, 1.7320508 ), h = r * 0.5, q = p / s, a = mod( q, r ) - h, b = mod( q - h, r ) - h, g = dot( a, a ) < dot( b, b ) ? a : b; vec2 id = q - g; g = abs( g ); float d = 0.5 - max( dot( g, normalize( vec2( 1.0, 1.7320508 ) ) ), g.x ); float K = clamp( 1.5 - px / ( s * 0.5 ), 0.0, 1.0 ); return vec4( mix( vec3( 1.0 ), vec3( 0.82 + 0.36 * h21( floor( id * 4.0 + 0.5 ) ) ), K ), ( 1.0 - smoothstep( j * 0.5 - px * 0.6, j * 0.5 + px * 0.6, d * s ) ) * K ); }
float slabs( vec2 p, vec2 s, float j, float px ) { vec2 f = fract( p / s ) * s, e = min( f, s - f ); return ( 1.0 - smoothstep( j * 0.5 - px * 0.6, j * 0.5 + px * 0.6, min( e.x, e.y ) ) ) * clamp( 1.6 - px * 6.0, 0.0, 1.0 ); }
` + s.fragmentShader.replace('#include <map_fragment>', /* glsl */`
  vec4 cv = texture2D( uCov, ( vGl - uCovB.xy ) * uCovB.zw ); if ( cv.r > 0.5 ) discard;
  vec3 gn = normalize( cross( dFdx( vGw ), dFdy( vGw ) ) );
  vec2 fw3 = fwidth( vG ); float px = max( fw3.x, fw3.y ); vec3 C = uCol; gR = 0.95; gH = 0.0; float gd = length( vGw - cameraPosition );
  float big = vn( vG * 0.11 ) * 0.5 + vn( vG * 0.6 + 7.0 ) * 0.3 + vn( vG * 3.1 ) * 0.2, near = clamp( 1.5 - px * 60.0, 0.0, 1.0 ), grit = ( vn( vG * 95.0 ) - 0.5 ) * near;
  if ( uCls < 0.5 ) { vec4 b = bricks( vG, 0.2, 0.1, 0.006, px ); C *= b.rgb * ( 1.0 - 0.45 * b.a ) * ( 0.85 + 0.3 * big ) + grit * 0.12; gH = - b.a * 0.003; }
  else if ( uCls < 1.5 || ( uCls > 12.5 && uCls < 13.5 ) ) { // grass: patches, then tufts, then blades as you come close
    float t1 = vn( vG * 2.3 ), t2 = vn( vG * 11.0 + 3.0 ), bl = vn( vec2( vG.x * 170.0 + vn( vG * 9.0 ) * 6.0, vG.y * 38.0 ) ), nb = clamp( 1.5 - px * 90.0, 0.0, 1.0 ), nt = clamp( 1.5 - px * 9.0, 0.0, 1.0 );
    C *= 0.74 + 0.5 * big; C = mix( C, C * vec3( 1.32, 1.16, 0.78 ), smoothstep( 0.52, 0.85, vn( vG * 0.33 + 20.0 ) ) * 0.55 ); C *= 1.0 + ( t2 - 0.5 ) * 0.42 * nt + ( t1 - 0.5 ) * 0.22; C *= 1.0 + ( bl - 0.5 ) * 1.05 * nb; gH = ( bl * 0.012 + t2 * 0.01 ) * nb; if ( uCls > 5.0 ) C = uCol * ( 0.9 + 0.2 * step( 0.5, fract( vG.x / 9.14 ) ) ) * ( 1.0 + ( bl - 0.5 ) * 0.5 * nb ); }
  else if ( uCls < 2.5 ) { vec4 b = herring( vG, 0.1, 0.006, px ); C *= b.rgb * ( 0.84 + 0.32 * big ); C = mix( C, vec3( 0.20, 0.17, 0.145 ), b.a * 0.7 ) * ( 1.0 + grit * 0.25 ); gH = - b.a * 0.003; }
  else if ( uCls < 3.5 || ( uCls > 6.5 && uCls < 7.5 ) || ( uCls > 10.5 && uCls < 11.5 ) ) { vec4 b = bricks( vG, 1.5, 0.75, 0.01, px ); C *= mix( vec3( 1.0 ), b.rgb, 0.3 ) * ( 0.84 + 0.32 * big ) * ( 1.0 - 0.5 * b.a ) * ( 1.0 + grit * 0.3 ); gH = - b.a * 0.004; gR = 0.85; }
  else if ( uCls < 4.5 ) { C *= ( 0.82 + 0.36 * big ) * ( 1.0 + ( vn( vG * 70.0 ) - 0.5 ) * 0.9 * near ); gH = vn( vG * 70.0 ) * 0.002 * near; }
  else if ( uCls < 5.5 ) { float t = vn( vG * 6.0 ), l = vn( vG * 31.0 ); C *= 0.55 + 0.9 * t; C = mix( C, vec3( 0.075, 0.135, 0.04 ), smoothstep( 0.4, 0.6, l ) * 0.75 ); gH = l * 0.03 * near; }
  else if ( uCls < 6.5 ) { float s = slabs( vG, vec2( 1.52 ), 0.012, px ); C *= ( 0.86 + 0.28 * big ) * ( 0.94 + 0.12 * h21( floor( vG / 1.52 ) ) ) * ( 1.0 - 0.45 * s ) * ( 1.0 + grit * 0.28 ); gH = - s * 0.005; }
  else if ( uCls < 8.5 ) { C *= ( 0.75 + 0.5 * big ) * ( 1.0 + ( vn( vG * 48.0 ) - 0.5 ) * 0.9 * near ); gH = vn( vG * 48.0 ) * 0.004 * near; }
  else if ( uCls < 10.5 ) { vec4 b = hexes( vG, 0.2, 0.006, px ); C *= b.rgb * ( 0.85 + 0.3 * big ) * ( 1.0 - 0.5 * b.a ) * ( 1.0 + grit * 0.3 ); gH = - b.a * 0.003; }
  else if ( uCls < 12.5 ) { gR = 0.06; gH = vn( vG * 4.0 ) * 0.004; }
  else if ( uCls < 14.5 ) { C *= 0.92 + 0.16 * big + grit * 0.2; }
  else { float p = vG.x / 0.14, e = abs( fract( p ) - 0.5 ); C *= ( 0.75 + 0.5 * h21( vec2( floor( p ), floor( vG.y / 2.4 ) ) ) ) * ( 1.0 - 0.6 * smoothstep( 0.46, 0.5, e ) * clamp( 1.5 - px * 12.0, 0.0, 1.0 ) ); }
  // beside a street: roadway the map has there is pavement, and a drop to the street a rough stone wall
  float bs = step( 0.5, cv.g ), wl = bs * ( 1.0 - smoothstep( 0.62, 0.8, abs( gn.y ) ) ), sl = slabs( vG, vec2( 1.52 ), 0.012, px );
  if ( bs * step( abs( uCls - 4.0 ), 0.5 ) > 0.5 ) C = vec3( 0.36, 0.352, 0.335 ) * ( 0.86 + 0.28 * big ) * ( 1.0 - 0.45 * sl );
  if ( wl > 0.0 ) { vec2 wp = vec2( vG.x + vG.y, vGw.y ); C = mix( C, vec3( 0.215, 0.2, 0.178 ) * ( 0.6 + 0.5 * vn( wp * 1.9 ) + 0.4 * vn( wp * 8.0 ) ), wl ); }
  diffuseColor.rgb = max( C, vec3( 0.0 ) );`)
      .replace('#include <roughnessmap_fragment>', 'float roughnessFactor = gR;')
      .replace('#include <normal_fragment_maps>', 'if ( gd < 30.0 ) { vec3 sx = dFdx( - vViewPosition ), sy = dFdy( - vViewPosition ), n0 = normal, r1 = cross( sy, n0 ), r2 = cross( n0, sx ); float dt = dot( sx, r1 ); float hx = clamp( dFdx( gH ), -0.02, 0.02 ), hy = clamp( dFdy( gH ), -0.02, 0.02 ); normal = normalize( abs( dt ) * n0 - sign( dt ) * ( hx * r1 + hy * r2 ) * clamp( 1.5 - gd / 18.0, 0.0, 1.0 ) ); }'); };
  m.customProgramCacheKey = () => 'campus-ground-4'; return m;
}
