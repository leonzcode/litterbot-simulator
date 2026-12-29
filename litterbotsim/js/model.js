// LitterBot's model from the Onshape CAD (Complete Assembly.x_t), baked by tools into rigid links.
// Robot frame: x to the right (axle), y up, z forward. Metres. The tyres touch y = 0.
import * as THREE from 'three';

export async function loadRobot(base) {
  const meta = await (await fetch(base + 'litterbot.json?v=1')).json();
  const bin = await (await fetch(base + 'litterbot.bin?v=1')).arrayBuffer();
  const geo = {};
  for (const [name, L] of Object.entries(meta.links)) {
    const q = new Int16Array(bin, L.pos, L.n * 3); const pos = new Float32Array(L.n * 3);
    for (let i = 0; i < pos.length; i++) pos[i] = q[i] * meta.posScale;
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    g.setAttribute('color', new THREE.BufferAttribute(new Uint8Array(bin, L.col, L.n * 3), 3, true));
    g.setIndex(new THREE.BufferAttribute(L.i32 ? new Uint32Array(bin, L.idx, L.ni) : new Uint16Array(bin, L.idx, L.ni), 1));
    g.computeVertexNormals(); geo[name] = g;
  }
  const mat = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.75, metalness: 0.05, side: THREE.DoubleSide });
  const V = (a) => new THREE.Vector3(...a);
  const mesh = (name, origin) => { const m = new THREE.Mesh(geo[name], mat); m.position.copy(origin).negate(); m.castShadow = true; m.name = name; return m; };
  // a joint: group placed at its pivot (relative to the parent's pivot); meshes inside are offset back
  function joint(parent, parentPivot, pivot, axis) {
    const j = new THREE.Group(); j.position.copy(pivot).sub(parentPivot); j.userData = { axis: V(axis).normalize(), pivot: pivot.clone(), q: 0 };
    parent.add(j); return j;
  }
  const setQ = (j, q) => { j.userData.q = q; j.quaternion.setFromAxisAngle(j.userData.axis, q); };
  const root = new THREE.Group(); root.name = 'litterbot';
  const body = new THREE.Group(); root.add(body); // carries pitch/roll from the suspension
  const O = new THREE.Vector3();
  body.add(mesh('chassis', O));
  // suspension and wheels
  const corners = {};
  for (const c of ['LF', 'RF', 'LB', 'RB']) {
    const sp = V(meta.susp[c].pivot); const sj = joint(body, O, sp, [0, 0, 1]); sj.add(mesh('susp' + c, sp));
    const wc = V(meta.wheels[c].centre); const wj = joint(sj, sp, wc, [1, 0, 0]); wj.add(mesh('wheel' + c, wc));
    corners[c] = { susp: sj, wheel: wj, centre: wc, radius: meta.wheels[c].radius, pivot: sp };
  }
  // arm
  const J = meta.joints;
  const p1 = V(J.shoulderRoll.point), p2 = V(J.shoulderPitch.point), p3 = V(J.elbow.point), p4 = V(J.wristRoll.point);
  const j1 = joint(body, O, p1, J.shoulderRoll.axis); j1.add(mesh('clevis', p1));
  const j2 = joint(j1, p1, p2, J.shoulderPitch.axis); j2.add(mesh('upperArm', p2));
  const j3 = joint(j2, p2, p3, J.elbow.axis); j3.add(mesh('forearm', p3));
  const j4 = joint(j3, p3, p4, J.wristRoll.axis); j4.add(mesh('wrist', p4));
  // claw: links turn about their own base pins; jaws translate with the parallelogram
  const pinAxis = V(meta.claw.pinAxis).normalize();
  const claw = { A: { links: [], jaw: null }, B: { links: [], jaw: null } };
  for (const s of ['A', 'B']) {
    for (const l of meta.claw[s].links) { const pv = V(l.pivot); const lj = joint(j4, p4, pv, meta.claw.pinAxis); lj.add(mesh(l.name, pv)); claw[s].links.push(lj); }
    const jaw = new THREE.Group(); jaw.add(mesh('clawJaw' + s, p4)); j4.add(jaw); claw[s].jaw = jaw;
    claw[s].pivot = V(meta.claw[s].pivot); claw[s].distal = V(meta.claw[s].distal);
  }
  // which way closes: try a small turn on side A and see if the two distal pins come together
  const turned = (s, q) => claw[s].distal.clone().sub(claw[s].pivot).applyAxisAngle(pinAxis, q).add(claw[s].pivot);
  const gap0 = claw.A.distal.distanceTo(claw.B.distal);
  const signA = turned('A', 0.05).distanceTo(claw.B.distal) < gap0 ? 1 : -1;
  const signB = turned('B', 0.05).distanceTo(claw.A.distal) < gap0 ? 1 : -1;
  // tool point: between the jaws, at the far end of the jaw pads
  const jawPts = (s) => { const g = geo['clawJaw' + s].attributes.position; const a = []; for (let i = 0; i < g.count; i++) a.push(new THREE.Vector3(g.getX(i), g.getY(i), g.getZ(i))); return a; };
  const all = [...jawPts('A'), ...jawPts('B')]; const mid = all.reduce((s, p) => s.add(p), new THREE.Vector3()).divideScalar(all.length);
  const dir = mid.clone().sub(p4).normalize(); let far = -Infinity; for (const p of all) far = Math.max(far, p.clone().sub(mid).dot(dir));
  const tipCad = mid.clone().add(dir.clone().multiplyScalar(far * 0.8));
  const tip = new THREE.Object3D(); tip.position.copy(tipCad).sub(p4); j4.add(tip);
  const clawState = { open: 0.5 };
  // claw opening: link turn from the CAD pose. +0.3 rad brings the pads together, -1.3 rad leaves 7.6 cm between them
  // (measured on the CAD jaws); how far the real linkage can turn is assumed.
  const Q_SHUT = 0.3, Q_OPEN = -1.3;
  const clawQ = (open) => Q_SHUT + (Q_OPEN - Q_SHUT) * open;
  function setClaw(open) { // 0 closed .. 1 open
    clawState.open = open; const q = clawQ(open);
    for (const [s, sg] of [['A', signA], ['B', signB]]) {
      for (const lj of claw[s].links) setQ(lj, q * sg);
      const d = claw[s].distal.clone().sub(claw[s].pivot); const moved = d.clone().applyAxisAngle(pinAxis, q * sg).sub(d);
      claw[s].jaw.position.copy(moved);
    }
  }
  const gapAt = (open) => { const q = clawQ(open); return turned('A', q * signA).distanceTo(turned('B', q * signB)); };
  // Grip pads. The CAD jaws are flat plates that close edge to edge, and their gripping edges (the last 5 cm of each
  // finger) are still 3.7 cm apart when the tabs higher up meet, which is where the linkage stops: nothing thinner
  // than that could be held, and a cigarette butt hung between open fingers. A rubber pad on each gripping edge, half
  // that gap thick, lets the pads meet when the claw is shut (assumed: the CAD has no pads). The pads are built in the
  // jaws' own CAD frame (as the jaw meshes), so they move with the jaws.
  const movedOf = (s, open) => { const sg = s === 'A' ? signA : signB, d = claw[s].distal.clone().sub(claw[s].pivot); return d.clone().applyAxisAngle(pinAxis, clawQ(open) * sg).sub(d); };
  const jawJ4 = (s, open) => { const g = geo['clawJaw' + s].attributes.position, off = movedOf(s, open).sub(p4), out = []; for (let i = 0; i < g.count; i++) out.push(new THREE.Vector3(g.getX(i), g.getY(i), g.getZ(i)).add(off)); return out; }; // in j4's frame
  const cenOf = (a) => a.reduce((t, v) => t.add(v), new THREE.Vector3()).divideScalar(a.length);
  const pads = (() => {
    const A0 = jawJ4('A', 0), B0 = jawJ4('B', 0), A1 = jawJ4('A', 1), B1 = jawJ4('B', 1);
    const u = cenOf(B1).sub(cenOf(B0)).sub(cenOf(A1).sub(cenOf(A0))).normalize(); // from pad A towards pad B (B moves away as it opens)
    const tl = tip.position.clone().normalize(), L = tl.addScaledVector(u, -tl.dot(u)).normalize(), w = u.clone().cross(L).normalize(); // L: out along the fingers
    const FINGER = 0.05, out = { u, L, w, len: FINGER, faces: {} };
    const fin = (P) => { const lMax = Math.max(...P.map(v => v.dot(L))); return { lMax, P: P.filter(v => v.dot(L) > lMax - FINGER) }; };
    const fa = fin(A0), fb = fin(B0), inA = Math.max(...fa.P.map(v => v.dot(u))), inB = Math.min(...fb.P.map(v => v.dot(u)));
    const th = Math.max(0.002, (inB - inA - 0.001) / 2); out.th = th;
    const mk = (s, f, inner, dir) => { // dir +1: the pad grows from the edge towards +u (pad A), -1 towards -u (pad B)
      const ws = f.P.map(v => v.dot(w)), w0 = Math.min(...ws) - 0.002, w1 = Math.max(...ws) + 0.002, depth = Math.max(0.012, w1 - w0); out.depth = depth;
      const c = u.clone().multiplyScalar(inner + dir * th / 2).addScaledVector(L, f.lMax - FINGER / 2 + 0.004).addScaledVector(w, (w0 + w1) / 2); // j4 frame, shut; 4 mm past the finger's end, so the pads reach the ground first
      const cad = c.clone().sub(movedOf(s, 0)).add(p4); // the same point in the CAD frame the jaw meshes use
      // a block along the finger with its tip bevelled up from the gripping edge (1.2 cm higher at the back), so the
      // gripping edge comes lowest, as a gripper's fingertips are shaped: a tilted claw can still reach right down
      // beside a small item on the ground (with square tips their back corner met the ground first)
      const xi = dir * th / 2, xo = -dir * th / 2, y0 = -FINGER / 2, yi = FINGER / 2, yo = FINGER / 2 - Math.min(0.012, FINGER * 0.3), d2 = depth / 2, V = [];
      const tri = (a, b, c) => V.push(...a, ...b, ...c), quad = (a, b, c, e) => { tri(a, b, c); tri(a, c, e); };
      const P = (x, y, z) => [x, y, z];
      quad(P(xi, y0, -d2), P(xi, yi, -d2), P(xi, yi, d2), P(xi, y0, d2)); quad(P(xo, y0, -d2), P(xo, y0, d2), P(xo, yo, d2), P(xo, yo, -d2)); // the gripping face, the back
      quad(P(xi, y0, -d2), P(xi, y0, d2), P(xo, y0, d2), P(xo, y0, -d2)); quad(P(xi, yi, -d2), P(xo, yo, -d2), P(xo, yo, d2), P(xi, yi, d2)); // top, bevelled tip
      for (const z of [-d2, d2]) { quad(P(xi, y0, z), P(xo, y0, z), P(xo, yo, z), P(xi, yi, z)); } // the sides
      const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(V, 3)); g.computeVertexNormals();
      g.applyMatrix4(new THREE.Matrix4().makeBasis(u, L, w).setPosition(cad)); geo['clawPad' + s] = g;
      out.faces[s] = cad.clone().addScaledVector(u, dir * th / 2).sub(p4); // the gripping face's middle, in the jaw group's frame
    };
    mk('A', fa, inA, 1); mk('B', fb, inB, -1);
    return out;
  })();
  const padMat = new THREE.MeshStandardMaterial({ color: 0x2a2a2c, roughness: 0.95, metalness: 0, side: THREE.DoubleSide });
  for (const s of ['A', 'B']) { const m = new THREE.Mesh(geo['clawPad' + s], padMat); m.position.copy(p4).negate(); m.name = 'clawPad' + s; m.castShadow = true; claw[s].jaw.add(m); }
  // the gap between the two gripping faces and their middle, in j4's frame, for an opening
  const faceJ4 = (s, open) => pads.faces[s].clone().add(movedOf(s, open));
  pads.gapAt = (open) => faceJ4('B', open).sub(faceJ4('A', open)).dot(pads.u);
  pads.midAt = (open) => faceJ4('A', open).add(faceJ4('B', open)).multiplyScalar(0.5);
  setClaw(0.5);
  const sensor = { camera: new THREE.Vector3(-0.03, 0.70, 0.36), lidar: new THREE.Vector3(-0.03, 0.42, 0.40) };
  return {
    root, body, corners, meta, geo, mat, tip, sensor,
    arm: { j1, j2, j3, j4, setQ, setClaw, clawState, gapAt, maxGap: gapAt(1), minGap: gapAt(0), base: p1.clone(), pads },
    dims: { length: meta.links.wheelRF.max[2] - meta.links.wheelLB.min[2], width: meta.links.wheelRF.max[0] - meta.links.wheelLF.min[0], height: meta.links.chassis.max[1],
      track: corners.RF.centre.x - corners.LF.centre.x, wheelbase: corners.RF.centre.z - corners.RB.centre.z, wheelR: corners.RF.radius, scale: meta.scale },
  };
}
