// retarget2.js (chat demo, 2026-12-08; retarget.js plus robot-to-robot): the reference motion for a body with changed proportions, computed in the
// page (no server): robot-to-robot retargeting by inverse kinematics, frame by frame, on the simulator's own
// kinematics (mj_kinematics of the rebuilt model).
//
// Source: the real robot's reference (the one the policy was evaluated with). Per frame, forward kinematics of
// the real robot gives where its feet and hands are. Targets for the changed body:
//   feet   position: the real robot's foot position, scaled about the motion's start by lam = new leg length /
//          old (so a step is lam times as long and a standing foot stays where it stands), plus a sideways offset
//          that puts the foot under the new hip (constant while that foot stands); height = new ankle height +
//          lam x lift; attitude: the real robot's;
//   pelvis attitude: the reference's; place over the floor: the scaled path (soft); height: free;
//   hands  only where needed: a hand that rests on the floor in the source keeps that height; otherwise a wrist
//          or a hand's far end that the source's joint angles would put below HAND_MIN is held at HAND_MIN;
//   every joint is pulled to its angle in the source motion (this keeps the style and decides the pelvis height).
// Solved by damped least squares, started from the previous frame's solution (one iteration per frame, two robot to robot, more on
// the first), Jacobian of the joint angles by finite differences of mj_kinematics, of the root in closed form.
// This is not the retargeting the training bodies got (that one starts from the human motion, on a GPU).
//
// retarget2.js adds a second use, robot to robot: retargetClip(L, c, X) carries the reference of ANOTHER robot X
// (its model, joint map and one clip) to this page's real robot. What differs from the same-robot case:
//   joints: by the shared joint slots (the source's angle in a slot becomes this robot's angle in the same slot;
//           a slot this robot has and the source lacks stays at its default);
//   the attitude and the path come from the body the legs hang on in the source (geom.pelvis), and are asked of
//           this robot's own such body, which need not be the simulator's root body;
//   feet attitude: the source's, times the difference of the two robots' foot frames in their standing poses;
//   lam = this robot's leg length / the source's; start height from the two standing poses.
// The same-robot case is computed as in retarget.js.

const W_FOOT = 1.0, W_FOOT_ROT = 0.2, W_PELVIS_XY = 0.3, W_PELVIS_ROT = 1.0, W_HAND = 1.0;
const W_SELF = 10.0, W_SELF_HOLD = 1.0, W_SELF_SLOW = 1.0, SELF_SAFE = 0.03, SELF_BAND = 0.04, SELF_FAR = 0.08, SELF_WRONG = 0.02, SELF_ROWS = 10, SELF_STEP = 0.05, SELF_CATCH = 0.03;
const W_LEG = 0.06, W_REST = 0.3, MU = 1e-5, EPS = 1e-4, HAND_MIN = 0.03, HAND_ON = 0.10, HAND_OFF = 0.22, W_FLOOR = 3.0;

function quatMul(a, b) {
  return [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
          a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
}
function rotVecQuat(v) {
  const a = Math.hypot(v[0], v[1], v[2]);
  if (a < 1e-12) return [1, 0.5 * v[0], 0.5 * v[1], 0.5 * v[2]];
  const s = Math.sin(a / 2) / a;
  return [Math.cos(a / 2), s * v[0], s * v[1], s * v[2]];
}
function matQuat(R) { // row-major 3x3 -> wxyz
  const t = R[0] + R[4] + R[8];
  let w, x, y, z;
  if (t > 0) { const s = Math.sqrt(t + 1) * 2; w = s / 4; x = (R[7] - R[5]) / s; y = (R[2] - R[6]) / s; z = (R[3] - R[1]) / s; }
  else if (R[0] > R[4] && R[0] > R[8]) { const s = Math.sqrt(1 + R[0] - R[4] - R[8]) * 2; w = (R[7] - R[5]) / s; x = s / 4; y = (R[1] + R[3]) / s; z = (R[2] + R[6]) / s; }
  else if (R[4] > R[8]) { const s = Math.sqrt(1 + R[4] - R[0] - R[8]) * 2; w = (R[2] - R[6]) / s; x = (R[1] + R[3]) / s; y = s / 4; z = (R[5] + R[7]) / s; }
  else { const s = Math.sqrt(1 + R[8] - R[0] - R[4]) * 2; w = (R[3] - R[1]) / s; x = (R[2] + R[6]) / s; y = (R[5] + R[7]) / s; z = s / 4; }
  return [w, x, y, z];
}
// rotation vector (world frame) that turns attitude A into attitude B, both row-major 3x3, small-angle form
function rotErr(A, a, B, b, out, o) {
  // 0.5 * sum over columns of (col_A x col_B)
  let x = 0, y = 0, z = 0;
  for (let c = 0; c < 3; c++) {
    const ax = A[a + c], ay = A[a + 3 + c], az = A[a + 6 + c], bx = B[b + c], by = B[b + 3 + c], bz = B[b + 6 + c];
    x += ay * bz - az * by; y += az * bx - ax * bz; z += ax * by - ay * bx;
  }
  out[o] = 0.5 * x; out[o + 1] = 0.5 * y; out[o + 2] = 0.5 * z;
}
function cholSolve(A, b, n) { // A (n x n, row-major, symmetric positive definite) is overwritten; b becomes x
  for (let j = 0; j < n; j++) {
    let s = A[j * n + j];
    for (let k = 0; k < j; k++) s -= A[j * n + k] * A[j * n + k];
    const d = Math.sqrt(Math.max(s, 1e-18));
    A[j * n + j] = d;
    for (let i = j + 1; i < n; i++) {
      let t = A[i * n + j];
      for (let k = 0; k < j; k++) t -= A[i * n + k] * A[j * n + k];
      A[i * n + j] = t / d;
    }
  }
  for (let i = 0; i < n; i++) { let t = b[i]; for (let k = 0; k < i; k++) t -= A[i * n + k] * b[k]; b[i] = t / A[i * n + i]; }
  for (let i = n - 1; i >= 0; i--) { let t = b[i]; for (let k = i + 1; k < n; k++) t -= A[k * n + i] * b[k]; b[i] = t / A[i * n + i]; }
}

// L: the Live engine (fields used: mj, model0, model, body, G, q, n); c: one clip with the real robot's reference
// in c.p0, c.R0, c.q0 (canonical joint slots) and the simple refit's root height in c.p (used as the start).
// Writes c.p, c.R, c.v, c.w, c.q, c.qd, c.qpos0, c.qvel0 and returns measurements.
export function retargetClip(L, c, X) {
  const t0 = typeof performance !== "undefined" ? performance.now() : Date.now();
  const cross = !!X, mj = L.mj, B = L.body, G = L.G, tr = B.tr, n = L.n, J = tr.mask.length, nF = c.refFrames;
  const m0 = cross ? X.model : L.model0, B0 = cross ? X.body : B, G0 = cross ? X.G : G, n0 = cross ? X.n : n, tr0 = B0.tr;
  const m1 = cross ? L.model0 : L.model, q = cross ? null : L.q;
  const sP = cross ? X.p : c.p0, sR = cross ? X.R : c.R0, sQ = cross ? X.q : c.q0;      // the source's root place, attitude, joint slots
  if (!L.ikd0) L.ikd0 = new mj.MjData(L.model0);
  if (cross) { if (!X.data) X.data = new mj.MjData(m0); }
  else if (!L.ikd1 || L.ikd1Model !== m1) { if (L.ikd1) L.ikd1.delete(); L.ikd1 = new mj.MjData(m1); L.ikd1Model = m1; }
  const d0 = cross ? X.data : L.ikd0, d1 = cross ? L.ikd0 : L.ikd1, nv = 6 + n;
  // root: the simulator's free body (its pose is what the reference stores). pelvis: the body whose attitude and
  // place are asked for: the root in the same-robot case, the body the legs hang on in the robot-to-robot case.
  const feet = [G.tracked[3], G.tracked[6]], hands = [G.tracked[10], G.tracked[13]], root = G.root, pelvis = cross ? G.pelvis : G.root;
  const feet0 = [G0.tracked[3], G0.tracked[6]], hands0 = [G0.tracked[10], G0.tracked[13]], pelvis0 = cross ? G0.pelvis : G0.root;
  const r = G.ref.left_, r0 = G0.ref.left_, ql = q ? q.len : { thigh: 1, shank: 1 };
  const lam = (r.len.thigh * ql.thigh + r.len.shank * ql.shank) / (r0.len.thigh + r0.len.shank);
  let a0 = r0.foot.height, a1 = r.foot.height * (q ? q.foot.z : 1);   // replaced below by the heights measured in the simulator
  const slotOf = new Int32Array(n).fill(-1), slotOf0 = new Int32Array(n0).fill(-1);
  for (let s = 0; s < J; s++) { if (tr.mask[s]) slotOf[tr.index[s]] = s; if (tr0.mask[s]) slotOf0[tr0.index[s]] = s; }
  const srcNative = (f, i) => { const s = slotOf0[i]; return s < 0 ? B0.q0n[i] : sQ[J * f + s] * tr0.sign[s] + tr0.offset[s]; };
  const nativeOf = (src, f, i) => { const s = slotOf[i]; return s < 0 || !tr0.mask[s] ? B.q0n[i] : src[J * f + s] * tr.sign[s] + tr.offset[s]; };
  const setPoseOf = (d, Bx, nx, p, qt, jn) => {
    const qp = d.qpos;
    qp[0] = p[0]; qp[1] = p[1]; qp[2] = p[2]; qp[3] = qt[0]; qp[4] = qt[1]; qp[5] = qt[2]; qp[6] = qt[3];
    for (let i = 0; i < nx; i++) qp[Bx.qadr[i]] = jn[i];
  };
  const setPose = (d, p, qt, jn) => setPoseOf(d, B, n, p, qt, jn);
  const jn = new Float64Array(n), jn0 = new Float64Array(n0);

  // sideways offset of a foot under the new hips: stand pose of both bodies, root at the origin
  for (let i = 0; i < n; i++) jn[i] = B.q0n[i];
  for (let i = 0; i < n0; i++) jn0[i] = B0.q0n[i];
  // a0, a1: how high the foot link's origin is above its sole when the foot stands flat, on the source body and on
  // the new one. Measured in the simulator: stand pose with that origin on the floor plane, deepest floor contact.
  // (The geometry table's ankle height is the first ankle joint's, which is not this link's origin on every robot.)
  const flat = (m, d, Bx, nx, jx, ft) => {
    setPoseOf(d, Bx, nx, [0, 0, 1], [1, 0, 0, 0], jx); mj.mj_kinematics(m, d);
    d.qpos[2] = 1 - Math.min(d.xpos[3 * ft[0] + 2], d.xpos[3 * ft[1] + 2]); mj.mj_forward(m, d);
    let h = 0;
    const onFoot = (g) => { for (let b = m.geom_bodyid[g], n = 0; b > 0 && n < 64; b = m.body_parentid[b], n++) if (b === ft[0] || b === ft[1]) return true; return false; };
    for (let i = 0; i < d.ncon; i++) {   // contacts of the floor plane (geom type 0) with a foot link or a link below it; a long arm can reach the floor too
      const k = d.contact.get(i), p1 = m.geom_type[k.geom1] === 0, p2 = m.geom_type[k.geom2] === 0;
      if ((p1 && onFoot(k.geom2)) || (p2 && onFoot(k.geom1))) h = Math.max(h, -k.dist);
    }
    return h;
  };
  let flatHeights = null;
  try { const h0 = flat(m0, d0, B0, n0, jn0, feet0), h1 = flat(m1, d1, B, n, jn, feet); if (h0 > 0.005 && h1 > 0.005) { a0 = h0; a1 = h1; flatHeights = [h0, h1]; } } catch (e) { /* the table's values stay */ }
  setPoseOf(d0, B0, n0, [0, 0, 1], [1, 0, 0, 0], jn0); mj.mj_kinematics(m0, d0);
  setPose(d1, [0, 0, 1], [1, 0, 0, 0], jn); mj.mj_kinematics(m1, d1);
  // ---- the arms keep off the body (same robot with other proportions only) ------------------------------------
  // With longer arms or wider hips the source's joint angles can put a hand or a forearm inside a thigh, the
  // pelvis, the torso or the other arm. Rule, as in differential inverse kinematics with collision avoidance (mink's
  // CollisionAvoidanceLimit, GMR, Holosoma-Tracker), as soft rows of this least-squares problem: for a pair of
  // collision shapes (one on an arm, one elsewhere), the distance stays at SELF_SAFE or more, or at the source's own
  // distance where the real robot comes closer than that. Distances and nearest points: the simulator's
  // mj_geomDistance (any shape). What is added to the usual rule: the side. A reference that goes through a thigh
  // comes out on its far side, and a rule that only knows the nearest surface would then push the hand out there
  // (the hand jumps through the leg). While a pair has a row, the direction it was pushed along in the last frame
  // (in the frame of the second shape's link) is kept, and a pair found on the other side of that is pushed back
  // along it. (The source's direction was tried as the side and dropped: on a body with much wider hips the arm
  // lies elsewhere around the hip than on the real robot, and shallow overlaps were pushed through the link.)
  // Only the arm's own joints answer these rows. Pairs that overlap or touch on the standing real robot
  // (neighbouring links) are left out.
  let sc = null, ft = null;
  if (!cross && L.selfAvoid !== false && typeof mj.mj_geomDistance === "function" && mj.DoubleBuffer && m0.ngeom === m1.ngeom && m0.nbody === m1.nbody) {
    try {
      ft = new mj.DoubleBuffer(6);
      const up = (b) => { const s = []; for (let x = b, k = 0; x > 0 && k < 64; x = m1.body_parentid[x], k++) s.push(x); return s; };
      const other = new Set(up(hands[1])), common = up(hands[0]).find((x) => other.has(x)) || 0;
      const top = hands.map((h) => { let x = h; for (let k = 0; k < 64 && x > 0 && m1.body_parentid[x] !== common; k++) x = m1.body_parentid[x]; return x; });
      const armOf = new Int8Array(m1.nbody).fill(-1);
      for (let b = 1; b < m1.nbody; b++) for (const x of up(b)) { if (x === top[0]) { armOf[b] = 0; break; } if (x === top[1]) { armOf[b] = 1; break; } }
      const solid = (g) => m1.geom_type[g] !== 0 && m1.geom_bodyid[g] > 0 && (m1.geom_contype[g] !== 0 || m1.geom_conaffinity[g] !== 0);
      const pairs = []; let left = 0, same = true;
      for (let g = 0; g < m1.ngeom; g++) if (m0.geom_bodyid[g] !== m1.geom_bodyid[g]) same = false;
      if (same && common > 0 && top[0] > 0 && top[1] > 0) for (let g1 = 0; g1 < m1.ngeom; g1++) {
        const b1 = m1.geom_bodyid[g1], k1 = armOf[b1];
        if (k1 < 0 || !solid(g1)) continue;
        for (let g2 = 0; g2 < m1.ngeom; g2++) {
          const b2 = m1.geom_bodyid[g2], k2 = armOf[b2];
          if (!solid(g2) || k2 === k1 || (k2 >= 0 && g2 < g1) || m1.body_parentid[b1] === b2 || m1.body_parentid[b2] === b1) continue;
          if (mj.mj_geomDistance(m0, d0, g1, g2, 0.05, ft) < 0.005) { left++; continue; }   // d0: the real robot, standing
          pairs.push(g1, g2);
        }
      }
      const armJ = new Uint8Array(n);
      for (let i = 0; i < n; i++) armJ[i] = armOf[m1.jnt_bodyid[L.nat[i]]] + 1;   // 0: not an arm joint, 1 and 2: the arm of hands[0], hands[1]
      if (pairs.length) sc = { pairs: Int32Array.from(pairs), n: pairs.length / 2, left, armJ, held: new Uint8Array(pairs.length / 2), act: [], near: [], armOf, f: 0, src: false, dir: new Float64Array(3 * pairs.length / 2), frames: 0, before: 0, after: 0, framesBefore: 0, framesAfter: 0, rate: 0 };
    } catch (e) { sc = null; }
  }
  // distance between two shapes for the pose now in d: [distance, nearest point on the first (3), on the second (3)],
  // or null when they are farther apart than far
  const gdist = (m, d, g1, g2, far) => { const r = mj.mj_geomDistance(m, d, g1, g2, far, ft); if (!(r < far - 1e-9)) return null; const v = ft.GetView(); return [r, v[0], v[1], v[2], v[3], v[4], v[5]]; };
  const toLocal = (d, b, x, y, z) => { const R = d.xmat, o = 9 * b, P = d.xpos; x -= P[3 * b]; y -= P[3 * b + 1]; z -= P[3 * b + 2]; return [R[o] * x + R[o + 3] * y + R[o + 6] * z, R[o + 1] * x + R[o + 4] * y + R[o + 7] * z, R[o + 2] * x + R[o + 5] * y + R[o + 8] * z]; };
  const turnOut = (d, b, v) => { const R = d.xmat, o = 9 * b; return [R[o] * v[0] + R[o + 1] * v[1] + R[o + 2] * v[2], R[o + 3] * v[0] + R[o + 4] * v[1] + R[o + 5] * v[2], R[o + 6] * v[0] + R[o + 7] * v[1] + R[o + 8] * v[2]]; };
  const turnIn = (d, b, v) => { const R = d.xmat, o = 9 * b; return [R[o] * v[0] + R[o + 3] * v[1] + R[o + 6] * v[2], R[o + 1] * v[0] + R[o + 4] * v[1] + R[o + 7] * v[2], R[o + 2] * v[0] + R[o + 5] * v[1] + R[o + 8] * v[2]]; };
  // the distance with its side. k: [distance, points]; nk: the kept direction, in the world, or null. Returns
  // [distance (negative inside, and on the other side of the kept direction), direction to push along (3), other side?]
  const sided = (k, nk, mayBeOther) => {
    const dd = k[0], ok = Math.abs(dd) > 1e-6, nx = ok ? (k[4] - k[1]) / dd : (nk ? nk[0] : 0), ny = ok ? (k[5] - k[2]) / dd : (nk ? nk[1] : 0), nz = ok ? (k[6] - k[3]) / dd : (nk ? nk[2] : 1);
    if (!nk || nx * nk[0] + ny * nk[1] + nz * nk[2] >= 0 || !(dd < 0 || mayBeOther)) return [dd, nx, ny, nz, 0];
    return [-Math.abs(dd) - SELF_WRONG, nk[0], nk[1], nk[2], 1];
  };
  // the distance asked of pair i in the frame now being solved: SELF_SAFE, or the real robot's own distance in that
  // frame where it comes closer (hands that touch stay touching)
  const selfAsked = (i) => {
    const S = sc, f = S.f;
    if (!S.src) { for (let j = 0; j < n0; j++) jn0[j] = srcNative(f, j); setPoseOf(d0, B0, n0, [sP[3 * f], sP[3 * f + 1], sP[3 * f + 2]], matQuat(sR.subarray(9 * f, 9 * f + 9)), jn0); mj.mj_kinematics(m0, d0); S.src = true; }
    return Math.min(SELF_SAFE, mj.mj_geomDistance(m0, d0, S.pairs[2 * i], S.pairs[2 * i + 1], SELF_SAFE, ft));
  };
  // which pairs get a row in frame f: decided on the source's joint angles put on the new body (the pose now in d1)
  const selfSelect = (f) => {
    const S = sc, gx = d1.geom_xpos, rb = m1.geom_rbound, cand = [];
    S.act = []; S.near = [];
    for (let i = 0; i < S.n; i++) {
      const g1 = S.pairs[2 * i], g2 = S.pairs[2 * i + 1];
      if (Math.hypot(gx[3 * g1] - gx[3 * g2], gx[3 * g1 + 1] - gx[3 * g2 + 1], gx[3 * g1 + 2] - gx[3 * g2 + 2]) - rb[g1] - rb[g2] < SELF_FAR) cand.push(i); else if (S.held[i] === 3) cand.push(-1 - i); else S.held[i] = 0;
    }
    S.f = f; S.src = false;
    if (!cand.length) return;
    let deepest = 0;
    for (const c of cand) {
      const i = c < 0 ? -1 - c : c, g1 = S.pairs[2 * i], g2 = S.pairs[2 * i + 1], b2 = m1.geom_bodyid[g2], kp = c < 0 ? null : gdist(m1, d1, g1, g2, SELF_FAR);
      if (!kp && S.held[i] !== 3) { S.held[i] = 0; continue; }
      const sideful = S.armOf[b2] < 0;   // two arms may pass each other in any order: no side kept between them
      const nb = sideful && S.held[i] ? [S.dir[3 * i], S.dir[3 * i + 1], S.dir[3 * i + 2]] : null;   // the direction of the last frame's push
      const thr = selfAsked(i), sp = kp ? sided(kp, nb ? turnOut(d1, b2, nb) : null, S.held[i] === 2) : [1, 0, 0, 1, 0];
      if (!kp) { S.act.push({ i, g1, g2, b1: m1.geom_bodyid[g1], b2, nb, sideful, on: false, thr, w: W_SELF, tgt: thr, need: thr - 1, other: false, now: null, l1: null, l2: null, nd: null, goal: 0 }); continue; }
      if (kp[0] - thr < deepest) deepest = kp[0] - thr;
      S.near.push(g1, g2, thr);
      if (sp[0] >= thr + SELF_BAND && S.held[i] !== 3) { S.held[i] = 0; continue; }
      const a = { i, g1, g2, b1: m1.geom_bodyid[g1], b2, nb, sideful, on: false, thr, w: W_SELF, tgt: thr, need: thr - sp[0], other: sp[4] === 1, now: null, l1: null, l2: null, nd: null, goal: 0 };
      if (sp[0] < thr) {   // the source's angles would put this pair too close: a row that holds it at the asked distance
        if (sp[4] && kp[0] > 0) { const y = Math.min(1, kp[0] / SELF_FAR); a.w *= 1 - y * y * (3 - 2 * y); }   // let go as the reference leaves on the far side
        S.held[i] = sp[4] ? 2 : 1; S.act.push(a);
      } else if (S.held[i] === 3) S.act.push(a);   // clear on the source's angles, but an arm that gave way to another pair came too close in an earlier frame: kept until the arm itself is SELF_CATCH clear
      else S.held[i] = 0;
    }
    if (deepest < -0.005) S.framesBefore++;
    if (deepest < S.before) S.before = deepest;
    if (S.act.length > 1) {   // one row per pair of links: the pair of shapes that lacks most
      const best = new Map();
      for (const a of S.act) { const key = a.b1 * 4096 + a.b2, o = best.get(key); if (!o || a.need > o.need) best.set(key, a); }
      if (best.size < S.act.length) { const keep = new Set(best.values()); for (const a of S.act) if (!keep.has(a)) S.held[a.i] = 0; S.act = S.act.filter((a) => keep.has(a)); }
    }
    if (S.act.length > SELF_ROWS) { S.act.sort((a, b) => b.w * Math.max(0, b.need) - a.w * Math.max(0, a.need)); for (let j = SELF_ROWS; j < S.act.length; j++) S.held[S.act[j].i] = 0; S.act.length = SELF_ROWS; }
    if (S.act.length) S.frames++;
  };
  // the rows for the pose now in d1 (the iterate): the two nearest points ride on their links, the row is their
  // separation along the push direction, and its goal is the separation now plus what the signed distance lacks
  const selfRows = () => {
    // a pair without a row that the iterate has brought too close gets one from now on (an arm that gives way to one
    // link can meet another, or the other arm, where the source's angles are clear)
    if (sc.act.length < SELF_ROWS && sc.act.some((a) => a.on || a.nd === null)) {
      const S = sc, gx = d1.geom_xpos, rb = m1.geom_rbound;
      for (let i = 0; i < S.n && S.act.length < SELF_ROWS; i++) {
        if (S.held[i]) continue;
        const g1 = S.pairs[2 * i], g2 = S.pairs[2 * i + 1];
        if (Math.hypot(gx[3 * g1] - gx[3 * g2], gx[3 * g1 + 1] - gx[3 * g2 + 1], gx[3 * g1 + 2] - gx[3 * g2 + 2]) - rb[g1] - rb[g2] >= 0) continue;
        const k = gdist(m1, d1, g1, g2, SELF_SAFE);
        if (!k) continue;
        const b1 = m1.geom_bodyid[g1], b2 = m1.geom_bodyid[g2];
        if (S.act.some((x) => x.b1 === b1 && x.b2 === b2)) continue;
        const thr = selfAsked(i);
        if (k[0] < thr - 0.002) { S.held[i] = 3; S.act.push({ i, g1, g2, b1, b2, nb: null, sideful: S.armOf[b2] < 0, on: false, thr, w: W_SELF, tgt: thr, need: 0, other: false, now: null, l1: null, l2: null, nd: null, goal: 0 }); }
      }
    }
    for (const a of sc.act) {
      const k = gdist(m1, d1, a.g1, a.g2, 3.0);
      if (!k) { a.nd = null; a.on = false; continue; }
      const s = sided(k, a.nb ? turnOut(d1, a.b2, a.nb) : null, a.other);
      if (a.sideful) a.now = s[4] ? a.nb : turnIn(d1, a.b2, [s[1], s[2], s[3]]);
      // the row pushes out with its full weight. Inside SELF_CATCH beyond the asked distance it pulls in, weakly
      // (W_SELF_HOLD): a row that switched off at the asked distance let the arm fall back in the next frame, and a
      // strong pull would glue the pair together. Farther out it is off: another pair's push is not fought.
      a.on = s[0] < a.tgt + SELF_CATCH; a.pull = s[0] > a.tgt; a.sNow = s[0];
      a.l1 = toLocal(d1, a.b1, k[1], k[2], k[3]); a.l2 = toLocal(d1, a.b2, k[4], k[5], k[6]); a.nd = [s[1], s[2], s[3]];
      a.goal = a.nd[0] * (k[4] - k[1]) + a.nd[1] * (k[5] - k[2]) + a.nd[2] * (k[6] - k[3]) + Math.max(-SELF_STEP, Math.min(SELF_STEP, a.tgt - s[0]));
    }
  };
  const selfGap = (a) => {
    const P = d1.xpos, p1 = turnOut(d1, a.b1, a.l1), p2 = turnOut(d1, a.b2, a.l2);
    return a.nd[0] * (P[3 * a.b2] + p2[0] - P[3 * a.b1] - p1[0]) + a.nd[1] * (P[3 * a.b2 + 1] + p2[1] - P[3 * a.b1 + 1] - p1[1]) + a.nd[2] * (P[3 * a.b2 + 2] + p2[2] - P[3 * a.b1 + 2] - p1[2]);
  };

  // axis through the two feet in the root's frame (u), and how far along it each foot stands from where the scaled
  // source would put it
  const st = (d, b, a, j) => d.xpos[3 * b + j] - d.xpos[3 * a + j];
  let ux = st(d0, feet0[0], pelvis0, 0) - st(d0, feet0[1], pelvis0, 0), uy = st(d0, feet0[0], pelvis0, 1) - st(d0, feet0[1], pelvis0, 1);
  { const un = Math.hypot(ux, uy) || 1; ux /= un; uy /= un; }
  const side = [0, 1].map((k) => (st(d1, feet[k], pelvis, 0) - lam * st(d0, feet0[k], pelvis0, 0)) * ux + (st(d1, feet[k], pelvis, 1) - lam * st(d0, feet0[k], pelvis0, 1)) * uy);
  // robot to robot: how this robot's foot frame is turned against the source's (both standing), and the standing
  // heights of the source's pelvis and of this robot's root
  const C = [null, null];
  if (cross) for (let k = 0; k < 2; k++) {
    C[k] = new Float64Array(9);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) { let t = 0; for (let e = 0; e < 3; e++) t += d0.xmat[9 * feet0[k] + 3 * e + i] * d1.xmat[9 * feet[k] + 3 * e + j]; C[k][3 * i + j] = t; }
  }
  const hPel0 = st(d0, pelvis0, feet0[0], 2) + a0, hRoot1 = st(d1, root, feet[0], 2) + a1;
  // the far end of each hand, in the hand link's frame: the collision shape of the hand link (or of a link below
  // it) that reaches farthest from the link's origin, centre plus bounding radius. With long forearms the hand's
  // end is what meets the floor, not the wrist link's origin.
  const tip = [null, null];
  try {
    for (let k = 0; k < 2; k++) {
      const h = hands[k]; let best = 0.02, bx = 0, by = 0, bz = 0;
      for (let g = 0; g < m1.ngeom; g++) {
        let b = m1.geom_bodyid[g], inHand = false;
        for (let c = 0; b > 0 && c < 64; b = m1.body_parentid[b], c++) if (b === h) { inHand = true; break; }
        if (!inHand || (m1.geom_contype[g] === 0 && m1.geom_conaffinity[g] === 0)) continue;
        const vx = d1.geom_xpos[3 * g] - d1.xpos[3 * h], vy = d1.geom_xpos[3 * g + 1] - d1.xpos[3 * h + 1], vz = d1.geom_xpos[3 * g + 2] - d1.xpos[3 * h + 2];
        const dist = Math.hypot(vx, vy, vz), reach = dist + m1.geom_rbound[g];
        if (dist > 1e-6 && reach > best) { best = reach; bx = vx * reach / dist; by = vy * reach / dist; bz = vz * reach / dist; }
      }
      const xm = d1.xmat, o = 9 * h;
      if (best > 0.02) tip[k] = [xm[o] * bx + xm[o + 3] * by + xm[o + 6] * bz, xm[o + 1] * bx + xm[o + 4] * by + xm[o + 7] * bz, xm[o + 2] * bx + xm[o + 5] * by + xm[o + 8] * bz];
    }
  } catch (e) { /* no hand ends: the wrist rule alone */ }
  const tipZ = (k) => { const h = hands[k], xm = d1.xmat, t = tip[k]; return d1.xpos[3 * h + 2] + xm[9 * h + 6] * t[0] + xm[9 * h + 7] * t[1] + xm[9 * h + 8] * t[2]; };

  // the real robot's feet and hands, frame by frame
  const FP = new Float64Array(nF * 6), FR = new Float64Array(nF * 18), HP = new Float64Array(nF * 6);
  const AP = cross ? new Float64Array(nF * 3) : sP, AR = cross ? new Float64Array(nF * 9) : sR;   // the source pelvis: place and attitude
  for (let f = 0; f < nF; f++) {
    for (let i = 0; i < n0; i++) jn0[i] = srcNative(f, i);
    setPoseOf(d0, B0, n0, [sP[3 * f], sP[3 * f + 1], sP[3 * f + 2]], matQuat(sR.subarray(9 * f, 9 * f + 9)), jn0);
    mj.mj_kinematics(m0, d0);
    const xp = d0.xpos, xm = d0.xmat;
    for (let k = 0; k < 2; k++) {
      for (let j = 0; j < 3; j++) { FP[6 * f + 3 * k + j] = xp[3 * feet0[k] + j]; HP[6 * f + 3 * k + j] = xp[3 * hands0[k] + j]; }
      if (!cross) for (let j = 0; j < 9; j++) FR[18 * f + 9 * k + j] = xm[9 * feet0[k] + j];
      else for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) { let t = 0; for (let e = 0; e < 3; e++) t += xm[9 * feet0[k] + 3 * i + e] * C[k][3 * e + j]; FR[18 * f + 9 * k + 3 * i + j] = t; }
    }
    if (cross) { for (let j = 0; j < 3; j++) AP[3 * f + j] = xp[3 * pelvis0 + j]; for (let j = 0; j < 9; j++) AR[9 * f + j] = xm[9 * pelvis0 + j]; }
  }
  // standing phases of each foot (low and slow in the source), and the sideways offset held constant over each
  const ox = AP[0], oy = AP[1], OFF = new Float64Array(nF * 4), stand = new Uint8Array(nF * 2);
  for (let k = 0; k < 2; k++) {
    for (let f = 0; f < nF; f++) {
      const g = Math.min(nF - 1, f + 1), h = Math.max(0, f - 1);
      const sp = Math.hypot(FP[6 * g + 3 * k] - FP[6 * h + 3 * k], FP[6 * g + 3 * k + 1] - FP[6 * h + 3 * k + 1]) * 50 / Math.max(1, g - h);
      stand[2 * f + k] = FP[6 * f + 3 * k + 2] - a0 < 0.03 && sp < 0.4 ? 1 : 0;
      const lx = AR[9 * f] * ux + AR[9 * f + 1] * uy, ly = AR[9 * f + 3] * ux + AR[9 * f + 4] * uy, ln = Math.hypot(lx, ly) || 1;   // the feet axis on the floor
      OFF[4 * f + 2 * k] = side[k] * lx / ln; OFF[4 * f + 2 * k + 1] = side[k] * ly / ln;
    }
    // constant over each standing phase (the mean direction, length |side|); between two phases blended from one
    // value to the next, before the first and after the last phase held: the foot target has no step where a
    // phase starts or ends
    const ph = [];
    for (let f = 0; f < nF;) {
      if (!stand[2 * f + k]) { f++; continue; }
      let g = f, sx = 0, sy = 0;
      while (g < nF && stand[2 * g + k]) { sx += OFF[4 * g + 2 * k]; sy += OFF[4 * g + 2 * k + 1]; g++; }
      const sn = Math.hypot(sx, sy), sc = sn > 1e-9 ? Math.abs(side[k]) / sn : 0;
      ph.push([f, g, sx * sc, sy * sc]);
      f = g;
    }
    for (let i = 0; i < ph.length; i++) {
      const [f0, g0, cx, cy] = ph[i], nx = ph[i + 1];
      for (let h = i === 0 ? 0 : f0; h < g0; h++) { OFF[4 * h + 2 * k] = cx; OFF[4 * h + 2 * k + 1] = cy; }
      for (let h = g0, end = nx ? nx[0] : nF; h < end; h++) {
        const t = nx ? (h - g0 + 1) / (end - g0 + 1) : 0, w = t * t * (3 - 2 * t);
        OFF[4 * h + 2 * k] = cx + w * ((nx ? nx[2] : cx) - cx); OFF[4 * h + 2 * k + 1] = cy + w * ((nx ? nx[3] : cy) - cy);
      }
    }
  }

  let offsetStep = 0;   // largest one-frame change of the sideways offset, metres
  for (let f = 1; f < nF; f++) for (let k = 0; k < 2; k++) offsetStep = Math.max(offsetStep, Math.hypot(OFF[4 * f + 2 * k] - OFF[4 * f - 4 + 2 * k], OFF[4 * f + 2 * k + 1] - OFF[4 * f - 3 + 2 * k]));
  const P = new Float32Array(nF * 3), Rm = new Float32Array(nF * 9), Q = cross ? new Float32Array(nF * J) : new Float32Array(c.q0), QN = new Float64Array(nF * n);
  const lo = B.jnt_lo, hi = B.jnt_hi;
  const M0 = 6 + 6 + 2 + 3 + 6 + 2, M = M0 + (sc ? SELF_ROWS : 0);   // rows: feet pos, feet rot, pelvis xy, pelvis rot, hands pos, height of the hands' far ends, arms off the body
  const res = new Float64Array(M), res1 = new Float64Array(M), wt = new Float64Array(M), Jm = new Float64Array(M * nv);
  const A = new Float64Array(nv * nv), bv = new Float64Array(nv), tgt = new Float64Array(M), Rt = new Float64Array(9);
  const pos = [0, 0, 0], off = new Float64Array(n);
  let quat = [1, 0, 0, 0], worst = 0, slide = 0, count = 0;
  const cur = new Float64Array(n), qref = new Float64Array(n), wq = new Float64Array(n);
  const legBodies = new Set();
  for (const b of feet) for (let x = b; x !== root && x > 0; x = G.bodies[x].parent) legBodies.add(x);   // the chain from a foot up to the root (waist joints too, where the root is not the pelvis)
  const isLeg = new Uint8Array(n);
  for (let i = 0; i < n; i++) { isLeg[i] = legBodies.has(m1.jnt_bodyid[L.nat[i]]) ? 1 : 0; wq[i] = isLeg[i] ? W_LEG : W_REST; }
  const IT = Math.max((L.ikIterations | 0) || 1, cross ? 2 : 1), IT0 = cross ? 30 : 8;

  const evalRes = (out, f) => {              // target minus current, for the pose now in d1 (after mj_kinematics)
    const xp = d1.xpos, xm = d1.xmat;
    for (let k = 0; k < 2; k++) {
      for (let j = 0; j < 3; j++) { out[3 * k + j] = tgt[3 * k + j] - xp[3 * feet[k] + j]; out[17 + 3 * k + j] = tgt[17 + 3 * k + j] - xp[3 * hands[k] + j]; }
      rotErr(xm, 9 * feet[k], FR, 18 * f + 9 * k, out, 6 + 3 * k);
    }
    out[12] = tgt[12] - xp[3 * pelvis]; out[13] = tgt[13] - xp[3 * pelvis + 1];
    for (let k = 0; k < 2; k++) out[23 + k] = tip[k] ? HAND_MIN - tipZ(k) : 0;
    rotErr(xm, 9 * pelvis, Rt, 0, out, 14);
    if (sc) for (let j = 0; j < SELF_ROWS; j++) { const a = sc.act[j]; out[M0 + j] = a && a.on ? a.goal - selfGap(a) : 0; }
  };

  for (let f = 0; f < nF; f++) {
    for (let i = 0; i < n; i++) { qref[i] = nativeOf(sQ, f, i); cur[i] = Math.min(hi[i], Math.max(lo[i], qref[i] + off[i])); }
    for (let j = 0; j < 9; j++) Rt[j] = AR[9 * f + j];
    const px = ox + lam * (AP[3 * f] - ox), py = oy + lam * (AP[3 * f + 1] - oy);
    const zf = (g) => (cross ? hRoot1 + lam * (AP[3 * g + 2] - hPel0) : c.p[3 * g + 2]);   // start value of the root height
    if (f === 0) { pos[0] = px; pos[1] = py; pos[2] = zf(0); }
    else { pos[0] += px - (ox + lam * (AP[3 * f - 3] - ox)); pos[1] += py - (oy + lam * (AP[3 * f - 2] - oy)); pos[2] += zf(f) - zf(f - 1); }
    if (f === 0 || !cross) quat = matQuat(Rt);   // robot to robot: the root's attitude continues from the last frame (it is not the pelvis's on every robot)
    for (let k = 0; k < 2; k++) {
      tgt[3 * k] = ox + lam * (FP[6 * f + 3 * k] - ox) + OFF[4 * f + 2 * k];
      tgt[3 * k + 1] = oy + lam * (FP[6 * f + 3 * k + 1] - oy) + OFF[4 * f + 2 * k + 1];
      tgt[3 * k + 2] = a1 + lam * (FP[6 * f + 3 * k + 2] - a0);
      for (let j = 0; j < 3; j++) { wt[3 * k + j] = W_FOOT; wt[6 + 3 * k + j] = W_FOOT_ROT; }
    }
    tgt[12] = px; tgt[13] = py; wt[12] = wt[13] = W_PELVIS_XY; wt[14] = wt[15] = wt[16] = W_PELVIS_ROT;
    // Which hand has to be held off the floor is decided once per frame, on the source's joint angles put on the new
    // body at the root pose expected for this frame, not on the iterate: a rule that looked at the iterate switched
    // itself off as soon as it had lifted the hand, and the hand fell back in the next iteration.
    for (let i = 0; i < n; i++) jn[i] = Math.min(hi[i], Math.max(lo[i], qref[i]));
    setPose(d1, pos, quat, jn); mj.mj_kinematics(m1, d1);
    const lowWrist = [d1.xpos[3 * hands[0] + 2] < HAND_MIN, d1.xpos[3 * hands[1] + 2] < HAND_MIN];
    const lowEnd = [!!tip[0] && tipZ(0) < HAND_MIN, !!tip[1] && tipZ(1) < HAND_MIN], floorShare = [0, 0];
    if (sc) selfSelect(f);
    for (let it = 0, nIt = f === 0 ? IT0 : (sc && sc.act.length ? Math.max(IT, 2) : IT); it < nIt; it++) {
      setPose(d1, pos, quat, cur); mj.mj_kinematics(m1, d1);
      // hands: a hand that rests on the floor in the source keeps that height (weight by how low it is there);
      // otherwise no target unless it would go below HAND_MIN
      for (let k = 0; k < 2; k++) {
        const z0 = HP[6 * f + 3 * k + 2], g = Math.min(1, Math.max(0, (HAND_OFF - z0) / (HAND_OFF - HAND_ON)));
        const w = g * g * (3 - 2 * g);
        tgt[17 + 3 * k] = ox + lam * (HP[6 * f + 3 * k] - ox); tgt[17 + 3 * k + 1] = oy + lam * (HP[6 * f + 3 * k + 1] - oy);
        // two rules share the wrist's height row and fade into each other with w, so no height is left without one:
        // "rests on the floor" (weight w, at the source's height) and "stays off the floor" (weight 1 - w, at HAND_MIN)
        tgt[17 + 3 * k + 2] = lowWrist[k] ? w * Math.max(HAND_MIN, z0) + (1 - w) * HAND_MIN : Math.max(HAND_MIN, z0);
        wt[17 + 3 * k] = wt[17 + 3 * k + 1] = 0.3 * w * W_HAND;
        wt[17 + 3 * k + 2] = w * W_HAND + (lowWrist[k] ? (1 - w) * W_FLOOR : 0);
        wt[23 + k] = lowEnd[k] ? (1 - w) * W_FLOOR : 0;   // the hand's far end stays off the floor too, unless the hand rests on it in the source
        floorShare[k] = lowWrist[k] ? 1 - w : 0;
      }
      if (sc) { if (sc.act.length) selfRows(); for (let j = 0; j < SELF_ROWS; j++) { const a = sc.act[j]; wt[M0 + j] = a && a.on ? (a.pull ? Math.min(a.w, W_SELF_HOLD) : a.w) : 0; } }
      evalRes(res, f);
      // Jacobian: root translation and rotation in closed form, joints by finite differences
      Jm.fill(0);
      const xp = d1.xpos, rx = xp[3 * root], ry = xp[3 * root + 1], rz = xp[3 * root + 2];
      const pts = [[0, feet[0]], [3, feet[1]], [17, hands[0]], [20, hands[1]]];
      for (const [row, b] of pts) {
        const dx = xp[3 * b] - rx, dy = xp[3 * b + 1] - ry, dz = xp[3 * b + 2] - rz;
        for (let j = 0; j < 3; j++) Jm[(row + j) * nv + j] = 1;
        // d(point)/d(rotation vector w) = w x d  ->  columns 3..5
        Jm[row * nv + 4] = dz; Jm[row * nv + 5] = -dy;
        Jm[(row + 1) * nv + 3] = -dz; Jm[(row + 1) * nv + 5] = dx;
        Jm[(row + 2) * nv + 3] = dy; Jm[(row + 2) * nv + 4] = -dx;
      }
      Jm[12 * nv] = 1; Jm[13 * nv + 1] = 1;
      for (let k = 0; k < 2; k++) if (wt[23 + k]) {
        const h = hands[k], xm = d1.xmat, t = tip[k], o = (23 + k) * nv;
        const dx = xp[3 * h] + xm[9 * h] * t[0] + xm[9 * h + 1] * t[1] + xm[9 * h + 2] * t[2] - rx, dy = xp[3 * h + 1] + xm[9 * h + 3] * t[0] + xm[9 * h + 4] * t[1] + xm[9 * h + 5] * t[2] - ry;
        Jm[o + 2] = 1; Jm[o + 3] = dy; Jm[o + 4] = -dx;
      }
      if (pelvis !== root) {   // the pelvis's place also moves when the root turns
        const dx = xp[3 * pelvis] - rx, dy = xp[3 * pelvis + 1] - ry, dz = xp[3 * pelvis + 2] - rz;
        Jm[12 * nv + 4] = dz; Jm[12 * nv + 5] = -dy; Jm[13 * nv + 3] = -dz; Jm[13 * nv + 5] = dx;
      }
      for (const row of [6, 9, 14]) for (let j = 0; j < 3; j++) Jm[(row + j) * nv + 3 + j] = 1;
      // a joint outside the legs moves no foot: its column is needed only while a hand has a target
      const qp = d1.qpos, armsToo = wt[17] > 0 || wt[19] > 0 || wt[20] > 0 || wt[22] > 0 || wt[23] > 0 || wt[24] > 0 || (!!sc && sc.act.length > 0);
      for (let i = 0; i < n; i++) {
        if (!isLeg[i] && !armsToo) continue;
        const adr = B.qadr[i], keep = qp[adr];
        qp[adr] = keep + EPS; mj.mj_kinematics(m1, d1); evalRes(res1, f); qp[adr] = keep;
        for (let rI = 0; rI < M0; rI++) Jm[rI * nv + 6 + i] = (res[rI] - res1[rI]) / EPS;
        if (sc && sc.armJ[i]) for (let rI = M0; rI < M; rI++) Jm[rI * nv + 6 + i] = (res[rI] - res1[rI]) / EPS;   // the arm's own joints only
      }
      // "stays off the floor" is answered by the waist and the arms only: with the root and the legs in these rows the
      // cheapest answer was to lift the whole body (a kneel became a half-stand, standing feet hovered 1 to 2 cm)
      for (let k = 0; k < 2; k++) {
        const keepW = 1 - floorShare[k];
        for (const [row, f0] of [[17 + 3 * k + 2, keepW], [23 + k, 0]]) {
          if (f0 === 1) continue;
          for (let a = 0; a < 6; a++) Jm[row * nv + a] *= f0;
          for (let i = 0; i < n; i++) if (isLeg[i]) Jm[row * nv + 6 + i] *= f0;
        }
      }
      A.fill(0); bv.fill(0);
      for (let rI = 0; rI < M; rI++) {
        const w2 = wt[rI] * wt[rI];
        if (!w2) continue;
        const o = rI * nv, e = res[rI];
        for (let a = 0; a < nv; a++) {
          const ja = Jm[o + a];
          if (!ja) continue;
          bv[a] += w2 * ja * e;
          for (let b2 = 0; b2 <= a; b2++) A[a * nv + b2] += w2 * ja * Jm[o + b2];
        }
      }
      for (let i = 0; i < n; i++) { const w2 = wq[i] * wq[i]; A[(6 + i) * nv + 6 + i] += w2; bv[6 + i] += w2 * (qref[i] - cur[i]); }
      // an arm that has left the source's angles for these rows changes its offset slowly: without this term a
      // released arm was back on the source's angles in one frame (a jump of up to 0.5 rad). Not while that arm's
      // hand has a floor rule, which needs the fast answer.
      if (sc) for (let i = 0; i < n; i++) { const k = sc.armJ[i] - 1; if (k >= 0 && !(wt[17 + 3 * k] > 0 || wt[19 + 3 * k] > 0 || wt[23 + k] > 0)) A[(6 + i) * nv + 6 + i] += W_SELF_SLOW * W_SELF_SLOW; }
      for (let a = 0; a < nv; a++) { A[a * nv + a] += MU; for (let b2 = 0; b2 < a; b2++) A[b2 * nv + a] = A[a * nv + b2]; }
      cholSolve(A, bv, nv);
      for (let j = 0; j < 3; j++) pos[j] += Math.max(-0.2, Math.min(0.2, bv[j]));
      quat = quatMul(rotVecQuat([bv[3], bv[4], bv[5]]), quat);
      const qn = Math.hypot(quat[0], quat[1], quat[2], quat[3]); quat = quat.map((x) => x / qn);
      for (let i = 0; i < n; i++) cur[i] = Math.min(hi[i], Math.max(lo[i], cur[i] + Math.max(-0.5, Math.min(0.5, bv[6 + i]))));
    }
    setPose(d1, pos, quat, cur); mj.mj_kinematics(m1, d1); evalRes(res, f);
    if (sc && sc.near.length && L.selfMeasure) {   // what is left of the overlap in the pose that is kept, and how fast the arms left the source's angles
      let deep = 0;
      for (let j = 0; j < sc.near.length; j += 3) { const k = gdist(m1, d1, sc.near[j], sc.near[j + 1], SELF_FAR); if (k && k[0] - sc.near[j + 2] < deep) deep = k[0] - sc.near[j + 2]; }
      if (deep < -0.005) sc.framesAfter++;
      if (deep < sc.after) sc.after = deep;
    }
    if (sc) for (const a of sc.act) if (sc.held[a.i] === 3 && !a.on) sc.held[a.i] = 0;
    if (sc) for (const a of sc.act) if (a.now) { sc.dir[3 * a.i] = a.now[0]; sc.dir[3 * a.i + 1] = a.now[1]; sc.dir[3 * a.i + 2] = a.now[2]; }
    if (sc && f) for (let i = 0; i < n; i++) if (sc.armJ[i]) sc.rate = Math.max(sc.rate, Math.abs(cur[i] - qref[i] - off[i]));
    const xm = d1.xmat;
    for (let j = 0; j < 3; j++) P[3 * f + j] = pos[j];
    for (let j = 0; j < 9; j++) Rm[9 * f + j] = xm[9 * root + j];
    for (let i = 0; i < n; i++) { QN[f * n + i] = cur[i]; off[i] = cur[i] - qref[i]; const s = slotOf[i]; if (s >= 0) Q[J * f + s] = (cur[i] - tr.offset[s]) * tr.sign[s]; }
    for (let k = 0; k < 2; k++) {
      const e = Math.hypot(res[3 * k], res[3 * k + 1], res[3 * k + 2]);
      worst = Math.max(worst, e);
      if (f && stand[2 * f + k] && stand[2 * f - 2 + k]) { slide += Math.hypot(c.ikFoot[3 * k] - d1.xpos[3 * feet[k]], c.ikFoot[3 * k + 1] - d1.xpos[3 * feet[k] + 1]); count++; }
    }
    c.ikFoot = [d1.xpos[3 * feet[0]], d1.xpos[3 * feet[0] + 1], 0, d1.xpos[3 * feet[1]], d1.xpos[3 * feet[1] + 1], 0];
  }

  // velocities by central differences at 50 Hz (as the library's), root angular velocity in the world frame
  const V = new Float32Array(nF * 3), Wm = new Float32Array(nF * 3), QD = new Float32Array(nF * J), e3 = [0, 0, 0];
  for (let f = 0; f < nF; f++) {
    const a = Math.max(0, f - 1), b = Math.min(nF - 1, f + 1), k = 50 / Math.max(1, b - a);
    for (let j = 0; j < 3; j++) V[3 * f + j] = (P[3 * b + j] - P[3 * a + j]) * k;
    for (let s = 0; s < J; s++) QD[J * f + s] = (Q[J * b + s] - Q[J * a + s]) * k;
    rotErr(Rm, 9 * a, Rm, 9 * b, e3, 0);
    for (let j = 0; j < 3; j++) Wm[3 * f + j] = e3[j] * k;
  }
  c.p = P; c.R = Rm; c.v = V; c.w = Wm; c.q = Q; c.qd = QD;
  const q0 = matQuat(Rm.subarray(0, 9)), R0 = Rm;
  c.qpos0 = [P[0], P[1], P[2], q0[0], q0[1], q0[2], q0[3]]; c.qvel0 = [V[0], V[1], V[2],
    R0[0] * Wm[0] + R0[3] * Wm[1] + R0[6] * Wm[2], R0[1] * Wm[0] + R0[4] * Wm[1] + R0[7] * Wm[2], R0[2] * Wm[0] + R0[5] * Wm[1] + R0[8] * Wm[2]];
  for (let i = 0; i < n; i++) { c.qpos0.push(QN[i]); c.qvel0.push((QN[Math.min(nF - 1, 1) * n + i] - QN[i]) * 50); }
  delete c.ikFoot;
  if (ft) { try { ft.delete(); } catch (e) { /* freed with the module */ } }
  const ms = (typeof performance !== "undefined" ? performance.now() : Date.now()) - t0;
  return { ms, frames: nF, lam, worstFootError: worst, standSlidePerFrame: count ? slide / count : 0, side, offsetStep, flatHeights, handEnds: tip, from: cross ? B0.body : null,
    // arms off the body: pairs watched and left out, frames with a row, the deepest shortfall against the asked distance (m, negative) and the
    // number of frames more than 5 mm short, on the source's angles (before) and in the kept pose (after), largest one-frame change of an arm joint's offset (rad)
    self: sc ? { pairs: sc.n, leftOut: sc.left, frames: sc.frames, before: sc.before, after: sc.after, framesBefore: sc.framesBefore, framesAfter: sc.framesAfter, offsetStep: sc.rate } : null };
}
