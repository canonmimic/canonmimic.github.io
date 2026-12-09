// retarget.js (chat demo, 2026-12-08): the reference motion for a body with changed proportions, computed in the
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
//   hands  only where needed: a hand that rests on the floor in the source keeps that height, and no hand goes
//          below HAND_MIN above the floor;
//   every joint is pulled to its angle in the source motion (this keeps the style and decides the pelvis height).
// Solved by damped least squares, started from the previous frame's solution (two iterations per frame, more on
// the first), Jacobian of the joint angles by finite differences of mj_kinematics, of the root in closed form.
// This is not the retargeting the training bodies got (that one starts from the human motion, on a GPU).

const W_FOOT = 1.0, W_FOOT_ROT = 0.2, W_PELVIS_XY = 0.3, W_PELVIS_ROT = 1.0, W_HAND = 1.0;
const W_LEG = 0.06, W_REST = 0.3, MU = 1e-5, EPS = 1e-4, HAND_MIN = 0.03, HAND_ON = 0.10, HAND_OFF = 0.22;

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
export function retargetClip(L, c) {
  const t0 = typeof performance !== "undefined" ? performance.now() : Date.now();
  const mj = L.mj, m0 = L.model0, m1 = L.model, B = L.body, G = L.G, q = L.q, tr = B.tr, n = L.n, J = tr.mask.length, nF = c.refFrames;
  if (!L.ikd0) L.ikd0 = new mj.MjData(m0);
  if (!L.ikd1 || L.ikd1Model !== m1) { if (L.ikd1) L.ikd1.delete(); L.ikd1 = new mj.MjData(m1); L.ikd1Model = m1; }
  const d0 = L.ikd0, d1 = L.ikd1, nv = 6 + n;
  const feet = [G.tracked[3], G.tracked[6]], hands = [G.tracked[10], G.tracked[13]], pelvis = G.root;   // 'pelvis' below: the root body, whose attitude and place the reference gives
  const r = G.ref.left_, lam = (r.len.thigh * q.len.thigh + r.len.shank * q.len.shank) / (r.len.thigh + r.len.shank);
  const a0 = r.foot.height, a1 = a0 * q.foot.z;
  const slotOf = new Int32Array(n).fill(-1);
  for (let s = 0; s < J; s++) if (tr.mask[s]) slotOf[tr.index[s]] = s;
  const nativeOf = (src, f, i) => { const s = slotOf[i]; return s < 0 ? B.q0n[i] : src[J * f + s] * tr.sign[s] + tr.offset[s]; };
  const setPose = (d, p, qt, jn) => {
    const qp = d.qpos;
    qp[0] = p[0]; qp[1] = p[1]; qp[2] = p[2]; qp[3] = qt[0]; qp[4] = qt[1]; qp[5] = qt[2]; qp[6] = qt[3];
    for (let i = 0; i < n; i++) qp[B.qadr[i]] = jn[i];
  };
  const jn = new Float64Array(n);

  // sideways offset of a foot under the new hips: stand pose of both bodies, root at the origin
  for (let i = 0; i < n; i++) jn[i] = B.q0n[i];
  setPose(d0, [0, 0, 1], [1, 0, 0, 0], jn); mj.mj_kinematics(m0, d0);
  setPose(d1, [0, 0, 1], [1, 0, 0, 0], jn); mj.mj_kinematics(m1, d1);
  // axis through the two feet in the root's frame (u), and how far along it each foot stands from where the scaled
  // source would put it
  const st = (d, b, j) => d.xpos[3 * b + j] - d.xpos[3 * pelvis + j];
  let ux = st(d0, feet[0], 0) - st(d0, feet[1], 0), uy = st(d0, feet[0], 1) - st(d0, feet[1], 1);
  { const un = Math.hypot(ux, uy) || 1; ux /= un; uy /= un; }
  const side = feet.map((b) => (st(d1, b, 0) - lam * st(d0, b, 0)) * ux + (st(d1, b, 1) - lam * st(d0, b, 1)) * uy);

  // the real robot's feet and hands, frame by frame
  const FP = new Float64Array(nF * 6), FR = new Float64Array(nF * 18), HP = new Float64Array(nF * 6);
  for (let f = 0; f < nF; f++) {
    for (let i = 0; i < n; i++) jn[i] = nativeOf(c.q0, f, i);
    setPose(d0, [c.p0[3 * f], c.p0[3 * f + 1], c.p0[3 * f + 2]], matQuat(c.R0.subarray(9 * f, 9 * f + 9)), jn);
    mj.mj_kinematics(m0, d0);
    const xp = d0.xpos, xm = d0.xmat;
    for (let k = 0; k < 2; k++) {
      for (let j = 0; j < 3; j++) { FP[6 * f + 3 * k + j] = xp[3 * feet[k] + j]; HP[6 * f + 3 * k + j] = xp[3 * hands[k] + j]; }
      for (let j = 0; j < 9; j++) FR[18 * f + 9 * k + j] = xm[9 * feet[k] + j];
    }
  }
  // standing phases of each foot (low and slow in the source), and the sideways offset held constant over each
  const ox = c.p0[0], oy = c.p0[1], OFF = new Float64Array(nF * 4), stand = new Uint8Array(nF * 2);
  for (let k = 0; k < 2; k++) {
    for (let f = 0; f < nF; f++) {
      const g = Math.min(nF - 1, f + 1), h = Math.max(0, f - 1);
      const sp = Math.hypot(FP[6 * g + 3 * k] - FP[6 * h + 3 * k], FP[6 * g + 3 * k + 1] - FP[6 * h + 3 * k + 1]) * 50 / Math.max(1, g - h);
      stand[2 * f + k] = FP[6 * f + 3 * k + 2] - a0 < 0.03 && sp < 0.4 ? 1 : 0;
      const lx = c.R0[9 * f] * ux + c.R0[9 * f + 1] * uy, ly = c.R0[9 * f + 3] * ux + c.R0[9 * f + 4] * uy, ln = Math.hypot(lx, ly) || 1;   // the feet axis on the floor
      OFF[4 * f + 2 * k] = side[k] * lx / ln; OFF[4 * f + 2 * k + 1] = side[k] * ly / ln;
    }
    for (let f = 0; f < nF;) {
      if (!stand[2 * f + k]) { f++; continue; }
      let g = f, sx = 0, sy = 0;
      while (g < nF && stand[2 * g + k]) { sx += OFF[4 * g + 2 * k]; sy += OFF[4 * g + 2 * k + 1]; g++; }
      for (let h = f; h < g; h++) { OFF[4 * h + 2 * k] = sx / (g - f); OFF[4 * h + 2 * k + 1] = sy / (g - f); }
      f = g;
    }
  }

  const P = new Float32Array(nF * 3), Rm = new Float32Array(nF * 9), Q = new Float32Array(c.q0), QN = new Float64Array(nF * n);
  const lo = B.jnt_lo, hi = B.jnt_hi;
  const M = 6 + 6 + 2 + 3 + 6;                                   // rows: feet pos, feet rot, pelvis xy, pelvis rot, hands pos
  const res = new Float64Array(M), res1 = new Float64Array(M), wt = new Float64Array(M), Jm = new Float64Array(M * nv);
  const A = new Float64Array(nv * nv), bv = new Float64Array(nv), tgt = new Float64Array(M), Rt = new Float64Array(9);
  const pos = [0, 0, 0], off = new Float64Array(n);
  let quat = [1, 0, 0, 0], worst = 0, slide = 0, count = 0;
  const cur = new Float64Array(n), qref = new Float64Array(n), wq = new Float64Array(n);
  const legBodies = new Set();
  for (const b of feet) for (let x = b; x !== pelvis && x > 0; x = G.bodies[x].parent) legBodies.add(x);
  const isLeg = new Uint8Array(n);
  for (let i = 0; i < n; i++) { isLeg[i] = legBodies.has(m1.jnt_bodyid[L.nat[i]]) ? 1 : 0; wq[i] = isLeg[i] ? W_LEG : W_REST; }
  const IT = (L.ikIterations | 0) || 1;

  const evalRes = (out, f) => {              // target minus current, for the pose now in d1 (after mj_kinematics)
    const xp = d1.xpos, xm = d1.xmat;
    for (let k = 0; k < 2; k++) {
      for (let j = 0; j < 3; j++) { out[3 * k + j] = tgt[3 * k + j] - xp[3 * feet[k] + j]; out[17 + 3 * k + j] = tgt[17 + 3 * k + j] - xp[3 * hands[k] + j]; }
      rotErr(xm, 9 * feet[k], FR, 18 * f + 9 * k, out, 6 + 3 * k);
    }
    out[12] = tgt[12] - xp[3 * pelvis]; out[13] = tgt[13] - xp[3 * pelvis + 1];
    rotErr(xm, 9 * pelvis, Rt, 0, out, 14);
  };

  for (let f = 0; f < nF; f++) {
    for (let i = 0; i < n; i++) { qref[i] = nativeOf(c.q0, f, i); cur[i] = Math.min(hi[i], Math.max(lo[i], qref[i] + off[i])); }
    for (let j = 0; j < 9; j++) Rt[j] = c.R0[9 * f + j];
    const px = ox + lam * (c.p0[3 * f] - ox), py = oy + lam * (c.p0[3 * f + 1] - oy);
    if (f === 0) { pos[0] = px; pos[1] = py; pos[2] = c.p[3 * f + 2]; }
    else { pos[0] += px - (ox + lam * (c.p0[3 * f - 3] - ox)); pos[1] += py - (oy + lam * (c.p0[3 * f - 2] - oy)); pos[2] += c.p[3 * f + 2] - c.p[3 * f - 1]; }
    quat = matQuat(Rt);
    for (let k = 0; k < 2; k++) {
      tgt[3 * k] = ox + lam * (FP[6 * f + 3 * k] - ox) + OFF[4 * f + 2 * k];
      tgt[3 * k + 1] = oy + lam * (FP[6 * f + 3 * k + 1] - oy) + OFF[4 * f + 2 * k + 1];
      tgt[3 * k + 2] = a1 + lam * (FP[6 * f + 3 * k + 2] - a0);
      for (let j = 0; j < 3; j++) { wt[3 * k + j] = W_FOOT; wt[6 + 3 * k + j] = W_FOOT_ROT; }
    }
    tgt[12] = px; tgt[13] = py; wt[12] = wt[13] = W_PELVIS_XY; wt[14] = wt[15] = wt[16] = W_PELVIS_ROT;
    for (let it = 0, nIt = f === 0 ? 8 : IT; it < nIt; it++) {
      setPose(d1, pos, quat, cur); mj.mj_kinematics(m1, d1);
      // hands: a hand that rests on the floor in the source keeps that height (weight by how low it is there);
      // otherwise no target unless it would go below HAND_MIN
      for (let k = 0; k < 2; k++) {
        const z0 = HP[6 * f + 3 * k + 2], g = Math.min(1, Math.max(0, (HAND_OFF - z0) / (HAND_OFF - HAND_ON))), zc = d1.xpos[3 * hands[k] + 2];
        const w = g * g * (3 - 2 * g);
        tgt[17 + 3 * k] = ox + lam * (HP[6 * f + 3 * k] - ox); tgt[17 + 3 * k + 1] = oy + lam * (HP[6 * f + 3 * k + 1] - oy);
        tgt[17 + 3 * k + 2] = Math.max(HAND_MIN, z0);
        wt[17 + 3 * k] = wt[17 + 3 * k + 1] = 0.3 * w * W_HAND;
        wt[17 + 3 * k + 2] = Math.max(w, zc < HAND_MIN ? 1 : 0) * W_HAND;
        if (w === 0 && zc < HAND_MIN) tgt[17 + 3 * k + 2] = HAND_MIN;
      }
      evalRes(res, f);
      // Jacobian: root translation and rotation in closed form, joints by finite differences
      Jm.fill(0);
      const xp = d1.xpos, rx = xp[3 * pelvis], ry = xp[3 * pelvis + 1], rz = xp[3 * pelvis + 2];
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
      for (const row of [6, 9, 14]) for (let j = 0; j < 3; j++) Jm[(row + j) * nv + 3 + j] = 1;
      // a joint outside the legs moves no foot: its column is needed only while a hand has a target
      const qp = d1.qpos, armsToo = wt[17] > 0 || wt[19] > 0 || wt[20] > 0 || wt[22] > 0;
      for (let i = 0; i < n; i++) {
        if (!isLeg[i] && !armsToo) continue;
        const adr = B.qadr[i], keep = qp[adr];
        qp[adr] = keep + EPS; mj.mj_kinematics(m1, d1); evalRes(res1, f); qp[adr] = keep;
        for (let rI = 0; rI < M; rI++) Jm[rI * nv + 6 + i] = (res[rI] - res1[rI]) / EPS;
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
      for (let a = 0; a < nv; a++) { A[a * nv + a] += MU; for (let b2 = 0; b2 < a; b2++) A[b2 * nv + a] = A[a * nv + b2]; }
      cholSolve(A, bv, nv);
      for (let j = 0; j < 3; j++) pos[j] += Math.max(-0.2, Math.min(0.2, bv[j]));
      quat = quatMul(rotVecQuat([bv[3], bv[4], bv[5]]), quat);
      const qn = Math.hypot(quat[0], quat[1], quat[2], quat[3]); quat = quat.map((x) => x / qn);
      for (let i = 0; i < n; i++) cur[i] = Math.min(hi[i], Math.max(lo[i], cur[i] + Math.max(-0.5, Math.min(0.5, bv[6 + i]))));
    }
    setPose(d1, pos, quat, cur); mj.mj_kinematics(m1, d1); evalRes(res, f);
    const xm = d1.xmat;
    for (let j = 0; j < 3; j++) P[3 * f + j] = pos[j];
    for (let j = 0; j < 9; j++) Rm[9 * f + j] = xm[9 * pelvis + j];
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
  const ms = (typeof performance !== "undefined" ? performance.now() : Date.now()) - t0;
  return { ms, frames: nF, lam, worstFootError: worst, standSlidePerFrame: count ? slide / count : 0, side };
}
