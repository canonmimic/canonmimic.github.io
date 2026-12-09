// body.js: rebuild a robot with changed proportions in the browser, and recompute everything the policy is told
// about the body. No drawing, no page access: the same module runs in Node for the checks.
//   bodyValues()   the body generator's rule for one body (scripts/supertree_v15/convert_v15.py build_spec):
//                  one linear map per body, applied to body positions, inertials, joint anchors and collision shapes
//   fill()         the numbers into the MJCF template
//   bodyDesc()     the policy's 27 numbers per joint, computed from the compiled model at the canonical zero pose
//                  (scripts/newtable_v1/ifc_desc_patch_v1.py body_desc)
//   kinTables()    the kinematic tables the policy's inputs are computed with (src/motion_lab/pmx/fk.py tracked_paths)
//   hipOffset()    the pelvis-frame origin (scripts/newtable_v1/ifc_obs_patch_v2d.py _hip_offset)
//   fkRole()       forward kinematics of one tracked link on those tables
// Declared differences from the generator: feet and hands keep the robot's own shapes (the generator swaps in a donor
// robot's); joint axes, joint ranges and structure stay the robot's own; ratios are taken against the real robot.

const I3 = [1, 0, 0, 0, 1, 0, 0, 0, 1];
export function mm(A, B) {
  const C = new Array(9);
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) C[3 * i + j] = A[3 * i] * B[j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j];
  return C;
}
export function mv(A, v) { return [A[0] * v[0] + A[1] * v[1] + A[2] * v[2], A[3] * v[0] + A[4] * v[1] + A[5] * v[2], A[6] * v[0] + A[7] * v[1] + A[8] * v[2]]; }
export function tr(A) { return [A[0], A[3], A[6], A[1], A[4], A[7], A[2], A[5], A[8]]; }
export function quatMat(q) {
  const w = q[0], x = q[1], y = q[2], z = q[3];
  return [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
    2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
}
export function matQuat(R) {
  const m00 = R[0], m01 = R[1], m02 = R[2], m10 = R[3], m11 = R[4], m12 = R[5], m20 = R[6], m21 = R[7], m22 = R[8], t = m00 + m11 + m22;
  let w, x, y, z;
  if (t > 0) { const s = Math.sqrt(t + 1) * 2; w = s / 4; x = (m21 - m12) / s; y = (m02 - m20) / s; z = (m10 - m01) / s; }
  else if (m00 > m11 && m00 > m22) { const s = Math.sqrt(1 + m00 - m11 - m22) * 2; w = (m21 - m12) / s; x = s / 4; y = (m01 + m10) / s; z = (m02 + m20) / s; }
  else if (m11 > m22) { const s = Math.sqrt(1 + m11 - m00 - m22) * 2; w = (m02 - m20) / s; x = (m01 + m10) / s; y = s / 4; z = (m12 + m21) / s; }
  else { const s = Math.sqrt(1 + m22 - m00 - m11) * 2; w = (m10 - m01) / s; x = (m02 + m20) / s; y = (m12 + m21) / s; z = s / 4; }
  return [w, x, y, z];
}
function axisMat(a, ang) {
  const c = Math.cos(ang), s = Math.sin(ang), t = 1 - c, x = a[0], y = a[1], z = a[2];
  return [t * x * x + c, t * x * y - s * z, t * x * z + s * y, t * x * y + s * z, t * y * y + c, t * y * z - s * x, t * x * z - s * y, t * y * z + s * x, t * z * z + c];
}
function mulPose(p1, q1, p2, q2) {   // mju_mulPose: pose 1 after pose 2 expressed in 1
  const R1 = quatMat(q1), r = mv(R1, p2);
  const [a, b, c, d] = q1, [e, f, g, h] = q2;
  return [[p1[0] + r[0], p1[1] + r[1], p1[2] + r[2]],
    [a * e - b * f - c * g - d * h, a * f + b * e + c * h - d * g, a * g - b * h + c * e + d * f, a * h + b * g - c * f + d * e]];
}
const norm = (v) => Math.hypot(v[0], v[1], v[2]);
const col = (R, i) => [R[i], R[3 + i], R[6 + i]];

// symmetric 3x3 eigen-decomposition (Jacobi): returns values w and vectors as the columns of V (row-major 9)
function eigSym(A) {
  const a = A.slice(), V = I3.slice();
  for (let sweep = 0; sweep < 60; sweep++) {
    const off = Math.abs(a[1]) + Math.abs(a[2]) + Math.abs(a[5]);
    if (off < 1e-22) break;
    for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) {
      const apq = a[3 * p + q];
      if (Math.abs(apq) < 1e-300) continue;
      const th = (a[3 * q + q] - a[3 * p + p]) / (2 * apq), t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1));
      const c = 1 / Math.sqrt(t * t + 1), s = t * c;
      for (let k = 0; k < 3; k++) { const kp = a[3 * k + p], kq = a[3 * k + q]; a[3 * k + p] = c * kp - s * kq; a[3 * k + q] = s * kp + c * kq; }
      for (let k = 0; k < 3; k++) { const pk = a[3 * p + k], qk = a[3 * q + k]; a[3 * p + k] = c * pk - s * qk; a[3 * q + k] = s * pk + c * qk; }
      for (let k = 0; k < 3; k++) { const kp = V[3 * k + p], kq = V[3 * k + q]; V[3 * k + p] = c * kp - s * kq; V[3 * k + q] = s * kp + c * kq; }
    }
  }
  return { w: [a[0], a[4], a[8]], V };
}

// q: ratios to the real robot. { len: {thigh, shank, upper_arm, forearm_hand}, thick: {same}, foot: {x, y, z},
//      torso, hip_w, shoulder_w, mass: {torso, thigh, shank, foot, upper_arm, forearm_hand} }
export function identityRatios() {
  const one = () => ({ thigh: 1, shank: 1, upper_arm: 1, forearm_hand: 1 });
  return { len: one(), thick: one(), foot: { x: 1, y: 1, z: 1 }, torso: 1, hip_w: 1, shoulder_w: 1,
    mass: { torso: 1, thigh: 1, shank: 1, foot: 1, upper_arm: 1, forearm_hand: 1 } };
}
export function sameGeometry(q) {
  const e = (x) => Math.abs(x - 1) < 1e-12;
  return ["thigh", "shank", "upper_arm", "forearm_hand"].every((k) => e(q.len[k]) && e(q.thick[k])) && e(q.foot.x) && e(q.foot.y) && e(q.foot.z) &&
    e(q.torso) && e(q.hip_w) && e(q.shoulder_w);
}

export function bodyMaps(G, q) {
  return G.bodies.map((b) => {
    if (!b.robot) return I3;
    if (b.group === "torso") return [1, 0, 0, 0, 1, 0, 0, 0, q.torso];
    if (b.group === "foot") return [q.foot.x, 0, 0, 0, q.foot.y, 0, 0, 0, q.foot.z];
    const u = G.axes[b.side][b.group], lam = q.len[b.group], tau = G.ref[b.side].thick[b.group] ? q.thick[b.group] : 1, S = new Array(9);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) S[3 * i + j] = lam * u[i] * u[j] + tau * ((i === j ? 1 : 0) - u[i] * u[j]);
    return S;
  });
}

export function bodyValues(G, q) {
  const B = G.bodies, base = G.base, T = G.geom_types, V = {}, S = bodyMaps(G, q);
  const local = (b, v) => mv(tr(B[b].R), mv(S[b], mv(B[b].R, v)));   // R_b^T S_b R_b v
  for (const b of B) {
    if (!(`b${b.id}.pos` in base)) continue;
    const p = b.parent;
    if (!b.robot || p === 0 || !B[p].robot) { V[`b${b.id}.pos`] = base[`b${b.id}.pos`]; }
    else {
      const dw = mv(B[p].R, base[`b${b.id}.pos`]), dn = mv(S[p], dw);
      if (G.first_hip.includes(b.id)) dn[1] = q.hip_w * dw[1];
      else if (G.first_sh.includes(b.id)) dn[1] = q.shoulder_w * dw[1];
      V[`b${b.id}.pos`] = mv(tr(B[p].R), dn);
    }
    if (!b.robot) { for (const k of ["ipos", "iquat", "mass", "inertia"]) V[`b${b.id}.${k}`] = base[`b${b.id}.${k}`]; continue; }
    // inertial: mass by the group ratio, distribution deformed with the geometry
    const mass = base[`b${b.id}.mass`][0], I = base[`b${b.id}.inertia`], fac = q.mass[b.group], Sb = S[b.id];
    const Ri = mm(b.R, quatMat(base[`b${b.id}.iquat`]));
    const Iw = mm(mm(Ri, [I[0], 0, 0, 0, I[1], 0, 0, 0, I[2]]), tr(Ri));
    let m2 = 0, Iw2 = Iw;
    if (mass > 0) {
      const h = (Iw[0] + Iw[4] + Iw[8]) / 2;
      const Sig = Iw.map((x, k) => ((k % 4 === 0 ? h : 0) - x) / mass);
      const Sig2 = mm(mm(Sb, Sig), tr(Sb)), t2 = Sig2[0] + Sig2[4] + Sig2[8];
      m2 = mass * fac;
      Iw2 = Sig2.map((x, k) => m2 * ((k % 4 === 0 ? t2 : 0) - x));
    }
    const Il = mm(mm(tr(b.R), Iw2), b.R);
    const sym = Il.map((x, k) => 0.5 * (x + Il[3 * (k % 3) + Math.floor(k / 3)]));
    const { w, V: E } = eigSym(sym);
    const det = E[0] * (E[4] * E[8] - E[5] * E[7]) - E[1] * (E[3] * E[8] - E[5] * E[6]) + E[2] * (E[3] * E[7] - E[4] * E[6]);
    if (det < 0) { E[0] = -E[0]; E[3] = -E[3]; E[6] = -E[6]; }
    V[`b${b.id}.mass`] = [m2];
    V[`b${b.id}.ipos`] = local(b.id, base[`b${b.id}.ipos`]);
    V[`b${b.id}.inertia`] = w.map((x) => Math.max(x, 0));
    V[`b${b.id}.iquat`] = matQuat(E);
  }
  for (const j of G.joints) V[`j${j.id}.pos`] = B[j.body].robot ? local(j.body, base[`j${j.id}.pos`]) : base[`j${j.id}.pos`];
  for (const g of G.geoms) {
    const b = B[g.body], Sb = S[g.body], R = g.R;
    if (g.type === T.mesh) {          // a colliding mesh (its convex hull's vertices): v' = R_g^T S_b R_g v
      const v = base[`g${g.id}.vertex`];
      if (!b.robot) { V[`g${g.id}.pos`] = base[`g${g.id}.pos`]; V[`g${g.id}.vertex`] = v; continue; }
      const A = mm(mm(tr(R), Sb), R), out = new Array(v.length);
      for (let k = 0; k < v.length; k += 3) {
        out[k] = A[0] * v[k] + A[1] * v[k + 1] + A[2] * v[k + 2]; out[k + 1] = A[3] * v[k] + A[4] * v[k + 1] + A[5] * v[k + 2]; out[k + 2] = A[6] * v[k] + A[7] * v[k + 1] + A[8] * v[k + 2];
      }
      V[`g${g.id}.pos`] = local(g.body, base[`g${g.id}.pos`]); V[`g${g.id}.vertex`] = out;
      continue;
    }
    const s = base[`g${g.id}.size`].slice();
    if (!b.robot) { V[`g${g.id}.pos`] = base[`g${g.id}.pos`]; V[`g${g.id}.size`] = s; continue; }   // the ground
    V[`g${g.id}.pos`] = local(g.body, base[`g${g.id}.pos`]);
    const round = g.type === T.capsule || g.type === T.cylinder;
    if (["thigh", "shank", "upper_arm", "forearm_hand"].includes(b.group)) {       // limb_size
      const u = G.axes[b.side][b.group], lam = q.len[b.group], tau = G.ref[b.side].thick[b.group] ? q.thick[b.group] : 1, z = col(R, 2);
      if (round && Math.abs(z[0] * u[0] + z[1] * u[1] + z[2] * u[2]) >= G.align_cos) {
        const r = s[0], h = s[1];
        s[0] = tau * r;
        s[1] = g.type === T.capsule ? Math.max(lam * (h + r) - tau * r, 1e-4) : lam * h;
      } else { s[0] *= tau; s[1] *= tau; s[2] *= tau; }
    } else if (g.type === T.sphere) {                                            // scaled_size
      const det = Sb[0] * (Sb[4] * Sb[8] - Sb[5] * Sb[7]) - Sb[1] * (Sb[3] * Sb[8] - Sb[5] * Sb[6]) + Sb[2] * (Sb[3] * Sb[7] - Sb[4] * Sb[6]);
      s[0] *= Math.cbrt(Math.abs(det));
    } else if (g.type === T.box || g.type === T.ellipsoid) {
      for (let i = 0; i < 3; i++) s[i] *= norm(mv(Sb, col(R, i)));
    } else if (round) {
      s[1] *= norm(mv(Sb, col(R, 2)));
      s[0] *= Math.sqrt(norm(mv(Sb, col(R, 0))) * norm(mv(Sb, col(R, 1))));
    } else throw new Error("collision shape type " + g.type + " cannot be stretched yet");
    V[`g${g.id}.size`] = s;
  }
  return V;
}

export function fill(template, values) {
  return template.replace(/@([^@"]+)@/g, (_, k) => {
    const v = values[k];
    if (!v) throw new Error("no value for " + k);
    return v.map((x) => (Number.isInteger(x) ? x.toFixed(1) : String(x))).join(" ");
  });
}

// ---- the policy's description from a compiled model ---------------------------------------------------------
// P: { nat: joint id per native joint, tr, q0n, root, pelvis, slotNames (29), baseDesc (Float32Array 29 x 27),
//      motors: per slot index {tau, kp, kd, damp, arm} (the values in the model), const }
export function bodyDesc(mj, model, data, P) {
  const S = 29, nb = model.nbody, par = model.body_parentid, qpos = data.qpos, trn = P.tr;
  qpos.set(model.qpos0);
  for (let j = 0; j < model.njnt; j++) {
    if (model.jnt_type[j] === 0) { const a = model.jnt_qposadr[j]; qpos.set([0, 0, 0, 1, 0, 0, 0], a); }
  }
  for (let i = 0; i < P.nat.length; i++) qpos[model.jnt_qposadr[P.nat[i]]] = P.q0n[i];
  const slots = [], nat = {};
  for (let s = 0; s < S; s++) if (trn.mask[s]) { slots.push(s); nat[s] = P.nat[trn.index[s]]; }
  for (const s of slots) qpos[model.jnt_qposadr[nat[s]]] = trn.offset[s];
  mj.mj_forward(model, data);
  const anc = (a, b) => { let k = b; for (;;) { if (k === a) return true; if (k === 0) return false; k = par[k]; } };   // a is b or above b
  const robot = []; for (let b = 0; b < nb; b++) robot.push(anc(P.root, b));
  const xanchor = data.xanchor, xaxis = data.xaxis, xipos = data.xipos, ximat = data.ximat, gx = data.geom_xpos;
  const mass = model.body_mass, inertia = model.body_inertia, jb = model.jnt_bodyid, gb = model.geom_bodyid, rb = model.geom_rbound, ng = model.ngeom;
  const centre = (side, key) => {
    const ids = slots.filter((s) => P.slotNames[s].startsWith(`${side}_${key}`)).map((s) => nat[s]);
    if (!ids.length) throw new Error(`no mapped ${side} ${key} joint`);
    const c = [0, 0, 0];
    for (const j of ids) for (let k = 0; k < 3; k++) c[k] += xanchor[3 * j + k] / ids.length;
    return c;
  };
  const hipL = centre("left", "hip_"), hipR = centre("right", "hip_"), ankL = centre("left", "ankle_"), ankR = centre("right", "ankle_");
  const o = [0.5 * (hipL[0] + hipR[0]), 0.5 * (hipL[1] + hipR[1]), 0.5 * (hipL[2] + hipR[2])];
  const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
  const L = 0.5 * (dist(hipL, ankL) + dist(hipR, ankR));
  let M = 0; for (let b = 0; b < nb; b++) if (robot[b]) M += mass[b];
  const C = P.const, out = Float32Array.from(P.baseDesc), MgL = M * C.G * L;
  for (const s of slots) {
    const j = nat[s], bj = jb[j], inv = anc(bj, P.pelvis), sg = trn.sign[s] * (inv ? -1 : 1);
    const p = [xanchor[3 * j], xanchor[3 * j + 1], xanchor[3 * j + 2]], a = [sg * xaxis[3 * j], sg * xaxis[3 * j + 1], sg * xaxis[3 * j + 2]];
    const far = []; for (let b = 0; b < nb; b++) if (robot[b] && (inv ? !anc(bj, b) : anc(bj, b))) far.push(b);
    let msum = 0, cx = 0, cy = 0, cz = 0, I = 0, reach = 0;
    for (const b of far) { msum += mass[b]; cx += mass[b] * xipos[3 * b]; cy += mass[b] * xipos[3 * b + 1]; cz += mass[b] * xipos[3 * b + 2]; }
    const den = Math.max(msum, 1e-9); cx /= den; cy /= den; cz /= den;
    const perp2 = (x, y, z) => { const t = x * a[0] + y * a[1] + z * a[2]; return (x - t * a[0]) ** 2 + (y - t * a[1]) ** 2 + (z - t * a[2]) ** 2; };
    const isFar = new Uint8Array(nb); for (const b of far) isFar[b] = 1;
    for (const b of far) {
      const R = ximat.subarray(9 * b, 9 * b + 9), ra = [R[0] * a[0] + R[3] * a[1] + R[6] * a[2], R[1] * a[0] + R[4] * a[1] + R[7] * a[2], R[2] * a[0] + R[5] * a[1] + R[8] * a[2]];
      I += inertia[3 * b] * ra[0] * ra[0] + inertia[3 * b + 1] * ra[1] * ra[1] + inertia[3 * b + 2] * ra[2] * ra[2] +
        mass[b] * perp2(xipos[3 * b] - p[0], xipos[3 * b + 1] - p[1], xipos[3 * b + 2] - p[2]);
    }
    for (let g = 0; g < ng; g++) if (isFar[gb[g]]) reach = Math.max(reach, Math.hypot(gx[3 * g] - p[0], gx[3 * g + 1] - p[1], gx[3 * g + 2] - p[2]) + rb[g]);
    const mo = P.motors[s], row = 27 * s;
    out[row] = (p[0] - o[0]) / L; out[row + 1] = (p[1] - o[1]) / L; out[row + 2] = (p[2] - o[2]) / L;
    out[row + 3] = a[0]; out[row + 4] = a[1]; out[row + 5] = a[2];
    out[row + 8] = Math.log10(mo.tau / MgL / C.REF_TAU);
    out[row + 11] = mo.arm + I > 0 ? mo.arm / (mo.arm + I) : 0;
    out[row + 16] = Math.log10(mo.kp / MgL / C.REF_KP);
    out[row + 17] = Math.log10((mo.kd + mo.damp) / mo.kp / C.REF_TD);
    out[row + 19] = M / C.MASS_SCALE - 1;
    out[row + 20] = L / C.REF_LEG - 1;
    out[row + 23] = msum / M;
    out[row + 24] = Math.sqrt(perp2(cx - p[0], cy - p[1], cz - p[2])) / L;
    out[row + 25] = I / (M * L * L);
    out[row + 26] = reach / L;
  }
  return { desc: out, L, M };
}

// ---- kinematic tables of the tracked links ------------------------------------------------------------------
// P: { tracked: body ids, nat, tr, q0n, depth }. Returns flat arrays in the shapes the exported graph takes.
export function kinTables(model, P) {
  const jadr = model.body_jntadr, jnum = model.body_jntnum, par = model.body_parentid, bpos = model.body_pos, bquat = model.body_quat, jtype = model.jnt_type, jaxis = model.jnt_axis;
  const nativeOf = new Map(P.nat.map((j, i) => [j, i])), slotOf = new Map();
  for (let s = 0; s < 29; s++) if (P.tr.mask[s]) slotOf.set(P.tr.index[s], s);
  const v3 = (a, i) => [a[3 * i], a[3 * i + 1], a[3 * i + 2]], q4 = (a, i) => [a[4 * i], a[4 * i + 1], a[4 * i + 2], a[4 * i + 3]];
  const roles = P.tracked.length, D = P.depth;
  const T = { k_cols: new BigInt64Array(roles * D), k_sign: new Float32Array(roles * D), k_offset: new Float32Array(roles * D), k_pos: new Float32Array(roles * D * 3),
    k_rot: new Float32Array(roles * D * 9), k_axis: new Float32Array(roles * D * 3), k_fpos: new Float32Array(roles * 3), k_frot: new Float32Array(roles * 9) };
  P.tracked.forEach((tb, r) => {
    let b = tb, pos = [0, 0, 0], quat = [1, 0, 0, 0];
    while (jnum[b] === 0 && b !== 0) { [pos, quat] = mulPose(v3(bpos, b), q4(bquat, b), pos, quat); b = par[b]; }
    const chain = [];
    while (b) {
      const j = jadr[b];
      if (jnum[b] === 0) { const c = chain[chain.length - 1]; [c.pos, c.quat] = mulPose(v3(bpos, b), q4(bquat, b), c.pos, c.quat); b = par[b]; continue; }
      if (jtype[j] === 0) break;
      if (jnum[b] !== 1 || jtype[j] !== 3) throw new Error("a tracked path needs a single hinge per link");
      const i = nativeOf.get(j), slot = slotOf.get(i);
      chain.push({ slot: slot || 0, sign: slot !== undefined ? P.tr.sign[slot] : 0, offset: slot !== undefined ? P.tr.offset[slot] : P.q0n[i], pos: v3(bpos, b), quat: q4(bquat, b), axis: v3(jaxis, j) });
      b = par[b];
    }
    if (!b) throw new Error("no free root above a tracked link");
    chain.reverse();
    if (chain.length > D) throw new Error("a tracked path is deeper than the exported graph allows");
    for (let lv = 0; lv < D; lv++) {
      const c = chain[lv] || { slot: 0, sign: 0, offset: 0, pos: [0, 0, 0], quat: [1, 0, 0, 0], axis: [1, 0, 0] }, k = r * D + lv;
      T.k_cols[k] = BigInt(c.slot); T.k_sign[k] = c.sign; T.k_offset[k] = c.offset;
      T.k_pos.set(c.pos, 3 * k); T.k_rot.set(quatMat(c.quat), 9 * k); T.k_axis.set(c.axis, 3 * k);
    }
    T.k_fpos.set(pos, 3 * r); T.k_frot.set(quatMat(quat), 9 * r);
  });
  T.roles = roles; T.depth = D;
  return T;
}

// position and rotation of tracked link `role` for root (p, R) and canonical joint angles q; anchors on request
export function fkRole(T, role, p, R, q, anchors) {
  const D = T.depth;
  let P = p.slice(), Rm = Array.from(R);
  for (let lv = 0; lv < D; lv++) {
    const k = role * D + lv, ang = q[Number(T.k_cols[k])] * T.k_sign[k] + T.k_offset[k];
    const o = mv(Rm, [T.k_pos[3 * k], T.k_pos[3 * k + 1], T.k_pos[3 * k + 2]]);
    P = [P[0] + o[0], P[1] + o[1], P[2] + o[2]];
    Rm = mm(mm(Rm, Array.from(T.k_rot.subarray(9 * k, 9 * k + 9))), axisMat([T.k_axis[3 * k], T.k_axis[3 * k + 1], T.k_axis[3 * k + 2]], ang));
    if (anchors) anchors.push(P);
  }
  const f = mv(Rm, [T.k_fpos[3 * role], T.k_fpos[3 * role + 1], T.k_fpos[3 * role + 2]]);
  return { p: [P[0] + f[0], P[1] + f[1], P[2] + f[2]], R: mm(Rm, Array.from(T.k_frot.subarray(9 * role, 9 * role + 9))) };
}

// midpoint of the two hip centres minus the slot-0 link origin, in the pelvis frame, at the canonical zero pose
export function hipOffset(T, C) {
  const zero = new Float32Array(29), D = T.depth, cen = [];
  for (const [role, lo] of [[3, 0], [6, 6]]) {            // foot roles; canonical hip slots 0..2 (left), 6..8 (right)
    const an = []; fkRole(T, role, [0, 0, 0], I3, zero, an);
    const c = [0, 0, 0]; let n = 0;
    for (let lv = 0; lv < D; lv++) {
      const k = role * D + lv, s = Number(T.k_cols[k]);
      if (T.k_sign[k] !== 0 && s >= lo && s < lo + 3) { n++; for (let i = 0; i < 3; i++) c[i] += an[lv][i]; }
    }
    if (!n) throw new Error("no mapped hip joint on the path to a foot");
    cen.push(c.map((x) => x / n));
  }
  const r0 = fkRole(T, 0, [0, 0, 0], I3, zero), Rp = mm(r0.R, Array.from(C));
  return mv(tr(Rp), [0.5 * (cen[0][0] + cen[1][0]) - r0.p[0], 0.5 * (cen[0][1] + cen[1][1]) - r0.p[1], 0.5 * (cen[0][2] + cen[1][2]) - r0.p[2]]);
}
