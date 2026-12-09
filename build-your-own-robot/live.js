// live.js: the policy tracking a motion live, in this browser tab (or in Node for the headless check).
// Physics: MuJoCo compiled to WebAssembly. Policy and its inputs: two ONNX graphs run by ONNX Runtime Web.
// Nothing is sent to a server. The loop is the evaluation recorder's: observe, 10-step history (filled with the
// first observation at step 0), goal from the next 10 reference frames, action, PD target = default pose +
// action scale * action, 4 physics steps of 5 ms.
// Sources: scripts/demo_v1/live_ref_v1.py (reference loop) and live_export_v1.py (the files this reads).

import * as Bd from "./body.js";
import { retargetClip } from "./retarget2.js";

const J = 29, K = 10, OBS = 127, HIST = 10;

function b64f32(s) {
  const bin = typeof atob === "function" ? atob(s) : Buffer.from(s, "base64").toString("binary");
  const u8 = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
  return new Float32Array(u8.buffer);
}

export class Live {
  // mujoco: the loaded module; ort: onnxruntime-web; body: live_<body>.json; policy / frontend: ort sessions
  constructor(mujoco, ort, body, policy, frontend) {
    this.mj = mujoco; this.ort = ort; this.body = body; this.policy = policy; this.frontend = frontend;
    this.n = body.joints.length;
    this.model = mujoco.MjModel.from_xml_string(body.xml);
    this.data = new mujoco.MjData(this.model);
    const T = (type, data, dims) => new ort.Tensor(type, data, dims);
    const p = body.policy, fe = body.frontend, sh = body.frontend_shapes;
    this.staticPolicy = {
      desc: T("float32", b64f32(p.desc), [J, 27]), maskf: T("float32", b64f32(p.maskf), [J]),
      tree_idx: T("int64", BigInt64Array.from(p.tree_idx.map(BigInt)), [J, J]),
      skip_q0: T("float32", b64f32(p.skip_q0), [J]), skip_scale: T("float32", b64f32(p.skip_scale), [J]),
    };
    this.staticFront = {};
    for (const name of Object.keys(sh)) {
      this.staticFront[name] = name === "k_cols"
        ? T("int64", BigInt64Array.from(fe.k_cols.map(BigInt)), sh[name])
        : T("float32", b64f32(fe[name]), sh[name]);
    }
    this.clips = body.clips.map((c) => ({
      clip: c.clip, frames: c.frames, refFrames: c.ref_frames, qpos0: c.qpos0, qvel0: c.qvel0,
      p: b64f32(c.ref_p), R: b64f32(c.ref_R), v: b64f32(c.ref_v), w: b64f32(c.ref_w), q: b64f32(c.ref_q), qd: b64f32(c.ref_qd),
    }));
    this.hist = new Float32Array(HIST * OBS);
    this.aPrev = new Float32Array(J);
    this.qc = new Float32Array(J); this.vc = new Float32Array(J);
    this.out = new Float32Array(7 + this.n);
    this.err = [0, 0]; this.maxErr = [0, 0];
    this.lastAct = new Float32Array(J); this.lastTarget = new Float32Array(this.n);
    this.lastObs = null; this.lastGoal = null;
    this.ms = { frontend: 0, policy: 0, physics: 0, n: 0 };
    this.initEdit();
    this.initGeometry();
    this.setClip(0);
  }

  // ---- changing proportions: the model is rebuilt by the body generator's rule (body.js), the policy's
  // description, the kinematic tables of its inputs and the pelvis-frame origin are recomputed from the new model,
  // and the reference motion is refitted (fitClip). The motion restarts.
  initGeometry() {
    const G = this.body.geom, E = this.E, B = this.body;
    this.G = G && E ? G : null;
    this.geomOn = false;
    if (!this.G) return;
    this.model0 = this.model; this.data0 = this.data;
    this.nat = B.qadr.map((a) => { for (let j = 0; j < this.model.njnt; j++) if (this.model.jnt_qposadr[j] === a) return j; throw new Error("joint address"); });
    this.KP = { tracked: G.tracked, nat: this.nat, tr: B.tr, q0n: B.q0n, depth: B.frontend.depth };
    const slotNames = []; for (const s of E.slots) slotNames[s.slot] = s.name;
    this.DP = { nat: this.nat, tr: B.tr, q0n: B.q0n, root: G.root, pelvis: G.pelvis, slotNames, baseDesc: this.desc0, const: Object.assign({ REF_LEG: 0.7 }, E.const) };
    this.T0 = Bd.kinTables(this.model, this.KP);
    this.T = this.T0;
    this.front0 = {}; for (const k of ["k_cols", "k_sign", "k_offset", "k_pos", "k_rot", "k_axis", "k_fpos", "k_frot", "d"]) this.front0[k] = this.staticFront[k].data.slice();
    for (const c of this.clips) { c.p0 = c.p; c.v0 = c.v; c.q0 = c.q; c.qd0 = c.qd; c.R0 = c.R; c.w0 = c.w; c.qpos00 = c.qpos0; c.qvel00 = c.qvel0; c.fitted = null; }
    this.refMode = this.refMode || "ik";   // "ik": retarget.js on top of the simple refit; "fit": the simple refit only
  }

  // q: ratios of body.js (proportions and masses); e: motor ratios {torque: {part: x}, kp, zeta, armature}
  setBody(q, e) {
    if (!this.G || !q || Bd.sameGeometry(q)) {
      if (this.geomOn) this.useBase();
      return this.setEdit(Object.assign({}, e || { torque: {}, kp: 1, zeta: 1, armature: 1 }, { mass: (q && q.mass) || {} }));
    }
    const G = this.G, E = this.E, B = this.body, mj = this.mj, one = (x) => (x === undefined ? 1 : x);
    const m = mj.MjModel.from_xml_string(Bd.fill(G.template, Bd.bodyValues(G, q))), d = new mj.MjData(m);
    if (this.geomOn) { this.data.delete(); this.model.delete(); }
    this.model = m; this.data = d; this.geomOn = true;
    const gain = m.actuator_gainprm, bias = m.actuator_biasprm, force = m.actuator_forcerange, arm = m.dof_armature, motors = {};
    for (const sl of E.slots) {
      const a = B.cadr[sl.joint], dof = B.vadr[sl.joint];
      const kp = sl.kp * e.kp, kd = sl.kd * e.zeta * Math.sqrt(e.kp * e.armature), tq = sl.tau * one(e.torque[sl.part]), ar = sl.arm * e.armature;
      gain[a * this.ng] = kp; bias[a * this.nbias + 1] = -kp; bias[a * this.nbias + 2] = -kd; force[2 * a] = -tq; force[2 * a + 1] = tq; arm[dof] = ar;
      motors[sl.slot] = { tau: tq, kp, kd, damp: sl.damp, arm: ar };
    }
    mj.mj_setConst(m, d);
    const De = Bd.bodyDesc(mj, m, d, Object.assign({}, this.DP, { motors }));
    this.staticPolicy.desc.data.set(De.desc);
    this.totalMass = De.M; this.legDesc = De.L;
    const T = Bd.kinTables(m, this.KP);
    for (const k of ["k_cols", "k_sign", "k_offset", "k_pos", "k_rot", "k_axis", "k_fpos", "k_frot"]) this.staticFront[k].data.set(T[k]);
    this.staticFront.d.data.set(Bd.hipOffset(T, this.staticFront.C.data));
    this.T = T; this.q = q; this.edit = e;
    for (const c of this.clips) c.fitted = null;
    this.fitClip(this.ci);
    this.reset();
    return true;
  }

  useBase() {
    if (this.geomOn) { this.data.delete(); this.model.delete(); }
    this.model = this.model0; this.data = this.data0; this.geomOn = false; this.T = this.T0; this.q = null;
    for (const k of Object.keys(this.front0)) this.staticFront[k].data.set(this.front0[k]);
    for (const c of this.clips) { c.p = c.p0; c.v = c.v0; c.q = c.q0; c.qd = c.qd0; c.R = c.R0; c.w = c.w0; c.qpos0 = c.qpos00; c.qvel0 = c.qvel00; c.fitted = null; c.ik = null; }
    this.reset();
  }

  // A motion this robot has no reference for, carried over from another robot's (retarget2.js, robot to robot):
  // src = that robot's live_<body>.json (fields body, joints, xml, qadr, tr, q0n, geom, clips), ids = its clips to
  // carry. The result becomes this robot's reference for the real body; changed bodies are then handled as for any
  // other motion. Returns the ids added.
  carryFrom(src, ids) {
    if (!this.G || !src.geom) return [];
    if (!this.sources) this.sources = {};
    const X = this.sources[src.body] || (this.sources[src.body] = { model: this.mj.MjModel.from_xml_string(src.xml), body: src, G: src.geom, n: src.joints.length });
    const added = [];
    for (const sc of src.clips) {
      if (ids.indexOf(sc.clip) < 0 || this.clips.some((c) => c.clip === sc.clip)) continue;
      const c = { clip: sc.clip, frames: sc.frames, refFrames: sc.ref_frames };
      X.p = b64f32(sc.ref_p); X.R = b64f32(sc.ref_R); X.q = b64f32(sc.ref_q);
      c.carried = retargetClip(this, c, X);
      c.p0 = c.p; c.v0 = c.v; c.q0 = c.q; c.qd0 = c.qd; c.R0 = c.R; c.w0 = c.w; c.qpos00 = c.qpos0; c.qvel00 = c.qvel0; c.fitted = null;
      this.clips.push(c); added.push(c.clip);
    }
    X.p = X.R = X.q = null;
    return added;
  }

  // For the page's shell warp (skin.js): where the drawn links stand in the standing pose (root upright at 1 m, joints
  // at their defaults) on the real body (P0, R0) and on the body now simulated (P1), and each link's own stretch (A).
  // null on the real body.
  restBodies(list) {
    const D = this.drawBodies(list);
    if (!D || !D.ids || !this.geomOn) return null;
    const mj = this.mj, B = this.body, n = D.ids.length;
    if (!this.ikd0) this.ikd0 = new mj.MjData(this.model0);
    if (!this.ikd1 || this.ikd1Model !== this.model) { if (this.ikd1) this.ikd1.delete(); this.ikd1 = new mj.MjData(this.model); this.ikd1Model = this.model; }
    const out = { P0: new Float64Array(3 * n), R0: new Float64Array(9 * n), P1: new Float64Array(3 * n), A: D.A };
    for (const [m, d, P, R] of [[this.model0, this.ikd0, out.P0, out.R0], [this.model, this.ikd1, out.P1, null]]) {
      const qp = d.qpos;
      qp[0] = 0; qp[1] = 0; qp[2] = 1; qp[3] = 1; qp[4] = 0; qp[5] = 0; qp[6] = 0;
      for (let i = 0; i < this.n; i++) qp[B.qadr[i]] = B.q0n[i];
      mj.mj_kinematics(m, d);
      for (let i = 0; i < n; i++) {
        const b = D.ids[i];
        for (let k = 0; k < 3; k++) P[3 * i + k] = d.xpos[3 * b + k];
        if (R) for (let k = 0; k < 9; k++) R[9 * i + k] = d.xmat[9 * b + k];
      }
    }
    return out;
  }

  // Contacts between the robot's own links in the state now in the simulator: how many, and the deepest
  // penetration in metres (negative); floor: the deepest penetration of the floor. A body whose links pass through each other cannot exist; the simulator pushes
  // them apart and the motion usually fails (a narrow hip on a robot with wide hip housings, for example).
  selfContact() {
    const d = this.data, m = this.model, out = { count: 0, deepest: 0, floor: 0 };
    try {
      for (let i = 0; i < d.ncon; i++) {
        const k = d.contact.get(i);
        if (m.geom_type[k.geom1] === 0 || m.geom_type[k.geom2] === 0) { if (k.dist < out.floor) out.floor = k.dist; continue; }   // geom type 0: the floor plane
        out.count++; if (k.dist < out.deepest) out.deepest = k.dist;
      }
    } catch (e) { out.error = String((e && e.message) || e); }
    return out;
  }

  // The reference motion for a body with other proportions, computed here (no retargeting on a server): joint
  // angles and root attitude are kept. The root travels lam times as far (lam = new leg length / old) and its
  // height is set so that the link nearest the ground in the original motion (a foot, knee, elbow or wrist) keeps
  // its height: for a foot, the new ankle height plus lam times its lift. An approximation of the retargeting the
  // training bodies got.
  fitClip(ci) {
    const c = this.clips[ci], G = this.G, q = this.q;
    if (!G || !this.geomOn) return;
    if (c.fitted === q) return;
    const n = c.refFrames, T0 = this.T0, T1 = this.T, r = G.ref.left_;
    const lam = (r.len.thigh * q.len.thigh + r.len.shank * q.len.shank) / (r.len.thigh + r.len.shank);
    const a0 = r.foot.height, a1 = a0 * q.foot.z, cand = [3, 6, 2, 5, 9, 12, 10, 13], dz = new Float64Array(n);
    for (let f = 0; f < n; f++) {
      const p = [c.p0[3 * f], c.p0[3 * f + 1], c.p0[3 * f + 2]], R = c.R0.subarray(9 * f, 9 * f + 9), qf = c.q0.subarray(J * f, J * f + J);
      let best = -1, h = Infinity;
      for (const role of cand) { const z = Bd.fkRole(T0, role, p, R, qf).p[2]; if (z < h) { h = z; best = role; } }
      const target = best === 3 || best === 6 ? a1 + lam * (h - a0) : h;
      dz[f] = target - Bd.fkRole(T1, best, p, R, qf).p[2];
    }
    const P = new Float32Array(n * 3), V = new Float32Array(n * 3), W = 3;
    for (let f = 0; f < n; f++) {
      let s = 0, k = 0;
      for (let g = Math.max(0, f - W); g <= Math.min(n - 1, f + W); g++) { s += dz[g]; k++; }
      P[3 * f] = c.p0[0] + lam * (c.p0[3 * f] - c.p0[0]); P[3 * f + 1] = c.p0[1] + lam * (c.p0[3 * f + 1] - c.p0[1]); P[3 * f + 2] = c.p0[3 * f + 2] + s / k;
    }
    for (let f = 0; f < n; f++) {
      const a = Math.max(0, f - 1), b = Math.min(n - 1, f + 1);
      V[3 * f] = lam * c.v0[3 * f]; V[3 * f + 1] = lam * c.v0[3 * f + 1];
      V[3 * f + 2] = c.v0[3 * f + 2] + ((P[3 * b + 2] - c.p0[3 * b + 2]) - (P[3 * a + 2] - c.p0[3 * a + 2])) * 50 / Math.max(1, b - a);
    }
    c.p = P; c.v = V; c.q = c.q0; c.qd = c.qd0; c.R = c.R0; c.w = c.w0;
    c.qpos0 = c.qpos00.slice(); c.qvel0 = c.qvel00.slice();
    for (let k = 0; k < 3; k++) { c.qpos0[k] = P[k]; c.qvel0[k] = V[k]; }
    c.fitted = q; c.lam = lam; c.ik = null; c.ikError = null;
    // Retargeting by inverse kinematics on top of this refit (retarget.js): feet where the scaled source puts
    // them, hands off the floor. If it fails, the refit above stays and c.ikError says why.
    if (this.refMode !== "fit") {
      try { c.ik = retargetClip(this, c); } catch (e) { c.ikError = String((e && e.message) || e); }
    }
  }

  // ---- changing the body while the policy runs (masses and motors) -------------------------------------------
  // Rule ("ratio to the real robot", scripts/demo_v1/live_body_tables_v1.py): body mass and inertia x the ratio of
  // the body's group, torque limit x the ratio of the joint's part, kp x a, armature x c, kd x z sqrt(a c).
  // The policy's description of the body (27 numbers per joint) is recomputed by the training rule
  // (ifc_desc_patch_v1.body_desc): columns 8 torque, 11 rotor share, 16 kp, 17 damping time, 19 total mass,
  // 23 moved mass, 24 lever arm, 25 inertia. The other columns do not depend on masses or motors.
  initEdit() {
    const E = this.body.edit, m = this.model;
    this.E = E || null;
    if (!E) return;
    this.base = { mass: Float64Array.from(m.body_mass), inertia: Float64Array.from(m.body_inertia), gain: Float64Array.from(m.actuator_gainprm),
      bias: Float64Array.from(m.actuator_biasprm), force: Float64Array.from(m.actuator_forcerange), arm: Float64Array.from(m.dof_armature) };
    this.ng = this.base.gain.length / m.nu; this.nbias = this.base.bias.length / m.nu;
    this.desc0 = Float32Array.from(this.staticPolicy.desc.data);
    this.edit = null;
  }

  setEdit(e) {
    const E = this.E, m = this.model, d = this.data, B = this.body, base = this.base;
    if (!E) return false;
    e = e || { mass: {}, torque: {}, kp: 1, zeta: 1, armature: 1 };
    const one = (x) => (x === undefined ? 1 : x);
    const r = new Float64Array(E.nbody).fill(1);
    let M = 0;
    for (let b = 0; b < E.nbody; b++) {
      const g = E.group[b];
      if (!g) continue;
      r[b] = one(e.mass[g.replace(/^(left_|right_)/, "")]);
      M += E.mass[b] * r[b];
    }
    const mass = m.body_mass, inertia = m.body_inertia, gain = m.actuator_gainprm, bias = m.actuator_biasprm, force = m.actuator_forcerange, arm = m.dof_armature;
    for (let b = 0; b < E.nbody; b++) {
      mass[b] = base.mass[b] * r[b];
      for (let k = 0; k < 3; k++) inertia[3 * b + k] = base.inertia[3 * b + k] * r[b];
    }
    const desc = this.staticPolicy.desc.data, C = E.const, MgL = M * C.G * E.L;
    desc.set(this.desc0);
    for (const sl of E.slots) {
      const a = B.cadr[sl.joint], dof = B.vadr[sl.joint];
      const kp = sl.kp * e.kp, kd = sl.kd * e.zeta * Math.sqrt(e.kp * e.armature), tq = sl.tau * one(e.torque[sl.part]), ar = sl.arm * e.armature;
      gain[a * this.ng] = kp; bias[a * this.nbias + 1] = -kp; bias[a * this.nbias + 2] = -kd;
      force[2 * a] = -tq; force[2 * a + 1] = tq; arm[dof] = ar;
      const p = sl.anchor, ax = sl.axis;
      let msum = 0, cx = 0, cy = 0, cz = 0, I = 0;
      for (const b of sl.far) { const mb = E.mass[b] * r[b]; msum += mb; cx += mb * E.xipos[3 * b]; cy += mb * E.xipos[3 * b + 1]; cz += mb * E.xipos[3 * b + 2]; }
      const den = Math.max(msum, 1e-9); cx /= den; cy /= den; cz /= den;
      const perp2 = (x, y, z) => { const t = x * ax[0] + y * ax[1] + z * ax[2]; const u = x - t * ax[0], v = y - t * ax[1], w = z - t * ax[2]; return u * u + v * v + w * w; };
      for (const b of sl.far) {
        const W = E.Iw, o = 9 * b;
        const aIa = ax[0] * (W[o] * ax[0] + W[o + 1] * ax[1] + W[o + 2] * ax[2]) + ax[1] * (W[o + 3] * ax[0] + W[o + 4] * ax[1] + W[o + 5] * ax[2]) + ax[2] * (W[o + 6] * ax[0] + W[o + 7] * ax[1] + W[o + 8] * ax[2]);
        I += r[b] * aIa + E.mass[b] * r[b] * perp2(E.xipos[3 * b] - p[0], E.xipos[3 * b + 1] - p[1], E.xipos[3 * b + 2] - p[2]);
      }
      const row = sl.slot * 27;
      desc[row + 8] = Math.log10(tq / MgL / C.REF_TAU);
      desc[row + 11] = ar + I > 0 ? ar / (ar + I) : 0;
      desc[row + 16] = Math.log10(kp / MgL / C.REF_KP);
      desc[row + 17] = Math.log10((kd + sl.damp) / kp / C.REF_TD);
      desc[row + 19] = M / C.MASS_SCALE - 1;
      desc[row + 23] = msum / M;
      desc[row + 24] = Math.sqrt(perp2(cx - p[0], cy - p[1], cz - p[2])) / E.L;
      desc[row + 25] = I / (M * E.L * E.L);
    }
    // constants MuJoCo derives from masses and armature; mj_setConst uses the data as scratch, so the state is kept
    const keep = { qpos: Float64Array.from(d.qpos), qvel: Float64Array.from(d.qvel), ctrl: Float64Array.from(d.ctrl), warm: Float64Array.from(d.qacc_warmstart), time: d.time };
    this.mj.mj_setConst(m, d);
    d.qpos.set(keep.qpos); d.qvel.set(keep.qvel); d.ctrl.set(keep.ctrl); d.qacc_warmstart.set(keep.warm); d.time = keep.time;
    this.mj.mj_forward(m, d);
    this.edit = e; this.totalMass = M;
    return true;
  }

  setClip(i) { this.ci = i; if (this.geomOn) this.fitClip(i); this.reset(); }

  reset() {
    const c = this.clips[this.ci], b = this.body, d = this.data;
    this.mj.mj_resetData(this.model, d);
    const qpos = d.qpos, qvel = d.qvel, ctrl = d.ctrl;
    for (let i = 0; i < 7; i++) qpos[i] = c.qpos0[i];
    for (let i = 0; i < 6; i++) qvel[i] = c.qvel0[i];
    for (let i = 0; i < this.n; i++) {
      qpos[b.qadr[i]] = c.qpos0[7 + i]; qvel[b.vadr[i]] = c.qvel0[6 + i]; ctrl[b.cadr[i]] = c.qpos0[7 + i];
    }
    this.mj.mj_forward(this.model, d);
    this.f = 0; this.aPrev.fill(0); this.maxErr = [0, 0]; this.err = [0, 0]; this.failed = -1;
    // links passing through each other at the start: the real body's value per motion is the baseline
    { const sc = this.selfContact(); if (!this.geomOn) { c.self0 = sc.deepest; if (this.self0 === undefined) this.self0 = sc.deepest; } const b0 = c.self0 !== undefined ? c.self0 : (this.self0 || 0); this.selfDeeper = this.geomOn ? Math.max(0, b0 - sc.deepest) : 0; this.floorDeep = sc.floor; }
    this.readPose();
  }

  get done() { return this.f >= this.clips[this.ci].frames - 1; }

  // For drawing: world position and attitude of the simulator's body that carries the name of each drawn link
  // (list: the viewer's links, in its order), and on a body with changed proportions the map its shapes were
  // stretched with in the link's own frame, R_b^T S_b R_b (body.js). null when the names cannot be matched.
  // Positions are those of the last physics substep's start (5 ms old).
  drawBodies(list) {
    const G = this.body.geom;
    if (!G) return null;
    let D = this.draw;
    if (!D || D.list !== list) {
      const id = {}; for (const b of G.bodies) id[b.name] = b.id;
      const ids = list.map((b) => id["robot/" + b.name]);
      D = this.draw = { list, ids: ids.some((x) => x === undefined) ? null : ids, P: new Float64Array(3 * ids.length), R: new Float64Array(9 * ids.length), A: null, q: null };
    }
    if (!D.ids) return null;
    const q = this.geomOn ? this.q : null;
    if (D.q !== q) {
      D.q = q; D.A = null;
      if (q) {
        // Drawing only: the link that carries the hips is drawn wider by the hip-width ratio and the one that carries
        // the shoulders by the shoulder-width ratio, so the shell reaches the legs and arms that moved outward. In the
        // simulated body those links keep their width and only the first hip and shoulder links move.
        const S = Bd.bodyMaps(G, q).map((m) => m.slice()); D.A = new Float64Array(9 * D.ids.length);
        const widen = (first, k) => { for (const c of new Set(first.map((x) => G.bodies[x].parent))) for (let j = 0; j < 3; j++) S[c][3 + j] *= k; };
        widen(G.first_hip, q.hip_w); widen(G.first_sh, q.shoulder_w);
        D.ids.forEach((b, i) => D.A.set(Bd.mm(Bd.mm(Bd.tr(G.bodies[b].R), S[b]), G.bodies[b].R), 9 * i));
      }
    }
    const xp = this.data.xpos, xm = this.data.xmat;
    for (let i = 0; i < D.ids.length; i++) {
      const b = D.ids[i];
      for (let k = 0; k < 3; k++) D.P[3 * i + k] = xp[3 * b + k];
      for (let k = 0; k < 9; k++) D.R[9 * i + k] = xm[9 * b + k];
    }
    return D;
  }

  // For the monitor: the same links for the reference pose the policy is given at the current frame, from the
  // simulator's kinematics on a second data object of the same model. Layout as drawBodies; null when that is null.
  // follow: the reference is drawn at the simulated robot's place over the floor (shifted horizontally, height and
  // attitude untouched), because the policy does not hold a position on the floor and the two drift apart; the
  // distance between them is this.away (metres).
  ghostBodies(list, follow) {
    const D = this.drawBodies(list);
    if (!D || !D.ids) return null;
    if (!this.gd || this.gdModel !== this.model) {
      if (this.gd) this.gd.delete();
      this.gd = new this.mj.MjData(this.model); this.gdModel = this.model;
    }
    const G = this.ghost || (this.ghost = { P: null, R: null, A: null });
    if (!G.P || G.P.length !== D.P.length) { G.P = new Float64Array(D.P.length); G.R = new Float64Array(D.R.length); }
    G.A = D.A;
    const o = this.refPose(this.gq || (this.gq = new Float32Array(7 + this.n))), qpos = this.gd.qpos, b = this.body;
    for (let i = 0; i < 7; i++) qpos[i] = o[i];
    for (let i = 0; i < this.n; i++) qpos[b.qadr[i]] = o[7 + i];
    this.mj.mj_kinematics(this.model, this.gd);
    const xp = this.gd.xpos, xm = this.gd.xmat, sh = [this.data.qpos[0] - o[0], this.data.qpos[1] - o[1], 0];
    this.away = Math.hypot(sh[0], sh[1]);
    if (!follow) sh[0] = sh[1] = 0;
    for (let i = 0; i < D.ids.length; i++) {
      const k = D.ids[i];
      for (let j = 0; j < 3; j++) G.P[3 * i + j] = xp[3 * k + j] + sh[j];
      for (let j = 0; j < 9; j++) G.R[9 * i + j] = xm[9 * k + j];
    }
    return G;
  }

  // For the monitor: mean absolute difference, radians, between the joint angles the policy last observed and the
  // reference it was given for that control step, over the joints the policy controls.
  jointError() {
    const c = this.clips[this.ci], tr = this.body.tr, f = Math.max(0, Math.min(this.f, c.refFrames) - 1);
    if (this.f < 1) return 0;   // no control step yet: the stored joint angles are from before the restart
    let e = 0, k = 0;
    for (let s = 0; s < J; s++) if (tr.mask[s]) { e += Math.abs(this.qc[s] - c.q[J * f + s]); k++; }
    return k ? e / k : 0;
  }

  // [root pos 3, root quat wxyz 4, native joints] of the simulator, the layout the page's viewer draws
  readPose() {
    const qpos = this.data.qpos, b = this.body;
    for (let i = 0; i < 7; i++) this.out[i] = qpos[i];
    for (let i = 0; i < this.n; i++) this.out[7 + i] = qpos[b.qadr[i]];
    return this.out;
  }

  // the reference pose of the current frame in the same layout (root from the library, joints mapped to native)
  refPose(dst) {
    const c = this.clips[this.ci], b = this.body, tr = b.tr, f = Math.min(this.f, c.refFrames - 1);
    const o = dst || new Float32Array(7 + this.n);
    for (let i = 0; i < 3; i++) o[i] = c.p[3 * f + i];
    const R = c.R.subarray(9 * f, 9 * f + 9), tq = matQuat(R);
    for (let i = 0; i < 4; i++) o[3 + i] = tq[i];
    for (let i = 0; i < this.n; i++) o[7 + i] = b.q0n[i];
    for (let s = 0; s < J; s++) if (tr.mask[s]) o[7 + tr.index[s]] = c.q[J * f + s] * tr.sign[s] + tr.offset[s];
    return o;
  }

  window() {
    const c = this.clips[this.ci], last = c.refFrames - 1, n = K + 1;
    const p = new Float32Array(n * 3), R = new Float32Array(n * 9), v = new Float32Array(n * 3), w = new Float32Array(n * 3);
    const q = new Float32Array(n * J), qd = new Float32Array(n * J);
    for (let k = 0; k < n; k++) {
      const f = Math.min(this.f + k, last);
      p.set(c.p.subarray(3 * f, 3 * f + 3), 3 * k); R.set(c.R.subarray(9 * f, 9 * f + 9), 9 * k);
      v.set(c.v.subarray(3 * f, 3 * f + 3), 3 * k); w.set(c.w.subarray(3 * f, 3 * f + 3), 3 * k);
      q.set(c.q.subarray(J * f, J * f + J), J * k); qd.set(c.qd.subarray(J * f, J * f + J), J * k);
    }
    const T = (a, dims) => new this.ort.Tensor("float32", a, dims);
    return { ref_p: T(p, [n, 3]), ref_R: T(R, [n, 3, 3]), ref_v: T(v, [n, 3]), ref_w: T(w, [n, 3]), ref_q: T(q, [n, J]), ref_qd: T(qd, [n, J]) };
  }

  async observe() {
    const b = this.body, tr = b.tr, qpos = this.data.qpos, qvel = this.data.qvel;
    for (let s = 0; s < J; s++) {
      if (tr.mask[s]) {
        this.qc[s] = tr.sign[s] * (qpos[b.qadr[tr.index[s]]] - tr.offset[s]);
        this.vc[s] = tr.sign[s] * qvel[b.vadr[tr.index[s]]];
      } else { this.qc[s] = 0; this.vc[s] = 0; }
    }
    const T = (a, dims) => new this.ort.Tensor("float32", Float32Array.from(a), dims);
    const all = Object.assign({
      root_pos: T([qpos[0], qpos[1], qpos[2]], [1, 3]), root_quat: T([qpos[3], qpos[4], qpos[5], qpos[6]], [1, 4]),
      root_w_local: T([qvel[3], qvel[4], qvel[5]], [1, 3]), q: T(this.qc, [1, J]), qd: T(this.vc, [1, J]), a_prev: T(this.aPrev, [1, J]),
    }, this.window(), this.staticFront);
    const feeds = {};
    for (const name of this.frontend.inputNames) feeds[name] = all[name];
    const r = await this.frontend.run(feeds);
    return { obs: r.obs.data, goal: r.goal.data, err: r.term_err.data };
  }

  async act(obs, goal) {
    if (this.f === 0) for (let h = 0; h < HIST; h++) this.hist.set(obs, h * OBS);
    else { this.hist.copyWithin(0, OBS); this.hist.set(obs, (HIST - 1) * OBS); }
    const all = Object.assign({
      obs_hist: new this.ort.Tensor("float32", this.hist, [1, HIST, OBS]),
      goal: new this.ort.Tensor("float32", goal, [1, goal.length]),
    }, this.staticPolicy);
    const feeds = {};
    for (const name of this.policy.inputNames) feeds[name] = all[name];
    return (await this.policy.run(feeds)).action.data;
  }

  applyAction(act) {
    const b = this.body, tr = b.tr, ctrl = this.data.ctrl;
    const an = new Float32Array(this.n);
    for (let s = 0; s < J; s++) if (tr.mask[s]) an[tr.index[s]] = act[s] * tr.sign[s];
    for (let i = 0; i < this.n; i++) {
      this.lastTarget[i] = b.q0n[i] + b.alpha_n[i] * an[i];
      ctrl[b.cadr[i]] = this.lastTarget[i];
    }
  }

  // one 50 Hz control step
  async step() {
    if (this.done) return this.readPose();
    const t0 = now();
    const { obs, goal, err } = await this.observe();
    this.err = [err[0], err[1]];
    this.maxErr = [Math.max(this.maxErr[0], err[0]), Math.max(this.maxErr[1], err[1])];
    if (this.failed < 0 && (err[0] > 0.25 || err[1] > 0.8)) this.failed = this.f;
    const t1 = now();
    const act = await this.act(obs, goal);
    this.lastAct.set(act); this.lastObs = obs; this.lastGoal = goal;
    const t2 = now();
    this.applyAction(act);
    for (let k = 0; k < this.body.decimation; k++) this.mj.mj_step(this.model, this.data);
    const t3 = now();
    this.ms.frontend += t1 - t0; this.ms.policy += t2 - t1; this.ms.physics += t3 - t2; this.ms.n += 1;
    this.f += 1; this.aPrev.set(act);
    return this.readPose();
  }
}

function now() { return typeof performance !== "undefined" ? performance.now() : Date.now(); }

function matQuat(R) { // row-major 3x3 -> wxyz
  const m00 = R[0], m01 = R[1], m02 = R[2], m10 = R[3], m11 = R[4], m12 = R[5], m20 = R[6], m21 = R[7], m22 = R[8];
  const tr = m00 + m11 + m22;
  let w, x, y, z;
  if (tr > 0) { const s = Math.sqrt(tr + 1) * 2; w = s / 4; x = (m21 - m12) / s; y = (m02 - m20) / s; z = (m10 - m01) / s; }
  else if (m00 > m11 && m00 > m22) { const s = Math.sqrt(1 + m00 - m11 - m22) * 2; w = (m21 - m12) / s; x = s / 4; y = (m01 + m10) / s; z = (m02 + m20) / s; }
  else if (m11 > m22) { const s = Math.sqrt(1 + m11 - m00 - m22) * 2; w = (m02 - m20) / s; x = (m01 + m10) / s; y = s / 4; z = (m12 + m21) / s; }
  else { const s = Math.sqrt(1 + m22 - m00 - m11) * 2; w = (m10 - m01) / s; x = (m02 + m20) / s; y = (m12 + m21) / s; z = s / 4; }
  return [w, x, y, z];
}

export { b64f32 };

// The page's sliders (core.js targets() of the slider coordinates, t, against the real robot's, t0) as the ratios
// setBody takes: q for proportions and masses (body.js), e for motors.
export function ratios(t, t0) {
  const q = Bd.identityRatios(), e = { torque: {} };
  q.len = { thigh: t.len_thigh / t0.len_thigh, shank: t.len_shank / t0.len_shank, upper_arm: t.upper_arm / t0.upper_arm, forearm_hand: t.forearm / t0.forearm };
  q.thick = { thigh: t.thick_thigh / t0.thick_thigh, shank: t.thick_shank / t0.thick_shank, upper_arm: t.thick_upper_arm / t0.thick_upper_arm, forearm_hand: t.thick_forearm / t0.thick_forearm };
  q.foot = { x: t.foot / t0.foot, y: t.foot_w / t0.foot_w, z: t.ankle_h / t0.ankle_h };
  q.torso = t.torso / t0.torso; q.hip_w = t.hip_w / t0.hip_w; q.shoulder_w = t.shoulder_w / t0.shoulder_w;
  for (const g of ["torso", "thigh", "shank", "foot", "upper_arm", "forearm_hand"]) q.mass[g] = t.group_mass[g] / t0.group_mass[g];
  for (const g of ["hip", "knee", "ankle", "waist", "shoulder", "elbow", "wrist"]) e.torque[g] = t["torque_" + g] / t0["torque_" + g];
  e.kp = t.kp_x / t0.kp_x; e.zeta = t.zeta_x / t0.zeta_x; e.armature = t.armature_x / t0.armature_x;
  return { q, e };
}
