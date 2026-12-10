// robotfile.js: a robot from ONE MuJoCo XML text file, in this tab (or in Node for the headless check). Nothing is
// installed and nothing is sent anywhere: the file is compiled by the MuJoCo WebAssembly the page already loads,
// checked (every finding is one plain sentence a person can paste back to the agent that wrote the file), and turned
// into the object the live simulation takes (the fields of a live_<body>.json) and the object the viewer draws
// (the fields of a base_<body>.json, with the file's own primitive shapes as meshes).
//
// The file's contract is in robot_prompt.txt. In short: a free-joint pelvis, one hinge per other moving body, a
// position servo and a range per hinge, primitive geoms that collide, any geoms (inline meshes too) that are only
// drawn, sites lm_<landmark>, a keyframe "stand".
//
// Where the arithmetic already exists in the page it is used: body.js bodyDesc (the policy's 27 numbers per joint),
// kinTables and hipOffset (the observation front end's tables). The rest follows, function by function, the offline
// scripts that wrote the shipped files: model_to_xml of live_export_v1.py (modelXml), ifc_desc_patch_v1.py (the child
// count), live_body_tables_v1.py (editTables), live_geom_tables_v1.py (geomTables), build_page_data_v1.py export_base
// (drawModel), and the joint-map inference of scripts/robotgen_v1/robotgen/adapt.py (jointMap).
//
// ref: the live file of the robot whose motions are carried over (g1). It supplies the 29 joint slots' names, their
// action scales, the description's constants, the slots' axes in the zero pose, and the front end's graph.

import * as Bd from "./body.js";

const S = 29;
const ROLES = ["pelvis", "left_hip", "left_knee", "left_foot", "right_hip", "right_knee", "right_foot",
  "torso", "left_shoulder", "left_elbow", "left_hand", "right_shoulder", "right_elbow", "right_hand"];
const OPTIONAL = ["head", "left_ankle", "right_ankle"];
const GROUPS = ["hip", "knee", "ankle", "waist", "shoulder", "elbow", "wrist"];
const PART_GROUP = { hip: "thigh", knee: "shank", ankle: "foot", waist: "torso", shoulder: "upper_arm", elbow: "forearm_hand", wrist: "forearm_hand" };
const KP_ROLES = [0, 7, 10, 13, 3, 6];
const GT = { plane: 0, hfield: 1, sphere: 2, capsule: 3, ellipsoid: 4, cylinder: 5, box: 6, mesh: 7 };
const GNAME = { 0: "plane", 2: "sphere", 3: "capsule", 4: "ellipsoid", 5: "cylinder", 6: "box" };
const FREE = 0, HINGE = 3;
// the page's simulation: the options of the shipped live files
const SCENE = { timestep: 0.005, integrator: "implicitfast", cone: "pyramidal", solver: "Newton", jacobian: "auto", iterations: 100, tolerance: 1e-6,
  ls_iterations: 50, ls_tolerance: 0.01, ccd_iterations: 35, impratio: 1, gravity: [0, 0, -9.81] };
export const LIMITS = { depth: 10, floor_m: 0.01, foot_m: 0.03, stand_s: 3, drop_m: 0.05, drift_m: 0.05, tilt_deg: 10, axis_cos: 0.65, pose_deg: 25, arm_deg: 45, bytes: 16e6, mesh_faces: 40000, faces: 250000 };

// ---------------------------------------------------------------------------------------------------- small tools
const fmt = (x) => (typeof x === "number" ? String(x) : Array.from(x, String).join(" "));
const list = (x) => (typeof x === "number" ? [x] : Array.from(x));
const sub = (a, i, n) => a.subarray(i * n, i * n + n);
const v3 = (a, i) => [a[3 * i], a[3 * i + 1], a[3 * i + 2]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const minus = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const len = (a) => Math.hypot(a[0], a[1], a[2]);
const unit = (a) => { const n = len(a); return n > 1e-8 ? [a[0] / n, a[1] / n, a[2] / n] : a.slice(); };
const cm = (x) => (100 * x).toFixed(1) + " cm";
const part = (slot) => { for (const g of GROUPS) if (slot.includes(g)) return g; throw new Error(slot); };
function opt(name, value, def) { const v = list(value); return v.every((x) => x === def) ? "" : ` ${name}="${fmt(v)}"`; }
export function b64(arr) {
  const u8 = new Uint8Array(arr.buffer, arr.byteOffset, arr.byteLength);
  let s = "";
  for (let i = 0; i < u8.length; i += 0x8000) s += String.fromCharCode.apply(null, u8.subarray(i, i + 0x8000));
  return btoa(s);
}
export function f32(s) {
  const bin = atob(s), u8 = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
  return new Float32Array(u8.buffer);
}
// names from the model's own name table (an element without a name reads as "")
const utf8 = new TextDecoder();
function names(mj, m) {
  // m.names is read anew at every call: a view of the simulator's memory dies when that memory grows
  const read = (adr) => { const buf = m.names; let e = adr; while (buf[e]) e++; return e > adr ? utf8.decode(Uint8Array.from(buf.subarray(adr, e), (x) => x & 255)) : ""; };
  const N = { body: (i) => read(m.name_bodyadr[i]), joint: (i) => read(m.name_jntadr[i]), geom: (i) => read(m.name_geomadr[i]), site: (i) => read(m.name_siteadr[i]),
    act: (i) => read(m.name_actuatoradr[i]), key: (i) => read(m.name_keyadr[i]), mat: (i) => read(m.name_matadr[i]) };
  N.bodyId = (name) => { for (let b = 0; b < m.nbody; b++) if (N.body(b) === name) return b; return -1; };
  N.jointId = (name) => { for (let j = 0; j < m.njnt; j++) if (N.joint(j) === name) return j; return -1; };
  return N;
}
const isAnc = (m, a, b) => { let k = b; for (;;) { if (k === a) return true; if (k === 0) return false; k = m.body_parentid[k]; } };   // a is b or above b
const collides = (m, g) => !!(m.geom_contype[g] || m.geom_conaffinity[g]);
const hingesOf = (m, b) => { const out = []; for (let j = m.body_jntadr[b]; j >= 0 && j < m.body_jntadr[b] + m.body_jntnum[b]; j++) if (m.jnt_type[j] === HINGE) out.push(j); return out; };
function actuatorOf(m) { const act = new Map(); for (let a = 0; a < m.nu; a++) act.set(m.actuator_trnid[2 * a], a); return act; }
function percentile(values, q) {
  const a = Float64Array.from(values).sort(), x = (q / 100) * (a.length - 1), lo = Math.floor(x), hi = Math.min(a.length - 1, lo + 1);
  return a[lo] + (a[hi] - a[lo]) * (x - lo);
}

// ------------------------------------------------------------------------------ MJCF of a compiled model (mesh-free)
// model_to_xml of live_export_v1.py: bodies with explicit inertials, hinges, colliding primitive geoms, actuators,
// excludes and options. tok: a dict turns the result into the template a change of proportions rewrites.
// scene: the model is a robot file's; it is written as the page's scene (a floor body first, names prefixed robot/,
// the page's options, sliding friction 1 on colliding geoms, no control limits, world geoms left out).
export function modelXml(mj, m, o = {}) {
  const N = names(mj, m), tok = o.tok || null, pre = o.scene ? "robot/" : "";
  const T = (key, value, live = true) => { if (!tok || !live) return fmt(value); tok[key] = list(value); return `@${key}@`; };
  if (m.neq || m.ntendon || m.npair) throw new Error("equality constraints, tendons or contact pairs are not handled");
  const op = m.opt;
  const P = o.scene ? SCENE : { timestep: op.timestep, integrator: ["Euler", "RK4", "implicit", "implicitfast"][op.integrator], cone: ["pyramidal", "elliptic"][op.cone],
    solver: ["PGS", "CG", "Newton"][op.solver], jacobian: ["dense", "sparse", "auto"][op.jacobian], iterations: op.iterations, tolerance: op.tolerance,
    ls_iterations: op.ls_iterations, ls_tolerance: op.ls_tolerance, ccd_iterations: op.ccd_iterations, impratio: op.impratio, gravity: op.gravity };
  const out = ['<mujoco model="live">', '<compiler angle="radian" autolimits="false"/>',
    `<option timestep="${fmt(P.timestep)}" integrator="${P.integrator}" cone="${P.cone}" solver="${P.solver}" jacobian="${P.jacobian}" iterations="${P.iterations}" ` +
    `tolerance="${fmt(P.tolerance)}" ls_iterations="${P.ls_iterations}" ls_tolerance="${fmt(P.ls_tolerance)}" ccd_iterations="${P.ccd_iterations}" ` +
    `impratio="${fmt(P.impratio)}" gravity="${fmt(P.gravity)}"/>`, "<worldbody>"];
  const kids = new Map();
  for (let b = 1; b < m.nbody; b++) { const p = m.body_parentid[b]; if (!kids.has(p)) kids.set(p, []); kids.get(p).push(b); }
  const dropped = { geoms: 0 };
  const geoms = (b, ind) => {
    for (let g = 0; g < m.ngeom; g++) {
      if (m.geom_bodyid[g] !== b) continue;
      if (!collides(m, g)) { dropped.geoms++; continue; }
      const t = m.geom_type[g];
      if (!(t in GNAME)) throw new Error(`colliding geom ${N.geom(g) || g} has type ${t}: only primitive shapes are handled`);
      const size = t === GT.plane ? [Math.max(m.geom_size[3 * g], 0), Math.max(m.geom_size[3 * g + 1], 0), Math.max(m.geom_size[3 * g + 2], 0.01)] : sub(m.geom_size, g, 3);
      const fr = Array.from(sub(m.geom_friction, g, 3)); if (o.scene) fr[0] = 1;
      out.push(`${ind}<geom name="g${g}" type="${GNAME[t]}" size="${T(`g${g}.size`, size, b > 0)}" pos="${T(`g${g}.pos`, sub(m.geom_pos, g, 3), b > 0)}" ` +
        `quat="${fmt(sub(m.geom_quat, g, 4))}" friction="${fmt(fr)}" contype="${m.geom_contype[g]}" conaffinity="${m.geom_conaffinity[g]}" condim="${m.geom_condim[g]}" ` +
        `solref="${fmt(sub(m.geom_solref, g, 2))}" solimp="${fmt(sub(m.geom_solimp, g, 5))}" mass="0"` + (m.geom_priority[g] === 0 ? "" : ` priority="${m.geom_priority[g]}"`) +
        opt("margin", m.geom_margin[g], 0) + opt("gap", m.geom_gap[g], 0) + "/>");
    }
  };
  const body = (b, depth) => {
    const ind = "  ".repeat(depth);
    out.push(`${ind}<body name="${pre}${N.body(b)}" pos="${T(`b${b}.pos`, sub(m.body_pos, b, 3))}" quat="${fmt(sub(m.body_quat, b, 4))}"` + opt("gravcomp", m.body_gravcomp[b], 0) + ">");
    out.push(`${ind}  <inertial pos="${T(`b${b}.ipos`, sub(m.body_ipos, b, 3))}" quat="${T(`b${b}.iquat`, sub(m.body_iquat, b, 4))}" ` +
      `mass="${T(`b${b}.mass`, m.body_mass[b])}" diaginertia="${T(`b${b}.inertia`, sub(m.body_inertia, b, 3))}"/>`);
    for (let j = m.body_jntadr[b]; j >= 0 && j < m.body_jntadr[b] + m.body_jntnum[b]; j++) {
      const name = pre + (N.joint(j) || "root");
      if (m.jnt_type[j] === FREE) { out.push(`${ind}  <freejoint name="${name}"/>`); continue; }
      if (m.jnt_type[j] !== HINGE) throw new Error(`joint ${name} is neither free nor hinge`);
      const dof = m.jnt_dofadr[j], qa = m.jnt_qposadr[j], fl = m.dof_frictionloss[dof];
      out.push(`${ind}  <joint name="${name}" type="hinge" pos="${T(`j${j}.pos`, sub(m.jnt_pos, j, 3))}" axis="${fmt(sub(m.jnt_axis, j, 3))}" ` +
        `limited="${m.jnt_limited[j] ? "true" : "false"}" range="${fmt(sub(m.jnt_range, j, 2))}" armature="${fmt(m.dof_armature[dof])}" ` +
        `solreflimit="${fmt(sub(m.jnt_solref, j, 2))}" solimplimit="${fmt(sub(m.jnt_solimp, j, 5))}"` + opt("damping", m.dof_damping[dof], 0) + opt("frictionloss", fl, 0) +
        opt("stiffness", m.jnt_stiffness[j], 0) + opt("springref", m.qpos_spring[qa], 0) + opt("ref", m.qpos0[qa], 0) + opt("margin", m.jnt_margin[j], 0) +
        (fl ? ` solreffriction="${fmt(sub(m.dof_solref, dof, 2))}" solimpfriction="${fmt(sub(m.dof_solimp, dof, 5))}"` : "") + "/>");
    }
    geoms(b, ind + "  ");
    for (const c of kids.get(b) || []) body(c, depth + 1);
    out.push(`${ind}</body>`);
  };
  if (o.scene) {
    out.push('  <body name="terrain" pos="0 0 0" quat="1 0 0 0">', '    <inertial pos="0 0 0" quat="1 0 0 0" mass="0" diaginertia="0 0 0"/>',
      '    <geom name="floor" type="plane" size="0 0 0.01" pos="0 0 0" quat="1 0 0 0" friction="1 0.005 0.0001" contype="1" conaffinity="1" condim="3" solref="0.02 1" solimp="0.9 0.95 0.001 0.5 2" mass="0"/>',
      "  </body>");
  } else geoms(0, "  ");
  for (const b of kids.get(0) || []) body(b, 1);
  out.push("</worldbody>");
  if (m.nexclude) {
    out.push("<contact>");
    for (let e = 0; e < m.nexclude; e++) { const sig = m.exclude_signature[e]; out.push(`  <exclude body1="${pre}${N.body(sig >> 16)}" body2="${pre}${N.body(sig & 0xFFFF)}"/>`); }
    out.push("</contact>");
  }
  out.push("<actuator>");
  const ng = m.actuator_gainprm.length / m.nu, nbias = m.actuator_biasprm.length / m.nu, ngear = m.actuator_gear.length / m.nu;
  for (let a = 0; a < m.nu; a++) {
    if (m.actuator_trntype[a] !== 0 || m.actuator_dyntype[a] !== 0) throw new Error(`actuator ${N.act(a)} is not a plain joint actuator`);
    if (m.actuator_gaintype[a] !== 0 || m.actuator_biastype[a] > 1) throw new Error(`actuator ${N.act(a)}: gain or bias type not handled`);
    out.push(`  <general name="${pre}${N.act(a) || "servo_" + N.joint(m.actuator_trnid[2 * a])}" joint="${pre}${N.joint(m.actuator_trnid[2 * a])}" gear="${fmt(m.actuator_gear[a * ngear])}" gaintype="fixed" ` +
      `gainprm="${fmt(m.actuator_gainprm.subarray(a * ng, a * ng + 3))}" biastype="${["none", "affine"][m.actuator_biastype[a]]}" ` +
      `biasprm="${fmt(m.actuator_biasprm.subarray(a * nbias, a * nbias + 3))}" forcelimited="${m.actuator_forcelimited[a] ? "true" : "false"}" ` +
      `forcerange="${fmt(sub(m.actuator_forcerange, a, 2))}" ctrllimited="${!o.scene && m.actuator_ctrllimited[a] ? "true" : "false"}" ctrlrange="${fmt(sub(m.actuator_ctrlrange, a, 2))}"/>`);
  }
  out.push("</actuator>", "</mujoco>");
  return { xml: out.join("\n"), dropped };
}

// ---------------------------------------------------------------------------------------------- tables of a scene
// m: the compiled scene (the MJCF of the live file). spec: { body, joints (native hinge names, without prefix), tr,
// q0n, root (body name in m), tracked (14 body names in m) }.
function sceneIds(mj, m, spec) {
  const N = names(mj, m);
  const jid = spec.joints.map((j) => { const i = N.jointId("robot/" + j); if (i < 0) throw new Error("joint not in the scene: " + j); return i; });
  const slots = []; for (let s = 0; s < S; s++) if (spec.tr.mask[s]) slots.push(s);
  const nat = {}; for (const s of slots) nat[s] = jid[spec.tr.index[s]];
  return { N, jid, slots, nat, root: N.bodyId(spec.root), tracked: spec.tracked.map((t) => N.bodyId(t)), act: actuatorOf(m) };
}
// the pose all tables are measured in: root at the origin, upright; held joints at their standing angle; mapped
// joints at the canonical zero (native angle = offset). withStand false: every unmapped hinge at the model's zero.
function canonData(mj, m, I, spec, withStand = true) {
  const d = new mj.MjData(m);
  d.qpos.set(m.qpos0);
  for (let j = 0; j < m.njnt; j++) if (m.jnt_type[j] === FREE) d.qpos.set([0, 0, 0, 1, 0, 0, 0], m.jnt_qposadr[j]);
  if (withStand) I.jid.forEach((j, i) => { d.qpos[m.jnt_qposadr[j]] = spec.q0n[i]; });
  for (const s of I.slots) d.qpos[m.jnt_qposadr[I.nat[s]]] = spec.tr.offset[s];
  mj.mj_forward(m, d);
  return d;
}
function motorsOf(m, I) {
  const ng = m.actuator_gainprm.length / m.nu, nbias = m.actuator_biasprm.length / m.nu, out = {};
  for (const s of I.slots) {
    const j = I.nat[s], a = I.act.get(j), dof = m.jnt_dofadr[j];
    out[s] = { tau: m.actuator_forcerange[2 * a + 1], kp: m.actuator_gainprm[a * ng], kd: -m.actuator_biasprm[a * nbias + 2], damp: m.dof_damping[dof], arm: m.dof_armature[dof] };
  }
  return out;
}

// The policy's tables. dm: the model the 27 numbers per joint are measured on, with its own ids (the robot file's
// compiled model, which still has the geoms that do not collide; the trainer measures reach, column 26, on every geom).
export function policyTables(mj, dm, spec, ref) {
  const { model: m, I } = dm, tr = spec.tr, alpha = f32(ref.frontend.alpha), slotNames = []; for (const s of ref.edit.slots) slotNames[s.slot] = s.name;
  const base = new Float32Array(S * 27), pel = I.tracked[0];
  const far = {}, inv = {}, size = {};
  for (const s of I.slots) {
    const j = I.nat[s], bj = m.jnt_bodyid[j];
    const lo = tr.sign[s] * (m.jnt_range[2 * j] - tr.offset[s]), hi = tr.sign[s] * (m.jnt_range[2 * j + 1] - tr.offset[s]);
    base[27 * s + 14] = Math.min(lo, hi) / 4.6; base[27 * s + 15] = Math.max(lo, hi) / 4.6;
    base[27 * s + 18] = alpha[s] / 0.4 - 1;
    inv[s] = isAnc(m, bj, pel);
    far[s] = new Uint8Array(m.nbody); size[s] = 0;
    for (let b = 0; b < m.nbody; b++) if (isAnc(m, I.root, b) && (inv[s] ? !isAnc(m, bj, b) : isAnc(m, bj, b))) { far[s][b] = 1; size[s]++; }
  }
  // child joints in the pelvis-rooted tree: the parent of a joint is the nearest joint whose far side contains its own
  const kidsN = {}; for (const s of I.slots) kidsN[s] = 0;
  for (const s of I.slots) {
    let best = null;
    for (const t of I.slots) {
      if (t === s) continue;
      let inside = true; for (let b = 0; b < m.nbody; b++) if (far[s][b] && !far[t][b]) { inside = false; break; }
      if (!inside) continue;
      if (size[t] === size[s]) {
        if (m.jnt_bodyid[I.nat[t]] !== m.jnt_bodyid[I.nat[s]]) continue;
        if (!(inv[s] ? I.nat[t] > I.nat[s] : I.nat[t] < I.nat[s])) continue;
      }
      const key = [size[t], inv[t] ? I.nat[t] : -I.nat[t]];
      if (best === null || key[0] < best[0][0] || (key[0] === best[0][0] && key[1] < best[0][1])) best = [key, t];
    }
    if (best) kidsN[best[1]]++;
  }
  for (const s of I.slots) base[27 * s + 6] = kidsN[s] - 1;
  const motors = motorsOf(m, I), d = new mj.MjData(m);
  const De = Bd.bodyDesc(mj, m, d, { nat: I.jid, tr, q0n: spec.q0n, root: I.root, pelvis: pel, slotNames, baseDesc: base, motors, const: Object.assign({ REF_LEG: 0.7 }, ref.edit.const) });
  d.delete();
  const bodies = []; for (let s = 0; s < S; s++) bodies.push(tr.mask[s] ? m.jnt_bodyid[I.nat[s]] : -1);
  const path = (x) => { const p = [x]; while (p[p.length - 1] > 0) p.push(m.body_parentid[p[p.length - 1]]); return p; };
  const tree = new Array(S * S).fill(0);
  for (let a = 0; a < S; a++) for (let b = 0; b < S; b++) {
    if (!tr.mask[a] || !tr.mask[b]) continue;
    const pa = path(bodies[a]), pb = path(bodies[b]);
    for (let i = 0; i < pa.length; i++) { const k = pb.indexOf(pa[i]); if (k >= 0) { tree[a * S + b] = i + k; break; } }
  }
  const q0c = new Float32Array(S), skip = new Float32Array(S), al = new Float32Array(S), maskf = new Float32Array(S);
  for (let s = 0; s < S; s++) {
    const on = !!tr.mask[s];
    q0c[s] = on ? tr.sign[s] * (spec.q0n[tr.index[s]] - tr.offset[s]) : 0; skip[s] = on ? alpha[s] : 1; al[s] = on ? alpha[s] : 0; maskf[s] = on ? 1 : 0;
  }
  return { desc: De.desc, L: De.L, M: De.M, maskf, tree, q0c, skip, alpha: al };
}

// live_body_tables_v1.py: the arrays of the canonical zero pose from which the mass and motor columns follow
export function editTables(mj, m, I, spec, ref, L) {
  const tr = spec.tr, d = canonData(mj, m, I, spec), slotNames = []; for (const s of ref.edit.slots) slotNames[s.slot] = s.name;
  const nb = m.nbody, pel = I.tracked[0], slotOfJoint = new Map(I.slots.map((s) => [I.nat[s], s]));
  const group = new Array(nb).fill(null);
  for (let b = 0; b < nb; b++) {
    if (!isAnc(m, I.root, b)) continue;
    let k = b, own = null;
    while (k > 0) {
      let last = -1; for (let j = m.body_jntadr[k]; j >= 0 && j < m.body_jntadr[k] + m.body_jntnum[k]; j++) if (slotOfJoint.has(j)) last = j;
      if (last >= 0) { own = slotNames[slotOfJoint.get(last)]; break; }
      k = m.body_parentid[k];
    }
    group[b] = own === null || PART_GROUP[part(own)] === "torso" ? "torso" : (own.startsWith("left_") ? "left_" : "right_") + PART_GROUP[part(own)];
  }
  const Iw = [];
  for (let b = 0; b < nb; b++) { const R = Array.from(sub(d.ximat, b, 9)), di = sub(m.body_inertia, b, 3); Iw.push(...Bd.mm(Bd.mm(R, [di[0], 0, 0, 0, di[1], 0, 0, 0, di[2]]), Bd.tr(R))); }
  const motors = motorsOf(m, I), jointPart = new Array(spec.joints.length).fill(null), perSlot = [];
  let M = 0; for (let b = 0; b < nb; b++) if (isAnc(m, I.root, b)) M += m.body_mass[b];
  for (const s of I.slots) {
    const j = I.nat[s], bj = m.jnt_bodyid[j], inv = isAnc(m, bj, pel), sg = tr.sign[s] * (inv ? -1 : 1), far = [];
    for (let b = 0; b < nb; b++) if (isAnc(m, I.root, b) && (inv ? !isAnc(m, bj, b) : isAnc(m, bj, b))) far.push(b);
    jointPart[tr.index[s]] = part(slotNames[s]);
    const mo = motors[s];
    perSlot.push({ slot: s, name: slotNames[s], joint: tr.index[s], part: part(slotNames[s]), anchor: v3(d.xanchor, j), axis: v3(d.xaxis, j).map((x) => sg * x), far,
      tau: mo.tau, kp: mo.kp, kd: mo.kd, damp: mo.damp, arm: mo.arm });
  }
  const out = { body: spec.body, root: spec.root, pelvis: spec.tracked[0], nbody: nb, root_id: I.root, M, L, group, joint_part: jointPart, mass: Array.from(m.body_mass),
    inertia: Array.from(m.body_inertia), xipos: Array.from(d.xipos), Iw, slots: perSlot, const: Object.assign({}, ref.edit.const), rule: ref.edit.rule };
  d.delete();
  return out;
}

function geomPoints(m, d, g) {
  const p = v3(d.geom_xpos, g), R = Array.from(sub(d.geom_xmat, g, 9)), s = sub(m.geom_size, g, 3), t = m.geom_type[g], out = [];
  let e;
  if (t === GT.sphere) { for (const x of [-1, 1]) for (const y of [-1, 1]) for (const z of [-1, 1]) out.push([p[0] + x * s[0], p[1] + y * s[0], p[2] + z * s[0]]); return out; }
  if (t === GT.box || t === GT.ellipsoid) e = [s[0], s[1], s[2]];
  else if (t === GT.capsule || t === GT.cylinder) e = [s[0], s[0], s[1] + (t === GT.capsule ? s[0] : 0)];
  else throw new Error(`geom ${g}: type ${t} is not handled`);
  for (const x of [-1, 1]) for (const y of [-1, 1]) for (const z of [-1, 1]) { const w = Bd.mv(R, [x * e[0], y * e[1], z * e[2]]); out.push([p[0] + w[0], p[1] + w[1], p[2] + w[2]]); }
  return out;
}

// live_geom_tables_v1.py: what the page needs to rebuild the robot with other proportions, and the ids and measures
// its retargeting reads (tracked links, pelvis, limb lengths, foot box)
export function geomTables(mj, m, I, spec, ref, xml) {
  const tr = spec.tr, slotNames = []; for (const s of ref.edit.slots) slotNames[s.slot] = s.name;
  const tok = {}, template = modelXml(mj, m, { tok }).xml;
  if (spec.xmlCheck !== false && template.replace(/@([^@]+)@/g, (_, k) => fmt(tok[k])) !== xml) throw new Error("the filled template is not the MJCF of the live file");
  const d = canonData(mj, m, I, spec, false), nb = m.nbody, N = I.N;
  const R0 = sub(d.xmat, I.root, 9); for (let k = 0; k < 9; k++) if (Math.abs(R0[k] - (k % 4 === 0 ? 1 : 0)) > 1e-9) throw new Error("the root is rotated at qpos0");
  const depth = []; for (let b = 0; b < nb; b++) { let n = 0, k = b; while (k > 0) { n++; k = m.body_parentid[k]; } depth.push(n); }
  const slotOf = new Map(I.slots.map((s) => [I.nat[s], s])), owner = [];
  for (let b = 0; b < nb; b++) {
    let a = b, own = null;
    while (a > 0) {
      let last = -1; for (let j = m.body_jntadr[a]; j >= 0 && j < m.body_jntadr[a] + m.body_jntnum[a]; j++) if (slotOf.has(j)) last = j;
      if (last >= 0) { own = slotNames[slotOf.get(last)]; break; }
      a = m.body_parentid[a];
    }
    owner.push(own);
  }
  const robot = []; for (let b = 0; b < nb; b++) if (isAnc(m, I.root, b)) robot.push(b);
  const inRobot = new Set(robot);
  const group = (b) => { const s = owner[b]; return s === null || PART_GROUP[part(s)] === "torso" ? ["torso", ""] : [PART_GROUP[part(s)], s.startsWith("left_") ? "left_" : "right_"]; };
  const order = (a, b) => depth[m.jnt_bodyid[I.nat[a]]] - depth[m.jnt_bodyid[I.nat[b]]] || I.nat[a] - I.nat[b];
  const chain = (pre, grp) => I.slots.filter((s) => slotNames[s].startsWith(pre) && part(slotNames[s]) === grp).sort(order);
  const A = {}; for (const s of I.slots) A[s] = v3(d.xanchor, I.nat[s]);
  const sid = {}; for (const s of I.slots) sid[slotNames[s]] = s;
  const hands = { left_: I.tracked[10], right_: I.tracked[13] };
  const coll = (slot) => {
    const pts = [];
    for (let g = 0; g < m.ngeom; g++) { const b = m.geom_bodyid[g]; if (inRobot.has(b) && owner[b] === slotNames[slot] && collides(m, g)) pts.push(...geomPoints(m, d, g)); }
    return pts.length ? pts : null;
  };
  const endSlot = (side, grp) => I.slots.filter((s) => slotNames[s].startsWith(side) && part(slotNames[s]) === grp).sort(order).pop();
  const axes = {}, refm = {};
  for (const side of ["left_", "right_"]) {
    const hip0 = A[chain(side, "hip")[0]], sh0 = A[chain(side, "shoulder")[0]], knee = A[sid[side + "knee_joint"]], ank0 = A[chain(side, "ankle")[0]], elb = A[sid[side + "elbow_joint"]];
    const hand = v3(d.xpos, hands[side]);
    const seg = { thigh: [hip0, knee], shank: [knee, ank0], upper_arm: [sh0, elb], forearm_hand: [elb, hand] };
    axes[side] = {}; for (const k of Object.keys(seg)) axes[side][k] = unit(minus(seg[k][1], seg[k][0]));
    const thick = {};
    for (const [k, own] of [["thigh", chain(side, "hip").pop()], ["shank", sid[side + "knee_joint"]], ["upper_arm", chain(side, "shoulder").pop()], ["forearm_hand", sid[side + "elbow_joint"]]]) {
      const Pts = coll(own), a = seg[k][0], u = axes[side][k];
      thick[k] = Pts === null ? null : percentile(Pts.map((p) => { const r = minus(p, a), t = dot(r, u); return len([r[0] - t * u[0], r[1] - t * u[1], r[2] - t * u[2]]); }), 90);
    }
    const Pf = coll(endSlot(side, "ankle")) || [ank0], ext = (k) => Math.max(...Pf.map((p) => p[k])) - Math.min(...Pf.map((p) => p[k]));
    const lens = {}; for (const k of Object.keys(seg)) lens[k] = len(minus(seg[k][1], seg[k][0]));
    refm[side] = { len: lens, thick, foot: { len: ext(0), width: ext(1), height: ank0[2] - Math.min(...Pf.map((p) => p[2])) } };
  }
  const hipL = A[chain("left_", "hip")[0]], hipR = A[chain("right_", "hip")[0]], shL = A[chain("left_", "shoulder")[0]], shR = A[chain("right_", "shoulder")[0]];
  refm.leg = refm.left_.len.thigh + refm.left_.len.shank; refm.hip_w = Math.abs(hipL[1] - hipR[1]); refm.shoulder_w = Math.abs(shL[1] - shR[1]);
  refm.torso = 0.5 * (shL[2] + shR[2]) - 0.5 * (hipL[2] + hipR[2]);
  const gm = {}; for (const b of robot) { const [g, s] = group(b); gm[s + g] = (gm[s + g] || 0) + m.body_mass[b]; }
  refm.group_mass = gm;
  const bodies = [];
  for (let b = 0; b < nb; b++) {
    const [g, s] = inRobot.has(b) ? group(b) : [null, ""];
    bodies.push({ id: b, name: N.body(b), parent: m.body_parentid[b], robot: inRobot.has(b), group: g, side: s, R: Array.from(sub(d.xmat, b, 9)), iquat: Array.from(sub(m.body_iquat, b, 4)) });
  }
  const geoms = []; for (let g = 0; g < m.ngeom; g++) if (`g${g}.pos` in tok) geoms.push({ id: g, body: m.geom_bodyid[g], type: m.geom_type[g], R: Array.from(sub(d.geom_xmat, g, 9)) });
  const joints = []; for (let j = 0; j < m.njnt; j++) if (`j${j}.pos` in tok) joints.push({ id: j, body: m.jnt_bodyid[j] });
  const out = { body: spec.body, root: I.root, template, base: tok, bodies, geoms, joints, axes, ref: refm,
    first_hip: ["left_", "right_"].map((s) => m.jnt_bodyid[I.nat[chain(s, "hip")[0]]]), first_sh: ["left_", "right_"].map((s) => m.jnt_bodyid[I.nat[chain(s, "shoulder")[0]]]),
    geom_types: { sphere: GT.sphere, capsule: GT.capsule, cylinder: GT.cylinder, box: GT.box, ellipsoid: GT.ellipsoid, mesh: GT.mesh }, align_cos: Math.cos(Math.PI / 6),
    tracked: I.tracked.slice(), native_jid: I.jid.slice(), pelvis: I.tracked[0], kp_roles: KP_ROLES };
  d.delete();
  return out;
}

// Where the page's sliders stand for a robot as it was made: the body generator's coordinates (core.js targets(), the
// other way round), from the measures in its live file. Checked on the page's 15 robots: config.json base_coords.
// A measure the robot does not have (a wrist, say) and the three motor families, which only act as ratios, take 'like'.
export function baseCoords(live, laws, like) {
  const r = live.geom.ref, e = live.edit, g = r.group_mass, L = Math.log, c = Object.assign({}, like, { family_kp: 0, family_zeta: 0, family_armature: 0 });
  const set = (k, v) => { if (Number.isFinite(v)) c[k] = v; }, two = (f) => (f(r.left_) + f(r.right_)) / 2, law = (k, x) => laws[k].a + laws[k].b * L(x);
  const leg = two((x) => x.len.thigh + x.len.shank), mgl = e.M * 9.81 * leg;
  set("log_leg", L(leg)); set("log_share", L(two((x) => x.len.thigh) / leg)); set("res_mass", L(e.M) - law("mass", leg));
  set("res_torso", L(r.torso) - law("torso", leg)); set("res_upper_arm", L(two((x) => x.len.upper_arm)) - law("upper_arm", leg)); set("log_forearm", L(two((x) => x.len.forearm_hand)));
  set("log_hip_w", L(r.hip_w)); set("log_shoulder_w", L(r.shoulder_w));
  set("res_foot", L(two((x) => x.foot.len)) - law("foot", leg)); set("log_foot_w", L(two((x) => x.foot.width))); set("log_ankle_h", L(two((x) => x.foot.height)));
  for (const k of ["thigh", "shank", "upper_arm", "forearm"]) set("log_thick_" + k, L(two((x) => x.thick[k === "forearm" ? "forearm_hand" : k])));
  for (const k of ["thigh", "shank", "foot", "upper_arm", "forearm_hand"]) set("log_share_" + k, L((g["left_" + k] + g["right_" + k]) / 2 / g.torso));
  const tau = (p) => { const t = e.slots.filter((x) => x.part === p); return t.reduce((a, x) => a + L(x.tau), 0) / t.length; };
  set("res_torque_hip", tau("hip") - law("torque_hip", mgl)); set("res_torque_knee", tau("knee") - law("torque_knee", mgl));
  for (const k of ["ankle", "waist", "shoulder", "elbow", "wrist"]) set("log_torque_" + k, tau(k));
  return c;
}

export function kinDepth(m, tracked, root) {
  let best = 0;
  for (const b of tracked) { let n = 0, k = b; while (k !== root && k > 0) { n += m.body_jntnum[k]; k = m.body_parentid[k]; } best = Math.max(best, n); }
  return best;
}

// Everything of a live file from the compiled scene m (its MJCF: xml) and the joint map. dm: where the description is
// measured (default: the scene itself). The front end's graph is ref's: its depth is the tables' depth, and a robot
// with shorter chains leaves the deeper levels empty, as every robot's shorter limbs already do.
export function sceneTables(mj, m, xml, spec, ref, dm) {
  const I = sceneIds(mj, m, spec), tr = spec.tr, n = spec.joints.length;
  if (I.root !== I.tracked[0]) throw new Error("the root is not the pelvis link");
  const own = kinDepth(m, I.tracked, I.root), D = spec.depth || ref.frontend.depth;
  if (own > D) throw new Error(`kinematic depth ${own}: the graph takes ${D}`);
  const pt = policyTables(mj, dm || { model: m, I }, spec, ref), alpha = f32(ref.frontend.alpha), alphaN = new Array(n).fill(0);
  for (const s of I.slots) alphaN[tr.index[s]] = alpha[s];
  const T = Bd.kinTables(m, { tracked: I.tracked, nat: I.jid, tr, q0n: spec.q0n, depth: D }), C = new Float32Array([1, 0, 0, 0, 1, 0, 0, 0, 1]);
  const fe = { depth: D, roles: I.tracked.length, C: b64(C), d: b64(Float32Array.from(Bd.hipOffset(T, C))), q0: b64(pt.q0c), alpha: b64(pt.alpha), maskf: b64(pt.maskf),
    k_cols: Array.from(T.k_cols, Number) };
  for (const k of ["k_sign", "k_offset", "k_pos", "k_rot", "k_axis", "k_fpos", "k_frot"]) fe[k] = b64(T[k]);
  const shapes = { k_cols: [1, 14, D], k_sign: [1, 14, D], k_offset: [1, 14, D], k_pos: [1, 14, D, 3], k_rot: [1, 14, D, 3, 3], k_axis: [1, 14, D, 3], k_fpos: [1, 14, 3], k_frot: [1, 14, 3, 3],
    C: [1, 3, 3], d: [1, 3], q0: [1, S], alpha: [1, S], maskf: [1, S] };
  const live = { body: spec.body, joints: spec.joints.slice(), xml, qadr: I.jid.map((j) => m.jnt_qposadr[j]), vadr: I.jid.map((j) => m.jnt_dofadr[j]), cadr: I.jid.map((j) => I.act.get(j)),
    jnt_lo: I.jid.map((j) => m.jnt_range[2 * j]), jnt_hi: I.jid.map((j) => m.jnt_range[2 * j + 1]),
    tr: { index: tr.index.slice(), mask: tr.mask.slice(), sign: tr.sign.slice(), offset: tr.offset.slice() }, q0n: Array.from(spec.q0n), alpha_n: alphaN,
    policy: { desc: b64(pt.desc), maskf: b64(pt.maskf), tree_idx: pt.tree, skip_q0: b64(pt.q0c), skip_scale: b64(pt.skip) },
    frontend: fe, frontend_shapes: shapes, control_dt: 0.02, decimation: 4, hist: 10, goal_frames: 10, clips: [] };
  live.edit = editTables(mj, m, I, spec, ref, pt.L);
  live.geom = geomTables(mj, m, I, spec, ref, xml);
  return { live, info: { leg: pt.L, mass: pt.M, depth: own, hip_width: live.geom.ref.hip_w } };
}

// a reference of standing still in the start pose (the live loop needs one reference to start with)
export function standClip(spec, rootZ, frames = 100) {
  const n = spec.joints.length, tr = spec.tr, p = new Float32Array(3 * frames), R = new Float32Array(9 * frames), q = new Float32Array(S * frames);
  for (let f = 0; f < frames; f++) {
    p[3 * f + 2] = rootZ; R[9 * f] = 1; R[9 * f + 4] = 1; R[9 * f + 8] = 1;
    for (let s = 0; s < S; s++) if (tr.mask[s]) q[S * f + s] = tr.sign[s] * (spec.q0n[tr.index[s]] - tr.offset[s]);
  }
  const zero3 = b64(new Float32Array(3 * frames));
  return { clip: "stand", frames, ref_frames: frames, qpos0: [0, 0, rootZ, 1, 0, 0, 0].concat(Array.from(spec.q0n)), qvel0: new Array(6 + n).fill(0),
    ref_p: b64(p), ref_R: b64(R), ref_v: zero3, ref_w: zero3, ref_q: b64(q), ref_qd: b64(new Float32Array(S * frames)) };
}

// ------------------------------------------------------------------------------------------------- the joint map
// The 29 slots' axes in the zero pose of ref (world frame, root upright)
export function refAxes(mj, ref) {
  const m = mj.MjModel.from_xml_string(ref.xml), d = new mj.MjData(m);
  d.qpos.set(m.qpos0); mj.mj_forward(m, d);
  const jOfAdr = new Map(); for (let j = 0; j < m.njnt; j++) jOfAdr.set(m.jnt_qposadr[j], j);
  const axes = [], names_ = []; for (const s of ref.edit.slots) names_[s.slot] = s.name;
  for (let s = 0; s < S; s++) { const j = jOfAdr.get(ref.qadr[ref.tr.index[s]]); axes.push(unit(v3(d.xaxis, j).map((x) => x * ref.tr.sign[s]))); }
  // where the limbs point in that pose (tracked links: 1 hip, 2 knee, 3 foot, 8 shoulder, 9 elbow, 10 hand)
  const G = ref.geom.tracked, dir = (a, b) => unit(minus(v3(d.xpos, G[b]), v3(d.xpos, G[a])));
  const limbs = { thigh: dir(1, 2), shank: dir(2, 3), upper_arm: dir(8, 9), forearm: dir(9, 10) };
  d.delete(); m.delete();
  return { axes, names: names_, limbs };
}

function permutations(a, k) {
  const out = [], used = new Array(a.length).fill(false), cur = [];
  (function rec() { if (cur.length === k) { out.push(cur.slice()); return; } for (let i = 0; i < a.length; i++) if (!used[i]) { used[i] = true; cur.push(a[i]); rec(); cur.pop(); used[i] = false; } })();
  return out;
}
function combinations(a, k) {
  const out = [], cur = [];
  (function rec(start) { if (cur.length === k) { out.push(cur.slice()); return; } for (let i = start; i < a.length; i++) { cur.push(a[i]); rec(i + 1); cur.pop(); } })(0);
  return out;
}

// robotgen/adapt.py infer(): which hinge plays which of the 29 roles, by where it sits between the landmarks and by
// which way its axis points next to the reference robot's (two passes: the wrists after the arms are put in the
// reference robot's zero pose). m: the robot file's compiled model; lm: role -> { body, pos(world fn) }.
export function jointMap(mj, m, lm, standQ, RA) {
  const slotId = {}; RA.names.forEach((n, s) => { slotId[n] = s; });
  const d = new mj.MjData(m); d.qpos.set(standQ); mj.mj_forward(m, d);
  const pathBodies = (start, end) => { const ch = []; let cur = end; while (cur !== start && cur > 0) { ch.push(cur); cur = m.body_parentid[cur]; } if (cur !== start) throw new Error("not a descendant"); return ch.reverse(); };
  const collect = (start, end, includeEnd) => { let bs = pathBodies(start, end); if (!includeEnd) bs = bs.slice(0, -1); return [].concat(...bs.map((b) => hingesOf(m, b))); };
  const assign = (jids, slots, data) => {
    const native = {}, signs = {};
    if (!jids.length || !slots.length) return { native, signs };
    let bestScore = -1, bestPairs = [];
    const k = Math.min(jids.length, slots.length);
    for (const js of permutations(jids, k)) for (const ss of combinations(slots, k)) {
      let score = 0, valid = true; const pairs = [];
      for (let i = 0; i < k; i++) {
        const dt = dot(unit(v3(data.xaxis, js[i])), RA.axes[slotId[ss[i]]]);
        if (Math.abs(dt) < LIMITS.axis_cos) { valid = false; break; }
        score += Math.abs(dt); pairs.push([ss[i], js[i], dt >= 0 ? 1 : -1]);
      }
      if (valid && score > bestScore) { bestScore = score; bestPairs = pairs; }
    }
    for (const [slot, j, sg] of bestPairs) { native[slot] = j; if (sg < 0) signs[slot] = -1; }
    return { native, signs };
  };
  const B = (k) => lm[k].body, native = {}, signs = {}, clusters = [[collect(B("pelvis"), B("torso"), true), ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"]]];
  for (const sd of ["left", "right"]) {
    clusters.push([collect(B("pelvis"), B(sd + "_knee"), false), [`${sd}_hip_pitch_joint`, `${sd}_hip_roll_joint`, `${sd}_hip_yaw_joint`]], [hingesOf(m, B(sd + "_knee")), [`${sd}_knee_joint`]],
      [collect(B(sd + "_knee"), B(sd + "_foot"), true), [`${sd}_ankle_pitch_joint`, `${sd}_ankle_roll_joint`]]);
  }
  for (const sd of ["left", "right"]) clusters.push([collect(B("torso"), B(sd + "_elbow"), false), [`${sd}_shoulder_pitch_joint`, `${sd}_shoulder_roll_joint`, `${sd}_shoulder_yaw_joint`]], [hingesOf(m, B(sd + "_elbow")), [`${sd}_elbow_joint`]]);
  const candidates = {};
  for (const [jids, slots] of clusters) { const r = assign(jids, slots, d); Object.assign(native, r.native); Object.assign(signs, r.signs); for (const s of slots) candidates[s] = jids; }
  const offsets = {}, P = (k) => lm[k].pos(d);
  for (const [sd, lat] of [["left", 1], ["right", -1]]) {
    const uArm = unit(minus(P(sd + "_elbow"), P(sd + "_shoulder"))), uFore = unit(minus(P(sd + "_hand"), P(sd + "_elbow")));
    if (Math.abs(uArm[1]) > 0.7 && native[`${sd}_shoulder_roll_joint`] !== undefined) offsets[`${sd}_shoulder_roll_joint`] = Math.round(lat * Math.PI / 2 * 1e6) / 1e6;
    if (native[`${sd}_elbow_joint`] !== undefined && (uFore[2] < -0.7 || Math.abs(uFore[1]) > 0.7)) offsets[`${sd}_elbow_joint`] = Math.round(-Math.PI / 2 * 1e6) / 1e6;
  }
  const dc = new mj.MjData(m); dc.qpos.set(standQ);
  for (const slot of Object.keys(offsets)) {   // an offset is the joint's own angle at the canonical zero: it turns with the axis (as t1_29v2's right elbow: sign -1, offset +pi/2)
    offsets[slot] *= signs[slot] || 1;
    dc.qpos[m.jnt_qposadr[native[slot]]] += offsets[slot];
  }
  mj.mj_forward(m, dc);
  for (const sd of ["left", "right"]) {
    const jids = collect(B(sd + "_elbow"), B(sd + "_hand"), true), slots = [`${sd}_wrist_roll_joint`, `${sd}_wrist_pitch_joint`, `${sd}_wrist_yaw_joint`];
    const r = assign(jids, slots, dc); Object.assign(native, r.native); Object.assign(signs, r.signs); for (const s of slots) candidates[s] = jids;
  }
  d.delete(); dc.delete();
  return { native, signs, offsets, candidates };
}

// ------------------------------------------------------------------------------------------ what the viewer draws
// A primitive as a small triangle mesh in the geom's own frame (faces flat on a box, round elsewhere)
function primitiveMesh(type, size) {
  const V = [], F = [], N = 24, lat = 8, add = (x, y, z) => V.push(x, y, z) / 3 - 1;
  if (type === GT.box) {   // a box with its edges cut at 45 degrees: the cut catches the light (drawing only)
    const e = Array.from(size), c = Math.min(0.006, 0.22 * Math.min(...e)), i = e.map((x) => x - c), flat = (...q) => { const n = q.map((p) => add(...p)); for (let k = 1; k + 1 < n.length; k++) F.push(n[0], n[k], n[k + 1]); };
    const out = (q) => { const m = [0, 1, 2].map((k) => q.reduce((t, p) => t + p[k], 0)), u = minus(q[1], q[0]), w = minus(q[2], q[0]); const n = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]]; flat(...(dot(n, m) < 0 ? q.slice().reverse() : q)); };
    const at = (s, ax) => [0, 1, 2].map((k) => s[k] * (k === ax ? e[k] : i[k])), sg = [-1, 1];
    for (let ax = 0; ax < 3; ax++) {
      const u = (ax + 1) % 3, w = (ax + 2) % 3, S3 = (x, y, z) => { const o = [0, 0, 0]; o[ax] = x; o[u] = y; o[w] = z; return o; };
      for (const x of sg) out([[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([y, z]) => at(S3(x, y, z), ax)));          // the 6 faces
      for (const y of sg) for (const z of sg) out([at(S3(-1, y, z), u), at(S3(1, y, z), u), at(S3(1, y, z), w), at(S3(-1, y, z), w)]);   // the 12 edges
    }
    for (const x of sg) for (const y of sg) for (const z of sg) out([0, 1, 2].map((ax) => at([x, y, z], ax)));     // the 8 corners
    return { V, F };
  }
  // a surface of revolution about z: rings of N points at (radius, height), closed by poles
  const rings = [];
  let top, bottom;
  if (type === GT.sphere || type === GT.ellipsoid || type === GT.capsule) {
    const r = size[0], h = type === GT.capsule ? size[1] : 0, rz = type === GT.ellipsoid ? size[2] : r;
    top = h + rz; bottom = -h - rz;
    for (let i = 1; i <= lat; i++) { const t = (Math.PI / 2) * (1 - i / lat); rings.push([r * Math.cos(t), h + rz * Math.sin(t)]); }
    for (let i = type === GT.capsule ? 0 : 1; i < lat; i++) { const t = (Math.PI / 2) * (i / lat); rings.push([r * Math.cos(t), -h - rz * Math.sin(t)]); }
  } else if (type === GT.cylinder) {   // hard edges: each ring twice; the rims cut at 45 degrees
    const r = size[0], h = size[1], c = Math.min(0.005, 0.22 * Math.min(r, h)); top = h; bottom = -h;
    for (const q of [[r - c, h], [r, h - c], [r, c - h], [r - c, -h]]) rings.push(q, q);
  } else return null;
  const sy = type === GT.ellipsoid ? size[1] / size[0] : 1;
  const pt = add(0, 0, top), ring0 = [];
  rings.forEach(([r, z]) => { const ids = []; for (let k = 0; k < N; k++) { const a = (2 * Math.PI * k) / N; ids.push(add(r * Math.cos(a), sy * r * Math.sin(a), z)); } ring0.push(ids); });
  const pb = add(0, 0, bottom);
  for (let k = 0; k < N; k++) { const k1 = (k + 1) % N; F.push(pt, ring0[0][k], ring0[0][k1]); F.push(pb, ring0[ring0.length - 1][k1], ring0[ring0.length - 1][k]); }
  for (let i = 0; i + 1 < ring0.length; i++) for (let k = 0; k < N; k++) { const k1 = (k + 1) % N; F.push(ring0[i][k], ring0[i + 1][k], ring0[i + 1][k1], ring0[i][k], ring0[i + 1][k1], ring0[i][k1]); }
  return { V, F };
}
// A mesh of the file, in the geom's frame: its points split where two faces meet at more than 35 degrees, so that the
// viewer's averaged normals keep the edges sharp and the rest smooth.
function fileMesh(m, g) {
  const k = m.geom_dataid[g], va = m.mesh_vertadr[k], fa = m.mesh_faceadr[k], nf = m.mesh_facenum[k], cosC = Math.cos(35 * Math.PI / 180);
  const key = new Map(), P = [], weld = new Int32Array(m.mesh_vertnum[k]);
  for (let i = 0; i < weld.length; i++) { const p = v3(m.mesh_vert, va + i), h = p.map((x) => Math.round(x * 1e5)).join(); if (!key.has(h)) { key.set(h, P.length); P.push(p); } weld[i] = key.get(h); }
  const tri = [], nrm = [], at = P.map(() => []);
  for (let f = 0; f < nf; f++) {
    const t = [0, 1, 2].map((c) => weld[m.mesh_face[3 * (fa + f) + c]]), u = minus(P[t[1]], P[t[0]]), w = minus(P[t[2]], P[t[0]]);
    const n = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]]; if (!(len(n) > 1e-12)) continue;
    t.forEach((i) => at[i].push(tri.length)); tri.push(t); nrm.push(unit(n));
  }
  const V = [], F = new Array(3 * tri.length);
  at.forEach((faces, i) => {
    const left = new Set(faces);
    while (left.size) {   // the faces around this point that are joined by shallow angles share one copy of it
      const seed = left.values().next().value, todo = [seed], id = V.length / 3; left.delete(seed); V.push(...P[i]);
      while (todo.length) { const f = todo.pop(); F[3 * f + tri[f].indexOf(i)] = id; for (const h of Array.from(left)) if (dot(nrm[f], nrm[h]) > cosC) { left.delete(h); todo.push(h); } }
    }
  });
  return { V, F };
}
// The same with the normals MuJoCo holds (an OBJ file's own) and its texture coordinates, as plain arrays.
function modelledMesh(m, g) {
  const k = m.geom_dataid[g], va = m.mesh_vertadr[k], nv = m.mesh_vertnum[k], na = m.mesh_normaladr[k], fa = m.mesh_faceadr[k], nf = m.mesh_facenum[k], ta = m.mesh_texcoordadr[k];
  const idx = new Uint32Array(3 * nf), vn = new Map(), vnt = new Map(), pick = [];
  for (let c = 0; c < 3 * nf; c++) {
    const v = m.mesh_face[3 * fa + c], n = m.mesh_facenormal[3 * fa + c], t = ta >= 0 ? m.mesh_facetexcoord[3 * fa + c] : 0, a = v + n * nv;
    let i = vn.get(a); if (i === undefined) vn.set(a, i = vn.size);
    const b = i + t * 4194304; let j = vnt.get(b); if (j === undefined) { vnt.set(b, j = pick.length / 3); pick.push(v, n, t); }
    idx[c] = j;
  }
  const N = pick.length / 3, pos = new Float32Array(3 * N), nrm = new Float32Array(3 * N), uv = ta >= 0 ? new Float32Array(2 * N) : null;
  for (let j = 0; j < N; j++) {
    for (let x = 0; x < 3; x++) { pos[3 * j + x] = m.mesh_vert[3 * (va + pick[3 * j]) + x]; nrm[3 * j + x] = m.mesh_normal[3 * (na + pick[3 * j + 1]) + x]; }
    if (uv) for (let x = 0; x < 2; x++) uv[2 * j + x] = m.mesh_texcoord[2 * (ta + pick[3 * j + 2]) + x];
  }
  return { nv: N, nf, direct: { pos, nrm, uv, idx } };
}
// the lowest point of a primitive, world z, from its pose
function lowestZ(m, d, g) {
  const R = sub(d.geom_xmat, g, 9), s = sub(m.geom_size, g, 3), t = m.geom_type[g], z = d.geom_xpos[3 * g + 2];
  if (t === GT.sphere) return z - s[0];
  if (t === GT.capsule) return z - s[0] - s[1] * Math.abs(R[8]);
  if (t === GT.cylinder) return z - s[1] * Math.abs(R[8]) - s[0] * Math.sqrt(Math.max(0, 1 - R[8] * R[8]));
  if (t === GT.box) return z - Math.abs(R[6]) * s[0] - Math.abs(R[7]) * s[1] - Math.abs(R[8]) * s[2];
  if (t === GT.ellipsoid) return z - Math.hypot(R[6] * s[0], R[7] * s[1], R[8] * s[2]);
  if (t === GT.mesh) return z + meshZ(m, R, g)[0];
  return z;
}
function highestZ(m, d, g) { const z = d.geom_xpos[3 * g + 2]; return m.geom_type[g] === GT.mesh ? z + meshZ(m, sub(d.geom_xmat, g, 9), g)[1] : 2 * z - lowestZ(m, d, g); }
function meshZ(m, R, g) {
  let lo = Infinity, hi = -Infinity; const k = m.geom_dataid[g];
  for (let i = m.mesh_vertadr[k]; i < m.mesh_vertadr[k] + m.mesh_vertnum[k]; i++) { const z = R[6] * m.mesh_vert[3 * i] + R[7] * m.mesh_vert[3 * i + 1] + R[8] * m.mesh_vert[3 * i + 2]; lo = Math.min(lo, z); hi = Math.max(hi, z); }
  return [lo, hi];
}

// build_page_data_v1.py export_base, for a model whose shapes are primitives: body tree, joints, regions, the drawn
// geoms as meshes, key links, standing pose. Body i of the result is body i + 1 of the model.
export function drawModel(mj, m, id, tracked, standQ, textured = null) {
  const N = names(mj, m), nb = m.nbody - 1, parent = [], key = tracked.map((b) => b - 1);
  for (let i = 0; i < nb; i++) parent.push(m.body_parentid[i + 1] - 1);
  const path = (a, b) => { const o = []; let x = b; while (x !== a) { if (x < 0) throw new Error("landmark bodies are not on one chain"); o.push(x); x = parent[x]; } return o.reverse(); };
  const region = new Array(nb).fill(null), mainChild = new Array(nb).fill(-1), pel = key[0], tor = key[7], chains = [];
  region[pel] = "pelvis";
  for (const b of path(pel, tor)) region[b] = "torso";
  for (const [, kn, an] of [[1, 2, 3], [4, 5, 6]]) {
    const p1 = path(pel, key[kn]); for (const b of p1.slice(0, -1)) region[b] = "thigh";
    const p2 = path(key[kn], key[an]); region[key[kn]] = "shank"; for (const b of p2.slice(0, -1)) region[b] = "shank";
    region[key[an]] = "foot"; chains.push(p1.concat(p2));
  }
  for (const [, el, wr] of [[8, 9, 10], [11, 12, 13]]) {
    const p1 = path(tor, key[el]); for (const b of p1.slice(0, -1)) region[b] = "upper_arm";
    region[key[el]] = "forearm";
    const p2 = path(key[el], key[wr]); for (const b of p2) region[b] = "forearm";
    chains.push(p1.concat(p2));
  }
  for (const ch of chains) for (let i = 0; i + 1 < ch.length; i++) mainChild[ch[i]] = ch[i + 1];
  for (let i = 0; i < nb; i++) if (region[i] === null) region[i] = parent[i] >= 0 ? region[parent[i]] : "pelvis";
  const d = new mj.MjData(m); d.qpos.set(m.qpos0); mj.mj_forward(m, d);
  const rootR = Array.from(sub(d.xmat, tracked[0], 9)), bodies = [];
  for (let i = 0; i < nb; i++) {
    const b = i + 1, joints = [];
    for (let j = m.body_jntadr[b]; j >= 0 && j < m.body_jntadr[b] + m.body_jntnum[b]; j++) {
      const qa = m.jnt_qposadr[j];
      if (m.jnt_type[j] === FREE) joints.push({ type: "free", qadr: qa });
      else joints.push({ type: "hinge", qadr: qa, q0: m.qpos0[qa], name: N.joint(j), axis: v3(m.jnt_axis, j), pos: v3(m.jnt_pos, j) });
    }
    bodies.push({ name: N.body(b), parent: parent[i], pos: v3(m.body_pos, b), quat: Array.from(sub(m.body_quat, b, 4)), mass: m.body_mass[b], ipos: v3(m.body_ipos, b), region: region[i],
      main_child: mainChild[i], R0: Bd.mm(Bd.tr(rootR), Array.from(sub(d.xmat, b, 9))), joints });
  }
  // drawn: the geoms MuJoCo's own viewer shows by default (groups 0 to 2); a file that has none there is drawn whole
  const drawable = (g) => m.geom_bodyid[g] > 0 && (m.geom_type[g] in GNAME || m.geom_type[g] === GT.mesh) && m.geom_type[g] !== GT.plane;
  let shown = []; for (let g = 0; g < m.ngeom; g++) if (drawable(g) && m.geom_group[g] <= 2) shown.push(g);
  if (!shown.length) for (let g = 0; g < m.ngeom; g++) if (drawable(g)) shown.push(g);
  const meshes = [], geoms = [], ofFile = new Map(), r3 = (x) => Math.round(1000 * x) / 1000;
  for (const g of shown) {
    const isMesh = m.geom_type[g] === GT.mesh, k = isMesh ? m.geom_dataid[g] : -1;
    if (!isMesh || !ofFile.has(k)) {
      const pm = isMesh ? (textured ? null : fileMesh(m, g)) : primitiveMesh(m.geom_type[g], sub(m.geom_size, g, 3)); if (!pm && !isMesh) continue;
      if (!pm) meshes.push(modelledMesh(m, g));
      else meshes.push({ nv: pm.V.length / 3, nf: pm.F.length / 3, v: b64(Float32Array.from(pm.V)), f: b64(Uint16Array.from(pm.F)) });
      if (isMesh) ofFile.set(k, meshes.length - 1);
    }
    // a geom that names a material and has no colour of its own takes the material's
    const mat = m.geom_matid[g], own = Array.from(sub(m.geom_rgba, g, 4), r3), rgba = mat >= 0 && own.join() === "0.5,0.5,0.5,1" ? Array.from(sub(m.mat_rgba, mat, 4), r3) : own;
    const ge = { body: m.geom_bodyid[g] - 1, mesh: isMesh ? ofFile.get(k) : meshes.length - 1, pos: v3(m.geom_pos, g), quat: Array.from(sub(m.geom_quat, g, 4)), rgba };
    const surf = { alpha: Math.max(0.12, rgba[3]) }; rgba[3] = 1;
    if (mat >= 0) { if (m.mat_metallic && m.mat_metallic[mat] >= 0) surf.metal = r3(m.mat_metallic[mat]); if (m.mat_roughness && m.mat_roughness[mat] >= 0) surf.rough = r3(m.mat_roughness[mat]); if (m.mat_emission[mat] > 0) surf.glow = Math.min(1, r3(m.mat_emission[mat])); }
    if (mat >= 0 && textured) { const name = N.mat(mat); if (textured[name]) surf.tex = name; }
    if (surf.alpha < 1 || Object.keys(surf).length > 1) ge.surf = surf;
    geoms.push(ge);
  }
  d.qpos.set(standQ); mj.mj_forward(m, d);
  const drop = {}; let lowestAll = Infinity;
  for (const g of shown) lowestAll = Math.min(lowestAll, lowestZ(m, d, g));
  for (const an of [3, 6]) {
    let low = Infinity; for (const g of shown) if (isAnc(m, tracked[an], m.geom_bodyid[g])) low = Math.min(low, lowestZ(m, d, g));
    drop[String(key[an])] = d.xpos[3 * tracked[an] + 2] - (Number.isFinite(low) ? low : lowestAll);
  }
  let total = 0; for (let b = 1; b < m.nbody; b++) total += m.body_mass[b];
  d.delete();
  return { base: id, nq: m.nq, bodies, geoms, meshes,
    key: { pelvis: key[0], left: { hip: key[1], knee: key[2], ankle: key[3] }, right: { hip: key[4], knee: key[5], ankle: key[6] }, torso: key[7],
      left_arm: { shoulder: key[8], elbow: key[9], wrist: key[10] }, right_arm: { shoulder: key[11], elbow: key[12], wrist: key[13] } },
    textures: textured || undefined, q_stand: Array.from(standQ), sole_drop: drop, stand_lowest_z: lowestAll, total_mass: total };
}

// ---------------------------------------------------------------------------------------------- the file, checked
// text: the robot file. ref: the reference robot's live file. o: { id, laws (config.json laws, sliders: for the notes
// on what the policy was trained on) }. Returns { ok, errors, notes, facts, live, base }: errors stop the robot from
// being run; notes do not. Every message is one sentence.
// The page repairs what it can decide by itself, so that a file runs at the first try; each repair becomes a note.
// Overlaps in the standing pose: the two links no longer collide. The standing height: worked out from the soles.
// A missing or wrong keyframe: every joint at zero. A robot too weak to stand: stronger servos, in steps, up to 3.4 times.
export function readRobot(mj, text, ref, o = {}) {
  const fixed = []; let t = text, strength = 1, out;
  for (let k = 0; k < 8; k++) {
    out = checkRobot(mj, t, ref, Object.assign({}, o, { strength }));
    const r = out.repair;
    if (out.ok || !r) break;
    if (r.dropKey) { t = t.replace(/<keyframe[\s\S]*?<\/keyframe>/g, ""); fixed.push("Fixed for you: the keyframe did not fit the joints, so every joint stands at zero."); }
    else if (r.pairs) {
      const at = t.lastIndexOf("</mujoco>"); if (at < 0) break;
      t = t.slice(0, at) + "<contact>" + r.pairs.map(([a, b]) => `<exclude body1="${a}" body2="${b}"/>`).join("") + "</contact>\n" + t.slice(at);
      fixed.push(`Fixed for you: parts that overlap in the standing pose no longer collide with each other (${r.pairs.map((p) => p.join(" and ")).join(", ")}).`);
    } else if (r.stronger && strength < 3) strength *= 1.5;
    else break;
  }
  if (out.ok && strength > 1) fixed.push(`Fixed for you: the motors are ${strength.toFixed(1)} times as strong as in the file, so that the robot can stand.`);
  out.notes = fixed.concat(out.notes);
  out.title = ((String(text).match(/<mujoco\b[^>]*\bmodel\s*=\s*"([^"]*)"/) || [])[1] || "").replace(/_/g, " ").trim();   // what the file calls the robot
  return out;
}

// A zip file's entries as a Map from path to bytes.
export async function unzip(buffer) {
  const u8 = new Uint8Array(buffer), dv = new DataView(u8.buffer, u8.byteOffset, u8.byteLength), out = new Map(), dec = new TextDecoder();
  let e = u8.length - 22; while (e >= 0 && dv.getUint32(e, true) !== 0x06054b50) e--;
  if (e < 0) throw new Error("this is not a zip file");
  for (let k = dv.getUint16(e + 10, true), at = dv.getUint32(e + 16, true); k > 0; k--) {
    const method = dv.getUint16(at + 10, true), size = dv.getUint32(at + 20, true), n = dv.getUint16(at + 28, true), head = dv.getUint32(at + 42, true);
    const name = dec.decode(u8.subarray(at + 46, at + 46 + n)).replace(/\\/g, "/"); at += 46 + n + dv.getUint16(at + 30, true) + dv.getUint16(at + 32, true);
    if (name.endsWith("/") || /(^|\/)(\.|__MACOSX\/)/.test(name)) continue;
    const from = head + 30 + dv.getUint16(head + 26, true) + dv.getUint16(head + 28, true), raw = u8.subarray(from, from + size);
    if (method === 0) out.set(name, raw);
    else if (method === 8) out.set(name, new Uint8Array(await new Response(new Blob([raw]).stream().pipeThrough(new DecompressionStream("deflate-raw"))).arrayBuffer()));
    else throw new Error(`'${name}' is packed in a way this page cannot read`);
  }
  return out;
}
// The folder of a modelled robot: robot.xml, robot_meta.json (landmarks, standing pose), mesh and texture files.
// files: a Map from path to bytes. The meshes go to MuJoCo's in-memory file system; the textures only to the viewer.
let folders = 0;
export function readFolder(mj, files, ref, o = {}) {
  const bad = (s) => ({ ok: false, errors: [s], notes: [], facts: {} }), dec = new TextDecoder(), paths = Array.from(files.keys()).sort((a, b) => a.length - b.length);
  const xml = paths.find((f) => /(^|\/)robot\.xml$/i.test(f)) || paths.find((f) => /\.(xml|mjcf)$/i.test(f) && /<mujoco[\s>]/.test(dec.decode(files.get(f))));
  if (!xml) return bad("There is no robot.xml in it.");
  const dir = xml.slice(0, xml.lastIndexOf("/") + 1), metaPath = paths.find((f) => f === dir + "robot_meta.json");
  let text = dec.decode(files.get(xml)), meta = null;
  if (metaPath) try { meta = JSON.parse(dec.decode(files.get(metaPath))); } catch (e) { return bad("robot_meta.json is not valid JSON: " + String(e.message || e).slice(0, 200)); }
  const attr = (tag, name) => { const m = tag.match(new RegExp(`\\s${name}\\s*=\\s*["']([^"']*)["']`)); return m ? m[1] : ""; };
  const compiler = (text.match(/<compiler\b[^>]*>/) || [""])[0], where = (k) => { const d = attr(compiler, k) || attr(compiler, "assetdir"); return d ? d.replace(/\/*$/, "/") : ""; };
  const file = (d, f) => { const p = []; for (const x of (dir + d + f).split("/")) { if (x === "..") p.pop(); else if (x && x !== ".") p.push(x); } return files.get(p.join("/")); };
  // textures, by material: colour, occlusion-roughness-metal, normal
  const tex = {}, byMat = {};
  for (const [tag] of text.matchAll(/<texture\b[^>]*>/g)) if (attr(tag, "file")) tex[attr(tag, "name") || attr(tag, "file").replace(/\.[^.]*$/, "")] = file(where("texturedir"), attr(tag, "file"));
  for (const m of text.matchAll(/<material\b[^>]*?(?:\/>|>[\s\S]*?<\/material>)/g)) {
    const head = m[0].match(/<material\b[^>]*>/)[0], t = {}; if (tex[attr(head, "texture")]) t.rgb = tex[attr(head, "texture")];
    for (const [l] of m[0].matchAll(/<layer\b[^>]*>/g)) if (["rgb", "orm", "normal"].includes(attr(l, "role")) && tex[attr(l, "texture")]) t[attr(l, "role")] = tex[attr(l, "texture")];
    byMat[attr(head, "name")] = Object.keys(t).length ? t : null;
  }
  text = text.replace(/<layer\b[^>]*?(?:\/>|>\s*<\/layer>)/g, "").replace(/<texture\b[^>]*?(?:\/>|>\s*<\/texture>)/g, "").replace(/(<material\b[^>]*?)\stexture\s*=\s*"[^"]*"/g, "$1");
  // meshes
  const home = `/robot${++folders}`, made = [], FS = mj.FS, mk = (d) => { let p = ""; for (const x of d.split("/").filter(Boolean)) { p += "/" + x; if (!FS.analyzePath(p).exists) { FS.mkdir(p); made.push(p); } } };
  try {
    for (const [tag] of text.matchAll(/<mesh\b[^>]*>/g)) {
      const f = attr(tag, "file"); if (!f) continue;
      const d = where("meshdir"), bytes = file(d, f); if (!bytes) return bad(`The mesh file '${d + f}' that robot.xml names is missing.`);
      const path = `${home}/${d}${f}`; mk(path.slice(0, path.lastIndexOf("/"))); if (!FS.analyzePath(path).exists) { FS.writeFile(path, /\.obj$/i.test(f) ? dec.decode(bytes).replace(/^[og][ \t].*$/gm, "") : bytes); made.push(path);   // MuJoCo reads the first object of an OBJ only: without the names, the file is one object
      }
    }
    mk(home); made.push(home + "/robot.xml");
    return readRobot(mj, text, ref, Object.assign({}, o, { meta, textures: byMat, limits: { mesh_faces: 4e5, faces: 1.2e6 }, compile: (t) => { FS.writeFile(home + "/robot.xml", t); return mj.MjModel.from_xml_path(home + "/robot.xml"); } }));
  } finally {
    for (const p of made.reverse()) try { if (FS.isDir(FS.stat(p).mode)) FS.rmdir(p); else FS.unlink(p); } catch (e) { /* a file that was never written */ }
  }
}

function checkRobot(mj, text, ref, o = {}) {
  let repair = null;
  const LIM = Object.assign({}, LIMITS, o.limits), id = o.id || "yours", errors = [], notes = [], facts = {}, E = (s) => errors.push(s), W = (s) => notes.push(s);
  const done = (extra) => Object.assign({ ok: !errors.length, errors, notes, facts, repair }, extra || {});
  // 1. the text
  if (typeof text !== "string" || !/<mujoco[\s>]/.test(text)) { E("This is not a MuJoCo XML file: it has no <mujoco> element."); return done(); }
  if (text.length > LIMITS.bytes) { E(`The file is ${(text.length / 1e6).toFixed(1)} MB: the page reads up to ${LIMITS.bytes / 1e6} MB; use fewer triangles or fewer decimals.`); return done(); }
  if (/<include[\s>]/.test(text)) E("The file has an <include>: everything must be inside this one file.");
  const fileAttr = text.match(/<(mesh|texture|hfield|skin|model)\b[^>]*\bfile\s*=\s*"([^"]*)"/);
  if (fileAttr && !o.compile) E(`The file refers to another file (${fileAttr[1]} "${fileAttr[2]}"): only this one text file is read, so write a mesh's points and triangles into it (<mesh name="..." vertex="..." face="..."/>) and use plain colours.`);
  if (errors.length) return done();
  // 2. MuJoCo compiles it
  // drawn meshes weigh nothing: MuJoCo need not work out their volume (it refuses open or thin ones)
  text = text.replace(/<mesh\b(?![^>]*\sinertia\s*=)/g, '<mesh inertia="shell"');
  let A;
  try { A = o.compile ? o.compile(text) : mj.MjModel.from_xml_string(text); } catch (e) {
    if (/<keyframe/.test(text) && /keyframe|qpos/i.test(String((e && e.message) || e))) repair = { dropKey: true };
    E("MuJoCo cannot compile the file: " + String((e && e.message) || e).replace(/^MuJoCo Error:\s*/i, "").replace(/\s+/g, " ").trim().slice(0, 300)); return done();
  }
  const N = names(mj, A), bname = (b) => `'${N.body(b)}'`, jname = (j) => `'${N.joint(j)}'`;
  try {
    // 3. structure
    if (A.nhfield) E("The file has a height field: it is not read.");
    for (let k = 0; k < A.nmesh; k++) if (A.mesh_facenum[k] > LIM.mesh_faces) E(`One mesh has ${A.mesh_facenum[k]} triangles: at most ${LIM.mesh_faces} each.`);
    { let drawn = 0, hit = 0;
      for (let g = 0; g < A.ngeom; g++) if (A.geom_type[g] === GT.mesh) { drawn += A.mesh_facenum[A.geom_dataid[g]]; if (collides(A, g)) { hit++; A.geom_contype[g] = 0; A.geom_conaffinity[g] = 0; } }
      if (drawn > LIM.faces) E(`The meshes have ${drawn} triangles in all: at most ${LIM.faces}.`);
      if (hit) W(`Fixed for you: ${hit} mesh${hit > 1 ? "es are" : " is"} drawn only; simple shapes do the colliding.`); }
    if (A.neq || A.ntendon || A.npair) E(`Equality constraints, tendons and explicit contact pairs are not supported (found ${A.neq}, ${A.ntendon}, ${A.npair}).`);
    const top = []; for (let b = 1; b < A.nbody; b++) if (A.body_parentid[b] === 0) top.push(b);
    if (top.length !== 1) { E(`The world must hold exactly one body, the pelvis; this file has ${top.length} (${top.map(bname).join(", ") || "none"}).`); return done(); }
    const root = top[0];
    if (A.body_jntnum[root] !== 1 || A.jnt_type[A.body_jntadr[root]] !== FREE) E(`The root body ${bname(root)} must have exactly one free joint (<freejoint/>) and no other joint.`);
    let floors = 0;
    for (let g = 0; g < A.ngeom; g++) {
      if (A.geom_bodyid[g] === 0) { floors++; continue; }
      if (A.geom_type[g] !== GT.mesh && (!(A.geom_type[g] in GNAME) || A.geom_type[g] === GT.plane)) E(`Geom '${N.geom(g) || g}' on body ${bname(A.geom_bodyid[g])} is not a box, capsule, sphere, cylinder, ellipsoid or mesh.`);
    }
    if (floors) W("What the file attaches to the world (a floor, say) is ignored: the page has its own floor.");
    const hinges = [], seen = new Set();
    for (let b = 1; b < A.nbody; b++) {
      if (!N.body(b)) E(`A body ${A.body_parentid[b] ? "under '" + N.body(A.body_parentid[b]) + "'" : "under the world"} has no name: name every body.`);
      else if (/["<>&]/.test(N.body(b))) E(`The name of body ${bname(b)} has a character that cannot be written back (", <, > or &).`);
      if (b === root) continue;
      const n = A.body_jntnum[b];
      for (let j = A.body_jntadr[b]; j >= 0 && j < A.body_jntadr[b] + n; j++) {
        if (A.jnt_type[j] !== HINGE) E(`Joint ${jname(j)} on body ${bname(b)} is a ${["free", "ball", "slide"][A.jnt_type[j]]} joint: every joint below the pelvis must be a hinge.`);
        else hinges.push(j);
      }
      if (n > 1) E(`Body ${bname(b)} has ${n} joints: give each moving body exactly one hinge (put a second axis on a massless-looking link of its own, with a small real mass).`);
    }
    if (!hinges.length) { E("The robot has no hinge joints."); return done(); }
    for (const j of hinges) {
      const lo = A.jnt_range[2 * j], hi = A.jnt_range[2 * j + 1];
      if (!A.jnt_limited[j] || !(hi > lo)) { A.jnt_limited[j] = 1; A.jnt_range[2 * j] = -2.6; A.jnt_range[2 * j + 1] = 2.6; W(`Fixed for you: joint ${jname(j)} had no range.`); }
      if (!N.joint(j)) E(`The hinge on body ${bname(A.jnt_bodyid[j])} has no name: name every joint.`);
      else if (/["<>&]/.test(N.joint(j))) E(`The name of joint ${jname(j)} has a character that cannot be written back (", <, > or &).`);
      else if (seen.has("servo_" + N.joint(j))) E(`Joint ${jname(j)} is named like a servo of another joint: rename it.`);
      seen.add(N.joint(j));
    }
    // 4. one position servo per hinge
    const ng = A.nu ? A.actuator_gainprm.length / A.nu : 10, nbias = A.nu ? A.actuator_biasprm.length / A.nu : 10, servo = new Map();
    for (let a = 0; a < A.nu; a++) {
      const j = A.actuator_trnid[2 * a], kp = A.actuator_gainprm[a * ng], b0 = A.actuator_biasprm[a * nbias], b1 = A.actuator_biasprm[a * nbias + 1], b2 = A.actuator_biasprm[a * nbias + 2];
      const an = `'${N.act(a) || a}'`;
      if (A.actuator_trntype[a] !== 0 || !hinges.includes(j)) { E(`Actuator ${an} does not drive a hinge of the robot.`); continue; }
      if (A.actuator_dyntype[a] !== 0 || A.actuator_gaintype[a] !== 0 || A.actuator_biastype[a] !== 1 || Math.abs(b0) > 1e-9 || Math.abs(b1 + kp) > 1e-6 * Math.max(1, Math.abs(kp))) {
        E(`Actuator ${an} on joint ${jname(j)} is not a position servo: use <position joint="..." kp="..." kv="..." forcerange="-T T"/>.`); continue;
      }
      if (servo.has(j)) { E(`Joint ${jname(j)} has two actuators: one position servo per hinge.`); continue; }
      servo.set(j, a);
      if (o.strength > 1) {   /* a stronger servo: stiffness, damping and torque limit together */
        A.actuator_gainprm[a * ng] *= o.strength; A.actuator_biasprm[a * nbias + 1] *= o.strength; A.actuator_biasprm[a * nbias + 2] *= o.strength;
        A.actuator_forcerange[2 * a] *= o.strength; A.actuator_forcerange[2 * a + 1] *= o.strength;
      }
      if (!(kp > 0)) E(`Actuator ${an} on joint ${jname(j)}: kp is ${kp}, it must be positive.`);
      if (!(-b2 + A.dof_damping[A.jnt_dofadr[j]] > 0)) E(`Joint ${jname(j)} has no damping at all: give its servo a kv (about 5 % of kp).`);
      if (!A.actuator_forcelimited[a] || !(A.actuator_forcerange[2 * a + 1] > 0) || Math.abs(A.actuator_forcerange[2 * a] + A.actuator_forcerange[2 * a + 1]) > 1e-6 * A.actuator_forcerange[2 * a + 1]) {
        E(`Actuator ${an} on joint ${jname(j)} has no symmetric force range: give it forcerange="-T T" with T the torque limit in N m.`);
      }
      if (Math.abs(A.actuator_gear[a * (A.actuator_gear.length / A.nu)] - 1) > 1e-9) E(`Actuator ${an} on joint ${jname(j)} has gear ${A.actuator_gear[a * (A.actuator_gear.length / A.nu)]}: leave gear at 1.`);
    }
    for (const j of hinges) if (!servo.has(j) && N.joint(j)) E(`Joint ${jname(j)} has no position servo: add <position joint="${N.joint(j)}" kp="..." kv="..." forcerange="-T T"/>.`);
    // 5. landmarks
    const siteId = {}; for (let s = 0; s < A.nsite; s++) siteId[N.site(s)] = s;
    const lm = {};
    for (const r of ROLES.concat(OPTIONAL)) {
      const s = siteId["lm_" + r];
      const told = o.meta && o.meta.landmarks && o.meta.landmarks[r];
      if (s === undefined && told) {   // robot_meta.json: a body, and a point in its frame
        const b = N.bodyId(typeof told === "string" ? told : told.body), p = (told.local_pos || told.pos || [0, 0, 0]).map(Number);
        if (b < 1) { E(`Landmark '${r}' of robot_meta.json names a body that is not in robot.xml: '${typeof told === "string" ? told : told.body}'.`); continue; }
        lm[r] = { body: b, pos: (d) => { const x = v3(d.xpos, b), R = sub(d.xmat, b, 9); return [0, 1, 2].map((i) => x[i] + R[3 * i] * p[0] + R[3 * i + 1] * p[1] + R[3 * i + 2] * p[2]); } };
        continue;
      }
      if (s === undefined) { if (ROLES.includes(r)) E(`Landmark site 'lm_${r}' is missing: put <site name="lm_${r}" .../> on the body that is the robot's ${r.replace(/_/g, " ")}.`); continue; }
      lm[r] = { site: s, body: A.site_bodyid[s], pos: (d) => v3(d.site_xpos, s) };
      if (lm[r].body === 0) E(`Landmark site 'lm_${r}' is attached to the world, not to a body of the robot.`);
    }
    // 6. the standing pose
    let keyId = -1; for (let k = 0; k < A.nkey; k++) if (N.key(k) === "stand") keyId = k;
    if (keyId < 0 && !o.meta) W("Fixed for you: the file has no keyframe 'stand', so every joint stands at zero.");
    if (errors.length) return done();
    if (lm.pelvis.body !== root) { E(`The root body must be the pelvis: site 'lm_pelvis' is on body ${bname(lm.pelvis.body)}, the free joint on ${bname(root)}.`); return done(); }
    const standQ = Float64Array.from(keyId < 0 ? A.qpos0 : A.key_qpos.subarray(keyId * A.nq, keyId * A.nq + A.nq)), fa = A.jnt_qposadr[A.body_jntadr[root]];
    if (keyId < 0 && o.meta) {   // robot_meta.json: the standing height and angles
      if (o.meta.standing_root_z > 0) standQ[fa + 2] = o.meta.standing_root_z;
      const q = o.meta.standing_qpos || {}; for (const j of Array.isArray(o.meta.joints) ? o.meta.joints : []) if (j && j.name && !(j.name in q)) q[j.name] = j.neutral_qpos || 0;
      for (const j of hinges) if (Number.isFinite(q[N.joint(j)])) standQ[A.jnt_qposadr[j]] = q[N.joint(j)];
    }
    const qn = Math.hypot(standQ[fa + 3], standQ[fa + 4], standQ[fa + 5], standQ[fa + 6]) || 1;
    if (Math.abs(Math.abs(standQ[fa + 3] / qn) - 1) > 1e-6) E(`The keyframe 'stand' turns the pelvis (quaternion ${Array.from(standQ.subarray(fa + 3, fa + 7), (x) => +x.toFixed(3)).join(" ")}): it must be 1 0 0 0, the robot upright and facing +x.`);
    standQ.set([1, 0, 0, 0], fa + 3); standQ[fa] = 0; standQ[fa + 1] = 0;
    for (const j of hinges) {
      const q = standQ[A.jnt_qposadr[j]], lo = A.jnt_range[2 * j], hi = A.jnt_range[2 * j + 1];
      if (q < lo - 1e-9 || q > hi + 1e-9) E(`The keyframe 'stand' puts joint ${jname(j)} at ${q.toFixed(3)} rad, outside its range ${lo.toFixed(3)} to ${hi.toFixed(3)}.`);
    }
    const below = [["pelvis", "torso"]];
    for (const sd of ["left", "right"]) below.push(["pelvis", sd + "_hip"], [sd + "_hip", sd + "_knee"], [sd + "_knee", sd + "_foot"], ["torso", sd + "_shoulder"], [sd + "_shoulder", sd + "_elbow"], [sd + "_elbow", sd + "_hand"]);
    for (const [a, b] of below) if (!isAnc(A, lm[a].body, lm[b].body)) E(`Landmark 'lm_${b}' (body ${bname(lm[b].body)}) must be on the same body as 'lm_${a}' (body ${bname(lm[a].body)}) or below it in the body tree.`);
    if (errors.length) return done();
    const ds = new mj.MjData(A); ds.qpos.set(standQ); mj.mj_forward(A, ds);
    { // the standing height, worked out from the shapes: the lowest one touches the floor
      let low = Infinity; for (let g = 0; g < A.ngeom; g++) if (A.geom_bodyid[g] > 0 && collides(A, g)) low = Math.min(low, lowestZ(A, ds, g));
      if (Number.isFinite(low) && Math.abs(low) > LIMITS.floor_m) { W(`Fixed for you: the robot stood ${cm(Math.abs(low))} ${low > 0 ? "above" : "in"} the floor.`); standQ[fa + 2] -= low; ds.qpos.set(standQ); mj.mj_forward(A, ds); }
    }
    const P = (k) => lm[k].pos(ds);
    // 7. which way the robot faces: x forward, y to its left, z up
    if (!(P("left_hip")[1] > P("right_hip")[1] && P("left_shoulder")[1] > P("right_shoulder")[1])) {
      E(`Left and right are swapped, or the robot does not face +x: 'lm_left_hip' is at y = ${P("left_hip")[1].toFixed(3)} m and 'lm_right_hip' at y = ${P("right_hip")[1].toFixed(3)} m (the robot's left is +y).`);
    }
    for (const sd of ["left", "right"]) if (!(P(sd + "_foot")[2] < P(sd + "_knee")[2] && P(sd + "_knee")[2] < P(sd + "_hip")[2] && P("pelvis")[2] < P("torso")[2] + 1e-9)) {
      E(`In the standing pose the ${sd} leg is not below the pelvis (z of hip, knee, foot: ${P(sd + "_hip")[2].toFixed(2)}, ${P(sd + "_knee")[2].toFixed(2)}, ${P(sd + "_foot")[2].toFixed(2)} m): z must point up.`);
    }
    if (errors.length) { ds.delete(); return done(); }
    // 8. the joint map
    const RA = o.refAxes || refAxes(mj, ref), map = jointMap(mj, A, lm, standQ, RA);
    const need = [];
    for (const sd of ["left", "right"]) need.push([sd + " hip", [`${sd}_hip_pitch_joint`, `${sd}_hip_roll_joint`, `${sd}_hip_yaw_joint`], `the pelvis and 'lm_${sd}_knee'`], [sd + " knee", [`${sd}_knee_joint`], `the body of 'lm_${sd}_knee'`],
      [sd + " ankle", [`${sd}_ankle_pitch_joint`, `${sd}_ankle_roll_joint`], `'lm_${sd}_knee' and 'lm_${sd}_foot'`], [sd + " shoulder", [`${sd}_shoulder_pitch_joint`, `${sd}_shoulder_roll_joint`, `${sd}_shoulder_yaw_joint`], `the torso and 'lm_${sd}_elbow'`],
      [sd + " elbow", [`${sd}_elbow_joint`], `the body of 'lm_${sd}_elbow'`]);
    for (const [what, slots, where] of need) {
      if (slots.some((s) => map.native[s] !== undefined)) continue;
      const cand = map.candidates[slots[0]] || [];
      if (!cand.length) E(`The ${what} has no hinge: there is none ${where.startsWith("the body") ? "on " + where : "between " + where}.`);
      else E(`The ${what} joint was not recognised: none of the hinges ${where.startsWith("the body") ? "on " + where : "between " + where} (${cand.map(jname).join(", ")}) turns about a pitch (y), roll (x) or yaw (z) axis within ${Math.round(Math.acos(LIMITS.axis_cos) * 180 / Math.PI)} degrees when the robot stands.`);
    }
    if (errors.length) { ds.delete(); return done(); }
    const joints = hinges.map((j) => N.joint(j)), nOf = new Map(hinges.map((j, i) => [j, i]));
    const tr = { index: [], mask: [], sign: [], offset: [] };
    RA.names.forEach((sn) => { const j = map.native[sn]; tr.index.push(j === undefined ? 0 : nOf.get(j)); tr.mask.push(j === undefined ? 0 : 1); tr.sign.push(map.signs[sn] || 1); tr.offset.push(map.offsets[sn] || 0); });
    const used = new Set(Object.values(map.native)), held = hinges.filter((j) => !used.has(j)), unmapped = RA.names.filter((sn) => map.native[sn] === undefined);
    const q0n = hinges.map((j) => standQ[A.jnt_qposadr[j]]);
    facts.joints = joints.length; facts.mapped = used.size; facts.held = held.map((j) => N.joint(j)); facts.unmapped_roles = unmapped;
    facts.map = {}; RA.names.forEach((sn) => { if (map.native[sn] !== undefined) facts.map[sn] = { joint: N.joint(map.native[sn]), sign: map.signs[sn] || 1, offset: map.offsets[sn] || 0 }; });
    if (held.length) W(`${held.length} joint${held.length > 1 ? "s have" : " has"} no role in the policy and ${held.length > 1 ? "are" : "is"} held at the standing angle: ${held.map(jname).join(", ")}.`);
    if (unmapped.length) W(`${unmapped.length} of the policy's 29 joint roles have no joint on this robot: ${unmapped.map((s) => s.replace(/_joint$/, "")).join(", ")}.`);
    if (!map.native["left_hip_roll_joint"] || !map.native["right_hip_roll_joint"]) notes.push("It has no hip roll joint on each side, so it cannot shift its weight sideways and will fall in many motions: add a hinge along x at each hip.");
    // 9. the limbs in the reference robot's zero pose (mapped joints at their offsets): legs and upper arms down, forearms forward
    {
      const dz = new mj.MjData(A); dz.qpos.set(standQ);
      RA.names.forEach((sn) => { const j = map.native[sn]; if (j !== undefined) dz.qpos[A.jnt_qposadr[j]] = map.offsets[sn] || 0; });
      mj.mj_forward(A, dz);
      const Pz = (k) => lm[k].pos(dz), ang = (a, b) => Math.acos(Math.max(-1, Math.min(1, dot(a, b)))) * 180 / Math.PI;
      facts.zero_pose_deg = {};
      for (const sd of ["left", "right"]) for (const [limb, a, b, say] of [["thigh", "_hip", "_knee", "hang straight down"], ["shank", "_knee", "_foot", "hang straight down"],
        ["upper_arm", "_shoulder", "_elbow", "hang straight down or point straight out to the side"], ["forearm", "_elbow", "_hand", "hang straight down, point straight out to the side or straight forward"]]) {
        const g = ang(unit(minus(Pz(sd + b), Pz(sd + a))), RA.limbs[limb]);
        facts.zero_pose_deg[`${sd}_${limb}`] = +g.toFixed(1);
        if (g > (/arm/.test(limb) ? LIMITS.arm_deg : LIMITS.pose_deg)) E(`The ${sd} ${limb.replace("_", " ")} is ${g.toFixed(0)} degrees off where the motions expect it when all joint angles are zero: at zero angles it must ${say} (the line from 'lm_${sd}${a}' to 'lm_${sd}${b}').`);
      }
      dz.delete();
    }
    // 10. depth
    const depth = kinDepth(A, ROLES.map((r) => lm[r].body), root); facts.depth = depth;
    if (depth > LIMITS.depth) {
      let worst = "", n = 0; for (const r of ROLES) { const k = kinDepth(A, [lm[r].body], root); if (k > n) { n = k; worst = r; } }
      E(`Kinematic depth ${depth}: there are ${depth} hinges between the pelvis and 'lm_${worst}', this page supports up to ${LIMITS.depth}.`);
    }
    // 11. collision shapes, mass
    for (const sd of ["left", "right"]) {
      let has = false; for (let g = 0; g < A.ngeom; g++) if (collides(A, g) && isAnc(A, lm[sd + "_foot"].body, A.geom_bodyid[g])) has = true;
      if (!has) E(`The ${sd} foot has no collision shape: body ${bname(lm[sd + "_foot"].body)} needs a geom that collides (a flat box for the sole).`);
    }
    let total = 0; for (let b = 1; b < A.nbody; b++) total += A.body_mass[b];
    let topZ = -Infinity, lowZ = Infinity; for (let g = 0; g < A.ngeom; g++) if (A.geom_bodyid[g] > 0) { topZ = Math.max(topZ, highestZ(A, ds, g)); lowZ = Math.min(lowZ, lowestZ(A, ds, g)); }
    facts.mass_kg = +total.toFixed(2); facts.height_m = +(topZ - Math.min(lowZ, 0)).toFixed(3);
    ds.delete();
    if (errors.length) return done();
    // 12. the page's scene, its tables
    const spec = { body: id, joints, tr, q0n, root: "robot/" + N.body(root), tracked: ROLES.map((r) => "robot/" + N.body(lm[r].body)), depth: o.depth };
    const first = modelXml(mj, A, { scene: true }).xml, m1 = mj.MjModel.from_xml_string(first), xml = modelXml(mj, m1).xml, m2 = mj.MjModel.from_xml_string(xml);
    m1.delete();
    if (modelXml(mj, m2).xml !== xml) throw new Error("the scene's MJCF does not reproduce itself");
    const IA = { N, jid: hinges, slots: [], nat: {}, root, tracked: ROLES.map((r) => lm[r].body), act: servo };
    for (let s = 0; s < S; s++) if (tr.mask[s]) { IA.slots.push(s); IA.nat[s] = hinges[tr.index[s]]; }
    const { live, info } = sceneTables(mj, m2, xml, spec, ref, { model: A, I: IA });
    live.clips.push(standClip(spec, standQ[fa + 2]));
    Object.assign(facts, { leg_m: +info.leg.toFixed(3), hip_width_m: +info.hip_width.toFixed(3) });
    // 13. the standing pose on the page's floor
    const I2 = sceneIds(mj, m2, spec), N2 = I2.N, d2 = new mj.MjData(m2);
    const setStand = () => { mj.mj_resetData(m2, d2); d2.qpos.set([0, 0, standQ[fa + 2], 1, 0, 0, 0]); I2.jid.forEach((j, i) => { d2.qpos[m2.jnt_qposadr[j]] = q0n[i]; d2.ctrl[I2.act.get(j)] = q0n[i]; }); mj.mj_forward(m2, d2); };
    setStand();
    const feet = {}; let lowest = { z: Infinity, b: -1 };
    for (let g = 0; g < m2.ngeom; g++) {
      const b = m2.geom_bodyid[g]; if (!isAnc(m2, I2.root, b)) continue;
      const z = lowestZ(m2, d2, g); if (z < lowest.z) lowest = { z, b };
      for (const [sd, r] of [["left", 3], ["right", 6]]) if (isAnc(m2, I2.tracked[r], b)) feet[sd] = Math.min(feet[sd] === undefined ? Infinity : feet[sd], z);
    }
    facts.sole_z_m = { left: +feet.left.toFixed(4), right: +feet.right.toFixed(4) };
    for (const sd of ["left", "right"]) if (Math.abs(feet[sd]) > LIMITS.foot_m) {
      E(`The ${sd} foot's lowest collision point is ${cm(Math.abs(feet[sd]))} ${feet[sd] > 0 ? "above" : "below"} the floor in the standing pose: change the pelvis height in the keyframe 'stand' by ${feet[sd] > 0 ? "-" : "+"}${Math.abs(feet[sd]).toFixed(3)} m (the soles must be at z = 0).`);
    }
    if (lowest.z < Math.min(feet.left, feet.right) - 1e-6 && lowest.z < -LIMITS.floor_m) E(`Body '${N2.body(lowest.b).replace(/^robot\//, "")}' reaches ${cm(-lowest.z)} below the floor in the standing pose.`);
    const pairs = new Map(), pairNames = new Map();
    for (let i = 0; i < d2.ncon; i++) {
      const c = d2.contact.get(i); if (m2.geom_type[c.geom1] === GT.plane || m2.geom_type[c.geom2] === GT.plane) continue;
      const k = [N2.body(m2.geom_bodyid[c.geom1]), N2.body(m2.geom_bodyid[c.geom2])].map((x) => x.replace(/^robot\//, "")).join("' and '");
      pairs.set(k, Math.min(pairs.get(k) || 0, c.dist));
      pairNames.set(k, k.split("' and '"));
    }
    facts.self_contacts = pairs.size;
    if (pairs.size) repair = { pairs: Array.from(pairNames.values()) };
    for (const [k, dist] of pairs) E(`The collision shapes of '${k}' overlap by ${cm(-dist)} in the standing pose: shrink or move one of them, or add <contact><exclude body1="..." body2="..."/></contact> if these two links can never really touch.`);
    // 14. three seconds on its own servos (the page's physics: 5 ms steps), targets = the standing pose
    if (!errors.length) {
      const pelvis = I2.tracked[0], torso = I2.tracked[7], p0 = v3(d2.xpos, pelvis), steps = Math.round(LIMITS.stand_s / SCENE.timestep);
      let drop = 0, drift = 0, tilt = 0, when = null, why = "";
      for (let k = 0; k < steps; k++) {
        mj.mj_step(m2, d2);
        const z = d2.xpos[3 * pelvis + 2];
        if (!Number.isFinite(z)) { when = (k + 1) * SCENE.timestep; why = "the simulation blows up (not a number)"; break; }
        drop = Math.max(drop, p0[2] - z); drift = Math.max(drift, Math.hypot(d2.xpos[3 * pelvis] - p0[0], d2.xpos[3 * pelvis + 1] - p0[1]));
        tilt = Math.max(tilt, Math.acos(Math.max(-1, Math.min(1, d2.xmat[9 * torso + 8]))) * 180 / Math.PI);
        if (when === null && (drop >= LIMITS.drop_m || drift >= LIMITS.drift_m || tilt >= LIMITS.tilt_deg)) {
          when = (k + 1) * SCENE.timestep;
          why = drop >= LIMITS.drop_m ? `its pelvis has sunk ${cm(LIMITS.drop_m)}` : drift >= LIMITS.drift_m ? `its pelvis has moved ${cm(LIMITS.drift_m)} sideways` : `its torso leans ${LIMITS.tilt_deg} degrees`;
        }
      }
      facts.stand = { pelvis_drop_m: +drop.toFixed(4), drift_m: +drift.toFixed(4), torso_tilt_deg: +tilt.toFixed(2) };
      if (when !== null) repair = { stronger: true };
      if (when !== null) E(`The robot does not stand on its own servos: ${when.toFixed(2)} s after it is released in the standing pose ${why} (after ${LIMITS.stand_s} s: sunk ${cm(drop)}, moved ${cm(drift)}, leaning ${tilt.toFixed(0)} degrees; allowed ${cm(LIMITS.drop_m)}, ${cm(LIMITS.drift_m)}, ${LIMITS.tilt_deg} degrees).`);
    }
    d2.delete();
    // 15. next to the bodies the policy was trained on (notes only)
    if (o.cfg && o.cfg.laws && o.cfg.sliders) {
      const sl = {}; for (const s of o.cfg.sliders) sl[s.id] = s;
      const L = info.leg, band = (law, x, res) => [Math.exp(law.a + law.b * Math.log(x) + res.lo), Math.exp(law.a + law.b * Math.log(x) + res.hi)];
      if (sl.log_leg && (L < Math.exp(sl.log_leg.lo) || L > Math.exp(sl.log_leg.hi))) W(`Leg length ${L.toFixed(2)} m (hip to ankle) is outside what the policy was trained on (${Math.exp(sl.log_leg.lo).toFixed(2)} to ${Math.exp(sl.log_leg.hi).toFixed(2)} m).`);
      if (sl.res_mass) { const [a, b] = band(o.cfg.laws.mass, L, sl.res_mass); if (total < a || total > b) W(`Total mass ${total.toFixed(1)} kg is outside what the training bodies with ${L.toFixed(2)} m legs weighed (${a.toFixed(0)} to ${b.toFixed(0)} kg).`); }
      const tq = (grp) => { const xs = live.edit.slots.filter((s) => s.part === grp).map((s) => s.tau); return xs.length ? Math.max(...xs) : null; };
      for (const [grp, lawK, resK] of [["hip", "torque_hip", "res_torque_hip"], ["knee", "torque_knee", "res_torque_knee"]]) {
        const t = tq(grp); if (t === null || !sl[resK]) continue;
        const [a, b] = band(o.cfg.laws[lawK], total * 9.81 * L, sl[resK]);
        facts[`${grp}_torque_nm`] = t;
        if (t < a || t > b) W(`The ${grp} torque limit ${t.toFixed(0)} N m is outside what training bodies of this weight and leg length had (${a.toFixed(0)} to ${b.toFixed(0)} N m).`);
      }
    }
    if (errors.length) { m2.delete(); return done(); }
    const base = drawModel(mj, A, id, ROLES.map((r) => lm[r].body), (() => { const q = Float64Array.from(standQ); q[fa + 2] = standQ[fa + 2]; return q; })(), o.textures || null);
    m2.delete();
    return done({ live, base, coords: o.cfg ? baseCoords(live, o.cfg.laws, o.cfg.base_coords[ref.body]) : null });
  } catch (e) {
    E("The file could not be converted: " + String((e && e.message) || e).slice(0, 300));
    return done();
  } finally { A.delete(); }
}
