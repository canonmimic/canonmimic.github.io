/* core.js: the arithmetic of the build-your-own-robot viewer, with no drawing and no page access, so that it can be
   checked outside a browser (scripts/demo_v1/check_core_v1.js).
   - targets(): physical quantities from the body generator's 30 coordinates (same formulas as sampler_v15r1.py)
   - bodyScales(): how each link of the base is stretched for the preview (an approximation of the converter)
   - fk(): forward kinematics of the exported model, same order of operations as build_page_data_v1.py own_fk() */
(function (root) {
  'use strict';
  var G = 9.81;

  function bytes(s) {
    var bin = (typeof atob === 'function') ? atob(s) : Buffer.from(s, 'base64').toString('binary');
    var u = new Uint8Array(bin.length);
    for (var i = 0; i < bin.length; i++) u[i] = bin.charCodeAt(i);
    return u;
  }
  function f32(s) { return new Float32Array(bytes(s).buffer); }
  function i16(s) { return new Int16Array(bytes(s).buffer); }
  function u16(s) { return new Uint16Array(bytes(s).buffer); }

  function targets(c, laws) {
    var leg = Math.exp(c.log_leg), share = Math.exp(c.log_share);
    function law(k) { return Math.exp(laws[k].a + laws[k].b * Math.log(leg) + c['res_' + k]); }
    var t = {
      leg: leg, share: share, len_thigh: share * leg, len_shank: (1 - share) * leg,
      mass: law('mass'), torso: law('torso'), upper_arm: law('upper_arm'), foot: law('foot'),
      hip_w: Math.exp(c.log_hip_w), shoulder_w: Math.exp(c.log_shoulder_w), foot_w: Math.exp(c.log_foot_w),
      ankle_h: Math.exp(c.log_ankle_h), forearm: Math.exp(c.log_forearm),
      thick_thigh: Math.exp(c.log_thick_thigh), thick_shank: Math.exp(c.log_thick_shank),
      thick_upper_arm: Math.exp(c.log_thick_upper_arm), thick_forearm: Math.exp(c.log_thick_forearm)
    };
    var mgl = t.mass * G * leg;
    t.torque_hip = Math.exp(laws.torque_hip.a + laws.torque_hip.b * Math.log(mgl) + c.res_torque_hip);
    t.torque_knee = Math.exp(laws.torque_knee.a + laws.torque_knee.b * Math.log(mgl) + c.res_torque_knee);
    ['ankle', 'waist', 'shoulder', 'elbow', 'wrist'].forEach(function (g) { t['torque_' + g] = Math.exp(c['log_torque_' + g]); });
    var r = {}, sum = 0;
    ['thigh', 'shank', 'foot', 'upper_arm', 'forearm_hand'].forEach(function (k) { r[k] = Math.exp(c['log_share_' + k]); sum += r[k]; });
    var T = t.mass / (1 + 2 * sum);
    t.group_mass = { torso: T, thigh: r.thigh * T, shank: r.shank * T, foot: r.foot * T, upper_arm: r.upper_arm * T, forearm_hand: r.forearm_hand * T };
    t.kp_x = Math.exp(c.family_kp); t.zeta_x = Math.exp(c.family_zeta); t.armature_x = Math.exp(c.family_armature);
    return t;
  }

  /* Ratios of the changed body to the base's own body, per region of the robot. */
  function regionRatios(t, t0) {
    return {
      thigh: { l: t.len_thigh / t0.len_thigh, w: t.thick_thigh / t0.thick_thigh },
      shank: { l: t.len_shank / t0.len_shank, w: t.thick_shank / t0.thick_shank },
      upper_arm: { l: t.upper_arm / t0.upper_arm, w: t.thick_upper_arm / t0.thick_upper_arm },
      forearm: { l: t.forearm / t0.forearm, w: t.thick_forearm / t0.thick_forearm },
      foot: { x: t.foot / t0.foot, y: t.foot_w / t0.foot_w, z: t.ankle_h / t0.ankle_h },
      torso: { x: 1, y: t.shoulder_w / t0.shoulder_w, z: t.torso / t0.torso },
      pelvis: { x: 1, y: t.hip_w / t0.hip_w, z: 1 },
      mass: {
        pelvis: t.group_mass.torso / t0.group_mass.torso, torso: t.group_mass.torso / t0.group_mass.torso,
        thigh: t.group_mass.thigh / t0.group_mass.thigh, shank: t.group_mass.shank / t0.group_mass.shank,
        foot: t.group_mass.foot / t0.group_mass.foot, upper_arm: t.group_mass.upper_arm / t0.group_mass.upper_arm,
        forearm: t.group_mass.forearm_hand / t0.group_mass.forearm_hand
      }
    };
  }

  /* One 3x3 matrix (row-major, 9 numbers) per body, in that body's own frame. Limb links stretch along the
     direction to the next link on the limb and thicken across it; foot, torso and pelvis stretch along the robot's
     forward / sideways / up axes. */
  function bodyScales(model, rr) {
    var out = [], bodies = model.bodies;
    for (var i = 0; i < bodies.length; i++) {
      var b = bodies[i], r = b.region, S;
      if (r === 'thigh' || r === 'shank' || r === 'upper_arm' || r === 'forearm') {
        var l = rr[r].l, w = rr[r].w, d = null;
        if (b.main_child >= 0) {
          var p = bodies[b.main_child].pos, n = Math.sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
          if (n > 0.03) d = [p[0] / n, p[1] / n, p[2] / n];
        }
        if (d) {
          S = [w + (l - w) * d[0] * d[0], (l - w) * d[0] * d[1], (l - w) * d[0] * d[2],
               (l - w) * d[1] * d[0], w + (l - w) * d[1] * d[1], (l - w) * d[1] * d[2],
               (l - w) * d[2] * d[0], (l - w) * d[2] * d[1], w + (l - w) * d[2] * d[2]];
        } else {
          var u = (b.main_child >= 0) ? w : Math.sqrt(l * w);
          S = [u, 0, 0, 0, u, 0, 0, 0, u];
        }
      } else {
        var D = rr[r] || { x: 1, y: 1, z: 1 }, R = b.R0, dd = [D.x, D.y, D.z];
        S = [0, 0, 0, 0, 0, 0, 0, 0, 0];           /* S = R0^T diag(D) R0 */
        for (var a = 0; a < 3; a++) for (var c2 = 0; c2 < 3; c2++) {
          var s = 0;
          for (var k = 0; k < 3; k++) s += R[k * 3 + a] * dd[k] * R[k * 3 + c2];
          S[a * 3 + c2] = s;
        }
      }
      out.push(S);
    }
    return out;
  }

  function mv(M, v) {
    return [M[0] * v[0] + M[1] * v[1] + M[2] * v[2], M[3] * v[0] + M[4] * v[1] + M[5] * v[2], M[6] * v[0] + M[7] * v[1] + M[8] * v[2]];
  }
  function mm(A, B) {
    var C = new Array(9);
    for (var i = 0; i < 3; i++) for (var j = 0; j < 3; j++) C[i * 3 + j] = A[i * 3] * B[j] + A[i * 3 + 1] * B[3 + j] + A[i * 3 + 2] * B[6 + j];
    return C;
  }
  function quatMat(q) {
    var w = q[0], x = q[1], y = q[2], z = q[3];
    var n = Math.sqrt(w * w + x * x + y * y + z * z) || 1; w /= n; x /= n; y /= n; z /= n;
    return [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
            2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
            2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
  }
  function axisMat(ax, ang) {
    var c = Math.cos(ang), s = Math.sin(ang), t = 1 - c, x = ax[0], y = ax[1], z = ax[2];
    return [t * x * x + c, t * x * y - s * z, t * x * z + s * y,
            t * x * y + s * z, t * y * y + c, t * y * z - s * x,
            t * x * z - s * y, t * y * z + s * x, t * z * z + c];
  }

  /* qpos: array of length nq. scales: bodyScales() or null. Returns world position P[i] and rotation R[i] per body. */
  function fk(model, qpos, scales) {
    var bodies = model.bodies, P = [], R = [];
    for (var i = 0; i < bodies.length; i++) {
      var b = bodies[i], p, r;
      if (b.parent < 0) { p = b.pos.slice(); r = quatMat(b.quat); }
      else {
        var off = scales ? mv(scales[b.parent], b.pos) : b.pos;
        var o = mv(R[b.parent], off);
        p = [P[b.parent][0] + o[0], P[b.parent][1] + o[1], P[b.parent][2] + o[2]];
        r = mm(R[b.parent], quatMat(b.quat));
      }
      for (var j = 0; j < b.joints.length; j++) {
        var jt = b.joints[j];
        if (jt.type === 'free') {
          p = [qpos[jt.qadr], qpos[jt.qadr + 1], qpos[jt.qadr + 2]];
          r = quatMat([qpos[jt.qadr + 3], qpos[jt.qadr + 4], qpos[jt.qadr + 5], qpos[jt.qadr + 6]]);
        } else {
          var rj = axisMat(jt.axis, qpos[jt.qadr] - jt.q0);
          var an = scales ? mv(scales[i], jt.pos) : jt.pos;
          var ra = mv(rj, an);
          var sh = mv(r, [an[0] - ra[0], an[1] - ra[1], an[2] - ra[2]]);
          p = [p[0] + sh[0], p[1] + sh[1], p[2] + sh[2]];
          r = mm(r, rj);
        }
      }
      P.push(p); R.push(r);
    }
    return { P: P, R: R };
  }

  /* Frame f of a decoded rollout as a qpos array. */
  function frameQpos(clip, nq, qScale, f, out) {
    out = out || new Array(nq);
    var w = nq - 3;
    out[0] = clip.rootArr[f * 3]; out[1] = clip.rootArr[f * 3 + 1]; out[2] = clip.rootArr[f * 3 + 2];
    for (var k = 0; k < w; k++) out[3 + k] = clip.restArr[f * w + k] / qScale;
    return out;
  }

  /* Height to add to the root so that the lower sole touches the floor, standing. */
  function floorShift(model, pose, rr) {
    var low = Infinity, ids = [model.key.left.ankle, model.key.right.ankle];
    for (var i = 0; i < 2; i++) {
      var z = pose.P[ids[i]][2] - model.sole_drop[String(ids[i])] * rr.foot.z;
      if (z < low) low = z;
    }
    return -low;
  }

  var api = { f32: f32, i16: i16, u16: u16, targets: targets, regionRatios: regionRatios, bodyScales: bodyScales, fk: fk,
              frameQpos: frameQpos, floorShift: floorShift, mv: mv, mm: mm, quatMat: quatMat };
  if (typeof module !== 'undefined' && module.exports) module.exports = api; else root.Core = api;
})(typeof window !== 'undefined' ? window : this);
