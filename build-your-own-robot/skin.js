/* skin.js (chat demo, 2026-12-08): the shells of a robot with changed proportions, as one space warp for the whole
   robot in its standing pose. A port of scripts/demo_render_v1/skin_warp_v3.py (chat render), which the offline
   videos use, with one addition (thickness).

   Why not stretch every link by itself: a shell does not only cover its own link (the chest plate reaches over the
   waist, a hip cover over the top of the thigh). Two neighbouring links stretched by their own rules disagree where
   their shells overlap: steps and gaps.

   Method. The base robot and the changed body stand in the same pose, link frames turned the same way in both.
   Joint j sits at P_j on the base and at P_j + D_j on the changed body. A bone is the segment from a link's joint to
   a child link's joint. For a point x and a bone b = (p -> c), with t the place along the bone, clamped to [0, 1]:
       f_b(x) = D_p + s_b(t) (D_c - D_p) + (sigma_b - 1) (x's offset from the bone's axis)
   s_b: 0 in a rigid zone at the start, 1 in a rigid zone at the end, a ramp between. So near a joint every bone
   that touches it says the same thing: move by D_j, keep the shape. sigma_b: how much thicker the link of that bone
   is drawn (the thickness sliders; 1 on the trunk). This term is not in skin_warp_v3.py.
       x' = x + sum_b w_b f_b(x) / sum_b w_b,   w_b = 1 / (dist(x, bone b)^2 + EPS^2)^2
   Which bones a link listens to: a trunk link (root up to every branching point) to the trunk bones within TREE
   links and to no bone inside a limb; a limb link to the bones of its own limb plus the trunk bones within TREE
   links. The last link of a limb (hand, foot, head) is not warped, and a small part (bounding box under SMALL) is
   shifted as a whole: the caller does both.

   Indices: links 0..n-1, parent -1 for the root (the Python original keeps 0 for the world). */
(function (root) {
  'use strict';
  var R0 = 0.045, MIN_STRETCH = 0.35, EDGE = 0.15, EPS = 0.01, TREE = 4, SMALL = 0.08;

  function ramp(t) {
    var e = EDGE, k = 1 / (1 - e);
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    return t < e ? 0.5 * k * t * t / e : t > 1 - e ? 1 - 0.5 * k * (1 - t) * (1 - t) / e : k * (t - 0.5 * e);
  }

  /* parent: link parent ids (-1: root), jointed: the link has a joint of its own (a welded link counts as its parent) */
  function structure(parent, jointed) {
    var n = parent.length, i, k, owner = [], sk = [], own = [], kids = {}, size = {}, trunk = [], limb = [], leaf = [];
    for (i = 0; i < n; i++) owner[i] = (!jointed[i] && parent[i] >= 0) ? owner[parent[i]] : i;   /* parents come first */
    for (i = 0; i < n; i++) { sk[i] = -1; trunk[i] = false; limb[i] = -1; leaf[i] = false; }
    for (i = 0; i < n; i++) if (owner[i] === i) { sk[i] = parent[i] >= 0 ? owner[parent[i]] : -1; own.push(i); kids[i] = []; size[i] = 1; }
    own.forEach(function (c) { if (sk[c] >= 0) kids[sk[c]].push(c); });
    for (k = own.length - 1; k >= 0; k--) { i = own[k]; if (sk[i] >= 0) size[sk[i]] += size[i]; }
    own.forEach(function (c) {
      var big = 0; kids[c].forEach(function (x) { if (size[x] >= 3) big++; });
      if (sk[c] < 0 || big >= 2) { var x = c; while (x >= 0) { trunk[x] = true; x = sk[x]; } }
    });
    own.forEach(function (c) { if (!trunk[c]) limb[c] = trunk[sk[c]] ? c : limb[sk[c]]; });
    own.forEach(function (c) { leaf[c] = !trunk[c] && kids[c].length === 0; });
    /* distances in the skeleton tree, between jointed links */
    var adj = {}, tdist = {};
    own.forEach(function (c) { adj[c] = kids[c].slice(); if (sk[c] >= 0) adj[c].push(sk[c]); });
    own.forEach(function (s) {
      var d = {}; d[s] = 0; var q = [s];
      while (q.length) { var u = q.shift(); adj[u].forEach(function (v) { if (d[v] === undefined) { d[v] = d[u] + 1; q.push(v); } }); }
      tdist[s] = d;
    });
    return { owner: owner, sk: sk, trunk: trunk, limb: limb, leaf: leaf, tdist: tdist, own: own };
  }

  /* P, D: per link [x, y, z] (place of its joint on the base, and how far it moves); sigma: per link, how much
     thicker the link is drawn across its bone (optional). One bone per jointed link, from its skeleton parent. */
  function makeBones(st, P, D, sigma) {
    var b = { p: [], c: [], A: [], u: [], L: [], r: [], Dp: [], Dd: [], sg: [], clamped: 0 };
    st.own.forEach(function (c) {
      var p = st.sk[c] < 0 ? c : st.sk[c], A = P[p], B = P[c];
      var dx = B[0] - A[0], dy = B[1] - A[1], dz = B[2] - A[2], L = Math.sqrt(dx * dx + dy * dy + dz * dz);
      var u = L > 1e-6 ? [dx / L, dy / L, dz / L] : [0, 0, 0];
      var Dd = [D[c][0] - D[p][0], D[c][1] - D[p][1], D[c][2] - D[p][2]];
      var Lg = L + Dd[0] * u[0] + Dd[1] * u[1] + Dd[2] * u[2], r = Math.min(R0, 0.3 * L);
      if (Lg < L) { var rmax = (Lg - MIN_STRETCH * L) / (2 * (1 - MIN_STRETCH)); if (rmax < r) { b.clamped++; r = Math.max(0, rmax); } }
      b.p.push(p); b.c.push(c); b.A.push(A); b.u.push(u); b.L.push(L); b.r.push(r); b.Dp.push(D[p]); b.Dd.push(Dd);
      b.sg.push(sigma && !st.trunk[p] && L > 1e-6 ? sigma[p] : 1);
    });
    return b;
  }

  function boneSet(link, bones, st) {
    var o = st.owner[link], td = st.tdist[o], out = [], i;
    for (i = 0; i < bones.p.length; i++) {
      var p = bones.p[i], c = bones.c[i], near = td[p] !== undefined && td[c] !== undefined && td[p] <= TREE && td[c] <= TREE;
      if (st.trunk[o] ? (st.trunk[p] && near) : ((st.limb[p] === st.limb[o] && !st.trunk[p]) || (st.trunk[p] && near))) out.push(i);
    }
    return out;
  }

  /* x: Float32Array / Float64Array of n points (x, y, z) in the base robot's standing pose; J: bone indices.
     Returns their places on the changed body (standing pose), same length. */
  function warp(x, J, bones) {
    var n = x.length / 3, out = new Float64Array(x.length), nb = J.length, i, k;
    var A = [], U = [], L = [], Rr = [], Dp = [], Dd = [], Sg = [];
    for (k = 0; k < nb; k++) { var j = J[k]; A.push(bones.A[j]); U.push(bones.u[j]); L.push(bones.L[j]); Rr.push(bones.r[j]); Dp.push(bones.Dp[j]); Dd.push(bones.Dd[j]); Sg.push(bones.sg[j] - 1); }
    for (i = 0; i < n; i++) {
      var px = x[3 * i], py = x[3 * i + 1], pz = x[3 * i + 2], sw = 0, ox = 0, oy = 0, oz = 0;
      for (k = 0; k < nb; k++) {
        var a = A[k], u = U[k], rx = px - a[0], ry = py - a[1], rz = pz - a[2];
        var al = rx * u[0] + ry * u[1] + rz * u[2], l = L[k], ac = al < 0 ? 0 : al > l ? l : al;
        var ex = rx - ac * u[0], ey = ry - ac * u[1], ez = rz - ac * u[2];
        var d2 = ex * ex + ey * ey + ez * ez + EPS * EPS, w = 1 / (d2 * d2);
        var s = l > 1e-6 ? ramp((ac - Rr[k]) / Math.max(l - 2 * Rr[k], 1e-9)) : 1, g = Sg[k];
        ox += w * (Dp[k][0] + s * Dd[k][0] + g * (rx - al * u[0]));
        oy += w * (Dp[k][1] + s * Dd[k][1] + g * (ry - al * u[1]));
        oz += w * (Dp[k][2] + s * Dd[k][2] + g * (rz - al * u[2]));
        sw += w;
      }
      if (sw > 0) { ox /= sw; oy /= sw; oz /= sw; }
      out[3 * i] = px + ox; out[3 * i + 1] = py + oy; out[3 * i + 2] = pz + oz;
    }
    return out;
  }

  var api = { structure: structure, makeBones: makeBones, boneSet: boneSet, warp: warp, ramp: ramp, SMALL: SMALL };
  if (typeof module !== 'undefined' && module.exports) module.exports = api; else root.Skin = api;
})(typeof window !== 'undefined' ? window : this);
