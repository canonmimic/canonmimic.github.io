/* app.js: drawing and controls of the build-your-own-robot viewer. The arithmetic lives in core.js. */
(function () {
  'use strict';
  var $ = function (id) { return document.getElementById(id); };
  var S = { cfg: null, base: null, model: null, roll: null, coords: null, t0: null, motion: null, mode: 'preview',
            frame: 0, playing: false, speed: 1, showMass: false, cache: {}, hold: 0, acc: 0, last: 0, loading: 0,
            live: { index: null, mods: null, engines: {}, engine: null, loading: false, busy: false, acc: 0, hold: 0, buf: [], alpha: 0 },
            smooth: !/[?&]smooth=0/.test(location.search), avoid: !/[?&]avoid=0/.test(location.search), heavy: /[?&]heavy=2/.test(location.search) ? 2 : /[?&]heavy=0/.test(location.search) ? 0 : 1, heavyHeld: 0 };   /* smooth: poses between two simulation steps are interpolated for the screen */
  var T = {};                       /* three.js objects */
  var cam = { az: 0.7, el: 0.18, dist: 4.2, zoom: 1, target: null, drag: null };
  var reduce = window.matchMedia && window.matchMedia('(prefers-reduced-motion: reduce)').matches;
  /* SOFT: the quiet way into live simulation (tried on a separate page, made the default on the owner's yes, 2026-12-09
     12:4x EST: "就这样挺不错的"): the recording plays with no loading veil, a small chip on the stage shows the download,
     then counts down to the end of the recording with a Start now button; live simulation starts there (or at the next
     motion picked) with a one-line notice, and a small standing label says "Live simulation in your browser". The
     earlier way, a veil over the stage while loading and an immediate switch, is kept (owner: "原本的这个方案你保留"):
     ?load=veil, or window.BYOR_LOAD = 'veil' before app.js. */
  var SOFT = !(window.BYOR_LOAD === 'veil' || /[?&]load=veil/.test(location.search));
  /* SPLIT: one viewer and one editor (owner's collaborator, 2026-12-09: "两个窗口 一个viewer一个editor……一个调model
     一个调motion"). The viewer is the 3D view, a status line and the playback bar, with nothing over the robot; the
     editor has two tabs, Body (robot, recipe, body parts and sliders) and Motion (kind, motion, display options). On a
     phone the viewer and the tab bar stay at the top of the screen and the tab's controls scroll below them. Trial:
     window.BYOR_LAYOUT = 'split' or ?layout=split; ?layout=classic the earlier layout. */
  /* the tracking-error plot under the stage: off on the public page (owner 2026-12-10: its labels overlap at some
     sizes and devices; not shown until that is done well). ?trace=1 shows it (our own checks). */
  var TRACE = /[?&]trace=1/.test(location.search);
  var SPLIT = !/[?&]layout=classic/.test(location.search) && (window.BYOR_LAYOUT === 'split' || /[?&]layout=split/.test(location.search));
  /* The body is edited part by part, as in a game's character creator: a part has its sliders, the links it lights up
     on the robot, and where the camera looks while it is open (fy: height as a share of the root's, dist in metres).
     A slider that no part lists goes to the part named for its group, so a new slider still shows. */
  var PARTS = [
    { id: 'legs', label: 'Legs', icon: 'M9 3v8l-1 9h3M15 3v8l1 9h-3', regions: ['thigh', 'shank'], fy: 0.55, dist: 3.7,
      sliders: ['log_leg', 'log_share', 'log_thick_thigh', 'log_thick_shank'], hint: 'Leg length also moves torso height, arm and foot length, total mass and the hip and knee torque limits: the body generator ties them.' },
    { id: 'torso', label: 'Hips and torso', icon: 'M6 5h12l-2 12H8zM9 17v3M15 17v3', regions: ['pelvis', 'torso'], fy: 1.0, dist: 3.7, group: 'geometry',
      sliders: ['log_hip_w', 'log_shoulder_w', 'res_torso'], hint: 'How far apart the legs and the arms are mounted, and how tall the torso is.' },
    { id: 'arms', label: 'Arms', icon: 'M6 4c4 0 5 3 5 6l-2 9M18 4c-4 0-5 3-5 6l2 9', regions: ['upper_arm', 'forearm'], fy: 1.0, dist: 3.9,
      sliders: ['res_upper_arm', 'log_forearm', 'log_thick_upper_arm', 'log_thick_forearm'], hint: 'The hand stretches with the forearm.' },
    { id: 'feet', label: 'Feet', icon: 'M8 4v9l-4 5v2h9v-4l-1-3V4', regions: ['foot'], fy: 0.3, dist: 2.9,
      sliders: ['res_foot', 'log_foot_w', 'log_ankle_h'], hint: 'The foot keeps the robot\'s own shape, scaled.' },
    { id: 'mass', label: 'Mass', icon: 'M8 8h8l3 12H5zM12 8a2.5 2.5 0 1 0 0-5 2.5 2.5 0 0 0 0 5', regions: [], group: 'mass',
      sliders: [], hint: 'A share moves mass between that part, the torso and the other parts at the same total. The balls show each link\'s mass.' },
    { id: 'strength', label: 'Strength', icon: 'M13 2L5 14h6l-1 8 8-12h-6z', regions: [], group: 'motor',
      sliders: [], hint: 'The largest torque each joint group can give. Total mass also moves the hip and knee limits.' },
    { id: 'tuning', label: 'Motor tuning', icon: 'M4 18a8 8 0 1 1 16 0M12 18l4-6', regions: [],
      sliders: ['family_kp', 'family_zeta', 'family_armature'], hint: 'Stiffness, damping and rotor inertia of all joints together.' }
  ];
  var CATS = [['dance', 'Dance', ['p01', 'p02', 'p03', 'p04', 'p05', 'p06', 'p07', 'p08', 'p09', 'm04', 'm05', 'm06', 'm07', 'm12', 'n06', 'n07', 'n08', 'n09', 'n10']],
              ['act', 'Act it out', ['p10', 'p11', 'p12', 'p13', 'p14', 'x01', 'x02']], ['run', 'Walk and run', ['p15', 'm11', 'n01', 'n02', 'n03', 'n04', 'n05', 'x03']],
              ['warm', 'Warm-up', ['w01', 'w02', 'w03', 'w04', 'w05', 'w06', 'w07', 'w08']], ['gest', 'Gestures', ['g01', 'g02', 'g03', 'g04', 'g05', 'g06', 'g07', 'g08']],
              ['jump', 'Jump', ['m01', 'm02', 'm03', 'n11', 'n12', 'n13']]];   /* the kinds 'Floor' (m08 m09 n14 n15) and 'Ball' (m10 v01 v02) were taken off the page (owner, 2026-12-09): their motions are in HIDDEN */
  /* starting points: slider positions as a share of each slider's travel, everything else as on the real robot */
  var PRESETS = { wide: { log_leg: 0.337, res_upper_arm: 1, log_forearm: 1, log_hip_w: 1 },
                  long: { log_leg: 0.95, log_thick_thigh: 0.25, log_thick_shank: 0.25 },
                  hulk: { log_shoulder_w: 1, log_hip_w: 0.6, res_torso: 0.75, log_thick_thigh: 1, log_thick_shank: 1, log_thick_upper_arm: 1, log_thick_forearm: 1 },
                  stocky: { log_leg: 0.337, res_upper_arm: 0, log_forearm: 0, log_hip_w: 1, log_shoulder_w: 1, res_foot: 0.34, log_foot_w: 1, log_ankle_h: 1, log_thick_thigh: 1 } };
  function partById(id) { for (var i = 0; i < PARTS.length; i++) if (PARTS[i].id === id) return PARTS[i]; return PARTS[0]; }
  function catOf(id) { for (var i = 0; i < CATS.length; i++) if (CATS[i][2].indexOf(id) >= 0) return CATS[i][0]; return 'more'; }

  function fail(msg) { var e = $('err'); e.hidden = false; e.textContent = msg; }
  function getJSON(name) {
    return fetch(name).then(function (r) { if (!r.ok) throw new Error(name + ': HTTP ' + r.status); return r.json(); });
  }
  function token(n) { return getComputedStyle(document.documentElement).getPropertyValue(n).trim(); }

  /* ---------------- scene ---------------- */
  function initScene() {
    var canvas = $('stage');
    T.renderer = new THREE.WebGLRenderer({ canvas: canvas, antialias: true });
    T.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    T.renderer.shadowMap.enabled = true;
    T.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    T.renderer.outputEncoding = THREE.sRGBEncoding;   /* standard sRGB, no tone mapping: the picture of the offline videos */
    T.scene = new THREE.Scene();
    T.camera = new THREE.PerspectiveCamera(35, 1, 0.05, 200);
    cam.target = new THREE.Vector3(0, 0.75, 0);
    T.world = new THREE.Group();           /* simulator axes (z up) inside a y-up scene */
    T.world.rotation.x = -Math.PI / 2;
    T.scene.add(T.world);
    T.robot = new THREE.Group();
    T.world.add(T.robot);
    T.floorMat = new THREE.MeshStandardMaterial({ roughness: 0.45, metalness: 0, envMapIntensity: 0 });
    T.floor = new THREE.Mesh(new THREE.PlaneGeometry(240, 240), T.floorMat);
    T.floor.receiveShadow = true;
    T.world.add(T.floor);
    /* Light as in the offline videos: a key light on the camera's side, 50 degrees to its left and 50 degrees up, with
       soft shadows that fall to the back right; a weak rim light from behind and above without shadows; soft light
       from above. Fixed in the world at the starting camera angle. */
    T.hemi = new THREE.HemisphereLight(0xffffff, 0xd9dde3, 0.42);
    T.scene.add(T.hemi);
    var d2r = Math.PI / 180, sunAz = cam.az - 50 * d2r, rimAz = sunAz + 150 * d2r;
    T.sunDir = [Math.cos(50 * d2r) * Math.sin(sunAz), Math.sin(50 * d2r), Math.cos(50 * d2r) * Math.cos(sunAz)];
    T.rimDir = [Math.cos(58 * d2r) * Math.sin(rimAz), Math.sin(58 * d2r), Math.cos(58 * d2r) * Math.cos(rimAz)];
    T.rim = new THREE.DirectionalLight(0xffffff, 0.22);
    T.scene.add(T.rim); T.scene.add(T.rim.target);
    makeEnvironment();
    T.sun = new THREE.DirectionalLight(0xfffaf2, 0.58);
    T.sun.castShadow = true;
    T.sun.shadow.mapSize.set(2048, 2048);
    var sc = T.sun.shadow.camera;
    sc.left = -2.5; sc.right = 2.5; sc.top = 2.5; sc.bottom = -2.5; sc.near = 0.5; sc.far = 20;
    T.sun.shadow.bias = -0.0005; T.sun.shadow.radius = 5;
    T.scene.add(T.sun);
    T.scene.add(T.sun.target);
    applyTheme();
    if (window.matchMedia) {
      var mq = window.matchMedia('(prefers-color-scheme: dark)');
      if (mq.addEventListener) mq.addEventListener('change', applyTheme);
    }
    new MutationObserver(function () { applyTheme(); highlight(); resize(); }).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme', 'data-skin'] });
    if (window.ResizeObserver) { var ro = new ResizeObserver(resize); ro.observe(canvas); var dk = document.querySelector('.dock'); if (dk) ro.observe(dk); } else window.addEventListener('resize', resize);
    resize();
    canvas.addEventListener('pointerdown', function (e) { cam.drag = { x: e.clientX, y: e.clientY }; cam.down = { x: e.clientX, y: e.clientY }; canvas.setPointerCapture(e.pointerId); canvas.style.cursor = 'grabbing'; });
    canvas.addEventListener('pointermove', function (e) {
      if (!cam.drag) return;
      cam.az -= (e.clientX - cam.drag.x) * 0.008;
      cam.el = Math.max(-0.05, Math.min(1.4, cam.el + (e.clientY - cam.drag.y) * 0.006));
      cam.drag = { x: e.clientX, y: e.clientY };
    });
    var up = function () { cam.drag = null; canvas.style.cursor = 'grab'; };
    canvas.addEventListener('pointerup', function (e) { var d = cam.down; up(); if (d && Math.abs(e.clientX - d.x) + Math.abs(e.clientY - d.y) < 6) pick(e); });
    canvas.addEventListener('pointercancel', up);
    canvas.addEventListener('wheel', function (e) { e.preventDefault(); if (cam.fixed) { cam.zoom = cam.fixed / 4.2; cam.fixed = 0; } cam.zoom = Math.max(0.4, Math.min(3, cam.zoom * Math.exp(e.deltaY * 0.001))); }, { passive: false });
  }
  function applyTheme() {
    if (!T.scene) return;
    var stage = token('--stage') || '#f3f5f8', gridTok = token('--grid');
    T.scene.background = new THREE.Color(stage);
    T.scene.fog = new THREE.Fog(new THREE.Color(stage), 14, 46);   /* the floor fades into the background, no horizon (three.js r128 mixes fog in after the sRGB conversion, so the colour is given as displayed) */
    T.floorMat.color = new THREE.Color(token('--floor') || '#fdffff').convertSRGBToLinear();
    if (T.grid) { T.scene.remove(T.grid); T.grid = null; }
    /* the arcade look puts the robot on a lit ring */
    var arcade = document.documentElement.getAttribute('data-skin') === 'arcade';
    if (!T.ring) {
      T.ring = new THREE.Group();
      T.ring.add(new THREE.Mesh(new THREE.RingGeometry(0.62, 0.66, 96), new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.9 })));
      T.ring.add(new THREE.Mesh(new THREE.RingGeometry(0.74, 0.75, 96), new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.45 })));
      T.ring.add(new THREE.Mesh(new THREE.CircleGeometry(0.62, 64), new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.06 })));
      T.ring.position.z = 0.004; T.world.add(T.ring);
    }
    T.ring.visible = arcade;
    T.ring.children.forEach(function (m) { m.material.color = new THREE.Color(token('--hl') || '#ffb300'); });
    /* arcade: a dark hall. Pale lanes on a warm grey floor run into the dark, a grid of warm light hangs overhead,
       and the light on the robot is warm with little fill. studio: daylight, a pale floor, no lines. */
    if (!T.hall) {
      T.hall = new THREE.Group();
      var lane = new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.8, depthWrite: false }), q;
      var strip = function (w, l, x, z, turn) { var m = new THREE.Mesh(new THREE.PlaneGeometry(w, l), lane); m.rotation.x = -Math.PI / 2; if (turn) m.rotation.z = Math.PI / 2; m.position.set(x, 0.003, z); T.hall.add(m); };
      for (q = -10; q <= 10; q++) strip(0.022, 240, 1.6 + 3.2 * q, 0, false);    /* the robot starts in the middle of a lane */
      for (q = -6; q <= 6; q++) strip(0.022, 240, 0, 4.8 + 9.6 * q, true);
      T.hall.lane = lane;
      T.hall.roof = new THREE.GridHelper(180, 60, 0xffffff, 0xffffff);
      T.hall.roof.position.y = 5.2; T.hall.roof.material.transparent = true; T.hall.roof.material.opacity = 0.9;
      T.hall.add(T.hall.roof);
      T.scene.add(T.hall);
    }
    T.hall.visible = arcade;
    if (arcade) {
      T.hall.lane.color = new THREE.Color(token('--lane') || '#efe2c6');
      T.hall.roof.material.color = new THREE.Color(token('--roof') || '#d9a94a');
      T.scene.fog = new THREE.Fog(new THREE.Color(stage), 7, 40);
    }
    if (T.sun) {
      T.sun.color.set(arcade ? 0xffe0b0 : 0xfffaf2); T.sun.intensity = arcade ? 0.95 : 0.58;
      T.hemi.color.set(arcade ? 0xffe9cc : 0xffffff); T.hemi.groundColor.set(arcade ? 0x2a241c : 0xd9dde3); T.hemi.intensity = arcade ? 0.2 : 0.42;
      T.rim.color.set(arcade ? 0xffd9a0 : 0xffffff); T.rim.intensity = arcade ? 0.5 : 0.22;
    }
    if (arcade || !gridTok || gridTok === 'none') return;                                  /* light theme: a plain floor */
    T.grid = new THREE.GridHelper(80, 80, new THREE.Color(gridTok), new THREE.Color(gridTok));
    T.grid.position.y = 0.002;
    T.grid.material.transparent = true;
    T.grid.material.opacity = 0.55;
    T.scene.add(T.grid);
  }
  function resize() {
    var c = $('stage'), w = c.clientWidth, h = c.clientHeight;
    if (!w || !h) return;
    T.renderer.setSize(w, h, false);
    T.camera.aspect = w / h;
    /* the robot stands in the middle of the free area between the panels, not of the window */
    var side = document.querySelector('.side'), rail = $('parts'), wide = window.innerWidth > 900;
    var ox = wide && side && rail && !SPLIT ? Math.round((side.offsetWidth - rail.offsetWidth) / 2) : 0, oy = wide && !SPLIT ? 34 : 0;
    /* short screens: the motion dock covers the lower part of the stage. Fit the picture into the free band
       between the top bar and the dock, so the feet stay visible; tall screens keep the old framing. */
    var dock = document.querySelector('.dock'), top = document.querySelector('.ui.top');
    if (wide && !SPLIT && dock && top && dock.offsetParent) {
      var r = c.getBoundingClientRect(), y0 = top.getBoundingClientRect().bottom - r.top, y1 = dock.getBoundingClientRect().top - r.top;
      var band = y1 - y0, vh = Math.min(h, band * 1.45);   /* virtual picture height: the band plus some air, never larger than before */
      if (band > 120 && vh < h - 1) {
        var cy = (y0 + y1) / 2 + 0.06 * band;            /* the robot's centre a little below the band's middle, as before */
        T.camera.aspect = w / vh;
        T.camera.setViewOffset(w, vh, ox, Math.round(vh / 2 - cy), w, h);
        T.camera.updateProjectionMatrix();
        return;
      }
    }
    if (ox || oy) T.camera.setViewOffset(w, h, ox, oy, w, h); else T.camera.clearViewOffset();
    T.camera.updateProjectionMatrix();
  }

  /* ---------------- robot ---------------- */
  function buildRobot(model) {
    while (T.robot.children.length) T.robot.remove(T.robot.children[0]);
    var geos = model.meshes.map(function (m) {
      var g = new THREE.BufferGeometry();
      if (m.direct) {   /* a modelled robot's mesh, with its own normals and texture coordinates */
        g.setAttribute('position', new THREE.BufferAttribute(m.direct.pos, 3)); g.setAttribute('normal', new THREE.BufferAttribute(m.direct.nrm, 3));
        if (m.direct.uv) g.setAttribute('uv', new THREE.BufferAttribute(m.direct.uv, 2));
        g.setIndex(new THREE.BufferAttribute(m.direct.idx, 1));
        return g;
      }
      if (m.q) {   /* positions as int16 inside the mesh's bounding box, normals as int8 (split at creases when the data was built) */
        var q = Core.i16(m.q), pos = new Float32Array(q.length), k;
        for (k = 0; k < q.length; k++) pos[k] = m.lo[k % 3] + (q[k] + 32768) / 65535 * m.ext[k % 3];
        var bin = atob(m.n), nrm = new Float32Array(bin.length);
        for (k = 0; k < bin.length; k++) { var c = bin.charCodeAt(k); nrm[k] = (c > 127 ? c - 256 : c) / 127; }
        g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
        g.setAttribute('normal', new THREE.BufferAttribute(nrm, 3));
        if (m.wide) { var raw = atob(m.f), u8 = new Uint8Array(raw.length); for (k = 0; k < raw.length; k++) u8[k] = raw.charCodeAt(k); g.setIndex(new THREE.BufferAttribute(new Uint32Array(u8.buffer), 1)); }
        else g.setIndex(new THREE.BufferAttribute(Core.u16(m.f), 1));
        return g;
      }
      g.setAttribute('position', new THREE.BufferAttribute(Core.f32(m.v), 3));
      g.setIndex(new THREE.BufferAttribute(Core.u16(m.f), 1));
      g.computeVertexNormals();
      return g;
    });
    T.parts = model.geoms.map(function (ge) {
      var mat = partMaterial(ge.rgba), sf = ge.surf || {};
      if (sf.metal !== undefined) mat.metalness = sf.metal;
      if (sf.rough !== undefined) mat.roughness = sf.rough;
      if (sf.tex) texturedMaterial(mat, model, sf.tex, ge.rgba);
      var mesh = new THREE.Mesh(geos[ge.mesh], mat);
      mesh.matrixAutoUpdate = false;
      mesh.castShadow = true;
      mesh.frustumCulled = false;
      var local = new THREE.Matrix4().compose(new THREE.Vector3(ge.pos[0], ge.pos[1], ge.pos[2]),
        new THREE.Quaternion(ge.quat[1], ge.quat[2], ge.quat[3], ge.quat[0]), new THREE.Vector3(1, 1, 1));
      T.robot.add(mesh);
      geos[ge.mesh].computeBoundingBox();
      var bb = geos[ge.mesh].boundingBox;
      return { mesh: mesh, body: ge.body, local: local, alpha: sf.alpha || 1, glow: sf.glow ? mat.color.clone().multiplyScalar(sf.glow) : null, geo0: geos[ge.mesh], own: null, pre: null, diag: bb.max.distanceTo(bb.min) };
    });
    T.skinSt = null; S.skinReady = false; S.shapeKey = null;
    /* the monitor's ghost: the reference pose, drawn with the same shapes in one translucent colour */
    if (T.ghost) T.world.remove(T.ghost);
    T.ghost = new THREE.Group(); T.ghost.visible = false; T.world.add(T.ghost);
    var ghostMat = new THREE.MeshBasicMaterial({ color: 0x1f8fd6, transparent: true, opacity: 0.24, depthWrite: false });
    T.ghostParts = model.geoms.map(function (ge, i) {
      var gmesh = new THREE.Mesh(geos[ge.mesh], ghostMat);
      gmesh.matrixAutoUpdate = false; gmesh.frustumCulled = false; gmesh.renderOrder = 2;
      T.ghost.add(gmesh);
      return { mesh: gmesh, body: ge.body, local: T.parts[i].local };
    });
    T.ghostM = model.bodies.map(function () { return new THREE.Matrix4(); });
    var ball = new THREE.SphereGeometry(1, 20, 14);
    var ballMat = new THREE.MeshStandardMaterial({ color: new THREE.Color(token('--accent') || '#0b6e8f'), roughness: 0.4, metalness: 0.1 });
    T.balls = [];
    model.bodies.forEach(function (b, i) {
      if (b.mass < 0.05) return;
      var m = new THREE.Mesh(ball, ballMat);
      m.visible = false;
      T.robot.add(m);
      T.balls.push({ mesh: m, body: i });
    });
    T.bodyM = model.bodies.map(function () { return new THREE.Matrix4(); });
    T.bodyA = model.bodies.map(function () { return null; });
    setMassView(S.showMass);
  }
  /* Surface by the model's colour, the four classes of the offline videos (metalness, roughness, clear coat): dark
     parts, grey parts, white shells, coloured parts. The brightest white is held at 0.86 to leave room for shading. */
  /* a click on the robot (not a drag) opens the part that was hit */
  function pick(e) {
    if (!T.parts || !S.model) return;
    var r = $('stage').getBoundingClientRect();
    T.ray = T.ray || new THREE.Raycaster();
    T.ray.setFromCamera(new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1), T.camera);
    var hit = T.ray.intersectObjects(T.parts.map(function (p) { return p.mesh; }), false)[0];
    if (!hit) return;
    for (var i = 0; i < T.parts.length; i++) if (T.parts[i].mesh === hit.object) {
      var region = S.model.bodies[T.parts[i].body].region;
      for (var k = 0; k < PARTS.length; k++) if (PARTS[k].regions.indexOf(region) >= 0) { selectPart(PARTS[k].id); return; }
    }
  }
  /* the links of the open part glow: strongly for a moment after it is opened, faintly while the body is being edited,
     not at all while a motion plays */
  function highlight() {
    if (!T.parts || !S.model) return;
    var part = partById(S.part), col = new THREE.Color(token('--hl') || '#ff8a3d').convertSRGBToLinear();
    T.parts.forEach(function (p) {
      p.lit = !p.glow && part.regions.indexOf(S.model.bodies[p.body].region) >= 0;
      p.mesh.material.emissive.copy(p.lit ? col : p.glow || new THREE.Color(0, 0, 0));
    });
    S.hlT = 0; S.hlLast = -1;
  }
  function selectPart(id) {
    S.part = id;
    Array.prototype.forEach.call($('parts').children, function (c) { c.setAttribute('aria-pressed', c.getAttribute('data-part') === id ? 'true' : 'false'); });
    Array.prototype.forEach.call($('groups').children, function (c) { c.hidden = c.getAttribute('data-part') !== id; });
    if (id === 'mass' && !S.showMass) { setMassView(true); S.autoMass = true; }
    else if (id !== 'mass' && S.autoMass) { setMassView(false); S.autoMass = false; }
    highlight();
    redraw();
  }
  /* the textures of a modelled robot: colour; occlusion, roughness and metal in one picture; normals */
  function texturedMaterial(mat, model, name, rgba) {
    var t = model.textures[name], own = model.texCache || (model.texCache = {});
    var tex = function (role, srgb) {
      if (!t[role]) return null;
      if (own[name + role]) return own[name + role];
      var x = own[name + role] = new THREE.Texture(), im = new Image(), u = URL.createObjectURL(new Blob([t[role]]));
      im.onload = function () { x.image = im; x.needsUpdate = true; URL.revokeObjectURL(u); };
      im.src = u; x.flipY = false; x.wrapS = x.wrapT = THREE.RepeatWrapping; x.anisotropy = 4; if (srgb) x.encoding = THREE.sRGBEncoding;
      return x;
    };
    /* the page's rule for a bright part (partMaterial), texel by texel: no channel over 0.72, or a white shell would vanish against the pale stage */
    mat.onBeforeCompile = function (sh) { sh.fragmentShader = sh.fragmentShader.replace('#include <map_fragment>', '#include <map_fragment>\n float brightest = max(diffuseColor.r, max(diffuseColor.g, diffuseColor.b)); float whiteness = min(diffuseColor.r, min(diffuseColor.g, diffuseColor.b)) / max(brightest, 1e-4), most = mix(0.68, 0.477, whiteness); if (brightest > most) diffuseColor.rgb *= most / brightest;'); };
    if (t.rgb) { mat.map = tex('rgb', true); mat.emissiveMap = mat.map; mat.color.setRGB(rgba[0], rgba[1], rgba[2]).convertSRGBToLinear(); mat.clearcoat = 0; }
    if (t.orm) { mat.roughnessMap = mat.metalnessMap = tex('orm'); mat.roughness = mat.metalness = 1; }
    if (t.normal) { mat.normalMap = tex('normal'); mat.normalScale.set(1, 1); }
  }
  function partMaterial(c) {
    var r = c[0], g = c[1], b = c[2], mx = Math.max(r, g, b), mn = Math.min(r, g, b), sat = mx > 0 ? (mx - mn) / mx : 0;
    var p = sat > 0.25 && mx > 0.2 ? [0.25, 0.36, 0.3] : mx < 0.3 ? [0.55, 0.42, 0.15] : mx > 0.8 ? [0, 0.32, 0.45] : [0.92, 0.30, 0];
    if (mx > 0.72) { var k = 0.72 / mx; r *= k; g *= k; b *= k; }   /* a white shell would vanish against the pale stage (was 0.86) */
    return new THREE.MeshPhysicalMaterial({ color: new THREE.Color(r, g, b).convertSRGBToLinear(), metalness: p[0], roughness: p[1],
      clearcoat: p[2], clearcoatRoughness: 0.25, side: THREE.DoubleSide });
  }
  /* What the robot's surfaces reflect: a soft light overhead and two strips at the sides, over a pale gradient. */
  function makeEnvironment() {
    try {
      var s = new THREE.Scene(), geo = new THREE.SphereGeometry(30, 32, 16), pos = geo.attributes.position, col = [], i;
      for (i = 0; i < pos.count; i++) { var t = 0.5 + pos.getY(i) / 60, v = 0.55 + 0.4 * t; col.push(v, v, v * 1.02); }
      geo.setAttribute('color', new THREE.Float32BufferAttribute(col, 3));
      s.add(new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ vertexColors: true, side: THREE.BackSide })));
      var lamp = new THREE.MeshBasicMaterial({ color: new THREE.Color(3.2, 3.2, 3.2) });
      var top = new THREE.Mesh(new THREE.BoxGeometry(14, 0.2, 14), lamp); top.position.set(0, 12, 0); s.add(top);
      [-1, 1].forEach(function (sx) { var strip = new THREE.Mesh(new THREE.BoxGeometry(0.2, 5, 16), lamp); strip.position.set(12 * sx, 4, 0); s.add(strip); });
      var pm = new THREE.PMREMGenerator(T.renderer);
      T.scene.environment = pm.fromScene(s, 0.03).texture;
      pm.dispose();
    } catch (e) { /* no reflections on this device: the lights alone still give the picture */ }
  }
  function setMassView(on) {
    S.showMass = on;
    $('massBtn').setAttribute('aria-pressed', on ? 'true' : 'false');
    $('massBtn').textContent = on ? 'Hide mass' : 'Show mass';
    if (!T.parts) return;
    T.parts.forEach(function (p) { var a = p.alpha || 1; p.mesh.material.transparent = on || a < 1; p.mesh.material.opacity = on ? 0.22 : a; p.mesh.material.depthWrite = !on && a === 1; p.mesh.castShadow = !on && a === 1; });
    T.balls.forEach(function (b) { b.mesh.visible = on; });
  }
  var tmpS = null;
  function applyPose(pose, scales, rr) {
    if (!tmpS) tmpS = new THREE.Matrix4();
    var n = S.model.bodies.length, i;
    for (i = 0; i < n; i++) {
      var R = pose.R[i], P = pose.P[i];
      T.bodyM[i].set(R[0], R[1], R[2], P[0], R[3], R[4], R[5], P[1], R[6], R[7], R[8], P[2], 0, 0, 0, 1);
      if (scales) {
        var s = scales[i];
        (T.bodyA[i] || (T.bodyA[i] = new THREE.Matrix4())).set(s[0], s[1], s[2], 0, s[3], s[4], s[5], 0, s[6], s[7], s[8], 0, 0, 0, 0, 1);
      } else T.bodyA[i] = null;
    }
    placeParts(pose.P[0], rr);
  }
  /* Between two steps. The simulation and the recordings advance 50 times a second, a screen refreshes 60 or 120
     times a second. Drawn as they come, some screen frames repeat a step and others skip ahead, and a fast limb shows
     a double outline. So the screen shows the pose between the two steps around its own time: places linearly,
     attitudes along the shortest turn. A snapshot is a copy (the simulator reuses its arrays). */
  var mixQa = null, mixQb = null, mixM = null;
  function snapOf(d) {
    if (!mixQa) { mixQa = new THREE.Quaternion(); mixQb = new THREE.Quaternion(); mixM = new THREE.Matrix4(); }
    var n = d.P.length / 3, R = d.R, s = { P: new Float64Array(d.P), Q: new Float64Array(4 * n), A: d.A };
    for (var i = 0; i < n; i++) {
      var k = 9 * i;
      mixM.set(R[k], R[k + 1], R[k + 2], 0, R[k + 3], R[k + 4], R[k + 5], 0, R[k + 6], R[k + 7], R[k + 8], 0, 0, 0, 0, 1);
      mixQa.setFromRotationMatrix(mixM);
      s.Q[4 * i] = mixQa.x; s.Q[4 * i + 1] = mixQa.y; s.Q[4 * i + 2] = mixQa.z; s.Q[4 * i + 3] = mixQa.w;
    }
    return s;
  }
  /* M[i] = the pose of link i at share t of the way from snapshot a to snapshot b */
  function mixMats(a, b, t, M) {
    var n = a.P.length / 3, u = 1 - t;
    for (var i = 0; i < n; i++) {
      var k = 4 * i, j = 3 * i;
      mixQa.set(a.Q[k], a.Q[k + 1], a.Q[k + 2], a.Q[k + 3]);
      if (t > 0) { mixQb.set(b.Q[k], b.Q[k + 1], b.Q[k + 2], b.Q[k + 3]); mixQa.slerp(mixQb, t); }
      M[i].makeRotationFromQuaternion(mixQa);
      M[i].setPosition(u * a.P[j] + t * b.P[j], u * a.P[j + 1] + t * b.P[j + 1], u * a.P[j + 2] + t * b.P[j + 2]);
    }
  }
  /* the simulated robot (and the reference, when the monitor is on) between live snapshots a and b */
  function applyLiveMix(a, b, t) {
    var n = S.model.bodies.length, A = b.sim.A, u = 1 - t, i;
    mixMats(a.sim, b.sim, t, T.bodyM);
    for (i = 0; i < n; i++) {
      var k = 9 * i;
      if (A) (T.bodyA[i] || (T.bodyA[i] = new THREE.Matrix4())).set(A[k], A[k + 1], A[k + 2], 0, A[k + 3], A[k + 4], A[k + 5], 0, A[k + 6], A[k + 7], A[k + 8], 0, 0, 0, 0, 1);
      else T.bodyA[i] = null;
    }
    placeParts([u * a.sim.P[0] + t * b.sim.P[0], u * a.sim.P[1] + t * b.sim.P[1], u * a.sim.P[2] + t * b.sim.P[2]], S.rr);
    var g = !!(S.monitor && a.ghost && b.ghost);
    T.ghost.visible = g;
    if (g) { mixMats(a.ghost, b.ghost, t, T.ghostM); placeGhostParts(); }
  }
  /* Live simulation: every drawn link takes its place and attitude from the simulator's own body of the same name, and,
     on a body with changed proportions, the same stretch map the simulated body was rebuilt with (R_b^T S_b R_b in the
     link's frame). So the drawn robot is the simulated one, floor contact included. d = { P, R, A } per drawn link. */
  function applySim(d, rr) {
    if (!tmpS) tmpS = new THREE.Matrix4();
    var n = S.model.bodies.length, i, P = d.P, R = d.R, A = d.A;
    for (i = 0; i < n; i++) {
      var k = 9 * i, j = 3 * i;
      T.bodyM[i].set(R[k], R[k + 1], R[k + 2], P[j], R[k + 3], R[k + 4], R[k + 5], P[j + 1], R[k + 6], R[k + 7], R[k + 8], P[j + 2], 0, 0, 0, 1);
      if (A) (T.bodyA[i] || (T.bodyA[i] = new THREE.Matrix4())).set(A[k], A[k + 1], A[k + 2], 0, A[k + 3], A[k + 4], A[k + 5], 0, A[k + 6], A[k + 7], A[k + 8], 0, 0, 0, 0, 1);
      else T.bodyA[i] = null;
    }
    placeParts([P[0], P[1], P[2]], rr);
  }
  function placeGhost(d) {
    if (!tmpS) tmpS = new THREE.Matrix4();
    var n = S.model.bodies.length, i, P = d.P, R = d.R, A = d.A;
    for (i = 0; i < n; i++) {
      var k = 9 * i, j = 3 * i;
      T.ghostM[i].set(R[k], R[k + 1], R[k + 2], P[j], R[k + 3], R[k + 4], R[k + 5], P[j + 1], R[k + 6], R[k + 7], R[k + 8], P[j + 2], 0, 0, 0, 1);
    }
    placeGhostParts();
  }
  function placeGhostParts() {
    /* the ghost is the same body: the same shapes and the same stretch as the robot's parts */
    T.ghostParts.forEach(function (p, k) {
      var part = T.parts[k], pre = S.skinReady ? part.pre : T.bodyA[p.body], m = p.mesh.matrix;
      if (p.mesh.geometry !== part.mesh.geometry) p.mesh.geometry = part.mesh.geometry;
      m.copy(T.ghostM[p.body]); if (pre) m.multiply(pre); m.multiply(p.local); p.mesh.matrixWorldNeedsUpdate = true;
    });
  }
  /* The monitor: what the simulated robot does against the reference the policy is given, over the whole motion.
     One sample per drawn frame: mean joint error (degrees), pelvis height error (cm), tilt error. */
  function monitorTrace(eng) {
    var L = S.live, c = eng.clips[eng.ci], n = c.frames;
    if (!L.trace || L.trace.eng !== eng || L.trace.ci !== eng.ci || L.trace.n !== n || eng.f < L.trace.f)
      L.trace = { eng: eng, ci: eng.ci, n: n, f: 0, je: new Float32Array(n), h: new Float32Array(n), sum: 0, cnt: 0, max: 0, hmax: 0, tmax: 0 };
    var tr = L.trace, f = Math.min(n - 1, eng.f), je = eng.jointError() * 57.2958, h = Math.abs(eng.err[0]) * 100;
    if (f > tr.f || !tr.cnt) { tr.sum += je; tr.cnt++; tr.max = Math.max(tr.max, je); tr.hmax = Math.max(tr.hmax, h); tr.tmax = Math.max(tr.tmax, Math.abs(eng.err[1])); }
    for (var k = tr.f; k <= f; k++) { tr.je[k] = je; tr.h[k] = h; }
    tr.f = f;
    var cv = $('trace'), dpr = Math.min(2, window.devicePixelRatio || 1), W = cv.clientWidth, H = cv.clientHeight;
    if (!W) return;
    if (cv.width !== Math.round(W * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
    var g = cv.getContext('2d'), top = 20, hh = H - top - 6, x = function (i) { return 8 + (W - 16) * i / Math.max(1, n - 1); };
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, W, H);
    var JMAX = 20, HMAX = 30, yj = function (v) { return top + hh * (1 - Math.min(v, JMAX) / JMAX); }, yh = function (v) { return top + hh * (1 - Math.min(v, HMAX) / HMAX); };
    g.lineWidth = 1; g.strokeStyle = token('--line'); g.beginPath(); g.moveTo(8, top + hh); g.lineTo(W - 8, top + hh); g.stroke();
    g.setLineDash([4, 4]); g.strokeStyle = token('--bad'); g.beginPath(); g.moveTo(8, yh(25)); g.lineTo(W - 8, yh(25)); g.stroke(); g.setLineDash([]);
    function line(a, y, col) { g.strokeStyle = col; g.lineWidth = 1.6; g.beginPath(); for (var i = 0; i <= tr.f; i++) { if (i) g.lineTo(x(i), y(a[i])); else g.moveTo(x(i), y(a[i])); } g.stroke(); }
    line(tr.h, yh, token('--muted'));
    line(tr.je, yj, token('--accent'));
    if (eng.failed >= 0) { g.strokeStyle = token('--bad'); g.lineWidth = 2; g.beginPath(); g.moveTo(x(eng.failed), top); g.lineTo(x(eng.failed), top + hh); g.stroke(); }
    g.font = '11px ' + (token('--mono') || 'ui-monospace, monospace'); g.textBaseline = 'top';
    g.fillStyle = token('--accent'); g.textAlign = 'left';
    g.fillText('joints ' + fmt(je, 1) + ' deg off (mean ' + fmt(tr.sum / Math.max(1, tr.cnt), 1) + ', max ' + fmt(tr.max, 1) + ')', 8, 3);
    g.fillStyle = token('--muted'); g.textAlign = 'right';
    g.fillText('pelvis height ' + fmt(h, 1) + ' cm off (max ' + fmt(tr.hmax, 1) + ', limit 25)  tilt max ' + fmt(tr.tmax, 2) + ' (limit 0.8)  place ' + fmt(eng.away || 0, 2) + ' m off', W - 8, 3);
    g.textAlign = 'left';
  }
  function setMonitor(on) {
    S.monitor = on;
    $('monBtn').setAttribute('aria-pressed', on ? 'true' : 'false');
    $('monBtn').textContent = 'Reference: ' + (on ? 'on' : 'off');   /* was Monitor / Hide monitor (owner 2026-12-10: say it is the reference motion); "Show reference" took a second row of the dock at 1280 px */
    $('trace').hidden = !(TRACE && on && S.mode === 'live');
    if (T.ghost && !on) T.ghost.visible = false;
  }
  /* ---------------- shells of a changed body: one warp for the whole robot (skin.js) ----------------
     Computed once after the body changed (not per frame): every vertex is taken to the standing pose of the real
     robot, moved by the warp, and written back into its link's frame on the changed body. Where the joints of both
     bodies stand comes from the simulator in live mode (the simulated body is what is drawn) and from the page's own
     kinematics in the preview. Hands, feet and the head keep their shape and take the link's own stretch; a small
     part is shifted as a whole. */
  /* The shells are recomputed in the frame loop, before the next picture is drawn (tick), so a slider that is being
     dragged shows the final shape at once. The old shape stays on the parts until then. */
  function scheduleSkin() { if (T.parts) S.skinDirty = true; }
  function reskin() {
    if (!T.parts || !S.model || typeof Skin === 'undefined') { S.skinDirty = false; return; }
    var rest = null, eng = S.live.engine, n = S.model.bodies.length, i;
    try {
      if (S.mode === 'live' && eng && eng.restBodies && !S.live.editing) {
        if (S.live.pendingBody || S.live.busy) return;   /* the simulator is between two bodies or mid-step: next frame */
        var r = eng.restBodies(S.model.bodies);
        if (r) {
          rest = { P0: [], R0: [], P1: [], A: [] };
          for (i = 0; i < n; i++) {
            rest.P0.push([r.P0[3 * i], r.P0[3 * i + 1], r.P0[3 * i + 2]]); rest.P1.push([r.P1[3 * i], r.P1[3 * i + 1], r.P1[3 * i + 2]]);
            rest.R0.push(Array.prototype.slice.call(r.R0, 9 * i, 9 * i + 9)); rest.A.push(r.A ? Array.prototype.slice.call(r.A, 9 * i, 9 * i + 9) : null);
          }
        }
      } else if (!isReal() && S.scales) {
        var p0 = Core.fk(S.model, S.model.q_stand, null), p1 = Core.fk(S.model, S.model.q_stand, S.scales);
        rest = { P0: p0.P, R0: p0.R, P1: p1.P, A: S.scales };
      }
      S.skinDirty = false;
      skinApply(rest, !rest && isReal());
    } catch (err) { S.skinDirty = false; skinApply(null, false); if (window.console) console.warn('skin: ' + (err && err.message ? err.message : err)); }
    /* the parts' matrices were set for the other way of drawing: draw again */
    try { redraw(); } catch (err2) { /* the next frame draws */ }
  }
  /* Per part, what the warp needs and what no slider changes: each vertex in the standing pose of the real robot (x),
     and for each bone that matters to it its share of the weight (w), how far along the bone the vertex sits (ac)
     and its weighted offset from the bone's axis (e). Bones under 0.02 % of a vertex's weight are left out. */
  function skinCache(p, W, w0, J, bones) {
    var src = p.geo0.attributes.position.array, m = src.length / 3, nb = J.length, cap = m * 4 + 16;
    var c = { m: m, x: new Float32Array(3 * m), off: new Int32Array(m + 1), idx: new Uint8Array(cap), w: new Float32Array(cap), ac: new Float32Array(cap), e: new Float32Array(3 * cap) };
    var tw = new Float64Array(nb), tac = new Float64Array(nb), te = new Float64Array(3 * nb), q, k, t = 0, EPS2 = 1e-4;
    for (q = 0; q < m; q++) {
      var vx = src[3 * q], vy = src[3 * q + 1], vz = src[3 * q + 2];
      var px = w0[0] + W[0] * vx + W[1] * vy + W[2] * vz, py = w0[1] + W[3] * vx + W[4] * vy + W[5] * vz, pz = w0[2] + W[6] * vx + W[7] * vy + W[8] * vz, sw = 0;
      c.x[3 * q] = px; c.x[3 * q + 1] = py; c.x[3 * q + 2] = pz;
      for (k = 0; k < nb; k++) {
        var j = J[k], a = bones.A[j], u = bones.u[j], l = bones.L[j], rx = px - a[0], ry = py - a[1], rz = pz - a[2];
        var al = rx * u[0] + ry * u[1] + rz * u[2], ac = al < 0 ? 0 : al > l ? l : al;
        var ex = rx - ac * u[0], ey = ry - ac * u[1], ez = rz - ac * u[2], d2 = ex * ex + ey * ey + ez * ez + EPS2, w = 1 / (d2 * d2);
        tw[k] = w; tac[k] = ac; te[3 * k] = rx - al * u[0]; te[3 * k + 1] = ry - al * u[1]; te[3 * k + 2] = rz - al * u[2]; sw += w;
      }
      var cut = sw * 2e-4, kept = 0;
      for (k = 0; k < nb; k++) if (tw[k] >= cut) kept += tw[k];
      if (t + nb > cap) {
        cap = Math.max(cap * 2, t + nb);
        var g = function (A0, n1) { var B0 = new A0.constructor(n1); B0.set(A0); return B0; };
        c.idx = g(c.idx, cap); c.w = g(c.w, cap); c.ac = g(c.ac, cap); c.e = g(c.e, 3 * cap);
      }
      c.off[q] = t;
      for (k = 0; k < nb; k++) if (tw[k] >= cut) {
        var wn = tw[k] / kept;
        c.idx[t] = k; c.w[t] = wn; c.ac[t] = tac[k]; c.e[3 * t] = wn * te[3 * k]; c.e[3 * t + 1] = wn * te[3 * k + 1]; c.e[3 * t + 2] = wn * te[3 * k + 2]; t++;
      }
    }
    c.off[m] = t;
    return c;
  }
  /* the warp of one part from its kept values: the same sum as Skin.warp, written into the part's vertex buffer in
     the frame of its link on the changed body (n0: the part's origin there) */
  function skinFast(c, J, bones, W, n0, dst) {
    var nb = J.length, Dp = new Float64Array(3 * nb), Dd = new Float64Array(3 * nb), Rr = new Float64Array(nb), Li = new Float64Array(nb), G = new Float64Array(nb), k, q, t;
    for (k = 0; k < nb; k++) {
      var j = J[k];
      Dp[3 * k] = bones.Dp[j][0]; Dp[3 * k + 1] = bones.Dp[j][1]; Dp[3 * k + 2] = bones.Dp[j][2];
      Dd[3 * k] = bones.Dd[j][0]; Dd[3 * k + 1] = bones.Dd[j][1]; Dd[3 * k + 2] = bones.Dd[j][2];
      Rr[k] = bones.r[j]; Li[k] = bones.L[j] > 1e-6 ? 1 / Math.max(bones.L[j] - 2 * bones.r[j], 1e-9) : 0; G[k] = bones.sg[j] - 1;
    }
    var x = c.x, off = c.off, idx = c.idx, w = c.w, acA = c.ac, e = c.e, m = c.m, ramp = Skin.ramp;
    for (q = 0; q < m; q++) {
      var ox = 0, oy = 0, oz = 0;
      for (t = off[q]; t < off[q + 1]; t++) {
        k = idx[t];
        var sv = Li[k] ? ramp((acA[t] - Rr[k]) * Li[k]) : 1, g = G[k], wk = w[t];
        ox += wk * (Dp[3 * k] + sv * Dd[3 * k]) + g * e[3 * t];
        oy += wk * (Dp[3 * k + 1] + sv * Dd[3 * k + 1]) + g * e[3 * t + 1];
        oz += wk * (Dp[3 * k + 2] + sv * Dd[3 * k + 2]) + g * e[3 * t + 2];
      }
      var ax = x[3 * q] + ox - n0[0], ay = x[3 * q + 1] + oy - n0[1], az = x[3 * q + 2] + oz - n0[2];
      dst[3 * q] = W[0] * ax + W[3] * ay + W[6] * az; dst[3 * q + 1] = W[1] * ax + W[4] * ay + W[7] * az; dst[3 * q + 2] = W[2] * ax + W[5] * ay + W[8] * az;
    }
  }
  function skinApply(rest, ok) {
    var bodies = S.model.bodies, n = bodies.length, i, t0 = performance.now();
    if (!rest) { T.parts.forEach(function (p) { p.pre = null; p.mesh.geometry = p.geo0; }); S.skinReady = !!ok; S.skinInfo = null; return; }   /* ok: the real robot, nothing to warp; otherwise the per-link stretch stays */
    if (!T.skinSt || T.skinSt.model !== S.model)
      T.skinSt = { model: S.model, st: Skin.structure(bodies.map(function (b) { return b.parent; }), bodies.map(function (b) { return b.joints.length > 0; })) };
    var st = T.skinSt.st, D = [], sigma = [], moved = 0;
    for (i = 0; i < n; i++) {
      D.push([rest.P1[i][0] - rest.P0[i][0], rest.P1[i][1] - rest.P0[i][1], rest.P1[i][2] - rest.P0[i][2]]);
      moved = Math.max(moved, Math.abs(D[i][0]), Math.abs(D[i][1]), Math.abs(D[i][2]));
      /* how much thicker the link is drawn across its bone. The bone runs from this link's joint to its main child's
         joint in the standing pose of the real robot (direction u). The thickness is how much the link's own stretch
         A lengthens a vector across u, averaged over two such vectors. */
      var A = rest.A ? rest.A[i] : null, sg = 1, b = bodies[i];
      if (A && b.main_child >= 0) {
        var c0 = rest.P0[b.main_child], q0 = rest.P0[i], R = rest.R0[i];
        var wx = c0[0] - q0[0], wy = c0[1] - q0[1], wz = c0[2] - q0[2], wn = Math.sqrt(wx * wx + wy * wy + wz * wz);
        if (wn > 0.03) {
          /* u in the link's frame, then two unit vectors across it */
          var u = [(R[0] * wx + R[3] * wy + R[6] * wz) / wn, (R[1] * wx + R[4] * wy + R[7] * wz) / wn, (R[2] * wx + R[5] * wy + R[8] * wz) / wn];
          var h = Math.abs(u[0]) < 0.7 ? [1, 0, 0] : [0, 1, 0], d0 = h[0] * u[0] + h[1] * u[1] + h[2] * u[2];
          var e1 = [h[0] - d0 * u[0], h[1] - d0 * u[1], h[2] - d0 * u[2]], n1 = Math.sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
          e1 = [e1[0] / n1, e1[1] / n1, e1[2] / n1];
          var e2 = [u[1] * e1[2] - u[2] * e1[1], u[2] * e1[0] - u[0] * e1[2], u[0] * e1[1] - u[1] * e1[0]];
          var len = function (v) { var x = A[0] * v[0] + A[1] * v[1] + A[2] * v[2], y = A[3] * v[0] + A[4] * v[1] + A[5] * v[2], z = A[6] * v[0] + A[7] * v[1] + A[8] * v[2]; return Math.sqrt(x * x + y * y + z * z); };
          sg = Math.min(2.5, Math.max(0.4, 0.5 * (len(e1) + len(e2))));
        }
      }
      sigma.push(sg);
    }
    /* the standing pose relative to the root link, and a number that names it: the kept values of a part hold for
       one standing pose (the preview and the simulator each give theirs) */
    var org = rest.P0[0], P0 = rest.P0.map(function (v) { return [v[0] - org[0], v[1] - org[1], v[2] - org[2]]; }), key = 0, kk = 0;
    for (i = 0; i < n; i++) { for (var c9 = 0; c9 < 9; c9++) key += Math.sin(++kk) * rest.R0[i][c9]; for (c9 = 0; c9 < 3; c9++) key += Math.sin(++kk) * P0[i][c9]; }
    key = Math.round(key * 1e5);
    var bones = Skin.makeBones(st, P0, D, sigma), sets = {}, warped = 0, verts = 0, worst = 0, built = 0, pairs = 0;
    /* a head that is part of the torso link (no joint of its own) keeps its shape: a part of a trunk link that sits
       above the highest joint where a limb leaves the trunk (the shoulders) is shifted as a whole */
    var zTop = -1e9;
    for (i = 0; i < n; i++) if (st.owner[i] === i && st.limb[i] === i) zTop = Math.max(zTop, P0[i][2]);
    T.parts.forEach(function (p) {
      var b = p.body, o = st.owner[b], A = rest.A ? rest.A[b] : null, e = p.local.elements;
      p.pre = null;
      if (st.leaf[o]) {   /* hand, foot, head: the maker's shape, with the link's own stretch */
        var reg = bodies[b].region, head = reg === 'torso' || reg === 'pelvis';   /* a head keeps its shape; hands and feet take their link's stretch */
        if (A && !head) p.pre = new THREE.Matrix4().set(A[0], A[1], A[2], 0, A[3], A[4], A[5], 0, A[6], A[7], A[8], 0, 0, 0, 0, 1);
        p.mesh.geometry = p.geo0; return;
      }
      var J = sets[b] || (sets[b] = Skin.boneSet(b, bones, st)), R = rest.R0[b], P = P0[b];
      /* geometry point v -> standing pose of the real robot: x = w0 + W v, W = R L (L, l: the part's place in its link) */
      var W = [], w0 = [], k, j;
      for (k = 0; k < 3; k++) {
        for (j = 0; j < 3; j++) W.push(R[3 * k] * e[4 * j] + R[3 * k + 1] * e[4 * j + 1] + R[3 * k + 2] * e[4 * j + 2]);
        w0.push(P[k] + R[3 * k] * e[12] + R[3 * k + 1] * e[13] + R[3 * k + 2] * e[14]);
      }
      var bb = p.geo0.boundingBox, above = false;
      if (st.trunk[o]) {
        var zc = w0[2] + W[6] * (bb.min.x + bb.max.x) / 2 + W[7] * (bb.min.y + bb.max.y) / 2 + W[8] * (bb.min.z + bb.max.z) / 2, zmin = 1e9, ci;
        for (ci = 0; ci < 8; ci++) zmin = Math.min(zmin, w0[2] + W[6] * (ci & 1 ? bb.max.x : bb.min.x) + W[7] * (ci & 2 ? bb.max.y : bb.min.y) + W[8] * (ci & 4 ? bb.max.z : bb.min.z));
        above = zc > zTop + 0.04 && zmin > zTop - 0.03;
      }
      if (p.diag < Skin.SMALL || above) {   /* a small part, or a head, moves as a whole, by the warp at its centre */
        var cx = (bb.min.x + bb.max.x) / 2, cy = (bb.min.y + bb.max.y) / 2, cz = (bb.min.z + bb.max.z) / 2;
        var x = [w0[0] + W[0] * cx + W[1] * cy + W[2] * cz, w0[1] + W[3] * cx + W[4] * cy + W[5] * cz, w0[2] + W[6] * cx + W[7] * cy + W[8] * cz];
        var y = Skin.warp(x, J, bones), t = [y[0] - x[0] - D[b][0], y[1] - x[1] - D[b][1], y[2] - x[2] - D[b][2]];
        p.pre = new THREE.Matrix4().makeTranslation(R[0] * t[0] + R[3] * t[1] + R[6] * t[2], R[1] * t[0] + R[4] * t[1] + R[7] * t[2], R[2] * t[0] + R[5] * t[1] + R[8] * t[2]);
        p.mesh.geometry = p.geo0; return;
      }
      if (!p.sk) p.sk = {};
      var c = p.sk[key];
      if (!c) { c = p.sk[key] = skinCache(p, W, w0, J, bones); built++; }
      if (!p.own) { p.own = p.geo0.clone(); p.own.boundingBox = null; }
      var dst = p.own.attributes.position.array, n0 = [w0[0] + D[b][0], w0[1] + D[b][1], w0[2] + D[b][2]], m = c.m;   /* n0: the same part's origin on the changed body */
      skinFast(c, J, bones, W, n0, dst); pairs += c.off[m];
      if (S.skinCheck) {   /* test only: against the full sum of skin.js */
        var ys = Skin.warp(new Float64Array(c.x), J, bones), q;
        for (q = 0; q < m; q++) {
          var ax = ys[3 * q] - n0[0], ay = ys[3 * q + 1] - n0[1], az = ys[3 * q + 2] - n0[2];
          worst = Math.max(worst, Math.abs(dst[3 * q] - (W[0] * ax + W[3] * ay + W[6] * az)), Math.abs(dst[3 * q + 1] - (W[1] * ax + W[4] * ay + W[7] * az)), Math.abs(dst[3 * q + 2] - (W[2] * ax + W[5] * ay + W[8] * az)));
        }
      }
      p.own.attributes.position.needsUpdate = true;
      /* the normals stay the maker's: recomputing them took as long as the warp and changed the shading of hard edges */
      p.own.boundingSphere = null; p.own.boundingBox = null;   /* a click on the robot is tested against the shape as drawn */
      p.mesh.geometry = p.own; warped++; verts += m;
    });
    S.skinReady = true;
    S.skinInfo = { ms: performance.now() - t0, parts: warped, vertices: verts, clamped: bones.clamped, moved: moved, built: built, bonesPerVertex: verts ? pairs / verts : 0, worst: S.skinCheck ? worst : undefined };
  }
  function placeParts(root, rr) {
    /* a part's place: the link's pose, then either its own piece of the whole-body warp (skin.js; the vertices are
       already moved, so only hands, feet, head and small parts carry a matrix) or, until the warp is computed (while
       a slider moves), the link's own stretch */
    T.parts.forEach(function (p) {
      var pre = S.skinReady ? p.pre : T.bodyA[p.body], m = p.mesh.matrix;
      m.copy(T.bodyM[p.body]); if (pre) m.multiply(pre); m.multiply(p.local); p.mesh.matrixWorldNeedsUpdate = true;
    });
    if (S.showMass) {
      T.balls.forEach(function (b) {
        var body = S.model.bodies[b.body];
        var v = new THREE.Vector3(body.ipos[0], body.ipos[1], body.ipos[2]);
        if (T.bodyA[b.body]) v.applyMatrix4(T.bodyA[b.body]);
        v.applyMatrix4(T.bodyM[b.body]);
        var ratio = rr ? (rr.mass[body.region] || 1) : 1;
        var rad = 0.034 * Math.cbrt(body.mass * ratio);
        b.mesh.position.copy(v);
        b.mesh.scale.set(rad, rad, rad);
      });
    }
    S.rootScene = [root[0], root[2], -root[1]];
  }

  /* ---------------- body state ---------------- */
  function sliderRange(s) {
    var b = S.cfg.base_coords[S.base][s.id];
    return { lo: Math.min(s.lo, b), hi: Math.max(s.hi, b), base: b };
  }
  /* The numbers the body is built from. With "Thick = heavy" off: the sliders as they are (thickness changes the
     drawn shell, the collision shapes and how a segment's mass is spread, not the mass). On: a segment that is w
     times as thick as the real robot's is w squared times as heavy (mass = density x length x thickness squared),
     written as that segment's mass-share slider plus the total-mass slider, each held inside its own range, so the
     body stays inside the range the training bodies were drawn from. The hip and knee torque limits follow the
     generator's law, which raises them with the body weight (S.heavy === 1), or are held where they were, so that
     the added mass is not added strength and the torque per weight goes down (S.heavy === 2). S.heavyHeld: how
     many of these numbers met an end of their range; when one does, the torso and feet (or the torque limits) do not
     stay exactly as said here (review v40: Hulk on T1 gets a torso 0.64 times as heavy, "same motors" on N1 a hip
     limit 1.12 times as high). A Random body (S.randRef, the draw) already has masses drawn the way the training
     bodies were: only thickness changed after the draw adds mass, measured from the draw (review v40: the law on top
     of the draw gave total masses 0.75 to 1.36 times the drawn ones). */
  function bodyCoords() {
    S.heavyHeld = 0;
    if (!S.heavy) return S.coords;
    var c = Object.assign({}, S.coords), b = S.randRef || S.cfg.base_coords[S.base], by = {}, t = Core.targets(S.coords, S.cfg.laws);
    S.cfg.sliders.forEach(function (x) { by[x.id] = x; });
    var hold = function (id, v) { var r = sliderRange(by[id]), u = Math.max(r.lo, Math.min(r.hi, v)); if (u !== v) S.heavyHeld++; return u; };
    var T = t.group_mass.torso, sum = 0, moved = false;
    [['thigh', 'log_thick_thigh'], ['shank', 'log_thick_shank'], ['upper_arm', 'log_thick_upper_arm'], ['forearm_hand', 'log_thick_forearm']].forEach(function (k) {
      var d = 2 * (S.coords[k[1]] - b[k[1]]);
      if (Math.abs(d) > 1e-9) { moved = true; c['log_share_' + k[0]] = hold('log_share_' + k[0], S.coords['log_share_' + k[0]] + d); }
    });
    if (!moved) return S.coords;
    ['thigh', 'shank', 'foot', 'upper_arm', 'forearm_hand'].forEach(function (k) { sum += Math.exp(c['log_share_' + k]); });
    c.res_mass = hold('res_mass', S.coords.res_mass + Math.log(T * (1 + 2 * sum) / t.mass));   /* the torso and the feet keep their mass, unless the total meets an end of its range */
    var up = S.cfg.laws.torque_hip.b * (c.res_mass - S.coords.res_mass), uk = S.cfg.laws.torque_knee.b * (c.res_mass - S.coords.res_mass);
    if (S.heavy === 2 || S.heavy === 'hold') { c.res_torque_hip = hold('res_torque_hip', S.coords.res_torque_hip - up); c.res_torque_knee = hold('res_torque_knee', S.coords.res_torque_knee - uk); }
    return c;
  }
  function isReal() {
    var b = S.cfg.base_coords[S.base];
    return S.cfg.sliders.every(function (s) { return Math.abs(S.coords[s.id] - b[s.id]) < 1e-9; });
  }
  function fmt(x, d) { return x.toFixed(d); }
  function readout(s, t) {
    var v = S.coords[s.id];
    switch (s.readout) {
      case 'leg_m': return [t.leg, fmt(t.leg, 3) + ' m'];
      case 'share': return [t.share, fmt(100 * t.share, 1) + ' %'];
      case 'torso_m': return [t.torso, fmt(t.torso, 3) + ' m'];
      case 'upper_arm_m': return [t.upper_arm, fmt(t.upper_arm, 3) + ' m'];
      case 'foot_m': return [t.foot, fmt(t.foot, 3) + ' m'];
      case 'exp_m': return [Math.exp(v), fmt(Math.exp(v), 3) + ' m'];
      case 'mass_kg': return [t.mass, fmt(t.mass, 1) + ' kg'];
      case 'exp_ratio': return [Math.exp(v), fmt(100 * Math.exp(v), 1) + ' % of torso'];
      case 'torque_hip_nm': return [t.torque_hip, fmt(t.torque_hip, 0) + ' N m'];
      case 'torque_knee_nm': return [t.torque_knee, fmt(t.torque_knee, 0) + ' N m'];
      case 'exp_nm': return [Math.exp(v), fmt(Math.exp(v), 0) + ' N m'];
      default: return [Math.exp(v), 'x ' + fmt(Math.exp(v - S.cfg.base_coords[S.base][s.id]), 2)];
    }
  }
  function refreshBody() {
    var t = Core.targets(bodyCoords(), S.cfg.laws), t0 = S.t0, real = isReal();
    S.rr = Core.regionRatios(t, t0);
    S.scales = real ? null : Core.bodyScales(S.model, S.rr);
    var shapeKey = S.base + '|' + S.mode + '|' + S.cfg.sliders.filter(function (x) { return x.group === 'geometry'; }).map(function (x) { return S.coords[x.id].toFixed(5); }).join(',');
    if (shapeKey !== S.shapeKey) { S.shapeKey = shapeKey; scheduleSkin(); }
    var tiles = [['Leg length', fmt(t.leg, 3) + ' m'], ['Total mass', fmt(t.mass, 1) + ' kg'],
                 ['Hip torque limit', fmt(t.torque_hip, 0) + ' N m'], ['Knee torque limit', fmt(t.torque_knee, 0) + ' N m']];
    /* how strong the hips are for this body: torque limit over weight x leg length (the real robot's value in the title) */
    $('tiles').title = 'Hip torque limit / (weight x leg length): ' + fmt(t.torque_hip / (t.mass * 9.81 * t.leg), 2) + ' on this body, ' + fmt(t0.torque_hip / (t0.mass * 9.81 * t0.leg), 2) + ' on the original robot';
    $('tiles').innerHTML = tiles.map(function (x) { return '<div class="tile"><b>' + x[1] + '</b><span>' + x[0] + '</span></div>'; }).join('');
    var changed = {};
    S.cfg.sliders.forEach(function (s) {
      var row = $('row_' + s.id), r = readout(s, t), r0 = readoutBase(s), pct = 100 * (r[0] / r0 - 1);
      var moved = Math.abs(S.coords[s.id] - S.cfg.base_coords[S.base][s.id]) > 1e-9;
      if (moved) changed[S.partOf[s.id]] = (changed[S.partOf[s.id]] || 0) + 1;
      row.className = 'row' + (Math.abs(pct) > 0.05 ? ' changed' : '');
      $('val_' + s.id).innerHTML = r[1] + '<i>' + (Math.abs(pct) < 0.05 ? 'original' : (pct > 0 ? '+' : '') + fmt(pct, 0) + ' %') + '</i>';
    });
    PARTS.forEach(function (p) { var n = changed[p.id] || 0, e = $('cnt_' + p.id); e.textContent = n ? n + ' changed' : p.list.length + (p.list.length === 1 ? ' slider' : ' sliders'); e.parentNode.parentNode.classList.toggle('moved', n > 0); });
    /* two small labels in the lower left corner of the stage, always the same two questions: what is shown (robot
       and body), and what kind of picture it is (live simulation, recorded simulation, or a shape preview) */
    var st = [], row = function (a) { return '<div class="srow">' + a.join('') + '</div>'; }, r1 = [], r2 = [], r3 = [];
    r1.push('<span class="pill">' + (agentOf(S.base) ? agentOf(S.base).label : S.base) + '</span>');
    if (agentOf(S.base)) r1.push('<span class="pill">Designed by an AI agent</span>');
    else if (real) r1.push('<span class="pill">Original robot</span>');
    else if (liveCan()) r1.push('<span class="pill good">Your body: runs live</span>');
    else if (!hasLive()) r3.push('<span class="pill warn">Changed body: shape preview only, live simulation is not prepared for this robot</span>');
    else r3.push('<span class="pill warn">Changed proportions: shape preview only on this robot</span>');
    if (!real && !liveCan()) r1.push('<span class="pill">Your body</span>');
    if (S.mode === 'track') {
      var res = resOf(S.motion) || [0, 0];
      r2.push('<span class="pill rec">Recorded simulation, 50 Hz</span>');
      r2.push('<span class="pill ' + (res[0] ? 'good' : 'bad') + '">Tracking: ' + (res[0] ? 'pass' : 'fail') + '</span>');
    } else if (S.mode === 'live' && !S.live.editing) {
      r2.push('<span class="pill sim" id="livePill">Live: simulated in this tab</span>');
      r3.push('<span class="pill" id="liveHud">starting</span>');
    } else {
      r2.push('<span class="pill pre">Shape preview' + (S.mode === 'live' ? ': let go to simulate' : ': not simulated') + '</span>');
    }
    st.push(row(r1), row(r2)); if (r3.length) st.push(row(r3));
    $('status').innerHTML = st.join('');
    liveBadge();
  }
  function readoutBase(s) {
    var keep = S.coords;
    S.coords = S.cfg.base_coords[S.base];
    var r = readout(s, S.t0)[0];
    S.coords = keep;
    return r;
  }
  /* A motion can exist for some robots only and without a stored recording (a motion added from a video is simulated
     live and has no recording). */
  /* Not offered for now (owner, 2026-12-08): the jumps. The retargeting that made the training references kept at
     least one foot on the floor, so the policy never saw a flight phase and does not leave the ground. */
  var HIDDEN = ['m01', 'm02', 'm03', 'n11', 'n12', 'n13', 'm08', 'm09', 'n14', 'n15', 'm10', 'v01', 'v02'];   /* jumps (not offered for now), then the former kinds Floor and Ball */
  function motionsHere() { return S.cfg.motions.filter(function (m) { return HIDDEN.indexOf(m.id) < 0 && (agentOf(S.base) || !m.bases || m.bases.indexOf(S.base) >= 0 || (m.carry && geomLive())); }); }   /* m.carry: the robot whose reference is carried over to the others in the page */
  function agentOf(b) { return (S.cfg.agent && S.cfg.agent[b]) || null; }   /* a robot an AI agent designed: {label, carry} */
  function motionOf(id) { for (var i = 0; i < S.cfg.motions.length; i++) if (S.cfg.motions[i].id === id) return S.cfg.motions[i]; return null; }
  function resOf(id) { var r = S.cfg.results[S.base]; return (r && r[id]) || null; }
  function recOf(id) { return (S.roll && S.roll.clips[id]) || null; }
  function drawPreview() {
    if (T.ghost) T.ghost.visible = false;
    $('trace').hidden = true;
    var q = S.model.q_stand.slice();
    q[0] = 0; q[1] = 0;
    /* the standing robot faces the way the chosen motion starts, so nothing turns when the motion is started or a
       recipe is pressed (most motions start at -90 degrees; the makers' standing pose alone faces 0) */
    var Y = S.cfg.start_yaw_deg || {}, yaw = (Y[S.base] || {})[S.motion];
    if (yaw === undefined) yaw = (Y.g1 || {})[S.motion];
    if (yaw === undefined) yaw = -90;
    q[3] = Math.cos(yaw * Math.PI / 360); q[4] = 0; q[5] = 0; q[6] = Math.sin(yaw * Math.PI / 360);
    var pose = Core.fk(S.model, q, S.scales);
    q[2] += Core.floorShift(S.model, pose, S.rr);
    pose = Core.fk(S.model, q, S.scales);
    applyPose(pose, S.scales, S.rr);
  }
  function drawFrame() {
    var clip = recOf(S.motion);
    if (!clip) { drawPreview(); return; }
    if (T.ghost) T.ghost.visible = false;
    $('trace').hidden = true;
    var f0 = Math.min(clip.n - 1, Math.floor(S.frame)), q = Core.frameQpos(clip, S.model.nq, S.roll.q_scale, f0), fr = S.frame - f0;
    if (S.smooth && fr > 1e-6 && f0 < clip.n - 1) {
      /* between two stored frames: joint angles and the root's place linearly, the root's attitude as a normalised
         blend of the two quaternions (they are 0.02 s apart) */
      var q1 = Core.frameQpos(clip, S.model.nq, S.roll.q_scale, f0 + 1), i, dot = q[3] * q1[3] + q[4] * q1[4] + q[5] * q1[5] + q[6] * q1[6], sg = dot < 0 ? -1 : 1;
      for (i = 0; i < q.length; i++) q[i] = (1 - fr) * q[i] + fr * (i >= 3 && i < 7 ? sg : 1) * q1[i];
      var qn = Math.sqrt(q[3] * q[3] + q[4] * q[4] + q[5] * q[5] + q[6] * q[6]) || 1;
      for (i = 3; i < 7; i++) q[i] /= qn;
    }
    applyPose(Core.fk(S.model, q, null), null, S.rr);
    $('scrub').max = clip.n - 1;
    $('scrub').value = Math.floor(S.frame);
    $('time').textContent = fmt(S.frame / S.roll.fps, 2) + ' / ' + fmt((clip.n - 1) / S.roll.fps, 2) + ' s';
  }

  /* ---------------- controls ---------------- */
  function drawChips() {
    var chip = function (b) { return '<button class="chip" type="button" data-base="' + b + '" aria-pressed="' + (b === S.base ? 'true' : 'false') + '">' + (agentOf(b) ? agentOf(b).label : b) + '</button>'; };
    $('bases').innerHTML = S.cfg.bases.filter(function (b) { return !agentOf(b); }).map(chip).join('');
    $('agents').innerHTML = S.cfg.bases.filter(agentOf).map(chip).join('');
    $('agentHead').hidden = !$('agents').innerHTML;
  }
  function buildControls() {
    drawChips();
    robotFileControls();
    $('basePop').addEventListener('click', function (e) { var b = e.target.getAttribute && e.target.getAttribute('data-base'); if (b) { $('basePop').hidden = true; $('baseBtn').setAttribute('aria-expanded', 'false'); selectBase(b, true); } });
    $('motions').addEventListener('click', function (e) {
      var el = e.target.closest ? e.target.closest('[data-motion]') : null;
      if (!el) return;
      S.motion = el.getAttribute('data-motion');
      drawMotions();
      if (S.mode === 'live') startLive();
      else if (SOFT && S.liveReady === S.base && !S.softDone) softGo();
      else startTrack();
    });
    /* which part a slider belongs to */
    S.partOf = {};
    PARTS.forEach(function (p) { p.list = []; });
    S.cfg.sliders.forEach(function (sl) {
      var home = null;
      PARTS.forEach(function (p) { if (p.sliders.indexOf(sl.id) >= 0) home = p; });
      if (!home) PARTS.forEach(function (p) { if (!home && p.group === sl.group) home = p; });
      home = home || PARTS[0];
      home.list.push(sl); S.partOf[sl.id] = home.id;
    });
    $('parts').innerHTML = PARTS.map(function (p) {
      return '<button class="part" type="button" data-part="' + p.id + '" aria-pressed="false"><svg viewBox="0 0 24 24" aria-hidden="true"><path d="' + p.icon + '"/></svg><div><span>' + p.label + '</span><small id="cnt_' + p.id + '"></small></div></button>';
    }).join('');
    $('parts').addEventListener('click', function (e) { var el = e.target.closest ? e.target.closest('[data-part]') : null; if (el) selectPart(el.getAttribute('data-part')); });
    $('groups').innerHTML = PARTS.map(function (p) {
      var rows = p.list.map(function (s) {
        return '<div class="row" id="row_' + s.id + '"><div class="top2"><label for="sl_' + s.id + '">' + s.label + '</label><span class="val" id="val_' + s.id + '"></span></div>' +
               '<div class="track"><span class="tick" id="tick_' + s.id + '" title="the original robot"></span><input type="range" id="sl_' + s.id + '" min="0" max="1000" step="1" data-slider="' + s.id + '"></div></div>';
      }).join('');
      return '<section class="partcard" data-part="' + p.id + '" hidden><header><div class="eyebrow">Body part</div><h2>' + p.label + '</h2><p class="hint">' + p.hint + '</p></header>' + rows + '</section>';
    }).join('');
    var bodyChanged = function () { if (S.mode === 'live' && liveCan()) liveEdit(0); else toPreview(); };
    $('presets').addEventListener('click', function (e) {
      var k = e.target.getAttribute && e.target.getAttribute('data-preset'), set = k && PRESETS[k];
      if (!set) return;
      S.coords = Object.assign({}, S.cfg.base_coords[S.base]); S.randRef = null;
      S.cfg.sliders.forEach(function (sl) { if (set[sl.id] !== undefined) { var r = sliderRange(sl); S.coords[sl.id] = r.lo + set[sl.id] * (r.hi - r.lo); } });
      syncSliders(); bodyChanged();
    });
    $('resetPart').addEventListener('click', function () {
      partById(S.part).list.forEach(function (sl) { S.coords[sl.id] = S.cfg.base_coords[S.base][sl.id]; });
      syncSliders(); bodyChanged();
    });
    $('baseBtn').addEventListener('click', function () { var p = $('basePop'); p.hidden = !p.hidden; $('baseBtn').setAttribute('aria-expanded', p.hidden ? 'false' : 'true'); });
    document.addEventListener('pointerdown', function (e) {
      var p = $('basePop');
      if (!p.hidden && !p.contains(e.target) && !$('baseBtn').contains(e.target)) { p.hidden = true; $('baseBtn').setAttribute('aria-expanded', 'false'); }
    });
    $('cats').addEventListener('click', function (e) { var c = e.target.getAttribute && e.target.getAttribute('data-cat'); if (c) { S.cat = c; drawMotions(); } });
    $('aboutBtn').addEventListener('click', function () { var d = $('about'); if (d.showModal) d.showModal(); else d.setAttribute('open', ''); });
    $('aboutClose').addEventListener('click', function () { var d = $('about'); if (d.close) d.close(); else d.removeAttribute('open'); });
    var setSkin = function (k) { document.documentElement.setAttribute('data-skin', k); $('skinBtn').textContent = 'Look: ' + k; };
    $('skinBtn').addEventListener('click', function () { setSkin(document.documentElement.getAttribute('data-skin') === 'arcade' ? 'studio' : 'arcade'); });
    if (/[?&]skin=arcade/.test(location.search)) setSkin('arcade');
    $('groups').addEventListener('input', function (e) {
      var id = e.target.getAttribute && e.target.getAttribute('data-slider');
      if (!id) return;
      var s = S.cfg.sliders.filter(function (x) { return x.id === id; })[0], r = sliderRange(s);
      S.coords[id] = r.lo + (r.hi - r.lo) * Number(e.target.value) / 1000;
      e.target.parentNode.style.setProperty('--fill', (Number(e.target.value) / 10) + '%');
      if (Math.abs(S.coords[id] - r.base) < (r.hi - r.lo) * 0.004) S.coords[id] = r.base;     /* snap to the real robot */
      if (S.mode === 'live' && liveCan()) { liveEdit(900); return; }   /* the body changes under the running policy */
      toPreview();
    });
    $('groups').addEventListener('change', function () { if (S.mode === 'live' && S.live.editing) S.live.editUntil = 0; });   /* the slider was let go */
    $('resetBtn').addEventListener('click', function () { resetBody(); if (S.mode === 'live') liveEdit(0); else toPreview(); });
    $('randomBtn').addEventListener('click', function () {
      var c = randomCoords();
      S.cfg.sliders.forEach(function (s) { var r = sliderRange(s); S.coords[s.id] = Math.max(r.lo, Math.min(r.hi, c[s.id])); });
      S.randRef = Object.assign({}, S.coords);   /* Thick = heavy measures thickness from this draw (bodyCoords) */
      syncSliders();
      if (S.mode === 'live' && liveCan()) liveEdit(0); else toPreview();
    });
    $('massBtn').addEventListener('click', function () { S.autoMass = false; setMassView(!S.showMass); redraw(); });
    $('monBtn').addEventListener('click', function () { setMonitor(!S.monitor); redraw(); });
    var setSmooth = function (on) { S.smooth = on; $('smoothBtn').textContent = 'Smooth: ' + (on ? 'on' : 'off'); $('smoothBtn').setAttribute('aria-pressed', on ? 'true' : 'false'); };
    setSmooth(S.smooth);
    var setAvoid = function (on) { S.avoid = on; $('avoidBtn').textContent = 'Arms clear: ' + (on ? 'on' : 'off'); $('avoidBtn').setAttribute('aria-pressed', on ? 'true' : 'false'); };
    setAvoid(S.avoid);
    var setHeavy = function (v) { S.heavy = v; $('heavyBtn').textContent = 'Thick = heavy: ' + ['off', 'on', 'on, same motors'][v]; $('heavyBtn').setAttribute('aria-pressed', v ? 'true' : 'false'); };
    setHeavy(S.heavy);
    /* on -> off -> on, same motors -> on: from the default (on) one click turns it off (review v40: off took two clicks
       through the hardest body) */
    $('heavyBtn').addEventListener('click', function () { setHeavy([2, 0, 1][S.heavy]); refreshBody(); if (!isReal()) bodyChanged(); });
    $('avoidBtn').addEventListener('click', function () { setAvoid(!S.avoid); if (S.mode === 'live' && S.live.engine && !isReal()) liveEdit(0); });
    $('smoothBtn').addEventListener('click', function () { setSmooth(!S.smooth); if (S.mode === 'live' && S.live.engine && !S.live.busy && !S.live.editing) drawLive(); });
    if (/[?&]monitor=1/.test(location.search)) setMonitor(true);
    $('trackBtn').addEventListener('click', startTrack);
    $('liveBtn').addEventListener('click', function () {
      if (SOFT && !S.softDone) {
        if (!S.model) { S.wantLive = true; return; }   /* the first robot is not in yet: its preload starts live (autoLive) */
        if (S.live.loading) { wantLive(); return; }
        if (S.liveReady === S.base) { softGo(); return; }
        S.softDone = true;   /* no preload ran (reduced motion, data saver, ?live=0): the ordinary start */
      }
      startLive();
    });
    $('loadChipGo').addEventListener('click', softGo);
    document.addEventListener('visibilitychange', function () { S.live.rStale = true; });   /* a hidden tab draws no frames */
    $('noticeReset').addEventListener('click', function () { resetBody(); startTrack(); });
    $('playBtn').addEventListener('click', function () { if (S.mode !== 'track' && S.mode !== 'live') { startTrack(); return; } setPlaying(!S.playing); });
    $('speedBtn').addEventListener('click', function () { S.speed = S.speed === 1 ? 0.5 : (S.speed === 0.5 ? 0.25 : 1); $('speedBtn').textContent = S.speed + 'x'; S.live.rStale = true; });   /* rStale: a window across two speeds read wrong (review v6, B4) */
    $('scrub').addEventListener('input', function (e) { if (S.mode !== 'track') { if (S.mode === 'live') drawLive(); return; } S.frame = Number(e.target.value); setPlaying(false); drawFrame(); });
    document.addEventListener('keydown', function (e) {
      if (e.code === 'Space' && e.target.tagName !== 'BUTTON' && e.target.tagName !== 'INPUT') { e.preventDefault(); if (S.mode === 'track' || S.mode === 'live') setPlaying(!S.playing); else startTrack(); }
    });
    /* the long form of this note is config.json's range_rule */
    $('rangeNote').textContent = 'Slider ranges. A slider spans the mean plus or minus 3 standard deviations of that quantity among the 15 training robots. The training bodies varied all quantities together, so one slider moved alone gives a body inside the range, but not a body the policy trained on.';
  }
  /* A random body drawn the way the training bodies were drawn (owner, 2026-12-09: keep the laws and the
     correlations). The body generator draws its 30 continuous coordinates together: coordinate = mean + 1.5 sd z,
     z a Gaussian vector with the correlations measured on the 15 training robots, halved toward independence
     (0.5 R + 0.5 I), drawn again until every |z| <= 2 (sampler_v15r1.py: SD_SCALE 1.5, SHRINK 0.5, TRUNC 2.0).
     The laws are inside the coordinates: body mass and the hip and knee torque limits are stored as residuals of
     the laws (mass against leg length, torque against weight x leg length), so a long-legged draw is heavier and
     stronger. GEN_CORR: scripts/demo_v1/make_gen_corr_v1.py from fit_v15r1.json. */
  var GEN_CORR = { names: ["log_leg","log_share","res_mass","res_torso","res_upper_arm","res_foot","log_hip_w","log_shoulder_w","log_foot_w","log_ankle_h","log_forearm","log_thick_thigh","log_thick_shank","log_thick_upper_arm","log_thick_forearm","log_share_thigh","log_share_shank","log_share_foot","log_share_upper_arm","log_share_forearm_hand","res_torque_hip","res_torque_knee","log_torque_ankle","log_torque_waist","log_torque_shoulder","log_torque_elbow","log_torque_wrist","family_armature","family_kp","family_zeta"], tri: [-0.1444,-0.0,-0.4224,0.0,-0.1662,0.6581,0.0,-0.1283,0.6248,0.7088,0.0,-0.4352,0.4141,0.3247,0.5298,0.4024,-0.3549,0.2218,0.2141,0.2549,0.4851,0.329,0.0188,0.237,0.4531,0.4465,0.5497,0.6266,0.0123,-0.3755,0.3957,0.0254,-0.0686,0.5923,0.2959,0.3943,0.2298,0.0187,0.0047,-0.2359,-0.1245,0.1097,0.095,0.13,0.4869,0.2961,-0.3001,0.2616,0.1243,0.0997,0.307,0.467,0.3175,0.2376,-0.1801,-0.3245,0.5449,0.0016,0.0858,0.2067,-0.1457,-0.4212,-0.2804,-0.3581,-0.1698,0.0269,0.0476,-0.0081,-0.3345,-0.2588,-0.1915,0.4589,0.0557,0.1885,0.2461,0.0667,0.2172,0.1145,-0.0346,0.4168,-0.0748,-0.0419,0.0987,-0.0736,-0.4592,-0.1194,-0.2245,-0.2392,0.1292,0.7747,0.3794,0.2988,0.3021,-0.1259,-0.0251,0.2111,0.265,0.0367,0.189,-0.1643,-0.1107,0.2313,0.5437,0.5471,0.6635,0.1058,0.6237,-0.3515,-0.2093,-0.0866,-0.655,-0.4873,-0.385,-0.7669,-0.0404,-0.2457,0.5022,-0.1112,0.4348,0.3344,0.2623,-0.0913,-0.4771,-0.6143,-0.2932,-0.1546,-0.0871,-0.2901,-0.161,0.4371,-0.0459,-0.21,0.1669,-0.2344,-0.0494,0.2525,-0.3034,0.4503,-0.2994,-0.5376,-0.5502,-0.4743,-0.4819,-0.3831,0.1269,0.5733,-0.3163,0.2546,-0.0238,0.1204,-0.1367,0.3482,0.245,-0.262,0.5685,-0.4285,-0.1531,-0.0107,-0.4612,-0.5717,-0.3282,-0.695,-0.0894,-0.2315,0.5396,0.1145,0.4146,0.1676,0.7932,0.3462,0.3181,0.2113,-0.2683,-0.3286,-0.3626,-0.5818,-0.3707,0.0956,-0.2264,-0.1408,-0.1947,0.1565,-0.3556,0.0189,-0.2034,0.0053,0.088,0.1289,0.0749,-0.172,-0.0117,-0.5263,0.037,0.1806,-0.2228,0.004,-0.0125,-0.0759,0.3237,0.1525,-0.1799,-0.3434,-0.0109,-0.2247,-0.4564,-0.4947,-0.1108,-0.0209,-0.3645,0.1439,-0.0563,-0.5163,0.1785,0.3889,0.2674,0.4389,0.0756,0.0184,0.1835,-0.0909,0.1107,0.116,0.2984,0.1726,0.0509,-0.4632,-0.1527,-0.3955,-0.1945,-0.2338,0.6802,0.5018,0.0672,-0.264,-0.4226,-0.3458,0.07,0.4551,0.139,0.2727,0.6382,0.0117,-0.2846,0.2327,-0.3671,0.0833,-0.0576,0.5145,0.2138,-0.2104,0.0477,-0.0858,-0.2249,0.4388,-0.3177,0.3533,0.5504,0.5841,0.294,0.2695,0.318,-0.1217,-0.0024,-0.2146,-0.1873,-0.0926,-0.1738,0.1896,-0.0672,-0.0296,-0.5865,-0.1684,-0.1344,0.1752,0.3316,0.0468,0.2791,-0.629,0.3799,-0.0463,-0.1065,0.3873,0.2001,0.2168,0.696,0.1803,0.1359,-0.7289,0.0925,-0.3439,-0.3178,-0.6146,-0.0091,-0.1974,-0.6732,0.1329,0.3178,0.0487,0.1261,0.1197,0.0527,-0.4745,0.0162,-0.1479,-0.2961,0.1536,0.1784,0.1764,0.3635,-0.2842,0.1166,-0.6081,0.1523,-0.2561,-0.124,-0.5095,-0.1692,-0.226,-0.5554,0.6197,0.2759,-0.0303,-0.1231,0.0309,0.6535,0.1431,-0.2329,-0.1205,-0.28,-0.0523,-0.0199,-0.202,-0.0547,-0.1636,-0.2262,-0.0595,-0.3228,0.1674,-0.0328,0.1443,0.137,0.3687,-0.1618,0.1277,0.4293,-0.2019,-0.2583,-0.1469,0.2478,0.3406,0.5792,-0.1969,0.319,-0.0419,-0.377,-0.0791,-0.1637,0.0317,-0.0011,0.0524,0.0445,-0.0558,-0.114,-0.4195,-0.1435,-0.2182,0.0645,-0.0655,0.2943,-0.1143,-0.0012,-0.5054,-0.7106,0.004,-0.5244,0.048,0.0422,-0.0365,0.4528,-0.0708,0.0839,-0.1188,-0.1765,-0.1511,0.0966,0.247,0.1914,0.028,0.0246,-0.6849,-0.2896,-0.3599,-0.3759,-0.1182,0.0808,-0.1382,-0.3134,0.131,-0.0875,-0.5021,0.1644,0.0264,0.6501,0.4118,0.3528,0.3911,0.2561,-0.1746,-0.3033,0.2066,0.0532,0.2491,0.3945,0.3662,-0.0781,0.1681,-0.0972,-0.2984,0.4097,-0.2187,0.1279,-0.0549,0.1101,-0.2644,0.0341,0.1676,0.3414,0.3464,0.2268,0.3991,-0.0776,0.0113,-0.0494,-0.4999,-0.2275] };
  var genL = null;
  function randomCoords() {
    var names = GEN_CORR.names, n = names.length, i, j, k, t;
    if (!genL) {   /* Cholesky factor of 0.5 R + 0.5 I */
      var R = [], L = [];
      for (i = 0, k = 0; i < n; i++) { R.push(new Float64Array(n)); L.push(new Float64Array(n)); for (j = 0; j < i; j++) R[i][j] = 0.5 * GEN_CORR.tri[k++]; R[i][i] = 1; }
      for (i = 0; i < n; i++) for (j = 0; j <= i; j++) {
        t = R[i][j]; for (k = 0; k < j; k++) t -= L[i][k] * L[j][k];
        L[i][j] = i === j ? Math.sqrt(Math.max(t, 1e-12)) : t / L[j][j];
      }
      genL = L;
    }
    var z = new Float64Array(n), g = new Float64Array(n), ok = false, by = {}, out = {};
    for (var tries = 0; tries < 2000 && !ok; tries++) {
      for (i = 0; i < n; i++) g[i] = gauss();
      for (i = 0, ok = true; i < n; i++) { t = 0; for (j = 0; j <= i; j++) t += genL[i][j] * g[j]; z[i] = t; if (Math.abs(t) > 2) ok = false; }
    }
    if (!ok) for (i = 0; i < n; i++) z[i] = Math.max(-2, Math.min(2, z[i]));
    S.cfg.sliders.forEach(function (s) { by[s.id] = s; });
    for (i = 0; i < n; i++) out[names[i]] = by[names[i]].mu + 1.5 * by[names[i]].sd * z[i];
    return out;
  }
  function gauss() { var u = 0, v = 0; while (!u) u = Math.random(); while (!v) v = Math.random(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); }
  function drawMotions() {
    var order = [].concat.apply([], CATS.map(function (c) { return c[2]; })), rank = function (m) { var i = order.indexOf(m.id); return i < 0 ? 999 : i; };
    var here = motionsHere().slice().sort(function (x, y) { return rank(x) - rank(y); }), kinds = CATS.map(function (c) { return [c[0], c[1]]; }).concat([['more', 'More']]).filter(function (c) { return here.some(function (m) { return catOf(m.id) === c[0]; }); });
    if (!S.cat || !kinds.some(function (c) { return c[0] === S.cat; }) || S.catFor !== S.motion) { S.cat = catOf(S.motion); S.catFor = S.motion; }
    $('cats').innerHTML = kinds.map(function (c) { return '<button class="cat" type="button" data-cat="' + c[0] + '" aria-pressed="' + (c[0] === S.cat ? 'true' : 'false') + '">' + c[1] + '</button>'; }).join('');
    /* every motion is in the page, the ones of other kinds hidden */
    $('motions').innerHTML = here.map(function (m) {
      var r = resOf(m.id), head = '<button class="motion" type="button" data-motion="' + m.id + '" aria-pressed="' + (m.id === S.motion ? 'true' : 'false') + '"' + (catOf(m.id) === S.cat ? '' : ' hidden') + '><span class="name">' + m.label + '</span>';
      if (!r) return head + '<span class="tagline">' + (m.tag || 'live only') + '</span></button>';
      return head + '<span class="dots"><span class="dot' + (r[0] ? '' : ' fail') + '" title="tracking: ' + (r[0] ? 'pass' : 'fail') + '"></span></span></button>';
    }).join('');
  }
  function syncSliders() {
    S.cfg.sliders.forEach(function (s) {
      var r = sliderRange(s);
      $('sl_' + s.id).value = Math.round(1000 * (S.coords[s.id] - r.lo) / (r.hi - r.lo));
      $('sl_' + s.id).parentNode.style.setProperty('--fill', (100 * (S.coords[s.id] - r.lo) / (r.hi - r.lo)) + '%');
      $('tick_' + s.id).style.left = 'calc(8px + (100% - 16px) * ' + ((r.base - r.lo) / (r.hi - r.lo)) + ')';
    });
  }
  function resetBody() {
    S.coords = Object.assign({}, S.cfg.base_coords[S.base]); S.randRef = null;
    syncSliders();
  }
  function setPlaying(on) {
    S.playing = on;
    $('playBtn').textContent = on ? 'Pause' : 'Play';
  }
  function toPreview() {
    S.mode = 'preview';
    setPlaying(false);
    $('notice').hidden = true;
    $('time').textContent = 'standing pose';
    refreshBody();
    drawPreview();
  }
  function redraw() { if (S.mode === 'track') drawFrame(); else if (S.mode === 'live' && !S.live.editing) drawLive(); else drawPreview(); }
  /* live mode, the body is being changed: the simulator is rebuilt (and the reference retargeted, 0.3 s and more)
     once, when the slider is let go (wait = 0) or has not moved for a while, not at every step of the drag */
  function liveEdit(wait) {
    var L = S.live;
    L.pendingBody = true; L.editing = true; L.editUntil = performance.now() + wait;
    refreshBody();
    $('time').textContent = 'standing pose';
    drawPreview();
  }

  /* ---------------- live mode: physics and policy computed in this tab (live.js) ---------------- */
  function moved(group) {
    return S.cfg.sliders.some(function (s) { return s.group === group && Math.abs(S.coords[s.id] - S.cfg.base_coords[S.base][s.id]) > 1e-9; });
  }
  function geomLive() { var ix = S.live.index; return !!(ix && ix.geometry && ix.geometry.indexOf(S.base) >= 0); }
  function hasLive() { var ix = S.live.index; return !!(ix && ix.bodies && ix.bodies.indexOf(S.base) >= 0); }   /* this robot has files for the browser simulation */
  function liveCan() { return hasLive() && (!moved('geometry') || geomLive()); }
  /* the sliders, as ratios to the real robot, into the running simulation (live.js setBody). Masses and motors
     change under the running policy; changed proportions rebuild the body and restart the motion. */
  function applyLiveBody() {
    var eng = S.live.engine;
    if (!eng || !eng.E) return;
    try {
      eng.selfAvoid = S.avoid;   /* retarget2.js: the arms keep off the body */
      if (isReal()) eng.setBody(null, null);
      else { var r = S.live.mods.ratios(Core.targets(bodyCoords(), S.cfg.laws), S.t0); eng.setBody(r.q, r.e); }
      $('notice').hidden = true;
    } catch (err) { showNotice('This body could not be built in the simulator: ' + (err && err.message ? err.message : err)); }
  }
  function liveNote(t) { var e = $('liveNote'); e.textContent = t || ''; e.hidden = !t; }
  function showNotice(t) { $('noticeText').textContent = t; $('notice').hidden = false; }
  /* the loading screen over the stage (index.html #boot): steps sim, rt, pol, compile, robot */
  var Boot = {
    t0: 0, shown: false,
    show: function () {
      if (SOFT) { this.t0 = Date.now(); this.shown = true; $('loadChip').hidden = false; this.progress(0, 0); placeBanners(); return; }
      var e = $('boot'); this.t0 = Date.now(); this.shown = true;
      e.hidden = false; e.classList.remove('out'); e.classList.remove('ready');
      $('bootTitle').textContent = 'Loading the simulator';
      Array.prototype.forEach.call($('bootSteps').children, function (li) { li.className = ''; li.lastElementChild.textContent = ''; });
      this.progress(0, 0);
    },
    step: function (key, state, detail) {
      if (!this.shown) return;
      if (SOFT) { if (key === 'robot' && state === 'on') $('loadChipText').textContent = 'Loading the robot for live simulation' + (S.wantLive ? ' \u00b7 starts when loaded' : ''); return; }
      var li = $('bootSteps').querySelector('[data-step="' + key + '"]');
      if (!li) return;
      li.className = state;
      if (detail !== undefined) li.lastElementChild.textContent = detail;
    },
    progress: function (frac, mb) {
      if (!this.shown) return;
      frac = Math.max(0, Math.min(1, frac));
      if (SOFT) {
        $('loadChipBar').style.width = (100 * frac).toFixed(1) + '%';
        S.loadPct = Math.round(100 * frac);
        /* percent only: the MB total of live_index.json leaves out the robot's own file (7 to 11 MB) */
        $('loadChipText').textContent = 'Loading live simulation \u00b7 ' + Math.round(100 * frac) + ' %' + (S.wantLive ? ' \u00b7 starts when loaded' : '');
        return;
      }
      $('bootProg').style.width = (100 * frac).toFixed(1) + '%';
      $('bootPct').textContent = Math.round(100 * frac);
      if (mb !== undefined) $('bootMb').textContent = fmt(mb, 0) + ' MB';
    },
    /* resolves when the screen has gone; it stays up at least 1.6 s so that a cached load does not flash */
    done: function () {
      var self = this, e = $('boot');
      if (!self.shown) return Promise.resolve();
      if (SOFT) { self.shown = false; $('loadChip').hidden = true; return Promise.resolve(); }
      self.progress(1);
      return new Promise(function (res) {
        setTimeout(function () {
          $('bootTitle').textContent = 'Ready'; e.classList.add('ready');
          setTimeout(function () { e.classList.add('out'); self.shown = false; setTimeout(function () { e.hidden = true; }, 750); res(); }, 550);
        }, Math.max(0, 1600 - (Date.now() - self.t0)));
      });
    },
    hide: function () { this.shown = false; $('boot').hidden = true; $('loadChip').hidden = true; }
  };
  function loadLive() {
    var L = S.live, F = L.index.files;
    if (L.mods) return Promise.resolve();
    var got = 0, total = L.index.download_mb;
    Boot.show();
    ['sim', 'rt', 'pol'].forEach(function (k) { Boot.step(k, 'on'); });
    function tick() { Boot.progress(0.9 * got / total, got); }
    function mark(key, mb) { return function (x) { Boot.step(key, 'ok', fmt(mb, 1) + ' MB'); return x; }; }
    function bin(name) {
      return fetch(name).then(function (r) { if (!r.ok) throw new Error(name + ': HTTP ' + r.status); return r.arrayBuffer(); })
        .then(function (b) { got += b.byteLength / 1e6; tick(); return b; });
    }
    function url(name) { return new URL(name, document.baseURI).href; }
    /* a graph file arrives as JSON parts with base64 inside (the page host serves no .onnx files) */
    function graph(names) {
      return Promise.all(names.map(function (n) {
        return fetch(n).then(function (r) { if (!r.ok) throw new Error(n + ': HTTP ' + r.status); return r.json(); }).then(function (j) {
          var s = atob(j.b64), u = new Uint8Array(s.length);
          for (var i = 0; i < s.length; i++) u[i] = s.charCodeAt(i);
          got += j.b64.length / 1e6; tick();
          return u;
        });
      })).then(function (us) {
        var n = 0, o = 0; us.forEach(function (u) { n += u.length; });
        var all = new Uint8Array(n); us.forEach(function (u) { all.set(u, o); o += u.length; });
        return all;
      });
    }
    var B = L.index.bytes || {};
    function mb(names) { var n = 0; [].concat(names).forEach(function (x) { n += (B[x] || 0) / 1e6; }); return n; }
    /* the two libraries: the copy shipped with the page first, the same version from the public npm mirror if that copy does not load */
    var V = L.index.versions, cdn = 'https://cdn.jsdelivr.net/npm/', glue = url(F.ort_glue);
    function lib(name, other) { return import(url(name)).catch(function () { if (name === F.ort_js) glue = cdn + 'onnxruntime-web@' + V['onnxruntime-web'] + '/dist/ort-wasm-simd-threaded.mjs'; return import(other); }); }
    return Promise.all([import(url('live.js')), lib(F.mujoco_js, cdn + '@mujoco/mujoco@' + V['@mujoco/mujoco'] + '/mujoco.js'),
                        lib(F.ort_js, cdn + 'onnxruntime-web@' + V['onnxruntime-web'] + '/dist/ort.wasm.min.mjs'),
                        bin(F.mujoco_wasm).then(mark('sim', mb(F.mujoco_wasm))), bin(F.ort_wasm).then(mark('rt', mb(F.ort_wasm))),
                        graph(F.policy).then(mark('pol', mb(F.policy)))]).then(function (a) {
      var ort = a[2];
      ort.env.wasm.numThreads = 1;
      ort.env.wasm.wasmBinary = a[4];
      ort.env.wasm.wasmPaths = { mjs: glue };
      Boot.step('compile', 'on'); Boot.progress(0.92);
      var opt = { executionProviders: ['wasm'] };
      return Promise.all([a[1].default({ wasmBinary: a[3] }), ort.InferenceSession.create(a[5], opt)]).then(function (b) {
        L.mods = { Live: a[0].Live, ratios: a[0].ratios, mujoco: b[0], ort: ort, policy: b[1], opt: opt };
        Boot.step('compile', 'ok'); Boot.progress(0.96);
      });
    });
  }
  function startLive() {
    var L = S.live;
    if (!S.model || L.loading) { S.toastOnLive = false; return; }
    if (L.busy) { setTimeout(startLive, 30); return; }
    if (!L.index || L.index.bodies.indexOf(S.base) < 0) {
      S.toastOnLive = false;
      showNotice('Live simulation in the browser is prepared for ' + (L.index ? L.index.bodies.join(', ') : 'no robot') + ' so far. For ' + S.base + ' the recording is available.');
      return;
    }
    if (!liveCan()) {
      S.toastOnLive = false;
      showNotice('On ' + S.base + ' live simulation follows the mass and motor sliders only. Reset the geometry sliders to run live.');
      return;
    }
    $('notice').hidden = true;
    L.loading = true; L.editing = false; L.pendingBody = false;   /* the body as it is now is applied below */
    var base = S.base;
    loadLive().then(function () { return liveEngine(base); }).then(function (eng) {
      /* a motion this robot has no reference for: carried over from the robot that has it (retarget2.js) */
      var m = motionOf(S.motion);
      if (m && !m.carry && agentOf(base)) m = { id: m.id, carry: agentOf(base).carry };
      if (S.base !== base || !m || !m.carry || m.carry === base || eng.clips.some(function (c) { return c.clip === m.id; })) return eng;
      if (Boot.shown) Boot.step('robot', 'on'); else liveNote('Retargeting this motion from ' + m.carry + ' to ' + base + ' ...');
      L.sources = L.sources || {};
      return (L.sources[m.carry] || (L.sources[m.carry] = getJSON('live_' + m.carry + '.json').then(function (j) {
        return { body: j.body, joints: j.joints, xml: j.xml, qadr: j.qadr, tr: j.tr, q0n: j.q0n, geom: j.geom, clips: j.clips };
      }))).then(function (j) { eng.carryFrom(j, [m.id]); return eng; });
    }).then(function (eng) {
      Boot.step('robot', 'ok', base);
      return Boot.done().then(function () { return eng; });
    }).then(function (eng) {
      L.loading = false; liveNote('');
      $('liveBtn').classList.remove('cta');
      if (S.base !== base) return;
      var ci = -1;
      eng.clips.forEach(function (c, i) { if (c.clip === S.motion) ci = i; });
      if (ci < 0) { S.toastOnLive = false; showNotice('This motion has no reference prepared for live simulation on ' + base + '.'); return; }
      L.engine = eng; eng.setClip(ci);
      applyLiveBody();
      eng.ms = { frontend: 0, policy: 0, physics: 0, n: 0 };
      S.mode = 'live'; L.acc = 0; L.hold = 0;
      refreshBody(); drawLive();
      cam.target.x = S.rootScene[0]; cam.target.z = S.rootScene[2];
      setPlaying(true);
      L.rClear = true;   /* the speed read-out: a new robot or body, the old figure goes */
      if (S.toastOnLive) { S.toastOnLive = false; toast('Now simulating live in your browser'); }   /* only once live really runs (review v6, B3/R5) */
    }).catch(function (e) { S.toastOnLive = false; L.loading = false; liveNote(''); Boot.hide(); fail('Live simulation could not start: ' + (e && e.message ? e.message : e)); });
  }
  /* the simulator of one robot, made once and kept */
  function liveEngine(base) {
    var L = S.live;
    if (L.engines[base]) return Promise.resolve(L.engines[base]);
    if (Boot.shown) Boot.step('robot', 'on'); else liveNote('Loading the robot and its reference motions ...');
    return getJSON('live_' + base + '.json').then(function (j) {
      /* the observation and goal computation is a small graph of its own per robot, shipped inside the robot's file */
      var s = atob(j.frontend_onnx_b64), u = new Uint8Array(s.length);
      for (var i = 0; i < s.length; i++) u[i] = s.charCodeAt(i);
      j.frontend_onnx_b64 = null;
      return L.mods.ort.InferenceSession.create(u, L.mods.opt).then(function (fe) {
        return (L.engines[base] = new L.mods.Live(L.mods.mujoco, L.mods.ort, j, L.mods.policy, fe));
      });
    });
  }
  /* SOFT: download and start the simulator of the robot shown while its recording plays; switch later (softGo).
     S.liveReady names the robot whose simulator is in: a robot switched during the download or the countdown gets its
     own file loaded next (review v6, B3), and the chip never says "ready" for a robot whose file is not in. */
  function softPreload() {
    var L = S.live, base = S.base;
    if (L.loading || S.softDone || !base || !liveCan()) return;
    L.loading = true;
    if (L.mods) Boot.show();   /* the libraries are in: the chip shows the robot's own file */
    loadLive().then(function () { return liveEngine(base); }).then(function () {
      L.loading = false; liveNote('');
      return Boot.done();
    }).then(function () {
      if (S.softDone) return;
      if (S.base !== base) { softPreload(); return; }   /* switched meanwhile: that robot next */
      S.liveReady = base;
      /* go now if the visitor asked for live (Launch, a motion without a recording) or changed the body (the page shows
         its shape standing); otherwise the chip stays, says when the switch comes and offers to start now (owner,
         2026-12-09: after loading nothing on screen said that live simulation was coming). A paused recording waits. */
      if (S.wantLive || S.mode !== 'track') softGo(); else readyChip();
    }).catch(function (e) { L.loading = false; liveNote(''); Boot.hide(); fail('Live simulation could not start: ' + (e && e.message ? e.message : e)); });
  }
  function hideReadyChip() { var c = $('loadChip'); if (!c.classList.contains('ready')) return; c.hidden = true; c.classList.remove('ready'); $('loadChipGo').hidden = true; }
  /* the visitor asked for live while it loads: said on the chip, not in a notice over it */
  function wantLive() { S.wantLive = true; var t = $('loadChipText'); if (!$('loadChip').hidden && !/starts when loaded/.test(t.textContent)) t.textContent += ' \u00b7 starts when loaded'; }
  function readyChip() {
    var c = $('loadChip'); c.classList.add('ready'); c.hidden = false; $('loadChipGo').hidden = false; S.readyLeft = undefined; readyTick(); placeBanners();
  }
  function readyTick() {   /* from tick() while the chip waits: seconds until the recording's end starts live simulation */
    if (!S.liveReady || S.softDone || $('loadChip').hidden || !$('loadChip').classList.contains('ready')) return;
    if (S.liveReady !== S.base) return;
    if (S.mode !== 'track') { softGo(); return; }   /* body changed during the countdown: live now, as after the download */
    var clip = recOf(S.motion), left = null;
    if (Tour.on) { if (S.readyLeft !== 'tour') { S.readyLeft = 'tour'; $('loadChipText').textContent = 'Live simulation ready'; } return; }
    if (S.mode === 'track' && S.playing && clip) left = Math.max(0, Math.ceil((clip.n - 1 - S.frame) / S.roll.fps / S.speed + 1 - S.hold));
    if (left === S.readyLeft) return;
    S.readyLeft = left;
    $('loadChipText').textContent = 'Live simulation ready' + (left === null ? '' : (window.innerWidth < 600 ? ' \u00b7 starts in ' : ' \u00b7 starts when this motion ends, in ') + left + ' s');
  }
  function softGo() {
    hideReadyChip();
    if (S.softDone) return;
    S.softDone = true; S.wantLive = false;
    S.toastOnLive = liveCan();   /* the notice comes from startLive once live runs; otherwise startLive's own notices */
    startLive();
  }
  function toast(t) {
    var e = $('toast'); e.textContent = t; e.hidden = false; e.classList.remove('out'); liveBadge(); placeBanners();
    clearTimeout(toast.t); toast.t = setTimeout(function () { e.classList.add('out'); toast.t = setTimeout(function () { e.hidden = true; liveBadge(); }, 600); }, 3500);
  }
  /* SOFT: after the notice fades, a small standing label in its place for as long as the simulation runs live (owner,
     2026-12-09, asked whether the notice should stay) */
  function liveBadge() {
    var b = $('liveBadge');
    if (b) { var was = b.hidden; b.hidden = !(SOFT && S.mode === 'live' && $('toast').hidden); if (was && !b.hidden) placeBanners(); }   /* kept while a slider is dragged: no flicker (owner: "常驻") */
  }
  /* SOFT: achieved speed of live simulation, in the status pill when it is slower than real time */
  function liveRate() {   /* wall clock: the frame step is capped at 0.1 s, so summed steps overstate a slow computer */
    var L = S.live, eng = L.engine, f = eng.f, now = performance.now();
    /* a new window whenever the motion restarts (a body change restarts it at frame 0: compared with the last frame seen,
       not with the window's first, which may itself be 0), the robot changes, or the simulation stood still on purpose
       (rStale: a slider held, a pause, a hidden tab). Not on a time gap: a very slow computer has long gaps between
       frames and must still see its speed. Before this, a body change read as "0.3x real time" on a fast computer. */
    var fresh = L.rEng !== eng || L.rfl === undefined || f < L.rfl || L.rStale;
    if (L.rClear || L.rEng !== eng) {   /* a new robot or body: no old figure, and the first window (first policy runs are slower) is not shown */
      L.rClear = false; L.rWarm = true;
      $('liveBadgeText').textContent = 'Live simulation in your browser';
    }
    L.rEng = eng; L.rfl = f; L.rStale = false;
    if (fresh || eng.done || !S.playing) { L.rf0 = f; L.rt0 = now; return; }
    if (now - L.rt0 < 3000) return;
    var r = (f - L.rf0) / 50 / ((now - L.rt0) / 1000) / S.speed, p = $('livePill');
    L.rf0 = f; L.rt0 = now;
    if (L.rWarm) { L.rWarm = false; return; }
    if (p) p.textContent = 'Live: simulated in this tab' + (r < 0.95 ? ', ' + fmt(r, r < 0.1 ? 2 : 1) + '\u00d7 real time on this computer' : '');
    $('liveBadgeText').textContent = 'Live simulation in your browser' + (r < 0.95 ? ' \u00b7 ' + fmt(r, r < 0.1 ? 2 : 1) + '\u00d7 real time' : '');
  }
  /* the simulator's state now, copied: the drawn links and, with the monitor on, the reference's links */
  function liveSnap() {
    var eng = S.live.engine, sim = eng.drawBodies ? eng.drawBodies(S.model.bodies) : null;
    if (!sim) return null;
    var ghost = S.monitor && eng.ghostBodies ? eng.ghostBodies(S.model.bodies, true) : null;
    return { sim: snapOf(sim), ghost: ghost ? snapOf(ghost) : null, f: eng.f };
  }
  /* Show the simulator's state as it is now, and start the between-steps buffer again from it. */
  function drawLive() {
    var eng = S.live.engine;
    var sim = eng.drawBodies ? eng.drawBodies(S.model.bodies) : null;   /* null: this robot's files do not name its bodies */
    if (sim) applySim(sim, S.rr);
    else { var sc = isReal() ? null : S.scales; applyPose(Core.fk(S.model, eng.readPose(), sc), sc, S.rr); }
    var ghost = S.monitor && sim && eng.ghostBodies ? eng.ghostBodies(S.model.bodies, true) : null;
    T.ghost.visible = !!ghost;
    if (ghost) placeGhost(ghost);
    S.live.buf = sim ? [{ sim: snapOf(sim), ghost: ghost ? snapOf(ghost) : null, f: eng.f }] : [];
    S.live.alpha = 0;
    liveReadouts();
  }
  function liveReadouts() {
    var eng = S.live.engine, c = eng.clips[eng.ci];
    $('trace').hidden = !(TRACE && S.monitor);
    if (TRACE && S.monitor) monitorTrace(eng);
    $('scrub').max = c.frames - 1;
    $('scrub').value = eng.f;
    $('time').textContent = fmt(eng.f / 50, 2) + ' / ' + fmt((c.frames - 1) / 50, 2) + ' s';
    var hud = $('liveHud');
    if (hud && eng.ms.n) {
      hud.textContent = 'joints ' + fmt(eng.jointError() * 57.2958, 1) + ' deg off the reference, pelvis height error ' + fmt(eng.err[0] * 100, 1) + ' cm, ' + fmt((eng.ms.frontend + eng.ms.policy + eng.ms.physics) / eng.ms.n, 1) + ' ms per step' +
        (eng.failed >= 0 ? ', failed at ' + fmt(eng.failed / 50, 2) + ' s' + (eng.selfDeeper > 0.02 ? ' (links of this body overlap by ' + fmt(1000 * eng.selfDeeper, 0) + ' mm at the start, which alone can make a motion fail)' : '') : '') +
        (c.carried ? ', reference carried over from ' + c.carried.from + ' in ' + fmt(c.carried.ms / 1000, 2) + ' s' : '') +
        (c.ik ? ', reference retargeted in ' + fmt(c.ik.ms / 1000, 2) + ' s' : (c.ikError ? ', retargeting failed (simple refit used)' : ''));
      hud.className = 'pill' + (eng.failed >= 0 ? ' bad' : '');
    }
  }
  function tickLive(dt) {
    var L = S.live, eng = L.engine;
    if (S.smooth && L.buf.length) { tickLiveSmooth(dt); return; }
    if (eng.done) {
      L.hold += dt;
      if (L.hold > 1.0 && !L.busy) { eng.reset(); L.hold = 0; L.acc = 0; drawLive(); }
      return;
    }
    if (L.busy) return;
    L.acc = Math.min(3, L.acc + dt * 50 * S.speed);
    var n = Math.floor(L.acc);
    if (n < 1) return;
    L.acc -= n; L.busy = true;
    (function run(k) { return k ? eng.step().then(function () { return run(k - 1); }) : Promise.resolve(); })(n)
      .then(function () { L.busy = false; if (S.mode === 'live' && L.engine === eng) drawLive(); })
      .catch(function (e) { L.busy = false; setPlaying(false); fail('Live simulation stopped: ' + (e && e.message ? e.message : e)); });
  }
  /* The screen shows the pose between buf[0] and buf[1], alpha of the way. The simulation is kept one step ahead
     (buf[2]), because a step is computed asynchronously and must be there when alpha passes 1. So the picture is 20 to
     40 ms behind the simulator, which nobody sees, and no screen frame repeats or skips a step. On a machine that
     computes slower than real time the picture waits at buf[1]: the motion slows down, as before. */
  function tickLiveSmooth(dt) {
    var L = S.live, eng = L.engine, buf = L.buf, adv = Math.min(3, dt * 50 * S.speed);
    if (buf.length >= 2) L.alpha += adv;
    while (L.alpha >= 1 && buf.length >= 3) { buf.shift(); L.alpha -= 1; }
    if (L.alpha > 1) L.alpha = 1;
    var ended = eng.done && !L.busy && (buf.length < 2 || (buf.length === 2 && L.alpha >= 1));
    if (ended) {
      L.hold += dt;
      if (L.hold > 1.0) { eng.reset(); L.hold = 0; L.acc = 0; drawLive(); }
      return;
    }
    if (buf.length >= 2) applyLiveMix(buf[0], buf[1], L.alpha);
    var want = 2 + Math.max(1, Math.ceil(adv));
    if (!L.busy && !eng.done && buf.length < want) {
      L.busy = true;
      (function run() {
        return eng.step().then(function () {
          if (S.mode !== 'live' || L.engine !== eng) return;
          var sn = liveSnap(); if (sn) L.buf.push(sn);   /* L.buf: the buffer may have been started again meanwhile */
          liveReadouts();
          if (L.buf === buf && !eng.done && buf.length < want && !L.pendingBody) return run();
        });
      })().then(function () { L.busy = false; })
        .catch(function (e) { L.busy = false; setPlaying(false); fail('Live simulation stopped: ' + (e && e.message ? e.message : e)); });
    }
  }
  function startTrack() {
    if (!S.model || !S.roll) return;
    if (!recOf(S.motion)) {
      /* No stored recording (only 12 motions per robot have one): simulate it live instead of stopping on a notice.
         Reported 2026-12-09 by a collaborator: in recorded mode, clicking such a motion left the previous one on screen. */
      if (liveCan()) {
        toPreview();
        if (SOFT && !S.softDone) {
          if (S.liveReady === S.base) { softGo(); return; }
          if (S.live.loading) { wantLive(); return; }   /* starts when the download ends; the chip says so */
          S.softDone = true;   /* no preload ran (reduced motion, data saver, ?live=0, a failed one): the ordinary start */
        }
        startLive(); return;
      }   /* the standing robot, not the old recording's last frame, while the robot's file loads */
      $('noticeText').textContent = 'This motion has no stored recording. Press "Launch live simulation" to simulate it in your browser.';
      $('notice').hidden = false; S.mode = 'preview'; refreshBody(); drawPreview();
      return;
    }
    if (!isReal()) {
      var needRef = S.cfg.sliders.some(function (s) { return s.changes_reference && Math.abs(S.coords[s.id] - S.cfg.base_coords[S.base][s.id]) > 1e-9; });
      $('noticeText').textContent = 'The recording exists for the original robot only. ' + (liveCan() ? 'Press "Launch live simulation" to simulate this body in your browser.' :
        (hasLive() ? 'On this robot, changed proportions are a shape preview only.' : 'On this robot, a changed body is a shape preview only.'));
      $('notice').hidden = false;
      return;
    }
    $('notice').hidden = true;
    S.mode = 'track';
    S.frame = 0; S.hold = 0; S.acc = 0;
    refreshBody();
    drawFrame();
    cam.target.x = S.rootScene[0]; cam.target.z = S.rootScene[2];
    setPlaying(true);
  }
  function topOfRobot() {
    var top = 0, v = new THREE.Vector3();
    T.parts.forEach(function (p) { var b = p.geo0.boundingBox; for (var c = 0; c < 8; c++) top = Math.max(top, v.set(c & 1 ? b.max.x : b.min.x, c & 2 ? b.max.y : b.min.y, c & 4 ? b.max.z : b.min.z).applyMatrix4(p.mesh.matrix).z); });
    return top;
  }
  function selectBase(base, autoplay) {
    var ticket = ++S.loading;
    Array.prototype.forEach.call($('basePop').querySelectorAll('[data-base]'), function (c) { c.setAttribute('aria-pressed', c.getAttribute('data-base') === base ? 'true' : 'false'); });
    var p = S.cache[base] ? Promise.resolve(S.cache[base]) : Promise.all([getJSON('base_' + base + '.json'), getJSON('roll_' + base + '.json')]).then(function (a) {
      Object.keys(a[1].clips).forEach(function (k) { var c = a[1].clips[k]; c.rootArr = Core.f32(c.root); c.restArr = Core.i16(c.rest); c.root = null; c.rest = null; });
      S.cache[base] = a;
      return a;
    });
    return p.then(function (a) {
      if (ticket !== S.loading) return;
      S.base = base; S.model = a[0]; S.roll = a[1];
      document.body.classList.toggle('agent', !!agentOf(base));
      if (!motionsHere().some(function (m) { return m.id === S.motion; })) S.motion = S.cfg.motions[4].id;
      S.t0 = Core.targets(S.cfg.base_coords[base], S.cfg.laws);
      buildRobot(S.model);
      $('baseName').textContent = agentOf(base) ? agentOf(base).label : base;
      resetBody();
      drawMotions();
      S.mode = 'preview';
      refreshBody();
      drawPreview();
      selectPart(S.part || 'legs');
      S.realRoot = S.rootScene[1];   /* the real robot stands here: the camera is set from it */
      if (agentOf(base)) S.realRoot = Math.max(S.realRoot, topOfRobot() / 1.74);   /* 1.74: g1's height over its hips' */
      cam.target.set(S.rootScene[0], 1.2 * S.realRoot, S.rootScene[2]); cam.jump = true;
      if (autoplay && !reduce) startTrack(); else toPreview();
      if (SOFT && !S.softDone && S.live.index && S.liveReady !== base) { hideReadyChip(); autoLive(S.live.index); }   /* this robot's own file, before live */
    }).catch(function (e) { fail('Could not load robot ' + base + ': ' + e.message); });
  }

  /* ---------------- a robot of the visitor's own: one MJCF text file, checked and converted in this tab (robotfile.js) ---------------- */
  function copyText(text, btn) {
    var old = btn.textContent, shown = function () { btn.textContent = 'Copied'; setTimeout(function () { btn.textContent = old; }, 1600); };
    var byHand = function () {
      var c = document.createElement('textarea'), ok = false; c.value = text; c.style.cssText = 'position:fixed;top:0;left:0;opacity:0'; document.body.appendChild(c); c.select();   /* plain http: no clipboard API, but a click may still copy */
      try { ok = document.execCommand('copy'); } catch (e) { ok = false; }
      document.body.removeChild(c); if (ok) return shown();
      var t = $('fileText'); t.value = text; t.hidden = false; $('filePanel').hidden = false; t.focus(); t.select(); };   /* no clipboard access: the text, selected, to copy by hand */
    if (navigator.clipboard && navigator.clipboard.writeText) navigator.clipboard.writeText(text).then(shown, byHand); else byHand();
  }
  function showFileResult(name, out) {
    var list = function (id, a) { var e = $(id); e.innerHTML = a.map(function () { return '<li></li>'; }).join(''); Array.prototype.forEach.call(e.children, function (li, i) { li.textContent = a[i]; }); };
    $('fileTitle').textContent = name + (out.ok ? ' passed the check' : ': ' + out.errors.length + (out.errors.length === 1 ? ' thing' : ' things') + ' to fix before it can run');
    list('fileMsgs', out.errors); list('fileNotes', out.notes);
    $('fileNoteBox').hidden = !out.notes.length; $('fileNoteBox').open = false; $('fileNoteHead').textContent = out.notes.length + (out.notes.length === 1 ? ' note' : ' notes');
    S.fileText = 'Check of ' + name + ' by the Build-your-own-robot page: ' + (out.ok ? 'passed' : 'not passed') + '\n' + (out.errors.map(function (e) { return 'ERROR ' + e; }).concat(out.notes.map(function (n) { return 'NOTE ' + n; })).join('\n') || 'No messages.');
    $('fileText').hidden = true; $('fileCopy').hidden = $('fileAgain').hidden = out.ok; $('filePanel').hidden = false;
    if (!out.ok) $('filePanel').scrollIntoView({ block: 'nearest' });   /* on a phone the panel is under the 3D view */
    clearTimeout(S.fileTimer);
    if (out.ok) S.fileTimer = setTimeout(function () { if (!$('fileNoteBox').open && $('fileText').hidden) $('filePanel').hidden = true; }, 6000);   /* a pass needs no answer: out of the robot's way, unless its notes are being read */
  }
  /* what was given: one robot.xml, the zip of a modelled robot (robot.xml, robot_meta.json, meshes/, textures/), or that folder dropped on the page */
  function readGiven(mod, given, ref, opt) {
    if (typeof given === 'string') return Promise.resolve(mod.readRobot(S.live.mods.mujoco, given, ref, opt));
    return Promise.resolve(given instanceof Map ? given : mod.unzip(given)).then(function (files) { return mod.readFolder(S.live.mods.mujoco, files, ref, opt); });
  }
  function dropped(dt) {
    var e = dt.items && dt.items[0] && dt.items[0].webkitGetAsEntry && dt.items[0].webkitGetAsEntry(), files = new Map();
    if (!e || !e.isDirectory) return null;
    var walk = function (d, at) {
      return new Promise(function (ok, no) { var r = d.createReader(), all = [], more = function () { r.readEntries(function (a) { if (!a.length) ok(all); else { all = all.concat(Array.from(a)); more(); } }, no); }; more(); })
        .then(function (a) { return Promise.all(a.map(function (c) {
          if (c.isDirectory) return /^(ref|meshes|textures|assets|[^.]*)$/.test(c.name) ? walk(c, at + c.name + '/') : null;
          if (!/\.(xml|json|obj|stl|msh|png|jpe?g)$/i.test(c.name)) return null;
          return new Promise(function (ok, no) { c.file(ok, no); }).then(function (f) { return f.arrayBuffer(); }).then(function (b) { files.set(at + c.name, new Uint8Array(b)); });
        })); });
    };
    return walk(e, '').then(function () { return { name: e.name, files: files }; });
  }
  function loadRobotFile(text, name) {
    var L = S.live, id = 'yours';
    if (!L.index) { fail('The files of the live simulation did not load.'); return Promise.resolve(false); }
    $('basePop').hidden = true; $('baseBtn').setAttribute('aria-expanded', 'false'); $('ownPop').hidden = true; $('ownBtn').setAttribute('aria-expanded', 'false');
    toPreview();
    return loadLive().then(function () {
      Boot.step('robot', 'on');
      return Promise.all([import(new URL('robotfile.js', document.baseURI).href), L.refFile || (L.refFile = getJSON('live_g1.json'))]);
    }).then(function (a) {
      var ref = a[1];
      return new Promise(function (go) { setTimeout(go, 30); }).then(function () { return readGiven(a[0], text, ref, { id: id, cfg: S.cfg }); }).then(function (out) { return [ref, out]; });
    }).then(function (a) {
      var ref = a[0], out = a[1];
      showFileResult(name, out);
      if (!out.ok) return Boot.done().then(function () { return false; });
      /* the observation graph is the reference robot's: its tables are filled for this robot */
      if (!L.refFront) { var s = atob(ref.frontend_onnx_b64), u = new Uint8Array(s.length); for (var i = 0; i < s.length; i++) u[i] = s.charCodeAt(i); L.refFront = L.mods.ort.InferenceSession.create(u, L.mods.opt); }
      return L.refFront.then(function (fe) {
        L.engines[id] = new L.mods.Live(L.mods.mujoco, L.mods.ort, out.live, L.mods.policy, fe);
        S.cache[id] = [out.base, { base: id, set: 'none', body: 'real', fps: 50, q_scale: 5000, clips: {} }];
        if (S.cfg.bases.indexOf(id) < 0) { S.cfg.bases.push(id); L.index.bodies.push(id); L.index.geometry.push(id); }
        S.cfg.base_coords[id] = out.coords;   /* where the sliders stand for this robot */
        S.cfg.agent = S.cfg.agent || {};
        S.cfg.agent[id] = { label: (out.title || name.replace(/\.[A-Za-z0-9]+$/, '')).replace(/[^\w .-]/g, '').slice(0, 24) || 'yours', carry: 'g1' };
        drawChips();
        return selectBase(id, true).then(function () { return true; });
      });
    }).catch(function (e) { Boot.hide(); fail('Could not read the robot file: ' + ((e && e.message) || e)); return false; });
  }
  function robotFileControls() {
    var take = function (f) { if (f) (/\.zip$/i.test(f.name) ? f.arrayBuffer() : f.text()).then(function (t) { loadRobotFile(t, f.name); }); };
    [$('fileBtn'), $('fileAgain')].forEach(function (b) { b.addEventListener('click', function () { $('fileIn').click(); }); });
    $('baseBtn').addEventListener('click', function () { $('filePanel').hidden = true; });   /* the menu opens over the same corner */
    var pop = $('ownPop'), own = $('ownBtn'), open = function (on) {
      pop.hidden = !on; own.setAttribute('aria-expanded', on ? 'true' : 'false'); if (!on) return;
      $('filePanel').hidden = true; pop.style.left = Math.max(16, Math.min(own.getBoundingClientRect().left, window.innerWidth - pop.offsetWidth - 16)) + 'px';
    };
    own.addEventListener('click', function () { open(pop.hidden); });
    document.addEventListener('pointerdown', function (e) { if (!pop.hidden && !pop.contains(e.target) && !own.contains(e.target)) open(false); });
    $('fileIn').addEventListener('change', function () { var f = this.files[0]; this.value = ''; take(f); });
    [['promptBtn', 'robot_prompt.txt'], ['promptFullBtn', 'robot_prompt_detailed.txt']].forEach(function (p) {
      $(p[0]).addEventListener('click', function () {
        fetch(p[1]).then(function (r) { if (!r.ok) throw new Error('HTTP ' + r.status); return r.text(); }).then(function (t) { copyText(t, $(p[0])); }).catch(function (e) { fail('Could not load the prompt: ' + e.message); });
      });
    });
    $('fileCopy').addEventListener('click', function () { copyText(S.fileText || '', $('fileCopy')); });
    $('fileClose').addEventListener('click', function () { $('filePanel').hidden = true; });
    window.addEventListener('dragover', function (e) { e.preventDefault(); });
    window.addEventListener('drop', function (e) { e.preventDefault(); var d = e.dataTransfer, folder = d && dropped(d); if (folder) folder.then(function (r) { loadRobotFile(r.files, r.name); }, function (x) { fail('Could not read the folder: ' + ((x && x.message) || x)); }); else take(d && d.files[0]); });
  }

  /* ---------------- loop ---------------- */
  function tick(now) {
    requestAnimationFrame(tick);
    if (SPLIT && S.segMode !== S.mode) {   /* the two mode buttons show which picture this is */
      S.segMode = S.mode;
      $('liveBtn').setAttribute('aria-pressed', S.mode === 'live' ? 'true' : 'false');
      $('trackBtn').setAttribute('aria-pressed', S.mode === 'track' ? 'true' : 'false');
    }
    var dt = Math.min(0.1, (now - (S.last || now)) / 1000);
    S.last = now;
    if (S.mode === 'track' && S.playing && recOf(S.motion)) {
      var clip = recOf(S.motion);
      if (S.frame >= clip.n - 1) {
        S.hold += dt;
        if (S.hold > 1.0) { S.frame = 0; S.hold = 0; if (SOFT && S.liveReady === S.base && !S.softDone && !Tour.on) softGo(); }   /* not under a tour: it starts when the tour ends */
      } else {
        S.frame = Math.min(clip.n - 1, S.frame + dt * S.roll.fps * S.speed);
      }
      drawFrame();
    }
    if (SOFT) readyTick();
    if (S.mode === 'live' && S.live.pendingBody && !S.live.busy && S.live.engine && !(now < S.live.editUntil)) {
      S.live.pendingBody = false; S.live.editing = false; applyLiveBody(); S.live.acc = 0; S.live.hold = 0; refreshBody(); S.skinDirty = true; reskin(); drawLive();
    }
    if (S.mode === 'live' && S.playing && S.live.engine && !S.live.editing) { tickLive(dt); if (SOFT) liveRate(); }
    else S.live.rStale = true;   /* the speed read-out starts a new window when the simulation runs again */
    if (S.skinDirty) reskin();   /* before the picture: the shells of the body as it is now */
    if (S.rootScene && !cam.hold) {   /* cam.hold: a recording keeps the camera where it is */
      var k = 1 - Math.exp(-dt * 4);
      cam.target.x += (S.rootScene[0] - cam.target.x) * k;
      cam.target.z += (S.rootScene[2] - cam.target.z) * k;
      /* The camera does not answer to the sliders: its distance and the height it looks at are set once per robot
         from the real robot's size (S.realRoot), so that a body made longer or shorter is seen to grow or shrink.
         Only a body that goes down to the floor (crawl, kneel) pulls the view down with it. */
      var real = S.realRoot || S.rootScene[1];
      /* looked at a little above the real robot's hips, from far enough that the longest legs and torso of the range still fit */
      cam.target.y += (Math.min(1.9, Math.max(0.22, 1.2 * (S.mode === 'preview' ? real : Math.min(real, S.rootScene[1] + 0.3 * real)))) - cam.target.y) * k;
      var want = cam.fixed ? cam.fixed : Math.max(1.5, Math.min(14, 4.2 * Math.max(0.9, Math.min(2.2, 1.32 * real / 0.79)) * cam.zoom));
      if (cam.jump) { cam.dist = want; cam.jump = false; } else cam.dist += (want - cam.dist) * k;
      if (T.ring) T.ring.position.set(cam.target.x, -cam.target.z, 0.004);
    }
    if (T.parts && S.hlT !== undefined) {
      S.hlT += dt;
      var glow = (S.mode === 'preview' ? 0.03 : 0) + 0.45 * Math.exp(-S.hlT * 2.2);
      if (glow !== S.hlLast) { S.hlLast = glow; T.parts.forEach(function (p) { if (p.lit) p.mesh.material.emissiveIntensity = glow; }); }
    }
    var ce = Math.cos(cam.el);
    T.camera.position.set(cam.target.x + cam.dist * ce * Math.sin(cam.az), cam.target.y + cam.dist * Math.sin(cam.el), cam.target.z + cam.dist * ce * Math.cos(cam.az));
    T.camera.lookAt(cam.target);
    T.sun.position.set(cam.target.x + 8 * T.sunDir[0], 8 * T.sunDir[1], cam.target.z + 8 * T.sunDir[2]);
    T.sun.target.position.set(cam.target.x, 0, cam.target.z);
    T.rim.position.set(cam.target.x + 8 * T.rimDir[0], 8 * T.rimDir[1], cam.target.z + 8 * T.rimDir[2]);
    T.rim.target.position.set(cam.target.x, 0, cam.target.z);
    T.renderer.render(T.scene, T.camera);
  }

  /* For recording the live simulation frame by frame (scripts/demo_v1/record_live_v1.mjs): whole control steps on
     request, with the clock out of the loop, so a slow renderer still gives an evenly timed clip. */
  window.demoHook = {
    loadRobot: function (text, name) { return loadRobotFile(text, name || 'robot.xml'); },
    fileResult: function () { return S.fileText || null; },
    state: function () {
      var e = S.live.engine;
      return { mode: S.mode, base: S.base, motion: S.motion, playing: S.playing, busy: S.live.busy, pending: !!S.live.pendingBody,
        f: e ? e.f : -1, frames: e ? e.clips[e.ci].frames : 0, failed: e ? e.failed : -1, err: e ? e.maxErr.slice() : null, mass: e ? e.totalMass : null,
        frame: S.frame, ready: !!S.liveReady, softDone: !!S.softDone, failMsg: $('err').hidden ? null : $('err').textContent };
    },
    skin: function (check) { if (check !== undefined) S.skinCheck = !!check; return Object.assign({ editing: !!S.live.editing, dirty: !!S.skinDirty, ready: !!S.skinReady }, S.skinInfo || {}); },
    step: function (n) {
      var eng = S.live.engine;
      setPlaying(false);
      return (function run(k) { return k && !eng.done ? eng.step().then(function () { return run(k - 1); }) : Promise.resolve(); })(n).then(function () { drawLive(); return eng.f; });
    },
    reset: function () { var eng = S.live.engine; setPlaying(false); eng.reset(); drawLive(); S.live.hclock = 0; S.live.hstep = 0; S.live.hs = null; return eng.f; },
    smooth: function (on) { if (on !== undefined) S.smooth = !!on; return S.smooth; },
    /* For recordings of what a screen shows: advance the screen's clock by dt seconds (1/60 for a 60 Hz screen) from
       the last reset. The simulation is stepped to the whole steps passed so far, as the page's loop does. Then
       show(smooth) draws either the newest step (how the page drew before) or the pose between the last two steps
       at the screen's time, one step behind (how it draws with smooth on). Deterministic: no wall-clock time. */
    advance: function (dt) {
      var L = S.live, eng = L.engine;
      setPlaying(false);
      if (!L.hs) { L.hs = [liveSnap(), liveSnap()]; L.hclock = 0; L.hstep = 0; }
      L.hclock += dt * 50;
      var target = Math.floor(L.hclock + 1e-9);
      return (function run() {
        if (L.hstep >= target || eng.done) return Promise.resolve();
        return eng.step().then(function () { L.hstep++; L.hs = [L.hs[1], liveSnap()]; return run(); });
      })().then(function () { return { f: eng.f, done: eng.done, clock: L.hclock, step: L.hstep }; });
    },
    show: function (smooth) {
      var L = S.live, t = smooth ? Math.max(0, Math.min(1, L.hclock - L.hstep)) : 1;
      applyLiveMix(L.hs[0], L.hs[1], t);
      liveReadouts();
      return t;
    },
    camera: function (c) { Object.keys(c).forEach(function (k) { cam[k] = c[k]; }); if (c.dist) { cam.fixed = c.dist; cam.jump = true; }   /* a recording sets the distance itself */ return { az: cam.az, el: cam.el, dist: cam.dist }; }
  };

  /* ---------------- guide ---------------- */
  /* A tour in the manner of a game tutorial (owner, 2026-12-09: "最好是有个……你能像这个游戏教程一样给个指引"): one control
     at a time in a spotlight, a card next to it. It opens only from the large "How to play" button (owner, same day: "8个
     步骤太长了……可以是打开直接玩，然后……一个大的button 点开是八步教程"); the page itself opens straight into play.
     ?tour=1 opens it at load (tests). */
  var TOUR = [
    { t: 'Build your own robot', p: 'One policy moves every robot on this page. Change a robot’s body, pick a motion, and watch the same policy track it, simulated live in your browser.' },
    { el: '#baseBtn|#bases', tab: 'body', t: 'Pick a robot', p: 'Start from one of 8 humanoid robots the policy was trained on.' },
    { el: '#presets', tab: 'body', t: 'Or start from a recipe', p: 'Wide hips, long legs, stocky, Hulk, or a random body drawn the way the training bodies were.' },
    { el: '.side', tab: 'body', t: 'Change the body', p: 'Pick a body part, then drag its sliders. Every slider stays inside the range the training bodies covered.' },
    { el: '#cats', tab: 'motion', t: 'Pick a kind of motion', p: 'Dance, act it out, walk and run, warm up, or gestures.' },
    { el: '#motions', tab: 'motion', t: 'Pick a motion', p: 'The robot starts it at once. The dot shows whether the original robot passed the motion in our simulation: round for a pass, square for a fail.' },
    { el: '#monBtn', tab: 'motion', t: 'See the reference motion', p: 'Turn Reference on to see the reference motion, the motion the policy is asked to follow, as a see-through blue robot.' },
    { t: 'Your turn', p: 'Most bodies you can build here are new to the policy. Drag the 3D view to look around. How to play, at the top, shows this tour again.' }
  ];
  /* The first visit opens a 3-step tour by itself (owner, 2026-12-09 evening: "强制一个3步的新手教程……做3步新手教程的
     时候，刚好这手机就在加载这个 simulator"): live simulation downloads behind it, its card says how far, and the end of
     the tour starts live simulation when it is in. Shown once per browser (localStorage); ?tour=3 shows it again,
     ?tour=0 never (recordings, tests). "How to play" keeps the 8-step tour above. */
  var TOUR3 = [
    { el: '#baseBtn|#bases', tab: 'body', t: 'Pick a robot', p: 'One policy moves all 8 robots. Start from any of them.' },
    { el: '#presets', tab: 'body', t: 'Change its body', p: 'Try a recipe, or pick a body part and drag its sliders.' },
    { el: '#motions', tab: 'motion', t: 'Pick a motion', p: 'The same policy tracks it on the body you built, simulated live in your browser.' }
  ];
  var Tour = {
    i: 0, on: false, el: null, timer: 0, steps: TOUR,
    start: function (steps) {
      this.steps = steps || TOUR;
      this.on = true; this.i = 0; $('tour').hidden = false; $('topBtn').hidden = true; document.body.classList.add('touring'); this.show();
      var self = this; clearInterval(this.timer); this.timer = setInterval(function () { self.place(); }, 250);   /* panels change size while it is up */
    },
    /* back to the top of the page, where the 3D view is: on a phone the later steps scroll the page down to the motions
       and the monitor button (owner, 2026-12-09: "start playing 的时候要跳转回这个主页面") */
    end: function () {
      this.on = false; $('tour').hidden = true; clearInterval(this.timer); document.body.classList.remove('touring');
      if (this.steps === TOUR3) try { localStorage.setItem('byor_tour3', '1'); } catch (e) {}
      if (SPLIT) setTab('body');   /* building the body is the main thing; the motion keeps playing */
      if (window.scrollY > 0) window.scrollTo({ top: 0, behavior: reduce ? 'auto' : 'smooth' });
      if (SOFT && S.liveReady === S.base && !S.softDone) softGo();   /* loaded during the tour: live now */
      else if (SOFT && S.liveReady === S.base) readyTick();
      topWatch();
    },
    go: function (d) {
      var n = this.i + d;
      if (n < 0) return;
      if (n >= this.steps.length) { this.end(); return; }
      this.i = n; this.show();
    },
    show: function () {
      var s = this.steps[this.i];
      if (SPLIT && s.tab) setTab(s.tab);
      var el = null;
      (s.el ? s.el.split('|') : []).some(function (q) { var e = document.querySelector(q); if (e && !e.hidden && e.getClientRects().length) { el = e; return true; } return false; });
      this.el = el;
      $('tourStep').textContent = (this.i + 1) + ' / ' + this.steps.length;
      $('tourTitle').textContent = s.t;
      $('tourText').textContent = s.p;
      $('tourBack').hidden = this.i === 0;
      $('tourNext').textContent = this.i === this.steps.length - 1 ? 'Start playing' : 'Next';
      if (el) showEl(el);
      this.place();
      $('tourNext').focus({ preventScroll: true });
    },
    place: function () {
      if (!this.on) return;
      tourLoad();
      var spot = $('tourSpot'), tip = $('tourTip'), el = this.el, W = innerWidth, H = innerHeight, tw = tip.offsetWidth, th = tip.offsetHeight, top, left;
      var box = function (e, x, y, w, h) { e.style.cssText = 'left:' + x + 'px;top:' + y + 'px;width:' + Math.max(0, w) + 'px;height:' + Math.max(0, h) + 'px'; };
      if (!el) {
        box($('tourD0'), 0, 0, W, H); box($('tourD1'), 0, 0, 0, 0); box($('tourD2'), 0, 0, 0, 0); box($('tourD3'), 0, 0, 0, 0);
        spot.style.cssText = 'display:none';
        top = (H - th) / 2; left = (W - tw) / 2;
      } else {
        var r = el.getBoundingClientRect(), p = 6;
        var x0 = Math.max(4, r.left - p), y0 = Math.max(4, r.top - p), x1 = Math.min(W - 4, r.right + p), y1 = Math.min(H - 4, r.bottom + p);
        box($('tourD0'), 0, 0, W, y0); box($('tourD1'), 0, y1, W, H - y1); box($('tourD2'), 0, y0, x0, y1 - y0); box($('tourD3'), x1, y0, W - x1, y1 - y0);
        box(spot, x0, y0, x1 - x0, y1 - y0);
        if (y1 + 12 + th <= H) top = y1 + 12; else if (y0 - 12 - th >= 0) top = y0 - 12 - th; else top = H - th - 12;
        left = Math.min(Math.max(12, (x0 + x1) / 2 - tw / 2), W - tw - 12);
      }
      tip.style.left = Math.round(left) + 'px'; tip.style.top = Math.round(Math.max(12, top)) + 'px';
    }
  };
  function tourMaybe() {
    var q = location.search, seen = false;
    if (/[?&]tour=1/.test(q)) { Tour.start(TOUR); return; }
    if (/[?&]tour=0/.test(q)) return;
    try { seen = localStorage.getItem('byor_tour3') === '1'; } catch (e) {}
    if (!seen || /[?&]tour=3/.test(q)) Tour.start(TOUR3);
  }
  /* the tour card's line about live simulation loading behind it */
  function tourLoad() {
    var e = $('tourLoad'), t = '';
    if (SOFT && !S.softDone) {
      if (S.live.loading) t = 'Loading live simulation in the background \u00b7 ' + (S.loadPct || 0) + ' %';
      else if (S.liveReady === S.base) t = 'Live simulation ready: it starts when you finish';
    }
    if (e.textContent !== t) e.textContent = t;
    e.hidden = !t;
  }
  /* bring a control into view; on a phone the 3D view stays at the top of the screen (sticky), so a control below it
     is placed just under it, a control above it (the top bar) by going back to the top */
  function showEl(el) {
    var st = SPLIT ? document.querySelector('.viewer') : $('stage').parentNode, sticky = getComputedStyle(st).position === 'sticky', r = el.getBoundingClientRect();
    if (sticky) {
      var above = !!(st.compareDocumentPosition(el) & Node.DOCUMENT_POSITION_PRECEDING);
      if (above) { if (window.scrollY > 0) window.scrollTo(0, 0); return; }
      var h = st.offsetHeight + (SPLIT ? $('etabs').offsetHeight : 0) + 10;
      if (r.top < h || r.bottom > innerHeight) window.scrollBy(0, r.top - h);
      return;
    }
    var band = visBand();   /* in the project page's frame: in view of the outer window (scrollIntoView scrolls it too) */
    if (r.top < band[0] || r.bottom > band[1]) el.scrollIntoView({ block: r.height > 0.7 * (band[1] - band[0]) ? 'start' : 'center' });
  }
  /* back to the top (owner, 2026-12-09: on a phone the sliders are below the 3D view, "新手是不知道" to scroll back up;
     "手机端包括电脑端一个回到顶部的 option"): shown when this page is scrolled, or when it sits in a frame of a longer
     page (the project page) whose top has scrolled out of view; the full-window desktop page does not scroll */
  function frameEl() { try { return window.frameElement; } catch (e) { return null; } }
  /* the part of this page that is on the screen, in this page's coordinates: all of it, or, in a frame of a longer page
     (the project page) that has scrolled, the rows of the frame inside the outer window (review v38: in the project
     page's frame the banners stayed at the frame's top, off screen) */
  function visBand() {
    var fe = frameEl(), top = 0, bot = window.innerHeight;
    if (fe) try { var fr = fe.getBoundingClientRect(), ph = fe.ownerDocument.defaultView.innerHeight, off = fr.top + fe.clientTop; top = Math.max(0, -off); bot = Math.min(bot, ph - off); } catch (e) {}
    return [top, Math.max(top, bot)];
  }
  /* the banners (loading chip, one-line notice, live label) on the ceiling of the 3D view: the top of the part of the
     view that is on screen, pushed below every control over that band (the top bar, however many rows it wraps to; an
     open robot menu), and on a wide page between the left and right panels, so the robot button, the recipes or a
     panel are never covered (owner, 2026-12-09) */
  function placeBanners() {
    var app = document.querySelector('.app'), sw = document.querySelector('.stagewrap'), sr = sw.getBoundingClientRect();
    if (!sr.width) return;
    var box = function (e) { return e && !e.hidden && e.getClientRects().length ? e.getBoundingClientRect() : null; };
    var band = visBand(), wide = !SPLIT && window.innerWidth > 900, floor = sr.bottom;
    var L = sr.left + 10, R = sr.right - 10, y = Math.max(sr.top, band[0]) + 10, covers = ['#basePop'];
    if (wide) {   /* the wide page: the view is the whole window, the controls float over it */
      var rail = box($('parts')), side = box(document.querySelector('.side')), dock = box(document.querySelector('.dock')), tb = box(document.querySelector('.top'));
      if (rail) L = Math.max(L, rail.right + 10);
      if (side) R = Math.min(R, side.left - 10);
      if (dock) floor = Math.min(floor, dock.top);
      covers = ['.top', '#basePop'];
      /* the panels start under the top bar however many rows it wraps to (at 960 px the Legs button covered "How to play") */
      var tbB = tb ? Math.round(tb.bottom - sr.top) + 'px' : '';
      if (tbB && app.style.getPropertyValue('--top-b') !== tbB) app.style.setProperty('--top-b', tbB);
    }
    var h = 0;
    ['loadChip', 'toast', 'liveBadge'].forEach(function (id) { var e = $(id); if (!e.hidden) h = Math.max(h, e.offsetHeight); });
    h = h || 34;
    for (var k = 0; k < 4; k++) {
      var moved = false;
      covers.forEach(function (q) { var r = box(document.querySelector(q)); if (r && r.right > L && r.left < R && r.bottom > y - 2 && r.top < y + h) { y = r.bottom + 8; moved = true; } });
      if (!moved) break;
    }
    y = Math.min(y, Math.max(sr.top + 10, floor - h - 10));   /* never below the view (or onto the dock): a view scrolled off the screen takes its banner with it */
    var t = Math.round(y - sr.top) + 'px', l = Math.round(L - sr.left) + 'px', rr = Math.round(sr.right - R) + 'px', st = app.style, hh = Math.round(h) + 'px';
    if (st.getPropertyValue('--ceil-h') !== hh) st.setProperty('--ceil-h', hh);
    if (st.getPropertyValue('--ceil-t') !== t) st.setProperty('--ceil-t', t);
    if (st.getPropertyValue('--ceil-l') !== l) st.setProperty('--ceil-l', l);
    if (st.getPropertyValue('--ceil-r') !== rr) st.setProperty('--ceil-r', rr);
  }
  /* SPLIT: move the existing controls (their handlers come with them) into a viewer and a two-tab editor */
  function splitLayout() {
    var app = document.querySelector('.app'), stage = document.querySelector('.stagewrap'), dock = document.querySelector('.dock');
    var mk = function (tag, cls, html) { var e = document.createElement(tag); if (cls) e.className = cls; if (html) e.innerHTML = html; return e; };
    var sec = function (label, nodes) { var d = mk('section', 'esec'); if (label) d.appendChild(mk('div', 'eyebrow elab', label)); nodes.forEach(function (n) { d.appendChild(n); }); return d; };
    app.classList.add('split');
    var viewer = mk('section', 'viewer'); viewer.setAttribute('aria-label', 'Viewer');
    app.insertBefore(viewer, stage);
    viewer.appendChild(stage);
    ['liveNote', 'err', 'notice'].forEach(function (id) { stage.appendChild($(id)); });
    viewer.appendChild($('status'));
    var bar = dock.querySelector('.bar'); viewer.appendChild(bar);
    $('liveBtn').textContent = 'Live simulation'; $('trackBtn').textContent = 'Recording';
    $('liveBtn').title = 'The policy moves the robot here and now, in this tab'; $('trackBtn').title = 'A recording of the original robot made in our simulation';
    $('liveBtn').classList.add('seg'); $('trackBtn').classList.add('seg');
    var tog = function (ids) { var d = mk('div', 'etog'); ids.forEach(function (id) { d.appendChild($(id)); }); return d; };
    var ed = mk('aside', 'editor card'); ed.setAttribute('aria-label', 'Editor');
    var tabs = mk('div', 'etabs', '<button type="button" role="tab" data-tab="body" aria-selected="true">Body</button><button type="button" role="tab" data-tab="motion" aria-selected="false">Motion</button>');
    tabs.id = 'etabs'; tabs.setAttribute('role', 'tablist');
    var pb = mk('div', 'epane'), pm = mk('div', 'epane');
    pb.id = 'paneBody'; pm.id = 'paneMotion'; pb.setAttribute('role', 'tabpanel'); pm.setAttribute('role', 'tabpanel'); pm.hidden = true;
    $('baseBtn').hidden = true;
    pb.appendChild(sec('Robot', [$('bases')]));
    pb.appendChild(sec('', [$('presets')]));
    pb.appendChild(sec('Body part', [$('parts'), document.querySelector('.side')]));
    pb.appendChild(tog(['massBtn', 'heavyBtn']));
    pm.appendChild(sec('', [dock.querySelector('.motionrow')]));
    pm.appendChild(tog(['monBtn', 'avoidBtn', 'smoothBtn']));
    ed.appendChild(tabs); ed.appendChild(pb); ed.appendChild(pm);
    app.insertBefore(ed, dock);
    dock.hidden = true;
    tabs.addEventListener('click', function (e) { var t = e.target.getAttribute && e.target.getAttribute('data-tab'); if (t) setTab(t); });
    /* on a phone the tab bar sticks right under the viewer: its height, kept current */
    var setVH = function () { document.documentElement.style.setProperty('--viewer-h', viewer.offsetHeight + 'px'); };
    if (window.ResizeObserver) new ResizeObserver(setVH).observe(viewer); setVH();
    S.tab = 'body';
    /* on a phone the playback bar goes to the top of the Motion tab, so the part that stays on screen is only the view,
       one line of status and the tab bar; on a wider screen it sits under the view like a video player's */
    var mq = window.matchMedia ? window.matchMedia('(max-width: 900px)') : null;
    var placeBar = function () { if (mq && mq.matches) { if (bar.parentNode !== pm) pm.insertBefore(bar, pm.firstChild); } else if (bar.parentNode !== viewer) viewer.appendChild(bar); };
    placeBar();
    if (mq) { if (mq.addEventListener) mq.addEventListener('change', placeBar); else if (mq.addListener) mq.addListener(placeBar); }
  }
  function setTab(t) {
    if (!SPLIT || S.tab === t) return;
    S.tab = t;
    Array.prototype.forEach.call($('etabs').children, function (b) { b.setAttribute('aria-selected', b.getAttribute('data-tab') === t ? 'true' : 'false'); });
    $('paneBody').hidden = t !== 'body'; $('paneMotion').hidden = t !== 'motion';
    if (getComputedStyle(document.querySelector('.viewer')).position === 'sticky') {   /* a phone: the new tab from its top, right under the tab bar */
      var ed = document.querySelector('.editor').getBoundingClientRect(), top = parseFloat(getComputedStyle($('etabs')).top) || 0;
      if (ed.top < top) window.scrollTo(0, window.scrollY + ed.top - top);
    } else $(t === 'body' ? 'paneBody' : 'paneMotion').scrollTop = 0;
  }
  function topWatch() {
    var fe = frameEl(), show = window.scrollY > 160 || !!(fe && fe.getBoundingClientRect().top < -80), b = $('topBtn');
    /* on the wide page the button sits in the dock's top-right corner, next to the row of kinds (fixed at the window's
       corner it covered Monitor in the project page's frame, review v38); on a phone it floats at the corner */
    var home = !SPLIT && window.innerWidth > 900 ? document.querySelector('.dock') : document.body;
    if (b.parentNode !== home) home.appendChild(b);
    b.hidden = !show || Tour.on;
  }
  function toTop() {
    var how = reduce ? 'auto' : 'smooth', fe = frameEl();
    if (window.scrollY > 0) window.scrollTo({ top: 0, behavior: how });
    if (fe && fe.getBoundingClientRect().top < 0) fe.scrollIntoView({ block: 'start', behavior: how });
  }
  function wireTour() {
    $('tourNext').addEventListener('click', function () { Tour.go(1); });
    $('tourBack').addEventListener('click', function () { Tour.go(-1); });
    $('tourSkip').addEventListener('click', function () { Tour.end(); });
    $('guideBtn').addEventListener('click', function () { Tour.start(TOUR); });
    $('topBtn').addEventListener('click', toTop);
    window.addEventListener('scroll', placeBanners, { passive: true });
    window.addEventListener('resize', placeBanners);
    if (window.ResizeObserver) { var ro = new ResizeObserver(placeBanners); ro.observe(document.querySelector('.top')); ro.observe(document.querySelector('.stagewrap')); ro.observe($('basePop')); }
    if (window.ResizeObserver) { ro.observe($('parts')); ro.observe(document.querySelector('.side')); ro.observe(document.querySelector('.dock')); }   /* e.g. the look switch widens the rail */
    $('baseBtn').addEventListener('click', function () { setTimeout(placeBanners, 0); });   /* the robot menu opened or closed */
    $('skinBtn').addEventListener('click', function () { setTimeout(placeBanners, 0); });
    placeBanners();
    window.addEventListener('scroll', topWatch, { passive: true });
    window.addEventListener('resize', topWatch);
    topWatch();
    /* in the project page's frame: follow the outer window's scrolling; the listeners on the outer window are removed when
       this page goes away (the phone sheet's "Back to the page" removes the frame; a listener left there would keep this
       whole page, simulator and policy included, in memory: review v38) */
    try {
      if (window.frameElement) {
        var pw = window.parent, onOuter = function () { topWatch(); placeBanners(); };
        pw.addEventListener('scroll', onOuter, { passive: true }); pw.addEventListener('resize', onOuter);
        window.addEventListener('pagehide', function () { try { pw.removeEventListener('scroll', onOuter, { passive: true }); pw.removeEventListener('resize', onOuter); } catch (e) {} });
      }
    } catch (e) {}
    document.addEventListener('keydown', function (e) {
      if (!Tour.on) return;
      if (e.key === 'Escape') Tour.end();
      else if (e.key === 'ArrowRight') { e.preventDefault(); Tour.go(1); }
      else if (e.key === 'ArrowLeft') { e.preventDefault(); Tour.go(-1); }
    }, true);
    window.addEventListener('resize', function () { Tour.place(); });
    window.addEventListener('scroll', function () { Tour.place(); }, { passive: true });
  }

  /* Open straight into live simulation (owner, 2026-12-09: "开局打开的时候就默认就加载出 simulation 的页面"); the recording
     plays behind the loading screen meanwhile. Not when the visitor's browser asks to save data (navigator.connection
     .saveData: live simulation downloads about 68 MB), asks for reduced motion, or the address has ?live=0. */
  function autoLive(ix) {
    var save = navigator.connection && navigator.connection.saveData;
    if (!ix || S.mode === 'live' || S.live.loading || S.softDone) return;
    if (!S.wantLive && (save || reduce || /[?&]live=0/.test(location.search))) return;   /* Launch pressed early counts as asked */
    if (!liveCan()) return;
    if (SOFT) softPreload(); else startLive();
  }

  /* ---------------- start ---------------- */
  if (!window.THREE) { fail('The 3D library did not load.'); return; }
  if (SPLIT) splitLayout();
  try { initScene(); } catch (e) { fail('This browser could not start the 3D view: ' + e.message); return; }
  /* In a frame of a longer page (the project page), nothing is fetched or played before the frame is in view (owner,
     2026-12-09: the default motion loads and plays when the visitor reaches the builder, the first screen stays fast).
     A page of its own starts at once. */
  function inView() {
    return new Promise(function (res) {
      var fe = frameEl();
      if (!fe || !window.IntersectionObserver) return res();
      var io = new IntersectionObserver(function (es) { if (es.some(function (e) { return e.isIntersecting; })) { io.disconnect(); res(); } });
      io.observe(document.documentElement);
    });
  }
  inView().then(function () { return getJSON('config.json'); }).then(function (cfg) {
    /* The page offers 8 of the 15 training robots (owner, 2026-12-09). The other robots' data files are still served;
       ?bases=all shows all 15. */
    var SHOWN = ['g1', 'elf3', 'rp1', 'pm01', 't1_29v2', 'z1', 'x2v2', 'n1'];
    if (!/[?&]bases=all/.test(location.search)) cfg.bases = cfg.bases.filter(function (b) { return SHOWN.indexOf(b) >= 0 || (cfg.agent && cfg.agent[b]); });
    S.cfg = cfg;
    /* the motion playing when the page opens: Hip-hop slides (owner, 2026-12-09 evening, via chat project-page: a
       default motion; chosen by test byor_motion_test_v1 v1, the only candidate of five that passed on all 8 robots x 6
       bodies (as built, the four recipes, Hulk heavy) in this page's simulation, worst error 26 % of the fail limit;
       in place, whole body, no jump, a recording on every robot so it moves at once) */
    S.motion = cfg.motions.some(function (m) { return m.id === 'm12'; }) ? 'm12' : cfg.motions[4].id;
    buildControls();
    var ixP = getJSON('live_index.json').then(function (ix) { S.live.index = ix; $('liveBtn').hidden = false; return ix; }).catch(function () { return null; });
    wireTour();
    return selectBase(cfg.bases[0], true).then(function () { ixP.then(autoLive); tourMaybe(); });
  }).then(function () { requestAnimationFrame(tick); }).catch(function (e) { fail('Could not load the page data: ' + e.message); });
})();
