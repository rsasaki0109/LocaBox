import * as THREE from "three";
import { OrbitControls } from "../../vendor/three/OrbitControls.js";
import { rng, cast, Sectors, buildWorld, buildSky, routePose, ROUTE, ROUTE_LEN, groundRefl } from "./world.js";
import { DEFAULTS, PARTS, rigGeometry, buildRig, buildCart, fovCheck } from "./model.js";
import { McapWriter, encPointCloud2, encImu, encNavSatFix, encOdometry, encTFMessage, encDiagnosticArray, POINT_STEP } from "./rosbag.js";

const $ = (id) => document.getElementById(id);
const D2R = Math.PI / 180, NS = 1e9;
const EL_MIN = -7 * D2R, EL_MAX = 52 * D2R;

// ---------------------------------------------------------------- shared state
const P = { ...DEFAULTS, mountH: 1.0 };
const S = {
  mode: "hw", rate: 1, speed: 2.0, pts: 6000, maxRange: 70, noise: 0.02, accum: 3, colorBy: "height",
  showWorld: true, imuNoise: 1, rtk: true, cam: "chase", playing: true,
};

// ---------------------------------------------------------------- renderer
const canvas = $("c");
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true });
renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

function lights(scene, strong = 1) {
  scene.add(new THREE.HemisphereLight(0xdfe8ff, 0x30343a, 1.4 * strong));
  const d = new THREE.DirectionalLight(0xffffff, 2.0 * strong); d.position.set(3, -4, 6); scene.add(d);
  const d2 = new THREE.DirectionalLight(0x9fc4ff, 0.6 * strong); d2.position.set(-4, 3, 2); scene.add(d2);
}

// ================================================================= HARDWARE VIEW
const hw = { scene: new THREE.Scene(), cam: new THREE.PerspectiveCamera(40, 1, 0.005, 100) };
hw.scene.background = new THREE.Color(0x0f1216);
lights(hw.scene);
{
  const grid = new THREE.GridHelper(1.2, 24, 0x2b313b, 0x1d222a); grid.rotation.x = Math.PI / 2; grid.position.z = -0.2; hw.scene.add(grid);
}
hw.cam.position.set(0.42, -0.52, 0.36);
hw.controls = new OrbitControls(hw.cam, canvas);
hw.controls.target.set(0, 0, 0.04); hw.controls.enableDamping = true; hw.controls.update();
hw.rig = null; hw.selected = null; hw.explode = 0;

const labelBox = $("labels");
function rebuildHwRig() {
  if (hw.rig) { hw.scene.remove(hw.rig.group); dispose(hw.rig.group); }
  hw.rig = buildRig(P);
  hw.scene.add(hw.rig.group);
  hw.rig.frames.userData.want = $("hw-frames").checked;
  hw.rig.fov.userData.want = $("hw-fov").checked;
  hw.rig.setExplode(hw.explode);
  labelBox.innerHTML = "";
  for (const id in hw.rig.parts) {
    const el = document.createElement("div"); el.className = "lbl"; el.textContent = PARTS[id].name; el.dataset.part = id;
    el.addEventListener("click", () => selectPart(id)); labelBox.appendChild(el);
  }
  for (const f of ["rig_base", "lidar_link", "gnss_link"]) {
    if (!hw.rig.frameNodes[f]) continue;
    const el = document.createElement("div"); el.className = "lbl frame"; el.textContent = f; el.dataset.frame = f; labelBox.appendChild(el);
  }
  if (hw.selected && !hw.rig.parts[hw.selected]) hw.selected = null;
  highlight();
  analyse();
}

function dispose(obj) { obj.traverse(o => { if (o.geometry) o.geometry.dispose(); if (o.material) [].concat(o.material).forEach(m => m.dispose()); }); }

function highlight() {
  if (!hw.rig) return;
  for (const id in hw.rig.parts) hw.rig.parts[id].traverse(o => {
    if (o.isMesh && o.material.emissive) o.material.emissive.setHex(id === hw.selected ? 0x1d4f7a : 0x000000);
  });
  labelBox.querySelectorAll(".lbl[data-part]").forEach(el => el.classList.toggle("sel", el.dataset.part === hw.selected));
  const card = $("part-card");
  if (!hw.selected) { card.innerHTML = '<p class="note">Click a part in the 3D view (or its label) to see its spec.</p>'; return; }
  const p = PARTS[hw.selected];
  card.innerHTML = `<h3>${p.name}</h3>` + (p.frame ? `<p class="note">frame: <code>${p.frame}</code></p>` : "") +
    "<table>" + p.spec.map(([k, v]) => `<tr><th>${k}</th><td>${v}</td></tr>`).join("") + "</table>";
}
function selectPart(id) { hw.selected = hw.selected === id ? null : id; highlight(); }

const ray = new THREE.Raycaster(), mouse = new THREE.Vector2();
let downAt = null;
canvas.addEventListener("pointerdown", e => { downAt = [e.clientX, e.clientY]; });
canvas.addEventListener("pointerup", e => {
  if (S.mode !== "hw" || !downAt || Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) > 4) return;
  const r = canvas.getBoundingClientRect();
  mouse.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
  ray.setFromCamera(mouse, hw.cam);
  const hits = ray.intersectObjects(Object.values(hw.rig.parts), true);
  const h = hits.find(x => x.object.userData.part);
  if (h) selectPart(h.object.userData.part); else { hw.selected = null; highlight(); }
});

// FOV / extrinsic analysis for the current rig parameters
function analyse() {
  const r = fovCheck(P, P.mountH), g = r.geo, o = g.lidarOrigin, pct = r.pct;
  const blind = (m) => m === Infinity ? "never (ray points up)" : m.toFixed(1) + " m";
  const rpy = (v) => v.toFixed(4);
  let html = `<table>
    <tr><th>Self-occluded FOV</th><td class="${pct > 3 ? "bad" : pct > 0.5 ? "warn" : "ok"}">${pct.toFixed(1)}%</td></tr>
    ${Object.entries(r.by).sort((a, b) => b[1] - a[1]).map(([k, v]) => `<tr><th>&nbsp;&nbsp;by ${k}</th><td>${v.toFixed(1)}%</td></tr>`).join("")}
    <tr><th>Ground blind radius @ ${P.mountH.toFixed(2)} m</th><td>front ${blind(r.blindFront)}<br>rear ${blind(r.blindRear)}</td></tr>
  </table>`;
  if (r.antenna) {
    const A = r.antenna;
    html += `<p class="note">GNSS antenna seen from LiDAR at ${A.el.toFixed(0)}° elevation, ${A.width.toFixed(0)}° wide (upper FOV edge there: ${A.edge.toFixed(0)}°).
      ${A.clear ? "Above the FOV edge — no LiDAR shadow." : "Inside the LiDAR FOV — raise the mast or move it to clear the edge."}</p>`;
  }
  $("analysis").innerHTML = html;
  const f = (v) => v.toFixed(3);
  let tf = `ros2 run tf2_ros static_transform_publisher \\\n  --x ${f(o[0])} --y ${f(o[1])} --z ${f(o[2])} --roll 0 --pitch ${rpy(g.tilt)} --yaw 0 \\\n  --frame-id rig_base --child-frame-id lidar_link`;
  if (g.gnss) tf += `\n\nros2 run tf2_ros static_transform_publisher \\\n  --x ${f(g.gnss[0])} --y ${f(g.gnss[1])} --z ${f(g.gnss[2])} --roll 0 --pitch 0 --yaw 0 \\\n  --frame-id rig_base --child-frame-id gnss_link`;
  $("tf").textContent = tf;
}

// ================================================================= SIM VIEW
const sim = { scene: new THREE.Scene(), cam: new THREE.PerspectiveCamera(55, 1, 0.05, 600) };
sim.scene.background = new THREE.Color(0x0b0e12);
sim.scene.fog = new THREE.Fog(0x0b0e12, 90, 220);
lights(sim.scene, 0.9);
sim.cam.position.set(-8, -30, 6);
sim.controls = new OrbitControls(sim.cam, canvas);
sim.controls.enableDamping = true; sim.controls.enabled = false;

const WORLD = buildWorld(11), SKY = buildSky(5);
sim.worldGroup = new THREE.Group(); sim.scene.add(sim.worldGroup);
{
  // ground texture with the road drawn on it
  const W = 160, H = 110, ppm = 12, cv = document.createElement("canvas"); cv.width = W * ppm; cv.height = H * ppm;
  const g = cv.getContext("2d");
  g.fillStyle = "#26302a"; g.fillRect(0, 0, cv.width, cv.height);
  const tx = (x) => (x + W / 2) * ppm, ty = (y) => (H / 2 - y) * ppm;
  const { A, B, R } = ROUTE;
  const rr = (off, w, color, dash) => {
    g.beginPath(); g.lineWidth = w * ppm; g.strokeStyle = color; g.setLineDash(dash ? dash.map(d => d * ppm) : []);
    const r = R + off;
    g.moveTo(tx(-A + R), ty(-B - off)); g.lineTo(tx(A - R), ty(-B - off));
    g.arc(tx(A - R), ty(-B + R), r * ppm, Math.PI / 2, 0, true);
    g.lineTo(tx(A + off), ty(B - R));
    g.arc(tx(A - R), ty(B - R), r * ppm, 0, -Math.PI / 2, true);
    g.lineTo(tx(-A + R), ty(B + off));
    g.arc(tx(-A + R), ty(B - R), r * ppm, -Math.PI / 2, Math.PI, true);
    g.lineTo(tx(-A - off), ty(-B + R));
    g.arc(tx(-A + R), ty(-B + R), r * ppm, Math.PI, Math.PI / 2, true);
    g.stroke();
  };
  rr(0, 2 * (ROUTE.roadHalf + 2.2), "#6d6f73"); rr(0, 2 * (ROUTE.roadHalf + 0.25), "#9a9ca0"); rr(0, 2 * ROUTE.roadHalf, "#2c2f34");
  rr(0, 0.15, "#e8e4d8", [3, 3]);
  const tex = new THREE.CanvasTexture(cv); tex.colorSpace = THREE.SRGBColorSpace; tex.anisotropy = 8;
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(W, H), new THREE.MeshStandardMaterial({ map: tex, roughness: 0.95 }));
  sim.worldGroup.add(ground);
  for (const p of WORLD.prims) {
    let m;
    const mat = new THREE.MeshStandardMaterial({ color: p.color, roughness: 0.85, transparent: true, opacity: 1 });
    if (p.type === "box") { m = new THREE.Mesh(new THREE.BoxGeometry(p.h[0] * 2, p.h[1] * 2, p.h[2] * 2), mat); m.position.set(...p.c); m.rotation.z = p.yaw; }
    else if (p.type === "cyl") { const geo = new THREE.CylinderGeometry(p.r, p.r, p.z1 - p.z0, 16); geo.rotateX(Math.PI / 2); m = new THREE.Mesh(geo, mat); m.position.set(p.c[0], p.c[1], (p.z0 + p.z1) / 2); }
    else { m = new THREE.Mesh(new THREE.SphereGeometry(p.r, 20, 14), mat); m.position.set(...p.c); }
    sim.worldGroup.add(m);
  }
}
const ZONES = [["Open lot", 0, -32, 2], ["Tree avenue", 47, 0, 9], ["Urban canyon", 0, 30, 36], ["Underpass", -40, 0, 7.5]];

// cart + rig
sim.cart = new THREE.Group(); sim.scene.add(sim.cart);
sim.rigHolder = new THREE.Group(); sim.cart.add(sim.rigHolder);
function rebuildSimRig() {
  for (const c of [...sim.cart.children]) if (c !== sim.rigHolder) { sim.cart.remove(c); dispose(c); }
  for (const c of [...sim.rigHolder.children]) { sim.rigHolder.remove(c); if (c !== sp.obj) dispose(c); }
  sim.cart.add(buildCart(P.mountH));
  const r = buildRig(P); r.fov.visible = false; r.frames.visible = false; r.fov.userData.want = false; r.frames.userData.want = false;
  sim.rigHolder.add(r.group, sp.obj); sim.rigHolder.position.set(0.15, 0, P.mountH);
  sp.n = 0; sp.w = 0; sp.geom.setDrawRange(0, 0);
  sim.geo = rigGeometry(P);
}

// point cloud ring buffer
const pc = { cap: 0, geom: new THREE.BufferGeometry(), write: 0, filled: 0, dirty: [] };
pc.points = new THREE.Points(pc.geom, new THREE.PointsMaterial({ size: 2.2, sizeAttenuation: false, vertexColors: true }));
pc.points.frustumCulled = false; sim.scene.add(pc.points);
function resetCloud() {
  const cap = Math.max(S.pts, Math.min(1_500_000, Math.round(S.accum * 10 * S.pts)));
  pc.cap = cap; pc.write = 0; pc.filled = 0; pc.written = 0;
  pc.pos = new Float32Array(cap * 3); pc.col = new Float32Array(cap * 3);
  pc.geom.setAttribute("position", new THREE.BufferAttribute(pc.pos, 3).setUsage(THREE.DynamicDrawUsage));
  pc.geom.setAttribute("color", new THREE.BufferAttribute(pc.col, 3).setUsage(THREE.DynamicDrawUsage));
  pc.geom.setDrawRange(0, 0);
}

// self-hit points, kept in the rig frame (child of the rig holder)
const sp = { cap: 6000, n: 0, w: 0, dirty: false };
sp.pos = new Float32Array(sp.cap * 3);
sp.geom = new THREE.BufferGeometry(); sp.geom.setAttribute("position", new THREE.BufferAttribute(sp.pos, 3));
sp.obj = new THREE.Points(sp.geom, new THREE.PointsMaterial({ color: 0xff33e6, size: 2, sizeAttenuation: false }));
sp.obj.frustumCulled = false;

// GNSS fix trail
const gt = { cap: 4000, n: 0, w: 0 };
gt.pos = new Float32Array(gt.cap * 3); gt.col = new Float32Array(gt.cap * 3);
gt.geom = new THREE.BufferGeometry();
gt.geom.setAttribute("position", new THREE.BufferAttribute(gt.pos, 3)); gt.geom.setAttribute("color", new THREE.BufferAttribute(gt.col, 3));
gt.obj = new THREE.Points(gt.geom, new THREE.PointsMaterial({ size: 5, sizeAttenuation: false, vertexColors: true, depthTest: false }));
gt.obj.frustumCulled = false; gt.obj.renderOrder = 5; sim.scene.add(gt.obj);

// ---------------------------------------------------------------- sim kinematics
const st = { t: 0, s: 0, v: S.speed, step: 0, k: 0, prev: [], imu: [], sectors: new Sectors(180), selfWorld: [], gnss: null,
  lidar: { rays: 0, returns: 0, self: 0, frameRays: 0, frameRet: 0, frameSelf: 0, rate: [] }, rtkTimer: 0, mp: [0, 0], rec: null };
const r0 = rng(99);
const bias = { a: [r0.gauss() * 0.03, r0.gauss() * 0.03, r0.gauss() * 0.03], g: [r0.gauss() * 0.002, r0.gauss() * 0.002, r0.gauss() * 0.002] };

function bumps(s) {
  const k = Math.min(1, st.v / 1.5);
  return {
    z: k * (0.008 * Math.sin(2 * Math.PI * s / 1.3) + 0.0012 * Math.sin(2 * Math.PI * s / 0.47 + 1)),
    pitch: k * (0.010 * Math.sin(2 * Math.PI * s / 1.7) + 0.0015 * Math.sin(2 * Math.PI * s / 0.61 + 2)),
    roll: k * (0.008 * Math.sin(2 * Math.PI * s / 2.3 + 0.5) + 0.0015 * Math.sin(2 * Math.PI * s / 0.53)),
  };
}
// rig_base pose in world: position + rotation matrix (ZYX: yaw, pitch, roll)
function rigPose(s) {
  const r = routePose(s), b = bumps(s);
  const cy = Math.cos(r.yaw), sy = Math.sin(r.yaw), cp = Math.cos(b.pitch), sp = Math.sin(b.pitch), cr = Math.cos(b.roll), sr = Math.sin(b.roll);
  const R = [
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
    -sp, cp * sr, cp * cr,
  ];
  // rig sits on the cart mast: 0.15 m ahead of the cart center, at mount height (lever arm through roll/pitch)
  const ox = 0.15, oz = P.mountH + b.z;
  return { x: r.x + R[0] * ox + R[2] * oz, y: r.y + R[3] * ox + R[5] * oz, z: R[6] * ox + R[8] * oz, yaw: r.yaw, pitch: b.pitch, roll: b.roll, R, cx: r.x, cy: r.y };
}
const mul = (R, v) => [R[0] * v[0] + R[1] * v[1] + R[2] * v[2], R[3] * v[0] + R[4] * v[1] + R[5] * v[2], R[6] * v[0] + R[7] * v[1] + R[8] * v[2]];
const mulT = (R, v) => [R[0] * v[0] + R[3] * v[1] + R[6] * v[2], R[1] * v[0] + R[4] * v[1] + R[7] * v[2], R[2] * v[0] + R[5] * v[1] + R[8] * v[2]];

function selfToWorld(pose) {
  const c = Math.cos(pose.yaw), s = Math.sin(pose.yaw);
  return sim.geo.self.map(p => {
    if (p.type === "box") {
      const x = pose.x + c * p.c[0] - s * p.c[1], y = pose.y + s * p.c[0] + c * p.c[1];
      return { ...p, c: [x, y, pose.z + p.c[2]], yaw: pose.yaw };
    }
    const x = pose.x + c * p.c[0] - s * p.c[1], y = pose.y + s * p.c[0] + c * p.c[1];
    return { ...p, c: [x, y], z0: pose.z + p.z0, z1: pose.z + p.z1 };
  });
}

// color maps
function turbo(t) {
  t = Math.min(1, Math.max(0, t));
  const r = 0.1357 + t * (4.5974 - t * (42.3277 - t * (130.5887 - t * (150.5666 - t * 58.1375))));
  const g = 0.0914 + t * (2.1856 + t * (4.8052 - t * (14.0195 - t * (4.2109 + t * 2.7747))));
  const b = 0.1067 + t * (12.5925 - t * (60.1097 - t * (109.0745 - t * (88.5066 - t * 26.8183))));
  return [Math.min(1, Math.max(0, r)), Math.min(1, Math.max(0, g)), Math.min(1, Math.max(0, b))];
}

function lidarChunk(pose, n, tNs) {
  const g = sim.geo, lo = mul(pose.R, g.lidarOrigin);
  const ox = pose.x + lo[0], oy = pose.y + lo[1], oz = pose.z + lo[2];
  const ct = Math.cos(g.tilt), stl = Math.sin(g.tilt);
  const N = S.pts, revs = 5, perRev = N / revs;
  let rays = 0, ret = 0, self = 0;
  for (let i = 0; i < n; i++) {
    const k = st.k++;
    const rev = Math.floor(k / perRev);
    const az = 2 * Math.PI * (k / perRev) + rev * 0.37;
    const ph = (k / perRev) * 37.3 + rev * 0.618;
    const el = EL_MIN + (EL_MAX - EL_MIN) * (0.5 - 0.5 * Math.cos(2 * Math.PI * ph));
    const ce = Math.cos(el);
    const lx = ce * Math.cos(az), ly = ce * Math.sin(az), lz = Math.sin(el);
    const d = mul(pose.R, [ct * lx + stl * lz, ly, -stl * lx + ct * lz]);
    rays++;
    const list = st.sectors.forDir(d[0], d[1]);
    const h = cast(list, ox, oy, oz, d[0], d[1], d[2], S.maxRange);
    if (!h || h.t < 0.1) continue;
    let refl, isSelf = false;
    if (h.prim) { refl = h.prim.refl; isSelf = h.prim.kind.startsWith("self:"); }
    else refl = groundRefl(ox + d[0] * h.t, oy + d[1] * h.t);
    const cosI = Math.max(0.05, Math.abs(h.nx * d[0] + h.ny * d[1] + h.nz * d[2]));
    const eff = refl * cosI;
    const reach = Math.min(S.maxRange, 40 * Math.sqrt(eff / 0.1));
    if (h.t > reach) continue;
    const t = h.t + r0.gauss() * S.noise;
    const x = ox + d[0] * t, y = oy + d[1] * t, z = oz + d[2] * t;
    ret++;
    if (st.rec) cloudPush(lx * t, ly * t, lz * t, Math.min(255, eff * 255), Math.min(3, Math.floor((el - EL_MIN) / (EL_MAX - EL_MIN) * 4)), tNs);
    if (isSelf) {
      self++;
      const v = mulT(pose.R, [x - pose.x, y - pose.y, z - pose.z]), j = sp.w * 3;
      sp.pos[j] = v[0]; sp.pos[j + 1] = v[1]; sp.pos[j + 2] = v[2];
      sp.w = (sp.w + 1) % sp.cap; sp.n = Math.min(sp.cap, sp.n + 1); sp.dirty = true;
      continue;
    }
    const w = pc.write * 3;
    pc.pos[w] = x; pc.pos[w + 1] = y; pc.pos[w + 2] = z;
    let c;
    if (S.colorBy === "height") c = turbo((z + 0.3) / 9);
    else if (S.colorBy === "intensity") c = turbo(Math.pow(eff, 0.6) * 1.1);
    else c = turbo(t / 40);
    pc.col[w] = c[0]; pc.col[w + 1] = c[1]; pc.col[w + 2] = c[2];
    pc.write = (pc.write + 1) % pc.cap; pc.filled = Math.min(pc.cap, pc.filled + 1); pc.written++;
  }
  st.lidar.frameRays += rays; st.lidar.frameRet += ret; st.lidar.frameSelf += self;
}

function gnssVisible(pos) {
  const vis = [];
  for (const s of SKY) {
    if (s.el < 10 * D2R) { vis.push(false); continue; }
    const dx = Math.cos(s.el) * Math.cos(s.az), dy = Math.cos(s.el) * Math.sin(s.az), dz = Math.sin(s.el);
    vis.push(!cast(WORLD.prims, pos[0], pos[1], pos[2], dx, dy, dz, 300, false));
  }
  return vis;
}

const FIX = { FIX: ["RTK FIX", 0.02, [0.24, 0.81, 0.56]], FLOAT: ["RTK FLOAT", 0.35, [0.96, 0.69, 0.24]], SPP: ["3D (single)", 1.4, [1, 0.45, 0.25]], NONE: ["NO FIX", 0, null] };
function gnssStep(pose, dt) {
  const ga = mul(pose.R, sim.geo.gnss);
  const pos = [pose.x + ga[0], pose.y + ga[1], pose.z + ga[2]];
  const vis = gnssVisible(pos), n = vis.filter(Boolean).length;
  let type;
  if (n < 5) type = "NONE";
  else if (!S.rtk || n < 8) type = "SPP";
  else if (n >= 11 && st.rtkTimer > 3) type = "FIX";
  else type = "FLOAT";
  st.rtkTimer = (S.rtk && n >= 11) ? st.rtkTimer + dt : 0;
  // multipath bias random walk grows as sky closes in
  const mpScale = type === "SPP" ? (n < 7 ? 1.5 : 0.6) : type === "FLOAT" ? 0.15 : 0.0;
  const decay = type === "FIX" ? 0.5 : 0.97;
  for (let i = 0; i < 2; i++) st.mp[i] = decay * st.mp[i] + r0.gauss() * mpScale * 0.25;
  const f = FIX[type];
  let fix = null;
  if (type !== "NONE") {
    fix = [pos[0] + r0.gauss() * f[1] + st.mp[0], pos[1] + r0.gauss() * f[1] + st.mp[1]];
    const i = gt.w * 3; gt.pos[i] = fix[0]; gt.pos[i + 1] = fix[1]; gt.pos[i + 2] = 0.08;
    gt.col.set(f[2], i); gt.w = (gt.w + 1) % gt.cap; gt.n = Math.min(gt.cap, gt.n + 1);
    gt.geom.attributes.position.needsUpdate = true; gt.geom.attributes.color.needsUpdate = true; gt.geom.setDrawRange(0, gt.n);
  }
  st.gnss = { type, n, vis, err: fix ? Math.hypot(fix[0] - pos[0], fix[1] - pos[1]) : null, fix: fix && [fix[0], fix[1], pos[2] + r0.gauss() * f[1] * 1.5], sigma: f[1] + Math.hypot(st.mp[0], st.mp[1]) };
  return type !== "NONE";
}

function imuStep(dt) {
  const h = st.prev; if (h.length < 3) return;
  const [p0, p1, p2] = h.slice(-3);
  // world accel of the LiDAR origin by second difference
  const lo = (p) => { const v = mul(p.R, sim.geo.lidarOrigin); return [p.x + v[0], p.y + v[1], p.z + v[2]]; };
  const a0 = lo(p0), a1 = lo(p1), a2 = lo(p2);
  const acc = [0, 1, 2].map(i => (a2[i] - 2 * a1[i] + a0[i]) / (dt * dt));
  acc[2] += 9.80665;
  // body rates from rotation increment R1^T R2 (small-angle)
  const R1 = p1.R, R2 = p2.R;
  const Rd = [0, 1, 2].map(r => [0, 1, 2].map(c => R1[r] * R2[c] + R1[3 + r] * R2[3 + c] + R1[6 + r] * R2[6 + c]));
  const w = [(Rd[2][1] - Rd[1][2]) / (2 * dt), (Rd[0][2] - Rd[2][0]) / (2 * dt), (Rd[1][0] - Rd[0][1]) / (2 * dt)];
  // into lidar_link (tilt about y)
  const ct = Math.cos(sim.geo.tilt), stl = Math.sin(sim.geo.tilt);
  const fb = mulT(p2.R, acc);
  const toL = (v) => [ct * v[0] - stl * v[2], v[1], stl * v[0] + ct * v[2]];
  const fl = toL(fb), wl = toL(w);
  const na = 0.03 * S.imuNoise, ng = 0.003 * S.imuNoise;
  st.imu.push({ t: st.t, a: fl.map((v, i) => v + bias.a[i] * S.imuNoise + r0.gauss() * na), g: wl.map((v, i) => v + bias.g[i] * S.imuNoise + r0.gauss() * ng) });
  if (st.imu.length > 1000) st.imu.splice(0, st.imu.length - 1000);
}

const DT = 1 / 200;
function simStep() {
  // cart speed follows the slider with a 1.5 m/s² limit so the IMU sees no velocity steps
  st.v += Math.max(-1.5 * DT, Math.min(1.5 * DT, S.speed - st.v));
  st.s += st.v * DT; st.t += DT; st.step++;
  const pose = rigPose(st.s);
  st.prev.push(pose); if (st.prev.length > 3) st.prev.shift();
  const tNs = Math.round(st.t * NS);
  // LiDAR frame boundary every 20 steps (10 Hz): rebuild broadphase around the sensor
  if (st.step % 20 === 1) {
    if (st.rec) st.rec.frameStart = tNs;
    const sw = selfToWorld(pose);
    st.sectors.build(WORLD.prims, WORLD.bounds, pose.x, pose.y, S.maxRange + 2, sw);
  }
  lidarChunk(pose, Math.round(S.pts / 20), tNs);
  if (st.step % 20 === 0) {
    const L = st.lidar; L.rate.push([L.frameRays, L.frameRet, L.frameSelf]); if (L.rate.length > 10) L.rate.shift();
    L.frameRays = L.frameRet = L.frameSelf = 0;
    if (st.rec) publishCloud(rec("/locabox/sensors/lidar/points", tNs));
  }
  imuStep(DT);
  if (st.rec && st.imu.length) { const s = st.imu[st.imu.length - 1], na = 0.03 * S.imuNoise, ng = 0.003 * S.imuNoise;
    bag(rec("/locabox/sensors/lidar/imu", tNs), "imu", encImu(abs(tNs), "lidar_link", s.g, s.a, ng * ng || 1e-8, na * na || 1e-8)); }
  if (sim.geo.hasGnss && st.step % 40 === 0) {
    if (gnssStep(pose, 0.2) && st.rec) {
      const g = st.gnss, [lat, lon, alt] = enuToLla(g.fix);
      bag(rec("/locabox/sensors/gnss/fix", tNs), "gnss", encNavSatFix(abs(tNs), "gnss_link", g.type === "SPP" ? 0 : 2, lat, lon, alt, g.sigma, g.sigma * 1.5));
    }
  }
  if (!sim.geo.hasGnss) st.gnss = null;
  if (st.step % 7 === 0 && st.rec) bag(rec("/locabox/ground_truth/odometry", tNs), "odom", truthOdom(pose, tNs));   // ~28.6 Hz
  if (st.step % 200 === 0 && st.rec) bag(rec("/diagnostics", tNs), "diag", encDiagnosticArray(abs(tNs), [{ level: 0, name: "locabox_rig_sim: capture", message: "simulated", hw: "rig-sim",
    values: [["build", P.build], ["lidar_points_per_s", String(S.pts * 10)], ["gnss", st.gnss ? st.gnss.type : "none"]] }]));
  st.pose = pose;
}

// ---------------------------------------------------------------- recording -> Timing Lab
// Storage (receive) timestamps get a little jitter (~0.3 ms) like a real host; header stamps stay at sensor time.
// Returns the receive time relative to the recording start (ns), or null when not recording.
function rec(topic, tNs) {
  if (!st.rec) return null;
  const r = Math.max(0, Math.round(tNs - st.rec.t0 + Math.abs(r0.gauss()) * 3e5));
  (st.rec.ts[topic] ||= []).push(r);
  return r;
}
const abs = (tNs) => st.rec.epoch + BigInt(Math.round(tNs - st.rec.t0));          // sensor time -> bag time
function bag(relNs, ch, data) { if (st.rec && relNs !== null) st.rec.mcap.write(st.rec.ch[ch], st.rec.epoch + BigInt(relNs), data); }

// raw LiDAR points of the current frame, livox_ros_driver2 layout, in lidar_link
function cloudPush(x, y, z, inten, line, tNs) {
  const R = st.rec;
  if (R.cloudN * POINT_STEP + POINT_STEP > R.cloud.length) { const u = new Uint8Array(R.cloud.length * 2); u.set(R.cloud); R.cloud = u; R.cloudDv = new DataView(u.buffer); }
  const o = R.cloudN * POINT_STEP, dv = R.cloudDv;
  dv.setFloat32(o, x, true); dv.setFloat32(o + 4, y, true); dv.setFloat32(o + 8, z, true); dv.setFloat32(o + 12, inten, true);
  dv.setUint8(o + 16, 0); dv.setUint8(o + 17, line); dv.setFloat64(o + 18, Number(abs(tNs)), true);
  R.cloudN++;
}
function publishCloud(relNs) {
  const R = st.rec; if (!R.cloudN) return;
  bag(relNs, "points", encPointCloud2(abs(R.frameStart ?? R.t0), "lidar_link", R.cloud, R.cloudN));
  R.cloudN = 0;
}

// arbitrary geodetic reference for the simulated town
const LLA0 = [35.6812, 139.7671, 40.0];
function enuToLla([e, n, u]) {
  const Re = 6378137, d = 180 / Math.PI;
  return [LLA0[0] + (n / Re) * d, LLA0[1] + (e / (Re * Math.cos(LLA0[0] / d))) * d, LLA0[2] + u];
}
function quatFromR(R) {
  const [m00, m01, m02, m10, m11, m12, m20, m21, m22] = R, tr = m00 + m11 + m22;
  let x, y, z, w;
  if (tr > 0) { const s = Math.sqrt(tr + 1) * 2; w = 0.25 * s; x = (m21 - m12) / s; y = (m02 - m20) / s; z = (m10 - m01) / s; }
  else if (m00 > m11 && m00 > m22) { const s = Math.sqrt(1 + m00 - m11 - m22) * 2; w = (m21 - m12) / s; x = 0.25 * s; y = (m01 + m10) / s; z = (m02 + m20) / s; }
  else if (m11 > m22) { const s = Math.sqrt(1 + m11 - m00 - m22) * 2; w = (m02 - m20) / s; x = (m01 + m10) / s; y = 0.25 * s; z = (m12 + m21) / s; }
  else { const s = Math.sqrt(1 + m22 - m00 - m11) * 2; w = (m10 - m01) / s; x = (m02 + m20) / s; y = (m12 + m21) / s; z = 0.25 * s; }
  return [x, y, z, w];
}
function truthOdom(pose, tNs) {
  const h = st.prev, p1 = h.length > 1 ? h[h.length - 2] : pose;
  const vW = [(pose.x - p1.x) / DT, (pose.y - p1.y) / DT, (pose.z - p1.z) / DT];
  const R1 = p1.R, R2 = pose.R;
  const Rd = [0, 1, 2].map(r => [0, 1, 2].map(c => R1[r] * R2[c] + R1[3 + r] * R2[3 + c] + R1[6 + r] * R2[6 + c]));
  const w = [(Rd[2][1] - Rd[1][2]) / (2 * DT), (Rd[0][2] - Rd[2][0]) / (2 * DT), (Rd[1][0] - Rd[0][1]) / (2 * DT)];
  return encOdometry(abs(tNs), "map", "rig_base", [pose.x, pose.y, pose.z], quatFromR(pose.R), mulT(pose.R, vW), w);
}

function startRecording() {
  const t0 = Math.round(st.t * NS), epoch = BigInt(Date.now()) * 1000000n;
  const mcap = new McapWriter();
  const ch = {
    points: mcap.addChannel("/locabox/sensors/lidar/points", "sensor_msgs/msg/PointCloud2"),
    imu: mcap.addChannel("/locabox/sensors/lidar/imu", "sensor_msgs/msg/Imu"),
    odom: mcap.addChannel("/locabox/ground_truth/odometry", "nav_msgs/msg/Odometry"),
    diag: mcap.addChannel("/diagnostics", "diagnostic_msgs/msg/DiagnosticArray"),
    tfs: mcap.addChannel("/tf_static", "tf2_msgs/msg/TFMessage"),
  };
  if (sim.geo.hasGnss) ch.gnss = mcap.addChannel("/locabox/sensors/gnss/fix", "sensor_msgs/msg/NavSatFix");
  st.rec = { t0, epoch, ts: {}, start: st.t, mcap, ch, cloud: new Uint8Array(1 << 20), cloudN: 0, frameStart: null };
  st.rec.cloudDv = new DataView(st.rec.cloud.buffer);
  if (sim.geo.hasGnss) st.rec.ts["/locabox/sensors/gnss/fix"] = [];
  // static extrinsics from the rig model
  const g = sim.geo, tfs = [{ ns: epoch, parent: "rig_base", child: "lidar_link", t: g.lidarOrigin, q: [0, Math.sin(g.tilt / 2), 0, Math.cos(g.tilt / 2)] }];
  if (g.gnss) tfs.push({ ns: epoch, parent: "rig_base", child: "gnss_link", t: g.gnss, q: [0, 0, 0, 1] });
  st.rec.ts["/tf_static"] = [0];
  mcap.write(ch.tfs, epoch, encTFMessage(tfs));
}
$("rec").addEventListener("click", () => {
  if (!st.rec) {
    startRecording();
    $("rec").textContent = "■ Stop recording"; $("rec").classList.add("on"); $("rec-out").innerHTML = "";
    return;
  }
  const dur = st.t - st.rec.start;
  const RATES = { "/locabox/sensors/lidar/points": ["sensor_msgs/msg/PointCloud2", 10], "/locabox/sensors/lidar/imu": ["sensor_msgs/msg/Imu", 200],
    "/locabox/sensors/gnss/fix": ["sensor_msgs/msg/NavSatFix", 5], "/locabox/ground_truth/odometry": ["nav_msgs/msg/Odometry", 28.6], "/diagnostics": ["diagnostic_msgs/msg/DiagnosticArray", 1],
    "/tf_static": ["tf2_msgs/msg/TFMessage", 0] };
  const blob = st.rec.mcap.finish();
  const stamp = new Date().toISOString().replace(/[-:]/g, "").slice(0, 15);
  const url = URL.createObjectURL(blob), name = `locabox-sim-${P.build}-${stamp}.mcap`;
  const topics = Object.entries(st.rec.ts).map(([name, ts]) => ({ name, type: RATES[name][0], rate: RATES[name][1], once: name === "/tf_static", ts }));
  try {
    localStorage.setItem("locabox-sim-bag", JSON.stringify({ duration: dur, created: Date.now(), build: P.build, topics }));
    $("rec-out").innerHTML = `Recorded ${dur.toFixed(1)} s. <a href="./lab.html#sim">Audit it in Timing Lab →</a>`;
  } catch (e) { $("rec-out").textContent = "Could not hand the timestamps to the Timing Lab: " + e.message; }
  $("rec-out").innerHTML += `<br><a href="${url}" download="${name}">Download ROS 2 bag (.mcap, ${(blob.size / 1e6).toFixed(1)} MB)</a>`;
  window.__locabox.lastBag = { url, name, size: blob.size };
  st.rec = null; $("rec").textContent = "● Record"; $("rec").classList.remove("on");
});

// ---------------------------------------------------------------- charts / HUD
function drawImu() {
  const cv = $("imu"), g = cv.getContext("2d"), dpr = window.devicePixelRatio || 1;
  const W = cv.clientWidth, H = cv.clientHeight; cv.width = W * dpr; cv.height = H * dpr; g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, W, H);
  const data = st.imu, cols = ["#ff4d5a", "#3ecf8e", "#4fb3ff"];
  const panes = [["accel m/s²", "a", 12, -2], ["gyro rad/s", "g", 0.6, -0.6]];
  panes.forEach(([label, key, hi, lo], pi) => {
    const y0 = pi * H / 2 + 4, h = H / 2 - 10;
    g.fillStyle = "#9aa3af"; g.font = "11px system-ui"; g.fillText(label, 4, y0 + 10);
    g.strokeStyle = "#232933"; g.beginPath(); const zy = y0 + h * (hi / (hi - lo)); g.moveTo(0, zy); g.lineTo(W, zy); g.stroke();
    if (data.length < 2) return;
    for (let c = 0; c < 3; c++) {
      g.strokeStyle = cols[c]; g.lineWidth = 1; g.beginPath();
      data.forEach((s, i) => { const x = i / 999 * W, v = Math.max(lo, Math.min(hi, s[key][c])); const y = y0 + h * ((hi - v) / (hi - lo)); i ? g.lineTo(x, y) : g.moveTo(x, y); });
      g.stroke();
    }
    const last = data[data.length - 1][key];
    g.font = "11px ui-monospace, monospace";
    ["x", "y", "z"].forEach((ax, c) => { g.fillStyle = cols[c]; g.fillText(`${ax} ${last[c].toFixed(key === "a" ? 2 : 3)}`, W - 210 + c * 70, y0 + 10); });
  });
}

function drawSky() {
  const cv = $("sky"), g = cv.getContext("2d"), dpr = window.devicePixelRatio || 1;
  const W = cv.clientWidth, H = cv.clientHeight; if (W < 40 || H < 40) return;
  cv.width = W * dpr; cv.height = H * dpr; g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, W, H);
  const cx = W / 2, cy = H / 2, R = Math.min(W, H) / 2 - 12;
  g.strokeStyle = "#2b313b";
  for (const e of [0, 30, 60]) { g.beginPath(); g.arc(cx, cy, R * (1 - e / 90), 0, Math.PI * 2); g.stroke(); }
  g.beginPath(); g.moveTo(cx - R, cy); g.lineTo(cx + R, cy); g.moveTo(cx, cy - R); g.lineTo(cx, cy + R); g.stroke();
  g.fillStyle = "#9aa3af"; g.font = "10px system-ui"; g.fillText("E", cx + R + 3, cy + 3); g.fillText("N", cx - 3, cy - R - 3);
  g.strokeStyle = "#ff5c6655"; g.beginPath(); g.arc(cx, cy, R * (1 - 10 / 90), 0, Math.PI * 2); g.stroke();
  const vis = st.gnss ? st.gnss.vis : null;
  SKY.forEach((s, i) => {
    const r = R * (1 - s.el / D2R / 90);
    const x = cx + r * Math.cos(s.az), y = cy - r * Math.sin(s.az);
    const on = vis ? vis[i] : false;
    g.fillStyle = on ? "#" + s.color.toString(16).padStart(6, "0") : "#3a404a";
    g.beginPath(); g.arc(x, y, 4.5, 0, Math.PI * 2); g.fill();
  });
}

function hud() {
  const L = st.lidar.rate, sum = L.reduce((a, r) => [a[0] + r[0], a[1] + r[1], a[2] + r[2]], [0, 0, 0]);
  const n = Math.max(1, L.length);
  const p = st.pose;
  const zone = p ? (() => { const x = p.cx, y = p.cy; if (y > 18) return "Urban canyon"; if (x > 33) return "Tree avenue"; if (x < -33 && Math.abs(y) < 11) return "Underpass"; if (x < -33) return "West road"; return "Open lot"; })() : "-";
  let html = `<div><span>sim time</span><b>${st.t.toFixed(1)} s</b></div><div><span>zone</span><b>${zone}</b></div>
    <div><span>LiDAR returns</span><b>${Math.round(sum[1] / n * 10).toLocaleString()} pts/s</b></div>
    <div><span>return ratio</span><b>${sum[0] ? (100 * sum[1] / sum[0]).toFixed(0) : 0}%</b></div>
    <div><span>rays hitting rig</span><b class="${sum[0] && sum[2] / sum[0] > 0.02 ? "warn" : ""}">${sum[0] ? (100 * sum[2] / sum[0]).toFixed(1) : 0}%</b></div>`;
  if (st.gnss) {
    const f = FIX[st.gnss.type], cls = { FIX: "ok", FLOAT: "warn", SPP: "warn", NONE: "bad" }[st.gnss.type];
    html += `<div><span>GNSS</span><b class="${cls}">${f[0]}</b></div><div><span>sats used</span><b>${st.gnss.n}</b></div>
      <div><span>horiz. error</span><b>${st.gnss.err === null ? "-" : st.gnss.err < 0.1 ? (st.gnss.err * 100).toFixed(1) + " cm" : st.gnss.err.toFixed(2) + " m"}</b></div>`;
  } else html += `<div><span>GNSS</span><b class="muted">not installed (v0.1)</b></div>`;
  if (st.rec) html += `<div><span>recording</span><b class="bad">● ${(st.t - st.rec.start).toFixed(1)} s</b></div>`;
  $("hud").innerHTML = html;
}

// ---------------------------------------------------------------- camera
const tmpV = new THREE.Vector3();
function updateSimCamera(snap) {
  const p = st.pose; if (!p) return;
  const target = new THREE.Vector3(p.x, p.y, p.z);
  if (S.cam === "chase") {
    const back = 9, up = 4.5;
    const want = new THREE.Vector3(p.cx - Math.cos(p.yaw) * back, p.cy - Math.sin(p.yaw) * back, up);
    snap ? sim.cam.position.copy(want) : sim.cam.position.lerp(want, 0.08);
    sim.cam.lookAt(target.clone().add(new THREE.Vector3(Math.cos(p.yaw) * 4, Math.sin(p.yaw) * 4, 0)));
  } else if (S.cam === "top") {
    sim.cam.position.set(0, -1, 95); sim.cam.lookAt(0, 0, 0);
  } else if (S.cam === "close") {
    const want = new THREE.Vector3(p.x - Math.cos(p.yaw - 0.7) * 1.4, p.y - Math.sin(p.yaw - 0.7) * 1.4, p.z + 0.6);
    snap ? sim.cam.position.copy(want) : sim.cam.position.lerp(want, 0.2);
    sim.cam.lookAt(target);
  } else {
    // orbit: follow the rig while keeping the user's offset
    tmpV.copy(target).sub(sim.controls.target);
    sim.controls.target.add(tmpV); sim.cam.position.add(tmpV);
    sim.controls.update();
  }
}

// ---------------------------------------------------------------- main loop
function resize() {
  const v = $("view"), w = v.clientWidth, h = v.clientHeight;
  renderer.setSize(w, h, false);
  for (const c of [hw.cam, sim.cam]) { c.aspect = w / h; c.updateProjectionMatrix(); }
}
window.addEventListener("resize", resize);

const zoneEls = ZONES.map(([name]) => { const el = document.createElement("div"); el.className = "zone"; el.textContent = name; $("zones").appendChild(el); return el; });
function project(v, cam, el) {
  const p = v.clone().project(cam);
  const v2 = $("view");
  if (p.z > 1 || Math.abs(p.x) > 1.2 || Math.abs(p.y) > 1.2) { el.style.display = "none"; return; }
  el.style.display = "block";
  el.style.left = ((p.x + 1) / 2 * v2.clientWidth) + "px"; el.style.top = ((1 - p.y) / 2 * v2.clientHeight) + "px";
}

let last = performance.now(), hudT = 0;
function frame(now) {
  const dt = Math.min(0.1, (now - last) / 1000); last = now;
  if (S.mode === "hw") {
    hw.controls.update();
    if (hw.rig) {
      hw.rig.group.updateMatrixWorld();
      labelBox.querySelectorAll(".lbl").forEach(el => {
        if (el.dataset.part) { const g = hw.rig.parts[el.dataset.part]; project(hw.rig.anchors[el.dataset.part].clone().applyMatrix4(g.matrixWorld), hw.cam, el); }
        else { const n = hw.rig.frameNodes[el.dataset.frame]; if (!n.parent.visible) { el.style.display = "none"; return; } project(new THREE.Vector3().setFromMatrixPosition(n.matrixWorld).add(new THREE.Vector3(0, 0, -0.012)), hw.cam, el); }
      });
    }
    renderer.render(hw.scene, hw.cam);
  } else {
    if (S.playing) {
      const steps = Math.min(60, Math.round(dt * S.rate / DT));
      const w0 = pc.write; pc.written = 0;
      for (let i = 0; i < steps; i++) simStep();
      if (pc.written) {
        for (const a of [pc.geom.attributes.position, pc.geom.attributes.color]) {
          a.clearUpdateRanges();
          if (pc.written >= pc.cap) a.addUpdateRange(0, pc.cap * 3);
          else if (w0 + pc.written <= pc.cap) a.addUpdateRange(w0 * 3, pc.written * 3);
          else { a.addUpdateRange(w0 * 3, (pc.cap - w0) * 3); a.addUpdateRange(0, (w0 + pc.written - pc.cap) * 3); }
          a.needsUpdate = true;
        }
        pc.geom.setDrawRange(0, pc.filled);
      }
      if (sp.dirty) { sp.geom.attributes.position.needsUpdate = true; sp.geom.setDrawRange(0, sp.n); sp.dirty = false; }
    }
    const p = st.pose;
    if (p) {
      sim.cart.position.set(p.cx, p.cy, 0); sim.cart.rotation.set(p.roll, p.pitch, p.yaw, "ZYX");
      sim.rigHolder.position.set(0.15, 0, P.mountH + bumps(st.s).z);
    }
    updateSimCamera(false);
    ZONES.forEach(([, x, y, z], i) => project(new THREE.Vector3(x, y, z), sim.cam, zoneEls[i]));
    renderer.render(sim.scene, sim.cam);
    hudT += dt;
    if (hudT > 0.08) { hudT = 0; hud(); drawImu(); drawSky(); }
  }
  requestAnimationFrame(frame);
}

// ---------------------------------------------------------------- UI wiring
function setMode(m) {
  S.mode = m;
  document.querySelectorAll(".tab").forEach(b => b.setAttribute("aria-selected", b.dataset.mode === m));
  document.querySelectorAll("[data-show]").forEach(el => el.classList.toggle("hidden", el.dataset.show !== m));
  hw.controls.enabled = m === "hw";
  sim.controls.enabled = m === "sim" && S.cam === "orbit";
  labelBox.classList.toggle("hidden", m !== "hw"); $("zones").classList.toggle("hidden", m !== "sim");
  $("hud").classList.toggle("hidden", m !== "sim");
  if (m === "sim") { if (!st.pose) { for (let i = 0; i < 3; i++) simStep(); } updateSimCamera(true); }
  history.replaceState(null, "", m === "sim" ? "#sim" : "#hardware");
}
document.querySelectorAll(".tab").forEach(b => b.addEventListener("click", () => setMode(b.dataset.mode)));

function bindRange(id, fmt, fn) {
  const el = $(id), o = $(id + "-o");
  const upd = () => { if (o) o.textContent = fmt(+el.value); fn(+el.value); };
  el.addEventListener("input", upd); if (o) o.textContent = fmt(+el.value);
}
function rigChanged() { rebuildHwRig(); rebuildSimRig(); }
// hardware/mount-study-v0.md decision: level LiDAR on a 40 mm spacer, 400 mm rear antenna mast
$("apply-study").addEventListener("click", () => {
  const set = (id, v, ev) => { const e = $(id); e.value = v; e.dispatchEvent(new Event(ev)); };
  set("recorder", "plate", "change"); set("tilt", 0, "input"); set("spacer", 0.04, "input"); set("mastH", 0.4, "input");
});
$("recorder").addEventListener("change", e => { P.recorder = e.target.value; rigChanged(); });
$("build").addEventListener("change", e => { P.build = e.target.value; document.querySelectorAll(".v02").forEach(el => el.classList.toggle("hidden", P.build !== "v0.2")); gt.n = 0; gt.geom.setDrawRange(0, 0); rigChanged(); });
bindRange("tilt", v => v.toFixed(0) + "°", v => { P.tilt = v; rigChanged(); });
bindRange("spacer", v => (v * 1000).toFixed(0) + " mm", v => { P.spacer = v; rigChanged(); });
bindRange("mastH", v => (v * 1000).toFixed(0) + " mm", v => { P.mastH = v; rigChanged(); });
bindRange("mountH", v => v.toFixed(2) + " m", v => { P.mountH = v; rebuildSimRig(); analyse(); });
bindRange("explode", v => (v * 100).toFixed(0) + "%", v => { hw.explode = v; hw.rig.setExplode(v); });
$("hw-fov").addEventListener("change", e => { hw.rig.fov.userData.want = e.target.checked; hw.rig.setExplode(hw.explode); });
$("hw-frames").addEventListener("change", e => { hw.rig.frames.userData.want = e.target.checked; hw.rig.setExplode(hw.explode); });
$("hw-labels").addEventListener("change", e => labelBox.style.visibility = e.target.checked ? "visible" : "hidden");

bindRange("speed", v => v.toFixed(1) + " m/s", v => S.speed = v);
bindRange("rate", v => v + "×", v => S.rate = v);
bindRange("pts", v => (v * 10 / 1000).toFixed(0) + "k pts/s", v => { S.pts = v; resetCloud(); });
bindRange("accum", v => v.toFixed(1) + " s", v => { S.accum = v; resetCloud(); });
bindRange("noise", v => (v * 100).toFixed(1) + " cm", v => S.noise = v);
bindRange("imuNoise", v => v.toFixed(1) + "×", v => S.imuNoise = v);
$("maxRange").addEventListener("change", e => S.maxRange = +e.target.value);
$("colorBy").addEventListener("change", e => S.colorBy = e.target.value);
$("showWorld").addEventListener("change", e => { sim.worldGroup.children.forEach((m, i) => { if (i > 0) m.visible = e.target.checked; }); });
$("rtk").addEventListener("change", e => S.rtk = e.target.checked);
$("cam").addEventListener("change", e => { S.cam = e.target.value; sim.controls.enabled = S.cam === "orbit"; if (S.cam === "orbit" && st.pose) { sim.controls.target.set(st.pose.x, st.pose.y, st.pose.z); } updateSimCamera(true); });
$("play").addEventListener("click", () => { S.playing = !S.playing; $("play").textContent = S.playing ? "❚❚ Pause" : "▶ Play"; });
$("clear").addEventListener("click", () => { resetCloud(); gt.n = 0; gt.geom.setDrawRange(0, 0); });

// boot
rebuildHwRig(); rebuildSimRig(); resetCloud(); resize();
setMode(location.hash === "#sim" ? "sim" : "hw");
requestAnimationFrame(frame);
// hook for scripted demos/tests: advance n sim steps and upload the cloud
function advance(n) {
  for (let i = 0; i < n; i++) simStep();
  for (const a of [pc.geom.attributes.position, pc.geom.attributes.color]) { a.clearUpdateRanges(); a.needsUpdate = true; }
  pc.geom.setDrawRange(0, pc.filled);
  sp.geom.attributes.position.needsUpdate = true; sp.geom.setDrawRange(0, sp.n);
}
// jump along the route (tests/demos): drop motion history so the IMU does not see a teleport
function jumpTo(s) { st.s = s; st.prev.length = 0; }
window.__locabox = { S, P, st, setMode, simStep, advance, jumpTo, hw, sim };
