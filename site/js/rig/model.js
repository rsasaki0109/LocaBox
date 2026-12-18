// LocaBox Capture Rig v0.1 / v0.2 model.
// Dimensions follow hardware/build-spec-v0.md (Mid-360S 65 x 65 x 60 mm, 3-5 mm aluminum plate).
// Rig frame "rig_base": origin at the plate top center, x forward, y left, z up. Units: meters.
import * as THREE from "three";
import { box, cyl, cast } from "./world.js";

export const DIM = {
  plate: { sx: 0.32, sy: 0.22, t: 0.005 },
  lidar: { x: 0.09, y: 0, w: 0.065, h: 0.060, optical: 0.045 },
  pc: { x: -0.06, y: 0, sx: 0.117, sy: 0.112, sz: 0.051 },
  board: { x: 0.015, y: 0.078, s: 0.043 },
  mast: { x: -0.14, y: 0, r: 0.006 },
  puck: { r: 0.034, h: 0.022 },
  power: { x: 0.03, y: -0.085 },
};

export const DEFAULTS = { build: "v0.2", tilt: 0, spacer: 0, mastH: 0.20, recorder: "plate" };

// Geometry derived from parameters (shared by the 3D model and the sensor simulation).
export function rigGeometry(p) {
  const L = DIM.lidar, tilt = p.tilt * Math.PI / 180;
  const base = [L.x, L.y, p.spacer];
  // rotate (0,0,optical) about y by +tilt (ROS pitch, + = nose down)
  const lidarOrigin = [base[0] + Math.sin(tilt) * L.optical, base[1], base[2] + Math.cos(tilt) * L.optical];
  const hasGnss = p.build === "v0.2";
  const gnss = hasGnss ? [DIM.mast.x, DIM.mast.y, p.mastH + DIM.puck.h * 0.7] : null;
  // self-occluders in rig frame (yaw-only transform applied by the sim)
  const self = [box(0, 0, -DIM.plate.t, DIM.plate.sx, DIM.plate.sy, DIM.plate.t, { refl: 0.7, kind: "self:plate" })];
  if (p.recorder !== "off") self.push(box(DIM.pc.x, DIM.pc.y, 0, DIM.pc.sx, DIM.pc.sy, DIM.pc.sz, { refl: 0.3, kind: "self:recorder" }));
  if (p.spacer > 0) self.push(box(L.x, L.y, 0, 0.05, 0.05, p.spacer, { refl: 0.6, kind: "self:spacer" }));
  if (hasGnss) {
    self.push(cyl(DIM.mast.x, DIM.mast.y, DIM.mast.r, 0, p.mastH, { refl: 0.6, kind: "self:mast" }));
    self.push(cyl(DIM.mast.x, DIM.mast.y, DIM.puck.r, p.mastH, p.mastH + DIM.puck.h, { refl: 0.5, kind: "self:antenna" }));
  }
  return { lidarOrigin, tilt, gnss, self, hasGnss };
}

const D2R = Math.PI / 180;
// LiDAR FOV check: fraction of the (cos-weighted) FOV hitting the rig itself, ground blind radius,
// and whether the GNSS antenna sits inside the FOV. stepDeg sets the ray grid resolution.
export function fovCheck(p, mountH = 1.0, stepDeg = 1) {
  const g = rigGeometry(p), o = g.lidarOrigin, ct = Math.cos(g.tilt), st = Math.sin(g.tilt);
  let total = 0, blocked = 0; const by = {};
  for (let az = 0; az < 360; az += stepDeg) for (let el = -7; el <= 52; el += stepDeg) {
    const a = az * D2R, e = el * D2R;
    const lx = Math.cos(e) * Math.cos(a), ly = Math.cos(e) * Math.sin(a), lz = Math.sin(e);
    const w = Math.cos(e); total += w;
    const h = cast(g.self, o[0], o[1], o[2], ct * lx + st * lz, ly, -st * lx + ct * lz, 5, false);
    if (h) { blocked += w; const k = h.prim.kind.slice(5); by[k] = (by[k] || 0) + w; }
  }
  for (const k in by) by[k] = 100 * by[k] / total;
  const h = mountH + o[2];
  const blind = (elDeg) => elDeg >= 0 ? Infinity : h / Math.tan(-elDeg * D2R);
  let antenna = null;
  if (g.gnss) {
    const dx = g.gnss[0] - o[0], dz = g.gnss[2] - o[2], dist = Math.hypot(dx, dz);
    const el = Math.atan2(dz, Math.abs(dx)) / D2R;
    const edge = 52 + (dx < 0 ? p.tilt : -p.tilt); // upper FOV edge toward the antenna
    antenna = { el, width: 2 * Math.atan(DIM.puck.r / dist) / D2R, edge, clear: el > edge };
  }
  return { pct: 100 * blocked / total, by, blindFront: blind(-7 - p.tilt), blindRear: blind(-7 + p.tilt), antenna, geo: g };
}

export const PARTS = {
  lidar: { name: "Livox Mid-360S", frame: "lidar_link", spec: [
    ["Size", "65 × 65 × 60 mm, 265 g"], ["Power", "9–27 V DC, typ 6.5 W, design for ≥14 W cold peak"],
    ["Data", "100BASE-TX Ethernet"], ["Sync", "IEEE 1588 PTPv2, GPS"], ["FOV (approx.)", "360° × −7°…+52°"],
    ["Topics", "/locabox/sensors/lidar/points (10 Hz), /locabox/sensors/lidar/imu"], ["Rating", "IP67, −20…55 °C"]] },
  plate: { name: "Aluminum mount plate", spec: [["Material", "3–5 mm aluminum, open plate"], ["Size (model)", "320 × 220 mm"],
    ["Marking", "forward arrow, rig_base: x fwd / y left / z up"], ["Why", "rigid, measurable extrinsics, easy to inspect"]] },
  pc: { name: "Recorder (laptop / mini PC)", spec: [["OS", "Ubuntu + ROS 2"], ["Link", "dedicated wired Ethernet to LiDAR, static IP"],
    ["Storage", "SSD/NVMe sized for raw pointcloud bags"], ["Job", "driver, rosbag2, timing audit"]] },
  power: { name: "12 V power branch", spec: [["Supply", "12 V nominal, ≥2 A to LiDAR branch"], ["Protection", "inline fuse close to supply"],
    ["Control", "switch / disconnect point"], ["Rule", "confirm connector polarity from the manual first"]] },
  board: { name: "u-blox ZED-F9P (v0.2)", spec: [["Role", "RTK GNSS receiver"], ["Link", "USB / UART to recorder"], ["Timing", "optional PPS diagnostics"],
    ["Topics", "/locabox/sensors/gnss/fix, /locabox/sensors/gnss/vel"]] },
  antenna: { name: "Multiband GNSS antenna (v0.2)", frame: "gnss_link", spec: [["Type", "multiband active antenna"],
    ["Placement", "high and clear of sky; watch LiDAR upper FOV"], ["Cable", "coax to ZED-F9P"]] },
  mount: { name: "Mount stub", spec: [["Role", "to cart, tripod or vehicle bar"], ["Rule", "no hand-held capture for mapping data"]] },
};

function mat(color, o = {}) { return new THREE.MeshStandardMaterial({ color, roughness: o.rough ?? 0.6, metalness: o.metal ?? 0.1, transparent: !!o.opacity, opacity: o.opacity ?? 1 }); }
function boxMesh(sx, sy, sz, m) { const g = new THREE.BoxGeometry(sx, sy, sz); return new THREE.Mesh(g, m); }
function cylMesh(r, h, m, seg = 32) { const g = new THREE.CylinderGeometry(r, r, h, seg); g.rotateX(Math.PI / 2); return new THREE.Mesh(g, m); }
function tube(points, r, color) {
  const curve = new THREE.CatmullRomCurve3(points.map(p => new THREE.Vector3(...p)));
  return new THREE.Mesh(new THREE.TubeGeometry(curve, 48, r, 8), mat(color, { rough: 0.8 }));
}

function roundedRect(w, d, r) {
  const s = new THREE.Shape(), x = w / 2, y = d / 2;
  s.moveTo(-x + r, -y); s.lineTo(x - r, -y); s.quadraticCurveTo(x, -y, x, -y + r);
  s.lineTo(x, y - r); s.quadraticCurveTo(x, y, x - r, y); s.lineTo(-x + r, y);
  s.quadraticCurveTo(-x, y, -x, y - r); s.lineTo(-x, -y + r); s.quadraticCurveTo(-x, -y, -x + r, -y);
  return s;
}
// rounded-corner slab from z0 to z0 + h, w along x, d along y
function slab(w, d, r, z0, h, m, bevel = 0) {
  const g = new THREE.ExtrudeGeometry(roundedRect(w - 2 * bevel, d - 2 * bevel, Math.max(r - bevel, 0.0005)),
    { depth: Math.max(h - 2 * bevel, 0.0001), bevelEnabled: bevel > 0, bevelThickness: bevel, bevelSize: bevel, bevelSegments: 2, curveSegments: 6 });
  g.translate(0, 0, z0 + bevel);
  return new THREE.Mesh(g, m);
}

// Livox Mid-360S, measured from Livox's published STEP model (mid-360S.stp): 64.8 mm square finned
// base 26 mm high (fins on the left/right faces, M12 connector at the back), a rounded shoulder, a
// knurled ring (r 25.5 mm, 31-40 mm) and the window dome up to 60 mm. Origin: base center, z up, x forward.
// Colors are approximate.
export function buildMid360() {
  const g = new THREE.Group();
  const housing = mat(0x3d424a, { rough: 0.5, metal: 0.45 });
  const dark = mat(0x23272d, { rough: 0.45, metal: 0.4 });
  g.add(slab(0.0648, 0.0546, 0.004, 0, 0.026, housing, 0.0006));               // core between the fins
  g.add(slab(0.0648, 0.0648, 0.005, 0, 0.003, housing, 0.0006));               // bottom band
  g.add(slab(0.0648, 0.0648, 0.005, 0.0215, 0.0045, housing, 0.0008));         // top band
  const rib = new THREE.BoxGeometry(0.0026, 0.0052, 0.0186);
  for (const side of [1, -1]) for (let i = 0; i < 9; i++) {
    const m = new THREE.Mesh(rib, housing); m.position.set(-0.0264 + i * 0.0066, side * 0.0298, 0.0123); g.add(m);
  }
  g.add(slab(0.060, 0.060, 0.010, 0.026, 0.0025, housing, 0.0006));            // shoulder
  g.add(slab(0.0545, 0.0545, 0.016, 0.0285, 0.0025, housing, 0.0006));
  const collar = cylMesh(0.0255, 0.009, dark, 64); collar.position.z = 0.0355; g.add(collar);
  const knurl = new THREE.BoxGeometry(0.0007, 0.0009, 0.0062);
  for (let i = 0; i < 72; i++) {
    const a = i / 72 * Math.PI * 2, k = new THREE.Mesh(knurl, dark);
    k.position.set(Math.cos(a) * 0.0257, Math.sin(a) * 0.0257, 0.0362); k.rotation.z = a; g.add(k);
  }
  const prof = [[0.0228, 0.040], [0.0222, 0.0425], [0.0217, 0.044], [0.0212, 0.046], [0.0205, 0.048], [0.0197, 0.050],
    [0.0185, 0.052], [0.0171, 0.054], [0.0152, 0.056], [0.0131, 0.058], [0.0098, 0.0594], [0.005, 0.0600], [0, 0.0600]];
  const domeGeo = new THREE.LatheGeometry(prof.map(([r, z]) => new THREE.Vector2(r, z)), 64);
  domeGeo.rotateX(Math.PI / 2);
  g.add(new THREE.Mesh(domeGeo, mat(0x0d1014, { rough: 0.12, metal: 0.35 })));
  const flange = boxMesh(0.0012, 0.017, 0.017, dark); flange.position.set(-0.0330, 0, 0.0173); g.add(flange);
  const plug = cylMesh(0.0060, 0.0060, mat(0x8a9099, { rough: 0.35, metal: 0.8 }), 24);
  plug.rotation.set(0, Math.PI / 2, 0); plug.position.set(-0.0360, 0, 0.0173); g.add(plug);
  return g;
}

export function axes(len = 0.08, r = 0.0025) {
  const g = new THREE.Group();
  const cols = [0xff4d5a, 0x3ecf8e, 0x4fb3ff];
  const dirs = [[0, 0, -Math.PI / 2], [0, 0, 0], [Math.PI / 2, 0, 0]];
  for (let i = 0; i < 3; i++) {
    const m = new THREE.MeshBasicMaterial({ color: cols[i], depthTest: false });
    const shaft = new THREE.Mesh(new THREE.CylinderGeometry(r, r, len, 8), m); shaft.position.y = len / 2;
    const head = new THREE.Mesh(new THREE.ConeGeometry(r * 2.4, len * 0.22, 12), m); head.position.y = len;
    const a = new THREE.Group(); a.add(shaft, head); a.rotation.set(...dirs[i]); a.renderOrder = 10;
    shaft.renderOrder = head.renderOrder = 10;
    g.add(a);
  }
  return g;
}

// Builds the rig. Returns { group, parts: {id: Group}, anchors: {id: Vector3 local}, frames: {...}, setExplode(f), fov }
export function buildRig(p) {
  const geo = rigGeometry(p);
  const root = new THREE.Group();
  const parts = {}, anchors = {}, explode = {};
  const add = (id, obj, anchor, ex) => { const g = new THREE.Group(); g.add(obj); g.userData.part = id; root.add(g); parts[id] = g; anchors[id] = new THREE.Vector3(...anchor); explode[id] = new THREE.Vector3(...ex); obj.traverse(o => { if (o.isMesh) o.userData.part = id; }); return g; };

  // plate + forward arrow
  const plate = new THREE.Group();
  const pm = boxMesh(DIM.plate.sx, DIM.plate.sy, DIM.plate.t, mat(0xb9c0c8, { metal: 0.75, rough: 0.35 }));
  pm.position.z = -DIM.plate.t / 2; plate.add(pm);
  for (const [hx, hy] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
    const h = cylMesh(0.004, DIM.plate.t * 1.02, mat(0x2a2e35)); h.position.set(hx * 0.145, hy * 0.095, -DIM.plate.t / 2); plate.add(h);
  }
  const arrow = new THREE.Shape(); arrow.moveTo(0.03, 0); arrow.lineTo(-0.005, 0.016); arrow.lineTo(-0.005, 0.006); arrow.lineTo(-0.03, 0.006);
  arrow.lineTo(-0.03, -0.006); arrow.lineTo(-0.005, -0.006); arrow.lineTo(-0.005, -0.016); arrow.closePath();
  const am = new THREE.Mesh(new THREE.ShapeGeometry(arrow), new THREE.MeshBasicMaterial({ color: 0xff8a3d }));
  am.position.set(0.12, -0.06, 0.0005); plate.add(am);
  add("plate", plate, [0.15, -0.1, 0], [0, 0, 0]);

  // mount stub
  const mount = new THREE.Group();
  const blk = boxMesh(0.06, 0.06, 0.02, mat(0x3b4048, { metal: 0.5 })); blk.position.z = -DIM.plate.t - 0.01; mount.add(blk);
  const pole = cylMesh(0.015, 0.16, mat(0x2f343b, { metal: 0.6, rough: 0.4 })); pole.position.z = -DIM.plate.t - 0.02 - 0.08; mount.add(pole);
  add("mount", mount, [0, 0, -0.12], [0, 0, -0.08]);

  // LiDAR (pivot at base center for tilt; optional spacer)
  const lidar = new THREE.Group();
  if (p.spacer > 0) { const sp = boxMesh(0.05, 0.05, p.spacer, mat(0x9aa3ad, { metal: 0.6 })); sp.position.set(DIM.lidar.x, 0, p.spacer / 2); lidar.add(sp); }
  const pivot = new THREE.Group(); pivot.position.set(DIM.lidar.x, DIM.lidar.y, p.spacer); pivot.rotation.y = geo.tilt;
  pivot.add(buildMid360());
  lidar.add(pivot);
  add("lidar", lidar, [DIM.lidar.x, 0, p.spacer + 0.07], [0, 0, 0.14]);

  // recorder (on the plate, or off-plate: only a cable leaves the plate)
  const onPlate = p.recorder !== "off";
  const pc = new THREE.Group();
  const pcb = boxMesh(DIM.pc.sx, DIM.pc.sy, DIM.pc.sz, mat(0x3a3f47, { rough: 0.5, metal: 0.2 })); pcb.position.set(DIM.pc.x, DIM.pc.y, DIM.pc.sz / 2);
  const top = boxMesh(DIM.pc.sx * 0.94, DIM.pc.sy * 0.94, 0.002, mat(0x50565f, { rough: 0.4 })); top.position.set(DIM.pc.x, DIM.pc.y, DIM.pc.sz + 0.001);
  const led = boxMesh(0.002, 0.008, 0.003, new THREE.MeshBasicMaterial({ color: 0x3ecf8e })); led.position.set(DIM.pc.x + DIM.pc.sx / 2 + 0.001, 0.035, 0.04);
  const eth = boxMesh(0.003, 0.016, 0.013, mat(0x111111)); eth.position.set(DIM.pc.x + DIM.pc.sx / 2 + 0.0015, -0.02, 0.015);
  pc.add(pcb, top, led, eth);
  if (onPlate) add("pc", pc, [DIM.pc.x, 0, DIM.pc.sz + 0.02], [0, 0, 0.07]);

  // power: fuse + switch + leads
  const pw = new THREE.Group();
  const fuse = boxMesh(0.04, 0.014, 0.014, mat(0xc0392b, { rough: 0.5 })); fuse.position.set(DIM.power.x - 0.03, DIM.power.y, 0.007);
  const sw = boxMesh(0.022, 0.018, 0.014, mat(0x22262c)); sw.position.set(DIM.power.x + 0.02, DIM.power.y, 0.007);
  const lever = cylMesh(0.0025, 0.012, mat(0xd0d4d9, { metal: 0.8 })); lever.position.set(DIM.power.x + 0.02, DIM.power.y, 0.02);
  pw.add(fuse, sw, lever);
  add("power", pw, [DIM.power.x, DIM.power.y - 0.01, 0.03], [0, -0.05, 0.03]);

  // cables (hidden while exploded)
  const cables = new THREE.Group();
  const lz = p.spacer + 0.0173;  // M12 connector height on the Mid-360S
  cables.add(onPlate
    ? tube([[DIM.lidar.x - 0.039, 0, lz], [0.02, 0.0, lz + 0.01], [0.02, -0.03, 0.01], [DIM.pc.x + DIM.pc.sx / 2 + 0.003, -0.02, 0.015]], 0.003, 0x1b1d21)
    : tube([[DIM.lidar.x - 0.039, 0, lz], [0.0, 0.02, 0.006], [-0.1, 0.03, 0.004], [-0.17, 0.04, -0.01], [-0.24, 0.05, -0.05]], 0.003, 0x1b1d21));
  cables.add(tube([[DIM.lidar.x - 0.039, 0.004, lz], [0.03, -0.02, 0.012], [DIM.power.x + 0.031, DIM.power.y, 0.007]], 0.0022, 0xb33a3a));
  cables.add(tube([[DIM.power.x - 0.05, DIM.power.y, 0.007], [-0.06, DIM.power.y - 0.01, 0.006], [-0.16, -0.1, 0.004], [-0.22, -0.13, -0.02]], 0.0022, 0xb33a3a));
  root.add(cables);

  if (geo.hasGnss) {
    const brd = new THREE.Group();
    const pcbm = boxMesh(DIM.board.s, DIM.board.s, 0.0016, mat(0x1f7a3d, { rough: 0.6 })); pcbm.position.set(DIM.board.x, DIM.board.y, 0.008);
    const chip = boxMesh(0.017, 0.022, 0.0025, mat(0xbfc5cc, { metal: 0.8, rough: 0.3 })); chip.position.set(DIM.board.x, DIM.board.y, 0.0098);
    brd.add(pcbm, chip);
    for (const [sx, sy] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) { const so = cylMesh(0.002, 0.008, mat(0xd4af37, { metal: 0.8 })); so.position.set(DIM.board.x + sx * 0.018, DIM.board.y + sy * 0.018, 0.004); brd.add(so); }
    add("board", brd, [DIM.board.x, DIM.board.y + 0.02, 0.02], [0, 0.05, 0.05]);

    const ant = new THREE.Group();
    const mast = cylMesh(DIM.mast.r, p.mastH, mat(0x9aa3ad, { metal: 0.7, rough: 0.35 })); mast.position.set(DIM.mast.x, DIM.mast.y, p.mastH / 2);
    const puck = cylMesh(DIM.puck.r, DIM.puck.h * 0.6, mat(0xeceff1, { rough: 0.5 }), 48); puck.position.set(DIM.mast.x, DIM.mast.y, p.mastH + DIM.puck.h * 0.3);
    const dome = new THREE.Mesh(new THREE.SphereGeometry(DIM.puck.r, 32, 12, 0, Math.PI * 2, 0, Math.PI / 2), mat(0xeceff1, { rough: 0.5 }));
    dome.rotation.x = Math.PI / 2; dome.scale.set(1, 0.35, 1); dome.position.set(DIM.mast.x, DIM.mast.y, p.mastH + DIM.puck.h * 0.6);
    ant.add(mast, puck, dome);
    add("antenna", ant, [DIM.mast.x, 0, p.mastH + 0.04], [0, 0, 0.1]);

    cables.add(onPlate
      ? tube([[DIM.board.x + 0.02, DIM.board.y, 0.009], [-0.02, 0.085, 0.01], [DIM.pc.x, 0.06, 0.03]], 0.0018, 0x2b2f36)
      : tube([[DIM.board.x - 0.02, DIM.board.y + 0.01, 0.009], [-0.08, 0.095, 0.004], [-0.17, 0.09, -0.01], [-0.24, 0.08, -0.05]], 0.0018, 0x2b2f36));
    cables.add(tube([[DIM.board.x - 0.02, DIM.board.y, 0.009], [-0.1, 0.07, 0.006], [DIM.mast.x + 0.006, 0.01, 0.02], [DIM.mast.x + 0.006, 0.006, p.mastH * 0.6]], 0.0015, 0x111111));
  }

  // frames
  const frames = new THREE.Group();
  const fBase = axes(0.07); frames.add(fBase);
  const fLidar = axes(0.06); fLidar.position.set(...geo.lidarOrigin); fLidar.rotation.y = geo.tilt; frames.add(fLidar);
  let fGnss = null;
  if (geo.gnss) { fGnss = axes(0.05); fGnss.position.set(...geo.gnss); frames.add(fGnss); }
  root.add(frames);

  // LiDAR FOV shells (-7 deg and +52 deg cones, plus the band between them)
  const fov = new THREE.Group();
  const R = 0.6, e0 = -7 * Math.PI / 180, e1 = 52 * Math.PI / 180;
  const band = new THREE.SphereGeometry(R, 64, 16, 0, Math.PI * 2, Math.PI / 2 - e1, e1 - e0);
  band.rotateX(Math.PI / 2);
  const bandM = new THREE.Mesh(band, new THREE.MeshBasicMaterial({ color: 0x4fb3ff, transparent: true, opacity: 0.08, side: THREE.DoubleSide, depthWrite: false }));
  fov.add(bandM);
  for (const e of [e0, e1]) {
    const pts = []; for (let i = 0; i <= 96; i++) { const a = i / 96 * Math.PI * 2; pts.push(new THREE.Vector3(R * Math.cos(e) * Math.cos(a), R * Math.cos(e) * Math.sin(a), R * Math.sin(e))); }
    fov.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineBasicMaterial({ color: 0x4fb3ff, transparent: true, opacity: 0.6 })));
    for (let i = 0; i < 12; i++) { const a = i / 12 * Math.PI * 2; fov.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(R * Math.cos(e) * Math.cos(a), R * Math.cos(e) * Math.sin(a), R * Math.sin(e))]), new THREE.LineBasicMaterial({ color: 0x4fb3ff, transparent: true, opacity: 0.18 }))); }
  }
  fov.position.set(...geo.lidarOrigin); fov.rotation.y = geo.tilt;
  root.add(fov);

  function setExplode(f) {
    for (const id in parts) parts[id].position.copy(explode[id]).multiplyScalar(f);
    cables.visible = f < 0.04;
    frames.visible = frames.userData.want !== false && f < 0.04;
    fov.visible = fov.userData.want !== false && f < 0.04;
  }
  return { group: root, parts, anchors, frames, fov, cables, setExplode, geo, frameNodes: { rig_base: fBase, lidar_link: fLidar, gnss_link: fGnss } };
}

// Cart for the simulation view (rig mounted on a mast at height h above ground).
export function buildCart(h) {
  const g = new THREE.Group();
  const body = boxMesh(0.9, 0.6, 0.25, mat(0x4a5059, { metal: 0.3 })); body.position.z = 0.32; g.add(body);
  const batt = boxMesh(0.25, 0.17, 0.17, mat(0x1e3a5f)); batt.position.set(-0.2, 0.1, 0.53); g.add(batt);
  for (const [x, y] of [[0.3, 0.33], [0.3, -0.33], [-0.3, 0.33], [-0.3, -0.33]]) {
    const w = new THREE.Mesh(new THREE.CylinderGeometry(0.12, 0.12, 0.06, 24), mat(0x15171a)); w.position.set(x, y, 0.12); g.add(w);
  }
  const mastLen = Math.max(0.05, h - 0.45 - 0.17);
  const mast = cylMesh(0.02, mastLen, mat(0x8d959f, { metal: 0.7, rough: 0.3 })); mast.position.set(0.15, 0, 0.45 + mastLen / 2); g.add(mast);
  const handle = cylMesh(0.015, 0.6, mat(0x8d959f, { metal: 0.7 })); handle.rotation.set(0, -0.6, 0); handle.position.set(-0.55, 0, 0.7); g.add(handle);
  return g;
}
