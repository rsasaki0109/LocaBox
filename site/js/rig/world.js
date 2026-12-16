// LocaBox rig sim: procedural world, route, satellites and a small analytic raycaster.
// Frame convention follows ROS / hardware/build-spec-v0.md: x forward, y left, z up (meters).

export function rng(seed) {
  let a = (seed >>> 0) || 1;
  const r = () => {
    a = (a + 0x6D2B79F5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  r.range = (lo, hi) => lo + r() * (hi - lo);
  r.gauss = () => { let u = 0, v = 0; while (u === 0) u = r(); v = r(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); };
  return r;
}

// ---------- primitives ----------
// box:  { type: "box", c: [x,y,z], h: [hx,hy,hz], yaw }
// cyl:  { type: "cyl", c: [x,y], r, z0, z1 }      vertical cylinder
// sph:  { type: "sph", c: [x,y,z], r }
// all:  refl (0..1), color (hex), kind (string)
export function box(cx, cy, z0, sx, sy, sz, o = {}) {
  return { type: "box", c: [cx, cy, z0 + sz / 2], h: [sx / 2, sy / 2, sz / 2], yaw: o.yaw || 0,
           refl: o.refl ?? 0.4, color: o.color ?? 0x8a8f99, kind: o.kind || "box" };
}
export function cyl(cx, cy, r, z0, z1, o = {}) {
  return { type: "cyl", c: [cx, cy], r, z0, z1, refl: o.refl ?? 0.3, color: o.color ?? 0x6b5a48, kind: o.kind || "cyl" };
}
export function sph(cx, cy, cz, r, o = {}) {
  return { type: "sph", c: [cx, cy, cz], r, refl: o.refl ?? 0.25, color: o.color ?? 0x3f7d4a, kind: o.kind || "sph" };
}

// bounding circle in xy, used by the azimuth-sector broadphase
export function bound(p) {
  if (p.type === "box") return { x: p.c[0], y: p.c[1], r: Math.hypot(p.h[0], p.h[1]), zTop: p.c[2] + p.h[2], zBot: p.c[2] - p.h[2] };
  if (p.type === "cyl") return { x: p.c[0], y: p.c[1], r: p.r, zTop: p.z1, zBot: p.z0 };
  return { x: p.c[0], y: p.c[1], r: p.r, zTop: p.c[2] + p.r, zBot: p.c[2] - p.r };
}

const hit = { t: 0, nx: 0, ny: 0, nz: 0, prim: null };

function rayBox(p, ox, oy, oz, dx, dy, dz, tMax) {
  const c = Math.cos(-p.yaw), s = Math.sin(-p.yaw);
  const lx = ox - p.c[0], ly = oy - p.c[1], lz = oz - p.c[2];
  const o = [c * lx - s * ly, s * lx + c * ly, lz];
  const d = [c * dx - s * dy, s * dx + c * dy, dz];
  let t0 = 0, t1 = tMax, axis = -1, sign = 0;
  for (let i = 0; i < 3; i++) {
    if (Math.abs(d[i]) < 1e-12) { if (Math.abs(o[i]) > p.h[i]) return false; continue; }
    const inv = 1 / d[i];
    let ta = (-p.h[i] - o[i]) * inv, tb = (p.h[i] - o[i]) * inv;
    let sg = -1;
    if (ta > tb) { const tmp = ta; ta = tb; tb = tmp; sg = 1; }
    if (ta > t0) { t0 = ta; axis = i; sign = sg; }
    if (tb < t1) t1 = tb;
    if (t0 > t1) return false;
  }
  if (axis < 0 || t0 <= 1e-6) return false; // origin inside box: ignore
  hit.t = t0;
  const n = [0, 0, 0]; n[axis] = sign;
  // rotate normal back
  const cb = Math.cos(p.yaw), sb = Math.sin(p.yaw);
  hit.nx = cb * n[0] - sb * n[1]; hit.ny = sb * n[0] + cb * n[1]; hit.nz = n[2];
  return true;
}

function rayCyl(p, ox, oy, oz, dx, dy, dz, tMax) {
  const lx = ox - p.c[0], ly = oy - p.c[1];
  const a = dx * dx + dy * dy;
  if (a > 1e-12) {
    const b = lx * dx + ly * dy, cc = lx * lx + ly * ly - p.r * p.r;
    const disc = b * b - a * cc;
    if (disc >= 0) {
      const t = (-b - Math.sqrt(disc)) / a;
      if (t > 1e-6 && t < tMax) {
        const z = oz + dz * t;
        if (z >= p.z0 && z <= p.z1) {
          hit.t = t; hit.nx = (lx + dx * t) / p.r; hit.ny = (ly + dy * t) / p.r; hit.nz = 0; return true;
        }
      }
    }
  }
  // caps
  if (Math.abs(dz) > 1e-12) {
    for (const [zc, nz] of [[p.z1, 1], [p.z0, -1]]) {
      const t = (zc - oz) / dz;
      if (t > 1e-6 && t < tMax) {
        const x = lx + dx * t, y = ly + dy * t;
        if (x * x + y * y <= p.r * p.r) { hit.t = t; hit.nx = 0; hit.ny = 0; hit.nz = nz; return true; }
      }
    }
  }
  return false;
}

function raySph(p, ox, oy, oz, dx, dy, dz, tMax) {
  const lx = ox - p.c[0], ly = oy - p.c[1], lz = oz - p.c[2];
  const b = lx * dx + ly * dy + lz * dz, cc = lx * lx + ly * ly + lz * lz - p.r * p.r;
  const disc = b * b - cc;
  if (disc < 0) return false;
  const t = -b - Math.sqrt(disc);
  if (t <= 1e-6 || t >= tMax) return false;
  hit.t = t; hit.nx = (lx + dx * t) / p.r; hit.ny = (ly + dy * t) / p.r; hit.nz = (lz + dz * t) / p.r;
  return true;
}

function rayPrim(p, ox, oy, oz, dx, dy, dz, tMax) {
  if (p.type === "box") return rayBox(p, ox, oy, oz, dx, dy, dz, tMax);
  if (p.type === "cyl") return rayCyl(p, ox, oy, oz, dx, dy, dz, tMax);
  return raySph(p, ox, oy, oz, dx, dy, dz, tMax);
}

// Cast against a candidate list; ground plane z=0 included when ground=true.
// Returns null or { t, nx, ny, nz, prim } (prim null for ground). Reuses one object.
const out = { t: 0, nx: 0, ny: 0, nz: 0, prim: null };
export function cast(list, ox, oy, oz, dx, dy, dz, tMax, ground = true) {
  let best = tMax, found = false;
  if (ground && dz < -1e-9) {
    const t = -oz / dz;
    if (t > 0 && t < best) { best = t; found = true; out.nx = 0; out.ny = 0; out.nz = 1; out.prim = null; }
  }
  for (let i = 0; i < list.length; i++) {
    const p = list[i];
    if (rayPrim(p, ox, oy, oz, dx, dy, dz, best)) {
      best = hit.t; found = true; out.nx = hit.nx; out.ny = hit.ny; out.nz = hit.nz; out.prim = p;
    }
  }
  if (!found) return null;
  out.t = best;
  return out;
}

// Azimuth-sector broadphase around a sensor position.
export class Sectors {
  constructor(n = 180) { this.n = n; this.lists = Array.from({ length: n }, () => []); }
  build(prims, bounds, sx, sy, maxR, always = []) {
    const n = this.n, TWO_PI = Math.PI * 2;
    for (const l of this.lists) l.length = 0;
    for (const p of always) for (const l of this.lists) l.push(p);
    for (let i = 0; i < prims.length; i++) {
      const b = bounds[i];
      const dx = b.x - sx, dy = b.y - sy, d = Math.hypot(dx, dy);
      if (d - b.r > maxR) continue;
      if (d <= b.r * 1.05 + 0.05) { for (const l of this.lists) l.push(prims[i]); continue; }
      const az = Math.atan2(dy, dx), half = Math.asin(Math.min(1, b.r / d)) + 0.01;
      let k0 = Math.floor(((az - half) / TWO_PI) * n), k1 = Math.floor(((az + half) / TWO_PI) * n);
      for (let k = k0; k <= k1; k++) this.lists[((k % n) + n) % n].push(prims[i]);
    }
  }
  forDir(dx, dy) {
    const az = Math.atan2(dy, dx);
    let k = Math.floor((az / (Math.PI * 2)) * this.n);
    return this.lists[((k % this.n) + this.n) % this.n];
  }
}

// ---------- route: rounded rectangle, counter-clockwise, start at (0,-25) heading +x ----------
export const ROUTE = { A: 40, B: 25, R: 10, roadHalf: 3.5 };
const segs = (() => {
  const { A, B, R } = ROUTE, q = Math.PI / 2 * R;
  return [
    { kind: "line", len: A - R, x0: 0, y0: -B, yaw: 0 },
    { kind: "arc", len: q, cx: A - R, cy: -B + R, a0: -Math.PI / 2 },
    { kind: "line", len: 2 * (B - R), x0: A, y0: -B + R, yaw: Math.PI / 2 },
    { kind: "arc", len: q, cx: A - R, cy: B - R, a0: 0 },
    { kind: "line", len: 2 * (A - R), x0: A - R, y0: B, yaw: Math.PI },
    { kind: "arc", len: q, cx: -A + R, cy: B - R, a0: Math.PI / 2 },
    { kind: "line", len: 2 * (B - R), x0: -A, y0: B - R, yaw: -Math.PI / 2 },
    { kind: "arc", len: q, cx: -A + R, cy: -B + R, a0: Math.PI },
    { kind: "line", len: A - R, x0: -A + R, y0: -B, yaw: 0 },
  ];
})();
export const ROUTE_LEN = segs.reduce((s, g) => s + g.len, 0);

export function routePose(s) {
  s = ((s % ROUTE_LEN) + ROUTE_LEN) % ROUTE_LEN;
  for (const g of segs) {
    if (s <= g.len) {
      if (g.kind === "line") return { x: g.x0 + Math.cos(g.yaw) * s, y: g.y0 + Math.sin(g.yaw) * s, yaw: g.yaw, curv: 0 };
      const a = g.a0 + s / ROUTE.R;
      return { x: g.cx + ROUTE.R * Math.cos(a), y: g.cy + ROUTE.R * Math.sin(a), yaw: a + Math.PI / 2, curv: 1 / ROUTE.R };
    }
    s -= g.len;
  }
  return routePose(0);
}

// signed distance to the route centerline (rounded rectangle)
export function routeSD(x, y) {
  const { A, B, R } = ROUTE;
  const qx = Math.abs(x) - (A - R), qy = Math.abs(y) - (B - R);
  return Math.hypot(Math.max(qx, 0), Math.max(qy, 0)) + Math.min(Math.max(qx, qy), 0) - R;
}

export function groundRefl(x, y) {
  const sd = Math.abs(routeSD(x, y));
  if (sd < 0.08) { // dashed center line
    const along = Math.abs(x) > Math.abs(y) * 1.6 ? x : y;
    return ((Math.floor(along / 3) & 1) === 0) ? 0.8 : 0.12;
  }
  if (sd < ROUTE.roadHalf) return 0.12;           // asphalt
  if (sd < ROUTE.roadHalf + 0.25) return 0.35;    // curb
  if (sd < ROUTE.roadHalf + 2.2) return 0.3;      // sidewalk
  return 0.22;                                     // grass / dirt
}

// ---------- environment ----------
export function buildWorld(seed = 11) {
  const r = rng(seed), P = [];
  const { A, B } = ROUTE;
  // North: urban canyon (both sides of y = B)
  for (const side of [1, -1]) {
    // inner side must stay clear of the corner arcs
    let x = side > 0 ? -A + 4 : -A + 11;
    const xEnd = side > 0 ? A - 4 : A - 11;
    while (x < xEnd) {
      const w = Math.min(r.range(8, 14), xEnd - x), d = r.range(10, 16), h = r.range(12, 34);
      const y0 = side > 0 ? B + 4.5 : B - 4.5 - d;
      P.push(box(x + w / 2, y0 + d / 2, 0, w, d, h, { refl: r.range(0.3, 0.6), color: [0x9aa1ad, 0xb7aa98, 0x8796a8, 0xa7a29a][(r() * 4) | 0], kind: "building" }));
      x += w + r.range(1.5, 3.5);
    }
  }
  // East: tree avenue along x = A
  for (let y = -B + 10; y <= B - 10; y += 6) {
    for (const x of [A - 4.6, A + 4.6]) {
      const jx = x + r.range(-0.3, 0.3), cr = r.range(3.2, 3.8), ch = r.range(6.2, 7.4);
      P.push(cyl(jx, y, 0.22, 0, ch - cr * 0.4, { refl: 0.3, color: 0x6b4f37, kind: "trunk" }));
      P.push(sph(jx + (x < A ? 0.6 : -0.6), y, ch, cr, { refl: 0.22, color: [0x3f7d4a, 0x4c8a3f, 0x356b45][(r() * 3) | 0], kind: "canopy" }));
    }
  }
  // West: wide underpass over x = -A (deck + side retaining walls)
  P.push(box(-A, 0, 4.8, 36, 22, 1.1, { refl: 0.35, color: 0x8d8f93, kind: "bridge" }));
  for (const wx of [-A - 6.2, -A + 6.2]) P.push(box(wx, 0, 0, 0.8, 22, 4.8, { refl: 0.35, color: 0x7d8086, kind: "wall" }));
  P.push(box(-A - 18, 0, 0, 4, 22, 5.9, { refl: 0.3, color: 0x7d8086, kind: "abutment" }));
  P.push(box(-A + 18, 0, 0, 4, 22, 5.9, { refl: 0.3, color: 0x7d8086, kind: "abutment" }));
  // South: open lot with parked cars, light poles, a low wall
  for (let x = -A + 14; x < A - 12; x += r.range(5.2, 7.5)) {
    if (r() < 0.25) continue;
    const yaw = r.range(-0.08, 0.08);
    P.push(box(x, -B - 6.2, 0.25, 4.4, 1.8, 1.2, { yaw, refl: 0.55, color: [0xc0392b, 0x2e86de, 0xdfe6e9, 0x2d3436, 0xf39c12][(r() * 5) | 0], kind: "car" }));
  }
  for (let x = -A + 12; x <= A - 12; x += 12) {
    P.push(cyl(x, -B + 4.6, 0.09, 0, 7, { refl: 0.5, color: 0x9aa0a6, kind: "pole" }));
    P.push(box(x, -B + 4.2, 7, 0.3, 0.9, 0.18, { refl: 0.6, color: 0xc8cdd2, kind: "lamp" }));
  }
  P.push(box(0, -B - 10, 0, 60, 0.3, 1.1, { refl: 0.45, color: 0xb2a48d, kind: "wall" }));
  // inner park: bushes + a few trees + benches
  for (let i = 0; i < 16; i++) {
    const x = r.range(-A + 14, A - 14), y = r.range(-B + 9, -2);
    if (x < -A + 22 && y > -12) continue;
    if (r() < 0.5) P.push(sph(x, y, 0.5, r.range(0.6, 1.1), { refl: 0.2, color: 0x4f8a3c, kind: "bush" }));
    else { const cr = r.range(1.8, 2.6); P.push(cyl(x, y, 0.15, 0, 2.6, { color: 0x6b4f37, kind: "trunk" })); P.push(sph(x, y, 3.2, cr, { refl: 0.22, color: 0x3f7d4a, kind: "canopy" })); }
  }
  // pedestrians on sidewalks
  for (let i = 0; i < 10; i++) {
    const s = r.range(0, ROUTE_LEN), p = routePose(s), side = r() < 0.5 ? 1 : -1, off = ROUTE.roadHalf + 1.2;
    const x = p.x - Math.sin(p.yaw) * off * side, y = p.y + Math.cos(p.yaw) * off * side;
    if (Math.abs(x + A) < 8 && Math.abs(y) < 12) continue; // not inside the underpass walls
    P.push(cyl(x, y, 0.22, 0, 1.72, { refl: 0.35, color: 0xe17055, kind: "person" }));
  }
  return { prims: P, bounds: P.map(bound) };
}

// ---------- GNSS sky ----------
export function buildSky(seed = 5) {
  const r = rng(seed), sats = [];
  const cons = [["G", 0x4fb3ff], ["E", 0xf5b13d], ["R", 0xff7aa8], ["C", 0x3ecf8e]];
  for (let i = 0; i < 22; i++) {
    const [c, color] = cons[i % 4];
    const el = Math.asin(r.range(Math.sin(3 * Math.PI / 180), 0.98));
    sats.push({ id: c + String(i + 1).padStart(2, "0"), az: r.range(0, Math.PI * 2), el, color });
  }
  return sats;
}
