// =====================================================================
//  Capturing geometry builder: the preview meshes of a run
// =====================================================================
//  Executes the module tree like OpenSCAD but without CSG: union / children are all drawn,
//  difference / minkowski draw their FIRST child only (the outer shape: slits, ribs, holes and
//  channels are not shown) - except for the openings one looks for on a part (CUTS: the fin's groove, the
//  hatch and drop door slots), which are cut out of it if asked for (cuts: true; the part previews and the exploded
//  view: it doubles the time of a whole aircraft) -, intersection draws each child's surface inside all the others, hull is
//  a real convex hull. Primitives: polyhedron, cube,
//  cylinder, sphere, linear_extrude / rotate_extrude of polygon / square / circle (+ 2D hull, union).
//  The small printed parts (SMALL: servo mounts, motor mount ...) are drawn as they are printed, with every recess and screw
//  hole: exact differences and intersections (bsp.js).
//  Transforms: translate, rotate, scale, mirror, multmatrix, color. text / projection / offset /
//  import are skipped (offset passes its child through).
//
//  Output: meshes [{color, alpha, pos: Float32Array (xyz), idx: Uint32Array}], merged per color.
// =====================================================================
import { T } from "./runtime.js";
import * as bsp from "./bsp.js";

const I4 = () => [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];   // row-major 4x4
function mul(a, b) {
  const r = new Array(16);
  for (let i = 0; i < 4; i++)
    for (let j = 0; j < 4; j++)
      r[i * 4 + j] = a[i * 4] * b[j] + a[i * 4 + 1] * b[4 + j] + a[i * 4 + 2] * b[8 + j] + a[i * 4 + 3] * b[12 + j];
  return r;
}
const D2R = Math.PI / 180;
function rotX(a) { const c = Math.cos(a * D2R), s = Math.sin(a * D2R); return [1, 0, 0, 0, 0, c, -s, 0, 0, s, c, 0, 0, 0, 0, 1]; }
function rotY(a) { const c = Math.cos(a * D2R), s = Math.sin(a * D2R); return [c, 0, s, 0, 0, 1, 0, 0, -s, 0, c, 0, 0, 0, 0, 1]; }
function rotZ(a) { const c = Math.cos(a * D2R), s = Math.sin(a * D2R); return [c, -s, 0, 0, s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]; }
function rotAxis(a, v) {
  const n = Math.hypot(v[0], v[1], v[2]) || 1, x = v[0] / n, y = v[1] / n, z = v[2] / n;
  const c = Math.cos(a * D2R), s = Math.sin(a * D2R), t = 1 - c;
  return [t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0,
          t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0,
          t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0, 0, 0, 0, 1];
}
const num = (x, d = 0) => (typeof x === "number" && isFinite(x) ? x : d);
const vec3 = (v, d = 0) => (Array.isArray(v) ? [num(v[0], d), num(v[1], d), num(v[2], d)] : typeof v === "number" ? [v, v, v] : [d, d, d]);

function fragments(r, S) {
  const fn = num(S.$fn), fa = num(S.$fa, 12), fs = num(S.$fs, 2);
  let n = fn > 0 ? Math.max(fn, 3) : Math.ceil(Math.max(Math.min(360 / fa, (r * 2 * Math.PI) / fs), 5));
  return Math.min(n, 96);
}

// triangulation of a planar polygon (ear clipping on the projection; good enough for caps)
function triangulate(pts2) {
  const n = pts2.length;
  if (n < 3) return [];
  let area = 0;
  for (let i = 0; i < n; i++) { const a = pts2[i], b = pts2[(i + 1) % n]; area += a[0] * b[1] - b[0] * a[1]; }
  const idx = [...Array(n).keys()];
  if (area < 0) idx.reverse();
  const tris = [];
  const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const inside = (p, a, b, c) => cross(a, b, p) >= 0 && cross(b, c, p) >= 0 && cross(c, a, p) >= 0;
  let guard = 0;
  while (idx.length > 3 && guard++ < 5 * n) {
    let cut = false;
    for (let i = 0; i < idx.length; i++) {
      const i0 = idx[(i + idx.length - 1) % idx.length], i1 = idx[i], i2 = idx[(i + 1) % idx.length];
      const a = pts2[i0], b = pts2[i1], c = pts2[i2];
      if (cross(a, b, c) <= 0) continue;
      let ok = true;
      for (const j of idx) if (j !== i0 && j !== i1 && j !== i2 && inside(pts2[j], a, b, c)) { ok = false; break; }
      if (!ok) continue;
      tris.push([i0, i1, i2]); idx.splice(i, 1); cut = true; break;
    }
    if (!cut) break;
  }
  if (idx.length === 3) tris.push([idx[0], idx[1], idx[2]]);
  else for (let i = 1; i + 1 < idx.length; i++) tris.push([idx[0], idx[i], idx[i + 1]]);   // degenerate rest: fan
  return tris;
}
function triangulateFace3(P, face) {
  if (face.length === 3) return [face];
  if (face.length === 4) return [[face[0], face[1], face[2]], [face[0], face[2], face[3]]];
  // Newell normal -> drop the dominant axis
  let nx = 0, ny = 0, nz = 0;
  for (let i = 0; i < face.length; i++) {
    const a = P[face[i]], b = P[face[(i + 1) % face.length]];
    if (!a || !b) return [];
    nx += (a[1] - b[1]) * (a[2] + b[2]); ny += (a[2] - b[2]) * (a[0] + b[0]); nz += (a[0] - b[0]) * (a[1] + b[1]);
  }
  const ax = Math.abs(nx), ay = Math.abs(ny), az = Math.abs(nz);
  const pr = az >= ax && az >= ay ? (p) => [p[0], p[1]] : ax >= ay ? (p) => [p[1], p[2]] : (p) => [p[2], p[0]];
  const back = (az >= ax && az >= ay ? nz : ax >= ay ? nx : ny) < 0;      // (triangulate turns its triangles counter-clockwise: back to the face's side)
  return triangulate(face.map((k) => pr(P[k]))).map((t) => (back ? [t[2], t[1], t[0]] : t).map((k) => face[k]));
}

// 2D convex hull (monotone chain)
function hull2(pts) {
  const p = pts.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  if (p.length < 3) return p;
  const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lo = [], up = [];
  for (const q of p) { while (lo.length >= 2 && cr(lo[lo.length - 2], lo[lo.length - 1], q) <= 0) lo.pop(); lo.push(q); }
  for (let i = p.length - 1; i >= 0; i--) { const q = p[i]; while (up.length >= 2 && cr(up[up.length - 2], up[up.length - 1], q) <= 0) up.pop(); up.push(q); }
  return lo.slice(0, -1).concat(up.slice(0, -1));
}

// 3D convex hull: incremental (O(n^2) worst case; inputs are small: hulls of a few primitives)
function hull3(points) {
  const P = [];
  const seen = new Set();
  for (const p of points) { const k = p.map((x) => x.toFixed(5)).join(","); if (!seen.has(k)) { seen.add(k); P.push(p); } }
  if (P.length < 4) return null;
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  // initial tetrahedron
  let i0 = 0, i1 = -1, i2 = -1, i3 = -1, best = 0;
  for (let i = 1; i < P.length; i++) { const d = dot(sub(P[i], P[i0]), sub(P[i], P[i0])); if (d > best) { best = d; i1 = i; } }
  best = 0;
  for (let i = 0; i < P.length; i++) { const c = cross(sub(P[i1], P[i0]), sub(P[i], P[i0])); const d = dot(c, c); if (d > best) { best = d; i2 = i; } }
  if (i2 < 0) return null;
  const n0 = cross(sub(P[i1], P[i0]), sub(P[i2], P[i0]));
  best = 0;
  for (let i = 0; i < P.length; i++) { const d = Math.abs(dot(n0, sub(P[i], P[i0]))); if (d > best) { best = d; i3 = i; } }
  if (i3 < 0 || best < 1e-12) return null;
  let faces = [];
  const mk = (a, b, c) => { const n = cross(sub(P[b], P[a]), sub(P[c], P[a])); return { v: [a, b, c], n, d: dot(n, P[a]) }; };
  const add = (a, b, c, inner) => { let f = mk(a, b, c); if (dot(f.n, P[inner]) - f.d > 0) f = mk(a, c, b); faces.push(f); };
  add(i0, i1, i2, i3); add(i0, i1, i3, i2); add(i0, i2, i3, i1); add(i1, i2, i3, i0);
  const eps = 1e-9 * Math.sqrt(best);
  for (let i = 0; i < P.length; i++) {
    if (i === i0 || i === i1 || i === i2 || i === i3) continue;
    const vis = faces.filter((f) => dot(f.n, P[i]) - f.d > eps * Math.hypot(...f.n));
    if (!vis.length) continue;
    const edges = new Map();
    for (const f of vis) for (let k = 0; k < 3; k++) {
      const a = f.v[k], b = f.v[(k + 1) % 3];
      const key = `${b},${a}`;
      if (edges.has(key)) edges.delete(key); else edges.set(`${a},${b}`, [a, b]);
    }
    faces = faces.filter((f) => !vis.includes(f));
    for (const [a, b] of edges.values()) faces.push(mk(a, b, i));
  }
  return { P, F: faces.map((f) => f.v) };
}

// inverse of an affine row-major 4x4 and its action on a point
function inv4(m) {
  const a = m[0], b = m[1], c = m[2], d = m[4], e = m[5], f = m[6], g = m[8], h = m[9], i = m[10];
  const A = e * i - f * h, B = -(d * i - f * g), C = d * h - e * g, det = a * A + b * B + c * C || 1e-300;
  const r = [A, -(b * i - c * h), b * f - c * e, B, a * i - c * g, -(a * f - c * d), C, -(a * h - b * g), a * e - b * d].map((x) => x / det);
  const t = [m[3], m[7], m[11]];
  return [r[0], r[1], r[2], -(r[0] * t[0] + r[1] * t[1] + r[2] * t[2]),
          r[3], r[4], r[5], -(r[3] * t[0] + r[4] * t[1] + r[5] * t[2]),
          r[6], r[7], r[8], -(r[6] * t[0] + r[7] * t[1] + r[8] * t[2]), 0, 0, 0, 1];
}
const apply4 = (m, p) => [m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3], m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7], m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11]];
// a mesh's inside test: its own solid (boolean results), else built from the closed mesh
const meshTester = (m) => m.solid || solidTester(m);

// inside test of a closed triangle mesh {P, F} (any winding): convex -> its face planes (with a tolerance: faces on the
// other child's surface count as inside), else the parity of a ray along +z (triangles bucketed in an xy grid)
function solidTester(m) {
  const P = m.P, F = m.F;
  let lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
  for (const p of P) for (let k = 0; k < 3; k++) { if (p[k] < lo[k]) lo[k] = p[k]; if (p[k] > hi[k]) hi[k] = p[k]; }
  const diag = Math.hypot(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]) || 1, tol = 1e-3 + 1e-7 * diag;
  const out = (p) => p[0] < lo[0] - tol || p[1] < lo[1] - tol || p[2] < lo[2] - tol || p[0] > hi[0] + tol || p[1] > hi[1] + tol || p[2] > hi[2] + tol;
  if (F.length <= 400) {
    const c = [0, 0, 0];
    for (const p of P) { c[0] += p[0]; c[1] += p[1]; c[2] += p[2]; }
    c[0] /= P.length; c[1] /= P.length; c[2] /= P.length;
    const planes = [];
    for (const f of F) {
      const a = P[f[0]], b = P[f[1]], d = P[f[2]];
      const u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]], v = [d[0] - a[0], d[1] - a[1], d[2] - a[2]];
      let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
      const l = Math.hypot(...n);
      if (l < 1e-12) continue;
      n = n.map((x) => x / l);
      let off = n[0] * a[0] + n[1] * a[1] + n[2] * a[2];
      if (n[0] * c[0] + n[1] * c[1] + n[2] * c[2] - off > 0) { n = n.map((x) => -x); off = -off; }
      planes.push([n[0], n[1], n[2], off]);
    }
    const convex = planes.length >= 4 && planes.every((q) => P.every((p) => q[0] * p[0] + q[1] * p[1] + q[2] * p[2] - q[3] <= tol));
    if (convex) { const t = (p) => !out(p) && planes.every((q) => q[0] * p[0] + q[1] * p[1] + q[2] * p[2] - q[3] <= tol); t.planes = planes; t.tol = tol; return t; }
  }
  const G = Math.max(1, Math.min(256, Math.ceil(Math.sqrt(F.length / 4))));
  const sx = (hi[0] - lo[0]) / G || 1, sy = (hi[1] - lo[1]) / G || 1;
  const cell = (x, y) => [Math.min(G - 1, Math.max(0, Math.floor((x - lo[0]) / sx))), Math.min(G - 1, Math.max(0, Math.floor((y - lo[1]) / sy)))];
  const grid = Array.from({ length: G * G }, () => []);
  for (const f of F) {
    const a = P[f[0]], b = P[f[1]], d = P[f[2]];
    const [i0, j0] = cell(Math.min(a[0], b[0], d[0]), Math.min(a[1], b[1], d[1]));
    const [i1, j1] = cell(Math.max(a[0], b[0], d[0]), Math.max(a[1], b[1], d[1]));
    for (let i = i0; i <= i1; i++) for (let j = j0; j <= j1; j++) grid[i * G + j].push(f);
  }
  const t = (q) => {
    if (out(q)) return false;
    const x = q[0] + 1.37e-5, y = q[1] + 0.71e-5, z = q[2];      // off the vertices and edges
    const [i, j] = cell(x, y);
    let n = 0;
    for (const f of grid[i * G + j]) {
      const a = P[f[0]], b = P[f[1]], d = P[f[2]];
      const det = (b[0] - a[0]) * (d[1] - a[1]) - (d[0] - a[0]) * (b[1] - a[1]);
      if (Math.abs(det) < 1e-14) continue;
      const s = ((x - a[0]) * (d[1] - a[1]) - (d[0] - a[0]) * (y - a[1])) / det;
      const t = ((b[0] - a[0]) * (y - a[1]) - (x - a[0]) * (b[1] - a[1])) / det;
      if (s < 0 || t < 0 || s + t > 1) continue;
      if (a[2] + s * (b[2] - a[2]) + t * (d[2] - a[2]) > z) n++;
    }
    return (n & 1) === 1;
  };
  t.L = Math.max(0.3, diag / 300);                      // pieces tested against it: at most this long
  return t;
}
// polygon (3D points) clipped to the half space n.p <= d (Sutherland-Hodgman)
function clipPoly(poly, q, tol) {
  const res = [], f = (p) => q[0] * p[0] + q[1] * p[1] + q[2] * p[2] - q[3] - tol;
  for (let i = 0; i < poly.length; i++) {
    const a = poly[i], b = poly[(i + 1) % poly.length], fa = f(a), fb = f(b);
    if (fa <= 0) res.push(a);
    if ((fa <= 0) !== (fb <= 0)) { const t = fa / (fa - fb); res.push([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])]); }
  }
  return res;
}
// the parts of triangle t inside all the solids of rest (each: any of its testers): its corners and centre all inside ->
// kept, all outside -> dropped, mixed -> split into 4 (while an edge is longer than L, at most depth levels; then by the centre)
function keepInside(t, rest, L, depth, P, F) {
  if (!rest.length) { const b = P.length; P.push(t[0], t[1], t[2]); F.push([b, b + 1, b + 2]); return; }
  keepWhere(t, (p) => rest.every((ts) => ts.some((tt) => tt(p))), L, depth, P, F);
}
// ... the parts of t where ins(point) holds
function keepWhere(t, ins, L, depth, P, F) {
  const put = () => { const b = P.length; P.push(t[0], t[1], t[2]); F.push([b, b + 1, b + 2]); };
  const c = [(t[0][0] + t[1][0] + t[2][0]) / 3, (t[0][1] + t[1][1] + t[2][1]) / 3, (t[0][2] + t[1][2] + t[2][2]) / 3];
  const e = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
  const ic = ins(c), n = (ic ? 1 : 0) + t.reduce((a, p) => a + (ins(p) ? 1 : 0), 0);
  const emax = Math.max(e(t[0], t[1]), e(t[1], t[2]), e(t[2], t[0]));
  if (n === 4) return put();
  if (n === 0 && emax <= 8*L) return;
  if (depth <= 0 || emax <= L) { if (ic) put(); return; }
  const m = (a, b) => [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2];
  const ab = m(t[0], t[1]), bc = m(t[1], t[2]), ca = m(t[2], t[0]);
  for (const s of [[t[0], ab, ca], [ab, t[1], bc], [ca, bc, t[2]], [ab, bc, ca]]) keepWhere(s, ins, L, depth - 1, P, F);
}
// ... for cuts, narrower than the triangles they cross: split only where a triangle's box meets one of the boxes near (of the
// surface ins changes at), a piece clear of them all is kept or dropped as a whole
const triBox = (t) => [0, 1, 2].flatMap((a) => [Math.min(t[0][a], t[1][a], t[2][a]), Math.max(t[0][a], t[1][a], t[2][a])]);
const meet = (a, b) => a[0] <= b[1] && a[1] >= b[0] && a[2] <= b[3] && a[3] >= b[2] && a[4] <= b[5] && a[5] >= b[4];
function splitAt(t, ins, near, L, depth, P, F) {
  const b = triBox(t), nr = near.filter((q) => meet(b, q));
  const e = (i, j) => Math.hypot(t[i][0] - t[j][0], t[i][1] - t[j][1], t[i][2] - t[j][2]), l = [e(0, 1), e(1, 2), e(2, 0)], k = l.indexOf(Math.max(...l));
  if (!nr.length || depth <= 0 || l[k] <= L) {
    if (ins([0, 1, 2].map((a) => (t[0][a] + t[1][a] + t[2][a]) / 3))) { const n = P.length; P.push(...t); F.push([n, n + 1, n + 2]); }
    return;
  }
  const p = t[k], q = t[(k + 1) % 3], r = t[(k + 2) % 3], m = [0, 1, 2].map((a) => (p[a] + q[a]) / 2);      // halved at its longest edge
  splitAt([p, m, r], ins, nr, L, depth - 1, P, F); splitAt([m, q, r], ins, nr, L, depth - 1, P, F);
}

const outside = (ts) => (p) => !ts.some((t) => t(p));
const boxOf = (ms) => {
  const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
  for (const m of ms) for (const f of m.F) for (const k of f) for (let a = 0; a < 3; a++) { const v = m.P[k][a]; if (v < lo[a]) lo[a] = v; if (v > hi[a]) hi[a] = v; }
  return { lo, hi };
};
// modules whose shape the preview does cut out of a difference's first child
const CUTS = new Set(["fin_slot", "hatch_cut", "drop_cut", "cg_marker"]);
// modules drawn exactly
const SMALL = new Set(["st_cradle_local", "st_foot_local", "servo_box_local", "servo_cover_local", "servo_horn_local", "motor_mount_local", "cam_half", "release_mount_ac", "drop_latch_ac", "joiner_half", "joiner_base", "joiner_collar_ac", "cg_letters"]);

export class CaptureBuilder {
  constructor(opts = {}) {
    this.S = null;                       // the run's special variables (set by run())
    this.M = I4();
    this.color = [0.8, 0.8, 0.8];
    this.alpha = 1;
    this.out = [];                       // 3D: {color, alpha, P (transformed points), F (triangles)}
    this.d2 = null;                      // 2D collector while inside an extrusion: list of polygons
    this.cuts = !!opts.cuts;             // show the openings (CUTS) of the parts
    this.maxPolys = opts.maxPolys ?? 2e6;
    this.nTri = 0;
    this.exact = false;                  // in a SMALL part
  }
  user(name, bg, fn) {
    if (bg) return;
    if (!this.scout) {
      if (this.exact || !SMALL.has(name)) return fn();
      this.exact = true;
      try { fn(); } finally { this.exact = false; }
      return;
    }
    if (!CUTS.has(name)) return;                 // (looking for the cuts among a difference's children: only they are run)
    this.scout = false;
    try { fn(); } finally { this.scout = true; }
  }
  ifor(fn) { fn(); }      // intersection_for: drawn as the union of its iterations
  iter(fn) { fn(); }
  withM(m, fn) { const old = this.M; this.M = mul(old, m); try { fn(); } finally { this.M = old; } }
  xf(p) {
    const m = this.M, x = num(p[0]), y = num(p[1]), z = num(p[2]);
    return [m[0] * x + m[1] * y + m[2] * z + m[3], m[4] * x + m[5] * y + m[6] * z + m[7], m[8] * x + m[9] * y + m[10] * z + m[11]];
  }
  emit(P, F, solid, polys) {   // P local points, F faces (any polygon); solid: its inside test in local coordinates (an open piece of a
                         // boolean result: the solid it bounds), else the mesh is closed and its own solid
    if (this.nTri > this.maxPolys) return;
    const Q = P.map((p) => this.xf(p));
    const tris = [];
    for (const f of F) for (const t of triangulateFace3(P, f)) tris.push(t);
    // a mirrored (negative determinant) transform flips the winding; the viewer draws both sides
    this.nTri += tris.length;
    const o = { color: this.color, alpha: this.alpha, P: Q, F: tris };
    if (solid) { const Mi = inv4(this.M); o.solid = (q) => solid(apply4(Mi, q)); }
    if (polys) {                                                 // (an exact result's polygons go along)
      const m = this.M, Mi = inv4(m);
      const det = m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8]) + m[2] * (m[4] * m[9] - m[5] * m[8]);
      o.polys = bsp.moved(polys, (p) => this.xf(p), (n) => [0, 1, 2].map((i) => Mi[i] * n[0] + Mi[4 + i] * n[1] + Mi[8 + i] * n[2]), det < 0);
    }
    this.out.push(o);
  }
  emit2(polys) {  // 2D polygons in the current (2D) transform
    const m = this.M;
    for (const poly of polys) this.d2.push(poly.map((p) => [m[0] * p[0] + m[1] * p[1] + m[3], m[4] * p[0] + m[5] * p[1] + m[7]]));
  }
  // collect the children in a fresh frame; returns {meshes, polys}
  sub(fn, twoD) {
    const saved = { M: this.M, out: this.out, d2: this.d2 };
    this.M = I4(); this.out = []; this.d2 = twoD ? [] : this.d2;
    try { fn(); return { meshes: this.out, polys: this.d2 || [] }; }
    finally { this.M = saved.M; this.out = saved.out; this.d2 = saved.d2; }
  }

  op(name, args, ch, bg, pos) {
    if (bg || this.scout) return;
    const S = this.S;
    const run = () => { if (ch.n) ch.run(); };
    switch (name) {
      case "union": case "group": case "render": case "children": case "offset": case "resize":
        return run();
      case "difference": return this.difference(ch);
      case "minkowski":
        if (ch.n) ch.run(0);
        return;
      case "intersection": return this.intersection(ch);
      case "translate": { const a = args(); const v = vec3(a.n.v ?? a.p[0]); return this.withM([1, 0, 0, v[0], 0, 1, 0, v[1], 0, 0, 1, v[2], 0, 0, 0, 1], run); }
      case "scale": { const a = args(); const v = vec3(a.n.v ?? a.p[0], 1); return this.withM([v[0], 0, 0, 0, 0, v[1], 0, 0, 0, 0, v[2], 0, 0, 0, 0, 1], run); }
      case "rotate": {
        const a = args(); const ang = a.n.a ?? a.p[0], ax = a.n.v ?? a.p[1];
        let m;
        if (Array.isArray(ang)) { const r = vec3(ang); m = mul(rotZ(r[2]), mul(rotY(r[1]), rotX(r[0]))); }
        else if (Array.isArray(ax)) m = rotAxis(num(ang), vec3(ax));
        else m = rotZ(num(ang));
        return this.withM(m, run);
      }
      case "mirror": {
        const a = args(); const v = vec3(a.n.v ?? a.p[0]); const d = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
        if (!d) return run();
        const [x, y, z] = v.map((c) => c / Math.sqrt(d));
        return this.withM([1 - 2 * x * x, -2 * x * y, -2 * x * z, 0, -2 * x * y, 1 - 2 * y * y, -2 * y * z, 0, -2 * x * z, -2 * y * z, 1 - 2 * z * z, 0, 0, 0, 0, 1], run);
      }
      case "multmatrix": {
        const a = args(); const m = a.n.m ?? a.p[0];
        if (!Array.isArray(m)) return run();
        const r = I4();
        for (let i = 0; i < Math.min(4, m.length); i++) if (Array.isArray(m[i])) for (let j = 0; j < 4; j++) r[i * 4 + j] = num(m[i][j], r[i * 4 + j]);
        return this.withM(r, run);
      }
      case "color": {
        const a = args(); const c = a.n.c ?? a.p[0]; const al = a.n.alpha ?? a.p[1];
        const oc = this.color, oa = this.alpha;
        if (typeof c === "string") this.color = c;
        else if (Array.isArray(c)) { this.color = [num(c[0]), num(c[1]), num(c[2])]; if (c.length > 3) this.alpha = num(c[3], 1); }
        if (typeof al === "number") this.alpha = al;
        try { run(); } finally { this.color = oc; this.alpha = oa; }
        return;
      }
      case "hull": {
        if (this.d2) {
          const r = this.sub(run, true);
          return this.emit2([hull2(r.polys.flat())]);
        }
        const r = this.sub(run, false);
        const pts = r.meshes.flatMap((m) => m.P);
        const h = hull3(pts);
        if (h) this.emit(h.P, h.F);
        return;
      }
      case "polyhedron": {
        if (this.d2) return;
        const a = args(); const P = a.n.points ?? a.p[0]; const F = a.n.faces ?? a.n.triangles ?? a.p[1];
        if (!Array.isArray(P) || !Array.isArray(F)) return;
        return this.emit(P, F.filter((f) => Array.isArray(f) && f.length >= 3));
      }
      case "cube": {
        if (this.d2) return;
        const a = args(); const s = vec3(a.n.size ?? a.p[0] ?? 1, 1); const c = T(a.n.center ?? a.p[1]);
        const o = c ? s.map((x) => -x / 2) : [0, 0, 0];
        const P = [];
        for (let k = 0; k < 8; k++) P.push([o[0] + (k & 1 ? s[0] : 0), o[1] + (k & 2 ? s[1] : 0), o[2] + (k & 4 ? s[2] : 0)]);
        return this.emit(P, [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]]);
      }
      case "cylinder": {
        if (this.d2) return;
        const a = args(); const n = a.n;
        const h = num(n.h ?? a.p[0], 1);
        let r1 = n.r1 ?? (n.d1 !== undefined ? n.d1 / 2 : undefined), r2 = n.r2 ?? (n.d2 !== undefined ? n.d2 / 2 : undefined);
        const r = n.r ?? (n.d !== undefined ? n.d / 2 : a.p[1]);
        r1 = num(r1 ?? r, 1); r2 = num(r2 ?? r ?? (a.p[2] !== undefined ? a.p[2] : undefined), r1);
        if (a.p[1] !== undefined && a.p[2] !== undefined && n.r === undefined && n.d === undefined) { r1 = num(a.p[1]); r2 = num(a.p[2]); }
        const z0 = T(n.center) ? -h / 2 : 0;
        const fn = this.withS(n, () => fragments(Math.max(r1, r2), S));
        const P = [], F = [];
        for (let i = 0; i < fn; i++) { const t = (2 * Math.PI * i) / fn; P.push([r1 * Math.cos(t), r1 * Math.sin(t), z0], [r2 * Math.cos(t), r2 * Math.sin(t), z0 + h]); }
        for (let i = 0; i < fn; i++) { const j = (i + 1) % fn; F.push([2 * i, 2 * j, 2 * j + 1, 2 * i + 1]); }
        F.push([...Array(fn).keys()].map((i) => 2 * i).reverse(), [...Array(fn).keys()].map((i) => 2 * i + 1));
        return this.emit(P, F);
      }
      case "sphere": {
        if (this.d2) return;
        const a = args(); const r = num(a.n.r ?? (a.n.d !== undefined ? a.n.d / 2 : a.p[0]), 1);
        const fn = this.withS(a.n, () => fragments(r, S));
        const rings = Math.max(2, Math.floor((fn + 1) / 2));
        const P = [], F = [];
        for (let i = 0; i < rings; i++) {
          const phi = (Math.PI * (i + 0.5)) / rings, z = r * Math.cos(phi), rr = r * Math.sin(phi);
          for (let j = 0; j < fn; j++) { const t = (2 * Math.PI * j) / fn; P.push([rr * Math.cos(t), rr * Math.sin(t), z]); }
        }
        for (let i = 0; i + 1 < rings; i++) for (let j = 0; j < fn; j++) {
          const k = (j + 1) % fn; F.push([i * fn + j, i * fn + k, (i + 1) * fn + k, (i + 1) * fn + j]);
        }
        F.push([...Array(fn).keys()], [...Array(fn).keys()].map((j) => (rings - 1) * fn + j).reverse());
        return this.emit(P, F);
      }
      // ------------------------------------------------ 2D
      case "polygon": {
        if (!this.d2) return;
        const a = args(); const P = a.n.points ?? a.p[0]; const paths = a.n.paths ?? a.p[1];
        if (!Array.isArray(P)) return;
        const pts = P.map((p) => [num(p[0]), num(p[1])]);
        if (Array.isArray(paths) && paths.length) return this.emit2([paths[0].map((k) => pts[k]).filter(Boolean)]);
        return this.emit2([pts]);
      }
      case "square": {
        if (!this.d2) return;
        const a = args(); const s = a.n.size ?? a.p[0] ?? 1; const sz = Array.isArray(s) ? [num(s[0], 1), num(s[1], 1)] : [num(s, 1), num(s, 1)];
        const c = T(a.n.center ?? a.p[1]); const o = c ? [-sz[0] / 2, -sz[1] / 2] : [0, 0];
        return this.emit2([[[o[0], o[1]], [o[0] + sz[0], o[1]], [o[0] + sz[0], o[1] + sz[1]], [o[0], o[1] + sz[1]]]]);
      }
      case "circle": {
        if (!this.d2) return;
        const a = args(); const r = num(a.n.r ?? (a.n.d !== undefined ? a.n.d / 2 : a.p[0]), 1);
        const fn = this.withS(a.n, () => fragments(r, S));
        return this.emit2([[...Array(fn).keys()].map((i) => [r * Math.cos((2 * Math.PI * i) / fn), r * Math.sin((2 * Math.PI * i) / fn)])]);
      }
      case "linear_extrude": {
        if (this.d2) return;
        const a = args(); const n = a.n;
        const h = num(n.height ?? a.p[0], 1);
        const sc = n.scale === undefined ? [1, 1] : Array.isArray(n.scale) ? [num(n.scale[0], 1), num(n.scale[1], 1)] : [num(n.scale, 1), num(n.scale, 1)];
        const tw = num(n.twist, 0);
        const slices = tw ? Math.max(2, Math.ceil(Math.abs(tw) / 5)) : 1;
        const z0 = T(n.center) ? -h / 2 : 0;
        const r = this.sub(run, true);
        for (let poly of r.polys) {
          if (poly.length < 3) continue;
          if (poly.reduce((t, p, i) => { const q = poly[(i + 1) % poly.length]; return t + p[0] * q[1] - q[0] * p[1]; }, 0) < 0) poly = poly.slice().reverse();   // (its walls face as its caps do)
          const m = poly.length, P = [], F = [];
          for (let s = 0; s <= slices; s++) {
            const t = s / slices, kx = 1 + (sc[0] - 1) * t, ky = 1 + (sc[1] - 1) * t, ang = -tw * t * D2R;
            const c = Math.cos(ang), sn = Math.sin(ang);
            for (const p of poly) { const x = p[0] * kx, y = p[1] * ky; P.push([x * c - y * sn, x * sn + y * c, z0 + h * t]); }
          }
          for (let s = 0; s < slices; s++) for (let i = 0; i < m; i++) { const j = (i + 1) % m; F.push([s * m + i, s * m + j, (s + 1) * m + j, (s + 1) * m + i]); }
          for (const t of triangulate(poly)) { F.push([t[2], t[1], t[0]]); F.push([slices * m + t[0], slices * m + t[1], slices * m + t[2]]); }
          this.emit(P, F);
        }
        return;
      }
      case "rotate_extrude": {
        if (this.d2) return;
        const a = args(); const ang = num(a.n.angle, 360);
        const r = this.sub(run, true);
        for (const poly of r.polys) {
          const rmax = Math.max(...poly.map((p) => Math.abs(p[0])));
          const fn = Math.max(3, Math.ceil(this.withS(a.n, () => fragments(rmax, S)) * Math.abs(ang) / 360));
          const m = poly.length, P = [], F = [];
          const closed = Math.abs(ang) >= 360;
          const steps = closed ? fn : fn + 1;
          for (let s = 0; s < steps; s++) {
            const t = (ang * D2R * s) / fn, c = Math.cos(t), sn = Math.sin(t);
            for (const p of poly) P.push([p[0] * c, p[0] * sn, p[1]]);
          }
          for (let s = 0; s < fn; s++) { const s2 = closed ? (s + 1) % fn : s + 1; for (let i = 0; i < m; i++) { const j = (i + 1) % m; F.push([s * m + i, s * m + j, s2 * m + j, s2 * m + i]); } }
          this.emit(P, F);
        }
        return;
      }
      case "text": case "projection": case "import": case "surface": case "echo":
        return;
      default:
        return run();
    }
  }
  // intersection: every child's triangles kept where they lie inside all the other children (the result's surface is made
  // of exactly those pieces). Inside a child = inside any of its meshes (a union is not merged): a convex mesh (boxes,
  // prisms, slabs) by its face planes, any other (the cavity and section lofts are not convex) by the parity of a ray
  // along +z. (Clipping one child by the others' convex hulls drew a non-convex child's own walls - the cavity's ceiling
  // and floor in the joiner parts - and none of the others' surfaces.)
  intersection(ch) {
    if (this.d2) { if (ch.n) ch.run(0); return; }
    if (this.exact) return this.boolean(ch, true);
    const kids = [];
    for (let i = 0; i < ch.n; i++) kids.push(this.sub(() => ch.run(i), false).meshes);
    const kids2 = kids.filter((k) => k.some((m) => m.F.length));
    if (kids2.length < kids.length || !kids.length) return;      // (an empty child: nothing is inside it, as in OpenSCAD)
    // (a child's open pieces from a nested boolean bring their solid along: the same test for every piece, kept once)
    const testers = kids2.map((k) => [...new Set(k.filter((m) => m.F.length).map(meshTester))]);
    const result = (p) => testers.every((ts) => ts.some((t) => t(p)));
    const oc = this.color, oa = this.alpha;
    kids2.forEach((k, i) => {
      const others = testers.filter((ts, j) => j !== i);
      // a child of one convex mesh clips exactly; the rest are point tests on pieces at most L long
      const convex = others.filter((ts) => ts.length === 1 && ts[0].planes).map((ts) => ts[0]);   // (planes: in this frame)
      const rest = others.filter((ts) => !(ts.length === 1 && ts[0].planes));
      const L = rest.length ? Math.min(0.5, ...rest.flat().map((t) => t.L ?? 0.5)) : Infinity;   // (a nested result's solid: 0.5 mm)
      // the other children's bounding boxes clip exactly first (the library's clipping boxes are 1000 mm cubes)
      const boxes = kids2.filter((kk, j) => j !== i).map((kk) => {
        const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
        for (const mm of kk) for (const q of mm.P) for (let a = 0; a < 3; a++) { if (q[a] < lo[a]) lo[a] = q[a]; if (q[a] > hi[a]) hi[a] = q[a]; }
        return [[1, 0, 0, hi[0]], [0, 1, 0, hi[1]], [0, 0, 1, hi[2]], [-1, 0, 0, -lo[0]], [0, -1, 0, -lo[1]], [0, 0, -1, -lo[2]]];
      }).flat();
      for (const m of k) {
        const P = [], F = [];
        for (const f of m.F) {
          let poly = [m.P[f[0]], m.P[f[1]], m.P[f[2]]];
          for (const q of boxes) { poly = clipPoly(poly, q, 1e-3); if (poly.length < 3) break; }
          if (poly.length < 3) continue;
          for (const t of convex) { for (const q of t.planes) { poly = clipPoly(poly, q, t.tol); if (poly.length < 3) break; } if (poly.length < 3) break; }
          if (poly.length < 3) continue;
          for (let j = 1; j + 1 < poly.length; j++) {
            const t = [poly[0], poly[j], poly[j + 1]];
            const em = Math.max(...[0, 1, 2].map((a) => Math.hypot(t[a][0] - t[(a + 1) % 3][0], t[a][1] - t[(a + 1) % 3][1], t[a][2] - t[(a + 1) % 3][2])));
            keepInside(t, rest, L, Math.min(12, Math.max(1, Math.ceil(Math.log2(em / L)))), P, F);   // (down to L: only the pieces that cross)
          }
        }
        if (!F.length) continue;
        this.color = m.color; this.alpha = m.alpha;
        this.emit(P, F, result);
      }
    });
    this.color = oc; this.alpha = oa;
  }
  // exact: every piece of the first child cut by all the pieces of the others (common: the pieces they share)
  boolean(ch, common) {
    const kid = (i) => this.sub(() => ch.run(i), false).meshes.filter((m) => m.F.length), oc = this.color, oa = this.alpha;
    let ms = ch.n ? kid(0) : [];
    for (let i = 1; i < ch.n && ms.length; i++) {
      const by = kid(i);
      if (common) ms = ms.flatMap((m) => by.map((b) => ({ ...m, ...bsp.intersection(m, b) })));
      else for (const b of by) ms = ms.map((m) => ({ ...m, ...bsp.difference(m, b) }));
      ms = ms.filter((m) => m.F.length);
    }
    for (const m of ms) { this.color = m.color; this.alpha = m.alpha; this.emit(m.P, m.F, undefined, m.polys); }
    this.color = oc; this.alpha = oa;
  }
  // difference: the first child, with the CUTS among the others taken out of it: its triangles outside each cut, and the
  // cut's own surface where it lies inside the first child (the groove's walls and floor)
  difference(ch) {
    if (!ch.n) return;
    if (this.exact && !this.d2) return this.boolean(ch, false);
    const cuts = [];
    if (this.cuts && !this.d2) for (let i = 1; i < ch.n; i++) {
      const c = this.sub(() => { this.scout = true; try { ch.run(i); } finally { this.scout = false; } }, false).meshes.filter((m) => m.F.length);
      cuts.push(...c);
    }
    if (!cuts.length) return ch.run(0);
    const body = this.sub(() => ch.run(0), false).meshes.filter((m) => m.F.length);
    if (!body.length) return;
    const tb = [...new Set(body.map(meshTester))], tc = cuts.map(meshTester), out = outside(tc);
    const solid = (p) => out(p) && tb.some((t) => t(p));
    const A = boxOf(body), L = 0.8, D = 24, oc = this.color, oa = this.alpha;
    const faces = (ms) => ms.flatMap((m) => m.F.map((f) => triBox(f.map((k) => m.P[k])))), nc = faces(cuts), nb = faces(body);
    const planes = [[1, 0, 0, A.hi[0]], [0, 1, 0, A.hi[1]], [0, 0, 1, A.hi[2]], [-1, 0, 0, -A.lo[0]], [0, -1, 0, -A.lo[1]], [0, 0, -1, -A.lo[2]]];
    const put = (m, fn) => { const P = [], F = []; for (const f of m.F) fn(f.map((k) => m.P[k]), P, F); if (F.length) { this.color = m.color; this.alpha = m.alpha; this.emit(P, F, solid); } };
    const all = [0, 1, 2].flatMap((a) => [Math.min(...nc.map((q) => q[2 * a])), Math.max(...nc.map((q) => q[2 * a + 1]))]);
    for (const m of body) put(m, (t, P, F) => {
      if (meet(triBox(t), all)) splitAt(t, out, nc, L, D, P, F); else { const b = P.length; P.push(...t); F.push([b, b + 1, b + 2]); }
    });
    cuts.forEach((m, i) => {
      const others = tc.filter((t, j) => j !== i), ins = (p) => tb.some((t) => t(p)) && !others.some((o) => o(p)), near = nb.concat(faces(cuts.filter((c, j) => j !== i)));
      put({ ...m, color: body[0].color, alpha: body[0].alpha }, (t, P, F) => {
        let poly = t;                           // (the cuts reach far beyond the part: to its bounding box first)
        for (const q of planes) { poly = clipPoly(poly, q, 1e-3); if (poly.length < 3) return; }
        for (let j = 1; j + 1 < poly.length; j++) splitAt([poly[0], poly[j], poly[j + 1]], ins, near, L, D, P, F);
      });
    });
    this.color = oc; this.alpha = oa;
  }
  withS(n, fn) {   // $fn / $fa / $fs given as arguments of a primitive
    const S = this.S, old = {};
    for (const k of ["$fn", "$fa", "$fs"]) if (n[k] !== undefined) { old[k] = S[k]; S[k] = n[k]; }
    try { return fn(); } finally { Object.assign(S, old); }
  }

  // merge the captured meshes per color/alpha into flat buffers (transferable)
  result() {
    const groups = new Map();
    for (const m of this.out) {
      const key = JSON.stringify([m.color, m.alpha]);
      if (!groups.has(key)) groups.set(key, { color: m.color, alpha: m.alpha, P: [], F: [], n: 0 });
      const g = groups.get(key);
      for (const p of m.P) g.P.push(p[0], p[1], p[2]);
      for (const f of m.F) g.F.push(f[0] + g.n, f[1] + g.n, f[2] + g.n);
      g.n += m.P.length;
    }
    return [...groups.values()].map((g) => ({ color: g.color, alpha: g.alpha, pos: new Float32Array(g.P), idx: new Uint32Array(g.F) }));
  }
}
