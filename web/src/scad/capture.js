// =====================================================================
//  Capturing geometry builder: the preview meshes of a run
// =====================================================================
//  Executes the module tree like OpenSCAD but without CSG: union / children are all drawn,
//  difference / intersection / minkowski draw their FIRST child only (the outer shape: slits, ribs,
//  holes and channels are not shown), hull is a real convex hull. Primitives: polyhedron, cube,
//  cylinder, sphere, linear_extrude / rotate_extrude of polygon / square / circle (+ 2D hull, union).
//  Transforms: translate, rotate, scale, mirror, multmatrix, color. text / projection / offset /
//  import are skipped (offset passes its child through).
//
//  Output: meshes [{color, alpha, pos: Float32Array (xyz), idx: Uint32Array}], merged per color.
// =====================================================================
import { T } from "./runtime.js";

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
  return triangulate(face.map((k) => pr(P[k]))).map((t) => t.map((k) => face[k]));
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

export class CaptureBuilder {
  constructor(opts = {}) {
    this.S = null;                       // the run's special variables (set by run())
    this.M = I4();
    this.color = [0.8, 0.8, 0.8];
    this.alpha = 1;
    this.out = [];                       // 3D: {color, alpha, P (transformed points), F (triangles)}
    this.d2 = null;                      // 2D collector while inside an extrusion: list of polygons
    this.maxPolys = opts.maxPolys ?? 2e6;
    this.nTri = 0;
  }
  user(name, bg, fn) { if (!bg) fn(); }
  ifor(fn) { fn(); }      // intersection_for: drawn as the union of its iterations
  iter(fn) { fn(); }
  withM(m, fn) { const old = this.M; this.M = mul(old, m); try { fn(); } finally { this.M = old; } }
  xf(p) {
    const m = this.M, x = num(p[0]), y = num(p[1]), z = num(p[2]);
    return [m[0] * x + m[1] * y + m[2] * z + m[3], m[4] * x + m[5] * y + m[6] * z + m[7], m[8] * x + m[9] * y + m[10] * z + m[11]];
  }
  emit(P, F) {   // P local points, F faces (any polygon)
    if (this.nTri > this.maxPolys) return;
    const Q = P.map((p) => this.xf(p));
    const tris = [];
    for (const f of F) for (const t of triangulateFace3(P, f)) tris.push(t);
    // a mirrored (negative determinant) transform flips the winding; the viewer draws both sides
    this.nTri += tris.length;
    this.out.push({ color: this.color, alpha: this.alpha, P: Q, F: tris });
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
    if (bg) return;
    const S = this.S;
    const run = () => { if (ch.n) ch.run(); };
    switch (name) {
      case "union": case "group": case "render": case "children": case "offset": case "resize":
        return run();
      case "difference": case "minkowski":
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
        for (const poly of r.polys) {
          if (poly.length < 3) continue;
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
  // intersection: the most detailed child, its triangles kept where they lie inside the convex hulls
  // of the other children (the library intersects shapes with boxes, prisms and slabs)
  intersection(ch) {
    if (this.d2) { if (ch.n) ch.run(0); return; }
    const kids = [];
    for (let i = 0; i < ch.n; i++) kids.push(this.sub(() => ch.run(i), false).meshes);
    const ntri = (ms) => ms.reduce((a, m) => a + m.F.length, 0);
    const kids2 = kids.filter((k) => k.length);
    if (!kids2.length) return;
    let best = kids2[0];
    for (const k of kids2) if (ntri(k) > ntri(best)) best = k;
    const clips = [];
    for (const k of kids2) {
      if (k === best) continue;
      const h = hull3(k.flatMap((m) => m.P));
      if (!h) continue;
      const planes = h.F.map((f) => {
        const [a, b, c] = f.map((i) => h.P[i]);
        const u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]], v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        const n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        const l = Math.hypot(...n) || 1;
        return [n[0] / l, n[1] / l, n[2] / l, (n[0] * a[0] + n[1] * a[1] + n[2] * a[2]) / l];
      });
      clips.push(planes);
    }
    const inside = (p) => clips.every((pl) => pl.every((q) => q[0] * p[0] + q[1] * p[1] + q[2] * p[2] - q[3] <= 1e-3));
    const oc = this.color, oa = this.alpha;
    for (const m of best) {
      const F = m.F.filter((f) => {
        const a = m.P[f[0]], b = m.P[f[1]], c = m.P[f[2]];
        return inside([(a[0] + b[0] + c[0]) / 3, (a[1] + b[1] + c[1]) / 3, (a[2] + b[2] + c[2]) / 3]);
      });
      this.color = m.color; this.alpha = m.alpha;
      this.emit(m.P, F);
    }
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
