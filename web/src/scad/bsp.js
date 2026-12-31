// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Exact difference and intersection of small closed meshes (BSP trees), for the preview of the small printed parts
// =====================================================================
//  A mesh is {P: points, F: triangles}; its winding may be either way round, but the same all over. The result is closed again
//  and can be cut further; it keeps its polygons with their planes (polys: a plane worked out again from a sliver is off).
// =====================================================================
const EPS = 1e-5;
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const flip = (p) => ({ v: p.v.slice().reverse(), n: p.n.map((x) => -x), d: -p.d });

// triangles -> polygons {v, n, d}, facing outward
function polys(m) {
  if (m.polys) return m.polys;
  let vol = 0;
  for (const f of m.F) vol += dot(m.P[f[0]], cross(m.P[f[1]], m.P[f[2]]));
  const out = [];
  for (const f of m.F) {
    const v = (vol < 0 ? [f[0], f[2], f[1]] : f).map((k) => m.P[k]), n = cross(sub(v[1], v[0]), sub(v[2], v[0])), l = Math.hypot(...n);
    if (l < 1e-9) continue;
    const u = n.map((x) => x / l);
    out.push({ v, n: u, d: dot(u, v[0]) });
  }
  return out;
}
// polygon p against the plane q: into the lists on the plane (facing as it does / the other way), in front, behind
function split(q, p, same, other, front, back) {
  const s = p.v.map((x) => { const t = dot(q.n, x) - q.d; return t < -EPS ? -1 : t > EPS ? 1 : 0; });
  const hasF = s.includes(1), hasB = s.includes(-1);
  if (!hasF && !hasB) (dot(q.n, p.n) > 0 ? same : other).push(p);
  else if (!hasB) front.push(p);
  else if (!hasF) back.push(p);
  else {
    const f = [], b = [];
    p.v.forEach((x, i) => {
      const j = (i + 1) % p.v.length, y = p.v[j];
      if (s[i] >= 0) f.push(x);
      if (s[i] <= 0) b.push(x);
      if (s[i] * s[j] < 0) { const t = (q.d - dot(q.n, x)) / dot(q.n, sub(y, x)), z = x.map((c, a) => c + t * (y[a] - c)); f.push(z); b.push(z); }
    });
    if (f.length >= 3) front.push({ ...p, v: f });
    if (b.length >= 3) back.push({ ...p, v: b });
  }
}
function tree(list) {
  if (!list.length) return null;
  const q = list[list.length >> 1], node = { q, front: null, back: null }, f = [], b = [], on = [];
  for (const p of list) split(q, p, on, on, f, b);
  node.front = tree(f); node.back = tree(b);
  return node;
}
// the parts of the polygons outside (or, keep = "in", inside) the tree's solid; onSame: keep those on its surface that face as it does
function clip(node, list, keep, onSame) {
  if (!list.length) return list;
  const f = [], b = [], same = [], other = [];
  for (const p of list) split(node.q, p, same, other, f, b);
  (onSame ? (keep === "in" ? b : f) : (keep === "in" ? f : b)).push(...same);
  (keep === "in" ? f : f).push(...other);
  const front = node.front ? clip(node.front, f, keep, onSame) : keep === "in" ? [] : f;
  const back = node.back ? clip(node.back, b, keep, onSame) : keep === "in" ? b : [];
  return front.concat(back);
}
const box = (m) => [0, 1, 2].flatMap((a) => { let lo = Infinity, hi = -Infinity; for (const f of m.F) for (const k of f) { const v = m.P[k][a]; if (v < lo) lo = v; if (v > hi) hi = v; } return [lo, hi]; });
const apart = (a, b) => [0, 1, 2].some((k) => a[2 * k] >= b[2 * k + 1] || a[2 * k + 1] <= b[2 * k]);
function mesh(list) {
  const P = [], F = [];
  for (const p of list) { const n = P.length; P.push(...p.v); for (let i = 1; i + 1 < p.v.length; i++) F.push([n, n + i, n + i + 1]); }
  return { P, F, polys: list };
}
// the polygons moved by point: x -> A x + t, normal: n -> transposed inverse of A (not to length); mirrored: turned round
export const moved = (list, point, normal, mirrored) => list.map((p) => {
  const n = normal(p.n), l = Math.hypot(...n), v = p.v.map(point), u = n.map((x) => x / l);
  if (mirrored) v.reverse();
  return { v, n: u, d: v.reduce((a, x) => a + dot(u, x), 0) / v.length };
});
// a without b
export function difference(a, b) {
  if (apart(box(a), box(b))) return a;
  const A = polys(a), B = polys(b);
  if (!A.length || !B.length) return a;
  return mesh(clip(tree(B), A, "out", false).concat(clip(tree(A), B, "in", false).map(flip)));
}
// what a and b share
export function intersection(a, b) {
  if (apart(box(a), box(b))) return mesh([]);
  const A = polys(a), B = polys(b);
  if (!A.length || !B.length) return mesh([]);
  return mesh(clip(tree(B), A, "in", true).concat(clip(tree(A), B, "in", false)));
}
