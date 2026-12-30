// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Generic utilities (no airframe parameters used)
// =====================================================================

// math
function lerp(a, b, t) = a + (b - a)*t;
// ascending sort of a number list
function qsort(v) = len(v) <= 1 ? v : let(p = v[floor(len(v)/2)])
  concat(qsort([for (x = v) if (x < p) x]), [for (x = v) if (x == p) x], qsort([for (x = v) if (x > p) x]));
function clamp01(t)    = min(1, max(0, t));
function sumv(v)       = len(v) == 0 ? 0 : v * [for (i = v) 1];
function unit(v)      = v/norm(v);
// inverse of a rigid 4x4 transform (rotation + translation)
// inverse of a rigid 4x4 transform (rotation R + translation t, as multmatrix takes it): [R^T, -R^T t]
function minv(M) = let(R = [[M[0][0], M[1][0], M[2][0]], [M[0][1], M[1][1], M[2][1]], [M[0][2], M[1][2], M[2][2]]],
                       t = -(R*[M[0][3], M[1][3], M[2][3]]))
  [[R[0][0], R[0][1], R[0][2], t[0]], [R[1][0], R[1][1], R[1][2], t[1]], [R[2][0], R[2][1], R[2][2], t[2]], [0, 0, 0, 1]];

// Gaussian elimination without pivoting (for diagonally dominant systems, e.g. the lifting line): x with M x = r
function gs_el(A, k = 0) = k == len(A) ? A :
  gs_el([for (i = [0:len(A) - 1]) i <= k ? A[i] : let(f = A[i][k]/A[k][k]) [for (j = [0:len(A[i]) - 1]) A[i][j] - f*A[k][j]]], k + 1);
function gs_bs(U, i, xs) = i < 0 ? xs :
  let(n = len(U), xi = (U[i][n] - (i == n - 1 ? 0 : sumv([for (j = [i + 1:n - 1]) U[i][j]*xs[j - i - 1]])))/U[i][i])
  gs_bs(U, i - 1, concat([xi], xs));
function gauss(M, r) = let(U = gs_el([for (i = [0:len(r) - 1]) concat(M[i], [r[i]])])) gs_bs(U, len(r) - 1, []);

// Thin-airfoil flap (Glauert, x = (1 - cos theta)/2): hinge at chord fraction h (flap chord 1 - h); theta_h in deg.
// flap_tau: lift effectiveness (dcl/ddelta = 2 pi tau), flap_dcm: cm_c/4 change per rad of deflection (+ TE down).
// tools/vlm_wing.py thin_dcl / thin_dcm are the same formulas (tests/python/test_cross_language.py).
function flap_theta(h) = acos(max(-1, min(1, 1 - 2*h)));
function flap_tau(h) = let(th = flap_theta(h)) 1 - (th*PI/180 - sin(th))/PI;
function flap_dcm(h) = let(th = flap_theta(h)) -0.5*sin(th)*(1 - cos(th));

// Cubic Hermite on t in [0, 1]: p0 -> p1 with end slopes m0, m1 (per unit t)
function herm(p0, p1, m1, t, m0 = 0) = p0*(2*t*t*t - 3*t*t + 1) + p1*(3*t*t - 2*t*t*t) + m0*(t*t*t - 2*t*t + t) + m1*(t*t*t - t*t);

// C1 cubic through the points tab = [[u, v], ...] (u ascending): Hermite segments with Catmull-Rom slopes
// (one-sided at the ends), constant outside [u_first, u_last]; d for an empty table
function spline(tab, u, d = 0) = let(n = len(tab))
  n == 0 ? d : n == 1 || u <= tab[0][0] ? tab[0][1] : u >= tab[n - 1][0] ? tab[n - 1][1] :
  let(i = max([for (k = [0:n - 2]) if (tab[k][0] <= u) k]),
      m = function(k) let(a = max(0, k - 1), b = min(n - 1, k + 1)) (tab[b][1] - tab[a][1])/(tab[b][0] - tab[a][0]),
      h = tab[i + 1][0] - tab[i][0])
  herm(tab[i][1], tab[i + 1][1], m(i + 1)*h, (u - tab[i][0])/h, m(i)*h);

// Bisection for the sign change of fn on [lo, hi]; up = true: fn > 0 at hi (rising edge)
function bisect(fn, lo, hi, up, it = 14) =     // up: fn > 0 at hi (search the rising edge)
  it == 0 ? (up ? hi : lo) :
  let(m = (lo + hi)/2) (fn(m) > 0) == up ? bisect(fn, lo, m, up, it - 1) : bisect(fn, m, hi, up, it - 1);

// directions (upper half circle) for exact Minkowski erosion of y(x) profiles
ERODE_A = [for (a = [0:10:180]) [cos(a), sin(a)]];

// Staircase loft for per-layer staggering: the rings P (state +) and M (state -), given at the ascending coarse stations cs
// along the loft axis u, interpolated and switched at every layer boundary of the print. The part prints with z =
// dir*(u - bed) (dir = 1: u up; -1: u down); layer n spans z = first_layer_height + [n, n + 1]*layer_height and has state
// + (n even) or - (n odd); the slab ends 0.01 short of each boundary, so every slice plane (mid-layer) cuts a flat slab.
function ring_lerp(cs, R, u) = let(j = max(0, min(len(cs) - 2, max(concat([0], [for (k = [0:len(cs) - 2]) if (cs[k] <= u) k])))),
                                   t = (u - cs[j])/(cs[j + 1] - cs[j]))
  [for (i = [0:len(R[j]) - 1]) R[j][i] + t*(R[j + 1][i] - R[j][i])];
function stair_rings(cs, P, M, bed, dir) =
  let(h = layer_height, h1 = first_layer_height, e = 0.01, ua = cs[0], ub = cs[len(cs) - 1],
      za = min(dir*(ua - bed), dir*(ub - bed)), zb = max(dir*(ua - bed), dir*(ub - bed)),
      n0 = floor((za - h1)/h), n1 = ceil((zb - h1)/h),
      zs = [for (n = [n0:n1]) let(z0 = max(za, h1 + n*h), z1 = min(zb, h1 + (n + 1)*h), p = ((n % 2) + 2) % 2 == 0)
              if (z1 - z0 > 2*e) each [[z0 + (z0 > za ? e : 0), p], [z1 - (z1 < zb ? e : 0), p]]],
      q = dir > 0 ? zs : [for (i = [len(zs) - 1:-1:0]) zs[i]])
  [for (r = q) ring_lerp(cs, r[1] ? P : M, bed + dir*r[0])];

// tri: the (twisted) quads between two rings split along their shorter diagonal, alike on both sides of the aircraft - else the geometry
// kernel splits them, by the order of the vertices
module loft(rings, tri = false) {
  nr = len(rings); n = len(rings[0]);
  pts = [for (r = rings) each r];
  faces = concat(
    [[for (i = [0:n-1]) i]],
    [[for (i = [n-1:-1:0]) (nr - 1)*n + i]],
    [for (r = [0:nr-2], i = [0:n-1]) let(j = (i + 1) % n)
       if (!tri) [(r + 1)*n + j, r*n + j, r*n + i, (r + 1)*n + i]],
    [if (tri) for (r = [0:nr-2], i = [0:n-1]) let(j = (i + 1) % n, a = (r + 1)*n + j, b = r*n + j, c = r*n + i, d = (r + 1)*n + i)
       each norm(pts[a] - pts[c]) < norm(pts[b] - pts[d]) ? [[a, b, c], [a, c, d]] : [[a, b, d], [b, c, d]]]);
  polyhedron(pts, faces, convexity = 10);
}

function perim(r)   = let(n = len(r)) sumv([for (i = [0:n-1]) norm(r[(i + 1) % n] - r[i])]);
function area2d(r)  = let(n = len(r)) abs(sumv([for (i = [0:n-1])
                        r[i][0]*r[(i+1)%n][1] - r[(i+1)%n][0]*r[i][1]]))/2;
function bbox(pts)  = [[min([for (p = pts) p[0]]), min([for (p = pts) p[1]]), min([for (p = pts) p[2]])],
                       [max([for (p = pts) p[0]]), max([for (p = pts) p[1]]), max([for (p = pts) p[2]])]];

module cyl_between(p0, p1, d) {
  v = p1 - p0; L = norm(v);
  translate(p0) rotate([0, acos(v[2]/L), atan2(v[1], v[0])]) cylinder(h = L, d = d);
}

// Polyhedron between two height functions ftop(x, y) >= fbot(x, y) over a grid
module height_slab(x0, x1, y0, y1, nx, ny, ftop, fbot) {
  n = (nx + 1)*(ny + 1);
  function id(i, j, t) = t*n + j*(nx + 1) + i;
  pts = [for (t = [0, 1], j = [0:ny], i = [0:nx]) let(x = lerp(x0, x1, i/nx), y = lerp(y0, y1, j/ny))
           [x, y, t == 0 ? fbot(x, y) : ftop(x, y)]];
  faces = concat(
    [for (j = [0:ny-1], i = [0:nx-1]) [id(i, j, 0), id(i+1, j, 0), id(i+1, j+1, 0), id(i, j+1, 0)]],
    [for (j = [0:ny-1], i = [0:nx-1]) [id(i, j, 1), id(i, j+1, 1), id(i+1, j+1, 1), id(i+1, j, 1)]],
    [for (i = [0:nx-1]) [id(i, 0, 0), id(i, 0, 1), id(i+1, 0, 1), id(i+1, 0, 0)]],
    [for (i = [0:nx-1]) [id(i, ny, 0), id(i+1, ny, 0), id(i+1, ny, 1), id(i, ny, 1)]],
    [for (j = [0:ny-1]) [id(0, j, 0), id(0, j+1, 0), id(0, j+1, 1), id(0, j, 1)]],
    [for (j = [0:ny-1]) [id(nx, j, 0), id(nx, j, 1), id(nx, j+1, 1), id(nx, j+1, 0)]]);
  polyhedron(pts, faces, convexity = 6);
}

// ---------------------------------------------------------------------
//  Idioms
// ---------------------------------------------------------------------
// the children and their mirror image across the aircraft's centre plane (Y -> -Y): parts modelled on the right side
module both_sides() for (m = [0, 1]) mirror([0, m, 0]) children();
// report verdict: "OK" when the check c holds, else the failure text (the report parsers look for these words)
function ok(c, bad = "DOES NOT FIT") = c ? "OK" : bad;

// JSON for the tools' exports (echo(str("TAG ", json_obj([[key, value], ...])))): a string value is quoted, numbers,
// booleans and vectors as str() writes them; [key, json, true] inserts an already formatted json text
function json_v(v) = is_string(v) ? str("\"", v, "\"") : str(v);
function json_join(l, i = 0) = i >= len(l) ? "" : str(i > 0 ? ", " : "", l[i], json_join(l, i + 1));
function json_obj(kv) = str("{", json_join([for (p = kv) str("\"", p[0], "\": ", len(p) > 2 && p[2] ? p[1] : json_v(p[1]))]), "}");
