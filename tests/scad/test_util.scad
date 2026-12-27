// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// Unit tests of lib/util.scad (generic utilities: no design needed)
include <testlib.scad>
include <../../lib/util.scad>

// --- interpolation and small helpers
check_near("lerp ends and midpoint", [lerp(2, 6, 0), lerp(2, 6, 1), lerp(2, 6, 0.5)], [2, 6, 4]);
check_near("lerp of vectors", lerp([0, 0], [2, 4], 0.25), [0.5, 1]);
check_near("lerp extrapolates", lerp(0, 1, 2), 2);
check_near("clamp01", [clamp01(-1), clamp01(0.3), clamp01(7)], [0, 0.3, 1]);
check_near("sumv", [sumv([]), sumv([1, 2, 3.5])], [0, 6.5]);
check_near("unit has length 1", norm(unit([3, 4, 12])), 1);
check_near("unit keeps the direction", unit([0, 0, 5]), [0, 0, 1]);

// --- qsort
check("qsort sorts", qsort([3, 1, 2, 5, 4]) == [1, 2, 3, 4, 5], qsort([3, 1, 2, 5, 4]), [1, 2, 3, 4, 5]);
check("qsort keeps duplicates", qsort([2, 1, 2, 1]) == [1, 1, 2, 2], qsort([2, 1, 2, 1]), [1, 1, 2, 2]);
check("qsort of empty and single", qsort([]) == [] && qsort([7]) == [7], [qsort([]), qsort([7])], [[], [7]]);
check("qsort negative and fractional", qsort([0.5, -2, 0, -0.5]) == [-2, -0.5, 0, 0.5], qsort([0.5, -2, 0, -0.5]));

// --- minv: inverse of a rigid 4x4 transform (rotation + translation)
function rot_z(a) = [[cos(a), -sin(a), 0, 0], [sin(a), cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
function rot_x(a) = [[1, 0, 0, 0], [0, cos(a), -sin(a), 0], [0, sin(a), cos(a), 0], [0, 0, 0, 1]];
function shift(v) = [[1, 0, 0, v[0]], [0, 1, 0, v[1]], [0, 0, 1, v[2]], [0, 0, 0, 1]];
I4 = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
MT = shift([10, -3, 7])*rot_z(30)*rot_x(-65);
check_near("minv(T) * T = I (rotation + translation)", minv(MT)*MT, I4, 1e-12);
check_near("T * minv(T) = I", MT*minv(MT), I4, 1e-12);
check_near("minv of a translation", minv(shift([1, 2, 3])), shift([-1, -2, -3]), 1e-12);
check_near("minv maps the transformed point back", minv(MT)*(MT*[4, 5, 6, 1]), [4, 5, 6, 1], 1e-12);

// --- herm: cubic Hermite
check_near("herm end values", [herm(1, 3, 0, 0), herm(1, 3, 0, 1)], [1, 3]);
check_near("herm end slopes (finite difference)",
           [(herm(0, 1, 2, 1e-6, 0.5) - herm(0, 1, 2, 0, 0.5))/1e-6, (herm(0, 1, 2, 1, 0.5) - herm(0, 1, 2, 1 - 1e-6, 0.5))/1e-6],
           [0.5, 2], 1e-4);
check_near("herm reproduces a straight line", [for (t = [0:0.25:1]) herm(0, 1, 1, t, 1)], [0, 0.25, 0.5, 0.75, 1], 1e-12);

// --- spline: C1 Catmull-Rom through the table
T = [[0, 0], [0.3, 1], [0.7, 0.5], [1, 2]];
check_near("spline passes through its points", [for (p = T) spline(T, p[0])], [for (p = T) p[1]], 1e-12);
check_near("spline is constant outside the table", [spline(T, -1), spline(T, 3)], [0, 2]);
check_near("spline of an empty table is the default", spline([], 0.5, 7), 7);
check_near("spline of one point is that value", spline([[0.4, 3]], 0.9), 3);
check_near("spline is C1 at an inner point",
           (spline(T, 0.3 + 1e-6) - spline(T, 0.3))/1e-6, (spline(T, 0.3) - spline(T, 0.3 - 1e-6))/1e-6, 1e-3);
L = [[0, 1], [0.5, 2], [1, 3]];
check_near("spline reproduces a straight line", [for (u = [0:0.1:1]) spline(L, u)], [for (u = [0:0.1:1]) 1 + 2*u], 1e-12);

// --- bisect: sign change of fn
check_near("bisect finds the root of a rising function", bisect(function(x) x*x - 2, 0, 2, true, 30), sqrt(2), 1e-8);
check_near("bisect finds the root of a falling function", bisect(function(x) 1 - x, 0, 3, false, 30), 1, 1e-8);
check("bisect brackets the root from the requested side", bisect(function(x) x - 0.5, 0, 1, true, 10) >= 0.5,
      bisect(function(x) x - 0.5, 0, 1, true, 10), ">= 0.5");

// --- polygons
SQ = [[0, 0], [2, 0], [2, 2], [0, 2]];
check_near("perim of a 2 x 2 square", perim(SQ), 8);
check_near("area2d of a 2 x 2 square", area2d(SQ), 4);
check_near("area2d ignores the orientation", area2d([for (i = [3:-1:0]) SQ[i]]), 4);
check_near("area2d of a triangle", area2d([[0, 0], [4, 0], [0, 3]]), 6);
check_near("bbox", bbox([[1, -2, 3], [-1, 5, 0], [0, 0, 9]]), [[-1, -2, 0], [1, 5, 9]]);

// --- ok / json
check("ok", ok(true) == "OK" && ok(false) == "DOES NOT FIT" && ok(false, "x") == "x", [ok(true), ok(false)]);
check("json_obj quotes strings, not numbers", json_obj([["a", 1], ["b", "x"]]) == "{\"a\": 1, \"b\": \"x\"}",
      json_obj([["a", 1], ["b", "x"]]), "{\"a\": 1, \"b\": \"x\"}");
check("json_obj raw value (third element true)", json_obj([["v", "[1, 2]", true]]) == "{\"v\": [1, 2]}",
      json_obj([["v", "[1, 2]", true]]));
check("json_obj of nothing", json_obj([]) == "{}", json_obj([]));

// --- ring_lerp: interpolated rings between stations
R = [[[0, 0], [1, 0]], [[0, 2], [1, 2]], [[0, 4], [1, 6]]];
check_near("ring_lerp at a station", ring_lerp([0, 1, 2], R, 1), R[1]);
check_near("ring_lerp between stations", ring_lerp([0, 1, 2], R, 1.5), [[0, 3], [1, 4]]);

// --- gauss: linear solver (no pivoting: diagonally dominant systems)
GM = [[4, 1, 0, 0], [1, 5, 2, 0], [0, 2, 6, 1], [0, 0, 1, 3]];
gx = gauss(GM, [1, 2, 3, 4]);
check_near("gauss solves M x = r", GM*gx, [1, 2, 3, 4], 1e-12);
check_near("gauss of the identity returns r", gauss([[1, 0], [0, 1]], [3, -2]), [3, -2], 1e-15);
check_near("gauss of a 1 x 1 system", gauss([[2]], [5]), [2.5], 1e-15);

// --- thin-airfoil flap (Glauert)
check_near("flap_theta ends: hinge at the LE 0 deg, at the TE 180 deg", [flap_theta(0), flap_theta(0.5), flap_theta(1)], [0, 90, 180], 1e-9);
check_near("flap_tau: a full-chord flap is an incidence change, no flap does nothing", [flap_tau(0), flap_tau(1)], [1, 0], 1e-12);
check_near("flap_dcm: no moment change at both ends", [flap_dcm(0), flap_dcm(1)], [0, 0], 1e-12);
check_near("flap_tau of a 25 % flap (closed form 0.6090)", flap_tau(0.75), 1 - (2*PI/3 - sin(120))/PI, 1e-12);
check("flap_tau rises with the flap chord", flap_tau(0.9) < flap_tau(0.8) && flap_tau(0.8) < flap_tau(0.7),
      [flap_tau(0.9), flap_tau(0.8), flap_tau(0.7)]);
check("flap_dcm: TE down is nose down", flap_dcm(0.75) < 0, flap_dcm(0.75), "< 0");
