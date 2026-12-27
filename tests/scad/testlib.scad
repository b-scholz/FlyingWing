// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Unit-test helpers for the OpenSCAD library (tests/scad/test_*.scad, run by tests/test_scad.py)
// =====================================================================
//  Every check echoes one line "TEST PASS <name>" or "TEST FAIL <name>: got <value>, want <value>" (echo, not
//  assert: a failed assert stops the file, a FAIL line lets every other check still report).
//    include <testlib.scad>
//    check_near("lerp midpoint", lerp(0, 10, 0.5), 5);
//    check("qsort sorts", qsort([3, 1, 2]) == [1, 2, 3], qsort([3, 1, 2]), [1, 2, 3]);
// =====================================================================

// a ~ b (numbers, or lists of the same shape), absolute tolerance tol
function t_near(a, b, tol = 1e-9) =
  is_list(a) ? is_list(b) && len(a) == len(b) && len([for (i = [0:1:len(a) - 1]) if (!t_near(a[i], b[i], tol)) 1]) == 0
             : is_num(a) && is_num(b) && abs(a - b) <= tol;

module check(name, ok, got = undef, want = undef)
  echo(str("TEST ", ok ? "PASS " : "FAIL ", name, ok ? "" : str(": got ", got, ", want ", want)));

module check_near(name, got, want, tol = 1e-9)
  check(name, t_near(got, want, tol), got, str(want, " +- ", tol));

// relative tolerance (|got - want| <= rel |want|)
module check_rel(name, got, want, rel = 1e-6)
  check(name, is_num(got) && abs(got - want) <= rel*abs(want), got, str(want, " +- ", 100*rel, " %"));
