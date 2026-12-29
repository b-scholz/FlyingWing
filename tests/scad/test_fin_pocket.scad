// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// The fin's pocket (lib/tailcone.scad) in a deep fuselage: a 1 m wing with a payload bay, as the web wizard makes it. The skin falls
// away steeply over the fin's root there: a floor 12 mm below the skin at its deepest place came within 1 mm of the skin (with
// fuselage servos: out of it, no groove at all over the rear half).
include <../../designs/wing1000_fin_motor.scad>
wing_sections = 2;

body_sections = [for (q = [
  [0,  naca5("24112"), 330, -160],     
  [14, naca5("24112"), 285, -120],     
  [27, naca5("24111"), 190, -64]]) let(d = lookup(q[0], [[0, 17], [38, 15], [66, 5]])) concat([q[0], [for (r = q[1]) [r[0], r[1], min(r[2], -d*(r[0] <= 6 ? 0 : r[0] < 30 ? pow(sin(90*(r[0] - 6)/24), 2) : r[0] <= 82 ? 1 : r[0] < 100 ? pow(cos(90*(r[0] - 82)/18), 2) : 0))]]], [for (i = [2:len(q) - 1]) q[i]])];
hatch_x       = [-140, -8.8];
hatch_split   = -74.4;
drop_bay      = true;
drop_x        = [-2.8, 109.5];
drop_w        = 34.3;
payload       = [52.9, 61.2];
payload_size  = [95.1, 30.6, 25.5, 13.9];
part = "none";
include <testlib.scad>

fin_xs = [for (k = [0:60]) lerp(FIN_XF, FIN_XR, k/60)];
check("the pocket is fin_groove_min deep along its floor", min([for (X = fin_xs) fin_top(X) - fg_z(X)]) >= fin_groove_min - 0.3, FG_D, fin_groove_min);
check("the floor covers most of the root behind the joiner", FIN_XTE - FIN_XE > 0.6*fin_chord[0] && FIN_XR - FIN_XF > 0.3*fin_chord[0], [FIN_XE, FIN_XF, FIN_XR, FIN_XTE]);
check("it clears the joiner", FIN_XE > JOINER_X1 || min([for (X = [FIN_XE:1:JOINER_X1]) fg_s(X)]) > JOINER_T, [FIN_XE, JOINER_X1]);
check("it clears the payload", min([for (X = [FIN_XE:1:PL_X[1]]) fg_s(X) - PL_ZC - pl_r(X)]) >= 0.5, FG_A);
check("it stays above the cavity's floor", min([for (X = fin_xs) fg_s(X) - fin_cav(X)[0]]) >= 0.5, FG_A);
// (the same deep pod: the joiner's halves would be too tall for the hatch with feet down to its floor)
check("the joiner still goes in through the hatch", min(JB_FIT) >= 0 && min(JN_FIT) >= 0, [JB_FIT, JN_FIT], ">= 0");
// the tail cone beside a deep pod: its two skins do not cross at the side edges, the cavity stays inside the wall
cn_xs = [for (k = [1:19]) lerp(tail_x, CONE_X1, k/20)];
check("cone: the upper skin stays above the lower one", min([for (X = cn_xs) let(r = cone_ring(X)) min([for (k = [0:CN_M]) r[k][1] - r[2*CN_M + 1 - k][1]])]) >= 0.7);
check("cone: a wall of cone_wall below the cavity", min([for (X = cn_xs) let(r = cone_ring(X), q = cone_cav(X), lo = [for (k = [CN_M + 1:2*CN_M + 1]) r[k]])
      min([for (k = [CN_M + 1:2*CN_M + 1]) q[k][1] - lookup(q[k][0], lo)])]) >= 0.95*cone_wall);
check("two lines of wall behind the drop door's magnets", body_wall - DR_F - HM_D >= 0.7, [body_wall, DR_F, HM_D]);
