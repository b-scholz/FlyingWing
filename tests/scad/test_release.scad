// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// The payload release (lib/release.scad) of the search-and-rescue wing: the wire leaves the door's latch before the strap's ring, is held in
// its lugs in every position, and nothing touches the bottle, the joiner or the cavity.
include <../../designs/wing2200_winglet_motor_sar.scad>
part = "none";
include <testlib.scad>

check("release on", RL_ON && RL_OK, RL_FIT);
check("locked: through ring, aft lug and latch", RL_TIP > RL_XP + RL_PT, RL_TIP);
check("loading: out of the latch, still through the ring", RL_TIPL < RL_XP && RL_TIPL > RL_X + RL_SL/2, RL_TIPL);
check("released: out of the ring's slot, still in the forward lug", RL_TIP1 < RL_X - RL_SL/2 && RL_TIP1 > RL_X - RL_SL/2 - RL_LA, RL_TIP1);
check("the door unlocks before the strap", RL_TIP - RL_XP < RL_TIP - RL_X, [RL_TIP - RL_XP, RL_TIP - RL_X]);
// the horn's arc: the wire's end stays within 2.5 mm of its line, the horn above the servo's ledges and under the plate
arc = [for (k = [0:10]) RL_YS + release_arm[0]*cos(lerp(-release_arm[1], release_arm[1], k/10)) - RL_YW];
check("the horn's arc on the wire's line", max([for (a = arc) abs(a)]) <= 2.5, arc);
check("the wire above the servo's ledges", RL_ZW - release_wire/2 - RL_LT >= 1, RL_LT);
check("the horn under the plate", RL_ZP - (RL_ZS + release_servo[4] + 1.6) >= 1, RL_ZP);
// the latch beside the bottle, inside the slot, behind the strap (12 mm wide)
check("the latch passes the slot", dr_wi(RL_XP) - RL_YO >= 0.5 && dr_wi(RL_XP + 14) - RL_YO >= 0.5, RL_YO);
check("the latch clears the bottle and the strap", RL_YI - PL_D/2 >= 0.4 && RL_XP + 2 - (RL_X + 6) >= 1, [RL_YI, RL_XP]);
check("the bottle clears the servo", rl_servo_gap(RL_XC) >= 1.5, rl_servo_gap(RL_XC));
check("the mount's screws stay in joiner_base, clear of the joiner's own", min([for (q = RL_SP, j = JS_P) norm([q[0] - j[0], q[1] - j[1]])]) >= 4 && RL_SX[1] <= JB_X[1] - 3, RL_SP);
check("it is in the mass estimate", RL_EST[0] > 20 && RL_EST[0] < 60, RL_EST);
