// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// servo_cradle (lib/fservo_mount.scad): room for the servo with its mounting tabs, wall round the screws, its foot with two screws under the hatch, the seat in the wall
include <../../designs/wing1000_fin_winglet_rod3.scad>
part = "none";
include <testlib.scad>

check("the bay is as long as the tabs", FS_L >= fservo_tabs[0], FS_L);
check("the posts carry the tabs' screws", ST_POST >= fservo_tab_screw[0] + 2 && ST_PWALL >= 1 && ST_PLEN >= fservo_tab_screw[1], [ST_POST, ST_PWALL, ST_PLEN]);
check("the foot's plate in the cavity", st_ear_fit() >= 0, st_ear_fit());
check("two screws per side, apart along X", len(ST_PTS) == 2 && abs(ST_PTS[1][0] - ST_PTS[0][0]) >= 8, ST_PTS);
// (local: the slab that carries the plate starts 1 mm further out; the aft end is flat, 2.8 mm behind the aft screw)
check("the foot's plate goes round both screws", min([for (q = ST_PL) min(q[0] - ST_FX0, q[1] - ST_FY0)]) >= ST_ER - 1e-6 && ST_FA - ST_PL[1][0] >= 2.79, [ST_PL, ST_FX0, ST_FY0]);
check("both straight below the hatch slot", st_reach() >= 0 && min([for (p = ST_PTS) ht_wi(p[0]) - p[1]]) >= 2.2, [st_reach(), ST_PTS]);
check("the foot goes in below the ceiling", st_lift() >= 0.5, st_lift());
check("the key's ground leaves a wall of the block", ST_BLK - ST_GD >= 1.5 && ST_GD - 0.15 >= 2, [ST_BLK, ST_GD]);
check("the wall reaches the case top's lip all along", min([for (u = [0:0.1:1]) let(p = fs2a([FS_CX + (u - 0.5)*FSV_SIZE[0], -FS_LIP, 0])) p[1] - fs_cav_a(p[0])]) >= -0.01, FS_SX);
check("the lip clear of the tabs and their screws' heads", FS_TB[2] - FS_LIP >= 2, FS_TB[2] - FS_LIP);
check("clear of the joiner", st_joiner_gap() >= 0.5, st_joiner_gap());
check("a recess with a closed side", ST_PZ[1] - ST_PZ[0] - FS_T - servo_clear >= 1.0, ST_PZ);
check("the second servo passes the first", FS_ROOM >= 1 && FS_SCR >= -0.35, [FS_ROOM, FS_SCR]);
check("the screw does not reach the skin", ST_L - ST_T <= ST_SD + 0.2 + 1e-6 && body_wall - ST_SD >= 2*body_lw, [ST_L, ST_SD]);
check("the alignment rods clear of the bay", !ar_on(1) || AR_XJ[1] - AR_L[1][0] - fs2a([FS_X1, 0, 0])[0] >= 6, AR_L[1]);
