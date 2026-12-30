// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// servo_cradle (lib/fservo_mount.scad): room for the servo with its mounting tabs, wall round the screws, the wedge that holds both
include <../../designs/wing1000_fin_winglet_rod3.scad>
part = "none";
include <testlib.scad>

check("the bay is as long as the tabs", FS_L >= fservo_tabs[0], FS_L);
check("the posts carry the tabs' screws", ST_POST >= fservo_tab_screw[0] + 2 && ST_PWALL >= 1 && ST_PLEN >= fservo_tab_screw[1], [ST_POST, ST_PWALL, ST_PLEN]);
check("the ear in the cavity", st_ear_fit() >= 0, st_ear_fit());
check("its screw under the hatch slot", st_reach() >= 0, st_reach());
check("clear of the joiner", st_joiner_gap() >= 0.5, st_joiner_gap());
check("a wedge between the cradles, no ears", ST_WG, ST_WG);
check("the wedge goes in through the hatch slot", st_wedge_slot() >= 0, st_wedge_slot());
check("the wedge bears on the blocks", ST_WZ - fs2a([ST_WX[1], ST_PY[0], ST_PZ[0]])[2] >= 4 && ST_WA[1] - ST_WA[0] >= 8, [ST_WZ, ST_WA]);
check("the second servo passes the first", FS_ROOM >= 1 && FS_SCR >= -0.35, [FS_ROOM, FS_SCR]);
check("the screw does not reach the skin", ST_L - ST_T <= ST_SD + 0.2 + 1e-6 && body_wall - ST_SD >= 2*body_lw, [ST_L, ST_SD]);
check("the alignment rods clear of the bay", !ar_on(1) || AR_XJ[1] - AR_L[1][0] - fs2a([FS_X1, 0, 0])[0] >= 6, AR_L[1]);
