// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// servo_cradle (lib/fservo_mount.scad): room for the servo with its mounting tabs, wall round the screws, a flange with one screw under the hatch
include <../../designs/wing1000_fin_winglet_rod3.scad>
part = "none";
include <testlib.scad>

check("the bay is as long as the tabs", FS_L >= fservo_tabs[0], FS_L);
check("the posts carry the tabs' screws", ST_POST >= fservo_tab_screw[0] + 2 && ST_PWALL >= 1 && ST_PLEN >= fservo_tab_screw[1], [ST_POST, ST_PWALL, ST_PLEN]);
check("the ear in the cavity", st_ear_fit() >= 0, st_ear_fit());
check("its screw under the hatch slot", st_reach() >= 0, st_reach());
check("clear of the joiner", st_joiner_gap() >= 0.5, st_joiner_gap());
check("a flange, driver leaning little enough", ST_FL && ST_TILT <= 36, [ST_FL, ST_TILT]);
check("a recess with a closed side", ST_PZ[1] - ST_PZ[0] - FS_T - servo_clear >= 1.0, ST_PZ);
check("the second servo passes the first", FS_ROOM >= 1 && FS_SCR >= -0.35, [FS_ROOM, FS_SCR]);
check("the screw does not reach the skin", ST_L - ST_T <= ST_SD + 0.2 + 1e-6 && body_wall - ST_SD >= 2*body_lw, [ST_L, ST_SD]);
check("the alignment rods clear of the bay", !ar_on(1) || AR_XJ[1] - AR_L[1][0] - fs2a([FS_X1, 0, 0])[0] >= 6, AR_L[1]);
