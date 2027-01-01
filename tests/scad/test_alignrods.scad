// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// The alignment pins' holes across the fuselage joints (lib/alignrods.scad): deep holes for a thick pin stop ahead of the spar tubes and
// where the wall still prints
include <testlib.scad>
include <../../designs/wing1000_fin_motor.scad>
part = "none";
align_rod = [2, 30];
align_clear = 0.3;
check("the hole is the pin and its clearance", abs(2*AR_R - 2.3) < 1e-9, AR_R);
check("holes at every joint", ar_on(0) && ar_on(1) && !AR_THIN, AR_L);
check("no deeper than asked for, at the tail cone 20 mm", max(AR_L[0]) <= 30 && max(AR_L[1]) <= 20, AR_L);
AR_GAP = [for (j = AR_J, X = [AR_XJ[j] - AR_L[j][0] : 0.5 : AR_XJ[j] + AR_L[j][1]]) ar_ch_gap(X, ar_y(j), ar_z(j)) - AR_R];
check("clear of the spar tubes", min(AR_GAP) >= 1.2, min(AR_GAP));
check("the spar tube is what stops it", AR_L[0][1] < 30, AR_L[0]);
