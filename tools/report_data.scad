// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  The numbers of the design report, from the lifting line (lib/estimate.scad)
// =====================================================================
//  Appended to a design: by tools/plot_analysis.py (make report) and by the browser designer (web/src/report_data.js),
//  so both reports show the same data. RD = [wing outline, body outline, tail cone, spanwise solution, polar,
//  mass items [g, X], scalars [name, value]]; read as str(RD).
// =====================================================================
NW = 120;
CLS = [for (c = [0.08:0.02:1.001]) c];
WING = [for (i = [0:NW]) let(u = i/NW, s = S*(0.5*u + 0.5*sin(90*u))) [bw + s, xle(s), xte(s), hinge_x_mm(s), on_el(bw + s) ? 1 : 0]];
BODY = [for (j = [0:16]) let(y = j*bw/16) [y, b_xle(y), b_xle(y) + b_c(y)]];
CONE = [for (k = [0:16]) let(X = tail_x + cone_len*k/16) [X, max([for (p = cone_ring(X)) abs(p[0])])]];
SPAN = [for (q = LL_G) let(re = V_CRUISE*q[2]/1000/NU_AIR)
         [q[0], q[2], ll_tw(q[0]), ll_a0(q[0]), q[4], ll_cl(q, cl_design), sec_clmax(max(0, q[0] - bw), re), re,
          let(t = ll_trim(cl_design, CG_BUILT)) q[7] + t[0]*q[6] + t[1]*q[8]]];
POLAR = [for (c = CLS) let(t = ll_trim(c, CG_BUILT), tt = ll_trim(c, CG_TGT))
          [c, v_at(c), cdi_at(c), cdp_at(c), CD_BASE, ld_at(c), ld_trim(c, CG_BUILT), ld_trim(c, CG_TGT),
           t[1]*180/PI, tt[1]*180/PI, cl_margin(c)]];
function MAC_X() = let(ws = [for (s = AERO_S) [chord(s), xle(s), AERO_DS]], bs = [for (z = B_YS) [b_c(z), b_xle(z), B_DY]])
  (sumv([for (q = ws) q[0]*q[0]*q[1]*q[2]]) + sumv([for (q = bs) q[0]*q[0]*q[1]*q[2]]))
  / (sumv([for (q = ws) q[0]*q[0]*q[2]]) + sumv([for (q = bs) q[0]*q[0]*q[2]]));
RD = [WING, BODY, CONE, SPAN, POLAR, [for (i = ITEMS) [i[0], i[1]]], [
  ["span", span], ["bw", bw], ["S", S], ["AREA", AREA], ["AR", AR], ["MAC", MAC], ["NP", NP], ["CG", CG],
  ["CG_TGT", CG_TGT], ["CG_BUILT", CG_BUILT], ["X_BATT", X_BATT_BUILT], ["BAY0", BAY[0]], ["BAY1", BAY[1]],
  ["m_batt", battery_mass], ["batt_l", battery_size[0]], ["batt_w", battery_size[1]], ["AUW", AUW], ["cl_design", cl_design], ["V", V_CRUISE], ["E", LL_E],
  ["target_sm", target_sm], ["SM_BUILT", SM_BUILT], ["LD_BUILT", LD_BUILT], ["LD_TGT", LD_TGT], ["CL_STALL", CL_STALL],
  ["ETA_STALL", ETA_STALL], ["tail_x", tail_x], ["CONE_X1", CONE_X1], ["FIN_XLE", fin ? FIN_XLE : 0],
  ["FIN_XTE", fin ? FIN_XTE : 0], ["CD_FIN", CD_FIN], ["CD_CONE", CD_CONE], ["CD_BASE0", CD_BASE - CD_FIN - CD_CONE],
  ["sweep", sweep], ["washout", twist(S) - twist(0)], ["MAC_X", MAC_X()], ["CLB_SW", ST_CLB_SW], ["CLB_DH", ST_CLB_DH],
  ["CLB_F", ST_CLB_F], ["CNB_W", ST_CNB_W], ["CNB_B", ST_CNB_B], ["CNB_F", ST_CNB_F], ["CLP", ST_CLP], ["CLR", ST_CLR],
  ["CNR", ST_CNR], ["CNP", ST_CNP], ["CLDA", ST_CLDA], ["CNDA", ST_CNDA], ["CN_ROLL", ST_CN_ROLL],
  ["SPIRAL", ST_SPIRAL], ["CMQ", ST_CMQ], ["CLA", LL_CLA], ["X_NOSE", X_NOSE], ["motor_mass", motor_mass],
  ["motor_kv", motor_kv], ["prop_pitch", prop_pitch], ["battery_cells", battery_cells],
  ["static_thrust", static_thrust], ["prop_d", prop_d], ["V_STALL", v_at(CL_STALL)], ["M_EMPTY", M_EMPTY],
  ["cd_rough", cd_rough], ["elevon_throw", elevon_throw], ["dihedral", dihedral], ["CL_LDBEST", LD_BEST[0]],
  ["LD_BEST", LD_BEST[1]], ["SM_ZERO", SM_PCT], ["X_BATT_TGT", X_BATT_TGT], ["bed_x", bed[0]], ["bed_y", bed[1]],
  ["bed_z", bed[2]], ["fs", FS ? 1 : 0], ["el_two", EL_TWO ? 1 : 0], ["hs_n", HS_N], ["motor", motor ? 1 : 0],
  ["np_shift", np_shift], ["flaperon", flaperon ? 1 : 0], ["mid_count", mid_count],
  ["n_sec", NWS], ["drop_bay", drop_bay ? 1 : 0], ["cam_mount", cam_mount ? 1 : 0]]];
