// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Design report (echo)
// =====================================================================

// The design report (echo), in sections; tools/make_report.py and the checks read it.
// (wing servo: mm of material between the bay's opening and the main spar's tube, the hinge face [99: none there]; the least of the
// servo's and arm's clearances over the 0.2 mm they need; height to spare over the tray; the cover's screw posts'; and between the opening and
// the rear spar's tube [99: none there] - the wizard places the servo by them)
SV_ROOM = !WS ? undef : let(c = servo_cell(), hd = bay_hd())
  [main_spar_end > c[1] - hd ? c[0] - hd - spar_axis_pt(0, c[1])[0] - tube_r(main_spar_d) : 99,
   c[1] > HS2 ? face_x(c[1]) - (c[0] + hd) : 99,
   min(sv_box_fit(), sv_arm_fit()) - 0.2, servo_diag ? SV_HMIN - SV_TRAY - servo_tray_t - 0.3 : 1, servo_diag ? sv_scr_fit() - 0.5 : 1,
   sv_rear_room(rear_spar_end)];
function sv_rear_room(end) = let(c = servo_cell(), hd = bay_hd())
  min([99, for (k = [-8:8]) let(s = c[1] + hd*k/8) if (s < end) spar_axis_pt(1, s)[0] - tube_r(rear_spar_d) - (c[0] + hd*(1 - abs(k)/8))]);
SV_BAY_S = !WS ? undef : servo_cell()[1] - bay_hd();         // the pocket's inboard end (a rear rod that ends before it)
REAR_HI = !WS || sv_rear_room(1e4) >= line_width + 0.1 ? 1e4 : SV_BAY_S - 3;   // how far the rear rod may reach (the optimiser)
module report() {
  report_performance();
  report_body();
  report_spars();
  report_servos();
  report_controls();
  report_joints();
  report_print();
  report_fuselage();
  report_tail();
  report_bom();
}
// performance, stability, masses, battery
module report_performance() {
  echo(str("=== PRANDTL ELLIPTIC FLYING WING REPORT ==="));
  echo(str("span ", span, " mm, wing area ", AREA/1e4, " dm2, AR ", AR, ", MAC ", MAC, " mm"));
  if (len(chord_stations) + len(sweep_stations) + len(twist_stations) > 0)
    echo(str("planform stations (u = s/S): chord x ", chord_stations, ", c/4 moved aft (mm) ", sweep_stations, ", twist added (deg) ",
             twist_stations, "; effective c/4 sweep ", SWEEP_EFF, " deg; planform slopes LE / TE max ", PF_SLOPE, " (print overhang <= 1) -> ",
             ok(PF_SLOPE[0] <= 1 && PF_SLOPE[1] <= 1, "TOO STEEP"), "; spar clearance along the span main / rear ", SPAR_CLR, " mm -> ",
             ok(min(SPAR_CLR) >= 0, "TOO THIN")));
  echo(str(LS_ON ? str("load design (load_shape ", load_shape, ": twist from the lifting line), tip twist ", twist(S))
                 : str("Prandtl bell washout ", washout), " deg (aerodynamic incl. airfoil alpha0: ", WASHOUT_AERO, "), sweep (c/4) ", sweep,
           " deg, est. L/D ", LD_EST, " at CL=", cl_design, " (", V_CRUISE, " m/s); best L/D ", LD_BEST[1], " at CL=", LD_BEST[0]));
  echo(str("airfoils root / tip: t/c ", polar_root[0], " / ", polar_tip[0], " %, alpha0 ", polar_root[2], " / ", polar_tip[2],
           " deg, cm_ac used ", cm_ac_root, " / ", cm_ac_tip, " (polar ", polar_root[1], " / ", polar_tip[1], "); at CL=", cl_design,
           ": CDp ", CDP_EST, ", CDi ", CDI_EST, ", base ", CD_BASE, ", Re_MAC ", RE_MAC, ", highest strip cl/cl_max ", cl_margin(cl_design)));
  echo(str("NP X=", NP, " mm, trimmed CG X=", CG, " mm (static margin ", SM_PCT, " % MAC) from the lifting line; imposed-bell reference: NP X=", NP_BELL, ", CG X=", CG_BELL));
  echo(str("stability (pitch): CL_alpha ", CLA, " /rad, Cm_alpha ", CMA, " /rad; zero-trim static margin ", SM_PCT,
           " % with cm_ac ", CM_AC, " (polar cm_ac ", CM_AC_POLAR, " -> ", SM_POLAR, " %); as built (battery at X=", X_BATT_BUILT,
           " in the bay): CG X=", CG_BUILT, ", static margin ", SM_BUILT, " %",
           np_shift != 0 ? str(" on the design neutral point X=", NP_EFF, " (lifting line + np_shift ", np_shift, " mm; on the lifting line's own ", SM_BUILT_LL, " %)") : "",
           " -> ",
           FREE && SM_BUILT < 4.9 ? "TOO LITTLE MARGIN for free flight" : SM_BUILT < 2 ? "UNSTABLE / too little margin" : SM_BUILT > 20 ? "very stable (elevon up-trim, drag)" : "OK"));
  if (FREE) {
    echo(str("free flight: no control surfaces, the wing trims itself: at CL=", cl_design, " (", V_CRUISE, " m/s) with the CG at X=", CG_TGT, ", static margin ", SM_TGT,
             " % (set by the washout; target_sm ", target_sm, " % needs washout ", FF_WASHOUT, " deg", LS_ON ? " - with load_shape: change that" : "", ") -> ",
             ok(SM_TGT >= 5 && SM_TGT <= 20, SM_TGT < 5 ? "TOO LITTLE MARGIN (more washout)" : "TOO MUCH MARGIN (FAIL: less washout)")));
    echo(str("free flight balance: ", motor ? "battery" : "trim ballast", " at X=", X_BATT_BUILT, " (needs X=", X_BATT, "; bay ", BAY[0], " .. ", BAY[1], "): CG X=", CG_BUILT,
             ", it then flies at CL=", CL_BUILT, CL_BUILT > 0.05 ? str(" (", v_at(CL_BUILT), " m/s), L/D ", LD_BUILT) : "", " -> ",
             ok(CL_BUILT >= 0.75*cl_design && CL_BUILT <= min(1.3*cl_design, 0.9*CL_STALL), X_BATT < BAY[0] ? "TOO TAIL-HEAVY to fly by itself (longer nose, more weight in it or less washout)" : "TOO NOSE-HEAVY to fly by itself (lighter ballast, or further aft)")));
  }
  else {
  echo(str("stability at target_sm ", target_sm, " %: CG X=", CG_TGT, ", battery at X=", X_BATT_TGT,
           (X_BATT_TGT >= BAY[0] && X_BATT_TGT <= BAY[1]) ? " (in the bay)"
             : let(d = X_BATT_TGT < BAY[0] ? BAY[0] - X_BATT_TGT : X_BATT_TGT - BAY[1], where = X_BATT_TGT < BAY[0] ? "ahead of" : "behind")
               abs(SM_BUILT - target_sm) < 1 ? str(" (", d, " mm ", where, " the bay; at its end the margin is ", SM_BUILT, " %: within 1 % of the target)")
                                             : str(" (OUTSIDE the bay by ", d, " mm: as built the margin is ", SM_BUILT, " %)"),
           ", elevon trim ", DE_TRIM, " deg (", DE_TRIM < 0 ? "TE up" : "TE down", "), trimmed L/D ", LD_TGT, " (elevon dCm/d(delta) ", cm_de(CG_TGT),
           " /deg, dCL/d(delta) ", CL_DE, " /deg)"));
  echo(str("trimmed as built (battery in its bay, CG X=", CG_BUILT, "): elevon ", DE_BUILT, " deg, L/D ", LD_BUILT, " at CL=", cl_design,
           ", best ", LD_BUILT_BEST[1], " at CL=", LD_BUILT_BEST[0], " (trim check at the zero-trim CG: ", DE_ZERO, " deg)"));
  }
  echo(str("lifting line (actual twist, chord, alpha0): CL_alpha ", LL_CLA, " /rad, span efficiency e ", LL_E,
           " (bell ideal 2/3 .. 0.75), root incidence ", LL_ALPHA*180/PI, " deg at CL=", cl_design, ", NP X=", LL_NP, ", zero-trim CG X=", LL_CG,
           " -> static margin ", LL_SM, " %, max cl at eta=", LL_CLMAX_ETA));
  echo(str("spanwise load at CL=", cl_design, " (lifting line, Gamma ~ sin(theta) + A3/A1 sin(3 theta) + ...): A3/A1 ", LL_A[1]/LL_A[0],
           ", A5/A1 ", LL_A[2]/LL_A[0], ", A7/A1 ", LL_A[3]/LL_A[0], " (elliptic 0, Prandtl bell -1/3)",
           LS_ON ? str("; target load_shape ", load_shape) : ""));
  echo(str("pitch: Cm_alpha ", ST_CMA, " /rad, Cm_q ", ST_CMQ, " (", ST_CMA < 0 ? "statically stable" : "UNSTABLE", ")"));
  echo(str("roll: Cl_beta ", ST_CLB, " /rad (sweep ", ST_CLB_SW, ", dihedral ", dihedral, " deg: ", ST_CLB_DH, ") -> ",
           ST_CLB < -0.03 ? "stable" : ST_CLB < 0 ? "weakly stable" : "UNSTABLE", "; Cl_p ", ST_CLP, ", Cl_r ", ST_CLR,
           FREE ? "" : str(", elevon roll power Cl_da ", ST_CLDA, " /rad")));
  echo(str("yaw: Cn_beta ", ST_CNB, " /rad (wing ", ST_CNB_W, ", fuselage ", ST_CNB_B, winglet ? (fin ? ", fin + winglets " : v_tail ? ", V-tail + winglets " : ", winglets ") : v_tail ? ", V-tail " : ", fin ", ST_CNB_F, ") -> ",
           ST_CNB > 0.01 ? "stable" : ST_CNB > 0 ? (FIN_ON || winglet ? "weakly stable" : "weakly stable (no fin)") : "UNSTABLE", "; Cn_r ", ST_CNR, ", Cn_p ", ST_CNP,
           FREE ? "" : str(", elevon yaw Cn_da ", ST_CNDA, "; in a steady roll Cn ", ST_CN_ROLL, " per rad elevon -> ",
           ST_CN_ROLL > 0 ? "PROVERSE yaw" : "adverse yaw"), "; spiral ", ST_SPIRAL, ST_SPIRAL > 0 ? " stable" : " divergent (slow)"));
  echo(str("stall: highest strip cl/cl_max at CL=", cl_design, " is ", cl_margin(cl_design), "; first strip stalls at CL=", CL_STALL,
           " (", v_at(CL_STALL), " m/s) at eta=", ETA_STALL, ETA_STALL < 0.5 ? " (inboard first: benign)" : " (outboard first: tip stall risk)"));
  echo(str("wing structure (both sides) ", WING_M, " g; empty ", M_EMPTY,
           " g; AUW ", AUW, " g; loading ", AUW/(AREA/1e4), " g/dm2"));
  let(bx = [for (k = [0:6]) X_BATT_BUILT + battery_size[0]*(k/6 - 0.5)],
      hin = min([for (x = bx, y = [-battery_size[1]/2, 0, battery_size[1]/2]) cav_h(x, y)]),
      win = 2*min([for (x = bx) cav_a(x)]))
  echo(str("battery (chordwise in the cavity): bay ", BAY[0], " .. ", BAY[1], " (cavity front .. main joiner), as built at X=", X_BATT_BUILT,
           " (static margin ", SM_BUILT, " %", FREE ? ")" : str(", elevon trim ", DE_BUILT, " deg ", DE_BUILT < 0 ? "TE up" : "TE down", "); zero elevon trim would need X=", X_BATT,
           (X_BATT >= BAY[0] && X_BATT <= BAY[1]) ? " (in the bay)" : " (outside the bay: not required, the elevon trims)"),
           "; cavity height over the battery ", hin, " mm (battery ", battery_size[2], "), width ", win, " (", battery_size[1], ") -> ",
           ok(hin >= battery_size[2] && win >= battery_size[1] + 2, "TOO SMALL")));
}
// fuselage size, aerodynamics and tail cone
module report_body() {
  echo(str("fuselage: ", len(body_sections), " NACA sections + the wing root, X ", X_NOSE, " .. ", tail_x, " (base) + tail cone to ", CONE_X1, ", ",
           body_width, " mm wide; centre section ", b_c(0), " mm (cut at ", round(100*b_c(0)/(b_xtv(0) - b_xle(0))), " % of ",
           b_xtv(0) - b_xle(0), "), ", 100*b_tr(0), " % thick = ", b_tr(0)*(b_xtv(0) - b_xle(0)), " mm; area ", AREA_BODY/1e4,
           " dm2; shell + cavity line + ribs + floors + ledge ", body_est()[0], " g (rib webs ", round(BODY_EST[2]/100), " cm2)"));
  echo(str("fuselage aero (thin airfoil, cut sections, relative to the root polar): alpha0 centre ", b_a0(0), " deg (root ", polar_root[2],
           "), cm_ac centre ", b_cm(0), " (root ", cm_ac_root, "); base |Y| <= ", BASE_Y, " mm, ", b_up(tail_x, 0) - b_lo(tail_x, 0),
           " mm thick on the centre line, faired by the tail cone: CD cone skin ", CD_CONE, ", end ring ", BASE_A/100, " cm2", motor ? " around the motor" : " (the blunt tail tip's flat end)", " -> CD ", CD_BASE - CD_FIN - CD_CONE));
  echo(str("tail cone (body_end, vase, ribbed, cavity, keel, hat-shaped ledge ", ledge_len, " mm into body_tail, flat sides at |Y| ", LH_Y,
           " where the cavity is ", ledge_hat_h, " mm high; body_tail's cavity has matching flat sides at |Y| ", LH_Y + ledge_clear,
           " over the ledge (glue gap ", ledge_clear, " mm all round), widening back at 45 deg to |Y| ", cav_a(tail_x), "): X ", tail_x, " .. ", CONE_X1, " (", cone_len,
           " mm), from the base |Y| <= ", BASE_Y, " (C1 with the fuselage) to a ", cone_d, " mm circle on the thrust line",
           motor ? " (tangent to the motor can)" : str(", then closed by a parabolic tail tip (", TIP_L, " mm, tangent at the circle, half angle ",
                                                     atan(cone_d/TIP_L), " deg), blunted at X ", CONE_X2, " to a ", tail_tip_d,
                                                     " mm flat end (the print base) by a ", tail_tip_round, " mm arc from X ", TT_XP, ", 45 deg at the base edge; the cavity runs on to it as a ",
                                                     tail_vent_d, " mm vent (narrowing at 42 deg: its wall starts on the bed)"), "; wall ",
           body_wall, " -> ", cone_wall, " mm; steepest side ", max([for (k = [0:20]) let(X0 = tail_x + cone_len*k/21, X1 = tail_x + cone_len*(k + 1)/21,
             a = cone_ring(X0), b = cone_ring(X1)) max([for (i = [0:len(a) - 1]) norm(a[i] - b[i])])/(X1 - X0)]),
           " mm/mm (<= 1: prints on its round end without overhangs", motor ? "" : "; the tip <= 1 by construction", "); ", CONE_EST[0], " g; print height ", CONE_X2 - tail_x + ledge_len,
           (CONE_X2 - tail_x + ledge_len <= bed[2]) ? " ok" : " TOO TALL"));
}
// spars
module report_spars() {
  if (spar_style == "sparhole")
    for (i = [0, 1]) let(rng = sparholes[i], d = [main_spar_d, rear_spar_d][i], se = spar_end_s(i))
      for (s = [0, se]) echo(str(["main", "rear"][i], " sparhole at s=", s, ": interval ",
           (rng[1] - rng[0])*chord(s)/100, " mm + caps -> rib-free width ",
           (rng[1] - rng[0])*chord(s)/100 + thick(rng[0], s)/2 + thick(rng[1], s)/2 - 2*sparhole_distance,
           " mm, depth ", thick((rng[0] + rng[1])/2, s) - 2*sparhole_distance, " mm, rod ", d, " mm"));
  if (spar_style == "tube")
  for (sp = [[0, main_spar_d, "main"], [1, rear_spar_d, "rear"]])
    let(i = sp[0], se = spar_end_s(i), f_end = spar_chord_f(i, se),
        od = 2*(tube_r(sp[1]) + tube_slit_w/2 + line_width), t = thick(f_end, se))
    echo(str(sp[2], " spar: rod ", sp[1], " mm, bore ", sp[1] + spar_clearance, " mm, printed tube OD ", od,
             " mm; airfoil depth at rod end (s=", se, ") ", t, " mm -> ", ok(t >= od + 2*line_width + 0.5, "TOO THIN")));
  // the rear rod runs ahead of the hinge face (which starts at the root with full-span elevons and flaperons)
  if (spar_style == "tube") if (!FREE) let(s0 = HF_ROOT ? 0 : s2, g = [for (s = [s0:5:rear_spar_end + 2]) face_x(s) - spar_axis_pt(1, s)[0] - HS_RT])
    if (len(g)) echo(str("rear spar and hinge face: at least ", min(g), " mm between the rod's tube and the concave face -> ", ok(min(g) >= 1, "TOO CLOSE")));
  for (sp = [[0, "main"], [1, "rear"]]) let(p = spar_pt_ac(sp[0], 0), p2 = spar_pt_ac(sp[0], 100))
    echo(str(sp[1], " spar hole in the wing root face at X=", p[0], " Z=", p[2], ", sweep in plan ",
             atan((p2[0] - p[0])/100), " deg"));
}
// servos (fuselage and / or wing)
module report_servos() {
  if (FS) fs_report();
  rl_report();
  if (WS) {
  echo(str("servo bay: ", servo_bay, servo_bay == "cutout" ? " (cut the lower skin along the groove)" : " (pocket modelled, open at the bottom)",
           " - opening half-diagonal ", bay_hd(), " mm"));
  // the opening between the main spar's tube and the hinge face (at the cell's centre station, where its corners lie):
  // material left between the pocket and the tube's ring slit / the concave face (> one line, or the slit opens into it)
  let(c = servo_cell(), hd = bay_hd(), ms = SV_ROOM[0], mf = SV_ROOM[1], mr = SV_ROOM[5], sp = ms < 99)
    echo(str("servo bay opening: X ", c[0] - hd, " .. ", c[0] + hd, " at s ", c[1], "; material to the main spar's tube slit ",
             sp ? str(ms, " mm") : "(no tube there)", ", to the hinge face ", mf < 99 ? str(mf, " mm") : "-", ", to the rear spar's ",
             mr < 99 ? str(mr, " mm") : "-", " -> ", ok(min(ms, mf, mr) >= line_width + 0.1, "TOO CLOSE (move servo_chord_pos / raise servo_inset)")));
  if (servo_diag)
    echo(str("servo box (servo ", servo_size, ", shaft ", SV_YAW, " deg off the hinge -> pushrod meets the horn at ",
             90 - SV_YAW, " deg, ", cos(SV_YAW)*100, " % of the stroke): diamond sleeve + tray, servo shifted [",
             SV_BX, ", ", SV_BY, "] mm in the bay; servo clearance in the sleeve ", sv_box_fit(), " mm, arm swing ",
             sv_arm_fit(), " mm, cover screw posts ", sv_scr_fit(), " mm from servo/arm; tray top ", SV_TRAY + servo_tray_t,
             " mm under a min box height of ", SV_HMIN, " mm -> ",
             ok(min(sv_box_fit(), sv_arm_fit()) >= 0.2 && sv_scr_fit() >= 0.5 && SV_HMIN >= SV_TRAY + servo_tray_t + 0.3)));
  else
    echo(str("servo box (servo ", servo_size, ", shaft parallel to the hinge): clearance through the bay opening ",
             sv_box_fit(), " mm, arm swing ", sv_arm_fit(), " mm -> ", ok(min(sv_box_fit(), sv_arm_fit()) >= 0.2),
             "; box height ", sv_z(0, SV_BY, 1) - SV_TOP, " mm (servo ", SV_T, " + stops 3.3)"));
  if (servo_diag)
    echo(str("servo arm hole ", servo_arm[0], " mm, pushrod (arm -> middle horn hole) ", sv_pushrod(),
             servo_bulge > 0
               ? str(" mm; cover = streamlined servo fairing: the stack stands ", servo_bulge, " mm out of the bay, pod bottom ",
                     servo_bulge + plug_t, " mm below the skin, faired over ", servo_bulge_fair, " mm per mm fore / aft; CD +", CD_SERVO)
               : str(" mm; cover = flush plug in the opening, ", plug_t, "..", SV_ZI, " mm thick, box and servo recessed ", SV_ZI,
                     " mm, countersunk M2; arm fairing stands ", -SV_FZ + 1.2 - SV_ZI, " mm out of the skin (only protrusion)")));
  else
    echo(str("servo arm hole ", servo_arm[0], " mm, pushrod (arm -> middle horn hole) ", sv_pushrod(),
             " mm, cover thickness ", cover_t, "..", cover_t + max(0, SV_DEV), " mm, fairing depth ", -SV_FZ + 1.2, " mm"));
  if (horn_pad)
    echo(str("horn pad: elevon printed solid under the horn, s = ", HP_S0, " .. ", HP_S1, " (", HP_TAPER,
             " mm taper), ", len(HP_DS), " webs at ", HP_P, " mm pitch, ", HP_DS[0], " .. ", max(HP_DS), " mm behind the hinge axis"));
  }
}
// elevon, flaperon and hinges
module report_controls() if (!FREE) {
  let(ss = [for (k = [0:6]) lerp(EL_S0 + 2, EL_S1 - elevon_cap - 1, k/6)], c = [for (sg = [-1, 1], s = ss) el_face_clear(s, sg*elevon_throw)],
      rr = [for (s = ss) el_r(s)])
    echo(str("elevon: s = ", EL_S0, " .. ", EL_S1, " (", EL_S1 - EL_S0, " mm, ", !EL_TWO ? "one part" : str(elevon_root ? "from the root face to the tip" : "into the tip section", "; ", EL_N, " parts joined by ", EL_N > 2 ? "sleeves" : "a sleeve", " at s = ", EL_N > 2 ? EL_JS : EL_JS[0]),
             "; inboard end gap ", flap_end_gap, " mm, free outboard end at ", xte(EL_S1) - hinge_x_mm(EL_S1), " mm chord, ", S - EL_S1,
             " mm short of the tip, skin over the axis there ", hinge_skin(EL_S1), " mm); convex nose / concave hinge face about the axis, radius ",
             min(rr), " .. ", max(rr), " mm, radial gap ", hinge_gap, " mm; clearance to the hinge face at +-", elevon_throw, " deg: min ", min(c), " mm -> ",
             ok(min(c) >= 0.2, "TOUCHES")));
  echo(str("hinges: ", HS_N, " flat hinges in ", HS_W, " x ", HS_T, " mm slots at s = ", [for (i = [0:HS_N - 1]) hs_s(i)],
           "; slot depth flap side ", [for (i = [0:HS_N - 1]) hs_depth("wing", i)], " mm, elevon side ",
           [for (i = [0:HS_N - 1]) hs_depth("elevon", i)], " mm; hinge length across the axis ", [for (i = [0:HS_N - 1]) hs_len(i)],
           " mm; printed TPU, ", hinge_tpu[0], " mm leaf, ", hinge_tpu[1], " mm flex zone ", hinge_tpu[2], " mm wide, glue key holes ", [for (i = [0:HS_N - 1]) len(hs_holes(i))], " x ", HS_NZ, ", ", 2*hs_mass(), " g per aircraft"));
  // (a slot that comes out through a skin leaves the hinge one lip or none to be glued to: the layers print, the hinge does not hold)
  echo(str("hinge seats: lips beside the hinges in the elevon at least ", HS_SEAT[0], " mm, leaves at least ", min(HS_SEAT[1], HS_SEAT[2]), " mm deep -> ",
           ok(min(HS_SEAT - HS_NEED) >= 0, str("TOO THIN FOR THE HINGES (",
              HS_SEAT[2] < HS_NEED[2] ? "move the rear rod forward: rear_spar_end_pos" : "move hinge_pos forward or raise tip_thickness_scale", ")"))));
  if (flaperon) let(ss = [for (k = [0:6]) lerp(FP_S0 + 2, FP_S1 - elevon_cap - 1, k/6)], c = [for (sg = [-1, 1], s = ss) el_face_clear(s, sg*elevon_throw)])
    echo(str("flaperon: s = ", FP_S0, " .. ", FP_S1, " (", FP_S1 - FP_S0, " mm, ", FP_N, " parts joined by sleeves at s = ", [for (j = [1:FP_N - 1]) FP_J[j]],
             ") on the elevon's hinge axis, ", flap_end_gap, " mm gap to the elevon at s = ", s2, "; chord aft of the axis ", xte(FP_S0) - hinge_x_mm(FP_S0), " .. ",
             xte(FP_S1) - hinge_x_mm(FP_S1), " mm (", round(100*(xte(FP_S0) - hinge_x_mm(FP_S0))/chord(FP_S0)), " .. ", round(100*(xte(FP_S1) - hinge_x_mm(FP_S1))/chord(FP_S1)),
             " % chord), ", FP_AREA/1e4, " dm2 both (elevons ", EL_AREA/1e4, " dm2); as a camber flap CL ", CL_DF, " and Cm ", cm_df(CG_TGT),
             " per deg at the target CG, trimmed by ", -cm_df(CG_TGT)/cm_de(CG_TGT), " deg elevon per deg; driven by the fuselage servos, the elevons by the wing servos",
             "; clearance to the hinge face at +-", elevon_throw, " deg: min ", min(c), " mm -> ", ok(min(c) >= 0.2, "TOUCHES")));
  if (len(HS_JS)) let(bad = [for (i = [0:HS_N - 1]) if (hs_on_joint(i)) hs_s(i)])
    echo(str("hinge slot zones and the part joints at s = ", HS_JS, " (sleeves ", SL_H, " mm): ", len(bad) ? str("hinges at s = ", bad, " ") : "", ok(len(bad) == 0, "OVERLAPS (move them outboard of the sleeve)")));
  let(near = [for (i = [0:HS_N - 1]) let(m = hs_bay(i)) if (m < 99) [hs_s(i), m]], m = min([99, for (q = near) q[1]]))
    if (len(near)) echo(str("hinge slots beside the servo bay: s = ", [for (q = near) q[0]], ", ", m, " mm for the slot between the bay and the hinge face -> ", ok(m >= 3, "TOO CLOSE (move the hinge along the span)")));
  if (EL_TWO) for (sj = EL_JS) echo(str("elevon sleeve joint at s=", sj, ": C sleeve ", SL_W, " mm over the LE, open aft ", el_xt(sj) - hinge_x_mm(sj),
           " mm behind the hinge axis (elevon chord ", xte(sj) - hinge_x_mm(sj), " mm)"));
  if (EL_PIN) echo(str("elevon joint pin: ", elevon_pin[0], " mm steel on the hinge axis, s = ", EL_N > 2 ? EL_PIN_Z : str(EL_PIN_Z[0][0], " .. ", EL_PIN_Z[0][1]),
           " (", elevon_pin[1], " mm into each part, tube bore ", elevon_pin[0] + spar_clearance, " mm); hinge slots ",
           ok(EL_PIN_HINGE, "HIT BY THE PIN (FAIL)"), "; nose radius left around the tube ", EL_PIN_ROOM, " mm -> ", ok(EL_PIN_ROOM >= 0.4, "TOO THIN")));
}
// sleeve joints, lightening holes, TE, thrust line
module report_joints() {
  for (sj = WJ) let(kind = sl_kind(sj), xt = sl_xt(sj, kind),
      r = [for (q = foil_ring(sj)) let(p = to3d(q, sj)) if (p[0] < xt) [p[0], p[1]]],
      L = perim(r) - norm(r[0] - r[len(r) - 1]), c = chord(sj))
    echo(str("sleeve joint at s=", sj, ": C sleeve ", SL_W, " mm (2 lines), ", joint_len, " mm overlap + 45 deg flare, inset ", SL_D,
             " mm, open aft at ", round(100*(xt - xle(sj))/c), " % chord (", kind == "te" ? "TE" : "3 mm ahead of the hinge face",
             "), glue area ~", round(L*joint_len), " mm2"));
  echo(str("lightening holes per side: ", len(HOLES_ROOT) + len(HOLES_MID) + len(HOLES_FLAP) + len(HOLES_TIP), ", saving ",
           2*sumv([for (H = concat(HOLES_ROOT, HOLES_MID, HOLES_FLAP, HOLES_TIP)) hole_area(H)])*2*line_width*rho_wing/1000, " g (both sides)"));
  echo(str("wing rib grid: ", ribgrid, " mm diagonal cells, slits from both skins to the camber-line bridge (", bridge_h, " mm",
           rib_stagger > 0 ? str(", staggered +-", rib_stagger, " x half the thickness") : "", "); ",
           !nose_box ? "no nose box: the ribs run to the LE" :
           RIBS_NOSE ? str("through the nose box (", nose_box_pos, " % chord) to the LE, a bridge short of its aft wall and forward spoke")
                     : str("they stop at the nose box's aft wall (", nose_box_pos, " % chord)", ribs_nose ? " (ribs_nose needs nose_spokes = 3)" : ""),
           FREE ? "" : "; at the hinge: ", FREE ? "" : ribs_hinge ? str("up to a bridge ahead of the local hinge face, and on into the elevon's nose (to ", EL_RIB0, " mm behind its front; LE web behind the axis)")
                                          : str("rib-free strips along the axis (", FACE_EXT + 2*line_width + slit_w, " mm ahead of it in the wing)")));
  echo(str("trailing edge: ", te_thickness, " mm (airfoil opened linearly)"));
  if (motor) echo(str("thrust line Z = ", THR_Z, " (centre of the fuselage base); prop disc at X ", CONE_X1 + mount_t + 32, ", clearance to the wing TE ",
           CONE_X1 + mount_t + 32 - xte(prop_d/2 + 5 - bw), " mm"));
}
// print height and footprint of the wing and fuselage parts
module report_print() {
  for (p = WING_PARTS) let(
      ss_b = [for (k = [0:8]) lerp(p[1], p[2], k/8)],
      b = bbox([for (s = ss_b) each ring3d(part_ring(p[3], s), s)]),
      l = b[1][0] - b[0][0], t = b[1][1] - b[0][1])
    echo(str(p[0], ": print height ", p[2] - p[1], (p[2] - p[1] <= bed[2]) ? " ok" : " TOO TALL",
             ", footprint ", l, " x ", t,
             (l <= bed[0]) ? " fits" : ((l + t)/sqrt(2) <= min(bed[0], bed[1]) ? " fits rotated 45deg" : " DOES NOT FIT")));
  for (p = [["body_nose", X_NOSE, BM_X, 0], each BM_ON ? [["body_mid", BM_X, body_split, ledge_len]] : [], ["body_tail", body_split, tail_x, ledge_len]])
    let(pts = [for (X = x_seq(max(p[1], X_NOSE + 0.5), p[2], 10)) each f_ring(X)], w = 2*max([for (q = pts) q[0]]),
        t = max([for (q = pts) q[1]]) - min([for (q = pts) q[1]]), h = p[2] - p[1] + p[3])
    echo(str(p[0], ": X ", p[1], " .. ", p[2], p[3] > 0 ? str(" + ledge ", p[3]) : "", ", print height ", h, (h <= bed[2]) ? " ok" : " TOO TALL",
             ", footprint ", w, " x ", t, (w <= bed[0] && t <= bed[1]) ? " fits" : " DOES NOT FIT",
             p[0] == "body_nose" ? " (joint face down, nose up)" : p[0] == "body_mid" ? " (aft joint face down, ledge up)" : " (base down, joint face + ledge up)"));
}
// cavity, hatch, CG mark, root caps, joint, channels, joiner, rib grid
module report_fuselage() {
  echo(str("cavity: X ", CAV_X0, " .. ", tail_x, " (open at the base): every section eroded by the ", body_wall, " mm wall (ribbed); width / height on the centre line: battery bay front ",
           [2*cav_a(BAY_XF), cav_h(BAY_XF, 0)], ", main joiner ", [2*cav_a(JOINER_X0), cav_h(JOINER_X0, 0)], ", rear joiner ",
           [2*cav_a(JOINER_X1), cav_h(JOINER_X1, 0)], ", base ", [2*cav_a(tail_x - 0.01), cav_h(tail_x, 0)], " mm; compartments: battery X ", BAY_XF, " .. ", JOINER_X0,
           ", joiner X ", JOINER_X0, " .. ", JOINER_X1, ", flight computer, Rx, ESC X ", JOINER_X1, " .. ", tail_x));
  echo(str("access hatch: stepped slot ", hatch_w, " mm wide through the top wall, X ", HATCH_X0, " .. ", HT_X1, " (", HT_X1 - HATCH_X0,
           " mm across the joint, ends ", FIN_XE - HT_X1, " mm ahead of the ", v_tail ? "V-tail" : "fin", "'s pocket; 45 deg point and narrowed to the cavity at the front, ", hatch_r,
           " mm round aft corners); seat ", HT_E, " mm wide, ", HT_F, " mm deep (normal to the skin); 2 flush vase hatches ", body_wall, " mm thick (flange ", HT_F,
           " mm + plug), ribbed, ", hatch_clear, " mm clearance, ", HT_EST[0], " g: hatch_nose X ", HATCH_XS[0], " .. ", hatch_split,
           " (", hatch_split - HATCH_XS[0], " mm", hatch_split - HATCH_XS[0] <= bed[2] ? "" : " TOO TALL", ", ", HT_EST[1], " g), hatch_tail X ", hatch_split, " .. ", HATCH_XS[1], " (", HATCH_XS[1] - hatch_split, " mm", HATCH_XS[1] - hatch_split <= bed[2] ? "" : " TOO TALL", ", ",
           HT_EST[0] - HT_EST[1], " g), both printed on the split face"));
  echo(str("hatch hold: hook plate under hatch_nose's front X ", HK_X1, " .. ", HK_X0, " (", hatch_hook[1], " mm, up to ", 2*max([for (k = [0:20]) hk_w(lerp(HK_X1, HK_X0, k/20))]),
           " mm wide, reaches up to ", max([for (k = [0:20]) let(X = lerp(HK_X1, HK_X0, k/20)) hk_w(X) - ht_wi(X)]), " mm under the top wall beside the slot) and ",
           2*len(HT_MAGS), " pairs of ", hatch_magnet[0], " x ", hatch_magnet[1], " mm disc magnets at X ", HT_MAGS, ", |Y| ", HM_Y, " (pockets ", 2*HM_R, " x ", HM_D,
           " mm in the seat and the flange underside; seat pocket floor ", [for (m = HT_MAGS) b_up(m, HM_Y) - (ht_seat(m, HM_Y) - HM_D)], " mm under the skin); hatch_tail: ",
           2*len(HT_SCR), " M2 x ", HSC_L, " countersunk self-tapping screws at X ", HT_SCR, ", |Y| ", HM_Y, " (hole markers in the hatch: drill ", hatch_screw[1],
           " mm; sockets in the seat: ", hatch_screw[0], " mm pilot ", HSC_D, " mm deep, ", HSC_NR, " reinforcing ring slit", HSC_NR == 1 ? "" : "s",
           max(HSC_BOSS) > 0 ? str(", bosses ", HSC_BOSS, " mm into the cavity") : "", "). Not glued together: with hatch_tail screwed in, fit hatch_nose front first, ",
           "its aft end raised over hatch_tail, slide it forward until the hook is under the wall, lower it onto its magnets"));
  if (fc_size[0] > 0 && !FREE) let(L = fc_size[0], W = fc_size[1], H = fc_size[2], xs = [for (k = [0:10]) fc_x - L/2 + L*k/10],
      on_j = function(X) X >= JOINER_X0 && X <= JOINER_X1,
      base = function(X, y) on_j(X) ? max(JOINER_T, cav_floor(X, y)) : cav_floor(X, y),
      hm = min([for (X = xs, y = [0, W/2]) cav_ceil(X, y) - base(X, y) - H]), wm = min([for (X = xs) cav_a(X) - W/2]))
    echo(str("flight controller ", L, " x ", W, " x ", H, " mm at X ", fc_x - L/2, " .. ", fc_x + L/2, on_j(fc_x) ? " on the joiner plate" : " on the cavity floor",
             ": ", hm, " mm of height and ", wm, " mm per side to spare", min(hm, wm) >= 0 ? " -> fits" : " -> DOES NOT FIT"));
  if (cam_mount)
    echo(str("FPV camera mount: ", CAM_S, " x ", CAM_S, " x ", CAM_D, " mm camera on its side screws (M2 pivot ", cam_hole[0], " mm behind the case front at X ",
             CAM_P[0], ", Z ", CAM_P[1], "; floor Z ", CAM_ZB, ", drawn at ", cam_tilt, " deg up), 2 halves (cam_mount, ", CAM_M, " g) glued on hatch_nose X ", CAM_XA, " .. ", CAM_XB,
             ", |Y| <= ", CAM_Y1, ": ", CAM_FIT[0], " mm inside the hatch's flange, ", CAM_FIT[1], " mm ahead of the split, ", CAM_FIT[2], " mm behind its front",
             min(CAM_FIT) >= 0 ? " -> fits" : " -> DOES NOT FIT on the hatch", "; drill the lead's hole through hatch_nose behind it"));
  if (drop_bay) {
    // (the wall left behind the magnet pockets: thickened by drop_bosses to DB_W where body_wall is thin; the door's flange below its pockets)
    echo(str("drop door's magnets: ", max(body_wall - DR_F - HM_D, DB_W), " mm of wall behind the pockets in the seat, ", DR_F - HM_D, " mm of flange under those in the door ",
             ok(body_wall - DR_F - HM_D >= 0.7 && DR_F - HM_D >= 0.7, "TOO THIN (smaller drop_step depth, thicker body_wall)")));
    echo(str("drop bay: stepped slot ", drop_w, " mm wide through the floor, X ", DR_X0, " .. ", DR_X1, " (45 deg point and narrowed to the cavity at the front, square aft end); seat ",
             DR_E, " mm wide, ", DR_F, " mm deep; drop_door (vase, ribbed, ", body_wall, " mm thick, ", drop_clear, " mm clearance, ", DR_EST[0], " g) X ", DR_XS[0], " .. ", DR_XS[1],
             ", print height ", DR_XS[1] - DR_XS[0], DR_XS[1] - DR_XS[0] <= bed[2] ? " ok" : " TOO TALL", " (flat aft end down); pivot plate X ", DK_X1, " .. ", DK_X0,
             " (", drop_hook[1], " mm, up to ", 2*max([for (k = [0:20]) dk_w(lerp(DK_X1, DK_X0, k/20))]), " mm wide, rests up to ",
             max([for (k = [0:20]) let(X = lerp(DK_X1, DK_X0, k/20)) dk_w(X) - dr_wi(X)]), " mm on the floor beside the slot): fit the door ", DK_SLIDE,
             " mm aft, push it forward, swing it shut; ", 2*len(DR_MAGS), " pairs of ", hatch_magnet[0], " x ", hatch_magnet[1], " mm magnets at X ", DR_MAGS, ", |Y| ", DM_Y,
             "; top hatch ", hatch_x[1] < DR_XO - 2 ? "clear of the slot -> OK" : "OVERLAPS THE SLOT (FAIL: the vase layers would split)"));
    if (payload[0] > 0) let(m = payload[0], cgd = (CG_BUILT*AUW - m*payload[1])/(AUW - m), npx = NP + np_shift,
                            smb = (npx - CG_BUILT)/MAC*100, smd = (npx - cgd)/MAC*100)
      echo(str("payload: ", m, " g, ", PL_L, " x ", PL_D, " mm at X ", PL_X[0], " .. ", PL_X[1], " (centre ", payload[1], "), bottom Z ", PL_ZB,
               ": clearance to the cavity ceiling / joiner ", PL_FIT[0], " mm, to the cavity sides ", PL_FIT[1], " mm; in the slot: ", PL_FIT[2],
               " mm to spare at its ends, ", PL_FIT[3], " mm per side over the bottle's profile (neck forward)", min(PL_FIT) >= 0 ? " -> fits" : " -> DOES NOT FIT", "; CG as built X ", CG_BUILT, " (static margin ", smb,
               " %), after the drop X ", cgd, " (", smd, " %)", smd >= 3 ? " -> OK" : " -> UNSTABLE after the drop (FAIL)"));
  }
  if (cg_mark > 0)
    echo(str("CG marker: ", cg_mark, " mm deep V-groove (", 2*cg_mark, " mm wide) in the fuselage's underside at X = ", CG_TGT, " (", SM_TGT,
             " % static margin), a short line on each side (|Y| ", CGM_Y[1], " .. ", CGM_Y[0], ") with the raised letters CG next to it"));
  if (root_cap)
    echo(str("root-face hole covers: bores through the side wall for the main spar (", 2*rc_r(0), " mm), rear spar (", 2*rc_r(1),
             " mm; both widened fore and aft into a 45 deg V, tips ", sqrt(2)*rc_r(0), " / ", sqrt(2)*rc_r(1), " mm from the axis, and the slit to the cavity grows outward from it at 45 deg below the hole: no overhang in the nose-up vase print, the rods lie loose in it, located by the joiner's glued sleeves)",
             FS ? str(", servo gear dome (", 2*rc_r(2), " mm, V)") : "", WS ? str(", servo lead (", 2*rc_r(RC_K), " mm, V)") : "",
             ", each closed at the flat face |Y| = ", bw, " by a cap whose walls are ", root_cap_t, " mm (2 fused lines) wide in every print layer, its void following its outside all round, a 45 deg chamfer underneath (the cut runs through fused lines only and leaves an opening a little wider than the bore), ", root_cap_h,
             " mm high (lower on small bores): cut all ", 2*(RC_K + 1), " off flush with a knife before gluing the wing (the rods", FREE ? "" : ", the servos' gear domes and the servo leads", " pass through them)"));
  if (root_cap && root_flange > 0)
    echo(str("root-face flanges (the inner and outer wall lines fused into one ", root_cap_t, " mm plate round each hole behind the face, so the caps cut off cleanly): ",
             [for (k = RF_K) str(k < 2 ? ["main spar", "rear spar"][k] : k == 2 && FS ? "servo gear dome" : "servo lead",
                 jt_on(k) ? str(": joiner tunnel, radius ", jt_r(k), " (V), from the cavity at |Y| ", jt_y0(k), " to the plate at ", rf_y1(k), ", filled by a joiner_collar")
               : rf_on(k) ? str(" to radius ", rf_R(k), " (", root_flange, " mm beyond the bore", rf_r(k) < rf_R(k) ? str("; following the skins ", root_cap_t, " mm inside them, down to ", rf_r(k) - rc_r(k), " mm beyond the bore") : "", "; pocket |Y| ", rf_y0(k), " .. ", rf_y1(k), ")")
               : str(": the skins close in on the bore (", max(rf_sk(k)) - rc_r(k) + root_cap_t, " mm beyond it to the nearer skin), no pocket"))]));
  if (len(JC_K))
    echo(str("joiner_collar (left / right, PLA, solid, printed standing on the faces that go against the plates): ", [for (k = JC_K) str(["main", "rear"][k], " ", jc_len(k) + jt_y0(k) - jc_y0(k), " mm long")],
             ", rod bore ", [for (k = JC_K) joiner_d(k) + 0.2], " mm: fills the spar's tunnel through the side wall (from |Y| ", [for (k = JC_K) jt_y0(k)],
             " to the plate behind the root face) and reaches ", [for (k = JC_K) jt_y0(k) - jc_y0(k)], " mm into the cavity as a socket, open at the top (", JC_T, " mm walls, ", JC_G,
             " mm round the sleeve): push each collar along its rod into the tunnel from the cavity and glue it to the walls and against the plate (0.3 mm gap); then the joiner halves' sleeves go into the sockets (glued)"));
  echo(str("joint X=", body_split, ": ledge ", LG_T, " mm (2 lines) x ", ledge_len, " mm on body_tail into ", BM_ON ? "body_mid" : "body_nose", "'s cavity (open under the hatch slot), ", ledge_clear,
           " mm clearance; ", len(LG_SCREWS), " M2 x 12 self-tapping screws at X ", LG_SCREWS[0][0], ", Y +-", abs(LG_SCREWS[0][1]), " (top, beside the slot) and +-12 (floor) through body_nose's walls (drill ",
           screw_pilot, " mm after fitting)", BM_ON ? str("; body_mid X ", BM_X, " .. ", body_split, ": the same joint to body_nose at X ", BM_X) : ""));
  if (BM_ON) echo(str("body_mid joint: ", BM_ROOM[0], " mm to the hatch's magnets and screws, ", BM_ROOM[1], " mm behind hatch_nose's hook plate -> ", ok(BM_ROOM[0] >= 0 && BM_ROOM[1] >= 0, "DOES NOT FIT")));
  echo(str("channels (through the side wall into the cavity): main spar X ", spar_pt_ac(0, 0)[0], " .. ", spar_pt_ac(0, -body_wall)[0],
           ", rear spar X ", spar_pt_ac(1, 0)[0], " .. ", spar_pt_ac(1, -body_wall)[0], FREE ? "" : "; ",
           FREE ? "" :
           FS ? str("servo dome bore on the hinge axis from the case top |Y| ", FS_O[1], " to the face (X ", fs_ax(bw)[0], ", Z ", fs_ax(bw)[2], "), ", 2*FS_DR, " mm (V)")
              : str("servo lead X ", CAB_X, ", Z ", CAB_Z, ", ", cable_d, " mm")));
  echo(str("spar joiner (", 3 + (len(JC_K) ? 2 : 0), " PLA parts, ~", JOINER_M, " g, built in body_tail's cavity through the hatch): joiner_left / joiner_right (printed on the flat top): main + rear V sleeves to the side wall", len(JC_K) ? " or the joiner_collar" : "", " (",
           joiner_a(0), " mm each), top plate ", joiner_plate, " mm, ribs ", joiner_rib, " x ", joiner_rib_h, " mm (centre, ", joiner_rib_y, "), X ", JOINER_X0, " .. ", JOINER_X1,
           ", Z ", JN_ZB, " .. ", JOINER_T, ", butting on the centre line (", joiner_gap, " mm glue gap); ",
           !JB_FLOOR ? str("joiner_base: ", JB_W, " x ", JB_X[1] - JB_X[0], " x ", joiner_base_t, " mm plate hanging under the sleeves (Z ", JB_Z0, " .. ", JB_ZT, drop_bay ? "; drop bay: the slot lies under the joiner)" : "; the floor lies too far below)")
                  : str("joiner_base: ", JB_W, " x ", JB_X[1] - JB_X[0], " mm plate on the cavity floor, ", JB_ZT - JB_FMAX, " .. ", JB_ZT - min(jb_floor_pts()), " mm thick (flat top Z ", JB_ZT, ")"),
           "; ", len(JS_P), " M2 x ", JS_L, " self-tapping screws at X ", JS_X, ", |Y| ", JS_Y, " (pilot ", joiner_screw[0], ", clearance ", joiner_screw[1], " mm) + glue. Through the hatch (",
           hatch_w, " mm wide, ", HT_X1 - HATCH_X0, " long): base flat ", JB_FIT[0], " / ", JB_FIT[1], " mm to spare, each half on edge (", JOINER_T - JN_ZL,
           " mm high) ", JN_FIT[0], " / ", JN_FIT[1], " mm", min(concat(JB_FIT, JN_FIT)) >= 0 ? " -> fits" : " -> DOES NOT FIT through the hatch"));
  if (joiner_groove_h > 0)
    echo(str("joiner locating grooves: V-grooves ", joiner_groove_h, " mm deep (flat ", joiner_groove_tip, " mm, 45 deg flanks) all round body_tail's cavity at X ",
             GR_X, " (", joiner_groove_off, " mm ahead of the rods at the root face); the joiner's ridges (", joiner_groove_h - 0.3, " mm high, 0.3 mm glue gap) seat in them and fix X"));
  if (AR_ON)
    echo(str("alignment rods: 4 x ", align_rod[0], " mm (channels ", 2*AR_R, " mm, slit to the cavity) in the side walls at mid height across the joints; ",
             BM_ON ? "body_mid" : "body_nose", "|body_tail at X ", body_split, ": |Y| ", ar_y(0), ", Z ", ar_z(0), ", ", AR_L[0][0], " + ", AR_L[0][1], " mm",
             ar_on(0) ? "" : " - too short, none", "; body_tail|body_end at X ", tail_x, ": |Y| ", ar_y(1), ", Z ", ar_z(1), ", ", AR_L[1][0], " + ", AR_L[1][1], " mm",
             ar_on(1) ? "" : " - too short, none", "; rods ", ar_on(0) ? AR_L[0][0] + AR_L[0][1] - 1 : 0, " and ", ar_on(1) ? AR_L[1][0] + AR_L[1][1] - 1 : 0, " mm long",
             AR_THIN ? str(" -> TOO THICK for the fuselage wall: a joint has no holes (a thinner pin: align_rod)") : ""));
  if (JB_GR)
    echo(str("joiner base locating groove: a V-groove ", joiner_groove_h, " mm deep along the cavity floor's centre line from X ", JB_GX[0], " to ", JB_GX[1],
             " (vertical in body_tail's print, 45 deg ends); the base's ridge seats in it and fixes Y"));
  echo(str("keel cut (the fuselage's top centre-line butt joint, slit ", slit_w, " mm): ", keel_stagger > 0 ? str("staggered +-", keel_stagger,
           " mm in Y on alternate layers (each layer's joint lies on the solid wall of the layers above and below; straight over the fin slot)") : "straight"));
  if (body_ribs) echo(str("fuselage rib grid: the wing's ", ribgrid, " mm diagonal grid continued across the root face; slits in the top and floor wall from the cavity to ",
           BR_B, " mm short of the outer skin, which stays smooth; in the side walls one level web from the cavity to the root face (", body_wall, " mm wall)"));
}
// fin, V-tail, winglets, motor mount, fuselage outline checks
module report_tail() {
  if (fin) echo(str("fin (vase, ribbed ", fin_ribgrid, " mm grid, flat-bottomed root tab in a pocket in the fuselage, X ", FIN_XE, " .. ", FIN_XTE, ", floor flat X ", FIN_XF, " .. ", FIN_XR, ", ", FG_D[0], " .. ", FG_D[1], " mm deep there",
           FG_CT ? str("; root cut off at 45 deg ahead of X ", FIN_XF, ", clear of the hatch", FS ? " and the servos' bay" : "") : "", "; floor sloped ", atan(FG_B),
           " deg, ", fin_clear, " mm glue gap per side: the fin can lean ", FG_TILT, " deg and turn ", FG_TWIST, " deg at most ",
           ok(FG_TILT <= 1.5 && FG_TWIST <= 0.5, "TOO LOOSE (deeper fin_groove_d, smaller fin_clear)"), "; least depth ", FG_D[0],
           ok(FG_D[0] >= fin_groove_min - 0.3, "TOO SHALLOW to glue the fin (shorter fin_chord, or more room under it: joiner, payload, body_sections)"), "): ", FIN_S/100, " cm2 exposed, ", fin_h, " mm high, chord ", fin_chord, ", LE sweep ", fin_sweep,
           " deg, NACA 00", round(fin_t*100) < 10 ? "0" : "", round(fin_t*100), "; X ", FIN_XLE, " .. ", fin_xl(fin_h) + fin_chord[1], ", tip ", FIN_Z0 + fin_h,
           " mm", motor ? str(" (prop tip ", THR_Z + prop_d/2, "); tip TE ", CONE_X1 + mount_t + 32 - (fin_xl(fin_h) + fin_chord[1]),
           " mm ahead of the prop") : "", "; arm ", ST_LF, " mm, volume coefficient ", FIN_S*ST_LF/(ST_S*ST_B),
           "; Cn_beta +", ST_CNB_F, ", Cn_r ", -2*FIN_A*FIN_S*ST_LF*ST_LF/(ST_S*ST_B*ST_B), ", CD +", CD_FIN, ", ", FIN_M, " g",
           "; print height ", FIN_Z0 + fin_h - FIN_ZB, " mm"));
  if (v_tail) let(x1 = vt_pt([vt_xl(VEE_L2) + vt_chord[1], 0, VEE_L2]), xa = vt_pt([0, -VEE_HS, VEE_L1])[0])
    echo(str("V-tail (two vase panels, left = right, fixed: the elevons stay the only control surfaces; in the printed vtail_mount, sockets ", vt_socket, " mm deep, ", fin_clear, " mm glue gap per side; the mount's tab in a pocket in the fuselage, X ", FIN_XE, " .. ", FIN_XTE,
           ", ", FG_D[0], " .. ", FG_D[1], " mm deep: it can lean ", FG_TILT, " deg and turn ", FG_TWIST, " deg at most ", ok(FG_TILT <= 1.5 && FG_TWIST <= 0.5, "TOO LOOSE (deeper fin_groove_d, smaller fin_clear)"), ", depth ",
           ok(FG_D[0] >= fin_groove_min - 0.3, "TOO SHALLOW to glue the mount (shorter vt_chord, longer cone_len)"), "): 2 x ", VEE_SP/100, " cm2 exposed, each ", vt_h, " mm long, chord ", vt_chord, ", ", vt_dihedral, " deg over the horizontal, incidence ", vt_inc,
           " deg, NACA 00", round(vt_t*100) < 10 ? "0" : "", round(vt_t*100), "; span ", 2*x1[1], " mm, tip ", x1[2], " mm high; sockets ", vt_skin(), " mm over the skin ", ok(vt_skin() >= 0.2, "TOUCHES THE FUSELAGE (smaller vt_inc)"),
           motor ? str("; tip TE ", CONE_X1 + mount_t + 32 - x1[0], " mm ahead of the prop ", ok(x1[0] <= CONE_X1 + mount_t + 32 - 15, "TOO CLOSE TO THE PROP (longer cone_len, less vt_sweep)")) : "", "; print height ", vt_h + vt_socket, " mm"));
  if (v_tail)
    echo(str("V-tail aerodynamics: arm ", VEE_AC[0] - CG_BUILT, " mm behind the CG, horizontal volume coefficient ", 2*(VEE_SP + VEE_SI)*pow(cos(vt_dihedral), 2)*(VEE_AC[0] - CG_BUILT)/(AREA*MAC), ", vertical ", FIN_S*ST_LF/(ST_S*ST_B),
           "; downwash ", VEL_EPS, " of the wing's incidence; CL_alpha +", VEL_A, ", moves the neutral point ", LL_NP - LL_NPW, " mm aft; lift at CL ", cl_design, ": CL ", vel_cl(LL_ALPHA), vel_cl(LL_ALPHA) < 0 ? " (down: it holds the nose up)" : " (up)",
           "; Cn_beta +", ST_CNB_F, ", CD +", CD_FIN, " friction, ", vel_cdi(LL_ALPHA), " induced; ", FIN_M, " g"));
  if (winglet) let(
      rr = function(l) wl_ring3(wl_ring_n(l), l),
      hr = max([for (l = wl_uniq(concat(wl_stations(0, WL_L1), WL_SS)), p = rr(l)) p[2]]) - S,
      hw = max([for (l = wl_stations(WL_L1, WL_L4), p = rr(l)) -((p[1] - WL_PT[0])*WL_TW[0] + (p[2] - WL_PT[1])*WL_TW[1])]),
      sp = [for (i = [0, 1]) [spar_end_s(i) - S, thick(spar_chord_f(i, S), S)]])
    echo(str("winglets (vase, 2 parts per side): the wing ends in a sleeve joint at s = ", S, " (chord ", chord(S), " mm, ", thick(spar_chord_f(0, S), S),
           " mm deep at the main rod); stub ", WL_L0, " mm (the rods run ", sp[0][0], " / ", sp[1][0], " mm on into it), bend ", WL_PHI, " deg (cant ",
           winglet_cant, " deg) at radius ", WL_R, " mm in two arcs with the part joint (sleeve) between them after ", WL_AL,
           " deg; winglet ", winglet_h, " mm, chord ", winglet_chord, ", LE sweep ", winglet_sweep, " deg, toe-out ", winglet_toe, " deg, NACA 00",
           round(winglet_t*100) < 10 ? "0" : "", round(winglet_t*100), "; the section blends C1 from the wing (chord ", WL_C0, ", twist ", WL_T0,
           " deg) to the winglet; tip ", WL_HV, " mm above the wing, |Y| ", bw + WL_PT[1], "; side area ", WL_SV/100, " cm2 each (effective AR ", WL_AR,
           ", lift slope ", WL_A, " /rad), AC X ", WL_XAC, " Z ", WL_ZAC, "; arm ", WL_XAC - CG_TGT, " mm; Cn_beta (both) +",
           2*WL_A*WL_SV*(WL_XAC - CG_TGT)/(ST_S*ST_B), ", CD +", CD_WL, ", ", WL_M, " g each; print heights winglet_root ", hr,
           " (on its root face), winglet ", hw, " (on its flat tip), overhangs <= ", max(WL_AL, WL_PHI - WL_AL), " deg (+ sweep / blend) -> ",
           hr <= bed[2] && hw <= bed[2] ? "ok" : "TOO TALL"));
  if (motor) echo(str("motor mount: firewall disc ", cone_d, " x ", mount_t, " mm (PETG, M3 heat-set inserts, 2212 pattern ", motor_bolts, " turned 45 deg) on the tail cone's end, plug ",
           mount_sleeve, " mm into its ", 2*CN_RC, " mm end cavity; ", MOUNT_MASS, " g"));
  echo(str("fuselage planform LE slope dX/dY (must be >= 1 for the upright nose print): min ",
           min([for (i = [1:40]) (b_xle(bw*(i + 0.5)/41) - b_xle(bw*(i - 0.5)/41))/(bw/41)]),
           "; virtual TE - base (must be >= 0: every section reaches the base) min ", min([for (i = [0:40]) b_xtv(bw*i/40) - tail_x])));
}

// smallest clearance between the elevon, turned by th about the hinge axis, and the flap section /
// tip: radial gap to the concave face for points inside its radius, else the distance outside the
// wing's skins (negative: the elevon cuts into the face's lips)
function el_face_clear(s, th) =
  let(a = hinge_pt(s), u = HAX_U, R = face_r(s),
      pts = [for (q = elevon_ring(s)) let(p = to3d(q, s), v = p - a,
               w = a + v*cos(th) + cross(u, v)*sin(th) + u*(u*v)*(1 - cos(th))) if (w[0] < hinge_x_mm(w[2]) + 0.5) w])
  min([for (w = pts) let(d = hx_dist([w[0], w[1]], w[2]))
         d < face_r(w[2]) ? face_r(w[2]) - d : max(w[1] - surf_pt(w[0], w[2], 1)[1], surf_pt(w[0], w[2], -1)[1] - w[1])]);
