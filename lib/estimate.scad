// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Aerodynamic, mass and CG estimate
// =====================================================================

// ---------------------------------------------------------------------
//  Aerodynamic, Mass & CG estimate (numerical integration over elliptic wing)
// ---------------------------------------------------------------------
// nose box per span mm: [spoke wall length (mm, double wall), area fraction without ribs]
function nose_est(s, a_ring) =
  let(c = nose_hub(s), M = 24, f = nose_box_pos, xs = [for (i = [0:M]) f*(1 - cos(90*i/M))],
      spoke = [for (k = [0:nose_spokes - 1]) let(a = 90 + k*NOSE_DA, u = [cos(a), sin(a)],
                 // distance from hub to the skin along the spoke (bisection on the ray)
                 r = nose_ray(s, c, u, 0, 40)) max(0, r*chord(s)/100 - NOSE_RH)])
  [2*sumv(spoke), sumv([for (i = [0:M-1]) (xs[i+1] - xs[i])*(yu(xs[i], s) - yl(xs[i], s))])/a_ring];
function nose_ray(s, c, u, lo, hi, it = 14) =
  it == 0 ? lo :
  let(mid = (lo + hi)/2, p = c + mid*u,
      inside = p[0] > 0 && p[0] < 100 && p[1] < yu(p[0], s) && p[1] > yl(p[0], s))
  inside ? nose_ray(s, c, u, mid, hi, it - 1) : nose_ray(s, c, u, lo, mid, it - 1);
function sec_est(rf, s0, s1_, nwebs, k, hl = [], ns = 8, nose = true) =
  let(ds = (s1_ - s0)/ns,
      sm_list = [for (j = [0:ns-1]) s0 + (j + 0.5)*ds],
      cut  = sumv([for (H = hl) hole_area(H)])*2*line_width,
      dm   = [for (sm = sm_list)
                let(c = chord(sm),
                    skin = perim(rf(sm))*c/100*ds*line_width,
                    vol  = area2d(rf(sm))*c*c/1e4*ds,
                    ribs = vol*2*sqrt(2)/ribgrid*2*line_width,
                    webs = nwebs*ds*thick(main_spar_pos, sm)*2*line_width,
                    db   = nose_box && nose ? nose_est(sm, area2d(rf(sm))) : [0, 0])
                (skin + ribs*(1 - (RIBS_NOSE ? 0 : db[1])) + webs + db[0]*ds*line_width)*rho_wing/1000],
      mx   = sumv([for (j = [0:ns-1]) dm[j]*(xle(sm_list[j]) + k*chord(sm_list[j]))]),
      mtot = sumv(dm))
  [mtot - cut*rho_wing/1000, mx/mtot];

// fuselage: skin (1 line) + cavity wall (1 line) + rib grid in the top and floor wall (web area = section
// area outside the cavity, over its width, x 2 sqrt2 / ribgrid, 2 lines) + the side walls' web + the two vase floors (joint face of
// body_nose, base of body_tail, 0.8 mm) + the ledge + the hatch: [mass g, X of the centroid, web area mm2, hatch g]
B_XM = [for (j = [0:47]) lerp(X_NOSE, tail_x, (j + 0.5)/48)];
// hatches (vase): shell (1 line) + rib webs (2 lines, web area = section area x 2 sqrt2 / ribgrid) + the hook
// plate (solid): [mass g, hatch_nose g]
HT_EST = let(n = 36, dx = (HATCH_XS[1] - HATCH_XS[0])/n,
             m = [for (j = [0:n - 1]) let(X = HATCH_XS[0] + (j + 0.5)*dx, r = ht_ring(X))
                    [X, (perim(r)*body_lw + area2d(r)*2*sqrt(2)/ribgrid*2*body_lw)*dx*rho_body/1000]],
             pl = 2*sumv([for (j = [0:9]) hk_w(lerp(HK_X1, HK_X0, (j + 0.5)/10))])*hatch_hook[0]/10*hatch_hook[1]*rho_body/1000)
  [sumv([for (e = m) e[1]]) + pl, sumv([for (e = m) if (e[0] < hatch_split) e[1]]) + pl];
function body_slice(X) = let(cv = X >= CAV_X0, r = f_ring(X), c = cv ? cav_ring(X, 0, cav_ins(X)) : [], z = cv ? cav_ring(X, BR_B, cav_ins(X)) : [], ye = b_ye(X),
    web = body_ribs && cv ? let(a = c[0][0]) max(0, area2d(r) - area2d(z))*min(1, a/ye)*2*sqrt(2)/ribgrid + 2*max(0, ye - BR_B - a) : 0)
  [perim(r)*body_lw + (cv ? perim(c)*body_lw : 0) + web*2*body_lw, web];
BODY_EST = let(dx = (tail_x - X_NOSE)/48, q = [for (X = B_XM) body_slice(X)],
               m = [for (e = q) e[0]*dx*rho_body/1000],
               fl = [for (X = concat([body_split, tail_x - 0.01], BM_ON ? [BM_X] : [])) (area2d(f_ring(X)) - area2d(cav_ring(X, 0, cav_ins(X))))*0.8*rho_body/1000],
               lg = perim(cav_ring(body_split - ledge_len/2))*ledge_len*LG_T*rho_body/1000,
               lm = BM_ON ? perim(cav_ring(BM_X - ledge_len/2))*ledge_len*LG_T*rho_body/1000 : 0,        // (body_mid's ledge)
               ht = HT_EST[0],
               ms = sumv(m) + sumv(fl) + lg + lm + ht)
  [ms, (sumv([for (j = [0:47]) m[j]*B_XM[j]]) + fl[0]*body_split + fl[1]*tail_x + (BM_ON ? fl[2]*BM_X : 0) + lg*(body_split - ledge_len/2) + lm*(BM_X - ledge_len/2) + ht*(HATCH_XS[0] + HATCH_XS[1])/2)/ms,
   sumv([for (e = q) e[1]])*dx, ht];
function body_est() = [BODY_EST[0], BODY_EST[1]];
// body strips: thin-airfoil zero-lift angle and cm of the cut section, relative to the root section
B_TAT_ROOT = b_tat(bw);
function b_a0(y) = polar_root[2] + b_tat(y)[0] - B_TAT_ROOT[0];
function b_cm(y) = cm_ac_root + b_tat(y)[1] - B_TAT_ROOT[1];

function spar_est(i, gpm) = let(pr = spar_pt_ac(i, 0), pe = spar_pt_ac(i, spar_end_s(i)),
  dir = (pe - pr)/(pe[1] - pr[1]), p0 = pr - bw*dir, L = norm(pe - p0))
  [2*L*gpm/1000, (p0[0] + pe[0])/2];

// 32-strip integration of elliptic wing area, MAC, Neutral Point & Prandtl Bell CG;
// the fuselage adds 8 strips per side (chord b_c: LE to the base, zero twist)
NS_AERO = 32;
B_YS  = [for (j = [0:7]) (j + 0.5)*bw/8];
B_DY  = bw/8;
function w_np(e)   = sqrt(max(0, 1 - e*e))*(1 + 0.08*e);
function w_bell(e) = pow(max(0, 1 - e*e), 1.5);
AREA_BODY = 2*sumv([for (z = B_YS) b_c(z)*B_DY]);
AERO_S  = [for (j = [0:NS_AERO-1]) (j + 0.5)*S/NS_AERO];
AERO_DS = S/NS_AERO;
AREA_PANEL = sumv([for (s = AERO_S) chord(s)*AERO_DS]);
AREA    = 2*AREA_PANEL + AREA_BODY;
AR      = span*span/AREA;
MAC     = (2*sumv([for (s = AERO_S) chord(s)*chord(s)*AERO_DS]) + 2*sumv([for (z = B_YS) b_c(z)*b_c(z)*B_DY]))/AREA;
// effective quarter-chord sweep: the design's sweep, or with sweep_stations the chord-weighted mean of the local
// c/4 sweep (for the 2D lift slope and the sweep terms of the lateral derivatives)
SWEEP_EFF = len(sweep_stations) == 0 ? sweep
          : atan(sumv([for (s = AERO_S) chord(s)*(x_c4(min(S, s + 1)) - x_c4(max(0, s - 1)))/(min(S, s + 1) - max(0, s - 1))])
                 /sumv([for (s = AERO_S) chord(s)]));
// Neutral point (elliptic additional lift + ~3% sweep outboard shift) vs Prandtl bell CP (1-eta^2)^1.5
NP_NUM  = 2*sumv([for (s = AERO_S) let(e = eta_span(s), w = sqrt(max(0, 1 - e*e))*(1 + 0.08*e)) w*x_c4(s)*AERO_DS])
          + 2*sumv([for (z = B_YS) w_np(z/(span/2))*b_c4(z)*B_DY]);
NP_DEN  = 2*sumv([for (s = AERO_S) let(e = eta_span(s), w = sqrt(max(0, 1 - e*e))*(1 + 0.08*e)) w*AERO_DS])
          + 2*sumv([for (z = B_YS) w_np(z/(span/2))*B_DY]);
NP_BELL = NP_NUM / NP_DEN;                                   // reference: imposed bell loading
BELL_NUM = 2*sumv([for (s = AERO_S) let(e = eta_span(s), w = pow(max(0, 1 - e*e), 1.5)) w*x_c4(s)*AERO_DS])
           + 2*sumv([for (z = B_YS) w_bell(z/(span/2))*b_c4(z)*B_DY]);
BELL_DEN = 2*sumv([for (s = AERO_S) let(e = eta_span(s), w = pow(max(0, 1 - e*e), 1.5)) w*AERO_DS])
           + 2*sumv([for (z = B_YS) w_bell(z/(span/2))*B_DY]);
// =====================================================================
//  Lifting line (Glauert, symmetric, LL_N odd terms) over wing + lifting body
//  with the actual chord, twist (washout) and airfoil alpha0 -> spanwise lift,
//  induced angle, span efficiency, NP and zero-trim CG for any washout / sweep.
//  2D lift slope 2*pi*0.92*cos(sweep) (simple sweep correction).
// =====================================================================
LL_N  = 20;
LL_A2 = 2*PI*0.92*cos(SWEEP_EFF);
LL_B  = span;                                                  // mm
function ll_c(y)   = y < bw ? b_c(y) : chord(y - bw);
function ll_x4(y)  = y < bw ? b_c4(y) : x_c4(y - bw);
function ll_tw(y)  = (y < bw ? 0 : twist_fl(y - bw)) - sweep_corr_at(y);   // deg, nose-down positive: in flight (loaded),
                                                               // with the sweep load correction (lib/planform.scad)
function ll_a0(y)  = y < bw ? b_a0(y) : af_blend(y - bw, function(i) airfoils[i][2][2]);
LL_TH = [for (k = [1:LL_N]) k*90/LL_N];                        // collocation (90 = centre line)
function ll_mu(th) = let(y = LL_B/2*cos(th)) LL_A2*ll_c(y)/(4*LL_B);
LL_M  = [for (th = LL_TH) [for (j = [1:LL_N]) let(n = 2*j - 1) sin(n*th)*(ll_mu(th)*n + sin(th))]];
LL_RA = [for (th = LL_TH) ll_mu(th)*sin(th)];                                         // alpha = 1 rad
LL_RT = [for (th = LL_TH) let(y = LL_B/2*cos(th)) ll_mu(th)*sin(th)*(-(ll_tw(y) + ll_a0(y))*PI/180)];
// (the lifting-line system is solved with gauss() of lib/util.scad: the matrix is diagonally dominant)
// elevon (symmetric deflection, 1 rad, + TE down): thin-airfoil effectiveness tau(cf/c)
function ll_tau(y) = let(s = y - bw) flap_tau(1 - (xte(s) - hinge_x_mm(s))/chord(s));
function ll_dcm(y) = let(s = y - bw) flap_dcm(1 - (xte(s) - hinge_x_mm(s))/chord(s));   // flap cm_c/4 per rad
function on_el(y) = !FREE && y >= bw + EL_S0 && y <= bw + EL_S1;
function on_fp(y) = flaperon && y >= bw + FP_S0 && y <= bw + FP_S1;
LL_RD = [for (th = LL_TH) let(y = LL_B/2*cos(th)) on_el(y) ? ll_mu(th)*sin(th)*ll_tau(y) : 0];
LL_AA = gauss(LL_M, LL_RA);
LL_AT = gauss(LL_M, LL_RT);
LL_AD = gauss(LL_M, LL_RD);
// ---- V-tail (lib/vtail.scad) in the lifting line: the lift of the two panels, in the wing's downwash at their quarter chord. The wing's loading is
// taken as horseshoe vortices (the bound leg on the c/4 line, flat wake); what the tail does to the wing's own loading is left out (the
// vortex lattice has it). Lift coefficient on AREA: VEL_0 + alpha VEL_A + elevon VEL_D (rad), at X = VEE_AC[0]. All zero without it.
VEL_GR = !v_tail ? [] : [for (m = [0:39]) let(t1 = m*90/40, t2 = (m + 1)*90/40, th = (t1 + t2)/2, y1 = LL_B/2*cos(t2), y2 = LL_B/2*cos(t1),
            G = function(A) 2*LL_B*sumv([for (j = [0:LL_N - 1]) A[j]*sin((2*j + 1)*th)]))   // circulation / V (mm)
            [y1, y2, ll_x4((y1 + y2)/2), G(LL_AT), G(LL_AA), G(LL_AD)]];
// velocity (/V) across the panel (along its normal, up) at P from unit circulation of the strip y1 .. y2 with its bound leg at x
function vel_leg(dx, dy, dz) = (1 + dx/sqrt(dx*dx + dy*dy + dz*dz))/(4*PI*(dy*dy + dz*dz));
function vel_w(P, x, y1, y2) = let(dx = P[0] - x, dz = P[2] - wing_z, a = P[1] - y1, b = P[1] - y2, ka = vel_leg(dx, a, dz), kb = vel_leg(dx, b, dz),
    bound = -dx/(4*PI*(dx*dx + dz*dz))*(a/sqrt(dx*dx + a*a + dz*dz) - b/sqrt(dx*dx + b*b + dz*dz)))
  (dz*(ka - kb))*-sin(vt_dihedral) + (b*kb - a*ka + bound)*cos(vt_dihedral);
VEL_P = !v_tail ? [] : [for (k = [0:5]) let(l = VEE_L2*(k + 0.5)/6) [vt_pt([vt_xl(l) + vt_c(l)/4, 0, l]), vt_c(l)]];
VEL_V = !v_tail ? [0, 0, 0] : [for (i = [3, 4, 5]) sumv([for (p = VEL_P) p[1]*sumv([for (q = VEL_GR) q[i]*(vel_w(p[0], q[2], q[0], q[1]) + vel_w(p[0], q[2], -q[1], -q[0]))])])
                                              /sumv([for (p = VEL_P) p[1]])];       // [twist, alpha, elevon]: mean of a panel
VEL_K = !v_tail ? 0 : 2*(VEE_SP + VEE_SI)*VEE_A/AREA;                // force normal to the panels per rad of incidence
VEL_0 = VEL_K*cos(vt_dihedral)*(vt_inc*PI/180 + VEL_V[0]);
VEL_A = VEL_K*cos(vt_dihedral)*(cos(vt_dihedral) + VEL_V[1]);
VEL_D = VEL_K*cos(vt_dihedral)*VEL_V[2];
VEL_EPS = -VEL_V[1]/max(0.1, cos(vt_dihedral));                      // downwash per incidence at the tail (d epsilon / d alpha)
function vel_cl(al, de = 0) = VEL_0 + al*VEL_A + de*VEL_D;
// its induced drag: the normal force leaning back in the wing's downwash, and its own vortices
function vel_cdi(al, de = 0) = !v_tail ? 0 : let(cn = vel_cl(al, de)/cos(vt_dihedral)) cn*cn*AREA/(2*(VEE_SP + VEE_SI))/(PI*VEE_AR*0.9) - cn*(VEL_V[0] + al*VEL_V[1] + de*VEL_V[2]);
LL_CLAW  = PI*AR*LL_AA[0];                                     // lift slope of the wing alone
LL_CLA   = LL_CLAW + VEL_A;                                    // 3D lift slope /rad
function ll_al(CL) = v_tail ? (CL - VEL_0 - PI*AR*LL_AT[0])/LL_CLA : (CL/(PI*AR) - LL_AT[0])/LL_AA[0];   // root incidence at CL, elevon 0 (rad)
LL_ALPHA = ll_al(cl_design);                                   // ... for cl_design
// span efficiency at any CL (the twist loading is fixed, the additional loading scales with alpha)
function ll_e(CL) = let(al = ll_al(CL), A = LL_AT + al*LL_AA)
  1/(1 + sumv([for (j = [1:LL_N - 1]) (2*j + 1)*pow(A[j]/A[0], 2)]));
LL_A  = LL_AT + LL_ALPHA*LL_AA;                                // Fourier coefficients at cl_design
LL_E  = 1/(1 + sumv([for (j = [1:LL_N - 1]) (2*j + 1)*pow(LL_A[j]/LL_A[0], 2)]));
// distributions on a fine theta grid (half span): [y, dy, c, x_c4, cl, alpha_i (at cl_design, zero trim),
// cl per rad alpha, cl of the twist loading, cl per rad elevon, alpha_i of twist / alpha / elevon loadings]
LL_G = [for (m = [0:119]) let(th = (m + 0.5)*90/120, y = LL_B/2*cos(th), dy = LL_B/2*sin(th)*PI/240, c = ll_c(y),
                              g  = function(A) 4*LL_B*sumv([for (j = [0:LL_N - 1]) A[j]*sin((2*j + 1)*th)])/c,
                              ai = function(A) sumv([for (j = [0:LL_N - 1]) (2*j + 1)*A[j]*sin((2*j + 1)*th)])/sin(th))
        [y, dy, c, ll_x4(y), g(LL_A), ai(LL_A), g(LL_AA), g(LL_AT), g(LL_AD), ai(LL_AT), ai(LL_AA), ai(LL_AD)]];
function ll_int(f) = sumv([for (q = LL_G) f(q)*q[1]]);         // integral over the half span
LL_NPW = ll_int(function(q) q[6]*q[2]*q[3])/ll_int(function(q) q[6]*q[2]);
LL_NP  = v_tail ? (LL_NPW*LL_CLAW + VEE_AC[0]*VEL_A)/LL_CLA : LL_NPW;
LL_XLW = ll_int(function(q) q[4]*q[2]*q[3])/ll_int(function(q) q[4]*q[2]);
LL_XL  = v_tail ? LL_XLW + (VEE_AC[0] - LL_XLW)*vel_cl(LL_ALPHA)/cl_design : LL_XLW;
function ll_cm(y) = y < bw ? b_cm(y) : af_blend(y - bw, function(i) airfoils[i][3]);
LL_CG  = LL_XL - ll_int(function(q) ll_cm(q[0])*q[2]*q[2])/(v_tail ? cl_design*AREA/2 : ll_int(function(q) q[4]*q[2]));
LL_SM  = (LL_NP - LL_CG)/MAC*100;
// Free flight (FREE): nothing trims the wing but its own twist and the CG, so the CG belongs where the pitching moment is zero at
// cl_design. That margin (LL_SM = cm at zero lift / cl_design) is the wing's; its distance counts from the design's neutral point (np_shift,
// np_flex: the VLM's; trim_shift: what its zero-trim CG differs by). FF_WASHOUT: the bell washout whose zero-trim margin is target_sm (without load_shape).
FF_DX  = FREE ? np_shift + np_flex + trim_shift : 0;
LL_AW  = !FREE || LS_ON ? [] : gauss(LL_M, [for (th = LL_TH) let(y = LL_B/2*cos(th), u = max(0, y - bw)/S)
           -ll_mu(th)*sin(th)*(prandtl_twist_k[0]*u + prandtl_twist_k[1]*u*u + prandtl_twist_k[2]*u*u*u)*PI/180]);     // the loading of 1 deg of washout
LL_CLMAX_ETA = let(m = max([for (q = LL_G) q[4]])) [for (q = LL_G) if (q[4] == m) q[0]/(LL_B/2)][0];

// section pitching moment (root -> tip blend), weighted by c^2 over wing and body strips;
// a positive Cm_ac (reflex) shifts the trimmed bell CG forward by Cm_ac/cl_design * MAC
function cm_sec(s) = af_blend(s, function(i) airfoils[i][3]);
CM_AC   = (2*sumv([for (s = AERO_S) cm_sec(s)*chord(s)*chord(s)*AERO_DS]) + 2*sumv([for (z = B_YS) b_cm(z)*b_c(z)*b_c(z)*B_DY]))
          /(2*sumv([for (s = AERO_S) chord(s)*chord(s)*AERO_DS]) + 2*sumv([for (z = B_YS) b_c(z)*b_c(z)*B_DY]));
CG_BELL = BELL_NUM/BELL_DEN - (CM_AC/cl_design)*MAC;
// design values from the lifting line (actual washout, sweep, chord, alpha0)
NP      = LL_NP;
CG      = LL_CG;
SM_PCT  = (NP - CG)/MAC*100;

// wing sections as [s0, s1]: root | mid | flap | tip, root | flap | tip, root | outer, or the whole panel
// several mass points [m, X] as one
function mpt_sum(L) = let(m = sumv([for (q = L) q[0]])) [m, m > 0 ? sumv([for (q = L) q[0]*q[1]])/m : 0];
WSEC = one_sec ? [[0, S]] : two_sec ? [[0, s2], [s2, S]] : concat([[0, s1]], [for (k = [0:1:MIDN - 1]) [mid_s(k), mid_s(k + 1)]], [[s2, s3], [s3, S]]);
NWS   = len(WSEC);
// hinge mass point (station): middle of the flap section, or of the elevon
HINGE_MID_S = !FREE && (flaperon || EL_N > 2) ? sumv(HS_SS)/HS_N : two_sec ? (EL_S0 + EL_S1)/2 : (s2 + s3)/2;
ITEMS = concat(
  [for (e = two_sec
        ? [each one_sec ? [sec_est(WINGF, 0, S, 9, 0.41, HOLES_FLAP)]
                        : [sec_est(sec_face(0) ? WINGF : FOIL, 0, s2, 4, 0.42, HOLES_ROOT), sec_est(WINGF, s2, S, 5, 0.40, HOLES_FLAP)],
           FREE ? [0, 0] : sec_est(ELEVON, EL_S0, EL_S1, 1, 0.86, nose = false)]
        : concat([sec_est(sec_face(0) ? WINGF : FOIL, 0,  s1, 4, 0.42, HOLES_ROOT)],
                 [for (k = [0:1:MIDN - 1]) sec_est(sec_face(k + 1) ? WINGF : FOIL, mid_s(k), mid_s(k + 1), 4, 0.42, HOLES_MIDS[k])],
                 [sec_est(WINGF, s2, s3, 5, 0.40, HOLES_FLAP),
                  sec_est(FOIL, s3, S,  2, 0.42, HOLES_TIP),
                  // control surfaces: elevon (+ flaperon) in one item
                  FREE ? [0, 0] : let(el = sec_est(ELEVON, EL_S0, EL_S1, 1, 0.86, nose = false),
                      fp = flaperon ? sec_est(ELEVON, FP_S0, FP_S1, 1, 0.86, nose = false) : [0, 0])
                    [el[0] + fp[0], (el[0]*el[1] + fp[0]*fp[1])/(el[0] + fp[0])]])) [2*e[0], e[1]]],
  [body_est()],
  [spar_est(0, main_spar_gpm),
   spar_est(1, rear_spar_gpm),
   [JOINER_M + joiner_extra_mass, (JOINER_X0 + JOINER_X1)/2],   // joiner (PLA), glue, 4 M2 screws
   [MOUNT_MASS + FIN_M + FG_M + CONE_EST[0], (MOUNT_MASS*CONE_X1 + FIN_M*FIN_XAC + FG_M*(FIN_XE + FIN_XTE)/2 + CONE_EST[0]*CONE_EST[1])/(MOUNT_MASS + FIN_M + FG_M + CONE_EST[0])],   // tail cone, motor mount, fin
   mpt_sum(concat(FS ? [[2*fs_mount_m(), FS_X]] : [],     // (fuselage) servo cradles
                  WS ? [[2*servo_box_mass, servo_cell()[0]]] : [])),   // (wing) servo boxes, covers, horns, pushrods
   [2*hs_mass(), hinge_x_mm(HINGE_MID_S)],               // printed TPU hinges
   [motor_mass, CONE_X1 + mount_t + 18],
   // (free flight: no receiver, flight controller or servo wiring; with a motor the ESC and, in the receiver's place, a motor timer)
   [FREE && !motor ? 0 : esc_mass, esc_x], [FREE && !motor ? 0 : rx_mass, rx_x], [FREE ? 0 : fc_mass, fc_x], [FREE && !motor ? 0 : wiring_mass, (esc_x + fc_x)/2],
   mpt_sum(concat(FS ? [[2*FSV_MASS, FS_X]] : [], WS ? [[2*servo_mass, servo_cell()[0]]] : [])),   // servos
   [tail_ballast[0], tail_ballast[1]],                  // ballast (e.g. lead in the tail cone of a glider)
   [2*WL_M, WL_CG[0]]],                                  // winglets (winglet_root + winglet, both sides)
  drop_bay ? [DR_EST, [payload[0], payload[1]], RL_EST] : [],   // drop door; payload (dropped in flight); its release (0 g: none)
  cam_mount ? [[CAM_M + cam_mass, CAM_X + cam_size[1]/2]] : [],   // camera mount + camera
  extra_items);                                          // further equipment [g, X] (video, GPS ...)
// ITEMS indices for the VLM mass points (tools/vlm_wing.py): servo-side items, hinges, motor + mount, winglets
IT_SERVO = [NWS + 6, NWS + 13]; IT_HINGE = NWS + 7; IT_MOTOR = [NWS + 5, NWS + 8]; IT_WL = NWS + 15;
M_EMPTY = sumv([for (i = ITEMS) i[0]]);
MX      = sumv([for (i = ITEMS) i[0]*i[1]]);
X_BATT  = ((CG + FF_DX)*(M_EMPTY + battery_mass) - MX)/battery_mass;
AUW     = M_EMPTY + battery_mass;
WING_M  = sumv([for (i = [0:NWS]) ITEMS[i][0]]);       // root, mid, flap, tip (or root, outer), elevon

// ---------------------------------------------------------------------
//  Glide ratio estimate from the airfoil polar tables. The spanwise lift comes
//  from the lifting line, so every strip has its own cl and Reynolds number; cd(cl, Re) is read from the root and tip polars (log-Re
//  interpolation) and blended like the geometry. Induced drag: span efficiency
//  from the lifting line (ideal bell 2/3).
//  The fuselage strips add a thickness penalty, the tail cone its skin friction and the ring of its end
//  around the motor can its base drag.
// ---------------------------------------------------------------------
NU_AIR = 1.5e-5;
function pol_cd_j(P, j, cl) = lookup(cl, [for (k = [0:len(P[4]) - 1]) [P[4][k], P[5][j][k]]]);
function pol_cd(P, re, cl) =
  let(R = P[3], n = len(R), r = min(max(re, R[0]), R[n - 1]),
      j = max(0, min(n - 2, len([for (x = R) if (x <= r) 1]) - 1)),
      t = (ln(r) - ln(R[j]))/(ln(R[j + 1]) - ln(R[j])))
  lerp(pol_cd_j(P, j, cl), pol_cd_j(P, j + 1, cl), t);
function pol_clmax(P, re) = let(R = P[3]) lookup(re, [for (j = [0:len(R) - 1]) [R[j], P[6][j]]]);
function sec_cd(s, re, cl) = af_blend(s, function(i) pol_cd(airfoils[i][2], re, cl));
function sec_clmax(s, re) = af_blend(s, function(i) pol_clmax(airfoils[i][2], re));
function cd_tf(t) = 1 + 2*t + 60*pow(t, 4);
// wing strip at s: the polars are those of the unscaled airfoils; root / tip_thickness_scale thickens the section,
// so its profile drag gets the same thickness factor as the fuselage strips (1 for unscaled sections)
function wing_tf(s) = let(t = af_blend(s, function(i) airfoils[i][2][0])/100,
                          k = lerp(root_thickness_scale, tip_thickness_scale, clamp01(s/S)))
  cd_tf(t*k)/cd_tf(t);
function sec_cd_w(s, re, cl) = sec_cd(s, re, cl)*wing_tf(s);
function v_at(CL) = sqrt(2*(AUW/1000)*9.81/(1.225*(AREA/1e6)*CL));
// lifting-line loading at any CL: twist loading + additional loading (ll_al: above)
function ll_cl(q, CL) = q[4] + (ll_al(CL) - LL_ALPHA)*q[6];
// profile drag of a half-span strip q at CL (fuselage: thickness penalty of its section)
function ll_cdp(q, CL) =
  let(re = v_at(CL)*q[2]/1000/NU_AIR, cl = ll_cl(q, CL), t0 = polar_root[0]/100)
  q[0] < bw ? sec_cd(0, re, cl)*cd_tf(b_tr(q[0]))/cd_tf(t0) : sec_cd_w(q[0] - bw, re, cl);
function cdp_at(CL) = cd_rough*2*ll_int(function(q) ll_cdp(q, CL)*q[2])/AREA;
// trimmed flight at CL with the CG at xcg: root incidence and symmetric elevon deflection (rad,
// + TE down) from CL and zero pitching moment (lift loadings + airfoil cm_ac + flap cm)
function ll_mom(xcg, i) = 2*ll_int(function(q) q[i]*q[2]*(xcg - q[3]))/(AREA*MAC)        // nose-up +
  + (v_tail ? (i == 6 ? VEL_A : i == 7 ? VEL_0 : VEL_D)*(xcg - VEE_AC[0])/MAC : 0);
LL_CM0 = 2*ll_int(function(q) ll_cm(q[0])*q[2]*q[2])/(AREA*MAC);
LL_CMF = 2*ll_int(function(q) on_el(q[0]) ? ll_dcm(q[0])*q[2]*q[2] : 0)/(AREA*MAC);
CL_T = PI*AR*LL_AT[0] + VEL_0; CL_A = PI*AR*LL_AA[0] + VEL_A; CL_D = PI*AR*LL_AD[0] + VEL_D;
// (free flight: no elevon; the wing then flies at the one CL where the moment is zero, ff_cl)
function ll_trim(CL, xcg) = FREE ? [(CL - CL_T)/CL_A, 0] : let(mt = ll_mom(xcg, 7), ma = ll_mom(xcg, 6), md = ll_mom(xcg, 8) + LL_CMF,
                                det = CL_A*md - CL_D*ma)
  [((CL - CL_T)*md - CL_D*(-LL_CM0 - mt))/det, (CL_A*(-LL_CM0 - mt) - ma*(CL - CL_T))/det];
function ff_cl(xcg) = let(x = xcg - FF_DX, mt = ll_mom(x, 7), ma = ll_mom(x, 6)) ma >= 0 ? 0 : CL_T - CL_A*(LL_CM0 + mt)/ma;   // 0: unstable
FF_WASHOUT = !FREE ? 0 : LS_ON ? washout :
  let(x = NP - target_sm/100*MAC - trim_shift, CLw = PI*AR*LL_AW[0], ma = ll_mom(x, 6),
      clw = function(q) let(th = acos(min(1, q[0]/(LL_B/2)))) 4*LL_B*sumv([for (j = [0:LL_N - 1]) LL_AW[j]*sin((2*j + 1)*th)])/q[2],
      mw = 2*ll_int(function(q) clw(q)*q[2]*(x - q[3]))/(AREA*MAC))
  washout - (LL_CM0 + ll_mom(x, 7) + (cl_design - CL_T)/CL_A*ma)/(mw - CLw/CL_A*ma);
function ll_e_trim(CL, xcg) = let(t = ll_trim(CL, xcg), A = LL_AT + t[0]*LL_AA + t[1]*LL_AD)
  1/(1 + sumv([for (j = [1:LL_N - 1]) (2*j + 1)*pow(A[j]/A[0], 2)]));
function ld_trim(CL, xcg) =
  let(t = ll_trim(CL, xcg), e = ll_e_trim(CL, xcg), t0 = polar_root[0]/100,
      cdp = cd_rough*2*ll_int(function(q) let(cl = q[7] + t[0]*q[6] + t[1]*q[8], re = v_at(CL)*q[2]/1000/NU_AIR)
              (q[0] < bw ? sec_cd(0, re, cl)*cd_tf(b_tr(q[0]))/cd_tf(t0) : sec_cd_w(q[0] - bw, re, cl))*q[2])/AREA)
  CL/((v_tail ? pow(CL - vel_cl(t[0], t[1]), 2)/(PI*AR*e) + vel_cdi(t[0], t[1]) : CL*CL/(PI*AR*e)) + cdp + CD_BASE);
function cdi_at(CL) = v_tail ? let(al = ll_al(CL)) pow(CL - vel_cl(al), 2)/(PI*AR*ll_e(CL)) + vel_cdi(al) : CL*CL/(PI*AR*ll_e(CL));
// pod fin: both faces, laminar flat plate x 1.25 (transition allowance), NACA form factor, at the cruise Re
FIN_RE  = v_at(cl_design)*FIN_MAC/1000/NU_AIR;
CD_FIN  = FIN_ON ? cd_rough*2*1.25*1.328/sqrt(FIN_RE)*(1 + 2*FN_T + 60*pow(FN_T, 4))*(v_tail ? 2*(VEE_SP + VEE_SI) : FIN_S)/AREA : 0;   // (V-tail: both panels)
BASE_A  = motor ? PI*pow(cone_d/2, 2) - PI*14*14 : PI*pow(tail_tip_d/2, 2);   // cone end minus the motor (28 mm) behind it; glider: the blunt tip's flat end
CONE_RE = v_at(cl_design)*(CONE_X2 - tail_x)/1000/NU_AIR;
CD_CONE = cd_rough*1.25*1.328/sqrt(CONE_RE)*CONE_EST[2]/AREA;   // tail cone wetted area, laminar plate x 1.25
// servo fairings (servo_bulge): two pods, frontal area ~ width x depth, faired (CD ~0.08 on the frontal area)
CD_SERVO = !FS && servo_diag && servo_bulge > 0 ? 2*0.08*(2*(SV_HDO + 0.8*sqrt(2)))*(servo_bulge + plug_t)/AREA : 0;
// winglets beyond the tip station (stub, bend, winglet; both sides): wetted area, laminar plate x 1.25, NACA form
// factor of the winglet section, at the cruise Re of their mean chord
WL_RE   = v_at(cl_design)*max(1, WL_MAC)/1000/NU_AIR;
CD_WL   = winglet ? cd_rough*1.25*1.328/sqrt(WL_RE)*(1 + 2*winglet_t + 60*pow(winglet_t, 4))*2*WL_WET/AREA : 0;
CD_BASE = 0.1*max(0, BASE_A)/AREA + CD_FIN + CD_CONE + CD_SERVO + CD_WL;     // base drag + fin + tail cone + servo fairings + winglets
function ld_at(CL) = CL/(cdi_at(CL) + cdp_at(CL) + CD_BASE);
// cl / cl_max of every half-span strip at CL: [ratio, eta]
function ll_stall(CL) = [for (q = LL_G) let(re = v_at(CL)*q[2]/1000/NU_AIR)
                          [ll_cl(q, CL)/sec_clmax(max(0, q[0] - bw), re), q[0]/(LL_B/2)]];
function cl_margin(CL) = max([for (p = ll_stall(CL)) p[0]]);
V_CRUISE = v_at(cl_design);
RE_MAC   = V_CRUISE*(MAC/1000)/NU_AIR;
CDI_EST  = cdi_at(cl_design);
CDP_EST  = cdp_at(cl_design);
LD_EST   = ld_at(cl_design);
LD_SCAN  = [for (c = [0.2:0.02:0.8]) [c, ld_at(c)]];
LD_BEST  = let(m = max([for (q = LD_SCAN) q[1]])) [for (q = LD_SCAN) if (q[1] == m) q][0];
// aerodynamic twist added by the airfoil mix: tip alpha0 above the root's adds washout
WASHOUT_AERO = twist_fl(S) - twist_fl(0) + (polar_tip[2] - polar_root[2]);   // (geometric tip twist: the washout, or what load_shape gives)

// ---------------------------------------------------------------------
//  Longitudinal stability
//  * lift slope (lifting line) and pitch
//    stiffness Cm_alpha = -CL_alpha * SM
//  * static margin at the zero-trim CG (design cm_ac) and with the polar cm_ac
//  * as built: CG with the battery clamped into its bay
//  * at target_sm: CG, battery position and elevon trim (thin-airfoil flap
//    effectiveness tau(cf/c) over the elevon strips, lift increment at 45 % of
//    the local chord, moment about the CG); negative = trailing edge up
//  * stall: CL at which the first strip reaches its cl_max, and where
// ---------------------------------------------------------------------
CLA     = LL_CLA;                                             // lifting-line lift slope, per rad
CMA     = -CLA*SM_PCT/100;
CM_AC_POLAR = (2*sumv([for (s = AERO_S) af_blend(s, function(i) airfoils[i][2][1])*chord(s)*chord(s)*AERO_DS])
               + 2*sumv([for (z = B_YS) (polar_root[1] + b_cm(z) - cm_ac_root)*b_c(z)*b_c(z)*B_DY]))
              /(2*sumv([for (s = AERO_S) chord(s)*chord(s)*AERO_DS]) + 2*sumv([for (z = B_YS) b_c(z)*b_c(z)*B_DY]));
CG_POLAR = CG + ((CM_AC - CM_AC_POLAR)/cl_design)*MAC;
SM_POLAR = (NP - CG_POLAR)/MAC*100;
BAY_XF  = bisect(function(X) min(min(cav_a(X), hatch_ho(X)) - battery_size[1]/2 - 1, cav_h(X, battery_size[1]/2) - battery_size[2] - 1), CAV_X0, hatch_x[1], true, 18);   // slot and cavity fit the battery from here
BAY     = [BAY_XF + battery_size[0]/2, min(JOINER_X0, drop_bay ? DR_X0 - 4 : 1e4) - 2 - battery_size[0]/2];   // battery centre range (cavity front .. main joiner)
CG_TGT  = FREE ? CG + FF_DX : NP + np_shift - target_sm/100*MAC;   // (free flight: the zero-trim CG; np_shift: the VLM's neutral point lies that far aft)
// as built: battery_pos "auto" = as close to the zero-trim position as the bay allows; "target" = as close to the
// target_sm position; "front" / "aft" = that end of the bay; a number = that X
X_BATT_BUILT = battery_pos == "front" ? BAY[0] : battery_pos == "aft" ? BAY[1] : is_num(battery_pos) ? battery_pos
             : battery_pos == "target" ? min(max((CG_TGT*AUW - MX)/battery_mass, BAY[0]), BAY[1])
             : min(max(X_BATT, BAY[0]), BAY[1]);
CG_BUILT = (MX + battery_mass*X_BATT_BUILT)/AUW;
// the neutral point the design balances on: the lifting line's moved aft by np_shift (the VLM's, tools/vlm_wing.py);
// the as-built margin on it is the one comparable with target_sm (CG_TGT is placed on it too)
NP_EFF   = NP + np_shift + np_flex;
SM_BUILT = (NP_EFF - CG_BUILT)/MAC*100;
SM_TGT   = FREE ? (NP_EFF - CG_TGT)/MAC*100 : target_sm;                 // margin at CG_TGT (free flight: what the washout gives)
SM_BUILT_LL = (NP - CG_BUILT)/MAC*100;                   // ... on the lifting line's own neutral point
// elevon strips (both sides): [tau, chord, width, x of the lift increment]
EL_STRIPS = FREE ? [] : [for (i = [0:15]) let(s = lerp(EL_S0, EL_S1, (i + 0.5)/16), c = chord(s), cf = xte(s) - hinge_x_mm(s),
                                   th = acos(max(-1, min(1, 2*cf/c - 1))), tau = 1 - (th*PI/180 - sin(th))/PI)
             [tau, c, 2*(EL_S1 - EL_S0)/16, xle(s) + 0.45*c]];
function cm_de(cg) = -LL_CLAW*sumv([for (q = EL_STRIPS) q[0]*q[1]*q[2]*(q[3] - cg)])/(AREA*MAC)*PI/180;   // per deg
CL_DE   = LL_CLAW*sumv([for (q = EL_STRIPS) q[0]*q[1]*q[2]])/AREA*PI/180;                                // per deg
// flaperon strips (both sides, symmetric deflection as a camber flap): lift and moment per deg; the elevon that
// trims one degree of flaperon at the CG cg
FP_STRIPS = !flaperon ? [] : [for (i = [0:15]) let(s = lerp(FP_S0, FP_S1, (i + 0.5)/16), c = chord(s), cf = xte(s) - hinge_x_mm(s),
                                   th = acos(max(-1, min(1, 2*cf/c - 1))), tau = 1 - (th*PI/180 - sin(th))/PI)
             [tau, c, 2*(FP_S1 - FP_S0)/16, xle(s) + 0.45*c, cf]];
function cm_df(cg) = -LL_CLAW*sumv([for (q = FP_STRIPS) q[0]*q[1]*q[2]*(q[3] - cg)])/(AREA*MAC)*PI/180;  // per deg
CL_DF   = LL_CLAW*sumv([for (q = FP_STRIPS) q[0]*q[1]*q[2]])/AREA*PI/180;                                // per deg
FP_AREA = 2*sumv([for (q = FP_STRIPS) q[4]*q[2]/2]);                     // both flaperons aft of the axis (mm2)
EL_AREA = FREE ? 0 : 2*sumv([for (i = [0:15]) let(s = lerp(EL_S0, EL_S1, (i + 0.5)/16)) (xte(s) - hinge_x_mm(s))*(EL_S1 - EL_S0)/16]);
X_BATT_TGT = (CG_TGT*AUW - MX)/battery_mass;
DE_TRIM = ll_trim(cl_design, CG_TGT)[1]*180/PI;                   // deg, negative = TE up (lifting line)
DE_BUILT = ll_trim(cl_design, CG_BUILT)[1]*180/PI;                // elevon trim with the battery in its bay
DE_ZERO  = ll_trim(cl_design, CG)[1]*180/PI;                       // check: ~0 at the zero-trim CG
CL_BUILT = FREE ? ff_cl(CG_BUILT) : cl_design;                     // (free flight: the CL it flies at with the CG as built)
LD_BUILT = CL_BUILT <= 0.05 ? 0 : ld_trim(CL_BUILT, CG_BUILT);                           // trimmed L/D as built
LD_TGT   = ld_trim(cl_design, CG_TGT);
LD_BUILT_BEST = let(sc = [for (c = [0.3:0.02:0.8]) [c, ld_trim(c, CG_BUILT)]], m = max([for (q = sc) q[1]])) [for (q = sc) if (q[1] == m) q][0];
// stall: lowest CL at which a strip reaches its cl_max (scan), and the eta of that strip
function stall_eta(CL) = let(m = ll_stall(CL), mx = max([for (p = m) p[0]])) [for (p = m) if (p[0] == mx) p[1]][0];
CL_STALL = let(cs = [for (c = [0.3:0.02:1.6]) if (cl_margin(c) >= 1) c]) len(cs) > 0 ? cs[0] : 1.6;
ETA_STALL = stall_eta(CL_STALL);

// =====================================================================
//  Stability derivatives (stability axes, per rad; p, q, r non-dimensional
//  with b/2V, c/2V). Strip theory on the lifting-line loading:
//  * Cl_beta: sweep  -(4 tan(sweep)/(S b)) int cl c y dy  (upper bound),
//             dihedral -(2 a Gamma/(S b)) int_wing c y dy  (dihedral: estimate only)
//  * Cl_p = -(4 a_p/(S b^2)) int c y^2,  a_p = a*AR/(AR + 4) (antisymmetric loading)
//  * Cl_r = (8/(S b^2)) int cl c y^2
//  * Cn_beta: wing (DATCOM, CL^2 term with sweep and SM) + lifting body / pod side area
//  * Cn_r = -(8/(S b^2)) int (cd + cl alpha_i) c y^2
//  * Cn_p = -(4/(S b^2)) int c y^2 (cl - a alpha_i)   (rotation of the lift vector)
//  * elevons (antisymmetric, roll right): Cl_da = (2 a_p/(S b)) int tau c y,
//    Cn_da = -(2 a/(S b)) int tau c alpha_i y: upwash at the elevons (bell outboard
//    of eta ~ 0.7) tilts the extra lift forward -> proverse yaw
//  * yaw in a steady roll: Cn_da + Cn_p * p, p = -Cl_da/Cl_p (per rad elevon)
//  * spiral: Cl_beta Cn_r - Cn_beta Cl_r > 0 is stable
//  * pitch damping Cm_q = -(4 a/(S c^2)) int c (x_c4 - x_cg)^2
// =====================================================================
dihedral_est = dihedral;              // deg (geometry has none)
ST_S  = AREA; ST_B = LL_B; ST_AP = LL_A2*AR/(AR + 4);
ST_CLB_SW = -(4*tan(SWEEP_EFF)/(ST_S*ST_B))*ll_int(function(q) q[4]*q[2]*q[0]);
ST_CLB_DH = -(2*LL_A2*dihedral_est*PI/180/(ST_S*ST_B))*ll_int(function(q) q[0] >= bw ? q[2]*q[0] : 0);
// vertical surfaces: the pod fin and / or the two winglets as one equivalent surface (lift slope x area VT_AS,
// its centre VT_XAC, VT_ZAC; exact for either alone), arm from the target CG, height above the wing plane;
// sidewash factor 1
VT_AS  = FIN_A*FIN_S + 2*WL_A*WL_SV;
VT_S   = FIN_S + 2*WL_SV;
VT_A   = VT_S > 0 ? VT_AS/VT_S : 0;
VT_XAC = VT_AS > 0 ? (FIN_A*FIN_S*FIN_XAC + 2*WL_A*WL_SV*WL_XAC)/VT_AS : FIN_XAC;
VT_ZAC = VT_AS > 0 ? (FIN_A*FIN_S*FIN_ZAC + 2*WL_A*WL_SV*WL_ZAC)/VT_AS : FIN_ZAC;
ST_LF = VT_XAC - CG_TGT; ST_ZF = VT_ZAC - wing_z;
ST_CLB_F = -VT_AS*ST_ZF/(ST_S*ST_B);
ST_CLB = ST_CLB_SW + ST_CLB_DH + ST_CLB_F;
ST_CLP = -(4*ST_AP/(ST_S*ST_B*ST_B))*ll_int(function(q) q[2]*q[0]*q[0]);
ST_CLR = (8/(ST_S*ST_B*ST_B))*ll_int(function(q) q[4]*q[2]*q[0]*q[0]) + 2*VT_AS*ST_LF*ST_ZF/(ST_S*ST_B*ST_B);
// body side area (lifting body + pod) for its destabilising Cn_beta (DATCOM K_N ~ 0.0012 /deg)
ST_SIDE = sumv([for (i = [0:40]) let(X = lerp(X_NOSE, tail_x, (i + 0.5)/41)) (b_up(X, 0) - b_lo(X, 0))*(tail_x - X_NOSE)/41]);
ST_XBAR = LL_SM/100;
ST_CNB_W = cl_design*cl_design*(1/(4*PI*AR) - tan(SWEEP_EFF)/(PI*AR*(AR + 4*cos(SWEEP_EFF)))
           *(cos(SWEEP_EFF) - AR/2 - AR*AR/(8*cos(SWEEP_EFF)) + 6*ST_XBAR*sin(SWEEP_EFF)/AR));
ST_CNB_B = -0.0012*180/PI*(ST_SIDE/ST_S)*((tail_x - X_NOSE)/ST_B);
ST_CNB_F = VT_AS*ST_LF/(ST_S*ST_B);
ST_CNB = ST_CNB_W + ST_CNB_B + ST_CNB_F;
function ll_cd(q) = cd_rough*ll_cdp(q, cl_design);
ST_CNR = -(8/(ST_S*ST_B*ST_B))*ll_int(function(q) (ll_cd(q) + q[4]*q[5])*q[2]*q[0]*q[0]) - 2*VT_AS*ST_LF*ST_LF/(ST_S*ST_B*ST_B);
ST_CNP = -(4/(ST_S*ST_B*ST_B))*ll_int(function(q) q[2]*q[0]*q[0]*(q[4] - LL_A2*q[5]));
ST_CLDA = (2*ST_AP/(ST_S*ST_B))*ll_int(function(q) on_el(q[0]) ? ll_tau(q[0])*q[2]*q[0] : 0);
ST_CNDA = -(2*LL_A2/(ST_S*ST_B))*ll_int(function(q) on_el(q[0]) ? ll_tau(q[0])*q[2]*q[5]*q[0] : 0);
ST_PHAT = -ST_CLDA/ST_CLP;                                    // steady roll rate per rad elevon
ST_CN_ROLL = ST_CNDA + ST_CNP*ST_PHAT;                        // > 0: proverse (yaws into the roll)
ST_SPIRAL = ST_CLB*ST_CNR - ST_CNB*ST_CLR;
ST_CMQ = -(4*LL_A2/(ST_S*MAC*MAC))*ll_int(function(q) q[2]*pow(q[3] - LL_CG, 2)) - (v_tail ? 2*VEL_K*pow(cos(vt_dihedral)*(VEE_AC[0] - LL_CG)/MAC, 2) : 0);
ST_CMA = -LL_CLA*LL_SM/100;
