// =====================================================================
//  Airfoil stations, swept elliptic planform, Prandtl washout, sections, panel frame
// =====================================================================

// airfoil stations (see the design): upper / lower lookup tables per station
assert(len(airfoils) >= 2, "airfoils needs at least two stations (u = 0 and u = 1)");
AF_N = len(airfoils);
AF_U = [for (a = airfoils) [for (p = a[1]) [p[0], p[1]]]];
AF_L = [for (a = airfoils) [for (p = a[1]) [p[0], p[2]]]];
// segment [i, t] of the station list at panel station s, and a blend of f(i) between its stations
function af_seg(s) = let(u = clamp01(s/S), i = max(0, min(AF_N - 2, len([for (a = airfoils) if (a[0] <= u) 1]) - 1)))
  [i, clamp01((u - airfoils[i][0])/(airfoils[i + 1][0] - airfoils[i][0]))];
function af_blend(s, f) = let(q = af_seg(s)) lerp(f(q[0]), f(q[0] + 1), q[1]);
polar_root = airfoils[0][2];         polar_tip = airfoils[AF_N - 1][2];
cm_ac_root = airfoils[0][3];         cm_ac_tip = airfoils[AF_N - 1][3];


// ---------------------------------------------------------------------
//  Swept elliptic planform & Prandtl (1933) bell washout distribution
// ---------------------------------------------------------------------
// Station tables (the design; empty = the plain swept ellipse and Prandtl polynomial), each [[u = s/S, value], ...]
// blended C1 (spline): chord_stations multiplies the elliptic chord, sweep_stations moves the quarter-chord line
// aft (mm) off the straight swept line (u = 0 stays at 0: a curved, bird-like c/4 line), twist_stations adds twist
// (deg, nose-down +) to the Prandtl polynomial. The straight main spar line x_ax stays the twist axis.
SW_T = len(sweep_stations) == 0 ? [] : concat(sweep_stations[0][0] > 0 ? [[0, 0]] : [], sweep_stations);
function chord_k(s)  = spline(chord_stations, s/S, 1);
function sweep_dx(s) = spline(SW_T, s/S, 0);
function twist_dt(s) = spline(twist_stations, s/S, 0);
ETA0 = bw / (span/2);
function eta_span(s)   = clamp01((bw + s) / (span/2));
function tip_cap_t(s)  = TCAP > 0 ? clamp01((s - (S - TCAP)) / TCAP) : 0;
// (winglet: the ellipse runs on beyond the tip station, C-infinity, into the winglet stub)
function chord_ell(s)  =
  let(e = winglet ? (bw + s)/(span/2) : eta_span(s),
      num = sqrt(max(0.01, 1 - pow(ell_fill*e, 2))),
      den = sqrt(1 - pow(ell_fill*ETA0, 2)))
  root_chord * min(1, num/den) * chord_k(s);
// C1-smooth elliptic chord + closing-cap reduction (all overhangs <= 42 deg, zero kink)
function chord_b(s) = let(t = tip_cap_t(s)) chord_ell(s) - 14*t*t;
// Main spar line (the twist axis): 100% straight up to the tip cap, then sweeps +3 mm C1-smoothly inside the cap
// to keep LE and TE print overhangs balanced and <= 42 deg. The quarter-chord line is this line moved by sweep_dx.
function x_ax(s)  = let(t = tip_cap_t(s)) root_chord*main_spar_pos/100 + s*tan(sweep) + 3*t*t;
function x_c4(s)  = x_ax(s) + sweep_dx(s);
function xle_b(s) = x_c4(s) - chord_b(s)*main_spar_pos/100;      // base wing (without the root fairing)
function xte_b(s) = xle_b(s) + chord_b(s);
// Root fairing over root_fillet: the fuselage meets the root face with planform slopes body_root_slope
// (LE) and 0 (TE, the straight base line); the swept wing has FL_M. LE: the base LE moved forward by
// E (1 - u)^3, E = (body_root_slope - FL_M[0]) root_fillet/3; TE: moved by -FL_M[1] root_fillet u (1 - u)^3
// (stays at tail_x at the face). Both slopes match the fuselage at u = 0 (C1 outline, and with them the
// chord slope and the thickness) and blend C2 into the wing at u = 1. The LE slope falls monotonically
// from body_root_slope (<= 1: the root section, printed on its root face, has <= 45 deg overhangs).
FL_M = [(xle_b(0.5) - xle_b(0))/0.5, (xte_b(0.5) - xte_b(0))/0.5];
function fil_u(s)  = root_fillet > 0 ? clamp01(s/root_fillet) : 1;
function fil_le(s) = let(u = fil_u(s)) (body_root_slope - FL_M[0])*root_fillet/3*pow(1 - u, 3);
function fil_te(s) = let(u = fil_u(s)) -FL_M[1]*root_fillet*u*pow(1 - u, 3);
function xle(s)   = xle_b(s) - fil_le(s);
function xte(s)   = xte_b(s) + fil_te(s);
function chord(s) = xte(s) - xle(s);
// steepest planform slope of the LE and the TE along the panel (|dx/ds|; the vase sections print along the span:
// <= 1 keeps their overhangs <= 45 deg)
PF_SLOPE = let(ss = [for (s = [0:2:S - 2]) s])
  [max([for (s = ss) abs(xle(s + 2) - xle(s))/2]), max([for (s = ss) abs(xte(s + 2) - xte(s))/2])];
// twist axis: the straight main spar line x_ax (at main_spar_pos of the base chord); its chord fraction
function piv_f(s) = (x_ax(s) - xle(s))/chord(s)*100;
// Prandtl bell washout twist (deg, nose-down positive), about the main spar
function twist(s) =
  let(u = winglet ? max(0, s/S) : clamp01(s/S))     // (winglet: the polynomial runs on into the stub)
  washout*(prandtl_twist_k[0]*u + prandtl_twist_k[1]*u*u + prandtl_twist_k[2]*u*u*u) + twist_dt(s);
// Thickness tapers C1-smoothly to a closed knife edge over the final 18 mm of the wingtip
function tip_close_k(s) = winglet ? 1 :
  let(u = clamp01((s - (S - 18))/18))
  0.04 + 0.96*(1 - u*u);
function tsc(s) = lerp(root_thickness_scale, tip_thickness_scale, clamp01(s/S)) * tip_close_k(s);

// airfoil (x, y in % chord), blended between the stations
function fu(x, s) = af_blend(s, function(i) lookup(x, AF_U[i]));
function fl(x, s) = af_blend(s, function(i) lookup(x, AF_L[i]));
function fc(x, s) = (fu(x, s) + fl(x, s))/2;
// TE gap: +-te/2 * x/c added to upper/lower surface (0 at the LE, te at the TE)
function te_n(x, s) = te_thickness/2*100/chord(s)*clamp01(x/100);
function yu(x, s) = fc(x, s) + tsc(s)*(fu(x, s) - fc(x, s)) + te_n(x, s);
function yl(x, s) = fc(x, s) + tsc(s)*(fl(x, s) - fc(x, s)) - te_n(x, s);
function thick(x, s) = chord(s)*(yu(x, s) - yl(x, s))/100;     // mm
function mm2n(mm, s) = mm*100/chord(s);

// normalised (%) -> panel 3D, twisted about the main spar point
function to3d(p, s) =
  let(c  = chord(s), th = twist(s),
      fp = piv_f(s), px = xle(s) + c*fp/100, py = c*fc(fp, s)/100,
      dx = xle(s) + c*p[0]/100 - px,     dy = c*p[1]/100 - py)
  [px + dx*cos(th) - dy*sin(th), py + dx*sin(th) + dy*cos(th), s];
function ring3d(r, s) = [for (p = r) to3d(p, s)];

// Airfoil surfaces eroded by dn (% chord, exact Minkowski erosion of y(x)): upper / lower surface at x; the
// first x where the eroded section opens (find_x0, from the LE) and the last where it is still thicker than min_dn
// (find_x1, toward the TE)
function yu_in(x, s, dn) = min([for (q = ERODE_A) let(xt = x - dn*q[0]) if (xt >= 0 && xt <= 100) yu(xt, s) - dn*q[1]]);
function yl_in(x, s, dn) = max([for (q = ERODE_A) let(xt = x - dn*q[0]) if (xt >= 0 && xt <= 100) yl(xt, s) + dn*q[1]]);
function find_x0(s, dn, lo, hi, it = 11) =
  it == 0 ? hi :
  let(mid = (lo + hi)/2)
  (yu_in(mid, s, dn) > yl_in(mid, s, dn)) ? find_x0(s, dn, lo, mid, it - 1) : find_x0(s, dn, mid, hi, it - 1);
function find_x1(s, dn, lo, hi, min_dn = 1e-3, it = 11) =
  it == 0 ? lo :
  let(mid = (lo + hi)/2)
  (yu_in(mid, s, dn) - yl_in(mid, s, dn) > min_dn) ? find_x1(s, dn, mid, hi, min_dn, it - 1)
                                                   : find_x1(s, dn, lo, mid, min_dn, it - 1);

// Panel point on a surface (camber/upper/lower: 0/1/-1) at panel x, station s
// (inverts the twist rotation of to3d by fixed-point iteration on the chord fraction).
function surf_y_n(f, s, k) = k == 0 ? fc(f, s) : (k > 0 ? yu(f, s) : yl(f, s));
function x2f(x, s, k, f = undef, it = 4) =
  let(f0 = is_undef(f) ? (x - xle(s))/chord(s)*100 : f)
  it == 0 ? f0 : x2f(x, s, k, f0 + (x - to3d([f0, surf_y_n(f0, s, k)], s)[0])*100/chord(s), it - 1);
function surf_pt(x, s, k) = let(f = x2f(x, s, k)) to3d([f, surf_y_n(f, s, k)], s);

// ---------------------------------------------------------------------
//  Section contours (all counter-clockwise, constant point count per s)
// ---------------------------------------------------------------------
XS = [for (i = [0:N]) 50*(1 - cos(180*i/N))];      // cosine spacing 0..100
XB = [for (i = [0:N]) -2 + 104*i/N];                // band/pocket spacing

function foil_ring(s) = concat(
  [for (i = [N:-1:0]) [XS[i], yu(XS[i], s)]],
  [for (i = [1:N])    [XS[i], yl(XS[i], s)]]);     // blunt TE: own lower TE point

// camber-line band: slits stop here so every layer stays one closed loop
function band_ring(s) = let(h = mm2n(bridge_h/2, s)) concat(
  [for (i = [N:-1:0]) [XB[i], fc(XB[i], s) + h]],
  [for (i = [0:N])    [XB[i], fc(XB[i], s) - h]]);

// servo bay cutter: everything below (upper skin - ceiling)
function pocket_ring(s) = let(c = mm2n(servo_ceiling, s)) concat(
  [for (i = [N:-1:0]) [XB[i], yu(XB[i], s) - c]],
  [for (i = [0:N])    [XB[i], yl(XB[i], s) - 40]]);

// panel frame (left panel, x chord, y thickness, z span) -> aircraft frame
M_LEFT = [[1, 0, 0, 0], [0, 0, -1, -bw], [0, 1, 0, wing_z], [0, 0, 0, 1]];
