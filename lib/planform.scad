// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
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
// Twist (deg, nose-down positive), about the main spar: the Prandtl bell washout polynomial, or - with load_shape - the
// twist that gives that spanwise load (below); plus twist_stations. twist_fl is the wing in flight (1 g at cl_design):
// what the aerodynamics see. The wing is built with twist = twist_fl - the elastic twist it takes under that load
// (elastic_twist, tools/loaded_shape.py --apply; [] = a rigid wing, both the same).
function twist_fl(s) = (LS_ON ? ls_twist(s) :
  let(u = winglet ? max(0, s/S) : clamp01(s/S))     // (winglet: the polynomial runs on into the stub)
  washout*(prandtl_twist_k[0]*u + prandtl_twist_k[1]*u*u + prandtl_twist_k[2]*u*u*u)) + twist_dt(s);
function el_tw(s) = len(elastic_twist) == 0 ? 0 : lookup(min(1, (bw + max(0, s))/(span/2)), elastic_twist);
function twist(s) = twist_fl(s) - el_tw(s);
// sweep load correction (tools/sweep_correct.py --apply): [[eta = y/(b/2), deg], ...] the incidence (deg, + more lift) the
// vortex lattice's load at cl_design needs on top of the lifting line's - the centre and tip effects of the sweep the
// lifting line (a straight swept lifting line with cos(sweep) on the lift slope) misses; the lifting line adds it, the
// load design builds it into the twist. [] = none.
function sweep_corr_at(y) = len(sweep_corr) == 0 ? 0 : lookup(min(1, abs(y)/(span/2)), sweep_corr);
// ---------------------------------------------------------------------
// Load design. load_shape = [A3/A1, A5/A1, A7/A1, ...]: the spanwise lift (circulation) at cl_design as a Glauert sine
// series, Gamma(theta) ~ sin(theta) + sum A_n/A1 sin(n theta), y = b/2 cos(theta) - [] elliptic (least induced drag),
// [-1/3] the Prandtl bell (1 - eta^2)^1.5, between and beyond: any symmetric load. The twist follows from the lifting
// line (lib/estimate.scad's: the same lift slope LL_A2, chord and airfoil alpha0) solved for the twist instead of the
// load: at every station, with mu = a c/(4 b),
//   sum A_n sin(n theta) (mu n + sin(theta)) = mu sin(theta) (alpha - (twist + alpha0)),
// twist 0 at the root face (alpha follows). Closed form, planform only (no table: the twist is needed by all the geometry
// before the estimate is included). The fuselage's lifting body (no twist of its own) and its area are approximated by
// the root chord over |y| < bw: the lifting line then gives the load actually built (report: LL_A, the realised
// A_n/A1), within a few % of the target.
LS_ON  = len(load_shape) > 0;
LS_A2  = 2*PI*0.92*cos(sweep);                                   // = LL_A2 (sweep_stations: the straight sweep)
LS_AREA = 2*sumv([for (j = [0:79]) chord((j + 0.5)*S/80)*S/80]) + 2*bw*chord(0);
LS_A1  = cl_design*LS_AREA/(PI*span*span);                       // A1 = CL/(pi AR)
LS_AN  = concat([1], load_shape);                                // A_n/A1, n = 1, 3, 5, ...
function ls_h(s) = let(y = min(bw + s, span/2*cos(4.5)), th = acos(y/(span/2)), ss = min(s, y - bw),
                       mu = LS_A2*chord(ss)/(4*span),
                       ma = LS_A1*sumv([for (j = [0:len(LS_AN) - 1]) let(n = 2*j + 1) LS_AN[j]*sin(n*th)*(mu*n + sin(th))]))
  af_blend(ss, function(i) airfoils[i][2][2]) + ma/(mu*sin(th))*180/PI - sweep_corr_at(y);     // = alpha - twist (deg)
function ls_twist(s) = ls_h(0) - ls_h(s);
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

// ---------------------------------------------------------------------
// Rib stop along an upright wall (the nose-box aft wall, a spar tube's webs, the hinge face): the rib-free zone round the
// wall line x = fx(s) (panel 3D) is WALL_K wide per mm away from the nearer skin, g0 at the skins (the gap that keeps the
// rib's end line on the wall's and the layer one loop), up to g0 + WALL_K x (distance to the skin) at y = fm(s) (default:
// mid-depth). A rib slit that leaves the wall in the print then starts as a short piece at the skins and grows inward by
// at most (its sideways speed / WALL_K) per layer - a rib stopped by a wall of constant width would stand there over
// nothing at its full height in its first layer. side: 0 both sides, 1 only aft (x >= the wall), -1 only ahead.
WALL_K = 0.8;
// the 3D y of the upper (up = 1) / lower skin at the panel 3D x (twist: the normalised x found by two corrections)
function skin3d(x, s, up) = let(c = chord(s), f = function(xn) up > 0 ? yu(xn, s) : yl(xn, s),
                               cl = function(v) min(100, max(0, v)),
                               x0 = cl((x - xle(s))/c*100), p0 = to3d([x0, f(x0)], s),
                               x1 = cl(x0 + (x - p0[0])/c*100), p1 = to3d([x1, f(x1)], s),
                               x2 = cl(x1 + (x - p1[0])/c*100))
  to3d([x2, f(x2)], s)[1];
// the zone's section (counter-clockwise): side 1 = the wall and everything aft of it, -1 = ahead, 0 = round the wall
// (the widest part is flat over +-bridge_h about fm: a pointed tip there, where the camber-line bridge crosses the ribs,
// would cut a rib slit into a loose piece and a sliver in some layers)
function wall_ring(x, u, l, m, g0, side) =
  let(d = max(0, min(u - m, m - l)), h = min(bridge_h, d/2), w = g0 + WALL_K*(d - h))
  concat(side == 1 ? [[x + 300, l - 30], [x + 300, u + 30]]
                   : [[x + g0, l - 30], [x + g0, l], [x + w, m - h], [x + w, m + h], [x + g0, u], [x + g0, u + 30]],
         side == -1 ? [[x - 300, u + 30], [x - 300, l - 30]]
                    : [[x - g0, u + 30], [x - g0, u], [x - w, m + h], [x - w, m - h], [x - g0, l], [x - g0, l - 30]]);
module wall_stop(fx, za, zb, g0, fm = undef, side = 0) {
  n = max(2, ceil((zb - za)/4));
  loft([for (i = [0:n]) let(s = lerp(za, zb, i/n), x = fx(s), u = skin3d(x, s, 1), l = skin3d(x, s, -1),
                            m = is_undef(fm) ? (u + l)/2 : fm(s))
          [for (p = wall_ring(x, u, l, m, g0, side)) [p[0], p[1], s]]]);
}
