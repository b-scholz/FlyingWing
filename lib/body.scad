// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Fuselage parts body_nose and body_tail: the rib grid in the wall, the bores through the side
//  walls (spar, servo lead and torque rod channels, root-face caps, the torque rod bushing's seat),
//  the servo slot, the CG marker
// =====================================================================
//  Shape and cavity: fuselage.scad; hatch: hatch.scad; tail cone, motor mount and fin: tailcone.scad.
// =====================================================================
// ---------------------------------------------------------------------
//  Rib grid (body_ribs): vertical slits along the wing's diagonal grid, cut from
//  both skins to the mid-height band; no slits in the slit-free zones:
//    cavity zone   the cavity + a bridge: the webs in the wall run from the skin to it
//                  and fuse with the cavity line (the cavity closes forward as the nose thins; the
//                  webs ahead of it grow from the skins at the profile's slope),
//    channels      the spar rods (from the root face to the cavity: the rib ends cradle
//                  the rod) and the servo lead; each zone reaches the band and tapers
//                  out at rib_taper_angle on its forward (print-upper) side.
// ---------------------------------------------------------------------
function b_band_ring(X) = let(ye = b_ye(X) + 2, ys = [for (j = [0:OM]) ye*cos(180*j/OM)], m = [for (y = ys) b_mid(X, y)])
  concat([for (j = [0:OM]) [ys[j], m[j] + BR_B/2]], [for (j = [OM:-1:0]) [ys[j], m[j] - BR_B/2]]);
CZ_D = BR_B;                                               // slit-free margin around the cavity (webs fuse with its line)
// staggered rib joints (rib_stagger, as the wing: lib/ribs.scad): the band moves +-b_stg_a on alternate layers; half the local
// thickness x rib_stagger, at most what leaves both webs 2 lines long, and inside the cavity (where there is one) it stays
// 0.2 mm (+ the joint inset near body_split) inside its floor and ceiling - the webs there end at the cavity line anyway
// and 0 within 2 mm of the section's side tip (1:1 beyond): there the rib slits run close to the side skin and the strip
// outboard of a slit hangs on the bridge at the section's widest point - moved away from it, that strip would be cut off
function b_stg_a(X, y) = rib_stagger <= 0 ? 0 :
  let(yy = abs(y), t = b_up(X, yy) - b_lo(X, yy), m = b_mid(X, yy),
      a0 = min(rib_stagger*t/2, (t - BR_B)/2 - 2*body_lw, b_ye(X) - yy - 2),
      mg = 0.2 + (abs(X - body_split) < ledge_len + LG_I + 3 ? LG_I : 0),
      ac = X >= CAV_X0 && yy < cav_a(X) ? min(cav_ceil(X, yy) - m, m - cav_floor(X, yy)) - BR_B/2 - mg : 99)
  max(0, min(a0, ac));
// the rib-free zone round the cavity (d = its margin): the cavity's ring with its side ends bulged out to a flat over the
// band (on its mid line b_mid, as high as the band with its stagger), reached from the cavity's top and bottom corner at
// WALL_K per mm of height (lib/planform.scad wall_stop), so a rib slit that leaves the zone at a vertical side of the cavity
// as the layers go up starts at the corners, not at its full height, and passing the flat it ends on the band with no
// jump and no piece of slit left between the two (the band reaches past a shallow cavity's corner: the flat does too)
// (h: the band's half height with its stagger near the side; w: the bulge's reach; the side strip: the band, as high,
// from 2 mm inside the cavity's side out to the bulge's tip - the cavity's own corner may lie inside the staggered band)
function cz_h(X, a) = BR_B/2 + max([for (k = [-2:4]) b_stg_a(X, a + k)]) + 0.05;
function cz_w(X, a, t, b) = let(m = b_mid(X, a), h = cz_h(X, a)) max(0.3, WALL_K*max(abs(t - (m + h)), abs(m - h - b)));
function cav_zone_ring(X, d, i) = let(r = cav_ring(X, d, i), M = 36, a = r[0][0], m = b_mid(X, a), h = cz_h(X, a),
    wl = cz_w(X, a, r[M][1], r[M + 1][1]), wr = cz_w(X, a, r[0][1], r[2*M + 1][1]))
  concat([for (j = [0:M]) r[j]], [[-a - wl, m + h], [-a - wl, m - h]], [for (j = [M + 1:2*M + 1]) r[j]], [[a + wr, m - h], [a + wr, m + h]]);
function cav_side_strip(X, d, i, sg) = let(r = cav_ring(X, d, i), M = 36, a = r[0][0], h = cz_h(X, a), N = 12,
    w = sg > 0 ? cz_w(X, a, r[0][1], r[2*M + 1][1]) : cz_w(X, a, r[M][1], r[M + 1][1]),
    ys = [for (k = [0:N]) sg*(a - 2 + (w + 2)*k/N)])
  concat([for (y = ys) [y, b_mid(X, y) - h]], [for (k = [N:-1:0]) [ys[k], b_mid(X, ys[k]) + h]]);
module cav_zone_loft(xa, xb, d, tail) let(cs = x_seq(xa, xb, 3, CAV_BP), Xc = function(X) min(max(X, CAV_X0), tail_x),
                                          D = function(X) d + (tail ? gr_p(X) : 0)) {
  ring_loft(cs, function(X) cav_zone_ring(Xc(X), D(X), cav_i(X, tail)));
  for (sg = [-1, 1]) ring_loft(cs, function(X) let(R = cav_side_strip(Xc(X), D(X), cav_i(X, tail), sg)) sg > 0 ? R : [for (k = [len(R) - 1:-1:0]) R[k]]);
}
function b_band_ring_st(X, sg) = let(ye = b_ye(X) + 2, ys = [for (j = [0:OM]) ye*cos(180*j/OM)],
                                     m = [for (y = ys) b_mid(X, y) + sg*b_stg_a(X, y)])
  concat([for (j = [0:OM]) [X, ys[j], m[j] + BR_B/2]], [for (j = [OM:-1:0]) [X, ys[j], m[j] - BR_B/2]]);
// the band from xa to xb of body_tail (tail: prints on its base, z = tail_x - X) or body_nose (z = body_split - X)
module b_band(xa, xb, tail) let(cs = x_seq(xa, xb, 3), cl = function(X) min(max(X, X_NOSE + 0.1), tail_x))
  if (rib_stagger <= 0) ring_loft(cs, function(X) b_band_ring(cl(X)));
  else let(P = [for (X = cs) [for (p = b_band_ring_st(cl(X), 1)) [X, p[1], p[2]]]],
           M = [for (X = cs) [for (p = b_band_ring_st(cl(X), -1)) [X, p[1], p[2]]]])
    loft(stair_rings(cs, P, M, tail ? tail_x : body_split, -1));

// ---- servo mount slot (pushrod drive with tabs, servo_slot > 0): a pocket servo_slot deep in the cavity floor under both
// servo_mounts (side by side: |Y| <= SS_W), so they drop into place, located in X and Y. Its ends along X are 45 deg ramps
// (the cavity line steps into the hollow sandwich wall and back: no layer overhangs more than 45 deg either way up), its
// sides along X are vertical. It lies in body_nose ahead of the joint ledge (cut short there), else in body_tail behind its
// joint inset. The rib slits stop a bridge (CZ_D) short of it, tapering at rib_taper_angle, so the webs fuse with its line.
SS_ON   = FS_PR && FS_TAB && servo_slot > 0;
SS_W    = SS_ON ? FP_MY[1] + servo_slot_clear : 0;
SS_NOSE = SS_ON && body_split - ledge_len - 0.5 >= FP_TX[0] + 2*servo_slot + 3;
SS_X    = !SS_ON ? [0, 0] : SS_NOSE ? [FP_TX[0] - servo_slot_clear, min(FP_TX[1] + servo_slot_clear, body_split - ledge_len - 0.5)]
                                    : [max(FP_TX[0] - servo_slot_clear, body_split + 2 + LG_I + 0.5), FP_TX[1] + servo_slot_clear];
assert(!SS_ON || servo_slot <= body_wall - BR_B - body_lw, "servo_slot: leave a bridge + a line of the wall under the slot");
assert(!SS_ON || SS_X[1] - SS_X[0] >= 2*servo_slot + 2, "servo_slot: too short between the mount's ends and the joint");
// depth at X (< 0 outside) of a slot D deep over a .. b with end slopes s; the slot floor
function ss_d(X, D = servo_slot, a = SS_X[0], b = SS_X[1], s = 1) = min(D, (X - a)*s, (b - X)*s);
function ss_floor(X, y) = SS_ON && ss_d(X) > 0 ? sec_lo_in(X, y, body_wall - ss_d(X), b_ye(X)) : cav_floor(X, y);
module ss_cut(D, a, b, s, w) ring_loft(x_seq(a - 0.05, b + 0.05, 0, [a + D/s, b - D/s]), function(X)
  let(ye = b_ye(X), d = ss_d(X, D, a, b, s), ys = [for (j = [0:16]) -w + 2*w*j/16])
  concat([for (y = ys) [y, sec_lo_in(X, y, body_wall - d, ye)]], [for (j = [16:-1:0]) [ys[j], cav_mid(X)]]));
module servo_slot() if (SS_ON) ss_cut(servo_slot, SS_X[0], SS_X[1], 1, SS_W);
module servo_slot_zone() if (SS_ON) let(D = servo_slot + CZ_D) ss_cut(D, SS_X[0] - D/TN, SS_X[1] + D/TN, TN, SS_W + CZ_D);
// channels: [axis start, axis end (right side), radius]; the zone is the axis +- dz vertically
// (dz: reaches the band) hulled with the band point L = (r + dz)/tan(taper) further forward
function sp_r(i) = [main_spar_d, rear_spar_d][i]/2 + spar_clearance/2 + body_lw;
CAB_X = cable_x(0);
CAB_Z = to3d([servo_chord_pos, fc(servo_chord_pos, 0)], 0)[1] + wing_z;
// the zones start where the bores start (RC_Y0, inside the cavity): near the cavity's side the bores
// reach into its top and floor walls, and a rib slit must stop a bridge short of them there too
RC_Y0  = 0.625*bw;                                        // bores start here, inside the cavity (50 mm at bw 80)
// third channel: the servo lead (servo_place = "wing") or the torque rod's bearing bore along the hinge axis
// (servo_place = "fuselage", from just outboard of the servo arm)
// (fuselage servos and wing servos, i.e. a flaperon wing: both, the servo lead as the fourth channel)
CHANNELS = concat(
  [for (i = [0, 1]) [spar_pt_ac(i, RC_Y0 - bw), spar_pt_ac(i, 2), sp_r(i)]],
  FS ? [[fs_ax(FS_YB), fs_ax(bw + 2), FS_BORE_R + body_lw]] : [],   // (zone: the bushing's bore)
  WS ? [[[CAB_X, RC_Y0, CAB_Z], [CAB_X, bw + 2, CAB_Z], cable_d/2]] : []);
RC_K = len(CHANNELS) - 1;                                  // last channel index (2 or 3)
// torque rod bushing (torque_bush, lib/fservo.scad). The side-wall bore is stepped: the brass tube's seat from where the axis
// enters the side wall (TB_Y0, out of the cavity) to where 2 lines of wall are left round it (TB_Y1: the fuselage thins toward
// the wing root; at most the root face), then the plain rod bore to the face.
function tb_skin(y) = let(yy = min(y, bw - 0.3), p = fs_ax(yy)) min(b_up(p[0], yy) - p[2], p[2] - b_lo(p[0], yy));   // axis -> nearer skin
TB_Y0 = !FS ? bw : bisect(function(y) y - (cav_a(fs_ax(y)[0]) - TB_R), FS_YB, bw, true, 20);
TB_Y1 = !TB_ON ? bw : tb_skin(bw) >= TB_R + 2*body_lw ? bw : bisect(function(y) tb_skin(y) - (TB_R + 2*body_lw), TB_Y0, bw, false, 20);
// Reaching the root face, the seat is open there (the tube goes in from the face, flush). Ending short of it, the seat is a blind
// pocket closed toward the cavity by a TB_SKIN skin, drilled open from the cavity side at assembly: opened into the cavity's thin
// side tip it would cut the side wall in two in some layers (no longer one vase loop; the layers cut the seat obliquely, so a
// thinner skin let it meet the tip).
TB_OPEN = TB_ON && TB_Y1 >= bw - 0.01;
TB_SKIN = 2;
// the tube runs from the cavity side face (TB_Y0: a blind seat's skin is drilled open to the tube's diameter, so the tube
// fills that hole too) to TB_Y1
TB_L  = TB_ON ? floor(norm(fs_ax(TB_Y1) - fs_ax(TB_Y0))) : 0;                                 // tube length along the axis
// (V-shaped like the other bores, tip forward: no overhang nose up; the tube is glued in, the rod turns in the tube)
module tb_bore() if (TB_ON) both_sides() let(a = fs_ax(TB_OPEN ? TB_Y0 : TB_Y0 + TB_SKIN), b = fs_ax(TB_OPEN ? bw + 3 : TB_Y1), t = sp_tip(2, TB_R)) hull() {
  cyl_between(a, b, 2*TB_R, $fn = 32);
  cyl_between(a + t, b + t, 0.05, $fn = 4);
}
function ch_pt(c, t) = lerp(c[0], c[1], t);
// at least one bridge beyond the bore wall (c[2] - body_lw), so a rib slit that ends above or below the bore
// leaves 2 fused lines there, not a single one
function ch_dz(c) = max(max([for (k = [0:10]) let(p = ch_pt(c, k/10)) abs(b_mid(p[0], p[1]) - p[2])]) + BR_B/2 + 0.3,
                        c[2] - body_lw + BR_B);
// (v: also round the tip of channel k's V-shaped bore, sp_tip)
module channel_zone(c, k = 0, v = false) let(dz = ch_dz(c), L = (c[2] + dz)/TN, K = 6)
  both_sides() for (j = [0:K - 1]) let(p0 = ch_pt(c, j/K), p1 = ch_pt(c, (j + 1)/K))
    hull() {
      for (z = [-dz, dz]) cyl_between(p0 + [0, 0, z], p1 + [0, 0, z], 2*c[2], $fn = 24);
      if (v) let(t = sp_tip(k, c[2])) cyl_between(p0 + t, p1 + t, 0.05, $fn = 4);
      for (p = [p0, p1]) translate([p[0] - L, p[1], b_mid(p[0] - L, p[1])]) cube([0.02, 0.02, BR_B], center = true);
    }
// ahead of the cavity (body_nose prints nose up: the layers above its front) the zone shrinks onto the band's mid line at
// rib_taper_angle instead of ending flat, so the webs ahead grow from the skins toward the band a layer at a time
// rather than starting at their full height in one layer (centre line: where the fore- and aft-running grid slits cross)
CZ_FH = max([for (p = cav_ring(CAV_X0, CZ_D, 0)) abs(p[1] - b_mid(CAV_X0, p[0]))]);
module cav_zone_front() let(L = CZ_FH/TN + 0.2, n = max(2, ceil(L/0.5)))
  loft([for (i = [0:n]) let(f = i/n, X = CAV_X0 + 0.05 - f*L)
          [for (p = cav_ring(CAV_X0, CZ_D, 0)) let(m0 = b_mid(CAV_X0, p[0]), m = b_mid(max(X, X_NOSE + 0.1), p[0]), h = p[1] - m0,
                                                     hm = sign(h)*min(abs(h), max(0.02, CZ_FH*(1 - f))))
             [X, p[0], m + hm]]]);
module br_slits(xa, xb, tail) if (body_ribs) difference() {
  br_grid(xa, xb);
  b_band(xa - 1, xb + 1, tail);
  if (xb > CAV_X0) cav_zone_loft(max(xa - 1, CAV_X0), xb + 1, CZ_D, tail);
  if (!tail && xa < CAV_X0 && xb > CAV_X0) cav_zone_front();
  if (tail) jb_groove(-CZ_D*sqrt(2));                         // (the joiner base's floor groove)
  for (j = [0:len(CHANNELS) - 1]) channel_zone(CHANNELS[j], j, rc_vk(j));
  if (root_cap) for (k = RF_K) if (jt_on(k))                  // the joiner tunnels (a bridge round them; + their slide in X)
    channel_zone([rc_pt(k, jt_y0(k) - BR_B), rc_pt(k, bw + 2), jt_r(k) + BR_B], k, true);
  else if (rf_on(k))                                         // the flange pockets (a bridge round them)
    channel_zone([rc_pt(k, rf_y0(k) - BR_B), rc_pt(k, bw + 2), rf_R(k) + BR_B], k, true);
  hatch_pocket_zones();
  drop_pocket_zones();
  ar_zone(xa, xb);                                           // the alignment rods' channels and slits
  st_zones();                                                // the servo trays' sockets
  servo_slot_zone();
  fs_bay(FS_PS + BR_B + 0.3);                                // (horn) no ribs in the pod's skin round the servo bay
}

// ---------------------------------------------------------------------
//  Root-face hole covers (root_cap). The topology allows no open hole through the side wall (it would
//  cut the C-shaped section into two islands), so each channel (main spar, rear spar, servo lead) is a
//  bore from the cavity to the root face that is closed outside the flat face by a cap (2 lines thick,
//  root_cap_h high, chamfered 45 deg on both sides so it prints without support). Cut the cap off
//  flush with a knife before gluing the wing on ($caps = false models the cut state).
// ---------------------------------------------------------------------
$caps  = true;
RC_H   = root_cap_t*sqrt(2);                               // X offset of a 45 deg wall that is root_cap_t thick
// (k = 2: the torque rod (fuselage servos) or the servo lead; k = 3: the servo lead next to a torque rod)
function rc_r(k)     = k < 2 ? ([main_spar_d, rear_spar_d][k] + spar_clearance)/2 : k == 2 && FS ? FS_ROD_BR : cable_d/2;
function rc_pt(k, y) = k < 2 ? spar_pt_ac(k, y - bw) : k == 2 && FS ? fs_ax(y) : [CAB_X, y, CAB_Z];
function rc_y0(k)    = k == 2 && FS ? FS_YB - (FS_HO ? 0.5 : 0) : RC_Y0;   // bore start (inside the cavity; horn: inside the bay)
function rc_u(k)     = unit(rc_pt(k, bw + 1) - rc_pt(k, bw));
// radius of what leaves the face: the bore, or (torque rod) the bushing's seat where it is open to the face
function rc_re(k)    = k == 2 && TB_OPEN ? max(rc_r(k), TB_R) : rc_r(k);
function rc_a(k)     = rc_re(k)/(rc_u(k)[1]/norm([rc_u(k)[0], rc_u(k)[1]]));  // half width in X of the exit ellipse
// V-shaped bores (spars, servo leads, the servo dome). body_tail prints nose up (print Z = -X), so a round bore through the side wall is a
// near-horizontal hole whose forward side overhangs up to 90 deg (no bridging in vase mode). The spar bores are widened
// forward into a V: the hull of the round bore and a line r sqrt(2) ahead of the axis (toward -X, perpendicular to the
// rod), i.e. a teardrop with 45 deg flanks - no layer overhangs more than 45 deg. The rod lies loose in the V: the
// joiner's glued sleeves locate it.
function sp_v(k)      = let(u = rc_u(k), w = [1, 0, 0] - u[0]*u) -unit(w);             // forward, perpendicular to the rod
function sp_tip(k, r) = r*sqrt(2)*sp_v(k);                                              // the V's tip from the axis
// the V's tip at the root face (X, Z from the exit's centre: the tip line followed along the rod to the face plane)
function rc_tip(k)    = let(t = sp_tip(k, rc_re(k)), u = rc_u(k), q = t - t[1]/u[1]*u) [q[0], q[2]];
// a bore of radius r along the rod from a to b (V-shaped for the spars, v)
function rc_vk(k) = !(k == 2 && FS_RD && !TB_ON);   // V-shaped: all but a torque rod's bore without a bushing (round: the rod turns in it)
module rc_bore(k, a, b, r, v = undef) hull() {
  cyl_between(a, b, 2*r, $fn = 48);
  if (is_undef(v) ? rc_vk(k) : v) let(t = sp_tip(k, r)) cyl_between(a + t, b + t, 0.05, $fn = 4);
}
// Fused flanges round the holes that are cut open at assembly (spars, torque rod). In vase mode the side wall between the
// cavity and the root face is two lines (the cavity's and the face's) with only the rib webs between: cut flush, a cap would
// leave a single face line round the hole. A pocket round the bore just behind the face (open to the bore, so the layer stays
// one loop; V-shaped, tip forward, 45 deg: no overhang), root_flange_len long, ends root_cap_t short of the face: the face
// line and the pocket's end line fuse there into one 2-line plate rf_R(k) in radius round the hole - the walls meet before
// the hole, and the cap is cut through that plate. The pocket is rf_R(k) in radius, but follows the upper and lower skins
// root_cap_t inside them (rf_skin: at every |Y| and X along its length), so its wall fuses with the skins too wherever they are
// nearer - round a big bore (the servo's gear dome) close under the skins a round pocket limited by the nearest skin would leave
// the bore's line and the skins' lines parted (hollow between) over most of the cut. None where the skins come within
// root_cap_t + 0.3 mm of the bore over the whole length (they already close in on it).
// (every hole: the spars, the torque rod or the servo's gear dome, the servo lead - the connecting slits, rc_slits, join the
// pocket's piece in every layer to the cavity; none for an open bushing seat, which is open to the face)
RF_K = [for (k = [0:RC_K]) if (!(k == 2 && TB_OPEN)) k];
function rf_y1(k)   = bw - root_cap_t;                                                  // pocket end (the plate behind it)
// pocket start: root_flange_len before its end; but where that would leave less than 2 lines + 0.3 mm of side wall between the
// cavity and the pocket (a strip a rib slit would cut in two), from 1 mm inside the cavity: the pocket opens into it
function rf_yb(k)   = max(rc_y0(k), rf_y1(k) - root_flange_len);
function rf_ca(k)   = let(x = rc_pt(k, rf_yb(k))[0], R = rc_r(k) + root_flange)
  max([for (j = [0:12]) cav_a(lerp(x - 2*R - 3, rc_pt(k, bw)[0] + R, j/12))]);
function rf_y0(k)   = let(y = rf_yb(k), ca = rf_ca(k)) y > ca - 1 && y - ca < 2*body_lw + 0.3 ? ca - 1 : y;
function rc_skin(k, y) = let(yy = min(y, bw - 0.3), p = rc_pt(k, yy)) min(b_up(p[0], yy) - p[2], p[2] - b_lo(p[0], yy));
function rf_R(k)    = rc_r(k) + root_flange;                                              // the pocket's radius (skins far)
function rf_sk(k)   = [for (j = [0:8]) rc_skin(k, lerp(rf_y0(k), bw, j/8)) - root_cap_t];  // room to the nearer skin along it
function rf_r(k)    = min(rf_R(k), min(rf_sk(k)));                                         // its least half height (report)
function rf_on(k)   = root_flange > 0 && max(rf_sk(k)) >= rc_r(k) + 0.3;
// root_cap_t inside the upper and lower skins over the pocket's length and X range (slices in X-Z every 0.5 mm of |Y|, hulled)
module rf_skin(k) let(y0 = rf_y0(k) - 0.1, y1 = rf_y1(k) + 0.1, n = max(2, ceil((y1 - y0)/0.5)), R = rf_R(k) + 1)
  for (i = [0:n - 1]) hull() for (y = [lerp(y0, y1, i/n), lerp(y0, y1, (i + 1)/n)])
    let(yy = min(y, bw - 0.3), x0 = rc_pt(k, y)[0], xs = [for (j = [0:24]) x0 - 1.5*R + 2.5*R*j/24])
      translate([0, y, 0]) rotate([90, 0, 0]) linear_extrude(height = 0.01, center = true)
        polygon(concat([for (x = xs) [x, b_lo(x, yy) + root_cap_t]], [for (j = [24:-1:0]) [xs[j], b_up(xs[j], yy) - root_cap_t]]));
// X limits of a pocket / tunnel: in a print layer that misses the bore within the pocket's length the pocket's piece would be
// closed off (a closed void is not printed in vase mode: that piece of the plate and of the pocket's wall would print hollow).
// Aft: the bore's aft end (rods swept back: where it leaves the face), cut flat (print: the void's floor, no overhang). Forward
// (flange pockets; a tunnel is open to the cavity there): a 45 deg roof meeting at the bore's forward end (no overhang).
function rc_xa(k) = max(rc_pt(k, bw)[0], rc_pt(k, rf_y0(k))[0]) + rc_a(k);
function rc_xf(k) = min(rc_pt(k, bw)[0], rc_pt(k, rf_y0(k))[0]) + rc_cx0(k);
module rc_xcut(k, m = 0) translate([-1000 + rc_xa(k) - m, -500, -500]) cube([1000, 1000, 1000]);
// Forward extension of a flange pocket: the roof's apex rf_ext(k) ahead of the bore's tip, so that over the bore's tip (where the bore
// itself is only a narrow V) the pocket already reaches the skins' room (rf_sk) - with the apex at the tip the 45 deg roof would keep
// the pocket's wall away from the skins in the forward layers of the hole. 2 mm clear of the holes ahead of it; the slits (rc_slits)
// join its pieces ahead of the bore to the cavity.
function rf_ext(k) = rf_on(k) && !jt_on(k) ? max(0, min(concat([min(rf_R(k), max(rf_sk(k)))],
                       [for (j = [0:RC_K]) if (j != k && rc_xa(j) <= rc_xf(k)) rc_xf(k) - rc_xa(j) - 2]))) : 0;
module rc_roof(k, e = 0) let(zc = rc_pt(k, bw)[2], x0 = rc_xf(k) - e)
  translate([0, -500, 0]) rotate([90, 0, 0]) translate([0, 0, -1000]) linear_extrude(height = 1000)
    polygon([[x0, zc], [x0 + 200, zc + 200], [x0 + 200, zc - 200]]);
module rf_pockets() both_sides() for (k = RF_K) if (jt_on(k)) jt_shape(k, jt_r(k)); else if (rf_on(k)) intersection() {
  hull() for (e = [0, rf_ext(k)]) translate([-e, 0, 0])      // rf_R round the rod, drawn forward to the roof's apex
    rc_bore(k, rc_pt(k, rf_y0(k) - 2), rc_pt(k, bw + 2), rf_R(k), true);
  rf_skin(k);
  translate([-500, rf_y0(k), -500]) cube([1000, rf_y1(k) - rf_y0(k), 1000]);
  rc_xcut(k);
  rc_roof(k, rf_ext(k));
  rf_floor(k, rf_y0(k), rf_y1(k));
}
// the pocket's aft end (body_tail prints nose up: its floor) grows out of the bore at 45 deg: in each slice along the rod
// it is at most as far above and below the axis as it lies ahead of the bore's aft edge there (a flat floor would put the
// pocket's whole outline over the hollow side wall in its first layer)
module rf_floor(k, ya, yb, m = 0) let(y0 = ya - 0.6, y1 = yb + 0.6, n = max(2, ceil((y1 - y0)/0.5)))
  for (i = [0:n - 1]) hull() for (y = [lerp(y0, y1, i/n), lerp(y0, y1, (i + 1)/n)])
    let(p = rc_pt(k, y), x1 = p[0] + rc_a(k) - m*sqrt(2))
      translate([0, y, 0]) rotate([90, 0, 0]) linear_extrude(height = 0.01, center = true)
        polygon([[x1, p[2]], [x1 - 100, p[2] + 100], [x1 - 100, p[2] - 100]]);
// Joiner tunnels (spars, k < 2). A flange pocket just behind the face is out of the joiner's reach (its sleeves end at the
// cavity's side), so for the spars the pocket is a tunnel instead: from near where the rod leaves the cavity (jt_y0), along the rod to the plate root_cap_t behind the face, open to the cavity, V-shaped like the
// bore (tip forward: no overhang nose up). A printed joiner_collar (lib/joiners.scad) fills it 0.3 mm inside, glued to the
// fuselage's walls and against the plate (which is cut open round the rod); the joiner's sleeve, ending at the tunnel's mouth,
// butts against the collar. (A sleeve running on into the tunnel would need each joiner half slid outboard into two
// differently swept tunnels, and would hang in the air in the half's print.) Radius: the sleeve's + 0.3 mm glue gap, kept
// root_cap_t inside the skins; none where that leaves less than 0.8 mm of collar round the rod (then the flange pocket).
function jt_rs(k) = ([main_spar_d, rear_spar_d][k] + 4)/2;                                    // = joiner_r
function jt_in(p) = abs(p[1]) < cav_a(p[0]) - 0.3 && p[2] > cav_floor(p[0], abs(p[1])) + 0.3 && p[2] < cav_ceil(p[0], abs(p[1])) - 0.3;
function jt_fits(k, y) = let(p = rc_pt(k, y), r = jt_rs(k)) jt_in(p + [0, 0, r]) && jt_in(p - [0, 0, r]) && jt_in(p + [r, 0, 0]) && jt_in(p + sp_tip(k, r));
JT_YE = [for (k = [0, 1]) let(ys = [for (i = [0:120]) let(y = lerp(RC_Y0 - 0.25*bw, bw, i/120)) if (jt_fits(k, y)) y]) len(ys) ? max(ys) : RC_Y0];
JT_YA = [for (k = [0, 1]) let(ys = [for (i = [0:120]) let(y = lerp(RC_Y0 - 0.25*bw, bw, i/120)) if (jt_in(rc_pt(k, y))) y]) len(ys) ? max(ys) : RC_Y0];
// tunnel mouth: a sleeve radius before the rod's axis leaves the cavity (the sleeve, trimmed to the cavity 0.3 mm inside its walls,
// is glued to them up to there), not before the whole sleeve stops fitting
function jt_y0(k)  = max(JT_YE[k] - 1, JT_YA[k] - jt_rs(k));
function jt_r(k)   = min(jt_rs(k) + 0.3, min([for (j = [0:10]) rc_skin(k, lerp(jt_y0(k), bw, j/10))]) - root_cap_t);
function jt_on(k)  = k < 2 && root_cap && root_flange > 0 && jt_r(k) - 0.3 >= rc_r(k) + 0.8;
module jt_shape(k, r, m = 0) intersection() {
  rc_bore(k, rc_pt(k, jt_y0(k) - 2), rc_pt(k, rf_y1(k) + 2), r, true);
  translate([-500, jt_y0(k) - 2, -500]) cube([1000, rf_y1(k) - jt_y0(k) + 2, 1000]);
  rc_xcut(k, m);
  rf_floor(k, jt_y0(k) - 2, rf_y1(k), m);                    // (its aft end: as the flange pocket's)
}
// Cap (rc_outer: its outside; rc_bore_voids: its inside). In every print layer (a constant X) it is a rectangle in (Y, Z): the
// bore's exit in the face plane (round or V, tip forward) grown by root_cap_t in Z within the layer, root_cap_h beyond the face,
// over just the exit's own extent in X (so every layer of it cuts the bore, which leads to the cavity: a void closed off in a
// layer is not printed in vase mode). The void is the exit itself, from the face plane out to root_cap_t under the cap's top: its
// walls are root_cap_t wide in the layer all round (2 fused lines - a wall root_cap_t thick normal to an inclined face would be
// wider in the layer and its lines would part), the cut along the face goes through fused lines only and leaves the bore's own
// outline. Its aft end (print: underneath) is a 45 deg chamfer from the face meeting it where the exit ends; on the chamfer, under
// root_cap_t high, there is no void: the cap is fused through (over the bore) and the bands beside the bore are root_cap_t wide.
function rc_ez(k, d) = let(a = rc_a(k), b = rc_re(k), T = rc_tip(k),
    P = [for (j = [0:47]) [a*cos(7.5*j), b*sin(7.5*j)]],
    zs = concat(abs(d) <= a ? [b*sqrt(max(0, 1 - d*d/(a*a))), -b*sqrt(max(0, 1 - d*d/(a*a)))] : [],
                rc_vk(k) ? [for (e = P) if ((d - T[0])*(d - e[0]) <= 0 && abs(e[0] - T[0]) > 1e-9) lerp(T[1], e[1], (d - T[0])/(e[0] - T[0]))] : []))
  len(zs) ? [min(zs), max(zs)] : [0, 0];                                            // the exit's Z range at X offset d
function rc_cx0(k)  = rc_vk(k) ? rc_tip(k)[0] : -rc_a(k);                              // the exit's forward end (X offset)
// (the chamfer ends root_cap_t aft of the exit: over the open bore the cap is at least root_cap_t high - thinner than a line it
// would part in the layer - and past the exit it tapers at 45 deg in Z too)
function rc_cye(k, d) = max(0, min(rc_h(k), rc_a(k) + root_cap_t - d));                 // height beyond the face (aft chamfer)
// Forward of the exit (d < rc_cx0) the swept bore still runs on just behind the face (rod swept back: inboard of the face
// it is further forward), less than a line short of it - that sliver of wall would part in the layer: the cap starts
// rc_cxf(k) ahead of the exit.
function rc_cxf(k)  = let(u = rc_u(k)) (body_lw + 0.3)*abs(u[0]/u[1]) + 0.3;
// Where no bore runs through it the cap is solid: there it is at most root_cap_t tall in Z (2 fused lines at the cut; taller,
// the lines would leave a hollow between them). Where a bore piece comes within a line of the face (ahead of the exit, and over
// its aft end) the cap reaches RC_W past it in Z (a line beside the bore piece; at the cut the bore's own line fills the middle).
RC_W = body_lw + 0.2;
function rc_s(k)    = let(u = rc_u(k)) max(0.01, abs(u[0]/u[1]));                        // dX/dY of the rod
function rc_dn(k)   = rc_cx0(k) - body_lw*rc_s(k) - 0.1;                                   // ahead of this: >= a line short of the face
function rc_coz(k, d) = let(t = root_cap_t, a = rc_a(k))
    d < rc_cx0(k) + 0.01 ? let(z = rc_ez(k, rc_cx0(k) + 0.01), c = (z[0] + z[1])/2, w = d < rc_dn(k) ? t/2 : RC_W) [c - w, c + w]
  : d <= a ? let(z = rc_ez(k, d), w = max(RC_W, min(t, RC_W + a - d))) [z[0] - w, z[1] + w]
  : d <= a + 0.15 ? [-RC_W, RC_W]                                                        // (the bore reaches the face a little past a)
  : [-t/2, t/2];                                                                         // the outside's Z range
function rc_seg(a, b) = let(n = max(1, ceil((b - a)/0.2))) [for (i = [0:n - 1]) a + (b - a)*i/n];
function rc_cxs(k) = let(c = rc_cx0(k) + 0.01, a = rc_a(k), t = root_cap_t, n = rc_dn(k))   // samples, with the breaks of rc_coz
  concat(rc_seg(min(c - rc_cxf(k), n - 0.2), n - 0.02), rc_seg(n, c - 0.02), rc_seg(c, a - t/2), rc_seg(a - t/2, a),
         rc_seg(a, a + 0.15), rc_seg(a + 0.17, a + t - 0.01), [a + t - 0.01]);
module rc_cap_outer(k) let(p = rc_pt(k, bw), y0 = bw - 0.6)
  ring_loft([for (d = rc_cxs(k)) p[0] + d], function(X) let(d = X - p[0], z = rc_coz(k, d), ye = bw + max(0.02, rc_cye(k, d)))
    [[y0, p[2] + z[0]], [ye, p[2] + z[0]], [ye, p[2] + z[1]], [y0, p[2] + z[1]]]);
module rc_cap_void(k) let(p = rc_pt(k, bw), t = root_cap_t,
                          ds = [for (d = rc_cxs(k)) let(z = rc_ez(k, d)) if (d > rc_cx0(k) && d <= rc_a(k) && rc_cye(k, d) - t >= 0.05 && z[1] - z[0] >= 0.05) d])
  if (len(ds) > 1) ring_loft([for (d = ds) p[0] + d], function(X) let(d = X - p[0], z = rc_ez(k, d), yt = bw + rc_cye(k, d) - t)
    [[bw, p[2] + z[0]], [yt, p[2] + z[0]], [yt, p[2] + z[1]], [bw, p[2] + z[1]]]);
// cap height: root_cap_h, but at most the exit's half width (the chamfer from the axis' X to its aft end)
function rc_h(k)  = min(root_cap_h, rc_a(k));
module rc_outer() both_sides() for (k = [0:RC_K]) rc_cap_outer(k);
module rc_voids() { rf_pockets(); rc_bore_voids(); rc_slits(); }
// Connecting slits. The rods are swept: a print layer (constant X) cuts a bore (and its pocket) obliquely, over a short Y
// stretch only - near the ends of its X range that piece lies within the side wall, closed off from the cavity, and a
// closed void is not printed in vase mode (that bit of wall, and of the cap's plate at the face, would print hollow and
// the cut would be rough). A slit_w slit in the plane through the axis (horizontal in the layer), from inside the cavity
// to the plate root_cap_t behind the face, over the bore's whole X range, joins every layer's piece to the cavity (the
// lines on both sides of it butt-join, as at the rib slits; it stops short of the face, so the plate stays whole).
function rc_sy0(k) = k == 2 && FS ? rc_y0(k) : min(RC_Y0, cav_a(rc_xf(k) - 0.5) - 1, cav_a(rc_xa(k)) - 1);
// (none for an open bushing seat: open to the face, it is part of the loop already, and a slit to the cavity would part the layer)
// body_tail prints nose up, so the slit begins at its aft end xb, over the whole side wall at once: a web from the cavity to
// the face in one layer. Up to RC_BR that is a bridge; where the wall is wider (more sweep, a wide lifting body) the slit
// starts further aft at the cavity and grows outward at 45 deg, until the rest is a bridge.
RC_BR = 7;
function rc_web(k) = bw - root_cap_t - cav_a(rc_xa(k)) - RC_BR;                              // the web's length beyond a bridge
module rc_slits() both_sides() for (k = [0:RC_K]) if (!(k == 2 && TB_OPEN)) let(xa = rc_xf(k) - 0.5, xb = rc_xa(k), y1 = bw - root_cap_t)
{
  if (rc_web(k) > 0) let(xc = xb + rc_web(k) + 1, zf = function(y) rc_pt(k, y)[2])
    hull() for (p = [[xb - 0.1, rc_sy0(k)], [xb - 0.1, y1 - RC_BR], [xb, y1 - RC_BR], [xc, min(cav_a(xc), cav_a(xb)) - 1.5]])
      translate([p[0], p[1], zf(p[1])]) cube([0.01, 0.01, slit_w], center = true);
  hull() for (y = [rc_sy0(k), y1], x = [xa, xb]) let(p = rc_pt(k, y)) translate([x, y, p[2]]) cube([0.01, 0.01, slit_w], center = true);
  // ahead of the bore: the flange pocket's forward extension (rf_ext), from inside the cavity there
  if (rf_ext(k) > 0) let(xe = rc_xf(k) - rf_ext(k) + 0.3, y0 = min(rc_sy0(k), cav_a(xe) - 1))
    hull() for (y = [y0, y1], x = [xe, xa + 0.3]) let(p = rc_pt(k, y)) translate([x, y, p[2]]) cube([0.01, 0.01, slit_w], center = true);
  // the exit's aft end: there a layer cuts the bore within the plate only (aft of where it is at y1) - on through the plate
  // to the face, under the cap (which reaches root_cap_t/2 past the axis and root_cap_t beyond the face there)
  hull() for (y = [y1 - 0.1, bw + 0.02], x = [rc_pt(k, y1)[0] + rc_a(k) - 0.2, xb + 0.05]) let(p = rc_pt(k, y)) translate([x, y, p[2]]) cube([0.01, 0.01, slit_w], center = true);
}
module rc_bore_voids() both_sides() for (k = [0:RC_K]) {
  r = rc_r(k);
  intersection() {                                         // the bore, up to the face plane (just through it: into the cap's void)
    rc_bore(k, rc_pt(k, rc_y0(k)), rc_pt(k, bw + 3), r);
    translate([-500, -500, -500]) cube([1000, 500 + bw + ($caps ? 0.05 : 3), 1000]);
  }
  if ($caps) rc_cap_void(k);
}

// ---------------------------------------------------------------------
//  CG marker (cg_mark > 0): a 45 deg V-groove cg_mark deep (2 cg_mark wide) in the outer skin at the
//  target CG (CG_TGT, target_sm), across the whole underside (balance on the fingertips there) and over
//  the top on both sides of the hatch seat, 2 mm short of the wing root faces. In the upright vase
//  print it is a shallow indent of the perimeter over a few layers (45 deg flanks, no overhang).
// ---------------------------------------------------------------------
CGM_N = max(16, ceil(bw/1.5));                                // (samples across: on a curved belly coarse chords would cut far deeper)
function cgm_d(X) = cg_mark - abs(X - CG_TGT);                 // groove depth at X (V profile)
module cg_marker() if (cg_mark > 0) let(xs = [CG_TGT - cg_mark - 0.05, CG_TGT, CG_TGT + cg_mark + 0.05], Y1 = bw - 2) {
  // underside
  ring_loft(xs, function(X) let(ye = b_ye(X), ys = [for (j = [0:CGM_N]) -Y1 + 2*Y1*j/CGM_N], d = cgm_d(X))
    concat([for (y = ys) [y, b_lo(X, y) - 5]], [for (j = [CGM_N:-1:0]) [ys[j], sec_lo_in(X, ys[j], d, ye)]]));
  // top, beside the hatch seat
  both_sides() ring_loft(xs, function(X) let(ye = b_ye(X), Y0 = ht_wo(CG_TGT) + 3, d = cgm_d(X),
      ys = [for (j = [0:CGM_N]) Y0 + (Y1 - Y0)*j/CGM_N])
    concat([for (y = ys) [y, sec_up_in(X, y, d, ye)]], [for (j = [CGM_N:-1:0]) [ys[j], b_up(X, ys[j]) + 5]]));
}

// ---------------------------------------------------------------------
//  Joints: the ledge on body_tail into body_nose's cavity; body_tail's cavity over the tail cone's ledge
// ---------------------------------------------------------------------
// ledge: body_tail's cavity wall continued ledge_len into body_nose's cavity
module ledge() let(xa = body_split - ledge_len, xb = body_split) difference() {
  cav_loft(xa, xb, -ledge_clear, false);
  cav_loft(xa - 1, xb + 1, -LG_I, false);
  keel_dr(xa - 1, xb + 1, tail_x);
  hatch_cut();                                             // no ledge wall floating over the slots
  drop_cut();
}
// body_tail's cavity over the ledge: flat sides too, ledge_clear outside the ledge's (a glue gap all round and a sideways
// stop instead of the free V-tips), widening back to the full cavity at 45 deg forward of the ledge (body_tail prints on
// its base: from the bed up)
module bt_cav_limit() let(x0 = tail_x - ledge_len - 0.5, w = LH_Y + ledge_clear, D = cav_a(tail_x) + 5) union() {
  y_slab(x0 - 0.01, tail_x + 5, w);
  hull() { y_slab(x0 - 0.01, x0, w); y_slab(x0 - D - 0.01, x0 - D, w + D); }
  translate([x0 - D - 1000, -500, -500]) cube([1000, 1000, 1000]);
}

// ---------------------------------------------------------------------
//  The two parts (aircraft frame)
// ---------------------------------------------------------------------
module body_nose() let(xb = body_split) difference() {
  f_loft(concat([X_NOSE + 0.05], x_seq(X_NOSE + 0.5, xb, 0, concat([for (k = [1:8]) X_NOSE + 0.5 + k*k/4], CAV_BP))));
  if (xb > CAV_X0) {
    difference() { cav_loft(CAV_X0, xb + 1, 0, false); hatch_socket_bosses(); }
    keel_dr(CAV_X0, xb + 1, body_split);
    ar_voids(X_NOSE, xb + 1);
    hatch_cut();
    hatch_pockets(true);
    hatch_sockets();
    drop_cut();
    drop_pockets(true);
    if (SS_NOSE) servo_slot();
  }
  fs_bay();
  br_slits(X_NOSE - 1, xb + 1, false);
  cg_marker();
}
module body_tail() let(xa = body_split) union() {
  difference() {
    union() {
      difference() {
        f_loft(x_seq(xa, tail_x, 3, CAV_BP));
        difference() { intersection() { cav_loft(xa - 1, tail_x + 1, 0, true); bt_cav_limit(); } hatch_socket_bosses();
                       ar_bosses(1, tail_x - AR_L[1][0] - 0.01, tail_x + 1, false); }
        keel_dr(xa - 1, tail_x + 1, tail_x);
        ar_voids(xa, tail_x + 1);                          // (not into the ledge ahead of body_split)
        hatch_cut();
        hatch_pockets(true);
        hatch_sockets();
        drop_cut();
        drop_pockets(true);
        if (!SS_NOSE) servo_slot();
        cg_marker();
        fs_bay();
        br_slits(xa - 1, tail_x + 1, true);
        jb_groove();
        st_sockets();                                      // (the servo trays' screws)
      }
      if (root_cap && $caps) rc_outer();
    }
    if (root_cap) rc_voids();
    tb_bore();
  }
  ledge();
}
module body_ac() { body_nose(); body_tail(); }
// solid outer fuselage (joiner reference)
module body_solid(xa = X_NOSE + 0.05, xb = tail_x) f_loft(x_seq(max(xa, X_NOSE + 0.05), xb, 3));
