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
TB_L  = TB_ON ? floor(norm(fs_ax(TB_Y1) - fs_ax(TB_OPEN ? TB_Y0 : TB_Y0 + TB_SKIN))) : 0;    // tube length along the axis
module tb_bore() if (TB_ON) both_sides()
  cyl_between(fs_ax(TB_OPEN ? TB_Y0 : TB_Y0 + TB_SKIN), fs_ax(TB_OPEN ? bw + 3 : TB_Y1), 2*TB_R, $fn = 32);
function ch_pt(c, t) = lerp(c[0], c[1], t);
// at least one bridge beyond the bore wall (c[2] - body_lw), so a rib slit that ends above or below the bore
// leaves 2 fused lines there, not a single one
function ch_dz(c) = max(max([for (k = [0:10]) let(p = ch_pt(c, k/10)) abs(b_mid(p[0], p[1]) - p[2])]) + BR_B/2 + 0.3,
                        c[2] - body_lw + BR_B);
module channel_zone(c) let(dz = ch_dz(c), L = (c[2] + dz)/TN, K = 6)
  both_sides() for (k = [0:K - 1]) let(p0 = ch_pt(c, k/K), p1 = ch_pt(c, (k + 1)/K))
    hull() {
      for (z = [-dz, dz]) cyl_between(p0 + [0, 0, z], p1 + [0, 0, z], 2*c[2], $fn = 24);
      for (p = [p0, p1]) translate([p[0] - L, p[1], b_mid(p[0] - L, p[1])]) cube([0.02, 0.02, BR_B], center = true);
    }
module br_slits(xa, xb, tail) if (body_ribs) difference() {
  br_grid(xa, xb);
  ring_loft(x_seq(xa - 1, xb + 1, 3), function(X) b_band_ring(min(max(X, X_NOSE + 0.1), tail_x)));
  if (xb > CAV_X0) cav_loft(max(xa - 1, CAV_X0), xb + 1, CZ_D, tail);
  for (c = CHANNELS) channel_zone(c);
  hatch_pocket_zones();
  drop_pocket_zones();
  servo_slot_zone();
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
function rc_y0(k)    = k == 2 && FS ? FS_YB : RC_Y0;                // bore start (inside the cavity)
function rc_u(k)     = unit(rc_pt(k, bw + 1) - rc_pt(k, bw));
function rc_a(k)     = rc_r(k)/(rc_u(k)[1]/norm([rc_u(k)[0], rc_u(k)[1]]));   // half width in X of the bore's exit ellipse
// Cap body: the exit ellipse (half axes w in X, hz in Z) extruded along Y from just under the face to h beyond it,
// cut by 45 deg chamfers on both X sides (no overhang beyond 45 deg, and the end wall spans every layer that the bore
// severs, so the wall above and below the bore stays one piece)
module rc_cap(k, w, hz, h) let(p = rc_pt(k, bw), y0 = bw - 0.6) intersection() {
  translate([p[0], y0, p[2]]) rotate([-90, 0, 0]) linear_extrude(height = h + 0.6) scale([w, hz]) circle(1, $fn = 48);
  translate([0, 0, p[2] - 20]) linear_extrude(height = 40)
    polygon([[p[0] - w, y0], [p[0] + w, y0], [p[0] + w, bw], [p[0] + w - h, bw + h], [p[0] - w + h, bw + h], [p[0] - w, bw]]);
}
// cap height: root_cap_h, but at most the cap's half width - 0.5 (small bores: the 45 deg chamfers must not cross);
// the void inside it ends root_cap_t below its top and at most 0.25 mm short of its own half width
function rc_h(k)  = min(root_cap_h, rc_a(k) + RC_H - 0.5);
function rc_hv(k) = min(rc_h(k) - root_cap_t, rc_a(k) - 0.25);
module rc_outer() both_sides() for (k = [0:RC_K]) rc_cap(k, rc_a(k) + RC_H, rc_r(k) + root_cap_t, rc_h(k));
module rc_voids() both_sides() for (k = [0:RC_K]) {
  r = rc_r(k);
  intersection() {                                         // the bore, up to (and 0.4 mm through) the face plane
    cyl_between(rc_pt(k, rc_y0(k)), rc_pt(k, bw + 3), 2*r, $fn = 48);
    translate([-500, -500, -500]) cube([1000, 500 + bw + ($caps ? 0.4 : 3), 1000]);
  }
  if ($caps) rc_cap(k, rc_a(k), r, rc_hv(k));
}

// ---------------------------------------------------------------------
//  CG marker (cg_mark > 0): a 45 deg V-groove cg_mark deep (2 cg_mark wide) in the outer skin at the
//  target CG (CG_TGT, target_sm), across the whole underside (balance on the fingertips there) and over
//  the top on both sides of the hatch seat, 2 mm short of the wing root faces. In the upright vase
//  print it is a shallow indent of the perimeter over a few layers (45 deg flanks, no overhang).
// ---------------------------------------------------------------------
CGM_N = 16;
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
  keel_dr(xa - 1, xb + 1);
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
    keel_dr(CAV_X0, xb + 1);
    hatch_cut();
    hatch_pockets(true);
    hatch_sockets();
    drop_cut();
    drop_pockets(true);
    if (SS_NOSE) servo_slot();
  }
  br_slits(X_NOSE - 1, xb + 1, false);
  cg_marker();
}
module body_tail() let(xa = body_split) union() {
  difference() {
    union() {
      difference() {
        f_loft(x_seq(xa, tail_x, 3, CAV_BP));
        difference() { intersection() { cav_loft(xa - 1, tail_x + 1, 0, true); bt_cav_limit(); } hatch_socket_bosses(); }
        keel_dr(xa - 1, tail_x + 1);
        hatch_cut();
        hatch_pockets(true);
        hatch_sockets();
        drop_cut();
        drop_pockets(true);
        if (!SS_NOSE) servo_slot();
        cg_marker();
        br_slits(xa - 1, tail_x + 1, true);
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
