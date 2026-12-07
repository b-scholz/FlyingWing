// =====================================================================
//  Fuselage servos (servo_place = "fuselage"): the drive's geometry - torque rods on the hinge axis
// =====================================================================
//
//  Each elevon (or flaperon) is turned by a servo in the fuselage cavity through a torque rod (spring
//  steel wire, torque_rod_d) on the control surface's hinge axis: from the servo through a bearing bore
//  in the fuselage side wall (a brass bushing, torque_bush), across the end gap and into a printed tube
//  in the surface's inboard end, where it is glued over torque_len. Two drives (fservo_drive):
//    direct   the servo lies flat with its output shaft ON the axis line; the rod's end is Z-bent into
//             the arm's hole (1:1, nothing outside the fuselage). Small servos only.
//    pushrod  the rod is cranked up at |Y| = fservo_y; an upright servo further forward (e.g. SG90)
//             drives the crank through a pushrod (arm = crank: 1:1).
//
//  This file holds what needs no fuselage: the servo frame, servo and rod dimensions, the rod path, the
//  tube in the control surface, the servos' plan footprint (the fuselage's servo slot needs it). What
//  needs the cavity - heights, fits, the mounts, the bushing's length, reports - is in fservo_mount.scad
//  (after body.scad); the exploded drive view in exploded_drive.scad.
//
//  Servo frame (right side, aircraft): origin on the axis in the plane of the case's
//  outboard face (Y = fservo_y on the axis); ey along the axis, outboard; ex aft
//  (horizontal); ez up. Shaft at x = z = 0; the case spans y -W .. 0, z -T/2 .. T/2 and
//  x around FS_CX; the arm (neutral: pointing aft) swings in the plane y = FS_YA.
//  The left servo is the mirror image (Y -> -Y).
//  Uses: layout (FS, WS, HF_ROOT), hingeaxis (hinge_pt, EL_S0, FP_S0), ribs (channel), servo (servo_cell).
// =====================================================================
// (FS, WS: lib/layout.scad)
// inboard end of the surface the torque rod drives: the flaperon, else the elevon
DR_S0 = flaperon ? FP_S0 : EL_S0;
DR_NAME = flaperon ? "flaperon" : "elevon";
FS_PR = FS && fservo_drive == "pushrod";
assert(fservo_drive == "direct" || fservo_drive == "pushrod", "fservo_drive must be \"direct\" or \"pushrod\"");
assert(servo_place == "wing" || servo_place == "fuselage", "servo_place must be \"wing\" or \"fuselage\"");
assert(!FS || HF_ROOT, "servo_place = \"fuselage\" needs elevon_root = true or flaperon = true (the torque rod sits on the hinge axis at the root)");
assert(!flaperon || FS, "flaperon needs servo_place = \"fuselage\" (torque rods drive the flaperons, wing servos the elevons)");

function fs_ax(y) = let(p = hinge_pt(y - bw)) [p[0], y, p[1] + wing_z];    // hinge axis (aircraft frame, right side)
FS_EY = unit(fs_ax(bw) - fs_ax(0));
FS_EX = unit(cross(FS_EY, [0, 0, 1]));
FS_EZ = cross(FS_EX, FS_EY);
FS_O  = fs_ax(fservo_y);
M_FS  = [[FS_EX[0], FS_EY[0], FS_EZ[0], FS_O[0]], [FS_EX[1], FS_EY[1], FS_EZ[1], FS_O[1]],
         [FS_EX[2], FS_EY[2], FS_EZ[2], FS_O[2]], [0, 0, 0, 1]];
function fs2a(q) = FS_O + q[0]*FS_EX + q[1]*FS_EY + q[2]*FS_EZ;            // local -> aircraft
FS_L  = servo_size[0] + servo_clear;
FS_W  = servo_size[1];
FS_T  = servo_size[2];
FS_CX = (fservo_case_aft ? 1 : -1)*servo_shaft[0];                         // case centre x (the shaft is off centre)
FS_YA = servo_shaft[1] + servo_arm[1]/2;                                    // arm plane
FS_R  = servo_arm[0];                                                       // arm hole radius = torque rod crank
FS_AD = fservo_arm_fwd ? -1 : 1;                                            // arm at neutral: forward (-x) or aft
FS_RT = servo_arm[0] + 1.75;                                                // arm tip radius
// torque rod (local): Z-bend through the arm hole, radial leg back to the axis just outboard of the arm,
// then along the axis to its end in the elevon tube (EL_S0 + torque_len, i.e. Y = bw + EL_S0 + torque_len)
FS_Y1 = FS_PR ? 0 : FS_YA + servo_arm[1]/2 + 1;                             // radial leg plane (pushrod: the crank)
FS_YE = (bw + DR_S0 + torque_len - FS_O[1])/FS_EY[1];                       // rod end (local y)
// (pushrod drive: the frame origin is the crank station; the rod is bent up into the crank (FS_R) there, its tip
// bent 3 mm inboard into a pin for the pushrod's eye)
FS_ROD = FS_PR ? [[0, -3, FS_R], [0, 0, FS_R], [0, 0, 0], [0, FS_YE, 0]]
               : [[FS_AD*FS_R, FS_YA - servo_arm[1]/2 - 2.5, 0], [FS_AD*FS_R, FS_Y1, 0], [0, FS_Y1, 0], [0, FS_YE, 0]];
FS_ROD_L = sumv([for (i = [0:len(FS_ROD) - 2]) norm(FS_ROD[i + 1] - FS_ROD[i])]);
FS_ROD_M = PI/4*torque_rod_d*torque_rod_d*FS_ROD_L*7.85e-3;                 // g (spring steel)
FS_YB = fs2a([0, FS_Y1 + (FS_PR ? 2.5 : 1.5), 0])[1];                       // bearing bore starts here (aircraft Y)
FS_X  = FS_PR ? fservo_x + FS_CX : fs2a([FS_CX, -FS_W/2, 0])[0];   // servo mass point (X)
// brass tube bushing for the torque rod in the side wall (torque_bush): a stepped bore - the tube (outer d + glue gap) from
// where the axis enters the side wall (out of the cavity) to where 2 lines of wall are left round it (the fuselage thins
// toward the wing root; at most the root face), then the plain rod bore to the face. Pushed in from the cavity side.
TB_ON = FS && torque_bush[0] > 0;
FS_ROD_BR = (torque_rod_d + torque_clear)/2;                              // plain bore radius
TB_R  = (torque_bush[0] + torque_bush[2])/2;                              // bushing bore radius
FS_BORE_R = TB_ON ? TB_R : FS_ROD_BR;                                     // the widest bore (slit-free zone)
// servo mass point [X, |Y|] (either placement; VLM mass points)
function servo_mpt() = FS_PR ? [FS_X, fservo_yc] : FS ? [FS_X, fs2a([FS_CX, -FS_W/2, 0])[1]] : [servo_cell()[0], bw + servo_cell()[1]];

// servo case ends along x (local), with the clearance
FS_X0 = FS_CX - FS_L/2;  FS_X1 = FS_CX + FS_L/2;
// mounting tabs (servo_tabs = [span over both tabs, thickness, tab's outboard face below the shaft face, screw pilot d];
// span 0: none): plates across the case's ends at y FS_TY0 .. FS_TY1, screwed to lugs of the mount
FS_TAB = servo_tabs[0] > FS_L;
FS_TX0 = FS_TAB ? FS_CX - servo_tabs[0]/2 : FS_X0;  FS_TX1 = FS_TAB ? FS_CX + servo_tabs[0]/2 : FS_X1;
FS_TY1 = -servo_tabs[2];  FS_TY0 = FS_TY1 - servo_tabs[1];
FS_TH = FS_TAB ? (servo_tabs[0] - servo_size[0])/2 : 0;                      // tab length beyond each case end
// servo (case, shaft, arm at neutral) + torque rod, local frame
module fs_servo_local() {
  color("DimGray") translate([FS_X0 + servo_clear/2, -FS_W, -FS_T/2]) cube([servo_size[0], FS_W, FS_T]);
  if (FS_TAB) color("DimGray") translate([FS_TX0, FS_TY0, -FS_T/2]) cube([servo_tabs[0], servo_tabs[1], FS_T]);
  color("Silver") rotate([-90, 0, 0]) cylinder(h = FS_YA, d = 4, $fn = 20);
  color("White") hull() for (k = [0, 1]) translate([k*FS_AD*FS_R, FS_YA - servo_arm[1]/2, 0]) rotate([-90, 0, 0])
    cylinder(h = servo_arm[1], d = k == 0 ? servo_arm_w : 3.5, $fn = 20);
}
module fs_rod_local() color("Black") for (i = [0:len(FS_ROD) - 2]) hull() for (p = [FS_ROD[i], FS_ROD[i + 1]])
  translate(p) sphere(d = torque_rod_d, $fn = 10);
// elevon: torque tube channel on the hinge axis over the rod length, and openings through the bottom layers
function fs_tube_channel() = channel(2, torque_rod_d, DR_S0, DR_S0 + torque_len, DR_S0 + torque_len);
module fs_tube_opening() if (FS)
  intersection() {
    cyl_between(hinge_pt(DR_S0 - 5), hinge_pt(DR_S0 + 5), torque_rod_d + root_open_d, $fn = 24);
    translate([-500, -500, DR_S0 - 1]) cube([1000, 1000, 1 + root_open_h]);
  }

// =====================================================================
//  Pushrod drive (fservo_drive = "pushrod"): servos too big for the low cavity at the hinge axes (e.g. SG90)
// =====================================================================
//  The torque rod is bent up into a crank (servo_arm[0] long) at |Y| = fservo_y, where the cavity beside the
//  axis is tall enough, its tip bent inboard into a pin. The servos stand upright side by side further forward
//  (shaft up, case centre at |Y| = fservo_yc, shaft at X = fservo_x), each hanging by its mounting tabs on the
//  two rails of its servo_mount (screwed, pilot holes; a web along the case's inboard side joins the rails, so
//  the mount is one stiff piece; left and right meet at the centre line); the arm (same length as the crank: 1:1) points inboard at
//  neutral and swings in the horizontal plane above the case, so its tip moves along X like the crank's. A
//  pushrod (pushrod_d) joins arm and crank.
// ---------------------------------------------------------------------
FP_YA = fservo_y;                                                           // crank / torque rod station |Y|
// servo (right side): case x (along the length), y (thickness) around the centre, z from its bottom FP_ZB(k) up
FP_BOX = [[fservo_x + FS_CX - FS_L/2, fservo_x + FS_CX + FS_L/2], [fservo_yc - FS_T/2, fservo_yc + FS_T/2]];
FP_AD = fservo_arm_in ? -1 : 1;                                             // arm direction at neutral (-1: inboard)
FP_C   = fs2a([0, 0, FS_R]);                                                // crank tip (pin) at neutral
// tabs (servo_tabs): plates at both case ends, X span
FP_TX = [fservo_x + FS_CX - servo_tabs[0]/2, fservo_x + FS_CX + servo_tabs[0]/2];
FP_TH = elevon_throw + 3;
// the two servos (and their arms, which point inboard) apart at the centre line
function fp_servo_gap() = 2*min(fservo_yc - FS_T/2, fservo_arm_in ? fservo_yc - FS_RT : 99);   // (the arms swing in the same plane)
FP_X0 = min(FP_BOX[0][0], FS_TAB ? FP_TX[0] : 1e9, fservo_x - FS_RT);   // front of the servos (battery limit)
// mount: two rails under the tabs (from the floor + glue gap up to the tabs' underside, pilot holes for the tab screws),
// joined by a web along the case's inboard side (|Y| FP_WEB[0] .. [1], 0.3 mm off the case, at most 3 mm thick; from the
// centre line when the cases are closer than that, where the two mounts meet): two loose rails would print as two thin
// towers. The rails reach inboard to the web. Without tabs a block under the case. Printed on its flat top.
FP_RAILS = FS_TAB ? [[FP_TX[0], FP_BOX[0][0] - 0.3], [FP_BOX[0][1] + 0.3, FP_TX[1]]] : [FP_BOX[0]];
FP_WEB = let(y1 = FP_BOX[1][0] - 0.3) [max(0, y1 - 3), y1];
FP_MY = [FS_TAB ? FP_WEB[0] : FP_BOX[1][0], FP_BOX[1][1]];      // the mount's |Y| range
