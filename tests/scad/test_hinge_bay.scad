// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// Hinge slots beside the wing servo's bay (lib/hinges.scad, hs_bay): wherever the report accepts a hinge there, its zone's
// webs stay behind the bay over their whole span - a web inside it cuts the bay's roof from its rear wall (islands in the
// vase layers), as on a 3 m wing whose zone reached 15 mm below the hinge, not the 13 mm looked at
include <testlib.scad>
include <../../designs/wing2500_winglet_motor_flaperon.scad>
part = "none";
hinge_stations = [for (k = [0:100]) k*0.005];
HB_C = servo_cell(); HB_D = bay_hd();
// room between the bay and the foremost web of hinge i, at its tightest station
function hb_room(i) = let(z = hs_span(i), x = hs_nweb("wing", i)*HS_P + slit_w/2)
  min([99, for (m = [0:40]) let(s = lerp(z[0], z[3], m/40), h = HB_D - abs(s - HB_C[1])) if (h > 0) face_x(s) - x - (HB_C[0] + h)]);
HB_R = [for (i = [0:HS_N - 1]) if (hs_s(i) > EL_S0 && hs_bay(i) >= 3 && hs_bay(i) < 99) [hs_s(i), hb_room(i)]];
check("hinges beside the bay to look at", len(HB_R) > 20, len(HB_R));
check("their webs stay behind the bay", min([for (r = HB_R) r[1]]) >= 0, [for (r = HB_R) if (r[1] < 0) r]);
