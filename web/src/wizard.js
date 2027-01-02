// =====================================================================
//  New-design wizard: two pages (size and printer; the aircraft) -> a base design + overrides
// =====================================================================
//  Size (the wingspan, 0.5 .. 3 m, and the printer: they give the number of wing sections), mission (plain, FPV camera, payload
//  drop bay), propulsion, directional stability, control surfaces, name. The repository design closest to the choice, among
//  those of the nearest size, becomes the base; the configuration flags that still differ are overridden, together with the
//  values that go with them, taken from a design of the same size that has the feature (winglet_* from wing1000_fin_winglet, ...).
//  The wing is then fitted to the wanted span (fitSpan): the fuselage and the chords stay, the panels get longer or shorter,
//  cut into as few sections as the printer's height allows (1: the whole panel in one part, ...), the spars and the hinge axis following.
//  The features of each design are read from its own parameters, so new designs join automatically. A mission
//  (cam_mount, drop_bay) at a size where a design has it starts from that design (its fuselage, battery and equipment
//  are laid out for it); at any other size its values are adapted from the nearest design that has it (ADAPT: the
//  camera on the hatch, the drop bay and its payload scaled with the root chord, the hatch kept clear of the slot).
//  Flaperons need at least 3 sections (root | flap | tip). A nose that must be longer than the printer is high to balance the
//  battery gets a third fuselage section (body_mid).
//  Every combination is offered; the background checks mark the choices that need design work.
// =====================================================================
import { designParams, GENERATED } from "./model.js";

const unq = (s) => (s || "").trim().replace(/^"|"$/g, "");

// the features of a design from its effective parameter values
export function designFeatures(files, path) {
  const { params } = designParams(files, path);
  const v = Object.fromEntries(params.map((p) => [p.name, p.expr.trim()]));
  const doc = (files[path].split("\n").find((l) => /Design "/.test(l)) || "").replace(/^\/\/\s*Design "[^"]*":\s*/, "");
  return {
    path, values: v, doc,
    span: parseFloat(v.span), sections: parseInt(v.wing_sections, 10), mid: parseInt(v.mid_count, 10) || 1,
    motor: v.motor === "true", fin: v.fin === "true", winglet: v.winglet === "true", vtail: v.v_tail === "true",
    servo: unq(v.servo_place), eroot: v.elevon_root === "true", flap: v.flaperon === "true",
    fpv: v.cam_mount === "true", drop: v.drop_bay === "true", free: unq(v.servo_place) === "none",
  };
}

export const MISSION = { plain: { fpv: false, drop: false }, fpv: { fpv: true, drop: false }, drop: { fpv: false, drop: true }, free: { fpv: false, drop: false } };   // (free: free flying, no remote control: control "free" goes with it)
export const STAB = { fin: { fin: true, winglet: false, vtail: false }, winglet: { fin: false, winglet: true, vtail: false }, both: { fin: true, winglet: true, vtail: false }, vtail: { fin: false, winglet: false, vtail: true } };
export const CONTROL = {
  wing: { servo: "wing", eroot: false, flap: false },
  wingfull: { servo: "wing", eroot: true, flap: false },
  fuselage: { servo: "fuselage", eroot: true, flap: false },
  flaperon: { servo: "fuselage", eroot: false, flap: true },
  free: { servo: "none", eroot: false, flap: false },          // free flying: no control surfaces, hinges, servos
};
export const PRINTERS = [
  ["Bambu Lab X1C / P1S / P2S (256 × 256 × 250)", "[256, 256, 250]"],
  ["Bambu Lab A1 (256 × 256 × 256)", "[256, 256, 256]"],
  ["Prusa MK4 / MK4S (250 × 210 × 220)", "[250, 210, 220]"],
  ["Prusa CORE One (250 × 220 × 270)", "[250, 220, 270]"],
  ["Creality Ender-3 V3 (220 × 220 × 250)", "[220, 220, 250]"],
  ["Voron 2.4 350 (350 × 350 × 340)", "[350, 350, 340]"],
];

// features the wanted configuration has: {motor, fin, winglet, vtail, servo, eroot, flap}
function wantFlags(c) { return { ...MISSION[c.mission || "plain"], motor: c.motor, ...STAB[c.stab], ...CONTROL[c.control] }; }
// (a mission outweighs everything: its design is the base)
const WEIGHT = { fpv: 20, drop: 20, motor: 3, fin: 1, winglet: 1, vtail: 1, servo: 2, eroot: 2, flap: 2 };

// value groups that go with a feature (copied from a same-size design that has it)
const COMPANIONS = {
  motor: (n) => /^(motor_|tail_tip|tail_vent|battery_|esc_)/.test(n),
  fin: (n) => n.startsWith("fin_"),
  winglet: (n) => n.startsWith("winglet_") || /^(main_spar_end|rear_spar_end|main_spar_gpm|tip_thickness_scale|hinge_axis_s|airfoils|ell_fill|prandtl_twist_k)$/.test(n),
  // (the V-tail's panels, its lever arm, and the wing that goes with it: less reflex and washout)
  vtail: (n) => /^(vt_|cone_len$|airfoils$|washout$|load_shape$|prandtl_twist_k$|ell_fill$|root_thickness_scale$|tip_thickness_scale$)/.test(n),
  flap: (n) => n.startsWith("flaperon_"),
  // the servo (type, arm, mass) and its drive go with where it sits
  servo: (n) => /^(servo_|fservo_|horn_pad$|cover_screw)/.test(n) && !/^servo_(span_pos|chord_pos|place)$/.test(n),
};
const FLAG_PARAM = { fpv: "cam_mount", drop: "drop_bay", motor: "motor", fin: "fin", winglet: "winglet", vtail: "v_tail", servo: "servo_place", eroot: "elevon_root", flap: "flaperon" };

// ---- adapting a feature from a design of another size
const nums = (s) => ((s || "").replace(/\/\/[^\n]*/g, "").match(/-?\d+(?:\.\d+)?(?:e-?\d+)?/g) || []).map(Number);
const r1 = (x) => String(+x.toFixed(1));
const vecs = (a) => `[${a.map(r1).join(", ")}]`;
// the nearest design (span) with feature k = x, preferring the one closest to the wanted configuration
function nearest(feats, k, x, span, cost) {
  return feats.filter((f) => f[k] === x).sort((a, b) => Math.abs(a.span - span) - Math.abs(b.span - span) || cost(a) - cost(b))[0];
}
// the tail cone of a V-tail on a wing of that span (mm): its lever arm, as long as the part stands on the printer
export const vtailCone = (span, bed) => Math.round(Math.min(0.18 * span, ((bed || 250) - 30) * 0.9));
const ADAPT = {
  // V-tail on a size without one: panels of the base design's proportions (vt_* there scale with the span), a longer tail cone; the wing keeps
  // its airfoils, whose own reflex now does part of the tail's work: less incidence, less washout
  vtail(base, d, ov) {
    const B = base.values, cone = Math.max(nums(B.cone_len)[0], vtailCone(nums(ov.span ?? B.span)[0], nums(ov.bed ?? B.bed)[2]));
    ov.cone_len = String(cone); ov.vt_inc = "-3";
    if (!nums(B.load_shape).length) ov.washout = r1(Math.max(4, nums(B.washout)[0] - 2));
    return `v_tail: panels and a ${cone} mm tail cone by the span; the airfoils are the base design's: Optimise finds ones with less reflex`;
  },
  // FPV: the donor's camera (size, tilt, mass) at the same place on the base's hatch, its flight controller (mass,
  // footprint) at the base's own position, its video transmitter beside the base's receiver
  fpv(base, d, ov) {
    const B = base.values, V = d.values;
    for (const n of ["cam_size", "cam_tilt", "cam_mass", "cam_hole"]) if (V[n] !== undefined && V[n] !== B[n]) ov[n] = V[n];
    const dx = nums(V.cam_x)[0] - nums(V.hatch_x)[0];
    ov.cam_x = `hatch_x[0] + ${r1(dx)}`;
    if (nums(V.fc_mass)[0] > nums(B.fc_mass)[0]) ov.fc_mass = V.fc_mass;
    if (Math.max(...nums(B.fc_size)) === 0 && V.fc_size) ov.fc_size = V.fc_size;
    const vtx = nums(V.extra_items)[0];
    if (vtx) ov.extra_items = `concat(${B.extra_items.replace(/\/\/[^\n]*/g, "").trim()}, [[${r1(vtx)}, rx_x]])`;
    return `cam_mount: camera, flight controller and video transmitter as ${d.path.replace(/^designs\/|\.scad$/g, "")} (camera ${r1(dx)} mm behind the hatch front)`;
  },
  // drop bay: the donor's slot and payload scaled with the root chord (payload mass with its cube), the top hatch shortened
  // to end ahead of the slot (a vase part cannot have both cut over the same X)
  drop(base, d, ov) {
    const B = base.values, V = d.values;
    const L = nums(V.drop_x)[1] - nums(V.drop_x)[0];
    // (not longer than the printer can stand its door up: the door is some 6 mm longer than the slot, more where the slot is pointed)
    const k = Math.min(nums(B.root_chord)[0]/nums(V.root_chord)[0], ((nums(ov.bed ?? B.bed)[2] || 250) - 6)/L);
    const dx = nums(V.drop_x).map((x) => x*k), pl = nums(V.payload), ps = nums(V.payload_size);
    ov.drop_x = vecs(dx);
    ov.drop_w = r1(nums(V.drop_w)[0]*k);
    ov.payload = vecs([pl[0]*k*k*k, pl[1]*k]);
    ov.payload_size = vecs(ps.map((x) => x*k));
    // the donor's belly pod (wing2200_winglet_motor_sar: pod(profile, depth) per body section) round the base's sections: the payload hangs
    // below the joiner, which a plain fuselage has no room for. Inlined (an override cannot define functions).
    const pods = [...(V.body_sections || "").matchAll(/\[\s*([\d.]+)\s*,\s*pod\(.*?\),\s*([\d.]+)\)/g)].map((m) => [+m[1], +m[2]*Math.max(1, k)]);   // (not shallower on a smaller wing: the joiner and the floor do not shrink with it)
    if (pods.length) {
      const w = "(r[0] <= 6 ? 0 : r[0] < 30 ? pow(sin(90*(r[0] - 6)/24), 2) : r[0] <= 82 ? 1 : r[0] < 100 ? pow(cos(90*(r[0] - 82)/18), 2) : 0)";
      ov.body_sections = `[for (q = ${B.body_sections.replace(/\/\/[^\n]*/g, "").trim()}) let(d = lookup(q[0], [${pods.map(([a, b]) => `[${r1(a)}, ${r1(b)}]`).join(", ")}])) `
        + `concat([q[0], [for (r = q[1]) [r[0], r[1], min(r[2], -d*${w})]]], [for (i = [2:len(q) - 1]) q[i]])]`;
    }
    const h = nums(B.hatch_x), hs = nums(B.hatch_split)[0];
    if (h[1] > dx[0] - 6) {
      const h1 = dx[0] - 6;
      ov.hatch_x = vecs([h[0], h1]);
      if (!(hs > h[0] + 20 && hs < h1 - 20)) ov.hatch_split = r1((h[0] + h1)/2);
    }
    return `drop_bay: slot and payload of ${d.path.replace(/^designs\/|\.scad$/g, "")} scaled × ${k.toFixed(2)} (root chord): ${r1(pl[0]*k*k*k)} g, `
      + `${r1(ps[0]*k)} × ${r1(ps[1]*k)} mm` + (ov.body_sections ? ", with its belly pod" : "") + (ov.hatch_x ? `; the top hatch ends at X ${r1(dx[0] - 6)}, ahead of the slot` : "");
  },
  // flaperons need 3 sections: a 2-section wing becomes root | flap | tip, the root section with the flaperon as long as the
  // two others with the elevon (fitSpan cuts it as the printer allows); the fuselage servos' drive from a design of this size with fuselage servos
  flap(base, d, ov, same) {
    if (base.sections > 2) return null;
    const B = base.values;
    const S = nums(B.span)[0]/2 - nums(B.body_width)[0]/2;
    const R = Math.round(S/2), L = Math.floor(S/4);
    Object.assign(ov, { wing_sections: "3", mid_count: "1", root_len: String(R), mid_len: String(L), flap_len: String(L), flaperon_sections: "0",
      servo_span_pos: String(+Math.min(0.6, nums(B.servo_span_pos)[0] * (S - nums(B.root_len)[0]) / L).toFixed(4)) });   // (the wing servo where it was)
    return "flaperon: 3 sections per wing (root | flap | tip), the flaperon on the root section";
  },
};

// the VLM neutral point's distance aft of the lifting line's (np_shift, tools/vlm_wing.py) of each base design without and
// with winglets (they move it aft): a design switched from one to the other needs the other value, or its CG target is wrong
const NP_SHIFT = {
  wing1000_fin_motor: [7.8, 13.2], wing1000_fin_motor_bodyservo: [7.7, 11.4], wing1000_fin: [7.7, 11.4], wing1000_fin_freeflight: [7.7, 11.4],
  wing1000_fin_winglet: [7.7, 11.2], wing1000_fin_winglet_rod3: [7.7, 11.4], wing1000_fin_winglet_motor_fpv: [5.1, 7.9],
  wing1860_fin_motor: [10.4, 15.0], wing2200_winglet_motor_sar: [10.8, 25.0], wing2500_winglet_motor_flaperon: [11.7, 26.8],
};
const short = (p) => p.replace(/^designs\/|\.scad$/g, "");

// The control-surface settings that need each other (lib/layout.scad, lib/fservo.scad assert them): the changes that go with
// setting parameter name to value, given the present values: value(n) -> expression. {parameter: expression}; empty: none.
export function controlPartners(name, value, present) {
  const v = (n) => (n === name ? value : present(n) ?? "").trim(), out = {};
  const four = +v("wing_sections") > 2, set = (n, x) => { if (v(n) !== x) out[n] = x; };
  if (name === "flaperon" && value.trim() === "true") {
    set("elevon_root", "false"); set("servo_place", '"fuselage"');         // the fuselage servos drive the flaperons
  }
  if (name === "elevon_root" && value.trim() === "true") {
    set("flaperon", "false");
    if (four) set("hinge_stations", "[]");                                  // one elevon part per wing section: two hinges each
  }
  // free flying: no control surfaces, and nothing that needs a remote control; back from it a wing in one part gets its elevon from the root
  if (name === "servo_place" && unq(value) === "none") { set("flaperon", "false"); if (present("drop_bay") !== undefined) set("drop_bay", "false"); }
  if (name === "drop_bay" && value.trim() === "true" && unq(v("servo_place")) === "none") { set("servo_place", '"wing"'); if (v("wing_sections") === "1") set("elevon_root", "true"); }
  if (name === "servo_place" && unq(value) === "wing" && v("wing_sections") === "1") set("elevon_root", "true");
  if (name === "elevon_root" && value.trim() === "false" && unq(v("servo_place")) === "fuselage" && v("flaperon") !== "true") set("servo_place", '"wing"');
  if (name === "flaperon" && value.trim() === "false" && unq(v("servo_place")) === "fuselage" && v("elevon_root") !== "true") set("servo_place", '"wing"');
  if (name === "servo_place" && unq(value) === "fuselage" && v("flaperon") !== "true" && v("elevon_root") !== "true") {
    set("elevon_root", "true");                                             // they turn the elevon at the root face
    if (four) set("hinge_stations", "[]");
  }
  if (name === "servo_place" && unq(value) === "wing") set("flaperon", "false");
  if (name === "wing_sections") {
    if (value.trim() !== "4") set("mid_count", "1");
    if (+value < 3) set("flaperon", "false");
    if (+value === 1 && unq(v("servo_place")) !== "none") set("elevon_root", "true");                           // one part per panel: the control surface runs along all of it
  }
  if (name === "elevon_root" && value.trim() === "false" && v("wing_sections") === "1" && unq(v("servo_place")) !== "none") set("wing_sections", "2");
  return out;
}

// ---- the wingspan
export const SPAN = [500, 3000];           // mm: the wizard's range
// the repository size (span) a design of this span starts from: the nearest by ratio
export const sizeOf = (feats, span) => [...new Set(feats.map((f) => f.span))].sort((a, b) => Math.abs(Math.log(a / span)) - Math.abs(Math.log(b / span)))[0];
// The wing panel (root face to tip, S mm) in as few sections as the printer can stand up: 1 (the whole panel), 2 (root | outer),
// 3 (root | flap | tip), 4 or more (root | mid ... | flap | tip); at least min of them (flaperons: 3, an elevon on the outer wing
// only: 2); wl: with winglets, whose sleeve stands on the tip (without them a wing in one part may use the whole height).
// Returns {S, n, R: length of the root section, L: of the others}
const SLEEVE = 12, HEAD = 2;               // mm: the joint sleeve on top of a section, room left under the printer's height
export function wingSections(base, span, bed, min = 1, wl = true) {
  const S = (span - nums(base.values.body_width)[0]) / 2, max = nums(bed)[2] - SLEEVE - HEAD;
  const n = Math.max(min, S <= max + (wl ? 0 : SLEEVE) ? 1 : Math.max(2, Math.ceil(S / max)));
  // (3: the root section as long as it can be, up to half the panel: the elevon on the other two is then not longer than it needs to be)
  const R = n === 3 ? Math.round(Math.min(max, S / 2)) : Math.ceil(S / n);
  return { S, n, R, L: n === 3 ? Math.ceil((S - R) / 2) : Math.ceil(S / n), max };
}
// The base's wing (ov: what the configuration already changed) at the wanted span and printer: nothing changes at the base's own
// span when its sections fit. The chords and the fuselage stay; lengths along the span follow the panel.
function fitSpan(base, ov, c, want) {
  const V = (n) => ov[n] ?? base.values[n], num = (n) => nums(V(n))[0], bed = c.bed || base.values.bed;
  const S0 = (base.span - num("body_width")) / 2, k0 = num("wing_sections"), four = k0 > 2, mids = k0 === 4 ? num("mid_count") || 1 : 0;
  const s1 = k0 === 1 ? 0 : num("root_len"), s2 = four ? s1 + mids * num("mid_len") : s1, s3 = four ? s2 + num("flap_len") : S0;
  const w = wingSections(base, c.span, bed, want.flap ? 3 : want.eroot || want.servo === "none" ? 1 : 2, want.winglet), { S, n, R, L, max } = w;
  const tallest = Math.max(s1, mids ? num("mid_len") : 0, four ? num("flap_len") : 0, S0 - (four ? s3 : s2) + (want.winglet ? 0 : -SLEEVE));
  if (c.span === base.span && tallest <= max + HEAD && (four ? 3 + mids : k0) <= n) return [];
  const notes = [], set = (k, x) => { ov[k] = String(x); };
  set("span", c.span);
  // the outer (flap) section's start (2 sections: where the base has it, if both fit)
  const cut = k0 === 2 && Math.max(s1, S0 - s1) * S / S0 <= max ? s1 / S0 : 0.5;
  const n2 = n === 1 ? 0 : n === 2 ? Math.round(cut * S) : R + L * (n - 3);
  const len = n < 3 ? S - n2 : L, len0 = four ? num("flap_len") : S0 - s1;
  if (n !== Math.min(4, k0)) set("wing_sections", Math.min(4, n));
  if (n < 4 && mids) set("mid_count", 1);
  if (n === 2) set("root_len", n2);
  else if (n === 3) { set("root_len", R); set("flap_len", L); if (want.flap) set("flaperon_sections", 0); }
  else if (n > 3) {
    set("mid_count", n - 3); set("root_len", L); set("mid_len", L); set("flap_len", L);
    if (want.flap) set("flaperon_sections", n > 4 ? 2 : 0);
  }
  // the hinge axis: its outer point as far from the tip; the rods: to the same fraction of the panel, or as far beyond the tip as before
  // (into the winglet); the rear one, where it ends near the outer section's start (short of the servo bay), as far from that
  // (the sweep: the tip as far aft as the base's, so the neutral point, and with it the battery, stay where the fuselage has them)
  if (S !== S0) set("sweep", +Math.min(24, Math.atan(Math.tan(num("sweep") * Math.PI / 180) * S0 / S) * 180 / Math.PI).toFixed(1));
  set("hinge_axis_s", +(S - (S0 - num("hinge_axis_s"))).toFixed(1));
  const rod = (e) => (e >= S0 - 20 ? S - (S0 - e) : e * S / S0), m = num("main_spar_end"), q = num("rear_spar_end");
  set("main_spar_end", Math.round(rod(m)));
  set("rear_spar_end", Math.round(q >= S0 - 20 ? rod(q) : Math.min(n === 1 ? q * S / S0 : n2 + (q - s2), n < 3 ? S - 40 : n2 + L - 8)));
  if (num("servo_span_pos") !== undefined) {
    // (as far from the section's start; one part: at the same fraction of the panel)
    const p = num("servo_span_pos") * len0;
    set("servo_span_pos", +Math.min(0.6, (n === 1 ? (s2 + p) * S / S0 : p) / len).toFixed(4));
  }
  for (const k of ["hinge_stations", "flaperon_hinge_stations"]) if (V(k) !== undefined) set(k, "[]");
  notes.push(`span ${c.span} mm: the wing of ${short(base.path)} (${base.span} mm) ${S === S0 ? "cut for this printer" : `with ${S > S0 ? "longer" : "shorter"} panels`}, ${n === 1 ? "each panel printed in one part" : `${n} sections per side`}, hinges placed automatically`);
  if (c.span > 1.1 * base.span) notes.push("a longer wing bends the rods more: run the optimiser, it sizes the spars (and the hinges)");
  return notes;
}

// The wing of a design (values: parameter -> expression; start: those it was made with) at another span or printer: { parameter: expression }
// for the parameters of FIT. Cut from the start's wing while nobody changed it since (so going back to a span gives the same wing again), else from the present one.
const FIT = ["span", "bed", "wing_sections", "mid_count", "root_len", "mid_len", "flap_len", "flaperon_sections", "sweep", "hinge_axis_s", "main_spar_end", "rear_spar_end", "servo_span_pos", "hinge_stations", "flaperon_hinge_stations"];
export function fitWing(values, start, span, bed) {
  const on = (n) => (values[n] ?? "").trim() === "true", want = { flap: on("flaperon"), eroot: on("elevon_root"), winglet: on("winglet"), servo: unq(values.servo_place) };
  const own = ["flaperon", "elevon_root", "servo_place"].every((k) => values[k]?.trim() === start[k]?.trim());
  const cut = (from, sp, bd) => {
    const ov = {};
    fitSpan({ path: "", values: from, span: nums(from.span)[0] }, ov, { span: sp, bed: bd }, want);
    const kept = (k) => (/hinge_stations$/.test(k) && !own ? values : from)[k];        // (other control surfaces than at the start: their hinges)
    return Object.fromEntries(FIT.filter((k) => from[k] !== undefined).map((k) => [k, k === "bed" ? bd : ov[k] ?? kept(k)]));
  };
  const now = cut(start, nums(values.span)[0], values.bed), same = (a, b) => a.trim() === b.trim();
  return cut(Object.keys(now).every((k) => /hinge_stations$/.test(k) || same(now[k], values[k])) ? start : values, span, bed);
}

// base design + overrides for a configuration {span, motor, stab, control, bed}
export function resolveConfig(feats, c) {
  const want = wantFlags(c), free = want.servo === "none";
  if (!free) feats = feats.filter((f) => !f.free);                          // (a free-flying design is no start for one with elevons)
  const size = sizeOf(feats, c.span);
  const same = feats.filter((f) => f.span === size);
  const cost = (f) => Object.entries(want).reduce((s, [k, x]) => s + (f[k] === x ? 0 : WEIGHT[k] + (k === "servo" && want.flap ? (want.vtail ? 2.5 : 1) : 0)), 0);   // (a fuselage shaped for the servo pods first)
  const base = same.slice().sort((a, b) => cost(a) - cost(b) || a.path.length - b.path.length)[0];
  const ov = {};
  const notes = [];
  let dn;
  for (const [k, x] of Object.entries(want)) {
    if (base[k] === x) continue;
    ov[FLAG_PARAM[k]] = k === "servo" ? `"${x}"` : String(x);
    const comp = COMPANIONS[k] || (ADAPT[k] ? () => false : null);
    if (!comp) continue;
    // donor: a design of this size with the feature as wanted
    // (for the winglets: with the servos where they are wanted, whatever its mission - its rods end clear of them)
    const rank = (f) => cost(f) - (k === "winglet" ? (f.fpv !== want.fpv ? WEIGHT.fpv : 0) + (f.drop !== want.drop ? WEIGHT.drop : 0) : 0);
    const donor = same.filter((f) => f[k] === x && f !== base).sort((a, b) => rank(a) - rank(b))[0];
    if (k === "flap" && x && base.sections < 3) {
      notes.push(ADAPT.flap(base, null, ov, same));
    }
    if (k === "servo" && want.flap) continue;                                // (both kinds of servo: below)
    if (donor) {
      let n = 0;
      for (const [name, v] of Object.entries(donor.values))
        if (comp(name) && base.values[name] !== undefined && base.values[name] !== v) { ov[name] = v; n++; }
      if (n) notes.push(`${FLAG_PARAM[k]}: ${n} value${n > 1 ? "s" : ""} from ${donor.path.replace(/^designs\/|\.scad$/g, "")}`);
    } else if (k === "servo" && free) {
      notes.push("servo_place: none - free flying: no elevons, hinges, servos, receiver");
    } else if (k === "servo" && x === "fuselage" && base.drop) {
      notes.push("servo_place: the fuselage servos lie on the hinge axis beside the drop bay");
    } else if (ADAPT[k] && x && k !== "flap" && (dn = nearest(feats, k, x, c.span, cost))) {
      notes.push(ADAPT[k](base, dn, ov, same));
    } else if (k === "motor" && !x) {
      ov.motor_mass = "0";
      notes.push("glider: motor_mass = 0; check the battery (battery_*)");
    } else if (x) {
      notes.push(`${FLAG_PARAM[k]}: no design of this size has it - default values of wing1860_fin_motor, check them`);
    }
  }
  // flaperons: fuselage servos for them, wing servos for the elevons (as a design of this size with wing servos has them)
  if (want.flap && base.servo === "fuselage" && !base.flap) {
    const d = same.filter((f) => f.servo === "wing" || f.flap).sort((p, q) => cost(p) - cost(q))[0];
    if (d) { for (const [n, v] of Object.entries(d.values)) if (((COMPANIONS.servo(n) && !n.startsWith("fservo_")) || n === "servo_chord_pos" || n === "servo_span_pos") && base.values[n] !== v) ov[n] = v; notes.push(`wing servos: as ${short(d.path)}`); }
    for (const n of ["size", "shaft", "arm", "arm_w", "mass"]) if (!nums(base.values[`fservo_${n}`]).some((x) => x > 0)) ov[`fservo_${n}`] = base.values[`servo_${n}`].replace(/\/\/[^\n]*/g, "").trim();
  }
  // fuselage servos: an SG90-size servo in the pod's bay (as every design with fuselage servos has), the wing servos keep their own
  if (want.servo === "fuselage") {
    const V = (n) => ov[n] ?? base.values[n] ?? "", sized = (f) => nums(f.values.fservo_size).length === 3;
    if (nums(V("fservo_size")).length !== 3 && (want.flap || nums(V("servo_size"))[1] < 20)) {
      const d = nearest(feats.filter(sized), "servo", "fuselage", c.span, cost) ?? feats.find(sized);
      for (const [n, v] of Object.entries(d.values)) if (/^fservo_(size|shaft|arm|arm_w|mass|case_aft)$/.test(n) && base.values[n] !== v) ov[n] = v;
      notes.push(`fuselage servos: as ${short(d.path)} (fservo_size ...)`);
    }
  }
  if (!free && ["servo", "eroot", "flap"].some((k) => want[k] !== base[k])) for (const n of ["hinge_stations", "flaperon_hinge_stations"]) ov[n] = "[]";
  // a full-span elevon on 4 sections is one part per wing section: two hinges per part, clear of the joint pins
  if (want.eroot && base.sections > 2 && !base.eroot) {
    notes.push("elevon_root: one elevon part per wing section, two hinges each (hinge_stations = [])");
    // (tools/aeroelastic.py on the 2.2 m wing: roll effectiveness at the dive speed 0.12, with wing servos 0.4, flaperons 0.5)
    if (want.servo === "fuselage") notes.push("a full-span elevon this long twists when it is driven from the root only: weak roll control at high speed and less flutter margin - flaperons or wing servos are stiffer (make aeroelastic)");
  }
  const nps = NP_SHIFT[short(base.path)];
  if (want.winglet !== base.winglet) {
    if (nps) { ov.np_shift = String(nps[+want.winglet]); notes.push(`np_shift: ${ov.np_shift} mm, the neutral point of this wing ${want.winglet ? "with" : "without"} winglets (VLM)`); }
    else notes.push("np_shift: the neutral point moves with the winglets - check it with the VLM (make vlm)");
  }
  // (a payload design's margin covers the CG with and without its payload: without a bay the usual 10 %)
  if (base.drop && !want.drop && nums(base.values.target_sm)[0] > 10) ov.target_sm = "10";
  // (a payload bay in a larger base: the bay lies ahead of its CG, which moves aft with the drop - the donor's margin leaves room for that)
  if (want.drop && !base.drop && size > 2000) { const d = nearest(feats, "drop", true, size, () => 0); if (d) ov.target_sm = String(nums(d.values.target_sm)[0]); }
  if (c.bed && c.bed !== base.values.bed) ov.bed = c.bed;
  notes.push(...fitSpan(base, ov, c, want));
  return { base: base.path, overrides: ov, notes, fuselageServos: want.servo === "fuselage", exact: cost(base) === 0 && c.span === size };
}

// ---------------------------------------------------------------- balance
// The values the balance needs from an evaluation of the design.
export const BALANCE_VALUES = ["body_width", "hinge_axis_s", "HS_SS", "EL_S0", "EL_S1", "elevon_cap", "flaperon", "HS_SEAT", "HS_NEED", "main_spar_end", "rear_spar_end", "rear_spar_root_pos", "rear_spar_end_pos", "s2", "S", "root_fillet", "servo_span_pos", "servo_chord_pos", "SV_ROOM", "SV_BAY_S", "root_chord", "ribgrid", "hinge_pos", "main_spar_pos", "tip_thickness_scale", "hinge_gap", "CAM_FIT", "CAM_XA", "X_BATT_TGT", "X_BATT_BUILT", "CG_TGT", "NP", "np_shift", "MAC", "tail_ballast", "battery_size", "BAY", "X_NOSE", "body_split", "bed", "target_sm", "SM_BUILT", "battery_mass", "nose_ext", "body_mid_len", "ledge_len", "hatch_split", "hatch_x", "HATCH_XS", "BM_ROOM", "FREE", "trim_shift", "FF_WASHOUT", "washout", "LS_ON", "SM_TGT", "tail_x"];
// batteries for a glider (typical LiPo packs: they feed the receiver and servos and balance the design): [name, g, cells, [length, width, height] mm]
const PACKS = [["3S 2200", 185, 3, [107, 34, 24]], ["3S 1800", 150, 3, [105, 34, 19]], ["2S 2200", 125, 2, [106, 34, 16]], ["2S 1800", 100, 2, [100, 34, 14]],
  ["2S 1300", 80, 2, [73, 34, 15]], ["2S 850", 50, 2, [58, 30, 14]], ["2S 450", 28, 2, [57, 17, 14]], ["2S 300", 19, 2, [54, 17, 12]]];
// the pack, lighter than the present battery and through the same hatch, that leaves a nose-heavy design closest to its target
// CG (null: none is better). The position it needs follows from the moment, its bay from its length; the nose can grow by room.
function pickPack(v, room) {
  const m0 = v.battery_mass, [L0, W0, H0] = v.battery_size;
  const off = (m, L) => {                                  // mm the CG misses its target, times the AUW
    const x = v.CG_TGT + (v.X_BATT_TGT - v.CG_TGT) * m0 / m, d = (L0 - L) / 2;
    return m * Math.max(0, x - (v.BAY[1] + d), v.BAY[0] - d - room - x);
  };
  let best = null, o = off(m0, L0) - 1;
  for (const p of PACKS.filter(([, m, , [, w, h]]) => m < m0 - 1 && w <= W0 && h <= H0)) {
    const q = off(p[1], p[3][0]);
    if (q < o - 1) { best = p; o = q; }
  }
  return best;
}
// a fuselage d mm wider at the same span: what lies near the tip, measured from the root face, moves in with it
export const wider = (v, d) => ({ body_width: String(Math.round(v.body_width + d)), ...Object.fromEntries(["main_spar_end", "hinge_axis_s", ...(v.rear_spar_end > 0.8 * v.main_spar_end ? ["rear_spar_end"] : [])].filter((n) => v[n] > 0).map((n) => [n, r1(v[n] - d / 2)])) });
// What a change of size leaves a little off, put right on the evaluated design: a spar rod's end that lies where the airfoil has
// become too thin for it (shorter), a root section just too long for the bed (less root fairing), a wing servo that does not sit
// well in its cell of the rib grid (moved along the span). {overrides, e: the last evaluation, notes}
async function repair(r, evaluate, front) {
  const ov = { ...r.overrides }, notes = [], fail = (e, re) => e.fails.some((l) => re.test(l));
  const count = (x) => x.fails.filter((l) => !/^stability/.test(l)).length;               // (the balance follows)
  let e = await evaluate(r.base, ov, front);
  // (a scaled payload: the release's SG90 needs the room ahead of a 500 ml bottle's shoulder)
  if (fail(e, /payload release[,( ]/)) {
    ov.drop_release = "false";
    e = await evaluate(r.base, ov, true);
    notes.push("drop_release: false, the release servo does not fit beside a payload this small: fit your own release over the bay");
  }
  const loop = async (re, name, steps, note) => {
    if (!fail(e, re)) return;
    const old = ov[name], n0 = count(e);
    for (const x of steps(e.values)) {
      ov[name] = String(x);
      let q; try { q = await evaluate(r.base, ov, true); } catch { continue; }          // (an assertion: not that value)
      if (!fail(q, re) && count(q) < n0) { e = q; notes.push(`${name}: ${x}, ${note}`); return; }
    }
    if (old === undefined) delete ov[name]; else ov[name] = old;
  };
  const shorter = (k) => (v) => [0.97, 0.93, 0.88, 0.82, 0.75, 0.67, 0.58].map((f) => Math.round(v[k] * f)).filter((x) => x > v.s2 + 8).concat([Math.round(v.s2) + 4]);
  const rods = async (last = false) => {
    await loop(/main spar: rod.*TOO THIN/, "main_spar_end", shorter("main_spar_end"), "the main rod ends where the wing still holds it");
    await loop(/rear spar: rod.*TOO THIN/, "rear_spar_end", shorter("rear_spar_end"), "the rear rod ends where the wing still holds it");
    // full-span elevons and flaperons bring the hinge face to the root: the rear rod ahead of it, and behind the wing servo's
    // pocket; where both do not fit (the pocket can move forward by its room to the main rod) the rod ends before the pocket
    const face = /^rear spar and hinge face/, own = (x) => x.fails.filter((l) => !/^(stability|servo (box|bay)|rear spar and)/.test(l)).length;
    const clash = (x) => { const m = x.values.SV_ROOM; return Array.isArray(m) && 0.65 - m[5] > Math.max(0, m[0] - 0.65); };   // (the way it must go > its room)
    const thin = last && fail(e, /^rear spar: rod.*TOO THIN/), bad = fail(e, face) || clash(e);   // (forward, the section is thicker)
    if (bad || thin) {
      const n0 = own(e) - (bad ? 0 : 1), v = e.values;
      const line = (a, b, end) => ({ rear_spar_root_pos: String(a), rear_spar_end_pos: String(b), ...(end ? { rear_spar_end: String(end) } : {}) });
      const end = v.SV_BAY_S && v.SV_BAY_S < v.rear_spar_end ? Math.floor(v.SV_BAY_S - 3) : 0;
      const tries = [[62, 57], [60, 54], [58, 52], [55, 50], [52, 48], [50, 48], [48, 45], [46, 42]].filter(([a]) => a < v.rear_spar_root_pos).map(([a, b]) => line(a, b, end));
      if (end) tries.unshift({ rear_spar_end: String(end) });
      for (const o of tries) {
        let q; try { q = await evaluate(r.base, { ...ov, ...o }, true); } catch { continue; }
        if (!fail(q, face) && !clash(q) && own(q) <= n0) {
          Object.assign(ov, o); e = q;
          notes.push(`${Object.entries(o).map(([n, x]) => `${n} ${x}`).join(", ")}: the rear rod ahead of the hinge face${q.values.SV_ROOM ? " and clear of the servo's pocket" : ""}`);
          break;
        }
      }
    }
  };
  await rods();
  await loop(/^(root|wing): .*DOES NOT FIT/, "root_fillet", (v) => [0.9, 0.8, 0.65, 0.5].map((f) => Math.round(v.root_fillet * f)), "a shorter root fairing, so the root section fits the bed");
  // the wing servo's pocket, by the design's own margins (SV_ROOM, lib/report.scad), step by step: between the main spar's tube and the
  // hinge face along the chord, the hinge a little further aft (and the main rod forward) where the room does not suffice; a slightly larger rib grid cell where
  // the servo is tight in it; a thicker tip where the wing is too thin for the box
  const bay = /^servo (box|bay)/;
  if (fail(e, bay) && Array.isArray(e.values.SV_ROOM)) {
    const o = {}, tip0 = e.values.tip_thickness_scale;
    // (the fuselage servos' height and way in are seen to at the end: late(); a rod that now ends where the wing is too thin right after this: rods())
    const other = (x) => x.fails.filter((l) => !/^(stability|fuselage servos|fitting the second|(main|rear) spar: rod.*TOO THIN)/.test(l)).length, n0 = other(e);
    let q = e;
    for (let k = 0; k < 6 && fail(q, bay); k++) {
      const w = q.values, [ms, mh, fit, h, post, mr] = w.SV_ROOM, mf = Math.min(mh, mr), pc = 100 / w.root_chord, grow = Math.ceil(Math.max(0, -fit * 4 + (fit < 0 ? 0.5 : 0), -post * 5)) / 2;
      if (grow) o.ribgrid = String(w.ribgrid + grow);                                   // (half of it on each side)
      const front = ms - grow / 2 - 0.65, rear = (mf > 90 ? 20 : mf) - grow / 2 - 0.65, room = front + rear;
      // (with fuselage servos the hinge no further aft than their pod and the hinge seats allow, as long as the main rod can go forward)
      const want = room < 0 ? 1.25 * (0.4 - room) * pc : 0, aft = Math.max(0, Math.min((!r.fuselageServos ? 80 : k && w.main_spar_pos - want < 18.5 ? 78.5 : 77.5) - w.hinge_pos, want));
      if (aft > 0) o.hinge_pos = String(+(w.hinge_pos + aft).toFixed(2));
      const fwd = Math.min(want - aft, w.main_spar_pos - 18.5);                            // (the rest: the main rod further forward)
      if (want > 0 && fwd > 0.05) o.main_spar_pos = String(+(w.main_spar_pos - fwd).toFixed(2));
      const back = room < 0 ? -front - Math.max(0, fwd) / pc / 1.15 : h < 0 && front > 0 ? -Math.min(front, 3) : front < 0 ? -front : Math.min(0, rear);
      if (Math.abs(back) > 0.05) o.servo_chord_pos = String(+(w.servo_chord_pos + 1.15 * back * pc).toFixed(2));
      if (h < 0) o.tip_thickness_scale = String(+Math.min(1.4 * tip0, w.tip_thickness_scale + (0.15 - h) / 7).toFixed(3));
      try { q = await evaluate(r.base, { ...ov, ...o }, true); } catch { break; }
    }
    if (!fail(q, bay) && other(q) < n0) {
      Object.assign(ov, o); e = q;
      notes.push(`wing servo: ${Object.entries(o).map(([n, x]) => `${n} ${x}`).join(", ")}, so its pocket fits between the spar and the hinge`);
    }
  }
  await rods(true);                                     // (the thicker tip may hold them now)
  await loop(/clearance to the hinge face.*TOUCHES/, "hinge_gap", (v) => [0.1, 0.2].map((d) => r1(v.hinge_gap + d)), "the elevon turns freely in the hinge face");
  // the hinges' seats: a leaf cut short by the rear rod in the wing: the rod further forward; the elevon too thin for them: the hinge
  // axis forward (with the wing servo's pocket and the main rod by the same way), then a thicker tip
  if (fail(e, /^hinge seats/) && Array.isArray(e.values.HS_SEAT)) {
    const v = e.values, short = (k) => v.HS_SEAT[k] < v.HS_NEED[k], tries = [];
    // (first the outermost hinge out of a tip too thin for it: the straight hinge axis then follows the hinges that are left inboard)
    const ss = v.flaperon ? [] : v.HS_SS ?? [], out = ss[ss.length - 1], gap = out - ss[ss.length - 2];
    // (and where the rear rod cuts a leaf short as well: that rod forward, too)
    const rod = (d) => (d ? { rear_spar_root_pos: r1(v.rear_spar_root_pos - d), rear_spar_end_pos: r1(v.rear_spar_end_pos - d) } : {});
    if (ss.length > 2 && ss.every(Number.isFinite) && (short(0) || short(1) || short(2))) for (const d of short(2) ? [0, 2, 4, 6] : [0]) for (const k of [0.25, 0.4, 0.55])
      tries.push({ ...rod(d), hinge_stations: `[${[...ss.slice(0, -1), out - k * gap].map((s) => +((s - v.EL_S0) / (v.EL_S1 - v.elevon_cap - v.EL_S0)).toFixed(4)).join(", ")}]` });
    if (short(2)) for (const d of [1, 2, 3.5, 5]) tries.push({ rear_spar_end_pos: r1(v.rear_spar_end_pos - d) });
    const aft = (d) => ({ hinge_pos: String(+(v.hinge_pos - d).toFixed(2)), ...(Array.isArray(v.SV_ROOM) ? { servo_chord_pos: String(+(v.servo_chord_pos - d).toFixed(2)), main_spar_pos: String(+(v.main_spar_pos - d).toFixed(2)) } : {}) });
    for (const d of [0.7, 1.5, 2.5, 4]) tries.push(aft(d), ...(d > 1 ? [{ ...aft(d), rear_spar_end_pos: r1(v.rear_spar_end_pos - d) }] : []));
    for (const t of [1.08, 1.16, 1.25, 1.35]) tries.push({ tip_thickness_scale: String(+(v.tip_thickness_scale * t).toFixed(3)) });
    // (both, for a thin wing with full-span elevons; the pocket and the main rod by a little more, so the pocket keeps its room on both sides)
    const both = (d, t) => ({ ...aft(d), tip_thickness_scale: String(+(v.tip_thickness_scale * t).toFixed(3)),
      ...(Array.isArray(v.SV_ROOM) ? { servo_chord_pos: String(+(v.servo_chord_pos - 1.375 * d).toFixed(2)), main_spar_pos: String(+Math.max(18.5, v.main_spar_pos - 1.45 * d).toFixed(2)) } : {}) });
    tries.push({ ...aft(4.5), tip_thickness_scale: String(+(v.tip_thickness_scale * 1.12).toFixed(3)) }, both(2, 1.2));
    for (const o of tries) {
      let q; try { q = await evaluate(r.base, { ...ov, ...o }, true); } catch { continue; }
      if (!fail(q, /^hinge seats/) && count(q) < count(e)) {
        Object.assign(ov, o); e = q;
        notes.push(`${Object.entries(o).map(([n, x]) => `${n} ${x}`).join(", ")}: every hinge has material on both sides to be glued to`);
        break;
      }
    }
  }
  // the elevon's joint pin through a hinge slot (short sections): a shorter pin leaves the room for the hinges
  await loop(/^elevon joint pin/, "elevon_pin", () => ["[2, 19]", "[2, 15]", "[2, 11]"], "a shorter pin across the elevon's joint, clear of the hinges");
  // (after the balance: the longer nose moves the cavity's walls a little) the fuselage servos where the fuselage is higher
  // (with the wing servo's pocket and the main rod by the same way, so the room between them stays)
  const late = async (x) => {
    e = x;
    // (nothing else may fail for it but the servos' height, seen to below; the wing gets a little shorter: a slightly thicker tip keeps the hinge seats)
    if (fail(e, /^fitting the second/)) {
      const rest = (x) => x.fails.filter((l) => !/^(stability|fuselage servos|fitting the second)/.test(l)).length, n0 = rest(e), v = e.values;
      for (const [d, t] of [4, 5, 6, 8, 12, 16, 24].flatMap((w) => [1, 1.02, 1.05].map((k) => [w, k]))) {
        const o = { ...wider(v, d), ...(t > 1 ? { tip_thickness_scale: String(+(v.tip_thickness_scale * t).toFixed(3)) } : {}) };
        let q; try { q = await evaluate(r.base, { ...ov, ...o }, true); } catch { continue; }
        if (!fail(q, /^fitting the second/) && rest(q) <= n0) { Object.assign(ov, o); e = q; notes.push(`body_width: ${o.body_width}, a wider fuselage: the second servo in its cradle gets past the first`); break; }
      }
    }
    for (const d of [0.4, 0.8, 1.5, 2.5, 4]) {
      if (!fail(e, /^fuselage servos/)) break;
      const v = e.values, wing = Array.isArray(v.SV_ROOM), o = { hinge_pos: String(+(v.hinge_pos - d).toFixed(2)) };
      if (wing) Object.assign(o, { main_spar_pos: String(+(v.main_spar_pos - d).toFixed(2)), servo_chord_pos: String(+(v.servo_chord_pos - d).toFixed(2)) });
      let q; try { q = await evaluate(r.base, { ...ov, ...o }, true); } catch { continue; }
      if (!fail(q, /^fuselage servos/) && count(q) < count(e)) { Object.assign(ov, o); e = q; notes.push(`hinge_pos: ${o.hinge_pos}, the fuselage servos sit where the fuselage is higher`); }
    }
    // the camera where the hatch is wide enough for its mount: further aft on it
    if (fail(e, /^FPV camera mount/) && Array.isArray(e.values.CAM_FIT)) {
      const v = e.values, old = ov.cam_x, n0 = count(e);
      for (let d = 5; d <= v.CAM_FIT[1]; d += 5) {
        ov.cam_x = r1(v.CAM_XA + 2 + v.nose_ext + d);
        let q; try { q = await evaluate(r.base, ov, true); } catch { continue; }
        if (!fail(q, /^FPV camera mount/) && count(q) < n0) { e = q; notes.push(`cam_x: the camera ${d} mm further aft, where the hatch is wide enough for its mount`); return e; }
      }
      if (old === undefined) delete ov.cam_x; else ov.cam_x = old;
    }
    return e;
  };
  await late(e);
  return { overrides: ov, e, notes, late };
}
// The battery into its bay at the target static margin: evaluate, and where the battery must sit ahead of the bay lengthen
// the nose (nose_ext; beyond the printer's height with a third fuselage section, body_mid_len), where a glider is nose-heavy take a smaller battery (PACKS).
// evaluate(base, overrides, front: ahead of the queue) -> {fails, values}; returns {overrides, fails, notes}
// A nose extension the battery no longer needs (it sits behind its bay) is taken back; what then still misses the aft end becomes the
// target, up to SM_FRONT: the margin the bay really gives.
// slack: a design whose battery reaches its bay, balanced within this many % of static margin of its target (and stable), keeps its
// battery where it is (web/fix.mjs and the optimiser; 0 for a new design, whose margin is still to be set)
const SM_FRONT = 15;
const FF_MAX = 16;                         // deg: the most washout a free-flying wing gets
// The neutral point the margins are measured from is the lifting line's moved by np_shift, a figure of the vortex lattice for one wing: a
// design of another span, sweep or winglet that inherits it balances on the wrong point (a 0.58 m wing with the 1 m wing's: 17 % static
// margin where the report says 9 %). evaluate also returns np, the browser lattice's neutral point (src/lateral.js; 0.3 to 1.7 % of the MAC ahead of
// tools/vlm_wing.py on the supplied designs: NP_LAG makes up the mean): beyond NP_TOL (% MAC) from the design's, np_shift is set from it
export const NP_TOL = 2.5, NP_LAG = 1;
// free flying: how far (% MAC, + aft) the lattice's zero-trim CG lies from the design's; beyond FREE_TOL trim_shift is set from it. SM_FREE: the margins allowed
export const FREE_TOL = 1.5, SM_FREE = [5, 20], SM_FREE_FRONT = 17;     // (.._FRONT: accepted where the battery cannot go further aft; the washout then follows)
export const freeOff = (cg0, v) => (v.FREE && Number.isFinite(cg0) ? (cg0 - v.CG_TGT) / v.MAC * 100 : 0);
export const npOff = (np, v) => (np - v.NP - v.np_shift) / v.MAC * 100 + NP_LAG;
export async function balance(r, motor, evaluate, front = false, slack = 0) {
  const p = await repair(r, evaluate, front), ov = p.overrides, notes = p.notes;
  // (o: its np_shift is set where the neutral point has moved from the design's; a longer nose moves it forward, too)
  const own = async (o, known = null) => {
    let q = known ?? await evaluate(r.base, o, true), w = q.values;
    if (Number.isFinite(q.np) && Math.abs(npOff(q.np, w)) > NP_TOL) { o.np_shift = r1(q.np + NP_LAG / 100 * w.MAC - w.NP); q = await evaluate(r.base, o, true); w = q.values; }
    // free flying: the CG where the lattice says it flies by itself (trim_shift), and the washout that gives the margin target_sm there
    // without an elevon (lib/estimate.scad: FF_WASHOUT); each moves the other a little
    if (w.FREE && w.LS_ON && !(w.SM_TGT >= SM_FREE[0] && w.SM_TGT <= SM_FREE[1])) { o.load_shape = "[]"; q = await evaluate(r.base, o, true); w = q.values; }
    for (let k = 0; w.FREE && k < 4; k++) {
      const off = freeOff(q.cg0, w), x = +Math.min(FF_MAX, Math.max(0, w.FF_WASHOUT)).toFixed(1), twist = !w.LS_ON && Number.isFinite(x) && Math.abs(w.SM_TGT - w.target_sm) > 0.3 && Math.abs(x - w.washout) >= 0.1;
      const shift = Math.abs(off) > (k ? 0.5 : FREE_TOL);
      if (!twist && !shift) break;
      if (shift) o.trim_shift = r1(w.trim_shift + off / 100 * w.MAC); else o.washout = String(x);
      q = await evaluate(r.base, o, true); w = q.values;
    }
    return q;
  };
  const v0 = p.e.values, off0 = Number.isFinite(p.e.np) ? npOff(p.e.np, v0) : 0;
  let e = await own(ov, p.e), v = e.values, ext = 0, bat = null;
  const ahead = (q) => Math.max(q.BAY[0] - q.X_BATT_TGT, q.BAY[0] - q.BAY[1]), behind = (q) => q.X_BATT_TGT - q.BAY[1];
  const good = (q) => q && Array.isArray(q.BAY) && [q.X_BATT_TGT, ...q.BAY].every(Number.isFinite);
  const near = (q) => slack > 0 && good(q) && ahead(q) <= 0.5 && behind(q) <= 0.5 && q.SM_BUILT >= 6 && Math.abs(q.SM_BUILT - q.target_sm) <= slack;
  // lead in the nose of a nose-heavy design comes out first, as much of it as the battery's bay asks for
  const [lead, xl] = Array.isArray(v.tail_ballast) ? v.tail_ballast : [0, 0];
  if (good(v) && !near(v) && behind(v) > 0.5 && lead > 0 && xl < v.CG_TGT) {
    const off = Math.min(lead, Math.ceil((behind(v) + 1) * v.battery_mass / (v.CG_TGT - xl))), o = { ...ov, tail_ballast: `[${+(lead - off).toFixed(1)}, ${xl}]` };
    const q = await own(o);
    if (q.fails.length <= e.fails.length) { Object.assign(ov, o); e = q; v = q.values; notes.push(`tail_ballast: ${+(lead - off).toFixed(1)} g instead of ${lead} g of lead in the nose, the design was nose-heavy`); }
  }
  // a nose longer than the printer is high: in two parts, body_nose and body_mid (body_mid_len, as short as the printer allows; its
  // joint clear of the hatch's magnets and screws), the hatch's seam moved so both its halves fit too
  const H = v.bed?.[2] ?? 250, NOSE_MAX = 220;
  const long = (q) => q.body_split - q.X_NOSE;                                         // body_nose + body_mid
  const bad = (q) => q.body_mid_len > 0 && Math.min(...q.BM_ROOM) < 0;
  const split = async (o) => {
    let q = await own(o);
    const w = q.values, over = w.hatch_split - w.HATCH_XS[0] - (H - 5);
    // (both halves of the hatch; one longer than twice the printer's height ends further forward)
    const max = H - 1, long2 = w.HATCH_XS[1] - w.HATCH_XS[0] - 2 * max;
    if (long2 > 0) o.hatch_x = vecs([w.hatch_x[0], Math.floor(w.hatch_x[1] - long2)]);
    if (over > 0) o.hatch_split = r1(Math.max(w.hatch_split - Math.ceil(over), Math.ceil(w.HATCH_XS[1] - Math.max(0, long2) - max)));
    for (let m = Math.max(60, Math.ceil((long(w) - H + 2) / 5) * 5); m <= H - w.ledge_len - 2 && m < long(w) - 40; m += 10) {
      q = await own({ ...o, body_mid_len: String(m) });
      if (!bad(q.values)) { o.body_mid_len = String(m); return q; }
    }
    return null;                                                                       // (nowhere for the joint)
  };
  // free flying without a motor: the "battery" is a trim ballast. As heavy as it must be to sit in the front half of its bay, so there is room to trim
  // both ways; a nose-heavy design needs lead in the tail instead
  const lump = (m) => { const [w, h] = m > 120 ? [30, 15] : m > 40 ? [20, 12] : [15, 8]; return [Math.max(15, Math.ceil(m / (0.0065 * w * h))), w, h]; };   // (lead shot: 6.5 g/cm3)
  if (v.FREE && !motor && !(slack > 0 && near(v))) {
    const o = { ...ov, battery_pos: '"target"' }; let q = e, m = v.battery_mass, lead2 = 0;
    for (let k = 0; k < 4 && good(q.values); k++) {
      const w = q.values, x = w.BAY[0] + 0.4 * (w.BAY[1] - w.BAY[0]), moment = w.battery_mass * (w.CG_TGT - w.X_BATT_TGT);       // (g mm the ballast has to give, nose down)
      const need = moment / (w.CG_TGT - x), xt = w.tail_x - 10;
      m = Math.max(5, Math.round(need));
      if (need < 5) { lead2 = Math.max(0, Math.round(lead2 + (5 * (w.CG_TGT - x) - moment) / (xt - w.CG_TGT))); o.tail_ballast = `[${lead2}, ${r1(xt)}]`; }
      if (Math.abs(need - w.battery_mass) < 0.6 && need >= 5) break;
      const s = lump(m); Object.assign(o, { battery_mass: String(m), battery_size: vecs(s), battery_len: String(s[0]) });
      q = await own(o);
    }
    if (good(q.values) && q.fails.length <= e.fails.length) { Object.assign(ov, o); e = q; v = q.values; notes.push(`trim ballast: ${v.battery_mass} g in the battery bay${lead2 ? `, ${lead2} g of lead in the tail` : ""}, so the CG lies where the wing flies by itself`); }
  }
  let mid = +(ov.body_mid_len ?? v.body_mid_len ?? 0), nose0 = v.nose_ext;
  if (good(v) && behind(v) > 0.5 && v.nose_ext > 0) {                                  // (as short as it was drawn; the loop lengthens it again as far as needed)
    const o = { ...ov, nose_ext: "0", body_mid_len: "0" }, q = await own(o).catch(() => null);
    if (q && good(q.values) && q.fails.length <= e.fails.length) { Object.assign(ov, o); e = q; v = q.values; mid = 0; }
  }
  const split0 = ov.hatch_split;
  let lo = good(v) && ahead(v) > 0.5 ? [v.nose_ext, v.X_BATT_TGT - v.BAY[0]] : null;       // (the nose length that is too short, and by how much)
  for (let k = 0; k < 6 && good(v) && !near(v); k++) {
    const room = Math.floor((H - long(v)) / 5) * 5, need = Math.ceil((ahead(v) + 3) / 5) * 5;
    if (ahead(v) > 0.5 && !mid && (room >= need || (room >= 5 && v.nose_ext + need > NOSE_MAX))) {
      ext = v.nose_ext + Math.min(room, need);
      ov.nose_ext = String(ext);
    } else if (ahead(v) > 0.5 && v.nose_ext < NOSE_MAX && v.nose_ext + need <= NOSE_MAX + 30) {
      const o = { ...ov, nose_ext: String(Math.min(NOSE_MAX, v.nose_ext + need)) };
      delete o.body_mid_len;
      const q = await split(o);
      if (!q) break;
      ext = +o.nose_ext; mid = +o.body_mid_len;
      Object.assign(ov, o); e = q; v = q.values;
      continue;
    } else if (!motor && !v.FREE && !bat && behind(v) > 0.5) {
      bat = pickPack(v, Math.max(0, room));
      if (!bat) break;
      Object.assign(ov, { battery_mass: String(bat[1]), battery_cells: String(bat[2]), battery_len: String(bat[3][0]), battery_size: vecs(bat[3]) });
    } else break;
    e = await own(ov); v = e.values;
  }
  // (one long step overshoots: the longer nose is heavy itself and moves the neutral point. Where it left the battery far behind the
  // front of its bay, the nose length in between, by the secant, as short as the balance allows)
  let hi = good(v) ? v.X_BATT_TGT - v.BAY[0] : 0;
  for (let k = 0; k < 5 && lo && ext > lo[0] && good(v) && !near(v) && hi > 20 && v.nose_ext - lo[0] > 5; k++) {
    const n1 = v.nose_ext, n = Math.min(n1 - 5, Math.max(lo[0] + 5, Math.ceil((lo[0] + (n1 - lo[0]) * (5 - lo[1]) / (hi - lo[1])) / 5) * 5));
    const o = { ...ov, nose_ext: String(n) };
    delete o.body_mid_len; delete o.hatch_split;
    if (split0 !== undefined) o.hatch_split = split0;
    if (long(v) - (n1 - n) <= H) o.body_mid_len = "0";
    const q = await (o.body_mid_len ? own(o) : split(o)).catch(() => null);
    if (!q || !good(q.values) || bad(q.values)) break;
    if (ahead(q.values) > 0.5) { lo = [n, q.values.X_BATT_TGT - q.values.BAY[0]]; continue; }
    if (q.fails.length > e.fails.length) break;
    for (const x of ["body_mid_len", "hatch_split"]) if (!(x in o)) delete ov[x];
    Object.assign(ov, o); e = q; v = q.values; ext = n; mid = +(o.body_mid_len ?? 0); hi = v.X_BATT_TGT - v.BAY[0];
  }
  if (mid && good(v) && long(v) <= H) {                                                // (not needed: one part less)
    const q = await own({ ...ov, body_mid_len: "0" });
    if (q.fails.length <= e.fails.length) { ov.body_mid_len = "0"; mid = 0; e = q; v = q.values; }
  }
  // the battery where the target needs it, when that is inside its bay
  if (good(v) && !near(v) && ahead(v) <= 0 && behind(v) <= 0 && Math.abs(v.X_BATT_BUILT - v.X_BATT_TGT) > 1) {
    const q = await own({ ...ov, battery_pos: '"target"' });
    if (q.fails.length <= e.fails.length) { ov.battery_pos = '"target"'; e = q; v = e.values; notes.push(`battery_pos: "target", the battery ${Math.round(Math.abs(v.X_BATT_TGT - v.BAY[0]))} mm behind the front of its bay, for ${v.target_sm} % static margin`); }
  }
  if (good(v) && behind(v) > 0.5 && v.X_BATT_BUILT < v.BAY[1] - 0.5) {                 // (first to the aft end of the bay)
    const o = { ...ov, battery_pos: '"target"' }, q = await own(o);
    if (q.fails.length <= e.fails.length) { Object.assign(ov, o); e = q; v = q.values; notes.push('battery_pos: "target", the battery at the aft end of its bay'); }
  }
  if (good(v) && behind(v) > 0.5 && v.SM_BUILT > v.target_sm && v.SM_BUILT <= (v.FREE ? SM_FREE_FRONT : SM_FRONT)) {
    const o = { ...ov, target_sm: String(Math.ceil(v.SM_BUILT * 10 + 0.5) / 10), battery_pos: '"target"' }, q = await own(o);
    if (q.fails.length <= e.fails.length) { Object.assign(ov, o); notes.push(`target_sm: ${o.target_sm} % static margin (before: ${v.target_sm} %), what the battery gives at the aft end of its bay`); e = q; v = q.values; }
  }
  e = await p.late(e); v = e.values;
  if (v.FREE && v.washout !== v0.washout) notes.push(`washout: ${v.washout}° instead of ${v0.washout}°, the wing then flies by itself with ${v.SM_TGT.toFixed(1)} % static margin (nothing trims it in the air)`);
  if (v.FREE && v.trim_shift !== v0.trim_shift) notes.push(`trim_shift: ${v.trim_shift} mm, where this wing flies by itself (vortex lattice)`);
  if (v.np_shift !== v0.np_shift) notes.push(`np_shift: ${v.np_shift} mm instead of ${v0.np_shift} mm, the neutral point of this wing (vortex lattice)` + (Math.abs(off0) > NP_TOL ? `: the static margin was ${(v0.SM_BUILT + off0).toFixed(1)} %, not ${v0.SM_BUILT.toFixed(1)} %` : ""));
  if (v.nose_ext < nose0) notes.push(`nose_ext: ${v.nose_ext} mm instead of ${nose0} mm, the battery no longer needs the longer nose`);
  else if (ext) notes.push(`nose_ext: the nose ${ext} mm longer, so the battery can balance the design`);
  if (mid) notes.push(`body_mid_len: ${mid} mm, a third fuselage section (body_mid): the nose is longer than the printer is high`);
  if (bat) notes.push(`battery: ${bat[0]}, ${bat[1]} g (without the motor the larger one makes the design nose-heavy)`);
  if (good(v) && !near(v)) {
    if (ahead(v) > 0.5 && v.SM_BUILT >= 6 && v.target_sm <= 10.5) {               // (a short wing: a smaller, still stable margin)
      const sm = Math.floor(v.SM_BUILT * 2) / 2;
      ov.target_sm = String(sm);
      e = await own(ov); v = e.values;
      notes.push(`target_sm: ${sm} % static margin, the most the battery reaches in the longest printable nose`);
    } else if (ahead(v) > 0.5) notes.push(`balance: ${v.target_sm} % static margin needs the battery ${ahead(v).toFixed(0)} mm further forward than the longest printable nose allows (as built ${v.SM_BUILT.toFixed(1)} %): use a heavier battery, or move equipment forward`);
    else if (behind(v) > 0.5) notes.push(`balance: nose-heavy, as built ${v.SM_BUILT.toFixed(1)} % static margin (target ${v.target_sm} %): use a lighter battery, less sweep, or move equipment aft`);
  }
  return { overrides: ov, fails: e.fails, notes };
}

// ---------------------------------------------------------------- dialog
// the missions (every size: a mission without a design of this size is adapted from the nearest one)
function missions() {
  return Object.keys(MISSION);
}
// flaperons cut the wing into 3 sections or more: too short to be of use on a small wing
const FLAP_MIN = 950;
// the wing panel in one printed part (its control surface then runs along all of it: no elevon on the outer wing only)
const onePart = (feats, c) => { const f = feats.filter((x) => x.span === sizeOf(feats, c.span)); return f.length > 0 && f.every((x) => wingSections(x, c.span, c.bed || x.values.bed).n === 1); };
// why a choice of control surfaces is not offered with the rest of the configuration ("" = it is)
export function blocked(feats, c, control = c.control) {
  if (c.mission === "free") return control === "free" ? "" : "free flying: there is no remote control";
  if (control === "free") return "only for free flying";
  if (control === "flaperon" && c.span < FLAP_MIN) return `from ${FLAP_MIN / 10} cm wingspan: on a smaller wing its three sections per side are too short`;
  if (control === "wing" && onePart(feats, c)) return "on this size each wing is printed in one part: its elevon runs along the whole wing";
  const least = c.stab === "fin" ? 650 : 800;
  if (control === "wing" && c.mission === "fpv" && c.motor && c.span < least) return `from ${least / 10} cm wingspan with a camera and a motor: smaller, it stays nose-heavy with the elevons this far out`;
  if (c.mission === "drop" && CONTROL[control].servo === "fuselage" && sizeOf(feats, c.span) < 1500) return "not with a payload bay on this size: the fuselage is too narrow for the servos beside the bay";
  return "";
}
// the control surfaces to fall back to where the chosen ones are not offered
const offered = (feats, c) => ["free", "wing", "wingfull"].find((k) => !blocked(feats, c, k));
// every combination of one span: {span, mission, motor, stab, control}
export function combos(feats, span, bed) {
  const out = [];
  for (const mission of missions()) for (const motor of [true, false]) for (const stab of Object.keys(STAB))
    for (const control of Object.keys(CONTROL)) if (!blocked(feats, { span, mission, motor, stab, bed }, control)) out.push({ span, mission, motor, stab, control });
  return out;
}
const ckey = (c, bed) => `${c.span}|${c.mission}|${c.motor}|${c.stab}|${c.control}|${bed}`;

// ---- small pictures of the choices: the wing from above (or behind), the part that is chosen in colour
const PIC = (() => {
  const wing = '<path class="w" d="M32 7 L61 24 V30 L35 20 H29 L3 30 V24 Z"/>', body = '<path class="b" d="M32 3 C35 3 35.5 9 35.5 14 C35.5 22 34 28 32 31 C30 28 28.5 22 28.5 14 C28.5 9 29 3 32 3 Z"/>';
  const te = (t) => [35 + 26 * t, 20 + 10 * t], strip = (a, b, cls) => { const [x, y] = te(a), [u, v] = te(b), d = `M${x} ${y} L${u} ${v} V${v - 3.6} L${x} ${y - 4.6} Z`;
    return `<path class="${cls}" d="${d}"/><path class="${cls}" transform="matrix(-1 0 0 1 64 0)" d="${d}"/>`; };
  const servo = (x, y) => `<rect class="s" x="${x - 1.7}" y="${y - 1.7}" width="3.4" height="3.4"/><rect class="s" x="${62.3 - x}" y="${y - 1.7}" width="3.4" height="3.4"/>`;
  const rear = '<path class="w" d="M4 25 L32 22 L60 25 V27 L32 27 L4 27 Z"/><circle class="b" cx="32" cy="24" r="5"/>', fin = '<path class="c" d="M31 19 L31.4 5 H32.6 L33 19 Z"/>', tips = '<path class="c" d="M3 27 L1.5 13 H3.5 L6 25 Z M61 27 L62.5 13 H60.5 L58 25 Z"/>';
  const vee = '<path class="c" d="M31 21 L15 9 L14 11 L29 24 Z M33 21 L49 9 L50 11 L35 24 Z"/>';
  const svg = (s) => `<svg viewBox="0 0 64 40" aria-hidden="true">${s}</svg>`;
  return Object.fromEntries(Object.entries({
    plain: wing + body, fpv: wing + body + '<circle class="c" cx="32" cy="6" r="3.2"/><path class="v" d="M29 3 L22 -1 M35 3 L42 -1"/>',
    drop: wing + body + '<rect class="c" x="29.4" y="11" width="5.2" height="8" rx="1"/><path class="v" d="M32 32 V38 M29.5 35.5 L32 38 L34.5 35.5"/>',
    motor: wing + body + '<path class="c" d="M20 32.5 C25 30.8 39 30.8 44 32.5 C39 34.2 25 34.2 20 32.5 Z"/>', glider: wing + body,
    fin: rear + fin, winglet: rear + tips, both: rear + fin + tips, vtail: rear + vee,
    wing: wing + strip(0.45, 1, "c") + body + servo(47, 18.5), wingfull: wing + strip(0, 1, "c") + body + servo(47, 18.5),
    free: wing + body + '<path class="v" d="M8 36 C16 31 20 39 28 35 M56 36 C48 31 44 39 36 35"/>',
    fuselage: wing + strip(0, 1, "c") + body + servo(33.8, 17), flaperon: wing + strip(0, 0.45, "f") + strip(0.5, 1, "c") + body + servo(33.8, 17) + servo(50, 20),
  }).map(([k, s]) => [k, svg(s)]));
})();

// evaluate(base, overrides) -> Promise<{fails: [failed check lines], values: BALANCE_VALUES}>: the wizard balances and checks the
// chosen configuration, then in the background what each other choice would give, and marks those that fail a check
// the designs a new one starts from or takes values from: not the optimised variants, not the ones made with this designer
// (saved into designs/ by the server: somebody's work in progress)
export const templates = (files, designs) => designs.filter((d) => !/_opt\d*\b|optimi[sz]ed/.test(d) && !GENERATED.test(files[d]) && !/made by tools\/pipeline\.py/.test(files[d]));
// onClose: the dialog is gone; what it still had checked in the background is no longer needed
export function openWizard({ files, designs, el, current, onCreate, onClose, evaluate: evaluateDesign }) {
  const evaluate = evaluateDesign && ((...a) => (dlg.open ? evaluateDesign(...a) : Promise.reject(new Error("the wizard is closed"))));
  const feats = templates(files, designs).map((d) => designFeatures(files, d));
  let cfg = {
    span: current?.span >= SPAN[0] && current?.span <= SPAN[1] ? current.span : 1000, mission: "plain", motor: true, stab: "fin", control: "wing",
    bed: PRINTERS[0][1], name: current?.name || "my_wing", title: "",
  };
  const allowed = (c) => (blocked(feats, c) ? { ...c, control: offered(feats, c) } : c);
  let step = 0;
  const results = new Map();        // ckey -> {fails} | "pending" | {error}
  // the configuration a choice leads to: a mission starts from its design's own motor, tail and control surfaces (the exact, checked match)
  const chosen = (key, value) => {
    const c = { ...cfg, [key]: value };
    const f = key === "mission" && value !== "plain" && feats.filter((x) => x.span === sizeOf(feats, c.span) && x[value]).sort((a, b) => a.path.length - b.path.length)[0];
    if (f) {
      c.motor = f.motor; c.stab = f.vtail ? "vtail" : f.fin && f.winglet ? "both" : f.winglet ? "winglet" : "fin";
      c.control = Object.keys(CONTROL).find((k) => CONTROL[k].servo === f.servo && CONTROL[k].eroot === f.eroot && CONTROL[k].flap === f.flap && !f.free && !blocked(feats, c, k)) || c.control;
    }
    return allowed(c);
  };
  const OPTIONS = { mission: Object.keys(MISSION), motor: [true, false], stab: Object.keys(STAB), control: Object.keys(CONTROL) };
  const check = () => {
    if (!evaluate || step === 0) return;                                  // (the span is still being typed)
    const run = (c, front) => {
      const k = ckey(c, c.bed), had = results.get(k);
      if (had !== undefined && !(front && had === "queued")) return;       // (one that waits behind others, now chosen: again, ahead of them)
      results.set(k, front ? "pending" : "queued");
      balance(resolveConfig(feats, c), c.motor, evaluate, front).then((b) => results.set(k, b), (e) => { if (typeof results.get(k) !== "object") results.set(k, { error: e.message }); }).finally(update);
    };
    run(cfg, true);
    for (const [key, vs] of Object.entries(OPTIONS)) for (const v of vs) if (cfg[key] !== v && !(key === "control" && blocked(feats, cfg, v))) run(chosen(key, v), false);
  };
  const result = () => { const r = results.get(ckey(cfg, cfg.bed)); return typeof r === "object" ? r : null; };      // (null: still being checked)
  // the chosen configuration, with the balance's values once its check is done (Create waits for it)
  const balanced = () => {
    const r = resolveConfig(feats, cfg), b = result();
    return b?.overrides ? { ...r, overrides: b.overrides, notes: [...r.notes, ...b.notes] } : r;
  };
  const dlg = el("dialog", { class: "wizard", "aria-label": "New design" });
  document.body.append(dlg);
  // a result came in: the marks, the verdict and the Create button, in place (the inputs keep their focus)
  const update = () => {
    if (!dlg.open || step === 0) return;
    for (const b of dlg.querySelectorAll(".wzb[data-k]")) {
      const r = results.get(b.dataset.k), n = r?.fails?.length;
      b.textContent = r?.error ? "✕ design error" : n ? `✕ ${n} check${n > 1 ? "s" : ""} fail` : "";
      b.title = r?.error || r?.fails?.join("\n") || ""; b.hidden = !b.textContent;
    }
    const r = evaluate ? result() : { fails: [] }, v = dlg.querySelector("#wzVerdict"), out = dlg.querySelector("#wzNotes"), n = r?.fails?.length;
    v.className = `wzb ${!r ? "busy" : r.error || n ? "bad" : "ok"}`;
    v.textContent = !r ? "balancing and checking the design…" : r.error ? "✕ design error" : n ? `✕ ${n} design check${n > 1 ? "s" : ""} fail` : evaluate ? "✓ All design checks pass" : "";
    const c = dlg.querySelector("#wzCreate"); c.disabled = !r; c.title = r ? "" : "balancing and checking the design…";
    if (out.dataset.key === ckey(cfg, cfg.bed) && !out.dataset.wait) return;
    out.dataset.key = ckey(cfg, cfg.bed); if (r) delete out.dataset.wait; else out.dataset.wait = "1";
    const b = balanced(), ovs = Object.entries(b.overrides), open = out.querySelector("details")?.open;
    out.textContent = "";
    if (r?.error || n) out.append(el("div", { class: "wzres" }, el("p", {}, el("b", {}, r.error ? "This combination does not work:" : "This combination needs design work after creating it:")), (r.error ? [r.error] : r.fails).map((l) => el("div", { class: "fail" }, l))));
    if (r) out.append(el("details", { open }, el("summary", {}, "What the designer sets for you"),
      el("p", {}, "Starts from ", el("code", {}, short(b.base)), ovs.length ? ` with ${ovs.length} value${ovs.length > 1 ? "s" : ""} changed:` : " unchanged."),
      ovs.length ? el("pre", { class: "wzov" }, ovs.map(([k, x]) => `${k} = ${x.length > 60 ? x.slice(0, 60) + "…" : x}`).join("\n")) : null,
      b.notes.map((t) => el("div", { class: "hint" }, t))));
  };
  const choice = (key, value, title, text, why = "") => {
    const on = cfg[key] === value;
    return el("label", { class: "choice" + (on ? " on" : "") + (why ? " off" : "") },
      el("input", { type: "radio", name: key, value: String(value), checked: on, disabled: !!why, onchange: () => { cfg = chosen(key, value); render(); } }),
      el("span", { class: "ic", html: PIC[key === "motor" ? (value ? "motor" : "glider") : value] }),
      el("div", {}, el("b", {}, title), el("small", {}, why || text), on || why ? null : el("span", { class: "wzb bad", "data-k": ckey(chosen(key, value), cfg.bed), hidden: true })));
  };
  const group = (title, ...cards) => el("fieldset", { class: "wzgroup" }, el("legend", {}, title), el("div", { class: "wzcards" }, cards));

  // the base the span leads to (whatever is chosen later: the designs of one size share the panel), its sections
  const size = () => sizeOf(feats, cfg.span);
  const layout = () => wingSections(feats.filter((f) => f.span === size()).sort((a, b) => a.sections - b.sections)[0], cfg.span, cfg.bed, cfg.control === "flaperon" ? 3 : CONTROL[cfg.control].eroot || cfg.control === "free" ? 1 : 2, STAB[cfg.stab].winglet);
  const sizeText = () => {
    const w = layout();
    return `${w.n === 1 ? "Each wing is printed in one part" : `Each wing is printed in ${w.n} parts`}, up to ${Math.round(Math.max(w.R, w.L))} mm high (the printer allows ${nums(cfg.bed)[2]} mm).`;
  };

  const STEPS = [
    ["Size and printer", () => {
      const out = el("p", { class: "wzsize" }, sizeText()), clamp = (x) => Math.min(SPAN[1], Math.max(SPAN[0], Math.round(x)));
      const cm = el("input", { type: "number", id: "wzSpan", min: SPAN[0] / 10, max: SPAN[1] / 10, step: 1, value: cfg.span / 10 });
      const bar = el("input", { type: "range", min: SPAN[0], max: SPAN[1], step: 10, value: cfg.span, "aria-label": "wingspan" });
      const take = (mm, done) => { cfg = allowed({ ...cfg, span: clamp(mm) }); bar.value = cfg.span; if (done) cm.value = cfg.span / 10; out.textContent = sizeText(); };
      cm.oninput = () => { if (+cm.value * 10 >= SPAN[0] && +cm.value * 10 <= SPAN[1]) take(+cm.value * 10); };
      cm.onchange = () => take((+cm.value || 100) * 10, true);
      bar.oninput = () => take(+bar.value, true);
      const bed = el("select", { id: "wzBed", onchange: (e) => { cfg = allowed({ ...cfg, bed: e.target.value }); out.textContent = sizeText(); } }, PRINTERS.map(([t, v]) => el("option", { value: v }, t)));
      bed.value = cfg.bed;
      return [
        el("div", { class: "form" }, el("label", {}, "Wingspan (cm)", cm), bar, el("label", {}, "Printer (bed in mm)", bed)),
        out,
        el("p", { class: "hint" }, `From ${SPAN[0] / 10} cm to ${SPAN[1] / 1000} m. The wing is cut into as few parts as the printer's height allows.`),
      ];
    }],
    ["Aircraft", () => {
      const has = (m) => feats.some((f) => f.span === size() && f[m]), fit = (m) => (has(m) ? "" : "; adapted from another size: check the fit"), no = (k) => blocked(feats, cfg, k), long = layout().n > 2;
      return [
        group("What for", choice("mission", "plain", "Sport / soaring", "no payload, the lightest"), choice("mission", "fpv", "FPV", `camera on the hatch, flight controller, video${fit("fpv")}`),
          choice("mission", "drop", "Payload drop", `a bay with a door in the belly${fit("drop")}`),
          choice("mission", "free", "Free flying", "no remote control: no servos, no elevons; it flies by itself")),
        group("Propulsion", choice("motor", true, "Electric motor", cfg.mission === "free" ? "folding propeller; a timer stops it" : "folding propeller at the tail"), choice("motor", false, "Glider", "hand launch, bungee or slope")),
        group("Tail", choice("stab", "fin", "Vertical fin", "simple, fewest parts"), choice("stab", "winglet", "Winglets", "no fin; two more parts per side"), choice("stab", "both", "Fin and winglets", "steadiest"), choice("stab", "vtail", "V-tail", "two fixed panels on a longer tail; airfoils with less reflex")),
        cfg.mission === "free" ? null : group("Control surfaces",
          choice("control", "wing", "Elevons, a servo in each wing", "on the outer wing", no("wing")),
          choice("control", "wingfull", "Full-span elevons, a servo in each wing", "from the fuselage to the tip"),
          choice("control", "fuselage", "Full-span elevons, servos in the fuselage", long ? "smooth wing; at this size flaperons are stiffer" : "smooth wing, no pushrods", no("fuselage")),
          choice("control", "flaperon", "Elevons and flaperons", "flaps for slow landings; four servos", no("flaperon"))),
        el("div", { class: "form" },
          el("label", {}, "Name", el("input", { id: "wzName", value: cfg.name, onchange: (e) => { cfg.name = e.target.value = e.target.value.replace(/[^\w-]/g, "_") || "my_wing"; } })),
          el("label", {}, "Description (optional)", el("input", { id: "wzTitle", value: cfg.title, placeholder: "one line, for the report", onchange: (e) => { cfg.title = e.target.value; } }))),
        el("div", { id: "wzNotes" }),
      ];
    }],
  ];
  const close = () => { dlg.close(); dlg.remove(); };
  let shown = -1;
  function render() {
    // (the same page again after a choice: its scroll position and the focus stay)
    const top = shown === step ? dlg.querySelector(".wzbody").scrollTop : 0, focus = shown === step && document.activeElement?.name;
    dlg.textContent = "";
    dlg.append(
      el("div", { class: "wzhead" }, el("b", {}, "New design"),
        el("ol", { class: "wzsteps" }, STEPS.map(([t], i) => el("li", { class: i === step ? "on" : i < step ? "done" : "", onclick: () => { if (i < step) { step = i; render(); } } }, t)))),
      el("div", { class: "wzbody" }, STEPS[step][1]()),
      el("div", { class: "bar wzfoot" },
        el("button", { onclick: close }, "Cancel"),
        el("span", { id: "wzVerdict", role: "status" }), el("span", { style: "flex:1" }),
        step ? el("button", { onclick: () => { step--; render(); } }, "Back") : null,
        step < STEPS.length - 1 ? el("button", { class: "primary", onclick: () => { step++; render(); } }, "Next")
          : el("button", { class: "primary", id: "wzCreate", onclick: () => { const r = balanced(); close(); onCreate({ ...r, name: cfg.name, title: cfg.title }); } }, "Create design")));
    shown = step;
    dlg.querySelector(".wzbody").scrollTop = top;
    if (focus) dlg.querySelector(`input[name="${focus}"]:checked`)?.focus({ preventScroll: true });
    check(); update();
  }
  dlg.addEventListener("close", () => { dlg.remove(); onClose?.(); });
  render();
  dlg.showModal();
  dlg.querySelector("#wzSpan")?.select();
}
