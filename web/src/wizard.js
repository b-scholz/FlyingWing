// =====================================================================
//  New-design wizard: the main configuration in six steps -> a base design + overrides
// =====================================================================
//  Size, mission (plain, FPV camera, payload drop bay), propulsion, directional stability, control surfaces, printer. The repository design closest to
//  the choice becomes the base (the size must match: everything else in a design is scaled to its span);
//  the configuration flags that still differ are overridden, together with the values that go with them,
//  taken from a design of the same size that has the feature (winglet_* from wing1000_fin_winglet, ...).
//  The features of each design are read from its own parameters, so new designs join automatically. A mission
//  (cam_mount, drop_bay) at a size where a design has it starts from that design (its fuselage, battery and equipment
//  are laid out for it); at any other size its values are adapted from the nearest design that has it (ADAPT: the
//  camera on the hatch, the drop bay and its payload scaled with the root chord, the hatch kept clear of the slot).
//  Flaperons on a 2-section size switch the wing to 4 sections (root | mid | flap | tip of equal length).
//  Every combination is offered; the background checks show which need design work.
// =====================================================================
import { designParams } from "./model.js";

const unq = (s) => (s || "").trim().replace(/^"|"$/g, "");

// the features of a design from its effective parameter values
export function designFeatures(files, path) {
  const { params } = designParams(files, path);
  const v = Object.fromEntries(params.map((p) => [p.name, p.expr.trim()]));
  const doc = (files[path].split("\n").find((l) => /Design "/.test(l)) || "").replace(/^\/\/\s*Design "[^"]*":\s*/, "");
  return {
    path, values: v, doc,
    span: parseFloat(v.span), sections: parseInt(v.wing_sections, 10), mid: parseInt(v.mid_count, 10) || 1,
    motor: v.motor === "true", fin: v.fin === "true", winglet: v.winglet === "true",
    servo: unq(v.servo_place), eroot: v.elevon_root === "true", flap: v.flaperon === "true",
    fpv: v.cam_mount === "true", drop: v.drop_bay === "true",
  };
}

export const MISSION = { plain: { fpv: false, drop: false }, fpv: { fpv: true, drop: false }, drop: { fpv: false, drop: true } };
export const STAB = { fin: { fin: true, winglet: false }, winglet: { fin: false, winglet: true }, both: { fin: true, winglet: true } };
export const CONTROL = {
  wing: { servo: "wing", eroot: false, flap: false },
  wingfull: { servo: "wing", eroot: true, flap: false },
  fuselage: { servo: "fuselage", eroot: true, flap: false },
  flaperon: { servo: "fuselage", eroot: false, flap: true },
};
export const PRINTERS = [
  ["Bambu Lab X1C / P1S / P2S (256 × 256 × 250)", "[256, 256, 250]"],
  ["Bambu Lab A1 (256 × 256 × 256)", "[256, 256, 256]"],
  ["Prusa MK4 / MK4S (250 × 210 × 220)", "[250, 210, 220]"],
  ["Prusa CORE One (250 × 220 × 270)", "[250, 220, 270]"],
  ["Creality Ender-3 V3 (220 × 220 × 250)", "[220, 220, 250]"],
  ["Voron 2.4 350 (350 × 350 × 340)", "[350, 350, 340]"],
];

// features the wanted configuration has: {motor, fin, winglet, servo, eroot, flap}
function wantFlags(c) { return { ...MISSION[c.mission || "plain"], motor: c.motor, ...STAB[c.stab], ...CONTROL[c.control] }; }
// (a mission outweighs everything: its design is the base)
const WEIGHT = { fpv: 20, drop: 20, motor: 3, fin: 1, winglet: 1, servo: 2, eroot: 2, flap: 2 };

// value groups that go with a feature (copied from a same-size design that has it)
const COMPANIONS = {
  motor: (n) => /^(motor_|tail_tip|tail_vent|battery_|esc_)/.test(n),
  fin: (n) => n.startsWith("fin_"),
  winglet: (n) => n.startsWith("winglet_") || /^(main_spar_end|rear_spar_end|main_spar_gpm|tip_thickness_scale|hinge_axis_s|airfoils|ell_fill|prandtl_twist_k)$/.test(n),
  flap: (n) => n.startsWith("flaperon_"),
  // the servo (type, arm, mass) and its drive go with where it sits
  servo: (n) => /^(servo_|fservo_|pushrod_|torque_|horn_pad$|cover_screw)/.test(n) && !/^servo_(span_pos|chord_pos|place)$/.test(n),
};
const FLAG_PARAM = { fpv: "cam_mount", drop: "drop_bay", motor: "motor", fin: "fin", winglet: "winglet", servo: "servo_place", eroot: "elevon_root", flap: "flaperon" };

// ---- adapting a feature from a design of another size
const nums = (s) => ((s || "").replace(/\/\/[^\n]*/g, "").match(/-?\d+(?:\.\d+)?(?:e-?\d+)?/g) || []).map(Number);
const r1 = (x) => String(+x.toFixed(1));
const vecs = (a) => `[${a.map(r1).join(", ")}]`;
// the nearest design (span) with feature k = x, preferring the one closest to the wanted configuration
function nearest(feats, k, x, span, cost) {
  return feats.filter((f) => f[k] === x).sort((a, b) => Math.abs(a.span - span) - Math.abs(b.span - span) || cost(a) - cost(b))[0];
}
const ADAPT = {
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
    const k = nums(B.root_chord)[0]/nums(V.root_chord)[0];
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
  // flaperons need 4 sections: a 2-section wing becomes root | mid | flap | tip of equal length (the flaperon over root
  // and mid); the fuselage servos' drive from a design of this size with fuselage servos
  flap(base, d, ov, same) {
    if (base.sections === 4) return null;
    const B = base.values;
    const S = nums(B.span)[0]/2 - nums(B.body_width)[0]/2;
    const L = Math.floor(S/4);
    Object.assign(ov, { wing_sections: "4", mid_count: "1", root_len: String(L), mid_len: String(L), flap_len: String(L), flaperon_sections: "0" });
    const fs = same.find((f) => f.servo === "fuselage");
    if (fs) for (const [n, v] of Object.entries(fs.values))
      if (/^(fservo_|pushrod_|torque_|servo_slot$)/.test(n) && B[n] !== v) ov[n] = v;
    return `flaperon: 4 sections of ${L} mm per wing (root | mid | flap | tip)` + (fs ? `, fuselage servo drive as ${fs.path.replace(/^designs\/|\.scad$/g, "")}` : "");
  },
};

// base design + overrides for a configuration {span, motor, stab, control, bed}
export function resolveConfig(feats, c) {
  const want = wantFlags(c);
  const same = feats.filter((f) => f.span === c.span);
  const cost = (f) => Object.entries(want).reduce((s, [k, x]) => s + (f[k] === x ? 0 : WEIGHT[k]), 0);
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
    const donor = same.filter((f) => f[k] === x && f !== base).sort((a, b) => cost(a) - cost(b))[0];
    if (k === "flap" && x && base.sections === 2) {
      notes.push(ADAPT.flap(base, null, ov, same));
    }
    if (donor) {
      let n = 0;
      for (const [name, v] of Object.entries(donor.values))
        if (comp(name) && base.values[name] !== undefined && base.values[name] !== v) { ov[name] = v; n++; }
      if (n) notes.push(`${FLAG_PARAM[k]}: ${n} value${n > 1 ? "s" : ""} from ${donor.path.replace(/^designs\/|\.scad$/g, "")}`);
    } else if (k === "servo" && x === "fuselage" && (dn = nearest(feats, k, x, c.span, cost))) {
      let n = 0;
      for (const [name, v] of Object.entries(dn.values))
        if (/^(fservo_drive|pushrod_d|servo_slot)$/.test(name) && base.values[name] !== v) { ov[name] = v; n++; }
      notes.push(`servo_place: no design of this size has fuselage servos - drive ${n ? "(" + n + " values) " : ""}from ${dn.path.replace(/^designs\/|\.scad$/g, "")}, the rest default: check the fit`);
    } else if (ADAPT[k] && x && k !== "flap" && (dn = nearest(feats, k, x, c.span, cost))) {
      notes.push(ADAPT[k](base, dn, ov, same));
    } else if (k === "motor" && !x) {
      ov.motor_mass = "0";
      notes.push("glider: motor_mass = 0; check the battery (battery_*)");
    } else if (x) {
      notes.push(`${FLAG_PARAM[k]}: no design of this size has it - default values of wing1860_fin_motor, check them`);
    }
  }
  if (c.bed && c.bed !== base.values.bed) ov.bed = c.bed;
  return { base: base.path, overrides: ov, notes, exact: cost(base) === 0 };
}

// ---------------------------------------------------------------- dialog
// the missions (every size: a mission without a design of this size is adapted from the nearest one)
function missions() {
  return Object.keys(MISSION);
}
// every combination of one size: {span, mission, motor, stab, control}
export function combos(feats, span) {
  const out = [];
  for (const mission of missions()) for (const motor of [true, false]) for (const stab of Object.keys(STAB))
    for (const control of Object.keys(CONTROL)) out.push({ span, mission, motor, stab, control });
  return out;
}
const KEYS = ["span", "mission", "motor", "stab", "control"];
const ckey = (c, bed) => `${c.span}|${c.mission}|${c.motor}|${c.stab}|${c.control}|${bed}`;

// evaluate(base, overrides) -> Promise<[failed check lines]>: the wizard checks every combination of the chosen
// size in the background and marks each option with the result
export function openWizard({ files, designs, el, current, onCreate, evaluate }) {
  const feats = designs.filter((d) => !/_opt\b|optimi[sz]ed/.test(d)).map((d) => designFeatures(files, d));
  const spans = [...new Set(feats.map((f) => f.span))].sort((a, b) => a - b);
  const cfg = {
    span: spans.includes(current?.span) ? current.span : spans[0], mission: "plain", motor: true, stab: "fin", control: "wing",
    bed: PRINTERS[0][1], name: current?.name || "my_wing", title: "",
  };
  let step = 0;
  const results = new Map();        // ckey -> {fails} | "pending" | {error}
  const check = () => {
    if (!evaluate) return;
    for (const c of combos(feats, cfg.span)) {
      const k = ckey(c, cfg.bed);
      if (results.has(k)) continue;
      results.set(k, "pending");
      const r = resolveConfig(feats, { ...c, bed: cfg.bed });
      evaluate(r.base, r.overrides).then((fails) => results.set(k, { fails }), (e) => results.set(k, { error: e.message }))
        .finally(refresh);
    }
  };
  // the check result of an option: the combinations with the choices before it and this value
  const badge = (key, value) => {
    if (!evaluate || key === "span") return null;
    const i = KEYS.indexOf(key);
    const cs = combos(feats, cfg.span).filter((c) => c[key] === value && KEYS.slice(1, i).every((k) => c[k] === cfg[k]));
    const rs = cs.map((c) => results.get(ckey(c, cfg.bed)));
    if (!cs.length) return null;
    if (rs.some((r) => r === undefined || r === "pending")) return el("span", { class: "wzb busy" }, "checking…");
    const ok = rs.filter((r) => r.fails && !r.fails.length).length;
    if (cs.length === 1) {
      const r = rs[0];
      return r.error ? el("span", { class: "wzb bad", title: r.error }, "design error")
        : ok ? el("span", { class: "wzb ok" }, "✓ all design checks pass")
        : el("span", { class: "wzb bad", title: r.fails.join("\n") }, `✗ ${r.fails.length} check${r.fails.length > 1 ? "s" : ""} fail`);
    }
    return el("span", { class: "wzb " + (ok === cs.length ? "ok" : ok ? "some" : "bad") }, `${ok} of ${cs.length} combinations pass the checks`);
  };
  const resultBlock = () => {
    const res = results.get(ckey(cfg, cfg.bed));
    return !evaluate ? null : res === undefined || res === "pending" ? el("p", { class: "hint" }, "checking the design…")
          : res.error ? el("div", { class: "fail" }, "Design error: " + res.error)
          : res.fails.length ? el("div", {}, el("p", {}, el("b", {}, `${res.fails.length} design check${res.fails.length > 1 ? "s" : ""} fail - this combination needs design work after creating it:`)),
              ...res.fails.map((l) => el("div", { class: "fail" }, l)))
          : el("p", { class: "wzb ok" }, "✓ All design checks pass.");
  };
  // a result came in: the badges (full render), on the last step only the result block (keeps the focus in the inputs)
  const refresh = () => {
    if (!dlg.open) return;
    const box = dlg.querySelector(".wzres");
    if (box) { box.textContent = ""; const b = resultBlock(); if (b) box.append(b); } else render();
  };
  const dlg = el("dialog", { class: "wizard" });
  document.body.append(dlg);

  // a mission starts from its design's own configuration (motor, stability, controls): the exact, checked match
  const preset = (m) => {
    const f = feats.filter((x) => x.span === cfg.span && x[m]).sort((a, b) => a.path.length - b.path.length)[0];
    if (!f) return;
    cfg.motor = f.motor;
    cfg.stab = f.fin && f.winglet ? "both" : f.winglet ? "winglet" : "fin";
    cfg.control = Object.keys(CONTROL).find((k) => CONTROL[k].servo === f.servo && CONTROL[k].eroot === f.eroot && CONTROL[k].flap === f.flap) || cfg.control;
  };
  const choice = (key, value, title, text, disabled = false) =>
    el("label", { class: "choice" + (cfg[key] === value ? " on" : "") + (disabled ? " off" : "") },
      el("input", { type: "radio", name: key, checked: cfg[key] === value, disabled,
        onchange: () => { cfg[key] = value; if (key === "mission" && value !== "plain") preset(value); render(); } }),
      el("div", {}, el("b", {}, title, " ", badge(key, value)), el("small", {}, text)));

  const sizeText = (s) => {
    const f = feats.filter((x) => x.span === s);
    const plain = f.sort((a, b) => a.path.length - b.path.length)[0];
    const parts = plain.sections === 2 ? "root | outer per side" : `root | ${plain.mid > 1 ? plain.mid + " mid" : "mid"} | flap | tip per side`;
    return `${parts} · ${plain.doc} (${f.map((x) => x.path.replace(/^designs\/|\.scad$/g, "")).join(", ")})`;
  };
  const sections = () => Math.max(...feats.filter((f) => f.span === cfg.span).map((f) => f.sections));

  const STEPS = [
    ["Size", () => spans.map((s) => choice("span", s, `${+(s / 1000).toFixed(2)} m span`, sizeText(s)))],
    ["Mission", () => {
      const by = (m) => feats.filter((f) => f.span === cfg.span && f[m]).map((f) => f.path.replace(/^designs\/|\.scad$/g, "")).join(", ");
      const near = (m) => { const f = feats.filter((x) => x[m]).sort((a, b) => Math.abs(a.span - cfg.span) - Math.abs(b.span - cfg.span))[0];
                            return f ? f.path.replace(/^designs\/|\.scad$/g, "") : "?"; };
      const src = (m) => by(m) ? `from ${by(m)}` : `adapted from ${near(m)} (no design of this size has it: check the fit in the parameter panel)`;
      return [
        choice("mission", "plain", "Sport / soaring", "no payload: the lightest airframe of this size"),
        choice("mission", "fpv", "FPV", `camera mount on the hatch, room for the flight controller and the video transmitter (${src("fpv")})`),
        choice("mission", "drop", "Payload drop (search and rescue)",
          `a payload (a 500 ml bottle at 2.2 m, scaled with the size) in a belly bay, dropped through a flush door (${src("drop")})`),
      ];
    }],
    ["Propulsion", () => [
      choice("motor", true, "Electric pusher motor", "motor on the tail cone, folding prop, ESC and a larger battery"),
      choice("motor", false, "Glider", "no motor: hand launch, bungee or slope; the tail cone closes in a tail tip"),
    ]],
    ["Directional stability", () => [
      choice("stab", "fin", "Vertical fin", "a fin on the tail cone: simple, damps Dutch roll"),
      choice("stab", "winglet", "Winglets", "the wing tips bend up into winglets: no fin, two more parts per side"),
      choice("stab", "both", "Fin and winglets", "most directional stability"),
    ]],
    ["Control surfaces", () => {
      const four = sections() === 4;
      return [
        choice("control", "wing", "Elevons, a servo in each wing", "elevons on the outer wing, driven by a servo in the flap section's bay"),
        choice("control", "wingfull", "Full-span elevons, a servo in each wing", "the elevon runs from the root face to the tip, driven by a servo in the wing (horn and pushrod)"),
        choice("control", "fuselage", "Full-span elevons, servos in the fuselage", "the elevon runs from the root face to the tip, torque rods from the fuselage"),
        choice("control", "flaperon", "Elevons and flaperons", "flaperons inboard (fuselage servos, torque rods), elevons outboard (wing servos)"
          + (four ? "" : "; the wing becomes 4 sections per side (root | mid | flap | tip)")),
      ];
    }],
    ["Printer and name", () => {
      const sel = el("select", { onchange: (e) => { cfg.bed = e.target.value; check(); render(); } }, PRINTERS.map(([t, v]) => el("option", { value: v }, t)));
      sel.value = cfg.bed;
      const r = resolveConfig(feats, cfg);
      const ovs = Object.entries(r.overrides);
      return [
        el("div", { class: "form" },
          el("label", {}, "Printer (bed)", sel),
          el("label", {}, "Name", el("input", { value: cfg.name, onchange: (e) => { cfg.name = e.target.value.replace(/[^\w-]/g, "_") || "my_wing"; } })),
          el("label", {}, "Title", el("input", { value: cfg.title, placeholder: "one line describing the design", onchange: (e) => { cfg.title = e.target.value; } }))),
        el("h4", {}, "Result"),
        el("p", {}, "Starts from ", el("code", {}, r.base.replace(/^designs\//, "")),
          ovs.length ? ` with ${ovs.length} value${ovs.length > 1 ? "s" : ""} changed:` : " unchanged (an exact match)."),
        ovs.length ? el("pre", { class: "wzov" }, ovs.map(([k, v]) => `${k} = ${v.length > 60 ? v.slice(0, 60) + "…" : v}`).join("\n")) : null,
        ...r.notes.map((n) => el("div", { class: "hint" }, n)),
        el("div", { class: "wzres" }, resultBlock()),
        el("p", { class: "hint" }, "Everything else is then changed in the parameter panel: the essentials first, every parameter in its group below. " +
          "The design checks update after each change."),
      ];
    }],
  ];

  function render() {
    check();
    dlg.textContent = "";
    const [title, body] = STEPS[step];
    dlg.append(
      el("div", { class: "wzhead" }, el("b", {}, "New design"),
        el("ol", { class: "wzsteps" }, STEPS.map(([t], i) => el("li", { class: i === step ? "on" : i < step ? "done" : "",
          onclick: () => { if (i < step) { step = i; render(); } } }, t)))),
      el("h3", {}, title),
      el("div", { class: "wzbody" }, body()),
      el("div", { class: "bar wzfoot" },
        el("button", { onclick: () => { dlg.close(); dlg.remove(); } }, "Cancel"),
        el("span", { style: "flex:1" }),
        el("button", { disabled: step === 0, onclick: () => { step--; render(); } }, "Back"),
        step < STEPS.length - 1
          ? el("button", { class: "primary", onclick: () => { step++; render(); } }, "Next")
          : el("button", { class: "primary", onclick: () => {
              const r = resolveConfig(feats, cfg);
              dlg.close(); dlg.remove();
              onCreate({ ...r, name: cfg.name, title: cfg.title });
            } }, "Create design")));
  }
  render();
  dlg.showModal();
  dlg.addEventListener("close", () => dlg.remove());
}
