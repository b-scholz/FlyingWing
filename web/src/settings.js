// =====================================================================
//  The settings panel: the few settings most designs need, in plain words (all parameters: "Expert settings", app.js)
// =====================================================================
//  A setting is one parameter with a label and a unit, or one choice that stands for several parameters (the control surfaces, the
//  tail). The wingspan and the printer cut the wing anew (fitWing in wizard.js).
//  settingRows(api) -> [[group, rows]]; api: values, start: the present and the starting design's { name: expression }, set({name: expression}).
// =====================================================================
import { CONTROL, PRINTERS, STAB, fitWing, vtailCone } from "./wizard.js";

const nums = (s) => (String(s).match(/-?\d+(?:\.\d+)?/g) || []).map(Number);
const isTrue = (s) => String(s).trim() === "true";
const unq = (s) => String(s).trim().replace(/^"|"$/g, "");

const NUMBERS = {
  span: { label: "Wingspan", unit: "cm", scale: 0.1, step: 1, min: 50, max: 300, tip: "the wing gets longer or shorter panels, cut to the printer's height; rods and hinges follow" },
  sweep: { label: "Wing sweep", unit: "°", step: 1, min: 0, max: 35, tip: "how far the wings are swept back (quarter-chord line)" },
  target_sm: { label: "Stability (static margin)", unit: "%", step: 0.5, min: 2, max: 25, tip: "more is steadier, less is more agile; 8 to 12 % suits most wings" },
  motor_mass: { label: "Motor weight", unit: "g", step: 1, min: 0, max: 1000 },
  battery_mass: { label: "Battery weight", unit: "g", step: 1, min: 1, max: 5000 },
  ballast: { label: "Trim ballast", unit: "g", step: 1, min: 1, max: 5000, tip: "a weight in the battery bay that puts the centre of gravity on the CG marks" },
  align_clear: { label: "Hole clearance", unit: "mm", step: 0.05, min: 0, max: 0.5, tip: "the holes are this much wider than the pin; more if your printer prints small holes tight" },
  battery_cells: { label: "Battery cells", unit: "S", step: 1, min: 1, max: 12 },
};
export const TAIL = { fin: "Vertical fin", winglet: "Winglets", both: "Fin and winglets", vtail: "V-tail" };
export const CONTROLS = { wing: "Elevons, servos in the wings", wingfull: "Full-span elevons, servos in the wings", fuselage: "Full-span elevons, servos in the fuselage", flaperon: "Elevons and flaperons", free: "None: free flying (no remote control)" };

const tailOf = (v) => Object.keys(STAB).find((k) => STAB[k].fin === isTrue(v("fin")) && STAB[k].winglet === isTrue(v("winglet")) && STAB[k].vtail === isTrue(v("v_tail") ?? "false"));
const isFree = (v) => unq(v("servo_place")) === "none";
const controlOf = (v) => (isFree(v) ? "free" : Object.keys(CONTROL).find((k) => (isTrue(v("flaperon")) ? CONTROL[k].flap
  : !CONTROL[k].flap && CONTROL[k].servo === unq(v("servo_place")) && CONTROL[k].eroot === isTrue(v("elevon_root")))));
// why a choice of control surfaces does not fit the wing's printed sections ("" = it does): they are cut when the design is made
function noControl(k, v) {
  const n = +v("wing_sections");
  if (k === "free" && isTrue(v("drop_bay"))) return "not with a payload bay: its release needs a remote control";
  if (k === "flaperon" && n < 3) return "needs a wing in 3 or more sections: choose it in New design";
  if (k === "wing" && n === 1) return "needs a wing in 2 or more sections: choose it in New design";
  return "";
}

export function settingRows({ el, values, start, set }) {
  const value = (n) => values[n], base = (n) => start[n];
  const has = (n) => value(n) !== undefined;
  const same = (a, b) => String(a).trim() === String(b).trim() || (nums(a).length > 0 && !/[a-z]/i.test(a + b) && nums(a).join() === nums(b).join());
  const back = { span: () => fitWing(values, start, +base("span"), value("bed")), bed: () => fitWing(values, start, +value("span"), base("bed")) };
  const row = (key, label, names, input, tip = "") => {
    const changed = names.some((n) => !same(value(n), base(n)));
    return el("div", { class: `srow${changed ? " changed" : ""}`, "data-s": key, title: `${tip ? tip + "\n" : ""}${names.join(", ")}` },
      el("label", {}, el("span", {}, label), input),
      changed ? el("button", { class: "reset", title: "back to the starting value", "aria-label": `${label}: back to the starting value`, onclick: () => set(back[key] ? back[key]() : { ...Object.fromEntries(names.map((n) => [n, base(n)])), ...(key === "controls" ? hinges(controlOf(base)) : {}) }) }, "↺") : null);
  };
  const number = (n, as = n) => {
    const d = NUMBERS[as], k = d.scale ?? 1;
    if (!has(n)) return null;
    const x = value(n).trim(), plain = /^-?[\d.]+$/.test(x);
    const input = el("input", { type: "number", step: d.step, min: d.min, max: d.max, value: plain ? +(+x * k).toFixed(2) : "", placeholder: plain ? "" : "formula", onchange: (e) => {
      const y = parseFloat(e.target.value);
      if (!Number.isFinite(y)) return;
      const z = +(Math.min(d.max, Math.max(d.min, y)) / k).toFixed(3);
      set(n === "span" ? fitWing(values, start, z, value("bed")) : { [n]: String(z) });
    } });
    return row(n, d.label, [n], el("span", { class: "unit" }, input, d.unit), d.tip);
  };
  const select = (key, label, names, options, now, onpick, tip) => {
    const s = el("select", { onchange: (e) => onpick(e.target.value) }, options.map(([v, t, off]) => el("option", { value: v, disabled: !!off, title: off || "" }, t)));
    if (now === undefined) s.prepend(el("option", { value: "" }, "own setting"));
    s.value = now ?? "";
    return row(key, label, names, s, tip);
  };
  const bed = nums(value("bed") ?? ""), printer = PRINTERS.find(([, b]) => nums(b).join() === bed.join());
  const beds = PRINTERS.map(([t, b]) => [b, t]);
  if (!printer) beds.unshift([value("bed"), `${bed.join(" × ")} mm`]);
  const motor = isTrue(value("motor")), plainSpan = /^[\d.]+$/.test(value("span").trim());
  // a full-span elevon in 3 or more parts: two hinges per part (as controlPartners in wizard.js); back at the design's own controls, its hinges
  const hinges = (v) => (!has("hinge_stations") ? {} : v === controlOf(base) ? { hinge_stations: ["span", "wing_sections"].every((n) => same(value(n), base(n))) ? base("hinge_stations") : "[]" } : CONTROL[v].eroot && +value("wing_sections") > 2 ? { hinge_stations: "[]" } : {});
  const size = (what) => {
    const v = nums(value("battery_size"));
    return row("battery_size", `${what} size (l × w × h)`, ["battery_size"], el("span", { class: "unit trio" }, ["length", "width", "height"].map((t, i) =>
      el("input", { type: "number", min: 1, step: 1, value: v[i], "aria-label": `${what.toLowerCase()} ${t}`, onchange: (e) => { const y = parseFloat(e.target.value); if (y > 0) { v[i] = y; set({ battery_size: `[${v.join(", ")}]`, ...(i === 0 && has("battery_len") ? { battery_len: String(y) } : {}) }); } } })), "mm"));
  };
  // the alignment pins across the fuselage joints: [diameter, hole depth in each part]
  const pins = () => {
    const v = nums(value("align_rod") ?? ""), L = [["pin diameter", 0, 3, 0.1], ["hole depth in each part", 5, 30, 1]];
    if (v.length !== 2) return null;
    return row("align_rod", "Pin diameter × hole depth", ["align_rod"], el("span", { class: "unit trio" }, L.map(([t, min, max, step], i) =>
      el("input", { type: "number", min, max, step, value: v[i], "aria-label": t, title: t, onchange: (e) => { const y = parseFloat(e.target.value); if (Number.isFinite(y)) { v[i] = Math.min(max, Math.max(min, y)); set({ align_rod: `[${v.join(", ")}]` }); } } })), "mm"),
      "two pins (carbon or steel rod) line up the parts at each fuselage joint; the holes are as deep as the wall allows, at most this, and at the tail cone at most 20 mm; diameter 0: no pins");
  };
  return [
    ["Aircraft", [
      number("span"),
      select("bed", "Printer", ["bed"], beds, printer ? printer[1] : value("bed"), (v) => set(plainSpan ? fitWing(values, start, +value("span"), v) : { bed: v }), "the wing is cut into as few parts as its height allows"),
      select("motor", "Propulsion", ["motor"], [["true", "Electric motor"], ["false", "Glider"]], String(motor), (v) => set({ motor: v })),
      select("tail", "Tail", ["fin", "winglet", "v_tail", ...(has("cone_len") ? ["cone_len"] : [])], Object.entries(TAIL), tailOf(value), (v) => v && set({ fin: String(STAB[v].fin), winglet: String(STAB[v].winglet), v_tail: String(STAB[v].vtail),
        // (a V-tail needs a longer lever arm)
        ...(!has("cone_len") || isTrue(value("v_tail") ?? "false") === STAB[v].vtail ? {} : { cone_len: STAB[v].vtail && !isTrue(base("v_tail") ?? "false") ? String(Math.max(+base("cone_len") || 0, vtailCone(nums(value("span"))[0], nums(value("bed"))[2]))) : base("cone_len") }) })),
      select("controls", "Control surfaces", ["servo_place", "elevon_root", "flaperon"], Object.entries(CONTROLS).map(([k, t]) => [k, t, noControl(k, value)]), controlOf(value),
        (v) => v && set({ flaperon: String(CONTROL[v].flap), elevon_root: String(CONTROL[v].eroot), servo_place: `"${CONTROL[v].servo}"`, ...hinges(v) })),
    ]],
    ["Flight", [number("sweep"), number("target_sm")]],
    ["Equipment", [motor ? number("motor_mass") : null, ...(!motor && isFree(value) ? [number("battery_mass", "ballast"), size("Ballast")] : [number("battery_mass"), number("battery_cells"), size("Battery")])]],
    ["Fuselage pins", [pins(), nums(value("align_rod") ?? "")[0] > 0 ? number("align_clear") : null]],
  ].map(([g, rows]) => [g, rows.filter(Boolean)]);
}
