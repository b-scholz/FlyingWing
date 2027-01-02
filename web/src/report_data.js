// =====================================================================
//  Design report, 1: the numbers and the text (the browser's version of tools/make_report.py)
// =====================================================================
//  reportData(json, name)   the numbers of tools/report_data.scad (RD, evaluated by the engine; the same file feeds
//                           `make report`) -> {sc, polar, items, ...}
//  performance(D)           speeds, sink, thrust and climb along the polar
//  reportMarkdown(D, info)  the report as Markdown: sections, tables and explanations as `make report` writes them.
//                           What needs the VLM / FEM (its sections 7 and 9-14) is left out: the full report has it.
//  web/test/report_parity.mjs compares the text with make_report.py's on the same data.
// =====================================================================
import { parseChecks, bomRows, CHECK_GROUPS } from "./checks.js";
import { handling } from "./dashboard.js";
import { flightMarkdown } from "./flight_text.js";
import FREE_TEXT from "./report_free.js";

const G0 = 9.81;

// ---------------------------------------------------------------- number formats as Python's (ties to even)
export function fx(v, d = 0) {
  if (v === null || v === undefined || Number.isNaN(v)) return "nan";
  if (!isFinite(v)) return v > 0 ? "inf" : "-inf";
  let s = Math.abs(v).toFixed(d);
  const t = Math.abs(v) * 10 ** d;                       // an exact tie (12.25): to even
  if (d <= 4 && t % 1 === 0.5 && (t / 10 ** d) === Math.abs(v) && Math.floor(t) % 2 === 0 && Number.isInteger(Math.abs(v) * 2 ** 20)) s = (Math.floor(t) / 10 ** d).toFixed(d);
  return (v < 0 || Object.is(v, -0) ? "-" : "") + s;
}
export const sg = (v, d) => { const s = fx(v, d); return s.startsWith("-") || s === "nan" ? s : "+" + s; };
export function g(v) {                                   // %g: 6 significant digits, no trailing zeros
  if (typeof v !== "number" || !isFinite(v)) return v === null || v === undefined ? "nan" : String(v);
  if (v === 0) return "0";
  const e = Math.floor(Math.log10(Math.abs(+v.toPrecision(6))));
  if (e >= -4 && e < 6) return String(+v.toPrecision(6));
  const [m, x] = v.toExponential(5).split("e");
  return `${+m}e${x[0]}${x.slice(1).padStart(2, "0")}`;
}
export function interp(x, xs, ys) {
  if (x <= xs[0]) return ys[0];
  const n = xs.length - 1;
  if (x >= xs[n]) return ys[n];
  let a = 0, b = n;
  while (b - a > 1) { const m = (a + b) >> 1; if (xs[m] <= x) a = m; else b = m; }
  return ys[a] + (ys[b] - ys[a]) * (x - xs[a]) / (xs[b] - xs[a]);
}
const argmax = (a) => a.reduce((k, v, i) => (v > a[k] ? i : k), 0);
const argmin = (a) => a.reduce((k, v, i) => (v < a[k] ? i : k), 0);

// ---------------------------------------------------------------- data
export const POLAR_COLS = ["CL", "V", "CDi", "CDp", "CD_base", "LD_untrimmed", "LD_built", "LD_target", "trim_built", "trim_target", "cl_clmax"];
const ITEM_REST = ["elevons", "fuselage + hatches", "main spar", "rear spar", "joiner", "tail cone, mount, fin", "servo boxes", "TPU hinges",
  "motor", "ESC", "receiver", "flight controller", "wiring", "servos", "ballast", "winglets"];
// (as tools/plot_analysis.py item_names)
function itemNames(n, sc) {
  const ns = sc.n_sec, fs = sc.fs > 0, motor = sc.motor > 0, flaperon = sc.flaperon > 0;
  const names = [...(ns === 1 ? ["wing panels"] : ns === 2 ? ["root sections", "outer sections"]
    : ["root sections", ...(ns === 4 ? ["mid sections"] : Array.from({ length: ns - 3 }, (_, k) => `mid sections ${k + 1}`)), "flap sections", "tip sections"]), ...ITEM_REST,
  ...(sc.drop_bay ? ["drop door", "payload", "payload release"] : []), ...(sc.cam_mount ? ["camera + mount"] : [])];
  for (let k = 1; names.length < n; k++) names.push(`further equipment ${k}`);
  const ren = flaperon ? { "servo boxes": "servo cradles, servo boxes", elevons: "elevons + flaperons" }
    : fs ? { "servo boxes": "servo cradles" } : {};
  if (!motor) Object.assign(ren, { "tail cone, mount, fin": "tail cone, fin", ESC: "BEC" });
  if (sc.v_tail) ren["tail cone, mount, fin"] = (ren["tail cone, mount, fin"] ?? "tail cone, mount, fin").replace("fin", "V-tail");
  if (sc.free) ren.receiver = "motor timer";
  return names.map((m) => ren[m] ?? m);
}
export function reportData(json, name) {
  const [wing, body, cone, span, polar, it, scalars, tables] = JSON.parse(json.replace(/undef/g, "null").replace(/\b(nan|-?inf)\b/g, "null"));
  const sc = Object.fromEntries(scalars);
  if (sc.free) sc.target_sm = +sc.SM_TGT.toFixed(1);           // (free flying: the margin the washout gives is the one to balance for)
  const names = itemNames(it.length, sc);
  return { name, wing, body, cone, span, polar, sc, tables: Object.fromEntries(tables || []), items: it.map(([mass, x], i) => ({ name: names[i], mass, x })) };
}
// what sits in the battery bay: free flying without a motor it is a weight
export const battName = (sc) => (sc.free && !(sc.motor > 0) ? "trim ballast" : "battery");
// the words for a free-flying design (report_free.js); missing: collects the entries that found nothing
export function freeText(md, sc, missing = null) {
  if (!sc.free) return md;
  for (const k of ["all", "either", ...(sc.motor > 0 ? [] : ["glider"])]) for (const [a, b] of FREE_TEXT[k]) { if (!md.includes(a) && k !== "either") missing?.push(a); md = md.split(a).join(b); }
  for (const [a, b] of FREE_TEXT.cut) { const i = md.indexOf(a), j = md.indexOf(b, i); if (i < 0 || j < 0) missing?.push(a); else md = md.slice(0, i) + md.slice(j); }
  return md;
}
export const polarCol = (D, n) => { const k = POLAR_COLS.indexOf(n); return D.polar.map((r) => r[k]); };

export function performance(D) {
  const sc = D.sc, c = (n) => polarCol(D, n);
  const o = c("V").map((v, i) => [v, i]).sort((a, b) => a[0] - b[0]).map((r) => r[1]);
  const by = (n) => { const a = c(n); return o.map((i) => a[i]); };
  const V = by("V"), CL = by("CL"), LD = by("LD_built"), ok = by("cl_clmax").map((x) => x < 1);
  const W = sc.AUW / 1000 * G0, v0 = Math.min(...V.filter((_, i) => ok[i])), v1 = V[V.length - 1], N = 800;
  const Vf = Array.from({ length: N }, (_, i) => (i === N - 1 ? v1 : v0 + (v1 - v0) * i / (N - 1)));
  const LDf = Vf.map((v) => interp(v, V, LD)), sink = Vf.map((v, i) => v / LDf[i]);
  const iS = argmin(sink), iL = argmax(LDf), mo = sc.motor > 0;
  // powered: linear thrust drop to the pitch speed (assumed motor data); glider: none
  const Vp = mo ? 0.85 * sc.motor_kv * 3.6 * sc.battery_cells * sc.prop_pitch * 0.0254 / 60 : NaN, T0 = mo ? sc.static_thrust / 1000 * G0 : 0;
  const T = Vf.map((v) => (mo ? Math.max(0, T0 * (1 - v / Vp)) : 0)), Dg = LDf.map((l) => W / l);
  const climb = Vf.map((v, i) => (T[i] - Dg[i]) * v / W);
  const over = Vf.filter((_, i) => T[i] >= Dg[i]), vmax = mo && over.length ? over[over.length - 1] : NaN;
  const note = mo && T[N - 1] >= Dg[N - 1] ? ` (thrust still exceeds drag at ${fx(v1, 0)} m/s, the end of the polar)` : "";
  const k = argmax(climb);
  return { V: Vf, LD: LDf, sink, T, D: Dg, climb, Vp, T0, W, motor: mo, v_minsink: Vf[iS], minsink: sink[iS], v_bestld: Vf[iL], bestld: LDf[iL],
    sink_bestld: sink[iL], v_stall: sc.V_STALL, v_cruise: sc.V, vmax, vmax_note: note, climb_max: climb[k], v_climb: Vf[k], CL: Vf.map((v) => interp(v, V, CL)) };
}

// ---------------------------------------------------------------- parts
const COUNTS = { "wing panels": 2, "root sections": 2, "mid sections": 2, "flap sections": 2, "tip sections": 2, "outer sections": 2, elevons: 2, "main spar": 2, "rear spar": 2,
  "servo boxes": 2, "servo cradles": 2, "TPU hinges": 8, servos: 2, winglets: 2, "elevons + flaperons": 2, "servo cradles, servo boxes": 2 };
const PRINTED = { "wing panels": "wing_left/right", "root sections": "root_left/right", "mid sections": "mid_left/right", "flap sections": "flap_left/right", "tip sections": "tip_left/right",
  "outer sections": "outer_left/right", elevons: "elevon + elevon_tip, left/right", "fuselage + hatches": "body_nose, body_tail, hatch_nose, hatch_tail",
  joiner: "joiner left/right, joiner_base", "tail cone, mount, fin": "body_end, motor_mount, fin", "tail cone, fin": "body_end, fin", "tail cone, mount, V-tail": "body_end, motor_mount, vtail_mount, vtail left/right", "tail cone, V-tail": "body_end, vtail_mount, vtail left/right", ballast: "lead / steel (tail_ballast)",
  "servo boxes": "servo_box, servo_cover, servo_horn", "servo cradles": "servo_cradle, servo_foot left/right",
  "TPU hinges": "hinges", winglets: "winglet_root + winglet, left/right", "elevons + flaperons": "elevon + elevon_tip, flaperon + flaperon2 ..., left/right",
  "servo cradles, servo boxes": "servo_cradle, servo_foot (flaperons), servo_box, servo_cover, servo_horn (elevons), left/right" };
Object.assign(PRINTED, { "drop door": "drop_door", "payload release": "release_mount, drop_latch", "camera + mount": "cam_mount" });
for (let k = 1; k < 9; k++) { COUNTS[`mid sections ${k}`] = 2; PRINTED[`mid sections ${k}`] = `${k === 1 ? "mid" : `mid${k}`}_left/right`; }

// ---------------------------------------------------------------- the design files' parameters
// top-level assignments [section, name, value, comment] of a design file (as make_report.py parse_scad)
export function parseScad(text) {
  const out = []; let section = "", buf = null, start = "";
  for (const line of text.split("\n")) {
    let m = line.match(/^\s*\/\*\s*\[(.+?)\]\s*\*\//);
    if (m && buf === null) { section = m[1]; continue; }
    if (buf === null) {
      m = line.match(/^([A-Za-z_]\w*)\s*=\s*(.*)$/);
      if (!m) continue;
      [, start, buf] = m;
    } else buf += " " + line.trim();
    const code = buf.replace(/\/\/.*/g, ""), n = (ch) => code.split(ch).length;
    if (n("[") === n("]") && n("(") === n(")") && code.includes(";")) {
      const cm = buf.match(/;\s*\/\/\s*(.*)$/);
      out.push([section, start, code.slice(0, code.lastIndexOf(";")).trim().replace(/\s+/g, " "), cm ? cm[1].trim() : ""]);
      buf = null;
    }
  }
  return out;
}
const clip = (v) => (v.length < 90 ? v : v.slice(0, 87) + "…");
function configSections(params, overridden) {
  const md = []; let cur = null, rows = [];
  const flush = () => { if (rows.length) md.push(`### ${cur || "General"}`, "", table(["parameter", "value", "comment"], rows, ["l", "l", "l"]), ""); };
  for (const [s, n, v, c] of params) {
    if (s !== cur) { flush(); cur = s; rows = []; }
    rows.push([`\`${n}\`` + (overridden.has(n) ? " *(overridden)*" : ""), `\`${clip(v)}\``, c.replace(/\|/g, "\\|")]);
  }
  flush();
  return md;
}

export function table(head, rows, align) {
  align = align || ["l", ...head.slice(1).map(() => "r")];
  return [`| ${head.join(" | ")} |`, `| ${align.map((a) => (a === "r" ? "---:" : a === "c" ? ":---:" : "---")).join(" | ")} |`,
    ...rows.map((r) => `| ${r.join(" | ")} |`)].join("\n");
}

// ---------------------------------------------------------------- the document
// info: { stamp, design ("designs/x.scad"), text (its source), bases: [[path, source]] nearest first, fails, warns, lines (the design report's echo), parts: [names],
//         est: the flight and load estimates (flight.js), or none }
export function reportMarkdown(D, info) {
  const sc = D.sc, name = D.name, p = performance(D);
  const WL = sc.AUW / (sc.AREA / 1e4);
  const cls = polarCol(D, "CL"), at = (n, cl) => interp(cl, cls, polarCol(D, n));
  const cld = sc.cl_design, cdi = at("CDi", cld), cdp = at("CDp", cld), cdb = at("CD_base", cld), cdt = cdi + cdp + cdb;
  const clb = interp(p.v_bestld, p.V, p.CL), cdiB = at("CDi", clb), cdpB = at("CDp", clb), reMac = sc.V * sc.MAC / 1000 / 1.5e-5;
  const np = sc.NP + (sc.np_shift || 0);               // the design neutral point: the margins are measured from it
  const smB = sc.SM_BUILT, smSrc = sc.np_shift ? "design neutral point" : "lifting line", smSh = (sc.np_shift || 0) / sc.MAC * 100;
  const xNw = sc.X_NOSE + 30, bayOut = !(sc.BAY0 <= sc.X_BATT_TGT && sc.X_BATT_TGT <= sc.BAY1);
  const bayShort = bayOut && Math.abs(smB - sc.target_sm) >= 1;
  const noseW = sc.CG_BUILT > sc.CG_TGT ? sc.AUW * (sc.CG_BUILT - sc.CG_TGT) / (sc.CG_TGT - xNw) : 0;
  const printed = { ...PRINTED }, counts = { ...COUNTS };
  if (D.items.some((i) => ["outer sections", "wing panels"].includes(i.name)) && !sc.el_two) printed.elevons = "elevon, left/right";
  if (sc.body_mid) printed["fuselage + hatches"] = "body_nose, body_mid, body_tail, hatch_nose, hatch_tail";
  if (sc.hs_n) counts["TPU hinges"] = 2 * Math.trunc(sc.hs_n);

  // ---- notes
  const warn = [];
  if (info.fails.length) warn.push(`${info.fails.length} design check${info.fails.length > 1 ? "s" : ""} failed: see [Parts and checks](#7-parts-and-checks)`);
  if (bayShort) warn.push(`the ${battName(sc)} would have to sit at X ${fx(sc.X_BATT_TGT)} mm for the target static margin of ${g(sc.target_sm)} %, outside its bay; as built the margin is ` +
    `${fx(smB, 1)} % (${smSrc})` + (noseW >= 1 ? `: about ${fx(noseW)} g of nose weight would restore the target` : "") + " (see [Weights and balance](#3-weights-and-balance))");
  else if (smB < 5) warn.push(`static margin as built only ${fx(smB, 1)} % (${smSrc})`);
  if (p.motor) warn.push("top speed and climb rate use **assumed** motor data (`motor_kv`, `prop_pitch`, `battery_cells`, `static_thrust`): set them in the design file");

  const md = [`# ${name}: design report`, "", info.stamp, "",
    "**Contents:** [At a glance](#at-a-glance) · [1 Overview](#1-overview) · [2 Configuration](#2-configuration) · [3 Weights and balance](#3-weights-and-balance) · [4 Performance](#4-performance) · " +
    "[5 Spanwise loading](#5-spanwise-loading) · [6 Stability](#6-stability) · [7 Parts and checks](#7-parts-and-checks) · " +
    (info.est ? "[Flight and load estimates](#flight-and-load-estimates) · " : "") +
    "[9–14 Structure to flight controller](#9-14-structure-to-flight-controller) · [Appendix: all parameters](#appendix-all-parameters)", ""];
  if (warn.length) md.push("> **Notes**", ">", ...warn.map((w) => `> * ${w}`), "");

  // ================================================================ the figures of the Summary tab
  const mark = { ok: "ok", warn: "note", fail: "**FAILED**" };
  md.push("## At a glance", "", "![key figures of the design](glance.png)", "", "### Handling", "",
    table(["axis", "status", "behaviour", "value", "what it means"], handling(D).map((h) => [h.axis, mark[h.level], h.verdict, h.value, h.note]), ["l", "l", "l", "l", "l"]), "");

  // ================================================================ 1 overview
  const key = [["span / area / aspect ratio", `${fx(sc.span)} mm / ${fx(sc.AREA / 1e4, 1)} dm² / ${fx(sc.AR, 2)}`],
    ["MAC / sweep / washout", `${fx(sc.MAC)} mm / ${g(sc.sweep)}° / ${g(sc.washout)}°`],
    ["all-up weight / wing loading", `${fx(sc.AUW)} g / ${fx(WL, 1)} g/dm²`],
    ["static margin (target / as built)", `${g(sc.target_sm)} % / ${fx(smB, 1)} %`],
    ["stall speed", `${fx(p.v_stall, 1)} m/s`],
    ["minimum sink", `${fx(p.minsink, 2)} m/s at ${fx(p.v_minsink, 1)} m/s`],
    ["best glide ratio", `${fx(p.bestld, 1)} at ${fx(p.v_bestld, 1)} m/s`],
    ["design point", `CL ${g(cld)} at ${fx(p.v_cruise, 1)} m/s, trimmed L/D ${fx(sc.LD_BUILT, 1)}`],
    ...(sc.free ? [["flies by itself (CG as built)", `CL ${fx(sc.CL_BUILT, 2)}; no control surfaces, no remote control`]] : []),
    ...(p.motor ? [["top speed, level (assumed motor)", `${fx(p.vmax, 1)} m/s${p.vmax_note}`], ["max climb rate (assumed motor)", `${fx(p.climb_max, 1)} m/s at ${fx(p.v_climb, 1)} m/s`]]
      : [["motor", "none (glider): hand launch, bungee or slope"]])];
  const wlClass = WL < 35 ? "a light, slow-flying glider (thermal / slope soaring)" : WL < 55 ? "a medium wing loading (allround)" : "a high wing loading (fast, needs speed)";
  md.push("## 1 Overview", "", "![assembly](assembly.png)", "", table(["", "value"], key), "",
    (sc.v_tail ? "*A flying wing with a V-tail shares the work of pitch stability between its swept wing and the tail: the two fixed panels behind the CG hold the nose up, so the airfoils need less reflex. " +
    `The washout (${g(sc.washout)}°) lets the tips carry less lift than an untwisted wing would need, and the elevons trim the rest. ` : `*A tailless flying wing has to provide pitch stability without a tail: the swept wing places the outer panels behind the CG and the washout (${g(sc.washout)}°) lets them carry less lift, ` +
    "so a nose-up disturbance raises the lift behind the CG more than ahead of it and pushes the nose back down. The price is that the tips fly at a lower lift coefficient than an untwisted wing " +
    `would need: some induced drag and some of the elevon travel go into trim. `) + `With ${fx(WL, 1)} g/dm² the wing loading is that of ${wlClass}; the aspect ratio ${fx(sc.AR, 1)} is high for a flying wing ` +
    "(induced drag ∝ CL²/(π·AR·e)).*", "",
    "### Exploded views", "", "![exploded view](exploded.png)", "", ...(sc.free ? [] : ["![flap section, exploded](exploded_flap.png)", ""]),
    "### Planform", "", "![planform](planform.png)", "",
    `*The neutral point (NP, X ${fx(np)} mm) is the point about which the pitching moment does not change with the angle of attack: the aerodynamic "pivot" of the whole aircraft. The CG must lie ` +
    `ahead of it; the distance in % of the mean aerodynamic chord (${fx(sc.MAC)} mm) is the static margin. The elevons sit on the outer, swept part of the trailing edge, far behind the CG, so they act ` +
    "both as elevator (together) and as ailerons (opposite).*", "");

  // ================================================================ 2 configuration
  md.push("## 2 Configuration", "", table(["quantity", "value"], [
    ["span", `${fx(sc.span)} mm`], ["wing area (incl. fuselage)", `${fx(sc.AREA / 1e4, 2)} dm²`], ["aspect ratio", fx(sc.AR, 2)], ["mean aerodynamic chord", `${fx(sc.MAC, 1)} mm`],
    ["quarter-chord sweep / washout / dihedral (estimate)", `${g(sc.sweep)}° / ${g(sc.washout)}° / ${g(sc.dihedral)}°`], ["neutral point X (lifting line)", `${fx(sc.NP, 1)} mm`],
    ["lift slope CL_α", `${fx(sc.CLA, 2)} /rad`], ["span efficiency e at CL design", fx(sc.E, 3)], ["Reynolds number at the MAC, design point", `${fx(reMac / 1000)} k`],
    p.motor ? ["motor / prop / battery (assumed)", `${g(sc.motor_kv)} kV, ${fx(sc.prop_d / 25.4)}×${g(sc.prop_pitch)}", ${g(sc.battery_cells)}S, ${g(sc.static_thrust)} g static thrust`]
      : ["motor", "none (glider); the battery feeds the receiver and the servos"],
    ["printer bed", `${g(sc.bed_x)} × ${g(sc.bed_y)} × ${g(sc.bed_z)} mm`]]), "",
    `*The lift slope of ${fx(sc.CLA, 2)} /rad is lower than the 2π of a thin 2D airfoil: a finite wing loses lift slope to its own downwash (more at low aspect ratio), and sweep reduces it by about cos Λ. ` +
    `The Reynolds number of about ${fx(reMac / 1000)} k at the MAC (lower toward the tips) is low: the boundary layer stays laminar far back and separates in laminar bubbles, which is why profile drag ` +
    "dominates and why the airfoils and the polars (NeuralFoil, n_crit 9) matter so much at this size. Every parameter of the design file is listed in the [appendix](#appendix-all-parameters).*", "");

  // ================================================================ 3 weights
  const rows = [...D.items].sort((a, b) => b.mass - a.mass).filter((i) => i.mass > 0).map((it) => {
    const n = counts[it.name] ?? 1;
    return [it.name, printed[it.name] ?? "", fx(it.mass, 1), n, fx(it.mass / n, 1), `${fx(it.mass / sc.AUW * 100, 1)} %`, fx(it.x)];
  });
  rows.push(["battery", "", fx(sc.m_batt, 1), 1, fx(sc.m_batt, 1), `${fx(sc.m_batt / sc.AUW * 100, 1)} %`, fx(sc.X_BATT)],
    ["**all-up weight**", "", `**${fx(sc.AUW, 1)}**`, "", "", "100 %", `**${fx(sc.CG_BUILT)}** (CG)`]);
  const dx = sc.AUW / sc.m_batt;
  md.push("## 3 Weights and balance", "",
    `Empty ${fx(sc.M_EMPTY)} g + battery ${fx(sc.m_batt)} g = **${fx(sc.AUW)} g**. Printed parts are estimated from their vase-mode shells (\`rho_wing\`, \`rho_body\`), not the STL volume: ` +
    "the slicer prints only the perimeter and the rib webs.", "",
    table(["item", "printed parts", "total g", "pieces", "g each", "share", "X (mm)"], rows, ["l", "l", "r", "r", "r", "r", "r"]), "",
    table(["balance", "X (mm)"], [["neutral point", fx(np, 1)], [`CG for ${g(sc.target_sm)} % static margin`, fx(sc.CG_TGT, 1)], [`CG as built (battery at X ${fx(sc.X_BATT)})`, fx(sc.CG_BUILT, 1)],
      ["battery position needed for the target", fx(sc.X_BATT_TGT, 1)], ["battery bay", `${fx(sc.BAY0)} … ${fx(sc.BAY1)}`]]), "",
    "![mass breakdown](mass.png)", "",
    `*The static margin is (X_NP − X_CG)/MAC. ${sc.v_tail ? "Even with the V-tail a flying wing has a short tail lever" : "A flying wing has no tail lever"}, so its pitch stability rests entirely on this margin: 5–15 % is the usual range; below about 5 % the wing becomes very ` +
    `sensitive to elevator and gusts, at 0 % it is neutral and behind that it diverges. As built the margin is **${fx(smB, 1)} %** (${smSrc}). Moving the battery by 1 mm moves the CG by ${fx(1 / dx, 2)} mm, ` +
    `so 1 mm of CG needs ${fx(dx, 1)} mm of battery travel` +
    (bayShort && noseW >= 1 ? `; the bay is too short for the target, so the CG has to come forward otherwise: about **${fx(noseW)} g** of nose weight (at X ${fx(xNw)}) or less mass in the tail (motor, tail cone, servos)`
      : bayOut ? "; the target position lies just past the bay, but at the bay's end the margin is within 1 % of the target" : "") +
    (p.motor ? `. Everything behind the CG (motor ${fx(sc.motor_mass)} g at the tail, elevons, outer wing) is weighted by its distance: that is why the pusher layout needs the battery far forward.*`
      : ". Without a motor at the tail the mass ahead of the CG dominates: the battery and the electronics go as far aft as the balance needs.*"), "");

  // ================================================================ 4 performance
  const spd = [["stall (first strip at cl_max, elevon neutral; lifting line)", fx(p.v_stall, 1), `CL ${fx(sc.CL_STALL, 2)}`],
    ["minimum sink", fx(p.v_minsink, 1), `sink ${fx(p.minsink, 2)} m/s`], ["best glide", fx(p.v_bestld, 1), `L/D ${fx(p.bestld, 1)}, sink ${fx(p.sink_bestld, 2)} m/s`],
    ["design point", fx(p.v_cruise, 1), `CL ${g(cld)}, L/D ${fx(sc.LD_BUILT, 1)}`]];
  if (p.motor) spd.push(["top speed, level (assumed motor)", fx(p.vmax, 1), `pitch speed ${fx(p.Vp, 1)} m/s${p.vmax_note}`], ["best climb (assumed motor)", fx(p.v_climb, 1), `${fx(p.climb_max, 1)} m/s`]);
  const tab = [];
  for (let i = 0; i < p.V.length; i += 40) tab.push([fx(p.V[i], 1), fx(p.CL[i], 2), fx(p.LD[i], 1), fx(p.sink[i], 2), sg(p.climb[i], 1)]);
  md.push("## 4 Performance", "",
    `All-up weight ${fx(sc.AUW)} g, trimmed with the battery as built, printed-surface drag factor \`cd_rough\` ${g(sc.cd_rough)}. Lifting line with the station polars.`, "",
    "### Speeds", "", table(["", "V (m/s)", ""], spd, ["l", "r", "l"]), "",
    "*In a steady glide the sink rate is V/(L/D), and V ∝ 1/√CL. **Best glide** (the flattest path, for distance) is where L/D peaks; **minimum sink** (the longest time aloft, for thermals) lies at a " +
    `higher CL and a lower speed, where CL^1.5/CD peaks: ${fx(p.v_minsink, 1)} m/s against ${fx(p.v_bestld, 1)} m/s. Stall comes ${fx(p.v_minsink - p.v_stall, 1)} m/s below the minimum-sink speed, a comfortable ` +
    `but not large margin for circling (the inner wing flies slower). The stall speed follows from the CL at which the first wing strip reaches its cl_max (CL ${fx(sc.CL_STALL, 2)}).*`, "",
    "### Polars", "", "![polars](polar.png)", "",
    `*Drag breakdown at the design point (CL ${g(cld)}): induced ${fx(cdi, 4)} (${fx(cdi / cdt * 100)} %), profile ${fx(cdp, 4)} (${fx(cdp / cdt * 100)} %), ${sc.v_tail ? "V-tail" : "fin"}, tail cone and base ${fx(cdb, 4)} ` +
    `(${fx(cdb / cdt * 100)} %). Induced drag grows with CL², profile drag only slowly: the L/D maximum lies where they are of similar size (at best glide, CL ${fx(clb, 2)}: induced ${fx(cdiB, 4)}, profile ` +
    `${fx(cdpB, 4)}). Trimming costs little here because the bell loading is designed to be self-trimming near the design CL; the trimmed curves differ from the untrimmed one mainly through the elevon's ` +
    "effect on the span loading. The elevon trim chart shows the deflection needed at each CL: positive (trailing edge down) when the CG is aft of the zero-trim CG, as built.*", "",
    `![${p.motor ? "powered performance" : "speed polar"}](performance.png)`, "",
    p.motor ? "*Powered flight: thrust T(V) = `static_thrust` · (1 − V/V_pitch), V_pitch = 0.85 · `motor_kv` · 3.6 V · `battery_cells` · `prop_pitch` = " + `${fx(p.Vp, 1)} m/s. Level top speed is where thrust ` +
      "equals drag; the climb rate is the excess power (T − D)·V divided by the weight, highest at a moderate speed where thrust is still high but the drag is near its minimum. **The motor data are assumed values.***"
      : `*The speed polar of the glider: sink rate over airspeed, trimmed as built. The tangent from the origin touches it at best glide (L/D ${fx(p.bestld, 1)}); its highest point is minimum sink.*`, "",
    "#### Speed polar (lifting line, trimmed as built)", "", table(["V (m/s)", "CL", "L/D", "sink (m/s)", p.motor ? "climb (m/s)" : "vertical (m/s)"], tab), "");

  // ================================================================ 5 spanwise
  const where = sc.ETA_STALL < 0.45 ? "near the root, so the tips and the elevons keep flying and the wing drops its nose instead of a wing (benign)"
    : "far outboard: a tip stall rolls the wing and takes away the elevon authority (critical)";
  md.push("## 5 Spanwise loading", "", "![spanwise](spanwise.png)", "",
    "*The span loading (cl·c along the span) shows how the lift is shared out. An **elliptic** loading gives the least induced drag for a given span (e = 1). This wing follows Prandtl's **bell** loading (1933): " +
    "the washout unloads the tips, the outboard wing even runs in upwash, which gives proverse yaw in turns and lets a tailless wing fly without winglets or fins; for the same span its induced drag is 1/e = " +
    `${fx(1 / sc.E, 2)}× that of an elliptic loading (e ${fx(sc.E, 2)}), Prandtl's argument being a longer span for the same root bending moment. The section-lift chart is the stall map: the first strip to reach ` +
    `cl_max is at η ${fx(sc.ETA_STALL, 2)}, ${where}. The root fairing carries more chord, so the loading runs smoothly from the fuselage into the wing.*`, "");

  // ================================================================ 6 stability
  const clbt = sc.CLB_SW + sc.CLB_DH + sc.CLB_F, cnbt = sc.CNB_W + sc.CNB_B + sc.CNB_F, ratio = cnbt ? Math.abs(clbt / cnbt) : Infinity;
  md.push("## 6 Stability", "", table(["pitch", "value"], [
    ["static margin: zero trim / target / as built", `${fx(sc.SM_ZERO + smSh, 1)} / ${g(sc.target_sm)} / ${fx(sc.SM_BUILT, 1)} %`], ["lift slope CL_α", `${fx(sc.CLA, 2)} /rad`], ["pitch damping Cm_q", fx(sc.CMQ, 2)]]), "",
    `*Pitch damping Cm_q (${fx(sc.CMQ, 2)}) resists pitch rate: a ${sc.v_tail ? "flying wing with a V-tail has more of it than without, but still little (a short" : "tailless wing has little of it (no"} tail arm), which makes its short-period mode quick and its response to elevator crisp. The zero-trim static ` +
    `margin (${fx(sc.SM_ZERO + smSh, 1)} %) is where the CG would sit for zero elevon deflection at the design CL.*`, "", "![stability](stability.png)", "",
    `*Lateral-directional: **Cl_β** (rolling moment from sideslip, negative = stable, the "dihedral effect") is ${sg(clbt, 4)} /rad, almost all from the ${g(sc.sweep)}° sweep: in a sideslip the forward-moving ` +
    `wing sees more lift. **Cn_β** (yawing moment, positive = weathercock stable) is only ${sg(cnbt, 4)}: the wing's sweep ${sg(sc.CNB_W, 4)}, the fuselage destabilises (${sg(sc.CNB_B, 4)}), the ${sc.v_tail ? "V-tail" : "fin"} adds ` +
    `${sg(sc.CNB_F, 4)}. Directional stability is the weak axis of every flying wing. A large |Cl_β/Cn_β| (${fx(ratio)}) means the wing rolls strongly in response to a small sideslip: the classic origin of Dutch ` +
    `roll (wing rocking). **Cn_δa** (${sg(sc.CNDA, 4)}) is the yaw from aileron: positive is proverse. In a steady roll the rolling-rate term dominates: net yaw ${sg(sc.CN_ROLL, 4)} ` +
    `(${sc.CN_ROLL > 0 ? "proverse" : "adverse: the nose swings out of the turn first"}). The **spiral** criterion Cl_β·Cn_r − Cn_β·Cl_r (${sg(sc.SPIRAL * 1e6)}·10⁻⁶) is ` +
    `${sc.SPIRAL > 0 ? "positive: the wing levels itself" : "negative or zero: the bank slowly tightens unless corrected, normal and harmless if slow"}.*`, "");

  // ================================================================ 7 parts and checks
  md.push("## 7 Parts and checks", "",
    `Design checks (\`lib/report.scad\`): **${info.fails.length ? `${info.fails.length} FAILED` : "OK"}**.` + (info.warns.length ? ` ${info.warns.length} warning${info.warns.length > 1 ? "s" : ""}.` : ""), "");
  const checks = [...info.fails.map((l) => ["failed", l]), ...info.warns.map((l) => ["warning", l])];
  if (checks.length) md.push(table(["check", "message"], checks.map(([a, l]) => [`**${a}**`, l.replace(/\|/g, "\\|")]), ["l", "l"]), "");
  md.push("*These are the checks the design file makes itself: fits, clearances, wall thicknesses, joints, balance. The checks of the STL files (closed meshes, bed and build volume, one island per layer for vase mode) " +
    "run on the desktop: `make check` with the downloaded design.*", "");
  if (info.parts?.length) md.push(`Printed parts: ${info.parts.map((x) => `\`${x}\``).join(", ")}.`, "");
  const bom = bomRows(info.lines);
  if (bom.length) md.push("### Bill of materials (bought parts, one aircraft)", "", table(["item", "qty", "specification", "where / use"], bom, ["l", "r", "l", "l"]), "",
    "*Cut lengths are rounded up; trim the rods to fit at assembly.*", "");
  if (info.lines.some((l) => /print height [\d.]+ /.test(l))) md.push("### Print heights", "", "![print height of each part against the printer](printfit.png)", "");
  // every line of the design report, by topic (checks.js)
  const all = parseChecks(info.lines), bar = (t) => t.replace(/\|/g, "\\|").replace(/\*/g, "\\*");
  md.push("### All design checks and dimensions", "", "Computed by the design itself (`lib/report.scad`); mm, g and degrees unless named. X runs aft from the wing root's leading edge, s along the wing from its root face. Rows with a status are checks, the others dimensions.", "");
  for (const gr of CHECK_GROUPS) {
    const rows = all.filter((c) => c.group === gr);
    if (rows.length) md.push(`#### ${gr}`, "", table(["item", "status", "details"], rows.map((c) => [bar(c.title), c.status === "failed" ? "**FAILED**" : c.status, bar(c.details.join("; "))]), ["l", "l", "l"]), "");
  }

  // ================================================================ estimates
  if (info.est) md.push(flightMarkdown(D, p, info.est));

  // ================================================================ appendix
  md.push("## Appendix: all parameters", "");
  const own = parseScad(info.text), file = info.design.split("/").pop();
  if (info.bases.length) {
    if (own.length) md.push(`#### Set by \`${file}\` (override the base design)`, "", table(["parameter", "value", "comment"], own.map(([, n, v, c]) => [`\`${n}\``, `\`${clip(v)}\``, c.replace(/\|/g, "\\|")]), ["l", "l", "l"]), "");
    const names = new Set(own.map((r) => r[1]));
    for (const [path, src] of info.bases) {
      const ps = parseScad(src);
      md.push(`#### Base design \`${path}\``, "", ...configSections(ps, names));
      for (const r of ps) names.add(r[1]);
    }
  } else md.push(...configSections(own, new Set()));
  return freeText(md.join("\n"), sc, info.missing);
}
