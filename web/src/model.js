// =====================================================================
//  Design model: parameters of a design file chain, and the generated .scad
// =====================================================================
//  A design is a base design (one of designs/*.scad) plus overrides {name: OpenSCAD expression}.
//  Parameters (name, expression, group, documentation, Customizer options) are read from the design
//  files themselves: wing1860_fin_motor.scad holds them all under /* [Group] */ headers, derived designs
//  override values. The generated file has the repository's own design form:
//      include <base.scad>          + the airfoil includes the new values need
//      name = value;  // doc        (grouped like the base)
// =====================================================================
import { tokenize } from "./scad/parse.js";

// top-level assignments of one file: [{name, expr, group, doc, options, line}]
export function scanAssignments(src, file) {
  const toks = tokenize(src, file);
  const lines = src.split("\n");
  // group headers by line
  const groups = [];
  lines.forEach((l, i) => { const m = l.match(/^\s*\/\*\s*\[([^\]]+)\](.*?)\*\/\s*(.*)$/); if (m) groups.push({ line: i + 1, name: m[1].trim(), note: (m[2] + " " + m[3]).trim() }); });
  const out = [];
  let depth = 0;
  for (let i = 0; i < toks.length; i++) {
    const t = toks[i];
    if (t.k === "{" || t.k === "(" || t.k === "[") depth++;
    else if (t.k === "}" || t.k === ")" || t.k === "]") depth--;
    else if (t.k === "id" && t.v === "function" && depth === 0) {     // skip  function f(...) = ...;
      while (i < toks.length && toks[i].k !== ";") i++;
      continue;
    } else if (depth === 0 && t.k === "id" && toks[i + 1]?.k === "=" && (i === 0 || [";", "}", "include", "use"].includes(toks[i - 1].k) || toks[i - 1].line < t.line)) {
      // expression up to the ; at depth 0
      let j = i + 2, d = 0;
      while (j < toks.length && !(d === 0 && toks[j].k === ";")) {
        const k = toks[j].k;
        if (k === "(" || k === "[" || k === "{") d++;
        else if (k === ")" || k === "]" || k === "}") d--;
        j++;
      }
      const expr = src.slice(toks[i + 2].s, toks[j - 1].e).trim();
      const endLine = toks[j].line;
      // trailing comment on the line of the ; ; Customizer options when it is a [list] / [range]
      const col = toks[j].s - (src.lastIndexOf("\n", toks[j].s - 1) + 1);
      const after = lines[endLine - 1].slice(col + 1);
      const cm = after.match(/\/\/\s?(.*)$/);
      let doc = cm ? cm[1].trim() : "";
      let options = null;
      const om = doc.match(/^\[([^\]]*)\]\s*(.*)$/);
      if (om) { options = om[1]; doc = om[2]; }
      // comment lines directly above (no blank line in between, not a group header)
      const above = [];
      for (let k = t.line - 2; k >= 0; k--) {
        const l = lines[k];
        if (/^\s*\/\/(?!\s*=)/.test(l)) above.unshift(l.replace(/^\s*\/\/\s?/, "")); else break;
      }
      const g = groups.filter((x) => x.line < t.line).pop();
      out.push({ name: t.v, expr, line: t.line, group: g ? g.name : "General", doc, above: above.join("\n"), options });
      i = j;
    }
  }
  return out;
}

// the design files of a design, base first: designs/a.scad includes designs/b.scad ...
export function designChain(files, path) {
  const chain = [];
  const visit = (p) => {
    const src = files[p];
    if (src === undefined) return;
    for (const m of src.matchAll(/^\s*include\s*<([^>]+)>/gm)) {
      const inc = m[1].trim();
      const q = inc.startsWith("../") ? inc.replace(/^\.\.\//, "") : `designs/${inc}`;
      if (q.startsWith("designs/") && files[q] !== undefined) visit(q);
    }
    chain.push(p);
  };
  visit(path);
  return chain;
}

// merged parameters of a design: ordered by the base's groups; value / doc of the most derived file
export function designParams(files, path) {
  const chain = designChain(files, path);
  const map = new Map();
  const order = [];
  chain.forEach((p, level) => {
    for (const a of scanAssignments(files[p], p)) {
      if (map.has(a.name)) {
        const o = map.get(a.name);
        map.set(a.name, { ...o, expr: a.expr, setIn: p, doc: a.doc || o.doc, above: a.above || o.above, options: a.options ?? o.options, baseExpr: o.baseExpr });
      } else {
        map.set(a.name, { ...a, setIn: p, baseExpr: a.expr, definedIn: p, doc0: a.doc });
        order.push(a.name);
      }
    }
  });
  return { chain, params: order.map((n) => map.get(n)) };
}

// airfoil catalog from airfoils/*.scad: {NAME: {file, polar, title}}
export function airfoilCatalog(files) {
  const cat = {};
  for (const [p, src] of Object.entries(files)) {
    if (!p.startsWith("airfoils/")) continue;
    const m = src.match(/function airfoil_([A-Za-z0-9]+)_slice\s*\(/);
    if (m) cat[m[1]] = { ...(cat[m[1]] || {}), file: p, title: (src.split("\n")[0] || "").replace(/^\/\/\s*/, "") };
    const q = src.match(/function airfoil_([A-Za-z0-9]+)_polar\s*\(/);
    if (q) cat[q[1]] = { ...(cat[q[1]] || {}), polar: p };
  }
  for (const k of Object.keys(cat)) if (!cat[k].file || !cat[k].polar) delete cat[k];
  // designed airfoils defined inside a design file (its generated block, tools/optimize_wing.py --apply): usable
  // with that design (and the designs built on it), not included from a file
  for (const [p, src] of Object.entries(files)) {
    if (!p.startsWith("designs/")) continue;
    for (const m of src.matchAll(/function airfoil_([A-Za-z0-9_]+?)_slice\s*\(/g))
      if (!cat[m[1]] && new RegExp(`function airfoil_${m[1]}_polar\\s*\\(`).test(src))
        cat[m[1]] = { file: p, polar: p, inline: true, title: `designed airfoil (in ${p})` };
  }
  return cat;
}

// airfoils = [[u, airfoil_X_slice(), airfoil_X_polar(), cm], ...] <-> [{u, uText, name, cm}]
// u may be an arithmetic expression (225/850); cm any expression (airfoil_X_polar()[1], airfoil_X_cm0(), a number).
// [] if the expression has another form (the editor then shows the text).
function splitTop(s, sep = ",") {
  const out = []; let d = 0, q = false, cur = "";
  for (const c of s) {
    if (c === '"') q = !q;
    if (!q && (c === "[" || c === "(")) d++;
    if (!q && (c === "]" || c === ")")) d--;
    if (!q && d === 0 && c === sep) { out.push(cur.trim()); cur = ""; } else cur += c;
  }
  if (cur.trim()) out.push(cur.trim());
  return out;
}
export function parseAirfoils(expr) {
  const t = expr.trim();
  if (!t.startsWith("[") || !t.endsWith("]")) return [];
  const rows = [];
  for (const r of splitTop(t.slice(1, -1))) {
    if (!r.startsWith("[") || !r.endsWith("]")) return [];
    const f = splitTop(r.slice(1, -1));
    if (f.length !== 4) return [];
    const m = f[1].match(/^airfoil_(\w+)_slice\(\)$/), q = f[2].match(/^airfoil_(\w+)_polar\(\)$/);
    if (!m || !q || m[1] !== q[1] || !/^[-0-9.eE+*/() ]+$/.test(f[0])) return [];
    let u;
    try { u = Function(`"use strict"; return (${f[0]});`)(); } catch { return []; }
    if (typeof u !== "number" || !isFinite(u)) return [];
    rows.push({ u, uText: f[0], name: m[1], cm: f[3] });
  }
  return rows;
}
export function airfoilsExpr(rows) {
  const uOf = (r) => (r.uText !== undefined && Math.abs(Function(`"use strict"; return (${r.uText});`)() - r.u) < 1e-12 ? r.uText : String(+r.u.toFixed(6)));
  return "[\n" + rows.map((r) => `  [${uOf(r)}, airfoil_${r.name}_slice(), airfoil_${r.name}_polar(), ${r.cm || `airfoil_${r.name}_polar()[1]`}]`).join(",\n") + "]";
}

// the airfoils an expression refers to
export function airfoilRefs(text) { return [...new Set([...text.matchAll(/airfoil_(\w+?)_(?:slice|polar|cm0)\s*\(/g)].map((m) => m[1]))]; }

// names the Makefile reads from the design file itself (sed): repeated in derived designs
// the first line of the files this app writes (GENERATED: also those from before its name was PlankCraft)
export const GENERATED = /Generated by (?:PlankCraft|the FlyingWing web designer)/;
export const MAKE_FLAGS = ["wing_sections", "elevon_root", "servo_place", "mid_count", "flaperon", "flaperon_sections", "winglet", "motor", "fin", "v_tail", "body_mid_len", "body_width", "drop_bay"];

// the definitions of a designed airfoil in a design file: its functions, each up to the first line that ends in ";"
function designedAirfoil(src, name) {
  return [...src.matchAll(new RegExp(`^function airfoil_${name}_\\w+\\s*\\([^]*?;[ \\t]*$`, "gm"))].map((m) => m[0]).join("\n");
}

// the generated design file
export function generateDesign({ name, base, title, notes, overrides, params, files, catalog, blocks }) {
  const baseFile = base.replace(/^designs\//, "");
  const byName = new Map(params.map((p) => [p.name, p]));
  const lines = [];
  lines.push("// =====================================================================");
  lines.push(`//  Design "${name}"${title ? ": " + title : ""}`);
  lines.push("// =====================================================================");
  lines.push(`//  Generated by PlankCraft (web/) from ${baseFile}: the base design with the`);
  lines.push("//  values below overridden (OpenSCAD keeps the last assignment of a top-level variable).");
  for (const l of (notes || "").split("\n").filter((x) => x.trim())) lines.push(`//  ${l}`);
  lines.push("// =====================================================================");
  lines.push(`include <${baseFile}>`);
  // airfoil files the overrides use that the chain does not include yet
  const chainText = designChain(files, base).map((p) => files[p]).join("\n");
  const need = new Set(), copied = [];
  for (const v of Object.values(overrides)) for (const a of airfoilRefs(v)) need.add(a);
  for (const a of need) {
    const c = catalog[a];
    if (!c) continue;
    if (c.inline) {        // a designed airfoil: in the base design's chain, in the kept blocks, or copied from its design
      const def = `function airfoil_${a}_slice`;
      if (!chainText.includes(def) && !(blocks || "").includes(def)) copied.push(designedAirfoil(files[c.file], a));
      continue;
    }
    for (const f of [c.file, c.polar]) if (!chainText.includes(`<../${f}>`)) lines.push(`include <../${f}>`);
  }
  lines.push("");
  // Makefile flags: the effective value of each (overridden or set in the chain) repeated here
  const flags = MAKE_FLAGS.filter((f) => byName.has(f) && (overrides[f] !== undefined || byName.get(f).setIn !== "designs/wing1860_fin_motor.scad"));
  if (flags.length) {
    for (const f of flags) {
      const v = overrides[f] ?? byName.get(f).expr;
      lines.push(`${f.padEnd(14)}= ${v};${" ".repeat(Math.max(1, 10 - v.length))}// (repeated: the Makefile reads it from the design file)`);
    }
    lines.push("");
  }
  // overrides by group, in parameter order
  const groups = new Map();
  for (const p of params) {
    if (overrides[p.name] === undefined || MAKE_FLAGS.includes(p.name)) continue;
    if (!groups.has(p.group)) groups.set(p.group, []);
    groups.get(p.group).push(p);
  }
  for (const n of Object.keys(overrides)) if (!byName.has(n)) {
    if (!groups.has("Added")) groups.set("Added", []);
    groups.get("Added").push({ name: n, doc: "" });
  }
  for (const [g, ps] of groups) {
    lines.push(`/* [${g}] */`);
    for (const p of ps) {
      const v = overrides[p.name];
      // the generic description of the first definition (a derived design's comment often describes its own value)
      const d = p.doc0 || p.doc;
      const doc = d ? `  // ${d}` : "";
      if (v.includes("\n")) lines.push(`${p.name} = ${v};${doc}`);
      else lines.push(`${p.name.padEnd(14)}= ${v};${doc}`);
    }
    lines.push("");
  }
  // generated blocks of the design (designed airfoils ...), kept as they are
  if (blocks && blocks.trim()) lines.push(blocks.trim(), "");
  if (copied.length) lines.push("// ==== generated: copied airfoils ====", ...copied, "// ==== end: copied airfoils ====", "");
  return lines.join("\n");
}

// the designs' names before 0.1.1: saved work and downloaded files refer to them
const OLD_NAMES = { wing1_8_default: "wing1860_fin_motor", wing1_8_optimized: "wing1860_fin_motor_opt", wing1m: "wing1000_fin_motor", wing1m_fs: "wing1000_fin_motor_bodyservo",
  wing1m_glider: "wing1000_fin", wing1m_winglet: "wing1000_fin_winglet", wing1m_winglet3: "wing1000_fin_winglet_rod3", wing1m_fpv: "wing1000_fin_winglet_motor_fpv",
  wing2_5m: "wing2500_winglet_motor_flaperon", sar2_2m: "wing2200_winglet_motor_sar" };
const OLD_FILE = new RegExp(`\\b(${Object.keys(OLD_NAMES).join("|")})\\.scad\\b`, "g"), OLD_AF = new RegExp(`\\bairfoil_(${Object.keys(OLD_NAMES).map((n) => n.toUpperCase()).join("|")})_(?=\\d+_)`, "g");
export const currentNames = (files, text) => String(text).replace(OLD_FILE, (m, n) => (files[`designs/${m}`] === undefined ? `${OLD_NAMES[n]}.scad` : m))
  .replace(OLD_AF, (m, n) => `airfoil_${OLD_NAMES[n.toLowerCase()].toUpperCase()}_`);

// a design file loaded by the user: its base (the design it includes) and its assignments as overrides
export const BLOCK_RE = /\/\/ ==== generated: (.+?) ====\n[\s\S]*?\/\/ ==== end: \1 ====\n?/g;
export function importDesign(files, path, text) {
  text = currentNames(files, text);
  // generated blocks (tools/design_io.py set_block: designed airfoils, airfoil includes): kept verbatim
  const blocks = [...text.matchAll(BLOCK_RE)].map((m) => m[0].trim()).join("\n\n");
  text = text.replace(BLOCK_RE, "");
  const inc = [...text.matchAll(/^\s*include\s*<([^>]+)>/gm)].map((m) => m[1].trim());
  const baseInc = inc.find((i) => !i.includes("airfoils/") && files[`designs/${i.replace(/^\.\.\/designs\//, "")}`] !== undefined);
  if (!baseInc) throw new Error("the design must include one of the repository designs (include <wing1860_fin_motor.scad> ...)");
  const base = `designs/${baseInc.replace(/^\.\.\/designs\//, "")}`;
  const overrides = {};
  for (const a of scanAssignments(text, path)) overrides[a.name] = a.expr;
  return { base, overrides, blocks };
}
