// =====================================================================
//  AST -> OpenSCAD source, and the flattened design for the WASM STL export
// =====================================================================
//  flattenDesign(): one self-contained .scad (no includes) for OpenSCAD:
//    * every top-level variable whose value the JS engine computed is written as a literal (numbers in
//      shortest round-trip form, so OpenSCAD reads back the identical double); function values and
//      special variables keep their expression
//    * all function and module definitions as written in the library
//    * the top-level statements reduced to print_part(part) (no report echo)
//  OpenSCAD then spends its time on the geometry only instead of re-deriving ~2000 constants.
// =====================================================================
import { expand } from "./compile.js";
import { Range } from "./runtime.js";

const PREC = { "||": 1, "&&": 2, "==": 3, "!=": 3, "<": 4, "<=": 4, ">": 4, ">=": 4, "+": 5, "-": 5, "*": 6, "/": 6, "%": 6, "^": 8 };

export function numLit(v) {
  if (v !== v) return "(0/0)";
  if (v === Infinity) return "(1/0)";
  if (v === -Infinity) return "(-1/0)";
  if (Object.is(v, -0)) return "-0";
  return String(v);
}
export function strLit(s) {
  return '"' + s.replace(/\\/g, "\\\\").replace(/"/g, '\\"').replace(/\n/g, "\\n").replace(/\t/g, "\\t").replace(/\r/g, "\\r") + '"';
}
// a run-time value as an OpenSCAD literal; null if it cannot be written (function values)
export function valueLit(v) {
  if (v === undefined) return "undef";
  if (typeof v === "number") return numLit(v);
  if (typeof v === "boolean") return v ? "true" : "false";
  if (typeof v === "string") return strLit(v);
  if (v instanceof Range) return `[${numLit(v.b)} : ${numLit(v.s)} : ${numLit(v.e)}]`;
  if (Array.isArray(v)) {
    const parts = [];
    for (const x of v) { const s = valueLit(x); if (s === null) return null; parts.push(s); }
    return "[" + parts.join(", ") + "]";
  }
  return null;
}

function args(as) { return as.map((a) => (a.name ? `${a.name} = ${ex(a.e)}` : ex(a.e))).join(", "); }
function params(ps) { return ps.map((p) => (p.def ? `${p.name} = ${ex(p.def)}` : p.name)).join(", "); }

export function ex(e) {
  switch (e.t) {
    case "num": return numLit(e.v);
    case "str": return strLit(e.v);
    case "lit": return e.v === undefined ? "undef" : String(e.v);
    case "const": return valueLit(e.v) ?? "undef";
    case "id": return e.name;
    case "bin": return `(${ex(e.l)} ${e.op} ${ex(e.r)})`;
    case "un": return `(${e.op}${ex(e.e)})`;
    case "cond": return `(${ex(e.c)} ? ${ex(e.a)} : ${ex(e.b)})`;
    case "index": return `${ex(e.e)}[${ex(e.i)}]`;
    case "member": return `${ex(e.e)}.${e.m}`;
    case "range": return `[${ex(e.b)} : ${e.s ? ex(e.s) + " : " : ""}${ex(e.e)}]`;
    case "list": return `[${e.items.map(el).join(", ")}]`;
    case "let": return `(let (${args(e.as)}) ${ex(e.body)})`;
    case "lambda": return `(function (${params(e.params)}) ${ex(e.body)})`;
    case "assert": return `(assert(${args(e.args)})${e.body ? " " + ex(e.body) : ""})`;
    case "echo": return `(echo(${args(e.args)})${e.body ? " " + ex(e.body) : ""})`;
    case "callexpr": return `${e.f.t === "id" ? e.f.name : "(" + ex(e.f) + ")"}(${args(e.args)})`;
  }
  throw new Error(`emit: expression ${e.t}`);
}
function el(x) {   // list element (comprehensions)
  switch (x.t) {
    case "cfor_in": return `for (${args(x.as)}) ${el(x.body)}`;
    case "cfor": return `for (${args(x.init)}; ${ex(x.cond)}; ${args(x.upd)}) ${el(x.body)}`;
    case "cif": return `if (${ex(x.c)}) ${x.b && x.a.t === "cif" && !x.a.b ? `(${el(x.a)})` : el(x.a)}${x.b ? ` else ${el(x.b)}` : ""}`;
    case "clet": return `let (${args(x.as)}) ${el(x.body)}`;
    case "each": return `each ${el(x.e)}`;
    default: return ex(x);
  }
}

export function st(s, ind = "") {
  const m = (s.mods || []).join("");
  const body = (list) => (list.length === 1 && list[0].t === "call" ? " " + st(list[0], ind).trimStart() : ` {\n${list.map((x) => st(x, ind + "  ")).join("")}${ind}}\n`);
  switch (s.t) {
    case "assign": return `${ind}${s.name} = ${ex(s.e)};\n`;
    case "fundef": return `${ind}function ${s.name}(${params(s.params)}) = ${ex(s.body)};\n`;
    case "moddef": return `${ind}module ${s.name}(${params(s.params)}) {\n${s.body.map((x) => st(x, ind + "  ")).join("")}${ind}}\n`;
    case "block": return `${ind}{\n${s.body.map((x) => st(x, ind + "  ")).join("")}${ind}}\n`;
    case "include": return `${ind}include <${s.path}>\n`;
    case "use": return `${ind}use <${s.path}>\n`;
    case "if": return `${ind}${m}if (${ex(s.c)}) {\n${s.then.map((x) => st(x, ind + "  ")).join("")}${ind}}${s.els ? ` else {\n${s.els.map((x) => st(x, ind + "  ")).join("")}${ind}}` : ""}\n`;
    case "for": return `${ind}${m}${s.kind} (${args(s.as)}) {\n${s.body.map((x) => st(x, ind + "  ")).join("")}${ind}}\n`;
    case "letstmt": return `${ind}${m}let (${args(s.as)}) {\n${s.body.map((x) => st(x, ind + "  ")).join("")}${ind}}\n`;
    case "call": {
      const head = `${ind}${m}${s.name}(${args(s.args)})`;
      if (!s.children.length) return head + ";\n";
      return head + ` {\n${s.children.map((x) => st(x, ind + "  ")).join("")}${ind}}\n`;
    }
  }
  throw new Error(`emit: statement ${s.t}`);
}

// the flattened design: G = the globals of a JS run of the same design (part / side as for the STL)
export function flattenDesign(files, mainPath, overrides, G, keepTop = (s) => s.t === "call" && s.name === "print_part") {
  const { used, top } = expand(files, mainPath);
  const funcs = new Map(), mods = new Map(), order = [], seen = new Map();
  for (const s of [...used, ...top]) {
    if (s.t === "fundef") funcs.set(s.name, s);
    else if (s.t === "moddef") mods.set(s.name, s);
  }
  for (const s of top) if (s.t === "assign" && !seen.has(s.name)) { seen.set(s.name, true); order.push(s.name); }
  for (const n of Object.keys(overrides)) if (!seen.has(n)) { seen.set(n, true); order.push(n); }
  // the last expression of every variable (for the ones that stay expressions)
  const lastExpr = new Map();
  for (const s of top) if (s.t === "assign") lastExpr.set(s.name, s.e);
  let out = `// flattened by the FlyingWing web designer: constants precomputed, library functions and modules verbatim\n`;
  let nLit = 0, nExpr = 0;
  for (const n of order) {
    let text = null;
    if (n[0] !== "$" && n in G) text = valueLit(G[n]);
    if (text === null) {
      const o = overrides[n];
      text = o !== undefined ? (typeof o === "string" ? o : valueLit(o)) : ex(lastExpr.get(n));
      nExpr++;
    } else nLit++;
    out += `${n} = ${text};\n`;
  }
  for (const f of funcs.values()) out += st(f);
  for (const m of mods.values()) out += st(m);
  for (const s of top) if (s.t !== "assign" && s.t !== "fundef" && s.t !== "moddef" && keepTop(s)) out += st(s);
  return { text: out, nLit, nExpr };
}
