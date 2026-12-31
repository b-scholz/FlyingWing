// =====================================================================
//  CSG builder: the evaluated module tree as an OpenSCAD CSG file
// =====================================================================
//  The JS engine does what `openscad -o part.csg` does - evaluate the design down to primitives with
//  literal arguments, transforms and booleans - and OpenSCAD (WASM) only builds the geometry from that
//  file. Each statement that is a child of an operator becomes one child node (a for loop or an if
//  with several objects is one group(), as in OpenSCAD); user module instances are group() nodes;
//  background (%) objects are left out (OpenSCAD does not render them). Primitives that tessellate get
//  the $fn / $fa / $fs in effect as explicit arguments. Numbers are written in shortest round-trip
//  form, so OpenSCAD reads the identical doubles.
// =====================================================================
import { valueLit } from "./emit.js";

const TESS = new Set(["circle", "sphere", "cylinder", "rotate_extrude", "linear_extrude", "offset", "text", "roof"]);

// the tree's coordinates cut to n decimals. The WebAssembly OpenSCAD now and then loses a hull whose corners lie in one plane but for the
// last digits of the doubles (a slit missing in the print, and no message), or stops ("memory access out of bounds" at one value of a
// parameter and not beside it). tries: the texts to render, one after the other until one gives a mesh - 1 nm, 0.1 um, the doubles
export const rounded = (text, n = 4) => text.replace(new RegExp(`(\\.\\d{${n}})\\d+(?![\\d]*e)`, "g"), "$1");
export const tries = (text) => [() => rounded(text, 6), () => rounded(text, 4), () => text];
export class CsgBuilder {
  constructor() {
    this.S = null;
    this.stack = [[]];        // node lists being filled
  }
  get cur() { return this.stack[this.stack.length - 1]; }
  collect(fn) {
    this.stack.push([]);
    try { fn(); } catch (e) { this.stack.pop(); throw e; }
    return this.stack.pop();
  }
  user(name, bg, fn) {
    if (bg) return;
    const kids = this.collect(fn);
    if (kids.length) this.cur.push({ name: "group", a: "", kids });
  }
  // intersection_for: an intersection() of its iterations (one group each)
  ifor(fn) {
    const saved = this.iters;
    this.iters = [];
    try { fn(); this.cur.push({ name: "intersection", a: "", kids: this.iters }); } finally { this.iters = saved; }
  }
  iter(fn) {
    const k = this.collect(fn);
    this.iters.push(k.length === 1 ? k[0] : { name: "group", a: "", kids: k });
  }
  op(name, args, ch, bg, pos) {
    if (bg) return;
    if (name === "echo" || name === "assert") return;
    const a = args();
    const parts = [];
    for (const v of a.p) { const s = valueLit(v); parts.push(s ?? "undef"); }
    for (const [k, v] of Object.entries(a.n)) { const s = valueLit(v); parts.push(`${k} = ${s ?? "undef"}`); }
    if (TESS.has(name)) {
      for (const k of ["$fn", "$fa", "$fs"]) if (!(k in a.n)) parts.push(`${k} = ${valueLit(this.S[k])}`);
    }
    const kids = [];
    for (let i = 0; i < ch.n; i++) {
      const k = this.collect(() => ch.run(i));
      if (k.length === 1) kids.push(k[0]);
      else if (k.length > 1) kids.push({ name: "group", a: "", kids: k });
    }
    this.cur.push({ name, a: parts.join(", "), kids, hasCh: ch.n > 0 });
  }
  // the CSG text; chunks are joined once (parts can be several MB)
  text() {
    const out = [];
    this.write((t) => out.push(t));
    return out.join("");
  }
  // the same in pieces (the assembly of a large wing is longer than the longest string)
  write(put) {
    const w = (n, ind) => {
      if (n.kids.length === 0) { put(`${ind}${n.name}(${n.a});\n`); return; }
      put(`${ind}${n.name}(${n.a}) {\n`);
      for (const k of n.kids) w(k, ind + " ");
      put(`${ind}}\n`);
    };
    for (const n of this.stack[0]) w(n, "");
  }
}
