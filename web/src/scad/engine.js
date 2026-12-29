// =====================================================================
//  Engine: compile a design and run it
// =====================================================================
//  const prog = loadDesign(files, "designs/wing1000_fin_motor.scad", {span: "1000"});
//  const out = prog.run({part: '"report"'}) -> {echo: [lines], warnings, G (globals), F (functions)}
//  `files` maps repository paths ("lib/util.scad", ...) to their text.
// =====================================================================
import { compileProgram, ScadError } from "./compile.js";
import * as RT from "./runtime.js";

export { ScadError };

// the do-nothing geometry builder: runs every child (echo / assert inside them), draws nothing
export class NullBuilder {
  user(name, bg, fn) { fn(); }
  op(name, args, ch, bg, pos) { if (ch.n) ch.run(); }
  ifor(fn) { fn(); }      // intersection_for: the loop ...
  iter(fn) { fn(); }      // ... and one iteration
}

const NOCH = { n: 0, run() {} };
function CHILDREN(n, fn) {
  return {
    n,
    run(sel) {
      if (sel === undefined) { for (let i = 0; i < n; i++) fn(i); return; }
      for (const i of typeof sel === "number" ? [sel] : RT.ITER(sel)) if (i >= 0 && i < n) fn(Math.floor(i));
    },
  };
}
function echoArg([name, v]) {
  const s = typeof v === "string" ? `"${v}"` : RT.repr(v, true);
  return name ? `${name} = ${s}` : s;
}

export function loadDesign(files, mainPath, overrides = {}, opts = {}) {
  const c = compileProgram(files, mainPath, overrides, opts);
  const factory = new Function("B", "RT", "G", "S", "K", "H", `
    const {ADD, SUB, MUL, DIV, MOD, POW, NEG, EQ, LT, LE, T, INDEX, MEMBER, ITER} = RT;
    const {RANGE, CALL, CALLN, LAM, ASSERT, ECHO, CHILDREN, NOCH, CUR, UNKNOWN_MODULE} = H;
    ${c.source}`);
  return {
    compiled: c,
    run(defs = {}, gb = new NullBuilder(), runOpts = {}) {
      const echo = [], warnings = [];
      const warn = (m) => { if (warnings.length < 200) warnings.push(m); };
      const G = Object.create(null), S = Object.create(null);
      G.PI = Math.PI;   // the built-in constant (a design may reassign it)
      S.$fn = 0; S.$fa = 12; S.$fs = 2; S.$t = 0; S.$preview = false;
      Object.assign(S, runOpts.specials || {});
      const CUR = { pos: "" };
      const H = {
        RANGE: (b, s, e) => RT.range(b, s, e, warn),
        CALL(f, name, pos, ...a) {
          if (typeof f === "function") return f(...a);
          warn(`${pos}: Ignoring unknown function '${name}'`);
          return undefined;
        },
        CALLN(f, pos, named, name, where) {
          if (typeof f !== "function") { warn(`${where}: Ignoring unknown function '${name}'`); return undefined; }
          const ps = f.params || [];
          const a = pos.slice();
          for (const [k, v] of Object.entries(named)) { const i = ps.indexOf(k); if (i >= 0) a[i] = v; }
          return f(...a);
        },
        LAM(fn, ps) { fn.params = ps; return fn; },
        ASSERT(c, msg, pos) {
          if (!RT.T(c)) { const m = msg(); throw new ScadError(`Assertion failed at ${pos}${m !== undefined ? ": " + RT.repr(m) : ""}`); }
        },
        ECHO(args) { const l = "ECHO: " + args.map(echoArg).join(", "); echo.push(l); if (runOpts.onEcho) runOpts.onEcho(l); },
        CHILDREN, NOCH, CUR,
        UNKNOWN_MODULE(name, pos) { warn(`${pos}: Ignoring unknown module '${name}'`); },
      };
      const prog = factory(RT.BUILTINS, RT, G, S, c.consts, H);
      gb.S = S;
      // -D style definitions for this run (part, side, ...) are plain globals set before the run;
      // they only take effect if the design does not assign them itself - use overrides for that
      try {
        prog.run(gb);
      } catch (e) {
        if (e instanceof RangeError) throw new ScadError(`${CUR.pos}: recursion too deep (${e.message})`);
        throw e;
      }
      return { echo, warnings, G, F: prog.F, M: prog.M, S };
    },
  };
}
