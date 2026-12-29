// =====================================================================
//  OpenSCAD -> JavaScript compiler
// =====================================================================
//  A design (a .scad file with its includes) compiles to one JS function. Running it evaluates the
//  top-level assignments in OpenSCAD order and executes the top-level module instantiations against
//  a geometry builder (GB): the report echo, the PARTS list and - with a capturing builder - the
//  polyhedra of the preview.
//
//  OpenSCAD rules reproduced here:
//    * include is textual; `use` imports functions and modules only
//    * an assignment repeated in one scope keeps the position of the first and the value of the last
//      (how a design overrides its base design); -D style overrides replace the value the same way
//    * in a block, all assignments run before the module instantiations
//    * name(...) looks up the function namespace from the innermost scope outwards: a scope's own
//      function definitions, then a variable of that scope holding a function literal
//    * special variables ($fn, ...) are dynamically scoped
//  Generated names: locals v<n>_<name>, global functions F_<name>, modules M_<name>, globals G["name"].
// =====================================================================
import { parse } from "./parse.js";
import * as RT from "./runtime.js";

const BUILTIN_MODULES = new Set(("union group render children offset resize difference minkowski intersection intersection_for hull translate rotate scale mirror multmatrix color " +
  "polyhedron cube cylinder sphere polygon square circle text linear_extrude rotate_extrude projection import surface roof fill").split(" "));
export class ScadError extends Error {}

// ---------------------------------------------------------------- file expansion
function dirname(p) { const i = p.lastIndexOf("/"); return i < 0 ? "" : p.slice(0, i); }
function normalize(p) {
  const out = [];
  for (const s of p.split("/")) {
    if (s === "" || s === ".") continue;
    if (s === "..") out.pop(); else out.push(s);
  }
  return out.join("/");
}

export function expand(files, mainPath, parsed = new Map()) {
  const getAst = (path) => {
    if (!parsed.has(path)) {
      const src = files[path];
      if (src === undefined) throw new ScadError(`file not found: ${path}`);
      parsed.set(path, parse(src, path));
    }
    return parsed.get(path);
  };
  const resolve = (from, inc) => {
    const drive = /^[A-Za-z]:[\\/]/.test(inc), rel = drive ? inc.replace(/\\/g, "/") : inc;      // (absolute on Windows)
    const cands = drive || rel.startsWith("/") ? [normalize(rel)] : [normalize(dirname(from) + "/" + rel), normalize(rel), normalize("lib/" + rel)];
    for (const c of cands) if (files[c] !== undefined) return c;
    throw new ScadError(`${from}: include <${rel}> not found`);
  };
  const used = [];
  const usedSeen = new Set();
  const inc = (path, depth) => {
    if (depth > 50) throw new ScadError(`include depth exceeded at ${path}`);
    const out = [];
    for (const st of getAst(path)) {
      if (st.t === "include") out.push(...inc(resolve(path, st.path), depth + 1));
      else if (st.t === "use") {
        const u = resolve(path, st.path);
        if (!usedSeen.has(u)) { usedSeen.add(u); used.push(...inc(u, depth + 1).filter((s) => s.t === "fundef" || s.t === "moddef")); }
      } else out.push(st);
    }
    return out;
  };
  const top = inc(mainPath, 0);
  return { used, top };
}

// ---------------------------------------------------------------- scopes
class Scope {
  constructor(parent, kind) {
    this.parent = parent; this.kind = kind;    // kind: "global" | "fn" | "block"
    this.vars = new Map(); this.funcs = new Map(); this.mods = new Map();
  }
}

export function compileProgram(files, mainPath, overrides = {}, opts = {}) {
  const { used, top } = expand(files, mainPath, opts.parsedCache);
  let uid = 0;
  const jsid = (name) => `v${++uid}_${name.replace(/\$/g, "S_")}`;

  // global definitions: last wins
  const gfun = new Map(), gmod = new Map();
  for (const st of [...used, ...top]) {
    if (st.t === "fundef") gfun.set(st.name, st);
    else if (st.t === "moddef") gmod.set(st.name, st);
  }
  // top-level assignments: first position, last value; overrides replace the value (or append)
  const assigns = [];
  const aIdx = new Map();
  const stmts = [];
  for (const st of top) {
    if (st.t === "assign") {
      if (aIdx.has(st.name)) assigns[aIdx.get(st.name)] = { ...assigns[aIdx.get(st.name)], e: st.e };
      else { aIdx.set(st.name, assigns.length); assigns.push(st); }
    } else if (st.t !== "fundef" && st.t !== "moddef") stmts.push(st);
  }
  for (const [name, val] of Object.entries(overrides)) {
    const e = typeof val === "string" ? parseExpr(val, `-D ${name}`) : { t: "const", v: val };
    if (aIdx.has(name)) assigns[aIdx.get(name)] = { ...assigns[aIdx.get(name)], e };
    else { aIdx.set(name, assigns.length); assigns.push({ t: "assign", name, e, pos: { file: "-D", line: 0 } }); }
  }

  const consts = [];             // literal values from overrides (shared by reference)
  const G = new Scope(null, "global");
  for (const [n] of gfun) G.funcs.set(n, `F_${n}`);
  for (const [n] of gmod) G.mods.set(n, `M_${n}`);
  const sigs = new Map();        // js function name -> params (for argument mapping)
  for (const [n, d] of gfun) sigs.set(`F_${n}`, d.params);
  for (const [n, d] of gmod) sigs.set(`M_${n}`, d.params);

  const P = (pos) => JSON.stringify(pos ? `${pos.file}:${pos.line}` : "?");

  // ------------------------------------------------------------ expressions
  function lookupVar(name, sc) {
    if (name[0] === "$") return name === "$children" ? "$CH.n" : `S[${JSON.stringify(name)}]`;
    for (let s = sc; s; s = s.parent) if (s.vars.has(name)) return s.vars.get(name);
    return `G[${JSON.stringify(name)}]`;
  }
  // a call of name(...) in scope sc
  function callName(name, args, sc, pos) {
    for (let s = sc; s; s = s.parent) {
      if (s.funcs.has(name)) return callSig(s.funcs.get(name), sigs.get(s.funcs.get(name)), args, sc);
      if (s.vars.has(name) && s.kind !== "global") {
        const v = s.vars.get(name);
        const outer = callName0(name, args, s.parent, pos);
        return `(typeof ${v} === "function" ? ${callValue(v, args, sc)} : ${outer})`;
      }
    }
    if (Object.prototype.hasOwnProperty.call(RT.BUILTINS, name)) {
      if (args.some((a) => a.name)) return `B.${name}(${args.map((a) => cg(a.e, sc)).join(", ")})`;
      return `B.${name}(${args.map((a) => cg(a.e, sc)).join(", ")})`;
    }
    return callValue(`G[${JSON.stringify(name)}]`, args, sc, name, pos);
  }
  function callName0(name, args, sc, pos) { return sc ? callName(name, args, sc, pos) : callValue(`G[${JSON.stringify(name)}]`, args, sc, name, pos); }
  function callSig(js, params, args, sc) {
    const slots = new Array(params.length).fill("undefined");
    let k = 0;
    for (const a of args) {
      if (a.name) {
        const i = params.findIndex((p) => p.name === a.name);
        if (i >= 0) slots[i] = cg(a.e, sc);
      } else { if (k < params.length) slots[k] = cg(a.e, sc); k++; }
    }
    return `${js}(${slots.join(", ")})`;
  }
  function callValue(fexpr, args, sc, name, pos) {
    if (args.some((a) => a.name))
      return `CALLN(${fexpr}, [${args.filter((a) => !a.name).map((a) => cg(a.e, sc)).join(", ")}], {${args.filter((a) => a.name).map((a) => `${JSON.stringify(a.name)}: ${cg(a.e, sc)}`).join(", ")}}, ${JSON.stringify(name ?? "")}, ${P(pos)})`;
    return `CALL(${fexpr}, ${JSON.stringify(name ?? "")}, ${P(pos)}${args.map((a) => ", " + cg(a.e, sc)).join("")})`;
  }
  function params(ps, sc) {   // declare params in a new scope: returns [jsNames, defaults code]
    const names = ps.map((p) => { const j = jsid(p.name); sc.vars.set(p.name, j); return j; });
    const defs = ps.map((p, i) => (p.def ? `if (${names[i]} === undefined) ${names[i]} = ${cg(p.def, sc)};` : "")).join(" ");
    return [names, defs];
  }

  function cg(e, sc) {
    switch (e.t) {
      case "num": return Object.is(e.v, -0) ? "-0" : String(e.v);
      case "str": return JSON.stringify(e.v);
      case "lit": return e.v === undefined ? "undefined" : String(e.v);
      case "const": consts.push(e.v); return `K[${consts.length - 1}]`;
      case "id": return lookupVar(e.name, sc);
      case "bin": {
        const a = cg(e.l, sc), b = cg(e.r, sc);
        switch (e.op) {
          case "+": return `ADD(${a}, ${b})`;
          case "-": return `SUB(${a}, ${b})`;
          case "*": return `MUL(${a}, ${b})`;
          case "/": return `DIV(${a}, ${b})`;
          case "%": return `MOD(${a}, ${b})`;
          case "^": return `POW(${a}, ${b})`;
          case "==": return `EQ(${a}, ${b})`;
          case "!=": return `!EQ(${a}, ${b})`;
          case "<": return `LT(${a}, ${b})`;
          case "<=": return `LE(${a}, ${b})`;
          case ">": return `LT(${b}, ${a})`;
          case ">=": return `LE(${b}, ${a})`;
          case "&&": return `(T(${a}) && T(${b}))`;
          case "||": return `(T(${a}) || T(${b}))`;
        }
        throw new ScadError(`operator ${e.op}`);
      }
      case "un": {
        if (e.op === "-" && e.e.t === "num") return `(${-e.e.v})`;
        const a = cg(e.e, sc);
        return e.op === "-" ? `NEG(${a})` : e.op === "!" ? `!T(${a})` : a;
      }
      case "cond": return `(T(${cg(e.c, sc)}) ? ${cg(e.a, sc)} : ${cg(e.b, sc)})`;
      case "index": return `INDEX(${cg(e.e, sc)}, ${cg(e.i, sc)})`;
      case "member": return `MEMBER(${cg(e.e, sc)}, ${JSON.stringify(e.m)})`;
      case "range": return `RANGE(${cg(e.b, sc)}, ${e.s ? cg(e.s, sc) : "undefined"}, ${cg(e.e, sc)})`;
      case "list": {
        if (e.items.every((x) => !isComp(x))) return `[${e.items.map((x) => cg(x, sc)).join(", ")}]`;
        const body = e.items.map((x) => gen(x, sc, "r")).join("\n");
        return `(() => { const r = []; ${body}\n return r; })()`;
      }
      case "let": {
        let s = sc, code = "";
        const opens = [];
        for (const a of e.as) {
          const v = cg(a.e, s);
          s = new Scope(s, "block");
          const j = jsid(a.name); s.vars.set(a.name, j);
          opens.push([j, v]);
        }
        code = cg(e.body, s);
        for (let i = opens.length - 1; i >= 0; i--) code = `((${opens[i][0]}) => ${code})(${opens[i][1]})`;
        return code;
      }
      case "lambda": {
        const s = new Scope(sc, "fn");
        const [names, defs] = params(e.params, s);
        return `LAM(function (${names.join(", ")}) { ${defs} return ${cg(e.body, s)}; }, ${JSON.stringify(e.params.map((p) => p.name))})`;
      }
      case "assert": {
        const c = e.args[0] ? cg(e.args[0].e, sc) : "true";
        const m = e.args[1] ? cg(e.args[1].e, sc) : "undefined";
        return `(ASSERT(${c}, () => ${m}, ${P(e.pos)}), ${e.body ? cg(e.body, sc) : "undefined"})`;
      }
      case "echo": return `(ECHO([${e.args.map((a) => `[${JSON.stringify(a.name)}, ${cg(a.e, sc)}]`).join(", ")}]), ${e.body ? cg(e.body, sc) : "undefined"})`;
      case "callexpr":
        if (e.f.t === "id") return callName(e.f.name, e.args, sc, e.pos);
        return callValue(cg(e.f, sc), e.args, sc, "", e.pos);
    }
    throw new ScadError(`${P(e.pos)}: cannot compile expression ${e.t}`);
  }
  function isComp(x) { return ["cfor_in", "cfor", "cif", "clet", "each"].includes(x.t); }

  // list comprehension element -> statements pushing into r
  function gen(x, sc, r) {
    switch (x.t) {
      case "cfor_in": return forLoops(x.as, sc, (s) => gen(x.body, s, r));
      case "cfor": {
        // for (init; cond; update): the variables of one iteration are constants of that iteration
        let s = new Scope(sc, "block");
        const st = x.init.map((a) => ({ name: a.name, j: jsid(a.name) }));
        const init = x.init.map((a, i) => `let ${st[i].j} = ${cg(a.e, sc)};`).join(" ");
        st.forEach((v) => s.vars.set(v.name, v.j));
        const upd = x.upd.map((a) => [a.name, cg(a.e, s)]);
        const nx = upd.map(([n, c]) => `const n_${st.find((v) => v.name === n).j} = ${c};`).join(" ");
        const asg = upd.map(([n]) => { const j = st.find((v) => v.name === n).j; return `${j} = n_${j};`; }).join(" ");
        return `{ ${init} let guard = 0; while (T(${cg(x.cond, s)})) { if (++guard > 1e7) throw new Error("C-style for: too many iterations"); { ${gen(x.body, s, r)} } ${nx} ${asg} } }`;
      }
      case "cif": return `if (T(${cg(x.c, sc)})) { ${gen(x.a, sc, r)} }${x.b ? ` else { ${gen(x.b, sc, r)} }` : ""}`;
      case "clet": {
        let s = sc, code = "";
        for (const a of x.as) {
          const v = cg(a.e, s);
          s = new Scope(s, "block");
          const j = jsid(a.name); s.vars.set(a.name, j);
          code += `const ${j} = ${v}; `;
        }
        return `{ ${code}${gen(x.body, s, r)} }`;
      }
      case "each":
        if (isComp(x.e)) return gen(x.e, sc, r);
        return `for (const q of ITER(${cg(x.e, sc)})) ${r}.push(q);`;
      default:
        return `${r}.push(${cg(x, sc)});`;
    }
  }
  // nested for loops over assignments; body(scope) gives the innermost code
  function forLoops(as, sc, body) {
    if (as.length === 0) return body(sc);
    const [a, ...rest] = as;
    const s = new Scope(sc, "block");
    const j = jsid(a.name);
    s.vars.set(a.name, j);
    if (a.e.t === "range") {
      const rg = `rg${uid++}`, k = `k${uid++}`, n = `n${uid++}`;
      return `{ const ${rg} = RANGE(${cg(a.e.b, sc)}, ${a.e.s ? cg(a.e.s, sc) : "undefined"}, ${cg(a.e.e, sc)}); ` +
             `for (let ${k} = 0, ${n} = ${rg}.count(); ${k} < ${n}; ${k}++) { const ${j} = ${rg}.b + ${k}*${rg}.s; ${forLoops(rest, s, body)} } }`;
    }
    return `for (const ${j} of ITER(${cg(a.e, sc)})) { ${forLoops(rest, s, body)} }`;
  }

  // ------------------------------------------------------------ statements (module context)
  // a block: assignments first (first position, last value), then function / module definitions
  // (hoisted), then the instantiations in order
  function block(list, sc) {
    const s = new Scope(sc, "block");
    const as = [], idx = new Map(), rest = [], defs = [];
    for (const st of list) {
      if (st.t === "assign") {
        if (idx.has(st.name)) as[idx.get(st.name)] = { ...as[idx.get(st.name)], e: st.e };
        else { idx.set(st.name, as.length); as.push(st); }
      } else if (st.t === "fundef" || st.t === "moddef") defs.push(st);
      else rest.push(st);
    }
    // names first (so local functions can see the block's variables)
    for (const d of defs) (d.t === "fundef" ? s.funcs : s.mods).set(d.name, `${d.t === "fundef" ? "lf" : "lm"}${++uid}_${d.name}`);
    for (const d of defs) sigs.set((d.t === "fundef" ? s.funcs : s.mods).get(d.name), d.params);
    let code = "";
    const specials = [];
    for (const a of as) {
      if (a.name[0] === "$") { specials.push(a.name); continue; }
      s.vars.set(a.name, jsid(a.name));
    }
    // special variables assigned in the block: dynamic, restored at the end
    let pre = "", post = "";
    for (const n of specials) {
      const sv = `sv${uid++}`;
      pre += `const ${sv} = S[${JSON.stringify(n)}]; `;
      post += `S[${JSON.stringify(n)}] = ${sv}; `;
    }
    for (const a of as) {
      if (a.name[0] === "$") code += `S[${JSON.stringify(a.name)}] = ${cg(a.e, s)};\n`;
      else code += `const ${s.vars.get(a.name)} = ${cg(a.e, s)};\n`;
    }
    for (const d of defs) code += d.t === "fundef" ? fundef(d, s, s.funcs.get(d.name)) : moddef(d, s, s.mods.get(d.name));
    for (const st of rest) code += stmt(st, s) + "\n";
    if (!specials.length) return code;
    return `${pre} try {\n${code}\n} finally { ${post} }`;
  }
  function fundef(d, sc, js) {
    const s = new Scope(sc, "fn");
    const [names, defs] = params(d.params, s);
    return `function ${js}(${names.join(", ")}) { ${defs} return ${cg(d.body, s)}; }\n`;
  }
  function moddef(d, sc, js) {
    const s = new Scope(sc, "fn");
    const [names, defs] = params(d.params, s);
    return `function ${js}($CH${names.map((n) => ", " + n).join("")}) { ${defs}\n${block(d.body, s)} }\n`;
  }
  function childrenObj(list, sc) {
    const n = list.filter((st) => st.t !== "assign" && st.t !== "fundef" && st.t !== "moddef").length;
    if (n === 0) return "NOCH";
    // assignments of the child block are evaluated in the caller's scope for every children() call
    const s = new Scope(sc, "block");
    const as = list.filter((st) => st.t === "assign");
    let pre = "";
    for (const a of as) { const j = jsid(a.name); pre += `const ${j} = ${cg(a.e, s)}; `; s.vars.set(a.name, j); }
    const parts = list.filter((st) => st.t !== "assign" && st.t !== "fundef" && st.t !== "moddef");
    const cases = parts.map((st, i) => `if (i === ${i}) { ${stmt(st, s)} }`).join(" else ");
    return `CHILDREN(${n}, (i) => { ${pre}${cases} })`;
  }
  function stmt(st, sc) {
    if (st.mods && st.mods.includes("*")) return "";
    const bg = st.mods && st.mods.includes("%");
    switch (st.t) {
      case "block": return `{ ${block(st.body, sc)} }`;
      case "include": case "use": return "";
      case "fundef": case "moddef": return "";   // handled in block()
      case "if": return `if (T(${cg(st.c, sc)})) { ${block(st.then, sc)} }${st.els ? ` else { ${block(st.els, sc)} }` : ""}`;
      case "for": {
        if (st.kind === "intersection_for") {
          return `GB.ifor(() => { ${forLoops(st.as, sc, (s) => `GB.iter(() => { ${block(st.body, s)} });`)} });`;
        }
        return forLoops(st.as, sc, (s) => block(st.body, s));
      }
      case "letstmt": {
        let s = sc, code = "";
        for (const a of st.as) {
          const v = cg(a.e, s);
          s = new Scope(s, "block");
          const j = jsid(a.name); s.vars.set(a.name, j);
          code += `const ${j} = ${v}; `;
        }
        return `{ ${code}${block(st.body, s)} }`;
      }
      case "call": return call(st, sc, bg);
    }
    throw new ScadError(`${P(st.pos)}: cannot compile statement ${st.t}`);
  }
  function call(st, sc, bg) {
    const name = st.name;
    if (name === "echo") return `ECHO([${st.args.map((a) => `[${JSON.stringify(a.name)}, ${cg(a.e, sc)}]`).join(", ")}]);`;
    if (name === "assert") {
      const c = st.args[0] ? cg(st.args[0].e, sc) : "true";
      const m = st.args[1] ? cg(st.args[1].e, sc) : "undefined";
      return `ASSERT(${c}, () => ${m}, ${P(st.pos)}); ${st.children.length ? stmtList(st.children, sc) : ""}`;
    }
    if (name === "children") {
      const a = st.args[0] ? cg(st.args[0].e, sc) : "undefined";
      return `$CH.run(${a});`;
    }
    // user module: innermost scope first
    for (let s = sc; s; s = s.parent) {
      if (s.mods.has(name)) {
        const js = s.mods.get(name);
        const specials = st.args.filter((a) => a.name && a.name[0] === "$");
        const args = st.args.filter((a) => !(a.name && a.name[0] === "$"));
        const callc = callSig(js, sigs.get(js), args, sc).replace(`${js}(`, `${js}(${childrenObj(st.children, sc)}, `).replace(/, \)$/, ")");
        const c = `GB.user(${JSON.stringify(name)}, ${bg}, () => ${callc});`;
        if (!specials.length) return c;
        return withSpecials(specials, sc, c);
      }
    }
    if (!BUILTIN_MODULES.has(name)) return `UNKNOWN_MODULE(${JSON.stringify(name)}, ${P(st.pos)});`;
    // built-in module (geometry): lazy arguments, the builder decides what to evaluate
    const pos = st.args.filter((a) => !a.name).map((a) => cg(a.e, sc));
    const named = st.args.filter((a) => a.name).map((a) => `${JSON.stringify(a.name)}: ${cg(a.e, sc)}`);
    return `GB.op(${JSON.stringify(name)}, () => ({p: [${pos.join(", ")}], n: {${named.join(", ")}}}), ${childrenObj(st.children, sc)}, ${bg}, ${P(st.pos)});`;
  }
  function stmtList(list, sc) { return `{ ${block(list, sc)} }`; }
  function withSpecials(specials, sc, code) {
    let pre = "", post = "";
    for (const a of specials) {
      const sv = `sv${uid++}`;
      pre += `const ${sv} = S[${JSON.stringify(a.name)}]; S[${JSON.stringify(a.name)}] = ${cg(a.e, sc)}; `;
      post += `S[${JSON.stringify(a.name)}] = ${sv}; `;
    }
    return `{ ${pre} try { ${code} } finally { ${post} } }`;
  }

  // ------------------------------------------------------------ program
  let src = "";
  for (const [n, d] of gfun) src += fundef(d, G, `F_${n}`);
  for (const [n, d] of gmod) src += moddef(d, G, `M_${n}`);
  let run = "";
  for (const a of assigns) {
    const tgt = a.name[0] === "$" ? `S[${JSON.stringify(a.name)}]` : `G[${JSON.stringify(a.name)}]`;
    run += `CUR.pos = ${P(a.pos)}; ${tgt} = ${cg(a.e, G)};\n`;
  }
  const $CH = "NOCH";
  for (const st of stmts) run += stmt(st, G) + "\n";
  const fnames = [...gfun.keys()];
  const full = `"use strict";\nlet GB;\n${src}\nreturn { run: function (gb) { GB = gb; const $CH = NOCH; ${run} },\n` +
    `  F: {${fnames.map((n) => `${JSON.stringify(n)}: F_${n}`).join(", ")}},\n` +
    `  M: {${[...gmod.keys()].map((n) => `${JSON.stringify(n)}: M_${n}`).join(", ")}} };`;
  return { source: full, consts, functions: fnames, modules: [...gmod.keys()], assigns: assigns.map((a) => a.name), $CH };
}

function parseExpr(text, file) {
  const ast = parse(`__x = ${text};`, file);
  return ast[0].e;
}
