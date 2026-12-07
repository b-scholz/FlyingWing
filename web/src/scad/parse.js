// =====================================================================
//  OpenSCAD lexer and parser -> AST (plain objects)
// =====================================================================
//  Covers the language the FlyingWing library uses: assignments, function / module definitions,
//  include / use, module instantiation with child blocks and modifiers, if / else, for, let,
//  echo / assert (statement and expression), list comprehensions (for, C-style for, if / else, let,
//  each), ranges, function literals, the ternary and the usual operators incl. ^.
//
//  AST nodes are {t: <type>, ...}; every node carries `pos` (file, line) for error messages.
// =====================================================================

const PUNCT = ["<=", ">=", "==", "!=", "&&", "||", "+", "-", "*", "/", "%", "^", "<", ">", "!", "?", ":", "=",
               "(", ")", "[", "]", "{", "}", ",", ";", ".", "#"];

export class ScadSyntaxError extends Error {}

export function tokenize(src, file) {
  const toks = [];
  let i = 0, line = 1;
  const n = src.length;
  const err = (m) => { throw new ScadSyntaxError(`${file}:${line}: ${m}`); };
  while (i < n) {
    const c = src[i];
    if (c === "\n") { line++; i++; continue; }
    if (c === " " || c === "\t" || c === "\r") { i++; continue; }
    if (c === "/" && src[i + 1] === "/") { while (i < n && src[i] !== "\n") i++; continue; }
    if (c === "/" && src[i + 1] === "*") {
      i += 2;
      while (i < n && !(src[i] === "*" && src[i + 1] === "/")) { if (src[i] === "\n") line++; i++; }
      i += 2; continue;
    }
    const start = i;
    if (/[0-9]/.test(c) || (c === "." && /[0-9]/.test(src[i + 1]))) {
      while (i < n && /[0-9]/.test(src[i])) i++;
      if (src[i] === "." && /[0-9eE]/.test(src[i + 1] ?? "") || (src[i] === "." && !/[a-zA-Z_]/.test(src[i + 1] ?? ""))) {
        i++; while (i < n && /[0-9]/.test(src[i])) i++;
      }
      if ((src[i] === "e" || src[i] === "E") && /[0-9+-]/.test(src[i + 1])) {
        i++; if (src[i] === "+" || src[i] === "-") i++;
        while (i < n && /[0-9]/.test(src[i])) i++;
      }
      toks.push({ k: "num", v: parseFloat(src.slice(start, i)), line, s: start, e: i });
      continue;
    }
    if (/[A-Za-z_$]/.test(c)) {
      while (i < n && /[A-Za-z0-9_$]/.test(src[i])) i++;
      const w = src.slice(start, i);
      if (w === "include" || w === "use") {
        // include <path>
        let j = i; while (src[j] === " " || src[j] === "\t") j++;
        if (src[j] === "<") {
          const e = src.indexOf(">", j);
          toks.push({ k: w, v: src.slice(j + 1, e).trim(), line, s: start, e: e + 1 });
          i = e + 1; continue;
        }
      }
      toks.push({ k: "id", v: w, line, s: start, e: i });
      continue;
    }
    if (c === '"') {
      i++; let s = "";
      while (i < n && src[i] !== '"') {
        if (src[i] === "\\") {
          const e = src[i + 1]; i += 2;
          if (e === "n") s += "\n"; else if (e === "t") s += "\t"; else if (e === "r") s += "\r";
          else if (e === "x") { s += String.fromCharCode(parseInt(src.slice(i, i + 2), 16)); i += 2; }
          else if (e === "u") { s += String.fromCodePoint(parseInt(src.slice(i, i + 4), 16)); i += 4; }
          else if (e === "U") { s += String.fromCodePoint(parseInt(src.slice(i, i + 6), 16)); i += 6; }
          else s += e;
        } else { if (src[i] === "\n") line++; s += src[i++]; }
      }
      i++;
      toks.push({ k: "str", v: s, line, s: start, e: i });
      continue;
    }
    const p = PUNCT.find((q) => src.startsWith(q, i));
    if (!p) err(`unexpected character '${c}'`);
    toks.push({ k: p, line, s: i, e: i + p.length });
    i += p.length;
  }
  toks.push({ k: "eof", line, s: n, e: n });
  return toks;
}

export function parse(src, file) {
  const toks = tokenize(src, file);
  let p = 0;
  const peek = (o = 0) => toks[p + o];
  const at = (k, v) => toks[p].k === k && (v === undefined || toks[p].v === v);
  const pos = () => ({ file, line: toks[p].line });
  const err = (m) => { throw new ScadSyntaxError(`${file}:${toks[p].line}: ${m} (at '${toks[p].v ?? toks[p].k}')`); };
  const eat = (k, v) => { if (!at(k, v)) err(`expected '${v ?? k}'`); return toks[p++]; };
  const opt = (k, v) => (at(k, v) ? toks[p++] : null);
  const isKw = (w) => at("id", w);

  // ---------------------------------------------------------------- statements
  function statements(end) {
    const out = [];
    while (!at(end)) out.push(...statement());
    return out;
  }
  function block() {   // a statement or a { block }; returns a list of statements
    if (opt("{")) { const s = statements("}"); eat("}"); return s; }
    return statement();
  }
  function statement() {
    const ps = pos();
    if (opt(";")) return [];
    if (at("{")) { p++; const s = statements("}"); eat("}"); return [{ t: "block", body: s, pos: ps }]; }
    if (at("include")) return [{ t: "include", path: toks[p++].v, pos: ps }];
    if (at("use")) return [{ t: "use", path: toks[p++].v, pos: ps }];
    if (isKw("module")) {
      p++; const name = eat("id").v; eat("("); const params = paramList(); eat(")");
      return [{ t: "moddef", name, params, body: block(), pos: ps }];
    }
    if (isKw("function")) {
      p++; const name = eat("id").v; eat("("); const params = paramList(); eat(")"); eat("=");
      const body = expr(); eat(";");
      return [{ t: "fundef", name, params, body, pos: ps }];
    }
    if (at("id") && peek(1).k === "=" ) {
      const name = toks[p++].v; p++; const e = expr(); eat(";");
      return [{ t: "assign", name, e, pos: ps }];
    }
    return [instantiation()];
  }
  function instantiation() {
    const ps = pos();
    const mods = [];
    while (at("!") || at("#") || at("%") || at("*")) mods.push(toks[p++].k);
    if (isKw("if")) {
      p++; eat("("); const c = expr(); eat(")");
      const then = block();
      let els = null;
      if (isKw("else")) { p++; els = block(); }
      return { t: "if", c, then, els, mods, pos: ps };
    }
    if (isKw("for") || isKw("intersection_for")) {
      const kind = toks[p++].v; eat("(");
      if (findCStyle()) err("C-style for is only supported in list comprehensions");
      const as = argList(")"); eat(")");
      return { t: "for", kind, as, body: block(), mods, pos: ps };
    }
    if (isKw("let")) {
      p++; eat("("); const as = argList(")"); eat(")");
      return { t: "letstmt", as, body: block(), mods, pos: ps };
    }
    const name = eat("id").v;
    eat("("); const args = argList(")"); eat(")");
    let children = [];
    if (opt(";")) children = [];
    else if (opt("{")) { children = statements("}"); eat("}"); }
    else children = [instantiation()];
    return { t: "call", name, args, children, mods, pos: ps };
  }
  function findCStyle() {   // for (a = 0; ...; ...)
    let d = 0;
    for (let q = p; q < toks.length; q++) {
      const k = toks[q].k;
      if (k === "(" || k === "[" || k === "{") d++;
      else if (k === ")" || k === "]" || k === "}") { if (d === 0) return false; d--; }
      else if (k === ";" && d === 0) return true;
    }
    return false;
  }
  function paramList() {
    const ps = [];
    while (!at(")")) {
      const name = eat("id").v;
      const def = opt("=") ? expr() : null;
      ps.push({ name, def });
      if (!opt(",")) break;
    }
    return ps;
  }
  // arguments / assignments: [{name|null, e}]
  function argList(end) {
    const as = [];
    while (!at(end)) {
      if (at("id") && peek(1).k === "=" ) { const name = toks[p++].v; p++; as.push({ name, e: expr() }); }
      else as.push({ name: null, e: expr() });
      if (!opt(",")) break;
    }
    return as;
  }

  // ---------------------------------------------------------------- expressions
  function expr() {
    const ps = pos();
    if (isKw("function") && peek(1).k === "(") {
      p++; eat("("); const params = paramList(); eat(")");
      return { t: "lambda", params, body: expr(), pos: ps };
    }
    if (isKw("let") && peek(1).k === "(") {
      p++; eat("("); const as = argList(")"); eat(")");
      return { t: "let", as, body: expr(), pos: ps };
    }
    if ((isKw("assert") || isKw("echo")) && peek(1).k === "(") {
      const kind = toks[p++].v; eat("("); const args = argList(")"); eat(")");
      const body = startsExpr() ? expr() : null;
      return { t: kind, args, body, pos: ps };
    }
    const c = orExpr();
    if (opt("?")) {
      const a = expr(); eat(":"); const b = expr();
      return { t: "cond", c, a, b, pos: ps };
    }
    return c;
  }
  function startsExpr() {
    const k = toks[p].k;
    return !(k === ")" || k === "]" || k === "}" || k === "," || k === ";" || k === ":" || k === "eof");
  }
  function binary(next, ops) {
    return function () {
      let l = next();
      while (ops.includes(toks[p].k)) {
        const ps = pos(); const op = toks[p++].k;
        l = { t: "bin", op, l, r: next(), pos: ps };
      }
      return l;
    };
  }
  const mulExpr = binary(unary, ["*", "/", "%"]);
  const addExpr = binary(mulExpr, ["+", "-"]);
  const relExpr = binary(addExpr, ["<", "<=", ">", ">="]);
  const eqExpr = binary(relExpr, ["==", "!="]);
  const andExpr = binary(eqExpr, ["&&"]);
  const orExpr = binary(andExpr, ["||"]);
  function unary() {
    const ps = pos();
    if (at("-") || at("!") || at("+")) { const op = toks[p++].k; return { t: "un", op, e: unary(), pos: ps }; }
    return power();
  }
  function power() {
    const ps = pos();
    const b = postfix();
    if (opt("^")) return { t: "bin", op: "^", l: b, r: unary(), pos: ps };
    return b;
  }
  function postfix() {
    let e = primary();
    for (;;) {
      const ps = pos();
      if (opt("(")) { const args = argList(")"); eat(")"); e = { t: "callexpr", f: e, args, pos: ps }; }
      else if (opt("[")) { const i = expr(); eat("]"); e = { t: "index", e, i, pos: ps }; }
      else if (at(".") && peek(1).k === "id") { p++; e = { t: "member", e, m: toks[p++].v, pos: ps }; }
      else return e;
    }
  }
  function primary() {
    const ps = pos();
    const tk = toks[p];
    if (tk.k === "num") { p++; return { t: "num", v: tk.v, pos: ps }; }
    if (tk.k === "str") { p++; return { t: "str", v: tk.v, pos: ps }; }
    if (tk.k === "id") {
      p++;
      if (tk.v === "true") return { t: "lit", v: true, pos: ps };
      if (tk.v === "false") return { t: "lit", v: false, pos: ps };
      if (tk.v === "undef") return { t: "lit", v: undefined, pos: ps };
      return { t: "id", name: tk.v, pos: ps };
    }
    if (opt("(")) { const e = expr(); eat(")"); return e; }
    if (opt("[")) return listOrRange(ps);
    err("expression expected");
  }
  function listOrRange(ps) {
    if (opt("]")) return { t: "list", items: [], pos: ps };
    // range [a : b] / [a : s : b]
    if (!isCompStart()) {
      const save = p;
      const a = expr();
      if (opt(":")) {
        const b = expr();
        if (opt(":")) { const c = expr(); eat("]"); return { t: "range", b: a, s: b, e: c, pos: ps }; }
        eat("]"); return { t: "range", b: a, s: null, e: b, pos: ps };
      }
      p = save;
    }
    const items = [];
    while (!at("]")) {
      items.push(listElem());
      if (!opt(",")) break;
    }
    eat("]");
    return { t: "list", items, pos: ps };
  }
  function isCompStart() {
    return (isKw("for") || isKw("if") || isKw("each") || isKw("let")) && peek(1).k === "(" || isKw("each");
  }
  function listElem() {
    const ps = pos();
    if (isKw("for") && peek(1).k === "(") {
      p++; eat("(");
      if (findCStyle()) {
        const init = argList(";"); eat(";"); const cond = expr(); eat(";"); const upd = argList(")"); eat(")");
        return { t: "cfor", init, cond, upd, body: listElem(), pos: ps };
      }
      const as = argList(")"); eat(")");
      return { t: "cfor_in", as, body: listElem(), pos: ps };
    }
    if (isKw("if") && peek(1).k === "(") {
      p++; eat("("); const c = expr(); eat(")");
      const a = listElem();
      let b = null;
      if (isKw("else")) { p++; b = listElem(); }
      return { t: "cif", c, a, b, pos: ps };
    }
    if (isKw("let") && peek(1).k === "(") {
      // let in a comprehension: only if followed by a comprehension element, else a let expression
      const save = p;
      p++; eat("("); const as = argList(")"); eat(")");
      if (isCompStart() || at("(") && compParen()) return { t: "clet", as, body: listElem(), pos: ps };
      p = save;
      return expr();
    }
    if (isKw("each")) { p++; return { t: "each", e: listElemOrExpr(), pos: ps }; }
    if (at("(") && compParen()) { p++; const e = listElem(); eat(")"); return e; }
    return expr();
  }
  function listElemOrExpr() { return isCompStart() ? listElem() : expr(); }
  function compParen() {   // ( for ... ) etc.
    const k = toks[p + 1];
    return k.k === "id" && ["for", "if", "each", "let"].includes(k.v) && (toks[p + 2].k === "(" || k.v === "each") &&
           !(k.v === "let");
  }

  const prog = statements("eof");
  return prog;
}
