// =====================================================================
//  OpenSCAD value semantics for the compiled code: operators, truthiness, ranges, str() / echo
//  formatting and the built-in functions (trig in degrees as OpenSCAD computes it).
//  Values: number, boolean, string, undefined (undef), Array (vector), Range, JS function (literal).
// =====================================================================

export class Range {
  constructor(b, s, e) { this.b = b; this.s = s; this.e = e; }
  count() {
    const { b, s, e } = this;
    if (!(typeof b === "number" && typeof s === "number" && typeof e === "number")) return 0;
    if (s === 0 || !isFinite(b) || !isFinite(e)) return 0;
    if ((s > 0 && e < b) || (s < 0 && e > b)) return 0;
    // OpenSCAD: values b + i*s for i = 0 .. floor((e - b)/s) (with a tolerance of a few ulp)
    const n = Math.floor((e - b) / s * (1 + 1e-12) + 1e-12);
    return Math.max(0, n + 1);
  }
  at(i) { return this.b + i * this.s; }
  *[Symbol.iterator]() { const n = this.count(); for (let i = 0; i < n; i++) yield this.b + i * this.s; }
}
// [b : e] (step 1); b > e with a positive step is empty (OpenSCAD 2025+: a warning)
export function range(b, s, e, warn) {
  if (s === undefined) s = 1;
  if (warn && typeof b === "number" && typeof e === "number" && typeof s === "number" && ((s > 0 && b > e) || (s < 0 && b < e)))
    warn(`begin is greater than the end, but step is positive`);
  return new Range(b, s, e);
}

export const isList = Array.isArray;
export function T(v) {   // truthiness
  if (v === undefined || v === false) return false;
  if (v === true) return true;
  if (typeof v === "number") return v !== 0;
  if (typeof v === "string" || Array.isArray(v)) return v.length > 0;
  if (v instanceof Range) return v.count() > 0;
  return true;
}

// ---------------------------------------------------------------- arithmetic
export function ADD(a, b) {
  if (typeof a === "number" && typeof b === "number") return a + b;
  if (Array.isArray(a) && Array.isArray(b)) {
    if (a.length !== b.length) return undefined;
    const r = new Array(a.length);
    for (let i = 0; i < a.length; i++) { const x = ADD(a[i], b[i]); if (x === undefined) return undefined; r[i] = x; }
    return r;
  }
  return undefined;
}
export function SUB(a, b) {
  if (typeof a === "number" && typeof b === "number") return a - b;
  if (Array.isArray(a) && Array.isArray(b)) {
    if (a.length !== b.length) return undefined;
    const r = new Array(a.length);
    for (let i = 0; i < a.length; i++) { const x = SUB(a[i], b[i]); if (x === undefined) return undefined; r[i] = x; }
    return r;
  }
  return undefined;
}
export function NEG(a) {
  if (typeof a === "number") return -a;
  if (Array.isArray(a)) { const r = new Array(a.length); for (let i = 0; i < a.length; i++) { const x = NEG(a[i]); if (x === undefined) return undefined; r[i] = x; } return r; }
  return undefined;
}
function scale(v, k) {   // vector (any depth) * number
  const r = new Array(v.length);
  for (let i = 0; i < v.length; i++) {
    const x = v[i];
    if (typeof x === "number") r[i] = x * k;
    else if (Array.isArray(x)) { const y = scale(x, k); if (y === undefined) return undefined; r[i] = y; }
    else return undefined;
  }
  return r;
}
function dot(a, b) {
  if (a.length !== b.length) return undefined;
  let s = 0;
  for (let i = 0; i < a.length; i++) {
    const x = a[i], y = b[i];
    if (typeof x !== "number" || typeof y !== "number") return undefined;
    s += x * y;
  }
  return s;
}
export function MUL(a, b) {
  if (typeof a === "number") {
    if (typeof b === "number") return a * b;
    if (Array.isArray(b)) return scale(b, a);
    return undefined;
  }
  if (Array.isArray(a)) {
    if (typeof b === "number") return scale(a, b);
    if (!Array.isArray(b)) return undefined;
    if (a.length === 0 || b.length === 0) return undefined;
    const a0 = a[0], b0 = b[0];
    if (typeof a0 === "number" && typeof b0 === "number") return dot(a, b);
    if (Array.isArray(a0) && typeof b0 === "number") {          // matrix * vector
      const r = new Array(a.length);
      for (let i = 0; i < a.length; i++) { if (!Array.isArray(a[i])) return undefined; const d = dot(a[i], b); if (d === undefined) return undefined; r[i] = d; }
      return r;
    }
    if (typeof a0 === "number" && Array.isArray(b0)) {          // vector * matrix
      if (a.length !== b.length) return undefined;
      const m = b0.length, r = new Array(m).fill(0);
      for (let i = 0; i < b.length; i++) {
        const row = b[i];
        if (!Array.isArray(row) || row.length !== m) return undefined;
        for (let j = 0; j < m; j++) { const y = row[j]; if (typeof y !== "number") return undefined; r[j] += a[i] * y; }
      }
      return r;
    }
    // matrix * matrix
    if (!Array.isArray(a0) || !Array.isArray(b0)) return undefined;
    const m = b0.length;
    const r = new Array(a.length);
    for (let i = 0; i < a.length; i++) {
      const row = a[i];
      if (!Array.isArray(row) || row.length !== b.length) return undefined;
      const out = new Array(m).fill(0);
      for (let k = 0; k < b.length; k++) {
        const bk = b[k], x = row[k];
        if (typeof x !== "number" || !Array.isArray(bk) || bk.length !== m) return undefined;
        for (let j = 0; j < m; j++) out[j] += x * bk[j];
      }
      r[i] = out;
    }
    return r;
  }
  return undefined;
}
export function DIV(a, b) {
  if (typeof a === "number" && typeof b === "number") return a / b;
  if (Array.isArray(a) && typeof b === "number") {
    const r = new Array(a.length);
    for (let i = 0; i < a.length; i++) { const x = DIV(a[i], b); if (x === undefined) return undefined; r[i] = x; }
    return r;
  }
  if (typeof a === "number" && Array.isArray(b)) {
    const r = new Array(b.length);
    for (let i = 0; i < b.length; i++) { const x = DIV(a, b[i]); if (x === undefined) return undefined; r[i] = x; }
    return r;
  }
  return undefined;
}
export function MOD(a, b) { return typeof a === "number" && typeof b === "number" ? a % b : undefined; }
export function POW(a, b) { return typeof a === "number" && typeof b === "number" ? Math.pow(a, b) : undefined; }

export function EQ(a, b) {
  if (a === b) return typeof a !== "number" || a === a;
  if (typeof a === "number" || typeof b === "number") return false;
  if (Array.isArray(a) && Array.isArray(b)) {
    if (a.length !== b.length) return false;
    for (let i = 0; i < a.length; i++) if (!EQ(a[i], b[i])) return false;
    return true;
  }
  if (a instanceof Range && b instanceof Range) return a.b === b.b && a.s === b.s && a.e === b.e;
  return false;
}
function cmpOK(a, b) { return (typeof a === "number" && typeof b === "number") || (typeof a === "string" && typeof b === "string"); }
export function LT(a, b) { return cmpOK(a, b) ? a < b : (typeof a === "boolean" || typeof b === "boolean") && !Array.isArray(a) && !Array.isArray(b) && a !== undefined && b !== undefined ? +a < +b : undefined; }
export function LE(a, b) { return cmpOK(a, b) ? a <= b : (typeof a === "boolean" || typeof b === "boolean") && !Array.isArray(a) && !Array.isArray(b) && a !== undefined && b !== undefined ? +a <= +b : undefined; }
export function GT(a, b) { return LT(b, a); }
export function GE(a, b) { return LE(b, a); }

export function INDEX(v, i) {
  if (typeof i !== "number") return undefined;
  if (Array.isArray(v) || typeof v === "string") {
    if (!(i >= 0)) return undefined;
    const k = Math.floor(i);
    return k < v.length ? v[k] : undefined;
  }
  if (v instanceof Range) {
    if (!(i >= 0)) return undefined;
    const k = Math.floor(i);
    return k < v.count() ? v.at(k) : undefined;   // (OpenSCAD: begin / step / end; not used by the library)
  }
  return undefined;
}
export function MEMBER(v, m) {
  const k = m === "x" ? 0 : m === "y" ? 1 : m === "z" ? 2 : -1;
  if (k >= 0) return Array.isArray(v) ? v[k] : undefined;
  if (v instanceof Range) return m === "begin" ? v.b : m === "step" ? v.s : m === "end" ? v.e : undefined;
  return undefined;
}

// iteration: for (x = v)
export function ITER(v) {
  if (Array.isArray(v)) return v;
  if (v instanceof Range) return v;
  if (typeof v === "string") return Array.from(v);
  if (v === undefined) return [];
  return [v];
}

// ---------------------------------------------------------------- formatting
// numbers as OpenSCAD prints them (double-conversion, 6 significant digits, trailing zeros dropped;
// exponential below 1e-5 and from 1e6 on, the exponent without padding: 1e-6, 1.5e+100; -0 prints 0)
export function fmtNum(x) {
  if (x !== x) return "nan";
  if (x === Infinity) return "inf";
  if (x === -Infinity) return "-inf";
  if (x === 0) return "0";
  const ex = x.toExponential(5);                  // d.ddddde±x, rounded to 6 digits
  const m = ex.indexOf("e");
  const e = parseInt(ex.slice(m + 1), 10);
  if (e < -5 || e >= 6) {
    let mant = ex.slice(0, m);
    if (mant.includes(".")) mant = mant.replace(/0+$/, "").replace(/\.$/, "");
    return `${mant}e${e < 0 ? "-" : "+"}${Math.abs(e)}`;
  }
  let s = x.toFixed(Math.max(0, 5 - e));
  if (s.includes(".")) s = s.replace(/0+$/, "").replace(/\.$/, "");
  return s === "-0" ? "0" : s;
}
export function repr(v, inList = false) {   // str() of a value; strings inside lists are quoted
  if (v === undefined) return "undef";
  if (typeof v === "number") return fmtNum(v);
  if (typeof v === "boolean") return v ? "true" : "false";
  if (typeof v === "string") return inList ? JSON.stringify(v) : v;
  if (Array.isArray(v)) return "[" + v.map((x) => repr(x, true)).join(", ") + "]";
  if (v instanceof Range) return `[${fmtNum(v.b)} : ${fmtNum(v.s)} : ${fmtNum(v.e)}]`;
  if (typeof v === "function") return "function";
  return String(v);
}
export function STR(...a) { let s = ""; for (const x of a) s += repr(x, false); return s; }

// ---------------------------------------------------------------- degree trigonometry (OpenSCAD degree_trig.cc)
const SQRT1_2 = Math.SQRT1_2, SQRT3_4 = Math.sqrt(3) / 2;
const DEG2RAD = Math.PI / 180, RAD2DEG = 180 / Math.PI;
const D2R = (x) => x * DEG2RAD, R2D = (x) => x * RAD2DEG;
export function sind(x) {
  if (typeof x !== "number") return undefined;
  if (!isFinite(x)) return NaN;
  x = x % 360; if (x < 0) x += 360;
  let opp = x >= 180; if (opp) x -= 180;
  if (x > 90) x = 180 - x;
  x = x < 45 ? (x === 30 ? 0.5 : Math.sin(D2R(x))) : x === 45 ? SQRT1_2 : x === 60 ? SQRT3_4 : Math.cos(D2R(90 - x));
  return opp ? -x : x;
}
export function cosd(x) {
  if (typeof x !== "number") return undefined;
  if (!isFinite(x)) return NaN;
  x = x % 360; if (x < 0) x += 360;
  let opp = x >= 180; if (opp) x -= 180;
  if (x > 90) { x = 180 - x; opp = !opp; }
  x = x > 45 ? (x === 60 ? 0.5 : Math.sin(D2R(90 - x))) : x === 45 ? SQRT1_2 : x === 30 ? SQRT3_4 : Math.cos(D2R(x));
  return opp ? -x : x;
}
export function tand(x) {
  if (typeof x !== "number") return undefined;
  if (!isFinite(x)) return NaN;
  x = x % 180; if (x < 0) x += 180;
  let neg = false;
  if (x > 90) { x = 180 - x; neg = true; }
  x = x === 0 ? 0 : x === 45 ? 1 : x === 90 ? Infinity : Math.tan(D2R(x));
  return neg ? -x : x;
}

// ---------------------------------------------------------------- built-in functions
const num = (x) => typeof x === "number";
function minmax(args, isMin) {
  if (args.length === 1 && Array.isArray(args[0])) args = args[0];
  const n = args.length;
  if (n === 0) return undefined;
  let r = args[0];
  if (typeof r !== "number") return undefined;
  for (let i = 1; i < n; i++) {
    const x = args[i];
    if (typeof x !== "number") return undefined;
    if (isMin ? x < r : x > r) r = x;
  }
  return r;
}
// lookup(x, table): linear interpolation, clamped. Tables with strictly increasing numeric keys (all the
// library's) use a cached binary search; anything else the general scan (same result).
const LK = new WeakMap();
function lookupKeys(t) {
  let k = LK.get(t);
  if (k !== undefined) return k;
  k = null;
  if (t.length > 0) {
    const keys = new Float64Array(t.length), vals = new Float64Array(t.length);
    let ok = true;
    for (let i = 0; i < t.length; i++) {
      const e = t[i];
      if (!Array.isArray(e) || e.length < 2 || typeof e[0] !== "number" || typeof e[1] !== "number" || (i > 0 && !(e[0] > keys[i - 1]))) { ok = false; break; }
      keys[i] = e[0]; vals[i] = e[1];
    }
    if (ok) k = { keys, vals };
  }
  LK.set(t, k);
  return k;
}
function lookup(x, t) {
  if (!num(x) || !Array.isArray(t)) return undefined;
  const fast = lookupKeys(t);
  if (fast) {
    const { keys, vals } = fast, n = keys.length;
    if (x <= keys[0]) return vals[0];
    if (x >= keys[n - 1]) return vals[n - 1];
    let lo = 0, hi = n - 1;
    while (hi - lo > 1) { const m = (lo + hi) >> 1; if (keys[m] <= x) lo = m; else hi = m; }
    if (keys[lo] === x) return vals[lo];
    return vals[lo] + (x - keys[lo]) / (keys[hi] - keys[lo]) * (vals[hi] - vals[lo]);
  }
  let lo, hi;
  for (const e of t) {
    if (!Array.isArray(e) || e.length < 2 || !num(e[0])) continue;
    const k = e[0];
    if (k <= x && (lo === undefined || k >= lo[0])) lo = e;
    if (k >= x && (hi === undefined || k <= hi[0])) hi = e;
  }
  if (lo === undefined) return hi === undefined ? undefined : hi[1];
  if (hi === undefined) return lo[1];
  if (lo[0] === hi[0]) return lo[1];
  return lo[1] + (x - lo[0]) / (hi[0] - lo[0]) * (hi[1] - lo[1]);
}
function search(match, s, numReturns = 1, idx = 0) {
  // the forms the library could use: search(value, list_of_lists, 0|1, column)
  const single = (m) => {
    const out = [];
    const L = Array.isArray(s) ? s : typeof s === "string" ? Array.from(s) : [];
    for (let i = 0; i < L.length; i++) {
      const e = Array.isArray(L[i]) ? L[i][idx] : L[i];
      if (EQ(e, m)) { out.push(i); if (numReturns > 0 && out.length >= numReturns) break; }
    }
    return out;
  };
  if (num(match) || typeof match === "boolean") return single(match);
  if (typeof match === "string") {
    if (Array.isArray(s)) return single(match);
    return Array.from(match).map((c) => { const r = single(c); return numReturns === 1 ? (r.length ? r[0] : []) : r; });
  }
  if (Array.isArray(match)) return match.map((m) => { const r = single(m); return numReturns === 1 ? (r.length ? r[0] : []) : r; });
  return undefined;
}

export const BUILTINS = {
  sin: sind, cos: cosd, tan: tand,
  asin: (x) => (num(x) ? R2D(Math.asin(x)) : undefined),
  acos: (x) => (num(x) ? R2D(Math.acos(x)) : undefined),
  atan: (x) => (num(x) ? R2D(Math.atan(x)) : undefined),
  atan2: (y, x) => (num(y) && num(x) ? R2D(Math.atan2(y, x)) : undefined),
  abs: (x) => (num(x) ? Math.abs(x) : undefined),
  sign: (x) => (num(x) ? (x > 0 ? 1 : x < 0 ? -1 : 0) : undefined),
  floor: (x) => (num(x) ? Math.floor(x) : undefined),
  ceil: (x) => (num(x) ? Math.ceil(x) : undefined),
  round: (x) => (num(x) ? (x < 0 ? -Math.round(-x) : Math.round(x)) : undefined),
  sqrt: (x) => (num(x) ? Math.sqrt(x) : undefined),
  exp: (x) => (num(x) ? Math.exp(x) : undefined),
  ln: (x) => (num(x) ? Math.log(x) : undefined),
  log: (a, b) => (b === undefined ? (num(a) ? Math.log10(a) : undefined) : num(a) && num(b) ? Math.log(b) / Math.log(a) : undefined),
  pow: (a, b) => (num(a) && num(b) ? Math.pow(a, b) : undefined),
  min: (...a) => minmax(a, true),
  max: (...a) => minmax(a, false),
  norm: (v) => {
    if (!Array.isArray(v)) return undefined;
    let s = 0; for (const x of v) { if (!num(x)) return undefined; s += x * x; }
    return Math.sqrt(s);
  },
  cross: (a, b) => {
    if (!Array.isArray(a) || !Array.isArray(b)) return undefined;
    if (a.length === 2 && b.length === 2) return a[0] * b[1] - a[1] * b[0];
    if (a.length !== 3 || b.length !== 3) return undefined;
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  },
  len: (v) => (Array.isArray(v) || typeof v === "string" ? v.length : undefined),
  concat: (...a) => { const r = []; for (const x of a) { if (Array.isArray(x)) for (const y of x) r.push(y); else r.push(x); } return r; },
  lookup,
  str: STR,
  chr: (...a) => a.flat(Infinity).map((c) => String.fromCodePoint(c)).join(""),
  ord: (c) => (typeof c === "string" && c.length >= 1 ? c.codePointAt(0) : undefined),
  search,
  is_undef: (x) => x === undefined,
  is_num: (x) => typeof x === "number" && x === x,
  is_bool: (x) => typeof x === "boolean",
  is_string: (x) => typeof x === "string",
  is_list: (x) => Array.isArray(x),
  is_function: (x) => typeof x === "function",
  version: () => [2025, 7, 18],
  version_num: () => 20250718,
  rands: (lo, hi, n) => Array.from({ length: n }, () => lo + Math.random() * (hi - lo)),
  parent_module: () => undefined,
};
