// =====================================================================
//  Shared by bambu_check.mjs and prusa_check.mjs: the designs, boxes in place of the parts, reading a ZIP, the check of a plate layout
// =====================================================================
import fs from "fs";
import path from "path";
import zlib from "zlib";
import { fileURLToPath } from "url";
import { partKind, BRIM } from "../src/plates.js";

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "../..");
export const TABLE = JSON.parse(fs.readFileSync(path.join(ROOT, "tools/data/print_parts.json"), "utf8"));
let bad = 0;
export const check = (ok, what) => { if (!ok) { bad++; console.log("FAILED: " + what); } };
export const failed = () => bad;
export const files = {};
for (const d of ["lib", "designs", "airfoils"]) for (const f of fs.readdirSync(path.join(ROOT, d))) if (f.endsWith(".scad") && !f.startsWith("_")) files[`${d}/${f}`] = fs.readFileSync(path.join(ROOT, d, f), "utf8");

export function box(w, d, h, x0 = 0) {
  const v = [0, 1, 2, 3, 4, 5, 6, 7].map((i) => [x0 + (i & 1 ? w : 0), i & 2 ? d : 0, i & 4 ? h : 0]);
  const T = [[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]];
  const b = new ArrayBuffer(84 + 50 * T.length), q = new DataView(b); q.setUint32(80, T.length, true);
  T.forEach((t, i) => t.forEach((p, k) => v[p].forEach((c, a) => q.setFloat32(84 + 50 * i + 12 + 12 * k + 4 * a, c, true))));
  return b;
}
export function unzip(b) {                                       // by the central directory
  const q = new DataView(b.buffer, b.byteOffset, b.byteLength), out = {}; let o = b.length - 22; const n = q.getUint16(o + 10, true); o = q.getUint32(o + 16, true);
  for (let i = 0; i < n; i++) {
    const m = q.getUint16(o + 10, true), len = q.getUint32(o + 20, true), nl = q.getUint16(o + 28, true), at = q.getUint32(o + 42, true), name = Buffer.from(b.subarray(o + 46, o + 46 + nl)).toString();
    const s = at + 30 + q.getUint16(at + 26, true) + q.getUint16(at + 28, true), raw = b.subarray(s, s + len), data = m ? zlib.inflateRawSync(raw) : Buffer.from(raw);
    check(zlib.crc32 === undefined || zlib.crc32(data) === q.getUint32(o + 16, true), `checksum of ${name}`);
    out[name] = data.toString(); o += 46 + nl + q.getUint16(o + 30, true) + q.getUint16(o + 32, true);
  }
  return out;
}

export const partsOf = (G) => G.ALL_PARTS.flatMap(([p, sided]) => (sided ? [p + "_left", p + "_right"] : [p]));
export const sizes = (name) => (TABLE[partKind(name)]?.mode === "vase" ? /^root|^wing/.test(name) ? [262, 26, 236] : [120, 30, 200] : [60, 35, 12]);
// every part on a plate, LW-PLA ones alone, all inside the bed [w, d] and apart
export function checkPlates(where, r, names, [W, D]) {
  const all = r.plates.flatMap((p) => p.items.map((i) => i.part.name));
  for (const n of names) check(all.filter((q) => q === n).length === (TABLE[partKind(n)].copies || 1), `${where}: ${n} is on ${all.filter((q) => q === n).length} plates`);
  for (const p of r.plates) {
    const vase = p.items.some((i) => TABLE[partKind(i.part.name)].mode === "vase");
    check(p.vase === vase && (!vase || p.items.length === 1), `${where}: plate ${p.name}`);
    const B = p.items.map((i) => { const [w, d] = sizes(i.part.name), c = Math.cos(i.deg * Math.PI / 180), s = Math.sin(i.deg * Math.PI / 180), xs = i.part.name.endsWith("_right") ? [20, 20 - w] : [-20, w - 20];
      const q = xs.flatMap((x) => [0, d].map((y) => [c * x - s * y + i.x, s * x + c * y + i.y])), e = vase ? BRIM : 0; return { q, lo: [0, 1].map((k) => Math.min(...q.map((t) => t[k])) - e), hi: [0, 1].map((k) => Math.max(...q.map((t) => t[k])) + e) }; });
    for (const b of B) check(b.lo[0] >= -.01 && b.lo[1] >= -.01 && b.hi[0] <= W + .01 && b.hi[1] <= D + .01, `${where}: ${p.name} reaches over the edge`);
    B.forEach((a, i) => B.slice(i + 1).forEach((b) => check(a.lo[0] >= b.hi[0] + 5 || b.lo[0] >= a.hi[0] + 5 || a.lo[1] >= b.hi[1] + 5 || b.lo[1] >= a.hi[1] + 5, `${where}: parts overlap on ${p.name}`)));
  }
}
export const boxes = (names) => names.map((n) => ({ name: n, stl: box(...sizes(n), -20), mirror: /_right$/.test(n) }));
