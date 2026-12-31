// =====================================================================
//  Print plates for the slicers' projects (bambu.js, prusa.js): meshes from the STLs, which parts share a plate and where they stand
// =====================================================================
import PARTS from "../../tools/data/print_parts.json" with { type: "json" };

const FILAMENT = { "LW-PLA": 1, PLA: 2, "TPU 95A": 3, PETG: 4 };
export const BRIM = 5, SKIRT = { loops: 2, distance: 3 };
export const EDGE = BRIM + SKIRT.distance + SKIRT.loops * 0.5 + 1;       // mm round a part on its plate: brim, skirt, 1 mm
const GAP = 8;                                                    // mm between the parts of a plate

export const partKind = (name) => { const n = name.replace(/_(left|right)$/, ""); return PARTS[n] ? n : n.replace(/\d+$/, ""); };
export const partInfo = (name) => PARTS[partKind(name)] || { material: "PLA", mode: "normal", bottom: "-" };
const material = (info) => info.material.replace(/ or .*/, "");
// what the settings need to know of a design (global names of the library)
export const PLATE_VALUES = ["line_width", "body_lw", "layer_height", "ST_UP", "servo_diag", "servo_bulge"];
export const lineWidth = (name, v) => String(/^(body|hatch|drop)_/.test(partKind(name)) ? v.body_lw : v.line_width);
export const needsSupport = (name, v) => { const k = partKind(name); return k === "release_mount" || (k === "servo_cradle" && !!v.ST_UP) || (k === "servo_cover" && !!v.servo_diag && v.servo_bulge > 0); };
// parts: [{ name, stl (binary), mirror? }] -> [{ name, mesh, low (its lowest z) }]
export const meshes = (parts) => parts.map((p) => { const mesh = weld(p.stl, p.mirror); let low = Infinity; for (let i = 2; i < mesh.pos.length; i += 3) low = Math.min(low, mesh.pos[i]); return { name: p.name, mesh, low }; });

// ---------------------------------------------------------------- meshes
// a binary STL as vertices without repetitions and triangles
export function weld(stl, mirror = false) {
  const b = stl instanceof Uint8Array ? stl : new Uint8Array(stl), dv = new DataView(b.buffer, b.byteOffset, b.byteLength), n = dv.getUint32(80, true);
  if (84 + 50 * n !== b.byteLength) throw new Error("not a binary STL");
  const id = new Map(), pos = [], idx = [];
  for (let i = 0; i < n; i++) {
    const t = [];
    for (let k = 0; k < 3; k++) {
      const o = 84 + 50 * i + 12 + 12 * k, p = [0, 4, 8].map((q) => dv.getFloat32(o + q, true) || 0);
      if (mirror) p[0] = -p[0];
      const key = `${p[0]},${p[1]},${p[2]}`;
      let v = id.get(key); if (v === undefined) { v = pos.length / 3; id.set(key, v); pos.push(...p); }
      t.push(v);
    }
    if (t[0] === t[1] || t[1] === t[2] || t[0] === t[2]) continue;
    idx.push(...(mirror ? [t[0], t[2], t[1]] : t));
  }
  return { pos, idx };
}
// the outline (convex hull) seen from above, for the place on the plate
function hull(pos) {
  const P = []; for (let i = 0; i < pos.length; i += 3) P.push([pos[i], pos[i + 1]]);
  P.sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const half = (Q) => { const h = []; for (const p of Q) { while (h.length > 1 && (h.at(-1)[0] - h.at(-2)[0]) * (p[1] - h.at(-2)[1]) - (h.at(-1)[1] - h.at(-2)[1]) * (p[0] - h.at(-2)[0]) <= 0) h.pop(); h.push(p); } h.pop(); return h; };
  return [...half(P), ...half(P.reverse())];
}
export function turned(h, deg) {
  const c = Math.cos(deg * Math.PI / 180), s = Math.sin(deg * Math.PI / 180), q = h.map(([x, y]) => [c * x - s * y, s * x + c * y]);
  const x = q.map((p) => p[0]), y = q.map((p) => p[1]), lo = [Math.min(...x), Math.min(...y)], hi = [Math.max(...x), Math.max(...y)];
  return { deg, c, s, q, w: hi[0] - lo[0], d: hi[1] - lo[1], mid: [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2] };
}

// ---------------------------------------------------------------- plates
// parts: [{ name, mesh }] -> { plates: [{ name, vase, filament, items: [{ part, x, y, deg }] }], notes: [text] }
// bed: { name (the printer's), w, d, h (mm), reach (the width every nozzle reaches, default w), free ([x, y] of a corner at the front left to
// keep free) }; tight plates have no room for the skirt beside the brim
export function layPlates(parts, bed) {
  const notes = [], plates = [], groups = new Map(), printer = bed.name, reach = bed.reach ?? bed.w, free = bed.free ?? [0, 0];
  const high = (p) => { let z = 0; for (let i = 2; i < p.mesh.pos.length; i += 3) z = Math.max(z, p.mesh.pos[i]); return z; };
  for (const p of parts) {
    const info = partInfo(p.name), h = hull(p.mesh.pos), fil = FILAMENT[material(info)] || 2;
    if (high(p) > bed.h + 0.01) notes.push(`${p.name} is ${high(p).toFixed(0)} mm high: too high for the ${printer} (${bed.h} mm)`);
    if (info.mode === "vase") {
      // (turned only if it does not fit as it is; the corner a printer keeps free, at the front left, stays free as well)
      const wide = reach < bed.w ? reach - 8 : bed.w, fits = (t, e) => t.w + 2 * e <= wide && t.d + 2 * e <= bed.d
        && (free[0] === 0 || !t.q.some(([x, y]) => bed.w / 2 + x - t.mid[0] - e < free[0] && bed.d / 2 + y - t.mid[1] - e < free[1]));
      let at = null, tight = false;
      for (const e of [EDGE, BRIM + 1]) for (const deg of [0, 90, ...Array.from({ length: 35 }, (_, k) => 5 * (k + 1))]) if (!at) { const t = turned(h, deg); if (fits(t, e)) { at = t; tight = e < EDGE; } }
      if (!at) { at = turned(h, 0); notes.push(`${p.name} does not fit on the ${printer}'s plate with its brim (${at.w.toFixed(0)} × ${at.d.toFixed(0)} mm)`); }
      plates.push({ name: `LW-PLA ${p.name.replace(/_/g, " ")}`, vase: true, tight, material: material(info), filament: fil, items: [{ part: p, deg: at.deg, x: bed.w / 2 - at.mid[0], y: bed.d / 2 - at.mid[1] }] });
    } else for (let k = 0; k < (info.copies || 1); k++) { const key = material(info); if (!groups.has(key)) groups.set(key, []); groups.get(key).push({ part: p, t: h, fil }); }
  }
  // the others in rows, the deepest first
  for (const [mat, list] of groups) {
    const W = Math.min(bed.w - 40, reach - 6), H = bed.d - 64;  // (clear of the free corner, within every nozzle's reach)
    for (const q of list) { const a = turned(q.t, 0), b = turned(q.t, 90), c = a.w >= a.d ? a : b; q.t = c.w <= W ? c : turned(q.t, 45); }
    list.sort((a, b) => b.t.d - a.t.d || b.t.w - a.t.w);
    const open = [];
    for (const q of list) {
      let done = false;
      for (const pl of open) {
        for (const r of pl.rows) if (r.x + q.t.w <= W && q.t.d <= r.d) { r.items.push([q, r.x]); r.x += q.t.w + GAP; done = true; break; }
        const y = pl.rows.reduce((n, r) => n + r.d + GAP, 0);
        if (!done && y + q.t.d <= H) { pl.rows.push({ x: q.t.w + GAP, d: q.t.d, y, items: [[q, 0]] }); done = true; }
        if (done) break;
      }
      if (!done) { open.push({ rows: [{ x: q.t.w + GAP, d: q.t.d, y: 0, items: [[q, 0]] }] }); if (q.t.w > bed.w || q.t.d > bed.d) notes.push(`${q.part.name} does not fit on the ${printer}'s plate`); }
    }
    open.forEach((pl, i) => {
      const w = Math.max(...pl.rows.map((r) => r.x - GAP)), d = pl.rows.reduce((n, r) => n + r.d + GAP, -GAP), x0 = (bed.w - w) / 2, y0 = (bed.d - d) / 2;
      plates.push({ name: `${mat}${open.length > 1 ? ` ${i + 1}` : ""}`, vase: false, material: mat, filament: pl.rows[0].items[0][0].fil,
        items: pl.rows.flatMap((r) => r.items.map(([q, x]) => ({ part: q.part, deg: q.t.deg, x: x0 + x + q.t.w / 2 - q.t.mid[0], y: y0 + r.y + r.d / 2 - q.t.mid[1] }))) });
    });
  }
  return { plates, notes };
}
