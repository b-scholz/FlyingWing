// =====================================================================
//  Bambu Studio project (.3mf): every part on a print plate, with its settings
// =====================================================================
//  The project opens in Bambu Studio ready to slice:
//    LW-PLA  one part per plate, spiral vase mode on for the plate; line width, bottom layers (tools/data/print_parts.json), brim and the
//            slicer's slit settings per object
//    PLA     together on as few plates as they need, with walls, infill and supports per object; the TPU hinges and the PETG motor mount on their own
//  A skirt goes round every plate. The printer's and the filaments' settings are Bambu Studio's own (bambu_profiles.json, tools/bambu_profiles.py);
//  what differs from them is named in the project (different_settings_to_system), as Bambu Studio does when it saves one.
//  At most 36 plates fit into a project: a design with more parts gets several files.
//  Format: 3D/3dmodel.model (the objects and where they stand: all plates lie side by side in one plane), 3D/Objects/*.model (meshes),
//  Metadata/model_settings.config (objects' settings, plates), Metadata/project_settings.config (all other settings).
// =====================================================================
import PROFILES from "./bambu_profiles.json" with { type: "json" };
import PARTS from "../../tools/data/print_parts.json" with { type: "json" };

const FILAMENT = { "LW-PLA": 1, PLA: 2, "TPU 95A": 3, PETG: 4 }, COLOUR = ["#F2F2F2", "#2A6FDB", "#30343A", "#E07A1F"];
export const MAX_PLATES = 36, BRIM = 5, SKIRT = { loops: 2, distance: 3 };
const EDGE = BRIM + SKIRT.distance + SKIRT.loops * 0.5 + 1;       // mm round a part on its plate: brim, skirt, 1 mm
const GAP = 8;                                                    // mm between the parts of a plate

export const partKind = (name) => { const n = name.replace(/_(left|right)$/, ""); return PARTS[n] ? n : n.replace(/\d+$/, ""); };
const material = (info) => info.material.replace(/ or .*/, "");
// what the generator needs to know of a design (global names of the library)
export const BAMBU_VALUES = ["line_width", "body_lw", "layer_height", "ST_FL", "servo_diag", "servo_bulge"];
const settingsOf = (printer) => ({ ...PROFILES.base, ...PROFILES.printers[printer] });
const area = (s) => { const p = s.printable_area.map((q) => q.trim().split("x").map(Number)); return { w: Math.max(...p.map((q) => q[0])), d: Math.max(...p.map((q) => q[1])) }; };

// the width in the middle of the bed that every nozzle of the printer reaches
const reach = (s) => { const w = area(s).w; return Math.min(w, ...(s.extruder_printable_area || []).filter(Boolean).map((e) => { const x = e.split(",").map((q) => +q.split("x")[0]); return 2 * Math.min(w / 2 - Math.min(...x), Math.max(...x) - w / 2); })); };
// printer -> its build volume (mm)
export const BAMBU_BEDS = Object.fromEntries(Object.keys(PROFILES.printers).map((p) => { const s = settingsOf(p), a = area(s); return [p, [a.w, a.d, +s.printable_height]]; }));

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
function turned(h, deg) {
  const c = Math.cos(deg * Math.PI / 180), s = Math.sin(deg * Math.PI / 180), q = h.map(([x, y]) => [c * x - s * y, s * x + c * y]);
  const x = q.map((p) => p[0]), y = q.map((p) => p[1]), lo = [Math.min(...x), Math.min(...y)], hi = [Math.max(...x), Math.max(...y)];
  return { deg, c, s, q, w: hi[0] - lo[0], d: hi[1] - lo[1], mid: [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2] };
}

// ---------------------------------------------------------------- settings
// the settings of an object: { key: value }
export function objectSettings(name, v, speeds = 2) {
  const kind = partKind(name), info = PARTS[kind] || { material: "PLA", mode: "normal", bottom: "-" };
  if (info.mode !== "vase") {
    const support = kind === "release_mount" || (kind === "servo_cradle" && !v.ST_FL) || (kind === "servo_cover" && !!v.servo_diag && v.servo_bulge > 0);
    return { ...info.bambu, ...(support ? { enable_support: "1" } : {}) };
  }
  const lw = String(/^(body|hatch|drop)_/.test(kind) ? v.body_lw : v.line_width);
  return { wall_loops: "1", top_shell_layers: "0", bottom_shell_layers: info.bottom, bottom_shell_thickness: "0", sparse_infill_density: "0%", enable_support: "0",
    line_width: lw, outer_wall_line_width: lw, inner_wall_line_width: lw, internal_solid_infill_line_width: lw,
    brim_type: "outer_only", brim_width: String(BRIM), brim_object_gap: "0",
    // (the ribs are 0.05 mm slits, the tubes 0.02 mm: nothing may close them, move their edges or take them for a thin wall)
    slice_closing_radius: "0", elefant_foot_compensation: "0", detect_thin_wall: "0", wall_generator: "classic",
    outer_wall_speed: Array(speeds).fill("60").join(",") };
}
function projectSettings(printer, v) {
  const s = structuredClone(settingsOf(printer)), own = {
    layer_height: String(v.layer_height ?? 0.2), skirt_loops: String(SKIRT.loops), skirt_distance: String(SKIRT.distance), skirt_height: "1", enable_prime_tower: "0" };
  const changed = Object.keys(own).filter((k) => String(s[k]) !== own[k]).sort();
  Object.assign(s, own, { filament_colour: COLOUR, curr_bed_type: "Textured PEI Plate" });
  // two nozzles (H2D, ...): one standard nozzle in each, Bambu Studio chooses which prints what
  const nozzles = s.nozzle_diameter.length;
  if (nozzles > 1) Object.assign(s, { extruder_nozzle_stats: Array(nozzles).fill("Standard#1"), filament_map: COLOUR.map(() => String(s.master_extruder_id)) });
  s.different_settings_to_system = [changed.join(";"), "", "", "", "", ""];
  return s;
}

// ---------------------------------------------------------------- plates
// parts: [{ name, mesh }] -> { plates: [{ name, vase, filament, items: [{ part, x, y, deg }] }], notes: [text] }
export function layPlates(parts, v, printer) {
  const s = settingsOf(printer), bed = area(s), notes = [], plates = [], groups = new Map();
  const high = (p) => { let z = 0; for (let i = 2; i < p.mesh.pos.length; i += 3) z = Math.max(z, p.mesh.pos[i]); return z; };
  for (const p of parts) {
    const info = PARTS[partKind(p.name)] || { material: "PLA", mode: "normal" }, h = hull(p.mesh.pos), fil = FILAMENT[material(info)] || 2;
    if (high(p) > +s.printable_height + 0.01) notes.push(`${p.name} is ${high(p).toFixed(0)} mm high: too high for the ${printer} (${s.printable_height} mm)`);
    if (info.mode === "vase") {
      // (turned only if it does not fit as it is; the corner a printer keeps free, at the front left, stays free as well)
      const no = (s.bed_exclude_area || []).map((q) => q.split("x").map(Number)), free = no.length > 2 ? [Math.max(...no.map((q) => q[0])), Math.max(...no.map((q) => q[1]))] : [0, 0];
      const wide = reach(s) < bed.w ? reach(s) - 8 : bed.w, fits = (t, e) => t.w + 2 * e <= wide && t.d + 2 * e <= bed.d
        && (free[0] === 0 || !t.q.some(([x, y]) => bed.w / 2 + x - t.mid[0] - e < free[0] && bed.d / 2 + y - t.mid[1] - e < free[1]));
      let at = null;
      for (const e of [EDGE, BRIM + 1]) for (const deg of [0, 90, ...Array.from({ length: 35 }, (_, k) => 5 * (k + 1))]) if (!at) { const t = turned(h, deg); if (fits(t, e)) at = t; }
      if (!at) { at = turned(h, 0); notes.push(`${p.name} does not fit on the ${printer}'s plate with its brim (${at.w.toFixed(0)} × ${at.d.toFixed(0)} mm)`); }
      plates.push({ name: `LW-PLA ${p.name.replace(/_/g, " ")}`, vase: true, filament: fil, items: [{ part: p, deg: at.deg, x: bed.w / 2 - at.mid[0], y: bed.d / 2 - at.mid[1] }] });
    } else for (let k = 0; k < (info.copies || 1); k++) { const key = material(info); if (!groups.has(key)) groups.set(key, []); groups.get(key).push({ part: p, t: h, fil }); }
  }
  // the others in rows, the deepest first
  for (const [mat, list] of groups) {
    const W = Math.min(bed.w - 40, reach(s) - 6), H = bed.d - 64;  // (clear of the free corner, within every nozzle's reach)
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
      plates.push({ name: `${mat}${open.length > 1 ? ` ${i + 1}` : ""}`, vase: false, filament: pl.rows[0].items[0][0].fil,
        items: pl.rows.flatMap((r) => r.items.map(([q, x]) => ({ part: q.part, deg: q.t.deg, x: x0 + x + q.t.w / 2 - q.t.mid[0], y: y0 + r.y + r.d / 2 - q.t.mid[1] }))) });
    });
  }
  return { plates, notes, bed };
}

// ---------------------------------------------------------------- the files of a project
const esc = (t) => String(t).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
const num = (x) => String(+x.toFixed(5));
const uuid = (a, b) => `${a.toString(16).padStart(8, "0")}-${b.toString(16).padStart(4, "0")}-4c03-9d28-80fed5dfa1dc`;
const HEAD = '<?xml version="1.0" encoding="UTF-8"?>\n', RELS = "http://schemas.openxmlformats.org/package/2006/relationships", MODEL = "http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel";
const NS = 'unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" requiredextensions="p"';

function files(title, plates, bed, v, printer) {
  const settings = projectSettings(printer, v), speeds = [].concat(settings.outer_wall_speed).length, app = `BambuStudio-${settings.version}`;
  // Bambu Studio's own grid of plates: as square as can be, a fifth of a plate between them
  const root = Math.sqrt(plates.length), cols = root > Math.round(root) ? Math.round(root) + 1 : Math.round(root);
  const meshes = new Map(), out = [], objects = [], build = [], conf = [], plateXml = [];
  let id = 0;
  plates.forEach((pl, n) => {
    const x0 = (n % cols) * bed.w * 1.2, y0 = -Math.floor(n / cols) * bed.d * 1.2, inst = [];
    for (const it of pl.items) {
      // (ids are unique in the whole project: mesh 2m - 1 in its own file, object 2m; a second copy is a second instance of the object)
      const copy = meshes.get(it.part.name), m = copy ? copy.m : meshes.size + 1, instance = copy ? ++copy.n : 0, mid = 2 * m - 1, oid = 2 * m, t = turned([[0, 0]], it.deg);
      build.push(`<item objectid="${oid}" p:UUID="${uuid(oid, 3 + instance)}" transform="${[t.c, t.s, 0, -t.s, t.c, 0, 0, 0, 1, x0 + it.x, y0 + it.y, -it.part.low].map(num).join(" ")}" printable="1"/>`);
      inst.push(`    <model_instance>\n      <metadata key="object_id" value="${oid}"/>\n      <metadata key="instance_id" value="${instance}"/>\n      <metadata key="identify_id" value="${100 + ++id}"/>\n    </model_instance>\n`);
      if (!copy) {
        meshes.set(it.part.name, { m, n: 0 });
        const { pos, idx } = it.part.mesh, a = [], b = [];
        for (let i = 0; i < pos.length; i += 3) a.push(`<vertex x="${num(pos[i])}" y="${num(pos[i + 1])}" z="${num(pos[i + 2])}"/>`);
        for (let i = 0; i < idx.length; i += 3) b.push(`<triangle v1="${idx[i]}" v2="${idx[i + 1]}" v3="${idx[i + 2]}"/>`);
        out.push({ name: `3D/Objects/object_${m}.model`, data: `${HEAD}<model ${NS}>\n<metadata name="BambuStudio:3mfVersion">1</metadata>\n<resources>\n<object id="${mid}" p:UUID="${uuid(mid, 0)}" type="model">\n<mesh>\n<vertices>\n${a.join("\n")}\n</vertices>\n<triangles>\n${b.join("\n")}\n</triangles>\n</mesh>\n</object>\n</resources>\n<build/>\n</model>\n` });
        const label = esc(it.part.name), faces = idx.length / 3;
        objects.push(`<object id="${oid}" p:UUID="${uuid(oid, 1)}" type="model"><components><component p:path="/3D/Objects/object_${m}.model" objectid="${mid}" p:UUID="${uuid(oid, 2)}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/></components></object>`);
        conf.push(`  <object id="${oid}">\n    <metadata key="name" value="${label}"/>\n    <metadata key="extruder" value="${pl.filament}"/>\n${Object.entries(objectSettings(it.part.name, v, speeds)).map(([k, x]) => `    <metadata key="${k}" value="${esc(x)}"/>\n`).join("")}` +
          `    <metadata face_count="${faces}"/>\n    <part id="${mid}" subtype="normal_part">\n      <metadata key="name" value="${label}"/>\n      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n` +
          `      <mesh_stat face_count="${faces}" edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>\n    </part>\n  </object>\n`);
      }
    }
    plateXml.push(`  <plate>\n    <metadata key="plater_id" value="${n + 1}"/>\n    <metadata key="plater_name" value="${esc(pl.name)}"/>\n    <metadata key="locked" value="false"/>\n` +
      `${pl.vase ? '    <metadata key="spiral_mode" value="true"/>\n' : ""}${inst.join("")}  </plate>\n`);
  });
  const day = new Date().toISOString().slice(0, 10), rels = (r) => `${HEAD}<Relationships xmlns="${RELS}">\n${r.map((f, i) => ` <Relationship Target="/${f}" Id="rel-${i + 1}" Type="${MODEL}"/>\n`).join("")}</Relationships>\n`;
  return [
    { name: "[Content_Types].xml", data: `${HEAD}<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>\n <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n <Default Extension="png" ContentType="image/png"/>\n <Default Extension="gcode" ContentType="text/x.gcode"/>\n</Types>\n` },
    { name: "_rels/.rels", data: rels(["3D/3dmodel.model"]) },
    { name: "3D/3dmodel.model", data: `${HEAD}<model ${NS}>\n <metadata name="Application">${app}</metadata>\n <metadata name="BambuStudio:3mfVersion">1</metadata>\n <metadata name="CreationDate">${day}</metadata>\n <metadata name="ModificationDate">${day}</metadata>\n <metadata name="Title">${esc(title)}</metadata>\n` +
      ` <resources>\n${objects.join("\n")}\n </resources>\n <build p:UUID="${uuid(1, 4)}">\n${build.join("\n")}\n </build>\n</model>\n` },
    { name: "3D/_rels/3dmodel.model.rels", data: rels(out.map((o) => o.name)) },
    ...out,
    { name: "Metadata/project_settings.config", data: JSON.stringify(settings, null, 4) },
    { name: "Metadata/model_settings.config", data: `${HEAD}<config>\n${conf.join("")}${plateXml.join("")}  <assemble>\n  </assemble>\n</config>\n` },
  ];
}

// parts: [{ name, stl (binary), mirror? }], v: BAMBU_VALUES of the design -> { projects: [{ name, files }], plates, notes }
export function bambuProjects({ name, parts, v, printer = "X1 Carbon" }) {
  const P = parts.map((p) => { const mesh = weld(p.stl, p.mirror); let low = Infinity; for (let i = 2; i < mesh.pos.length; i += 3) low = Math.min(low, mesh.pos[i]); return { name: p.name, mesh, low }; });
  const { plates, notes, bed } = layPlates(P, v, printer), n = Math.ceil(plates.length / MAX_PLATES), projects = [];
  for (let k = 0; k < n; k++) projects.push({ name: `${name}_bambu${n > 1 ? `_${k + 1}` : ""}.3mf`, files: files(name, plates.slice(k * MAX_PLATES, (k + 1) * MAX_PLATES), bed, v, printer) });
  return { projects, plates, notes };
}
