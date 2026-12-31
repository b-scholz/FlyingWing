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
import { BRIM, SKIRT, PLATE_VALUES, partInfo, lineWidth, needsSupport, meshes as weldAll, turned, layPlates } from "./plates.js";

const COLOUR = ["#F2F2F2", "#2A6FDB", "#30343A", "#E07A1F"];         // LW-PLA, PLA, TPU, PETG (plates.js: filament 1 .. 4)
export const MAX_PLATES = 36;
export const BAMBU_VALUES = PLATE_VALUES;
const settingsOf = (printer) => ({ ...PROFILES.base, ...PROFILES.printers[printer] });
const area = (s) => { const p = s.printable_area.map((q) => q.trim().split("x").map(Number)); return { w: Math.max(...p.map((q) => q[0])), d: Math.max(...p.map((q) => q[1])) }; };

// the width in the middle of the bed that every nozzle of the printer reaches
const reach = (s) => { const w = area(s).w; return Math.min(w, ...(s.extruder_printable_area || []).filter(Boolean).map((e) => { const x = e.split(",").map((q) => +q.split("x")[0]); return 2 * Math.min(w / 2 - Math.min(...x), Math.max(...x) - w / 2); })); };
// what the plates need to know of the printer
const bedOf = (printer) => {
  const s = settingsOf(printer), no = (s.bed_exclude_area || []).map((q) => q.split("x").map(Number));
  return { name: printer, ...area(s), h: +s.printable_height, reach: reach(s), free: no.length > 2 ? [Math.max(...no.map((q) => q[0])), Math.max(...no.map((q) => q[1]))] : [0, 0] };
};
// printer -> its build volume (mm)
export const BAMBU_BEDS = Object.fromEntries(Object.keys(PROFILES.printers).map((p) => { const s = settingsOf(p), a = area(s); return [p, [a.w, a.d, +s.printable_height]]; }));

// ---------------------------------------------------------------- settings
// the settings of an object: { key: value }
export function objectSettings(name, v, speeds = 2) {
  const info = partInfo(name), lw = lineWidth(name, v);
  if (info.mode !== "vase") return { ...info.bambu, ...(needsSupport(name, v) ? { enable_support: "1" } : {}) };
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
  const bed = bedOf(printer), { plates, notes } = layPlates(weldAll(parts), bed), n = Math.ceil(plates.length / MAX_PLATES), projects = [];
  for (let k = 0; k < n; k++) projects.push({ name: `${name}_bambu${n > 1 ? `_${k + 1}` : ""}.3mf`, files: files(name, plates.slice(k * MAX_PLATES, (k + 1) * MAX_PLATES), bed, v, printer) });
  return { projects, plates, notes };
}
