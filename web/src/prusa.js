// =====================================================================
//  PrusaSlicer projects (.3mf): every part on a bed, with its settings
// =====================================================================
//  PrusaSlicer has one set of print and filament settings (spiral vase, the filament, the skirt) for a whole project, whatever its beds hold.
//  So a design becomes several projects:
//    <design>_lwpla_1.3mf, ...  the LW-PLA parts, one per bed, spiral vase, brim and skirt; line width and bottom layers per object
//    <design>_pla.3mf           the PLA parts together, walls, infill and supports per object
//    <design>_tpu.3mf, _petg.3mf   the hinges, the motor mount
//  At most 9 beds fit into a project (PrusaSlicer 2.9, MAX_NUMBER_OF_BEDS). Its beds stand on a grid (MultipleBeds.cpp: index2grid_coords,
//  bed_gap); a project that says it is of 2.9 keeps the parts where they are.
//  The printers', print and filament settings are PrusaSlicer's own presets (prusa_profiles.json, tools/prusa_profiles.py) but for VASE and
//  LWPLA below; there is no preset for LW-PLA (foaming PLA): its values are those of the Bambu Studio project.
//  Format: 3D/3dmodel.model (meshes and where they stand), Metadata/Slic3r_PE_model.config (objects' settings), Metadata/Slic3r_PE.config.
// =====================================================================
import PROFILES from "./prusa_profiles.json" with { type: "json" };
import { BRIM, SKIRT, partKind, partInfo, lineWidth, needsSupport, meshes, turned, layPlates } from "./plates.js";

export const MAX_BEDS = 9;
const APP = "2.9.0";                                               // (the oldest version with these beds)
const COLOUR = { "LW-PLA": "#F2F2F2", PLA: "#2A6FDB", "TPU 95A": "#30343A", PETG: "#E07A1F" };
// printer -> its build volume (mm)
export const PRUSA_BEDS = Object.fromEntries(Object.entries(PROFILES.printers).map(([n, p]) => [n, p.bed]));

const preset = (key) => {
  const p = PROFILES.presets[key], s = p.base ? { ...preset(p.base) } : {};
  for (const k of p.drop) delete s[k];
  return Object.assign(s, p.set);
};
// what an LW-PLA part in vase mode needs, for the whole project. No option may close the ribs' 0.05 mm and the tubes' 0.02 mm slits, move their
// edges or print the line with another flow where it overhangs
export const VASE = {
  spiral_vase: "1", perimeters: "1", top_solid_layers: "0", top_solid_min_thickness: "0", bottom_solid_min_thickness: "0", fill_density: "0%",
  support_material: "0", support_material_enforce_layers: "0", thin_walls: "0", ensure_vertical_shell_thickness: "disabled", gap_fill_enabled: "0", extra_perimeters: "0",
  perimeter_generator: "classic", slice_closing_radius: "0", elefant_foot_compensation: "0", xy_size_compensation: "0", overhangs: "0",
  enable_dynamic_overhang_speeds: "0", arc_fitting: "disabled", resolution: "0", first_layer_extrusion_width: "0.5",
  perimeter_speed: "60", external_perimeter_speed: "60", small_perimeter_speed: "60",
  brim_type: "outer_only", brim_width: String(BRIM), brim_separation: "0" };
export const LWPLA = { temperature: "220", first_layer_temperature: "220", extrusion_multiplier: "0.6", filament_max_volumetric_speed: "6", filament_density: "1.21",
  min_fan_speed: "30", max_fan_speed: "100", slowdown_below_layer_time: "8" };
const SETTING = { wall_loops: "perimeters", sparse_infill_density: "fill_density" };        // (tools/data/print_parts.json: Bambu Studio's names)

// the settings of an object: { key: value }
export function prusaObject(name, v) {
  const info = partInfo(name);
  if (info.mode === "vase") {
    const lw = lineWidth(name, v);
    return { bottom_solid_layers: info.bottom, extrusion_width: lw, perimeter_extrusion_width: lw, external_perimeter_extrusion_width: lw, solid_infill_extrusion_width: lw };
  }
  const s = Object.fromEntries(Object.entries(info.bambu || {}).map(([k, x]) => { if (!SETTING[k]) throw new Error(`${name}: no PrusaSlicer setting for ${k}`); return [SETTING[k], x]; }));
  return { ...s, ...(s.fill_density === "100%" ? { fill_pattern: "rectilinear" } : {}), ...(needsSupport(name, v) ? { support_material: "1", support_material_auto: "1" } : {}),
    // (a pod cover's curved rim touches the bed in a few points: PrusaSlicer refuses a first layer without a line)
    ...(partKind(name) === "servo_cover" && needsSupport(name, v) ? { raft_layers: "1" } : {}) };
}
// all settings of a project
export function prusaConfig(printer, material, v, skirt = true) {
  const p = PROFILES.printers[printer], vase = material === "LW-PLA", fil = p.filaments[vase ? "PLA" : material], quote = (t) => `"${t}"`;
  return { ...preset("print:" + p.print), ...preset("filament:" + fil), ...preset("printer:" + p.printer),
    layer_height: String(v.layer_height ?? 0.2), skirts: String(skirt ? SKIRT.loops : 0), skirt_distance: String(SKIRT.distance), skirt_height: "1", draft_shield: "disabled", wipe_tower: "0",
    ...(vase ? { ...VASE, ...LWPLA } : {}), filament_colour: COLOUR[material],
    // (own names for what is no preset of PrusaSlicer's: it shows them as presets of the project, with the one they come from)
    print_settings_id: vase ? `LW-PLA vase (${p.print})` : p.print, filament_settings_id: quote(vase ? `LW-PLA (${fil})` : fil), printer_settings_id: p.printer,
    inherits_cummulative: [vase ? quote(p.print) : "", vase ? quote(fil) : "", ""].join(";") };
}
// where bed n starts
export function bedOrigin(n, [w, d]) {
  const gap = Math.min(100, Math.hypot(w, d) * 0.3);
  let x = 0, y = 0;
  if (n > 0) { const a = Math.floor(Math.sqrt(n)), i = n + 1 - a * a; x = a; y = a; if (i <= a) y = i - 1; else x = i - a - 1; }
  return [x * (w + gap), y * (d + gap)];
}

const esc = (t) => String(t).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
const num = (x) => String(+x.toFixed(5)), HEAD = '<?xml version="1.0" encoding="UTF-8"?>\n';

function files(title, plates, bed, config, v) {
  const seen = new Map(), objects = [], build = [], conf = [];
  plates.forEach((pl, n) => {
    const [x0, y0] = bedOrigin(n, bed);
    for (const it of pl.items) {
      let o = seen.get(it.part.name); const t = turned([[0, 0]], it.deg);
      if (!o) {
        const { pos, idx } = it.part.mesh, a = [], b = [];
        seen.set(it.part.name, o = { id: seen.size + 1, n: 0, name: it.part.name, faces: idx.length / 3 });
        for (let i = 0; i < pos.length; i += 3) a.push(`<vertex x="${num(pos[i])}" y="${num(pos[i + 1])}" z="${num(pos[i + 2])}"/>`);
        for (let i = 0; i < idx.length; i += 3) b.push(`<triangle v1="${idx[i]}" v2="${idx[i + 1]}" v3="${idx[i + 2]}"/>`);
        objects.push(`<object id="${o.id}" type="model">\n<mesh>\n<vertices>\n${a.join("\n")}\n</vertices>\n<triangles>\n${b.join("\n")}\n</triangles>\n</mesh>\n</object>`);
      }
      o.n++;
      build.push(`<item objectid="${o.id}" transform="${[t.c, t.s, 0, -t.s, t.c, 0, 0, 0, 1, x0 + it.x, y0 + it.y, -it.part.low].map(num).join(" ")}" printable="1"/>`);
    }
  });
  for (const o of seen.values()) conf.push(` <object id="${o.id}" instances_count="${o.n}">\n  <metadata type="object" key="name" value="${esc(o.name)}"/>\n` +
    Object.entries(prusaObject(o.name, v)).map(([k, x]) => `  <metadata type="object" key="${k}" value="${esc(x)}"/>\n`).join("") +
    `  <volume firstid="0" lastid="${o.faces - 1}">\n   <metadata type="volume" key="name" value="${esc(o.name)}"/>\n   <metadata type="volume" key="volume_type" value="ModelPart"/>\n  </volume>\n </object>\n`);
  const day = new Date().toISOString().slice(0, 10);
  return [
    { name: "[Content_Types].xml", data: `${HEAD}<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>\n <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n</Types>\n` },
    { name: "_rels/.rels", data: `${HEAD}<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n <Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n</Relationships>\n` },
    { name: "3D/3dmodel.model", data: `${HEAD}<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:slic3rpe="http://schemas.slic3r.org/3mf/2017/06">\n` +
      ` <metadata name="slic3rpe:Version3mf">1</metadata>\n <metadata name="Title">${esc(title)}</metadata>\n <metadata name="CreationDate">${day}</metadata>\n <metadata name="ModificationDate">${day}</metadata>\n <metadata name="Application">PrusaSlicer-${APP}</metadata>\n` +
      ` <resources>\n${objects.join("\n")}\n </resources>\n <build>\n${build.join("\n")}\n </build>\n</model>\n` },
    { name: "Metadata/Slic3r_PE.config", data: `; generated by PrusaSlicer ${APP}\n\n${Object.entries(config).sort(([a], [b]) => (a < b ? -1 : 1)).map(([k, x]) => `; ${k} = ${x}\n`).join("")}` },
    { name: "Metadata/Slic3r_PE_model.config", data: `${HEAD}<config>\n${conf.join("")}</config>\n` },
  ];
}

// parts: [{ name, stl (binary), mirror? }], v: PLATE_VALUES of the design -> { projects: [{ name, files, plates }], plates, notes }
export function prusaProjects({ name, parts, v, printer = "MK4S", beds = MAX_BEDS }) {
  const bed = PRUSA_BEDS[printer], { plates, notes } = layPlates(meshes(parts), { name: printer, w: bed[0], d: bed[1], h: bed[2] }), groups = new Map(), projects = [];
  // (a part with no room for the skirt goes into a project without one)
  for (const p of plates) { const key = p.material + (p.tight ? " tight" : ""); if (!groups.has(key)) groups.set(key, []); groups.get(key).push(p); }
  for (const [key, list] of groups) {
    const { material, tight } = list[0], n = Math.ceil(list.length / beds), config = prusaConfig(printer, material, v, !tight);
    for (let k = 0; k < n; k++) {
      const some = list.slice(k * beds, (k + 1) * beds), file = `${name}_${material.replace(/ .*|-/g, "").toLowerCase()}${tight ? "_noskirt" : ""}${n > 1 ? `_${k + 1}` : ""}.3mf`;
      projects.push({ name: file, material, plates: some, files: files(`${name} ${key}`, some, bed, config, v) });
    }
  }
  return { projects, plates, notes };
}
