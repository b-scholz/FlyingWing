// =====================================================================
//  The PrusaSlicer projects (src/prusa.js): beds, settings and file structure, on boxes in place of the parts (no OpenSCAD, no slicer)
// =====================================================================
//  usage: node test/prusa_check.mjs [--slice]
//  Every design's part list on the printers with a bed of 250 mm and more: as bambu_check.mjs, and one material per project, at most 9 beds each,
//  the beds where PrusaSlicer has them.
//  --slice: PrusaSlicer itself (2.9; PRUSA_SLICER=path of its program) slices the projects of a few boxes for every printer.
// =====================================================================
import fs from "fs";
import os from "os";
import path from "path";
import { execFile } from "child_process";
import { loadDesign } from "../src/scad/engine.js";
import { prusaProjects, prusaObject, prusaConfig, bedOrigin, PRUSA_BEDS, MAX_BEDS } from "../src/prusa.js";
import { PLATE_VALUES } from "../src/plates.js";
import { printerFor } from "../src/printers.js";
import { zipSmall } from "../src/zip.js";
import { TABLE, files, check, failed, unzip, partsOf, boxes, checkPlates } from "./plates_util.mjs";

const make = (names, v, printer, beds) => prusaProjects({ name: "test", parts: boxes(names), v, printer, beds });
const configOf = (p) => Object.fromEntries([...p.files.find((f) => f.name === "Metadata/Slic3r_PE.config").data.matchAll(/^; (\w+) = (.*)$/gm)].map((m) => m.slice(1)));
const seen = new Set();
for (const f of Object.keys(files).filter((q) => /^designs\/wing\d/.test(q))) {
  const G = loadDesign(files, f, { part: '"none"' }).run().G, names = partsOf(G), v = Object.fromEntries(PLATE_VALUES.map((n) => [n, G[n]])), key = names.join();
  if (seen.has(key)) continue; seen.add(key);
  for (const n of names) for (const [k, x] of Object.entries(prusaObject(n, v))) check(x !== undefined && x !== "undefined", `${f}: ${n}, ${k}`);
  for (const printer of ["CORE One", "CORE One L", "XL (one tool)"]) {     // (the boxes are 236 mm high)
    const where = `${f} on the ${printer}`, r = make(names, v, printer);
    check(!r.notes.length, `${where}: ${r.notes}`);
    checkPlates(where, r, names, PRUSA_BEDS[printer]);
    check(r.projects.flatMap((p) => p.plates).length === r.plates.length, `${where}: every bed in a project`);
    check(new Set(r.projects.map((p) => p.name)).size === r.projects.length, `${where}: file names`);
    for (const p of r.projects) check(p.plates.length <= MAX_BEDS && p.plates.every((q) => q.material === p.material), `${where}: ${p.name}`);
  }
}
{ // PrusaSlicer's grid: bed 1 to the right, then above, square by square, a gap of 0.3 diagonals or 100 mm
  const at = [0, 1, 2, 3, 4, 5, 6, 7, 8].map((n) => bedOrigin(n, [360, 360]).map((x) => x / 460).join());
  check(at.join(" ") === "0,0 1,0 0,1 1,1 2,0 2,1 0,2 1,2 2,2", `the beds' grid: ${at.join(" ")}`);
  check(Math.abs(bedOrigin(1, [250, 210])[0] - 250 - 0.3 * Math.hypot(250, 210)) < 1e-9, "the gap between beds");
}
{ // the settings and the files
  const v = { line_width: 0.45, body_lw: 0.6, layer_height: 0.2, ST_UP: true, servo_diag: true, servo_bulge: 1 }, o = (n) => prusaObject(n, v);
  check(o("root_left").bottom_solid_layers === "2" && o("mid2_left").bottom_solid_layers === "0" && o("body_tail").bottom_solid_layers === "3", "bottom layers");
  check(o("root_left").external_perimeter_extrusion_width === "0.45" && o("body_tail").external_perimeter_extrusion_width === "0.6", "line widths");
  check(o("servo_cradle_left").support_material === "1" && !o("joiner_left").support_material && +o("joiner_left").perimeters >= 3 && o("servo_cover_left").raft_layers === "1", "PLA parts");
  check(o("joiner_collar_left").fill_density === "100%" && o("joiner_collar_left").fill_pattern === "rectilinear", "solid parts");
  const names = ["root_left", "root_right", "body_tail", "joiner_base", "motor_mount", "hinges"], r = make(names, v, "CORE One");
  check(r.projects.map((p) => p.name).join() === "test_lwpla.3mf,test_pla.3mf,test_petg.3mf,test_tpu.3mf", `file names: ${r.projects.map((p) => p.name)}`);
  for (const p of r.projects) {
    const C = configOf(p), vase = p.material === "LW-PLA";
    check((C.spiral_vase === "1") === vase && +C.skirts >= 1 && (+C.brim_width >= 5) === vase && C.printer_model === "COREONE" && C.layer_height === "0.2", `${p.name}: settings`);
    if (vase) check(C.slice_closing_radius === "0" && C.elefant_foot_compensation === "0" && C.perimeters === "1" && C.top_solid_layers === "0" && C.fill_density === "0%" && C.thin_walls === "0" && C.extrusion_multiplier === "0.6", `${p.name}: vase settings`);
    check(Object.values(C).every((x) => !/undefined|\/Users\//.test(x)), `${p.name}: values`);
    const F = unzip(new Uint8Array(await (await zipSmall(p.files)).arrayBuffer())), model = F["3D/3dmodel.model"], M = F["Metadata/Slic3r_PE_model.config"];
    const ids = [...model.matchAll(/<object id="(\d+)"/g)].map((m) => m[1]);
    check(ids.join() === [...M.matchAll(/<object id="(\d+)"/g)].map((m) => m[1]).join() && new Set(ids).size === ids.length, `${p.name}: ids ${ids}`);
    check((model.match(/<item /g) || []).length === p.plates.flatMap((q) => q.items).length && /PrusaSlicer-2\.(9|\d\d)/.test(model), `${p.name}: items, version`);
  }
  const many = make(Array.from({ length: 20 }, (_, i) => `mid${i + 2}_left`), v, "CORE One");
  check(many.projects.map((p) => p.plates.length).join() === "9,9,2" && many.projects[2].name === "test_lwpla_3.3mf", "more than 9 beds: several files");
  check(make(["root_left"], v, "MINI / MINI+").notes.length > 0 && make(["root_left"], v, "MK3S / MK3S+").notes.length > 0, "a part too large for the printer is reported");
  check(printerFor([250, 210, 220], PRUSA_BEDS) === "MK4S" && printerFor([250, 220, 270], PRUSA_BEDS) === "CORE One" && printerFor([256, 256, 250], PRUSA_BEDS) === "CORE One", "the printer for a design");
  for (const p of Object.keys(PRUSA_BEDS)) for (const m of ["LW-PLA", "PLA", "TPU 95A", "PETG"]) { const c = prusaConfig(p, m, v); check(c.start_gcode && c.temperature && c.perimeter_speed && c.printer_model && c.bed_shape, `${p}, ${m}: all settings`); }

  if (process.argv.includes("--slice")) {
    const exe = process.env.PRUSA_SLICER || "/Applications/PrusaSlicer.app/Contents/MacOS/PrusaSlicer", tmp = fs.mkdtempSync(path.join(os.tmpdir(), "fw_prusa_"));
    const jobs = Object.keys(PRUSA_BEDS).flatMap((printer) => make([...(PRUSA_BEDS[printer][2] > 200 ? ["tip_left", "hatch_nose", "hatch_tail"] : []), "joiner_base", "servo_cradle_left", "motor_mount", "hinges"], v, printer).projects.map((p) => ({ printer, p })));
    const one = async ({ printer, p }) => {
      const f = path.join(tmp, `${printer.replace(/\W+/g, "_")}_${p.name}`), g = f.replace(/3mf$/, "gcode"); fs.writeFileSync(f, new Uint8Array(await (await zipSmall(p.files)).arrayBuffer()));
      const [e, out] = await new Promise((done) => execFile(exe, ["--datadir", path.join(tmp, "cfg"), "--dont-arrange", "--binary-gcode=0", "--export-gcode", "--output", g, f], { maxBuffer: 1e8 }, (...a) => done([a[0], a[1] + a[2]])));
      const t = fs.existsSync(g) ? fs.readFileSync(g, "utf8") : "", n = new Set([...t.matchAll(/printing object (\S+)/g)].map((m) => m[1])), vase = p.material === "LW-PLA";
      check(!e && t.includes(`; spiral_vase = ${vase ? 1 : 0}\n`) && t.includes(";TYPE:Skirt"), `PrusaSlicer, ${printer}, ${p.name}: ${out.split("\n").filter((l) => l && !l.includes("=>")).join(" ").slice(-300)}`);
      // (its command line slices the first bed: only that one's part may be on it)
      if (vase && n.size) check(n.size === 1, `PrusaSlicer, ${printer}: parts on the first bed: ${[...n]}`);
    };
    const queue = [...jobs]; await Promise.all(Array.from({ length: 5 }, async () => { while (queue.length) await one(queue.shift()); }));
    console.log(`sliced ${jobs.length} projects for ${Object.keys(PRUSA_BEDS).length} printers`);
    fs.rmSync(tmp, { recursive: true });
  }
}
console.log(failed() ? `prusa check: ${failed()} FAILED` : `prusa check: ok (${seen.size} part lists)`);
process.exit(failed() ? 1 : 0);
