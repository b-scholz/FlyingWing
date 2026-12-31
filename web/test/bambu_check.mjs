// =====================================================================
//  The Bambu Studio project (src/bambu.js): plates, settings and file structure, on boxes in place of the parts (no OpenSCAD, no slicer)
// =====================================================================
//  usage: node test/bambu_check.mjs [--slice]
//  Every design's part list on every printer: each LW-PLA part alone on a spiral mode plate with brim, skirt and its bottom layers, the others
//  packed without overlap inside the bed, clear of the corner the printer keeps free; ids unique; the ZIP readable.
//  --slice: Bambu Studio itself (installed: BAMBU=path of its program) slices one project of boxes per printer.
// =====================================================================
import fs from "fs";
import os from "os";
import path from "path";
import zlib from "zlib";
import { execFile } from "child_process";
import { fileURLToPath } from "url";
import { loadDesign } from "../src/scad/engine.js";
import { bambuProjects, objectSettings, partKind, BAMBU_BEDS, BAMBU_VALUES, MAX_PLATES, BRIM } from "../src/bambu.js";
import { printerFor } from "../src/printers.js";
import { zipSmall } from "../src/zip.js";

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "../.."), TABLE = JSON.parse(fs.readFileSync(path.join(ROOT, "tools/data/print_parts.json"), "utf8"));
let bad = 0;
const check = (ok, what) => { if (!ok) { bad++; console.log("FAILED: " + what); } };
const files = {};
for (const d of ["lib", "designs", "airfoils"]) for (const f of fs.readdirSync(path.join(ROOT, d))) if (f.endsWith(".scad") && !f.startsWith("_")) files[`${d}/${f}`] = fs.readFileSync(path.join(ROOT, d, f), "utf8");

function box(w, d, h, x0 = 0) {
  const v = [0, 1, 2, 3, 4, 5, 6, 7].map((i) => [x0 + (i & 1 ? w : 0), i & 2 ? d : 0, i & 4 ? h : 0]);
  const T = [[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]];
  const b = new ArrayBuffer(84 + 50 * T.length), q = new DataView(b); q.setUint32(80, T.length, true);
  T.forEach((t, i) => t.forEach((p, k) => v[p].forEach((c, a) => q.setFloat32(84 + 50 * i + 12 + 12 * k + 4 * a, c, true))));
  return b;
}
function unzip(b) {                                       // by the central directory
  const q = new DataView(b.buffer, b.byteOffset, b.byteLength), out = {}; let o = b.length - 22; const n = q.getUint16(o + 10, true); o = q.getUint32(o + 16, true);
  for (let i = 0; i < n; i++) {
    const m = q.getUint16(o + 10, true), len = q.getUint32(o + 20, true), nl = q.getUint16(o + 28, true), at = q.getUint32(o + 42, true), name = Buffer.from(b.subarray(o + 46, o + 46 + nl)).toString();
    const s = at + 30 + q.getUint16(at + 26, true) + q.getUint16(at + 28, true), raw = b.subarray(s, s + len), data = m ? zlib.inflateRawSync(raw) : Buffer.from(raw);
    check(zlib.crc32 === undefined || zlib.crc32(data) === q.getUint32(o + 16, true), `checksum of ${name}`);
    out[name] = data.toString(); o += 46 + nl + q.getUint16(o + 30, true) + q.getUint16(o + 32, true);
  }
  return out;
}

const partsOf = (G) => G.ALL_PARTS.flatMap(([p, sided]) => (sided ? [p + "_left", p + "_right"] : [p]));
const sizes = (name) => (TABLE[partKind(name)]?.mode === "vase" ? /^root|^wing/.test(name) ? [262, 26, 236] : [120, 30, 200] : [60, 35, 12]);
const make = (names, v, printer) => bambuProjects({ name: "test", parts: names.map((n) => ({ name: n, stl: box(...sizes(n), -20), mirror: /_right$/.test(n) })), v, printer });
const seen = new Set();
for (const f of Object.keys(files).filter((q) => /^designs\/wing\d/.test(q))) {
  const G = loadDesign(files, f, { part: '"none"' }).run().G, names = partsOf(G), v = Object.fromEntries(BAMBU_VALUES.map((n) => [n, G[n]]));
  for (const n of BAMBU_VALUES) check(n in G, `${f}: no value ${n}`);
  for (const n of names) check(TABLE[partKind(n)], `${f}: ${n} is not in tools/data/print_parts.json`);
  const key = names.join(); if (seen.has(key)) continue; seen.add(key);
  for (const printer of Object.keys(BAMBU_BEDS)) {
    if (BAMBU_BEDS[printer][0] < 250) continue;            // (the parts are for 250 mm beds)
    const where = `${f} on the ${printer}`, r = make(names, v, printer), all = r.plates.flatMap((p) => p.items.map((i) => i.part.name)), [W, D] = BAMBU_BEDS[printer];
    check(!r.notes.length, `${where}: ${r.notes}`);
    for (const n of names) check(all.filter((q) => q === n).length === (TABLE[partKind(n)].copies || 1), `${where}: ${n} is on ${all.filter((q) => q === n).length} plates`);
    for (const p of r.plates) {
      const vase = p.items.some((i) => TABLE[partKind(i.part.name)].mode === "vase");
      check(p.vase === vase && (!vase || p.items.length === 1), `${where}: plate ${p.name}`);
      const B = p.items.map((i) => { const [w, d] = sizes(i.part.name), c = Math.cos(i.deg * Math.PI / 180), s = Math.sin(i.deg * Math.PI / 180), xs = i.part.name.endsWith("_right") ? [20, 20 - w] : [-20, w - 20];
        const q = xs.flatMap((x) => [0, d].map((y) => [c * x - s * y + i.x, s * x + c * y + i.y])), e = vase ? BRIM : 0; return { q, lo: [0, 1].map((k) => Math.min(...q.map((t) => t[k])) - e), hi: [0, 1].map((k) => Math.max(...q.map((t) => t[k])) + e) }; });
      for (const b of B) check(b.lo[0] >= -.01 && b.lo[1] >= -.01 && b.hi[0] <= W + .01 && b.hi[1] <= D + .01, `${where}: ${p.name} reaches over the edge`);
      B.forEach((a, i) => B.slice(i + 1).forEach((b) => check(a.lo[0] >= b.hi[0] + 5 || b.lo[0] >= a.hi[0] + 5 || a.lo[1] >= b.hi[1] + 5 || b.lo[1] >= a.hi[1] + 5, `${where}: parts overlap on ${p.name}`)));
    }
    check(r.plates.filter((p) => p.name.startsWith("PLA")).length <= 2, `${where}: ${r.plates.filter((p) => p.name.startsWith("PLA")).length} PLA plates`);
  }
}
{ // the settings and the files of one project
  const v = { line_width: 0.45, body_lw: 0.6, layer_height: 0.2, ST_FL: 0, servo_diag: true, servo_bulge: 0 };
  const lw = (n) => objectSettings(n, v);
  check(lw("root_left").bottom_shell_layers === "2" && lw("mid2_left").bottom_shell_layers === "0" && lw("body_tail").bottom_shell_layers === "3" && lw("winglet_root_right").bottom_shell_layers === "0", "bottom layers");
  check(lw("root_left").outer_wall_line_width === "0.45" && lw("body_tail").outer_wall_line_width === "0.6", "line widths");
  check(["root_left", "body_nose", "fin"].every((n) => lw(n).brim_type === "outer_only" && +lw(n).brim_width >= 5 && lw(n).slice_closing_radius === "0" && lw(n).wall_loops === "1"), "brim, slits, one wall");
  check(lw("servo_cradle_left").enable_support === "1" && !lw("joiner_left").enable_support && +lw("joiner_left").wall_loops >= 3, "PLA parts");
  const names = ["root_left", "root_right", "body_tail", "joiner_base", "motor_mount", "hinges"], r = make(names, v, "X1 Carbon");
  check(r.projects.length === 1 && r.projects[0].name === "test_bambu.3mf", "file name");
  const F = unzip(new Uint8Array(await (await zipSmall(r.projects[0].files)).arrayBuffer())), M = F["Metadata/model_settings.config"], S = JSON.parse(F["Metadata/project_settings.config"]), model = F["3D/3dmodel.model"];
  const ids = [...Object.keys(F).filter((n) => n.startsWith("3D/Objects/")).map((n) => F[n].match(/<object id="(\d+)"/)[1]), ...[...model.matchAll(/<object id="(\d+)"/g)].map((m) => m[1])];
  check(new Set(ids).size === ids.length && ids.length === 12, `object ids: ${ids}`);
  for (const [, file, id] of model.matchAll(/p:path="\/([^"]+)" objectid="(\d+)"/g)) check(F[file]?.includes(`<object id="${id}"`), `component ${file}`);
  check((model.match(/<item /g) || []).length === 7 && (M.match(/<model_instance>/g) || []).length === 7, "an item per copy (the hinges twice)");
  check((M.match(/spiral_mode" value="true"/g) || []).length === 3 && (M.match(/<plate>/g) || []).length === 6, "plates");
  check(+S.skirt_loops >= 1 && S.printer_model === "Bambu Lab X1 Carbon" && S.filament_settings_id.length === 4 && S.filament_settings_id[0].includes("PLA Aero"), "project settings");
  check(S.different_settings_to_system[0].split(";").includes("skirt_loops"), "named differences");
  check(!/\/Users\/|\/home\/|\/tmp\//.test(JSON.stringify(S)), "no local paths");
  // a mirrored part keeps its outside outside
  const mesh = F["3D/Objects/object_2.model"], P = [...mesh.matchAll(/<vertex x="(\S+)" y="(\S+)" z="(\S+)"/g)].map((m) => m.slice(1).map(Number)); let vol = 0;
  for (const m of mesh.matchAll(/v1="(\d+)" v2="(\d+)" v3="(\d+)"/g)) { const [a, b, c] = m.slice(1).map((i) => P[+i]); vol += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6; }
  check(P.length === 8 && Math.abs(vol / (262 * 26 * 236) - 1) < 1e-4, `mirrored part: ${P.length} vertices, volume ${vol}`);
  const many = make(Array.from({ length: 40 }, (_, i) => `mid${i + 2}_left`), v, "A1");
  check(many.projects.length === 2 && many.projects.every((p) => (p.files.at(-1).data.match(/<plate>/g) || []).length <= MAX_PLATES), "more than 36 plates: two files");
  check(make(["root_left"], v, "A1 mini").notes.length > 0, "a part too large for the printer is reported");
  check(printerFor([256, 256, 250], BAMBU_BEDS) === "X1 Carbon" && printerFor([256, 256, 256], BAMBU_BEDS) === "A1" && printerFor(undefined, BAMBU_BEDS) === "X1 Carbon", "the printer for a design");

  if (process.argv.includes("--slice")) {
    const exe = process.env.BAMBU || "/Applications/BambuStudio.app/Contents/MacOS/BambuStudio", tmp = fs.mkdtempSync(path.join(os.tmpdir(), "fw_bambu_"));
    const one = async (printer) => {
      const n = printer.replace(/ /g, "_"), dir = path.join(tmp, n), small = BAMBU_BEDS[printer][0] < 250, q = make(small ? ["joiner_base", "hinges"] : names, v, printer); fs.mkdirSync(path.join(dir, "cfg"), { recursive: true });
      fs.writeFileSync(path.join(dir, "p.3mf"), new Uint8Array(await (await zipSmall(q.projects[0].files)).arrayBuffer()));
      const e = await new Promise((done) => execFile(exe, ["--datadir", path.join(dir, "cfg"), "--slice", "0", "--outputdir", dir, path.join(dir, "p.3mf")], { maxBuffer: 1e8 }, done));
      const g = q.plates.map((_, i) => { try { return fs.readFileSync(path.join(dir, `plate_${i + 1}.gcode`), "utf8"); } catch { return ""; } }), has = (t, x) => t.includes("; FEATURE: " + x);
      check(!e && g.every((t, i) => t && t.includes(`; spiral_mode = ${q.plates[i].vase ? 1 : 0}`) && has(t, "Skirt") && has(t, "Brim") === q.plates[i].vase), `Bambu Studio, ${printer}: ${e ? e.message.slice(-200) : "spiral mode, skirt or brim"}`);
      console.log(`sliced for the ${printer}: ${g.length} plates`);
    };
    const queue = Object.keys(BAMBU_BEDS); await Promise.all([0, 1, 2].map(async () => { while (queue.length) await one(queue.shift()); }));
    fs.rmSync(tmp, { recursive: true });
  }
}
console.log(bad ? `bambu check: ${bad} FAILED` : `bambu check: ok (${seen.size} part lists on ${Object.keys(BAMBU_BEDS).length - 1} printers)`);
process.exit(bad ? 1 : 0);
