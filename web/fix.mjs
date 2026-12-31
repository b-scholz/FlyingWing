#!/usr/bin/env node
// =====================================================================
//  Balance and fits of a design file: the wizard's repairs (src/wizard.js: balance) from the command line
// =====================================================================
//  usage: node web/fix.mjs designs/x.scad     -> last line: {"values": {parameter: expression}, "notes": [...], "fails": [failed checks]}
//  values: what to change in the design (nose_ext, rod ends, the wing servo's place ...); tools/pipeline.py writes them
// =====================================================================
import fs from "fs";
import path from "path";
import { fileURLToPath } from "url";
import { loadDesign } from "./src/scad/engine.js";
import { balance, BALANCE_VALUES } from "./src/wizard.js";
import { LAT_SNIPPET, lateral } from "./src/lateral.js";
import { REPORT_FAIL } from "./src/checks.js";

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
const name = path.basename(process.argv[2] || "");
const files = {};
for (const d of ["lib", "designs", "airfoils"])
  for (const f of fs.readdirSync(path.join(ROOT, d))) if (f.endsWith(".scad")) files[`${d}/${f}`] = fs.readFileSync(path.join(ROOT, d, f), "utf8");
if (!files[`designs/${name}`]) { console.error("usage: node web/fix.mjs designs/x.scad"); process.exit(2); }
const run = (ov) => loadDesign({ ...files, "designs/_fix.scad": `include <${name}>\n${Object.entries(ov).map(([k, v]) => `${k} = ${v};`).join("\n")}\n${LAT_SNIPPET}` },
  "designs/_fix.scad", { part: '"none"' }).run({});
const G = run({}).G;
const b = await balance({ base: `designs/${name}`, overrides: {}, notes: [], fuselageServos: G.servo_place === "fuselage" }, G.motor, async (_, ov) => {
  const o = run(ov);
  const lat = lateral(o.G.LAT_TXT);
  return { np: lat.NP, cg0: lat.CG0, fails: o.echo.filter((l) => REPORT_FAIL.test(l)).map((l) => l.replace(/^ECHO: "?|"$/g, "")), values: Object.fromEntries(BALANCE_VALUES.map((n) => [n, o.G[n]])) };
}, false, 1.5);
console.log(JSON.stringify({ values: b.overrides, notes: b.notes, fails: b.fails }));
