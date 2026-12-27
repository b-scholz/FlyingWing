// Every combination the new-design wizard offers (src/wizard.js), evaluated on the JS engine: design errors and the
// report's failed checks (as the wizard's badges).
// usage: node test/wizard_combos.mjs [span ...] [--verbose]
import { readFiles } from "./engine_vs_native.mjs";
import { loadDesign } from "../src/scad/engine.js";
import { designFeatures, resolveConfig, combos, PRINTERS } from "../src/wizard.js";
import { designParams, generateDesign, airfoilCatalog } from "../src/model.js";

const REPORT_FAIL = /TOO TALL|DOES NOT FIT|TOO THIN|TOO SMALL|UNSTABLE|\bFAIL/;
const files = readFiles();
const catalog = airfoilCatalog(files);
const designs = Object.keys(files).filter((f) => f.startsWith("designs/") && !/\/_/.test(f) && !/_opt\b|optimi[sz]ed/.test(f));
const feats = designs.map((d) => designFeatures(files, d));
const args = process.argv.slice(2);
const verbose = args.includes("--verbose");
const spans = args.filter((a) => /^\d+$/.test(a)).map(Number);
const all = [...new Set(feats.map((f) => f.span))].filter((s) => !spans.length || spans.includes(s)).sort((a, b) => a - b);
let nErr = 0, nFail = 0, n = 0;
for (const span of all) {
  for (const c of combos(feats, span)) {
    const r = resolveConfig(feats, { ...c, bed: PRINTERS[0][1] });
    const params = designParams(files, r.base).params;
    const text = generateDesign({ name: "wizard", base: r.base, title: "", overrides: r.overrides, params, files, catalog });
    const path = "designs/_wizard.scad";
    let fails = [], err = null;
    try {
      const out = loadDesign({ ...files, [path]: text }, path, { part: '"none"' }).run();
      fails = out.echo.filter((l) => REPORT_FAIL.test(l)).map((l) => l.replace(/^ECHO: "?|"$/g, ""));
    } catch (e) { err = e.message; }
    n++;
    const tag = `${span} ${c.mission} ${c.motor ? "motor" : "glider"} ${c.stab} ${c.control}`;
    if (err) { nErr++; console.log(`ERROR ${tag} (base ${r.base}): ${err.slice(0, 300)}`); }
    else if (fails.length) { nFail++; console.log(`${fails.length} fail  ${tag} (base ${r.base.replace(/^designs\//, "")})`); if (verbose) for (const f of fails) console.log("      " + f.slice(0, 260)); }
    else console.log(`ok      ${tag} (base ${r.base.replace(/^designs\//, "")})`);
  }
}
console.log(`${n} combinations: ${n - nErr - nFail} pass, ${nFail} with failed checks, ${nErr} errors`);
process.exit(nErr ? 1 : 0);
