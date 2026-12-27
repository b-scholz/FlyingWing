// Golden-value test: key figures of every design (geometry, mass, CG / neutral point, lifting line, stability, the
// report's checks), computed with the JS engine (web/src/scad, the same echo as desktop OpenSCAD, ~2 s a design)
// and compared with tests/golden/<design>.json. A change of lib/, a design or an airfoil that moves any of them
// fails the test; when the change is intended, regenerate and commit the files with the change:
//
//   node tests/golden.mjs [design ...]            compare (without names: every design in git) (make golden)
//   node tests/golden.mjs --update [design ...]   rewrite tests/golden/*.json (make golden-update)
//
// numbers: relative 2e-5 (the echo's 6 digits, engine and platform rounding), counts exact; exit 1 on a difference or a missing file.
import fs from "fs";
import path from "path";
import { spawnSync } from "child_process";
import { fileURLToPath, pathToFileURL } from "url";
import { loadDesign } from "../web/src/scad/engine.js";

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
const DIR = path.join(ROOT, "tests", "golden");
const REL = 2e-5;                // (the echo prints 6 significant digits: one unit in the last of them may flip)
const COUNT = /^(n_|report_|engine_)/;     // counts: exact
const REPORT_FAIL = /TOO [A-Z]+|DOES NOT FIT|TOUCHES|OVERLAPS|UNSTABLE|\bFAIL/;   // (as tools/check_parts.py)
const REPORT_WARN = /OUTSIDE/;

// the figures: [key, OpenSCAD expression] (evaluated after the design)
const FIGS = [
  ["span", "span"], ["bw", "bw"], ["sweep", "sweep"], ["root_chord", "root_chord"], ["area", "AREA"], ["mac", "MAC"],
  ["ar", "AR"], ["tip_twist", "twist(S) - twist(0)"],
  ["m_empty", "M_EMPTY"], ["auw", "AUW"], ["cg_built", "CG_BUILT"], ["cg_target", "CG_TGT"], ["np", "NP"],
  ["np_eff", "NP_EFF"], ["sm_built", "SM_BUILT"], ["v_cruise", "V_CRUISE"],
  ["cl_stall", "CL_STALL"], ["eta_stall", "ETA_STALL"], ["ll_e", "LL_E"], ["ll_a3", "LL_A[1]/LL_A[0]"],
  ["ld_design", "ld_trim(cl_design, CG_BUILT)"], ["trim_deg", "ll_trim(cl_design, CG_BUILT)[1]*180/PI"],
  ["clb", "ST_CLB_SW"], ["cnb", "ST_CNB"], ["cnr", "ST_CNR"], ["clr", "ST_CLR"],
  ["n_items", "len(ITEMS)"],
];

function readFiles() {
  const files = {};
  for (const d of ["lib", "designs", "airfoils"])
    for (const f of fs.readdirSync(path.join(ROOT, d))) if (f.endsWith(".scad")) files[`${d}/${f}`] = fs.readFileSync(path.join(ROOT, d, f), "utf8");
  return files;
}

export function figures(files, d) {
  const probe = `designs/_golden_${d}.scad`;           // (a virtual file next to the design: the same include paths)
  files[probe] = `include <${d}.scad>\npart = "none";\n` +
    `echo(str("GOLDEN ", [${FIGS.map(([k, e]) => `["${k}", ${e}]`).join(", ")}]));\n`;
  const out = loadDesign(files, probe, { part: '"none"' }).run();
  delete files[probe];
  const line = out.echo.find((l) => l.includes("GOLDEN "));
  if (!line) throw new Error(`${d}: no GOLDEN echo`);
  const g = Object.fromEntries(JSON.parse(line.replace(/^ECHO: "?GOLDEN /, "").replace(/"$/, "").replace(/\bnan\b|\binf\b|\bundef\b/g, "null")));
  const report = out.echo.filter((l) => !l.includes("GOLDEN ")).map((l) => l.replace(/^ECHO: /, "").replace(/"/g, ""));
  g.report_lines = report.length;
  g.report_fail = report.filter((l) => REPORT_FAIL.test(l)).length;
  g.report_warn = report.filter((l) => !REPORT_FAIL.test(l) && REPORT_WARN.test(l)).length;
  g.engine_warnings = out.warnings.filter((w) => !w.startsWith("begin is greater")).length;
  return g;
}

function close(k, a, b) {
  if (typeof a === "number" && typeof b === "number")
    return COUNT.test(k) ? a === b : Math.abs(a - b) <= REL*Math.max(Math.abs(a), Math.abs(b)) + 1e-9;
  return JSON.stringify(a) === JSON.stringify(b);
}

if (import.meta.url === pathToFileURL(process.argv[1]).href) {
  const args = process.argv.slice(2);
  const update = args.includes("--update");
  const names = args.filter((a) => !a.startsWith("--"));
  const all = fs.readdirSync(path.join(ROOT, "designs")).filter((f) => f.endsWith(".scad") && !f.startsWith("_")).map((f) => f.replace(".scad", ""));
  // without names: the supplied designs. Those that are not in git are the user's own (saved from the designer): no reference values
  const git = spawnSync("git", ["ls-files", "--others", "designs"], { cwd: ROOT }).stdout?.toString().split("\n") ?? [];
  const own = all.filter((d) => git.includes(`designs/${d}.scad`)), designs = names.length ? names : all.filter((d) => !own.includes(d));
  if (!names.length && own.length) console.log(`not in git, left out: ${own.join(", ")}`);
  const files = readFiles();
  fs.mkdirSync(DIR, { recursive: true });
  let bad = 0;
  for (const d of designs) {
    const t0 = performance.now();
    let g;
    try { g = figures(files, d); } catch (e) { console.log(`${d}: ERROR ${e.message}`); bad++; continue; }
    const file = path.join(DIR, `${d}.json`);
    const ms = (performance.now() - t0).toFixed(0);
    if (update) {
      fs.writeFileSync(file, JSON.stringify(g, null, 1) + "\n");
      console.log(`${d}: written (${Object.keys(g).length} values, ${ms} ms)`);
      continue;
    }
    if (!fs.existsSync(file)) { console.log(`${d}: no ${path.relative(ROOT, file)} (node tests/golden.mjs --update ${d})`); bad++; continue; }
    const ref = JSON.parse(fs.readFileSync(file, "utf8"));
    const keys = [...new Set([...Object.keys(ref), ...Object.keys(g)])];
    const diff = keys.filter((k) => !close(k, g[k], ref[k]));
    for (const k of diff) console.log(`  ${d} ${k}: ${JSON.stringify(g[k])}  (golden ${JSON.stringify(ref[k])})`);
    console.log(`${d}: ${diff.length ? `${diff.length} of ${keys.length} values differ` : `ok (${keys.length} values)`}, ${ms} ms`);
    bad += diff.length ? 1 : 0;
  }
  if (!update) console.log(bad ? `golden: ${bad} of ${designs.length} designs differ` : `golden: all ${designs.length} designs match`);
  process.exit(bad ? 1 : 0);
}
