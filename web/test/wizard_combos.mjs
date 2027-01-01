// Every combination the new-design wizard offers (src/wizard.js), evaluated on the JS engine: the balance step (nose_ext,
// the glider's battery), design errors, the report's failed checks (the wizard's badges) and whether the optimiser has a
// feasible start (src/optimizer.js: battery in its bay, trim, stability).
// usage: node test/wizard_combos.mjs [span ...] [--verbose] [--jobs N] [--only regex] [--opt regex]
//   --only: the combinations whose tag ("1860 plain motor fin wing") matches; --opt: also run one round of the optimiser
//   (few candidates) on those that match
// exit 1 on a design error, a combination without a feasible start for the optimiser, or a failed check on a size all of
// whose combinations are meant to pass (PASS)
import { REPORT_FAIL } from "../src/checks.js";
import os from "os";
import { fork } from "child_process";
import { readFiles } from "./engine_vs_native.mjs";
import { loadDesign, NullBuilder } from "../src/scad/engine.js";
import { LAT_SNIPPET, lateral } from "../src/lateral.js";
import { designFeatures, templates, resolveConfig, combos, balance, BALANCE_VALUES, PRINTERS } from "../src/wizard.js";
import { designParams, generateDesign, airfoilCatalog } from "../src/model.js";
import { DEFAULTS, snippet, optimize, startState, stateOverrides } from "../src/optimizer.js";

class SkipReport extends NullBuilder { user(name, bg, fn) { if (name !== "report") fn(); } }
const args = process.argv.slice(2);
const opt = (n) => { const i = args.indexOf(n); return i < 0 ? undefined : args.splice(i, 2)[1]; };
const jobs = +(opt("--jobs") ?? Math.max(1, Math.min(8, os.cpus().length - 2)));
const PASS = /./;                    // every combination on the repository designs' own spans: controls, stability, drive, hinge seats
const optRe = opt("--opt"), only = new RegExp(opt("--only") ?? "");
const tag = (c) => `${c.span} ${c.mission} ${c.motor ? "motor" : "glider"} ${c.stab} ${c.control}`;
const verbose = args.includes("--verbose");
const spans = args.filter((a) => /^\d+$/.test(a)).map(Number);

const files = readFiles();
for (const f of Object.keys(files)) if (/\/_/.test(f)) delete files[f];
const catalog = airfoilCatalog(files);
const designs = templates(files, Object.keys(files).filter((f) => f.startsWith("designs/")));
const feats = designs.map((d) => designFeatures(files, d));
// (any span in the wizard's range; default: the repository designs' own, and 580 mm, the smallest of them, which is no template)
const all = (spans.length ? spans : [...new Set([580, ...feats.map((f) => f.span)])]).sort((a, b) => a - b)
  .flatMap((s) => combos(feats, s, PRINTERS[0][1])).filter((c) => only.test(tag(c)));

async function one(c) {
  const r = resolveConfig(feats, { ...c, bed: PRINTERS[0][1] });
  const params = designParams(files, r.base).params;
  const design = (ov) => generateDesign({ name: "wizard", base: r.base, title: "", overrides: ov, params, files, catalog });
  const path = "designs/_wizard.scad";
  const run = (text, gb) => loadDesign({ ...files, [path]: text }, path, { part: '"none"' }).run({}, gb);
  const res = { tag: tag(c), base: r.base.replace(/^designs\/|\.scad$/g, "") };
  try {
    const b = await balance(r, c.motor, async (base, ov) => {
      const out = run(`${design(ov)}\n${LAT_SNIPPET}`);
      const unknown = out.warnings.find((w) => /unknown (function|variable|module)/.test(w));
      if (unknown) throw new Error(unknown);
      const lat = lateral(out.G.LAT_TXT);
      return { np: lat.NP, cg0: lat.CG0, fails: out.echo.filter((l) => REPORT_FAIL.test(l)).map((l) => l.replace(/^ECHO: "?|"$/g, "")), values: Object.fromEntries(BALANCE_VALUES.map((n) => [n, out.G[n]])) };
    });
    Object.assign(res, { fails: b.fails, notes: b.notes });
    const full = optRe !== undefined && new RegExp(optRe).test(tag(c));
    const o = { ...DEFAULTS, rounds: full ? 1 : 0, twist: full ? "load" : "prandtl" };
    const value = (n) => b.overrides[n] ?? params.find((p) => p.name === n)?.expr;
    const snip = snippet(o), log = [];
    const q = await optimize({ start: startState(value, o), cand: { af: full ? ["MH60", "MH45", "HS522", "EH2010"].filter((n) => catalog[n]) : [], sweeps: full ? [12, 15, 18, 20] : [], washouts: [], shapes: [], extra: {} },
      o, evalState: async (s) => run(design({ ...b.overrides, ...stateOverrides(s) }) + "\n" + snip, new SkipReport()).G.__opt,
      log: (l) => log.push(l), progress() {}, stopped: () => false });
    res.opt = { ok: q.res.s > 0, why: q.res.why, ld0: q.history[0].res.s, ld: q.res.s, sm: q.res.r?.sm, nose: q.best.nose, log };
  } catch (e) { res.err = String(e.message || e); }
  return res;
}

if (process.send) {                      // a worker: combination numbers in, results out
  process.on("message", async (i) => { process.send({ i, r: await one(all[i]) }); });
} else {
  const out = new Array(all.length);
  let next = 0;
  await Promise.all(Array.from({ length: Math.min(jobs, all.length) }, () => new Promise((resolve, reject) => {
    const w = fork(new URL(import.meta.url).pathname, process.argv.slice(2));
    const feed = () => { if (next < all.length) w.send(next++); else { w.kill(); resolve(); } };
    w.on("message", (m) => { out[m.i] = m.r; feed(); });
    w.on("error", reject);
    w.on("exit", (code) => { if (code) reject(new Error(`worker ended (${code})`)); });
    feed();
  })));
  let nErr = 0, nFail = 0, nOpt = 0, nMust = 0;
  for (const r of out) {
    if (r.err) { nErr++; console.log(`ERROR   ${r.tag} (base ${r.base}): ${r.err.slice(0, 300)}`); continue; }
    if (r.fails.length) { nFail++; if (PASS.test(r.tag)) { nMust++; console.log(`MUST PASS: ${r.tag}: ${r.fails[0].slice(0, 200)}`); } }
    if (!r.opt.ok) nOpt++;
    console.log(`${r.fails.length ? `${r.fails.length} fail ` : "ok     "} ${r.tag} (base ${r.base}); optimiser: ${r.opt.ok ? `L/D ${r.opt.ld0.toFixed(2)}${r.opt.ld > r.opt.ld0 ? ` -> ${r.opt.ld.toFixed(2)}` : ""} at SM ${r.opt.sm.toFixed(0)} %` : `INFEASIBLE START: ${r.opt.why}`}${r.opt.nose ? `, nose +${r.opt.nose} mm` : ""}`);
    if (verbose) for (const f of [...r.notes, ...r.fails, ...r.opt.log]) console.log("      " + f.slice(0, 700));
  }
  console.log(`${out.length} combinations: ${out.length - nErr - nFail} pass, ${nFail} with failed checks, ${nErr} errors; optimiser: ${out.length - nErr - nOpt} with a feasible start, ${nOpt} without`);
  process.exit(nErr || nOpt || nMust ? 1 : 0);
}
