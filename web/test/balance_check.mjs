// =====================================================================
//  The balance after an optimisation (src/wizard.js: balance; web/fix.mjs and the browser's optimiser run it): whatever the new sweep
//  did, the battery that gives the target static margin sits inside its bay in the fuselage
//    less sweep:  it must go forward -> the nose gets longer, the target stays
//    more sweep:  it must go aft -> an extension no longer needed is taken back, the target is what the aft end of the bay gives
//  usage: node test/balance_check.mjs [case number]
// =====================================================================
import { spawn } from "node:child_process";
import { readFiles } from "./engine_vs_native.mjs";
import { loadDesign } from "../src/scad/engine.js";
import { balance, BALANCE_VALUES } from "../src/wizard.js";
import { REPORT_FAIL } from "../src/checks.js";

const CASES = [["wing1000_fin", { sweep: 11 }, "longer"], ["wing1500_fin_motor", { sweep: 14.8 }, "longer"], ["wing1000_fin_motor_bodyservo", {}, "longer"],
  ["wing1000_fin", { sweep: 19 }, "target"], ["wing1860_fin_motor", { sweep: 19 }, "target"], ["wing1000_fin_winglet", { sweep: 14, nose_ext: 60 }, "shorter"]];
if (process.argv[2] === undefined) {
  const codes = await Promise.all(CASES.map((_, i) => new Promise((done) => spawn(process.execPath, [process.argv[1], String(i)], { stdio: "inherit" }).on("close", done))));
  const bad = codes.filter((c) => c !== 0).length;
  console.log(bad ? `balance check: FAIL (${bad} of ${CASES.length})` : `balance check: ok (${CASES.length} cases)`);
  process.exit(bad ? 1 : 0);
}
const [name, change, want] = CASES[+process.argv[2]], files = readFiles(), path = "designs/zz_balance.scad";
const run = (ov) => {
  const o = loadDesign({ ...files, [path]: `include <${name}.scad>\n${Object.entries({ ...change, ...ov }).map(([k, v]) => `${k} = ${v};`).join("\n")}\n` }, path, { part: '"none"' }).run({});
  return { fails: o.echo.filter((l) => REPORT_FAIL.test(l)), values: Object.fromEntries(BALANCE_VALUES.map((n) => [n, o.G[n]])), G: o.G };
};
const a = run({}), b = await balance({ base: `designs/${name}.scad`, overrides: {}, notes: [], fuselageServos: a.G.servo_place === "fuselage" }, a.G.motor, async (_, ov) => run(ov), false, 1.5);
const z = run(b.overrides).values, v = a.values, off = Math.max(z.BAY[0] - z.X_BATT_TGT, z.X_BATT_TGT - z.BAY[1]);
const ok = off <= 0.5 && z.SM_BUILT >= 6 && z.SM_BUILT <= 15 && b.fails.length <= a.fails.length &&
  (want === "longer" ? z.nose_ext > v.nose_ext && z.target_sm === v.target_sm : want === "shorter" ? z.nose_ext < v.nose_ext : z.target_sm > v.target_sm);
if (!ok) console.log(`FAIL ${name} ${JSON.stringify(change)} (${want}): battery ${off.toFixed(1)} mm outside its bay, margin ${z.SM_BUILT.toFixed(1)} / ${z.target_sm} %, nose_ext ${v.nose_ext} -> ${z.nose_ext}, ${b.notes}; ${b.fails}`);
process.exit(ok ? 0 : 1);
