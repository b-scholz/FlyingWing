// =====================================================================
//  The flight and load estimates (src/flight.js) against closed forms and against results of the desktop tools
// =====================================================================
//  Needs no VLM / FEM run: the reference numbers are those tools/flight_checks.py, fem_wing.py and propulsion.py gave for the
//  supplied designs. The estimates may differ from them by the tolerance named with each
//  (elevonEff and hingeEff in src/flight.js were set on these designs).
//  usage: node test/flight_check.mjs
// =====================================================================
import fs from "fs";
import path from "path";
import { loadDesign } from "../src/scad/engine.js";
import { reportData, performance } from "../src/report_data.js";
import { designChain } from "../src/model.js";
import { ASSUME, estimates, batteryPack, toFly, atWeight, rod, chDelta, compare } from "../src/flight.js";

const ROOT = path.resolve(path.dirname(new URL(import.meta.url).pathname), "../..");
const files = {};
for (const d of ["lib", "designs", "airfoils"]) for (const f of fs.readdirSync(path.join(ROOT, d))) if (f.endsWith(".scad")) files[`${d}/${f}`] = fs.readFileSync(path.join(ROOT, d, f), "utf8");
const snippet = fs.readFileSync(path.join(ROOT, "tools/report_data.scad"), "utf8");
let bad = 0, n = 0;
const near = (what, v, ref, tol) => { n++; if (!(Math.abs(v - ref) <= tol)) { bad++; console.log(`FAIL ${what}: ${v} (expected ${ref} ± ${tol})`); } };
const yes = (what, v) => { n++; if (!v) { bad++; console.log(`FAIL ${what}`); } };

// ---- closed forms
near("solid rod, I", rod(3, 1000).I, Math.PI * 81 / 64, 1e-9);
near("tube, mass", Math.PI / 4 * (144 - rod(12, 54).bore ** 2) * ASSUME.cfrpRho * 1000, 54, 1e-6);
near("hinge moment, flap = the whole chord (flat plate: 2 pi (1/4))", chDelta(0.9999), Math.PI / 2, 0.02);
const pack = (...t) => batteryPack(t, { battery_cells: 3, m_batt: 200 });
yes("battery: from its comment", pack("battery_mass = 200; // 3S 2400").cap === 2400 && pack("battery_mass = 200; // 3S 2400").known);
yes("battery: another mass, same comment", pack("battery_mass = 100; // 3S 1200", "battery_mass = 200; // 3S 1200").cap === 2400);
yes("battery: other cells, same comment", pack("battery_mass = 100; // 4S 900", "battery_mass = 200; // 4S 900").cap === 2400);
yes("battery: another mass, no comment", pack("battery_mass = 100; // 3S 1200", "battery_mass = 200;").cap === 2300);

// ---- the desktop tools' results: [gust g at 25 m/s, front limit (margin %), elevon torque N m, main rod N/mm2 at the ultimate V_A pull, endurance min, range km]
const REF = { wing1000_fin: [8.5, 19.2, 0.054, 116], wing2200_winglet_motor_sar: [5.0, 13.3, 0.140, 175, 64, 42], wing1000_fin_winglet_motor_fpv: [6.5, 14.3, 0.043, 293, 158, 101], wing2500_winglet_motor_flaperon: [5.9, 13.7, 0.199, 144, 118, 64] };
for (const [name, [gust, front, torque, stress, time, km]] of Object.entries(REF)) {
  const p = `designs/${name}.scad`, r = loadDesign({ ...files, [p]: `${files[p]}\n${snippet}\nRD_TXT = str(RD);\n` }, p, { part: '"none"' }).run();
  const D = reportData(r.G.RD_TXT, name), P = performance(D), E = estimates(D, P, { texts: designChain(files, p).map((q) => files[q]) }), t = (s) => `${name}: ${s}`;
  near(t("gust load"), 1 + E.loads.dn(25), gust, 0.15);
  // (the front limit and the torque may err to the safe side: a smaller margin allowed, more torque)
  const fl = E.balance.front.sm, q = E.servo.list[0].max;
  yes(t(`front CG limit ${fl.toFixed(1)} % against ${front} %`), fl > front - 2.6 && fl < front + 1.5); yes(t(`servo torque ${q.toFixed(3)} against ${torque}`), q > 0.9 * torque && q < 1.4 * torque);
  const s = E.loads.cases[0].sig * ASSUME.sf; yes(t(`rod stress ${s.toFixed(0)} against ${stress}`), s > 0.95 * stress && s < 1.6 * stress);
  if (time) { near(t("flight time"), E.endurance.time.min, time, 0.2 * time); near(t("distance"), E.endurance.range.km, km, 0.2 * km); } else yes(t("no endurance for a glider"), E.endurance === null);
  // consistency
  const b = E.balance.built; near(t("balance: margin as built"), b.sm, D.sc.SM_BUILT, 1e-3); near(t("balance: CG as built"), b.cg, D.sc.CG_BUILT, 1e-3);
  near(t("1 g stall on the V-n line"), E.loads.npos(P.v_stall), 1, 1e-9);
  near(t("root moment: all strips' lift is the weight"), D.tables.load.reduce((q, r2) => q + 2 * r2[3] * r2[2] * r2[1], 0) / D.sc.AREA / D.sc.cl_design, 1, 0.02);
  near(t("lift share per CL"), D.tables.load.reduce((q, r2) => q + 2 * r2[4] * r2[2] * r2[1], 0) / D.sc.AREA, 1, 0.02);
  near(t("still air: best glide"), toFly(P, 0).V, P.v_bestld, 1e-9);
  near(t("same weight, same numbers"), atWeight(D, P, D.sc.AUW).stall, P.v_stall, 1e-9);
  yes(t("wide circles sink like straight flight"), E.circling.at(500) && Math.abs(E.circling.at(500).sink - P.minsink) < 0.08 * P.minsink);
  yes(t("compared with itself: no change"), compare(D, P, D, P).every((q) => q.a === q.b));
}
console.log(bad ? `flight check: FAIL (${bad} of ${n})` : `flight check: ok (${n} checks)`);
process.exit(bad ? 1 : 0);
