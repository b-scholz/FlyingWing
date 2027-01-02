// =====================================================================
//  The repair wizard, 1: what the analysis finds wrong with a design, and the procedures that repair it (no page: also web/repair.mjs)
// =====================================================================
//  REPAIR_SNIPPET(reportScad)   appended to a design: everything the findings need from ONE run of the engine (about as long as the
//                               design report): RD_TXT (report_data.js), LAT_TXT (lateral.js), STR_TXT (structure.js)
//  measure(run)          run: { lines: the report's echo, RD_TXT, STR_TXT, lat: lateral(LAT_TXT), values: REPAIR_VALUES } -> m
//  findings(m)           [{ id, title, level: "fail" | "warn", value, need, why, miss, procedures: [{ id, name, what }], advice }]
//                        miss: how far off (1: one step of what matters); procedures: [] - nothing in the design file can repair it
//  repairDesign({...})   carries the chosen procedures out, one finding after the other; every candidate is a full analysis of the
//                        design, and only one that repairs its finding without causing another is taken
//  Limits: Dutch roll and spiral from MIL-F-8785C (as tools/avl_check.py), the lattice's error allowed for (DR_WARN: web/test/repair_check.mjs);
//  strength, flutter and hinges as structure.js, margins as flight.js. `dihedral` is no repair: it is a figure of the
//  estimate, the printed parts have none.
// =====================================================================
import { reportData, performance, fx } from "./report_data.js";
import { estimates, ASSUME } from "./flight.js";
import { gatherOwn, rodModel, surfaceLoads, utilisation, optimizeStructure, VREQ, DEFL, VTIP, SNIPPET } from "./structure.js";
import { LAT_SNIPPET } from "./lateral.js";
import { cleanLines, isFail, isWarn } from "./checks.js";
import { wider, balance as balanceDesign, BALANCE_VALUES, NP_TOL, npOff, FREE_TOL, freeOff } from "./wizard.js";

export const DR_GOAL = 0.08, DR_WARN = 0.07, DR_FAIL = 0.02;    // Dutch roll damping: level 1; what is reported (the lattice is within 0.01 of AVL); level 2
const SPIRAL = [12, 8], YAW_MIN = 0.003, ROLL_MIN = -0.02, ADVERSE = -0.055, STALL_ETA = 0.5, TRIM_MIN = 0, SM_MIN = 5, CLIMB = 1.5;
const V_LOW = 0.95 * VREQ, REV_LOW = 0.9 * VREQ, HINGE = 1.1;                          // (reported from here on: within that of the limit the estimate cannot tell)
export const REPAIR_VALUES = [...new Set([...BALANCE_VALUES, "np_shift", "span", "body_width", "cone_len", "fin", "fin_chord", "fin_h", "v_tail", "vt_chord", "vt_h", "vt_inc", "winglet", "winglet_h", "sweep", "washout", "load_shape", "dihedral", "root_thickness_scale", "tip_thickness_scale", "motor", "servo_place", "target_sm", "elevon_root", "flaperon", "cl_design", "CG_TGT", "trim_shift", "align_rod"])];
export const REPAIR_SNIPPET = (reportScad) => `${reportScad}\nRD_TXT = str(RD);\n${LAT_SNIPPET}\n${SNIPPET}`;

const subject = (l) => l.split(/[:(\d]/)[0].trim(), r2 = (x) => +x.toFixed(2);
const BALANCE = /^(stability|battery|pitch|free flight)/, OTHER = /^(stability|pitch|free flight)/;   // (OTHER: judged by rules of their own)
const worst = (m) => Math.max(0, ...m.hinges.map((h) => h.u));          // (free flying: no hinges)
//                           // (put right by the balance, the last step)

export function measure(run) {
  const lines = cleanLines(run.lines), D = reportData(run.RD_TXT, "design"), P = performance(D), E = estimates(D, P), X = gatherOwn(run.STR_TXT, D);
  const rods = rodModel(X), rod = { ...rods.check(rods.cur), rev: rods.reversal(rods.cur) }, depth = Math.max(...X.st.map((q) => q.tm / q.c)), hinges = X.surf.map((S) => ({ name: S.name, u: utilisation(X, S, S.hs.slice().sort((a, b) => a - b), surfaceLoads(X, S)) }));
  return { depth, lines, fails: lines.filter(isFail), warns: lines.filter(isWarn), D, P, E, rod, rodCur: rods.cur, free: run.values.servo_place === "none", hinges, lat: run.lat, v: run.values, sc: D.sc };
}

// ---------------------------------------------------------------- the procedures
// candidates(m) -> [overrides], the smallest change first; shape: the wing's planform changes (np_shift follows the lattice)
const F = [1.12, 1.25, 1.4, 1.6, 1.85, 2.15], FIN_MAX = 0.2, DEEP = 0.14;        // (a fin at most that share of the span high; the room inside the wing at the main rod at most that share of the chord)
const PROC = {
  finBigger: { name: "Larger fin", what: "scales the fin in height and chord",
    on: (m) => m.v.fin === true, candidates: (m) => F.filter((k) => k * m.v.fin_h <= FIN_MAX * m.v.span).map((k) => ({ fin_chord: `[${m.v.fin_chord.map((c) => Math.round(c * k)).join(", ")}]`, fin_h: String(Math.round(m.v.fin_h * k)) })) },
  finAdd: { name: "Add a centre fin", what: "one more printed part on the tail",
    on: (m) => m.v.fin !== true && m.v.v_tail !== true, candidates: (m) => [0.045, 0.06, 0.08, 0.1, 0.12].map((k) => ({ fin: "true", fin_chord: `[${Math.round(k * m.v.span)}, ${Math.round(0.475 * k * m.v.span)}]`, fin_h: String(Math.round(0.97 * k * m.v.span)) })) },
  vtailBigger: { name: "Larger V-tail", what: "scales its two panels in chord and length; also moves the neutral point, so the CG is set again", shape: true,
    on: (m) => m.v.v_tail === true, candidates: (m) => F.slice(0, 5).filter((k) => k * m.v.vt_h <= FIN_MAX * m.v.span).map((k) => ({ vt_chord: `[${m.v.vt_chord.map((c) => Math.round(c * k)).join(", ")}]`, vt_h: String(Math.round(m.v.vt_h * k)) })) },
  tailLonger: { name: "Longer tail", what: "the fin or V-tail further aft on a longer tail cone: more leverage for hardly any glide; the nose then grows to balance it", balanced: true,
    on: (m) => (m.v.fin === true || m.v.v_tail === true) && m.v.cone_len > 0, candidates: (m) => [0.04, 0.07, 0.1, 0.13, 0.16, 0.2].map((k) => ({ cone_len: String(Math.round(m.v.cone_len + k * m.v.span)) })) },
  wingletTaller: { name: "Taller winglets", what: "also moves the neutral point, so the CG is set again", shape: true,
    on: (m) => m.v.winglet === true, candidates: (m) => [1.2, 1.4, 1.65, 1.9].map((k) => ({ winglet_h: String(Math.round(m.v.winglet_h * k)) })) },
  wingletShorter: { name: "Shorter winglets", what: "less roll with sideslip; also moves the neutral point", shape: true,
    on: (m) => m.v.winglet === true && m.v.winglet_h > 25, candidates: (m) => [0.85, 0.7, 0.55].map((k) => ({ winglet_h: String(Math.round(m.v.winglet_h * k)) })) },
  sweepMore: { name: "More sweep", what: "moves the neutral point aft, so the balance is set again", shape: true,
    on: (m) => m.v.sweep < 28, candidates: (m) => [1, 2, 3, 4.5, 6].map((d) => ({ sweep: String(r2(m.v.sweep + d)) })) },
  sweepLess: { name: "Less sweep", what: "less roll with sideslip; moves the neutral point forward, so the balance is set again", shape: true,
    on: (m) => m.v.sweep > 9, candidates: (m) => [1, 2, 3.5, 5].map((d) => ({ sweep: String(r2(m.v.sweep - d)) })) },
  twistMore: { name: "More lift inboard", what: "more washout: the tips carry less",
    on: (m) => !m.free, candidates: (m) => (m.v.load_shape?.length ? [0.03, 0.06, 0.1, 0.15, 0.22, 0.3].filter((d) => m.v.load_shape[0] - d >= -0.42).map((d) => ({ load_shape: `[${[m.v.load_shape[0] - d, ...m.v.load_shape.slice(1)].map((x) => +x.toFixed(4)).join(", ")}]` }))
      : [1, 2, 3, 4.5, 6].map((d) => ({ washout: String(r2(m.v.washout + d)) }))) },
  thinnerPin: { name: "Thinner alignment pins", what: "the thickest pin the fuselage wall has room for at every joint",
    on: (m) => m.fails.some((l) => /^alignment rods/.test(l)), candidates: (m) => [2.5, 2, 1.5, 1].filter((d) => d < m.v.align_rod[0]).map((d) => ({ align_rod: `[${d}, ${m.v.align_rod[1]}]` })) },
  flatWing: { name: "Judge the wing as printed", what: "takes the dihedral out of the estimate", on: () => true, candidates: () => [{ dihedral: "0" }] },
  bodyWider: { name: "Wider fuselage", what: "room to bring the second fuselage servo in its cradle past the first; the span stays", balanced: true,
    on: (m) => m.v.servo_place === "fuselage" && m.fails.some((l) => /^fitting the second/.test(l)), candidates: (m) => [5, 10, 15, 20, 30].map((k) => wider(m.v, k)) },
  battery: { name: "Balance and fits", what: "battery position, nose length, rod ends, servo places", step: "balance", on: () => true },
  batteryAft: { name: "Battery further aft", what: "a smaller static margin that the elevons can still trim",
    on: (m) => !m.free, candidates: (m) => { const top = Math.floor(m.E.balance.front.sm * 2) / 2 - 0.5; return [top, top - 1].filter((s) => s >= 7).map((s) => ({ target_sm: String(s), battery_pos: '"target"' })); } },
  deeper: { name: "Deeper wing, stiffer rods", what: "thicker airfoils: the skin twists less and a thicker carbon tube fits inside; costs some glide and weight", step: "deeper",
    on: (m) => m.depth < DEEP, candidates: (m) => [1.1, 1.2, 1.3, 1.4, 1.5].filter((k) => k * m.depth <= DEEP).map((k) => ({ root_thickness_scale: String(r2(m.v.root_thickness_scale * k)), tip_thickness_scale: String(r2(m.v.tip_thickness_scale * k)) })) },
  rods: { name: "Other carbon rods", what: "the lightest rods in the catalogue that fit and hold", step: "rods", on: () => true },
  hinges: { name: "Move or add hinges", what: "new hinge places along the control surface", step: "hinges", on: () => true },
};

// ---------------------------------------------------------------- the findings, in the order they are repaired
// miss(m) > 0: something to repair. aim(m) > 0 while a candidate has not got there (default: miss)
const cnb = (m) => m.lat.CNB, over = (x) => (Number.isFinite(x) ? Math.max(0, x) : 1);
const RULES = [
  { id: "np", title: "Balanced on the wrong neutral point", procs: ["battery"], miss: (m) => over(Math.abs(npOff(m.lat.NP, m.v)) - NP_TOL), level: (m) => (Math.abs(npOff(m.lat.NP, m.v)) > 2 * NP_TOL ? "fail" : "warn"),
    value: (m) => `really ${fx(m.sc.SM_BUILT + npOff(m.lat.NP, m.v), 1)} % static margin, not ${fx(m.sc.SM_BUILT, 1)} %`, need: (m) => `the target, ${m.v.target_sm} %`, why: "np_shift belongs to a wing of another size, sweep or winglet: the balance point in the report is not the one this wing needs." },
  { id: "stall", title: "The wing tips stall first", procs: ["twistMore"], miss: (m) => over((m.sc.ETA_STALL - STALL_ETA) / 0.1), level: () => "warn",
    value: (m) => `the stall starts at ${fx(m.sc.ETA_STALL * 100)} % of the half span`, need: `inboard of ${STALL_ETA * 100} %`, why: "A tip stall drops a wing, and the elevons stop working just when they are needed." },
  { id: "adverse", title: "Strong adverse yaw", procs: ["twistMore", "finBigger"], miss: (m) => (m.free ? 0 : 1) * over((ADVERSE - m.sc.CN_ROLL) / 0.01), level: () => "warn",
    value: (m) => `yaw in a roll ${fx(m.sc.CN_ROLL, 4)}`, need: `at least ${ADVERSE}`, why: "The nose swings out of the turn when you roll in." },
  { id: "roll", title: "Too little roll stability", procs: ["sweepMore", "wingletTaller", "finBigger"], miss: (m) => over((m.lat.CLB - ROLL_MIN) / 0.01), level: (m) => (m.lat.CLB >= 0 ? "fail" : "warn"),
    value: (m) => `Cl_β ${fx(m.lat.CLB, 3)} /rad`, need: `below ${ROLL_MIN}`, why: "The wing does not level itself out of a sideslip." },
  { id: "trim", title: "Trims only with a lot of up-elevon", procs: ["twistMore", "sweepMore"], miss: (m) => (m.free ? 0 : 1) * over((TRIM_MIN - m.sc.SM_ZERO) / 3), level: (m) => (m.sc.SM_ZERO < 0 ? "fail" : "warn"),
    value: (m) => `it flies hands-off only at ${fx(m.sc.SM_ZERO, 1)} % static margin`, need: `at least ${TRIM_MIN} %`, why: "Without enough washout or reflex the wing pitches down at a stable balance point; the elevons must hold it up and lose lift." },
  { id: "yaw", title: "Too little yaw stability", procs: ["finBigger", "vtailBigger", "tailLonger", "finAdd", "wingletTaller", "sweepMore"], miss: (m) => over((YAW_MIN - cnb(m)) / 0.002), level: (m) => (cnb(m) <= 0 ? "fail" : "warn"),
    value: (m) => `Cn_β ${fx(cnb(m), 4)} /rad`, need: `at least ${YAW_MIN}`, why: "The nose does not turn back into the wind." },
  { id: "dutch", title: "Dutch roll poorly damped", procs: ["finBigger", "vtailBigger", "tailLonger", "finAdd", "wingletShorter", "sweepLess"], miss: (m) => over((DR_WARN - m.lat.zeta) / 0.01), aim: (m) => over((DR_GOAL - m.lat.zeta) / 0.01),
    level: (m) => (m.lat.zeta < DR_FAIL ? "fail" : "warn"), value: (m) => `damping ζ ${fx(m.lat.zeta, 3)}, ${fx(m.lat.T, 1)} s per swing`, need: `ζ of ${DR_GOAL}`, why: "After a gust the aircraft keeps wagging its tail and rocking its wings." },
  { id: "spiral", title: "Spiral dive builds up quickly", procs: ["sweepMore", "wingletTaller"], miss: (m) => over(12 / m.lat.t2 - 1), level: (m) => (m.lat.t2 < SPIRAL[1] ? "fail" : "warn"),
    value: (m) => `a bank doubles in ${fx(m.lat.t2, 0)} s`, need: `${SPIRAL[0]} s or longer`, why: "Left alone, a bank tightens before you notice." },
  { id: "dihedral", title: "Counts on dihedral the parts do not have", procs: ["flatWing"], miss: (m) => over(Math.abs(m.v.dihedral) - 0.01), level: () => "warn",
    value: (m) => `${m.v.dihedral}° assumed`, need: "0°", why: "The estimate assumes dihedral, but the printed wing is flat: its stability figures are too good." },
  { id: "reversal", title: "Roll control fades and reverses", procs: ["deeper"], miss: (m) => over(REV_LOW / m.rod.rev - 1) * 10, aim: (m) => over(VREQ / m.rod.rev - 1) * 10, level: (m) => (m.rod.rev < ASSUME.vd * 1.05 ? "fail" : "warn"),
    value: (m) => `reversal near ${fx(m.rod.rev)} m/s`, need: `above ${fx(VREQ)} m/s`, why: "At speed the elevons twist the wing instead of rolling the aircraft; beyond the reversal speed it rolls the wrong way." },
  { id: "rods", title: "Carbon rods too weak or too soft", procs: ["rods", "deeper"], miss: (m) => Math.max(over(m.rod.rods - 1) * 10, over(m.rod.shell - 1) * 10, over(m.rod.defl / DEFL - 1.02) * 5, over(V_LOW / m.rod.v - 1) * 10),
    level: (m) => (m.rod.rods > 1 || m.rod.v < ASSUME.vd ? "fail" : "warn"),
    value: (m) => [m.rod.rods > 1 && `rods at ${fx(m.rod.rods * 100)} % of their strength`, m.rod.shell > 1 && `skin beyond the rods at ${fx(m.rod.shell * 100)} %`, m.rod.v < V_LOW && `flutter near ${fx(m.rod.v)} m/s`, m.rod.defl > DEFL * 1.02 && `the tips bend ${fx(m.rod.defl, 1)} % of the half span`].filter(Boolean).join(", ") || `flutter near ${fx(m.rod.v)} m/s`,
    need: `flutter above ${fx(VREQ)} m/s, bending below ${DEFL} %`, why: "The wing bends, flutters or breaks at speeds the design should fly." },
  { id: "tip", title: "A landing on a wing tip may break the wing", procs: ["rods"], miss: (m) => over(VTIP / m.rod.vtip - 1.02) * 5, level: () => "warn",
    value: (m) => `holds up to ${fx(m.rod.vtip, 1)} m/s`, need: `${VTIP} m/s`, why: "The tip strikes first and the whole aircraft swings round it." },
  { id: "hinges", title: "Hinges overloaded", procs: ["hinges"], miss: (m) => over((worst(m) - HINGE) * 10), level: (m) => (worst(m) > 1.5 ? "fail" : "warn"),
    value: (m) => m.hinges.filter((h) => h.u > HINGE).map((h) => `${h.name} ${fx(h.u * 100)} %`).join(", ") || `at most ${fx(worst(m) * 100)} %`, need: "at most 100 % of what they hold", why: "At full speed the control surface sags against its gap, or a hinge tears out." },
  { id: "pitch", title: "Too little pitch stability", procs: ["battery"], miss: (m) => over(SM_MIN - m.sc.SM_BUILT), level: (m) => (m.sc.SM_BUILT < 2 ? "fail" : "warn"),
    value: (m) => `static margin ${fx(m.sc.SM_BUILT, 1)} %`, need: (m) => `at least ${SM_MIN} %, target ${m.v.target_sm} %`, why: "The balance point is too far back: the aircraft pitches up by itself." },
  { id: "nose", title: "Too nose-heavy", procs: ["batteryAft", "battery", "sweepLess"], miss: (m) => (m.E.balance.ahead ? Math.max(0.1, m.sc.SM_BUILT - m.E.balance.front.sm) : 0), level: (m) => (m.free ? "fail" : "warn"),
    value: (m) => `static margin ${fx(m.sc.SM_BUILT, 1)} %`, need: (m) => `at most ${fx(m.E.balance.front.sm, 1)} %`, why: (m) => (m.free ? "It flies too fast for its twist and dives." : "In slow flight the elevons have too little travel left to roll.") },
  { id: "free", title: "Does not fly by itself", procs: ["battery"], miss: (m) => (m.free ? m.fails.filter((l) => /^free flight/.test(l)).length + over(Math.abs(freeOff(m.lat.CG0, m.v)) - FREE_TOL) : 0), level: () => "fail",
    value: (m) => `${m.sc.CL_BUILT > 0.05 ? `it flies at CL ${fx(m.sc.CL_BUILT, 2)}` : "it finds no steady flight"} (design ${m.v.cl_design}), static margin ${fx(m.sc.SM_BUILT, 1)} %` + (Math.abs(freeOff(m.lat.CG0, m.v)) > FREE_TOL ? `; by the vortex lattice its CG belongs ${fx(Math.abs(m.lat.CG0 - m.v.CG_TGT))} mm further ${m.lat.CG0 > m.v.CG_TGT ? "aft" : "forward"}` : ""),
    need: (m) => `CL ${m.v.cl_design} with ${m.v.target_sm} %`, why: "Nothing trims a free-flying wing in the air: twist and centre of gravity must fit together, or it dives or stalls." },
  { id: "fits", title: "Parts that do not fit or print", procs: ["battery", "bodyWider", "thinnerPin"], miss: (m) => m.fails.filter((l) => !OTHER.test(l)).length + 0.5 * m.warns.length, level: (m) => (m.fails.some((l) => !OTHER.test(l)) ? "fail" : "warn"),
    value: (m) => { const l = [...m.fails.filter((x) => !OTHER.test(x)), ...m.warns]; return l.length ? [...new Set(l.map(subject))].join(", ") : "all fit"; }, need: "every check passes", why: "The design report lists clashes, parts larger than the printer or a battery outside its bay." },
  // what no change of the design file repairs
  { id: "servo", title: "Servos may be too weak", procs: [], miss: (m) => (!m.E.servo ? 0 : over((m.E.servo.worst.max / ASSUME.servo - 1) * 10)), level: () => "warn", value: (m) => `the ${m.E.servo.worst.name} needs ${fx(m.E.servo.worst.max, 2)} N m at ${ASSUME.vd} m/s`, need: `the ${ASSUME.servo} N m assumed`,
    why: "At high speed the servo cannot hold full travel.", advice: (m) => `Fit servos of at least ${fx(m.E.servo.worst.max * 10.2, 1)} kg cm, or use full travel only up to ${fx(m.E.servo.worst.vmax(ASSUME.servo))} m/s.` },
  { id: "climb", title: "Weak climb", procs: [], miss: (m) => (m.P.motor ? over(CLIMB - 0.1 - m.P.climb_max) : 0), level: () => "warn", value: (m) => `${fx(m.P.climb_max, 1)} m/s`, need: `${CLIMB} m/s`, why: "The motor barely lifts the aircraft.", advice: () => "Fit a stronger motor or a larger propeller, or save weight." },
];
// what is left to do by hand where no procedure gets there
const HAND = { np: "Set np_shift to the vortex lattice's value (make vlm).", stall: "Choose airfoils with more lift for the outer wing (Optimise › Quick), or a wider tip.", adverse: "Roll gently into turns, or let Optimise › Quick shape the lift.", roll: "Start again with more sweep or winglets.", yaw: "Start again with fin and winglets.",
  dutch: "It stays controllable, but keeps wagging in gusts: fly it in calm air, or let a flight controller damp the yaw and roll rates.", spiral: "Watch the bank angle, or use a stabilising flight controller.", trim: "Use airfoils with more reflex (Optimise › Quick).", reversal: "Keep the top speed well below the reversal speed, or choose a shorter span or more chord.", tip: "Land with level wings, on grass.", rods: "Fly slower than the flutter estimate, choose a shorter span or more chord, or ask Optimise › Thorough for rods checked with FEM.",
  hinges: "Use a stiffer TPU or wider hinges (expert settings hinge_slot, hinge_tpu), or keep the top speed down.", pitch: "Move equipment forward, or use a heavier battery.", free: "Change the sweep, or move equipment, until the washout and the weight in the bay can balance it.", nose: "Move equipment aft, or use a lighter battery.", fits: "Change the settings named in the check." };
const RULE = Object.fromEntries(RULES.map((r) => [r.id, r]));
const txt = (f, m) => (typeof f === "function" ? f(m) : f);

export const findings = (m) => RULES.map((r) => ({ r, miss: r.miss(m) })).filter((q) => q.miss > 0).map(({ r, miss }) => ({ id: r.id, title: r.title, level: r.level(m), value: r.value(m), need: txt(r.need, m), why: txt(r.why, m), miss, hand: HAND[r.id] ?? "",
  procedures: r.procs.filter((p) => PROC[p].on(m)).map((p) => ({ id: p, name: PROC[p].name, what: PROC[p].what })), advice: r.advice?.(m) ?? "", lines: r.id === "fits" ? [...m.fails.filter((l) => !OTHER.test(l)), ...m.warns] : [] }))
  .sort((a, b) => (a.level === "fail" ? 0 : 1) - (b.level === "fail" ? 0 : 1));

// the figures before and after: [name, unit, digits, before, after]
export const figures = (a, b) => [["Static margin", "%", 1, (m) => m.sc.SM_BUILT], ["Dutch roll damping ζ", "", 3, (m) => m.lat.zeta], ["Yaw stability Cn_β", "/rad", 4, cnb], ["Roll stability Cl_β", "/rad", 3, (m) => m.lat.CLB],
  ["Flutter speed (estimate)", "m/s", 0, (m) => m.rod.v], ["Roll reversal (estimate)", "m/s", 0, (m) => m.rod.rev], ["Tip landing it survives", "m/s", 1, (m) => m.rod.vtip], ["Hinge load", "%", 0, (m) => worst(m) * 100], ["Best glide ratio", "", 1, (m) => m.P.bestld], ["All-up weight", "g", 0, (m) => m.sc.AUW], ["Stall speed", "m/s", 1, (m) => m.P.v_stall],
  ["Failed design checks", "", 0, (m) => m.fails.length]].filter(([n]) => !(b.free && /reversal|Hinge/.test(n))).map(([n, u, d, f]) => [n, u, d, f(a), f(b)]);

// ---------------------------------------------------------------- carrying them out
const LATE = new Set(["rods", "tip", "hinges", "pitch", "nose", "free", "fits"]);              // (repaired after the shape: a change of shape may touch them)
const cost = (a, b) => (1 - b.P.bestld / a.P.bestld) + 0.5 * (b.sc.AUW / a.sc.AUW - 1);     // glide lost, weight gained
const FLIGHT = new Set(["reversal", "rods"]);                                  // (staying in one piece in the air goes before a landing on the tip)
// what a candidate n makes worse than m: another finding, or a design check that did not fail before
export function harm(m, n, id, late = true) {
  const had = new Set(m.fails.map(subject)), out = n.fails.filter((l) => !had.has(subject(l)) && !BALANCE.test(l)).map((l) => `design check: ${subject(l)}`);
  for (const r of RULES) if (r.id !== id && r.id !== "fits" && r.procs.length && !(late && LATE.has(r.id)) && !(r.id === "tip" && FLIGHT.has(id)) && r.miss(n) > r.miss(m) + 0.15) out.push(RULE[r.id].title.toLowerCase());
  return out;
}
// host: analyse(ov) -> m; balance: { fuselageServos ..., evaluate(ov) -> { fails, values } }; structure: the functions of optimizeStructure
// choice: { finding id: procedure id, "auto" or "skip" }; ov0: the overrides to start from (added to the design's)
// -> { ov, before, after, steps: [{ id, title, done: "repaired" | "better" | "open", procedure, notes, tried }], left }
export async function repairDesign({ analyse, evaluate, structure, motor, fuselageServos }, { choice = {}, log = () => {}, stopped = () => false, start = null } = {}) {
  const before = start ?? await analyse({}); let m = before, ov = {};
  const steps = [], pick = (f) => choice[f.id] ?? "auto";
  const same = (o) => Object.entries(o).every(([k, x]) => ov[k] === x);
  // a planform change moves the neutral point: np_shift by as much as the lattice's moved against the lifting line's
  const shaped = async (o) => { const n = await analyse({ ...ov, ...o }), d = (n.lat.NP - n.lat.NP_EFF) - (m.lat.NP - m.lat.NP_EFF); if (Math.abs(d) < 0.15) return { o, n }; const o2 = { ...o, np_shift: String(+(m.v.np_shift + d).toFixed(1)) }; return { o: o2, n: await analyse({ ...ov, ...o2 }) }; };
  // a longer tail moves the balance point: each length with its battery and nose set again (what it does for the damping, and costs, shows only then)
  const balanced = async (o) => {
    const b = await balanceDesign({ base: "", overrides: {}, notes: [], fuselageServos }, motor, (_, q) => evaluate({ ...ov, ...o, ...q }), false, 1.5), all = { ...o, ...b.overrides };
    return { o: all, n: await analyse({ ...ov, ...all }), notes: b.notes };
  };
  const search = async (f, id) => {                       // one procedure: its candidates, the smallest that gets there
    const p = PROC[id], r = RULE[f.id], aim = r.aim ?? r.miss, why = new Set();
    const got = await Promise.all(p.candidates(m).map((o) => (p.balanced ? balanced(o) : p.shape ? shaped(o) : analyse({ ...ov, ...o }).then((n) => ({ o, n }))).catch((e) => { why.add(/assert/i.test(e.message) ? "the parts cannot be built that way" : e.message.slice(0, 120)); return null; })));
    const fine = got.filter((g) => { if (!g) return false; const h = harm(m, g.n, f.id); h.forEach((t) => why.add(t)); return !h.length; });
    const there = fine.find((g) => aim(g.n) <= 0);
    if (there) return { ...there, id, full: true };
    const best = fine.filter((g) => aim(g.n) < aim(m) - Math.max(0.2, 0.25 * aim(m))).sort((a, b) => aim(a.n) - aim(b.n))[0];
    return best ? { ...best, id, full: r.miss(best.n) <= 0 } : { id, fail: [...why] };
  };
  // a deeper wing, each depth with the lightest rods that hold in it (the first depth where flutter, strength and roll control are all right)
  const deeper = async (f) => {
    const p = PROC.deeper, r = RULE[f.id], why = new Set(), miss = (n) => (RULE.reversal.aim(n) + RULE.rods.miss(n));
    const got = await Promise.all(p.candidates(m).map(async (o) => { try {
      const s = await optimizeStructure({ ov: { ...ov, ...o }, want: { rods: true, strict: true, tip: 0.8 * Math.min(VTIP, m.rod.vtip) }, stopped, ...structure }), add = { ...o, ...s.ov };
      return { o: add, n: await analyse({ ...ov, ...add }), notes: s.notes };
    } catch (e) { why.add(e.message.slice(0, 120)); return null; } }));
    const fine = got.filter((g) => { if (!g) return false; const h = harm(m, g.n, f.id); h.forEach((t) => why.add(t)); return !h.length; });
    const there = fine.find((g) => miss(g.n) <= 0); if (there) return { ...there, id: "deeper", full: true };
    const best = fine.filter((g) => miss(g.n) < miss(m) - 0.5).sort((a, b) => miss(a.n) - miss(b.n))[0];
    return best ? { ...best, id: "deeper", full: r.miss(best.n) <= 0 } : { id: "deeper", fail: [...why] };
  };
  const special = async (f, id) => {                      // the balance and the structure optimiser, on the design so far
    const kind = PROC[id].step, add = {}, notes = [];
    if (kind === "balance") {
      const b = await balanceDesign({ base: "", overrides: {}, notes: [], fuselageServos }, motor, (_, o) => evaluate({ ...ov, ...o }), false, f.id === "pitch" ? 0 : 1.5);
      Object.assign(add, b.overrides); notes.push(...b.notes);
    } else { const s = await optimizeStructure({ ov, want: { [kind]: true, strict: true }, stopped, ...structure }); Object.assign(add, s.ov); notes.push(...s.notes); }
    if (!Object.keys(add).length || same(add)) return { id, notes, fail: notes };
    const n = await analyse({ ...ov, ...add }), r = RULE[f.id], h = f.id === "np" ? [] : harm(m, n, f.id, false);   // (np: the other findings were judged at the wrong balance point)
    return !h.length && (r.miss(n) < r.miss(m) - 0.05) ? { id, o: add, n, notes, full: r.miss(n) <= 0 } : { id, notes, fail: h.length ? h : ["no better than before"] };
  };
  const done = new Set();
  for (let round = 0; round < 24 && !stopped(); round++) {
    // (by the order of RULES: the shape first, then rods and hinges, the balance last)
    const list = findings(m), f = RULES.map((r) => list.find((q) => q.id === r.id)).find((q) => q && q.procedures.length && pick(q) !== "skip" && !done.has(q.id));
    if (!f) break;
    done.add(f.id); log({ id: f.id, title: f.title, state: "busy" });
    const ids = pick(f) === "auto" ? f.procedures.map((p) => p.id) : [pick(f)], tried = [];
    const res = []; for (const id of ids) { if (stopped()) break; const x = id === "deeper" ? await deeper(f) : PROC[id].step ? await special(f, id) : await search(f, id); res.push(x); if (x.fail) tried.push(`${PROC[id].name}: ${x.fail.join("; ") || "does not get there"}`); }
    if (stopped()) break;
    const ok = res.filter((x) => x.o), full = ok.filter((x) => x.full), c = RULE[f.id], aim = c.aim ?? c.miss;
    const best = full.length ? full.sort((a, b) => cost(m, a.n) - cost(m, b.n))[0] : ok.sort((a, b) => aim(a.n) - aim(b.n))[0];
    const step = { id: f.id, title: f.title, from: f.value, need: f.need, tried, done: best ? (best.full ? "repaired" : "better") : "open" };
    if (best) { const old = m; ov = { ...ov, ...best.o }; m = best.n; Object.assign(step, { procedure: PROC[best.id].name, set: best.o, to: c.value(m), notes: best.notes ?? [], glide: m.P.bestld / old.P.bestld - 1, mass: m.sc.AUW - old.sc.AUW });
      if (!LATE.has(f.id)) for (const id of LATE) done.delete(id); }                 // (a new shape: rods, hinges and balance are looked at again)
    steps.push(step); log({ ...step, state: "done" });
  }
  // (a step that a later one undid: said as it is)
  const left = findings(m);
  for (const s of steps) if (s.done === "repaired" && left.some((f) => f.id === s.id)) s.done = "better";
  return { ov, before, after: m, steps, left, stopped: stopped() };
}
