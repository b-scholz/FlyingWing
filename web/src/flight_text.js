// =====================================================================
//  The report's section "Flight and load estimates" (Markdown), from flight.js; its pictures: flight_figs.js
// =====================================================================
import { fx, sg, g, table, battName } from "./report_data.js";
import { ASSUME as A, toFly, atWeight } from "./flight.js";
import { change, circleFig, windFig, enduranceFig, weightFig, rangeFig, loadsFig, servoFig, changeFig } from "./flight_figs.js";

const minus = (s) => String(s).replace(/^-/, "−");
const NAME = { circle: "sink rate over the turn radius", wind: "distance over ground in wind", endurance: "flight time and distance over airspeed", weight: "airspeeds over the all-up weight",
  range: "static margin over the position of the weight in the bay", loads: "load factor over airspeed", servo: "servo torque over airspeed", changes: "changes against the starting design" };
// the pictures by their names in the Markdown
export function flightFigs(D, p, E, W = 620) {
  const f = { "circle.png": circleFig(D, p, E, W), "wind.png": windFig(p, W), "endurance.png": enduranceFig(E, W), "weight.png": weightFig(D, p, W), "range.png": rangeFig(D, E, W), "loads.png": loadsFig(E, W), "servo.png": servoFig(E, W), "changes.png": changeFig(E, W) };
  return Object.fromEntries(Object.entries(f).filter((q) => q[1]));
}
export function flightMarkdown(D, p, E) {
  const sc = D.sc, md = [], pic = (k) => md.push(`![${NAME[k]}](${k}.png)`, ""), C = E.circling, B = E.balance, L = E.loads, S = E.servo, e = E.endurance;
  md.push("## Flight and load estimates", "",
    "Worked out from the trimmed polar, the lifting line's span loading and the masses. They show the size of things and what a change does; " +
    "they do not replace the full report (**Optimise**, **Thorough**) or careful first flights.", "");
  if (E.changes) {
    md.push("### Compared with the starting design", "", `Starting design: \`${E.base}\`.`, ""); pic("changes");
    md.push(table(["", "before", "now", "change", "effect"], E.changes.map((r) => { const c = change(r), u = r.unit ? ` ${r.unit}` : ""; return [r.name, c.a + u, c.b + u, c.text, c.verdict]; }), ["l", "r", "r", "r", "l"]), "");
  }

  // ---- circling
  const r30 = C.at(30);
  md.push("### Circling flight", ""); pic("circle");
  md.push(table(["bank (°)", "least sink (m/s)", "at radius (m)", "airspeed (m/s)", "stall in this turn (m/s)", "load (g)"], C.banks.map((b) => [b.bank, fx(b.sink, 2), fx(b.R), fx(b.V, 1), fx(b.vs, 1), fx(1 / Math.cos(b.bank * Math.PI / 180), 2)])), "",
    `*In a turn the wing carries the weight and pulls the aircraft round, so it flies faster, sinks more and stalls earlier.` + (r30 ? ` For circling at a radius of 30 m fly **${fx(r30.V, 1)} m/s at ${fx(r30.bank)}° bank**: it sinks ${fx(r30.sink, 2)} m/s, ` +
    `so the thermal has to rise faster than that.` : "") + ` Weak, wide thermals want a flat turn, narrow ones a steep one. The turns stay below ${fx(A.clUse * 100)} % of the lift at the stall, as a margin for gusts${sc.free ? "" : " and the raised elevons; the drag of the ailerons is left out"}.*`, "");

  // ---- wind
  md.push("### Wind and speed to fly", ""); pic("wind");
  const cell = (w, d) => { const q = toFly(p, w, d); return q.glide > 0 ? `${fx(q.V, 1)} m/s, ${fx(q.glide * 100)} m` : "no headway"; };
  md.push(table(["wind", "still air", "air sinking at 0.5 m/s", "air sinking at 1 m/s"], [["5 m/s tailwind", -5], ["none", 0], ["3 m/s headwind", 3], ["6 m/s headwind", 6], ["9 m/s headwind", 9]].map(([n, w]) => [n, cell(w, 0), cell(w, 0.5), cell(w, 1)])), "",
    `*Best airspeed and the distance over ground from 100 m of height, motor off. Best glide (${fx(p.v_bestld, 1)} m/s) is the right speed only in still air: fly faster into a headwind or through sinking air, slower with a tailwind. ` +
    `A wind as strong as your airspeed leaves no headway at all.*`, "");

  // ---- endurance
  if (e) {
    md.push("### Flight time and distance", ""); pic("endurance");
    md.push(table(["", "airspeed (m/s)", "power (W)", "time (min)", "distance (km)"], [["longest time", e.time], ["longest distance", e.range], ["design point", { V: p.v_cruise }]].filter((r) => r[1].V >= e.V[0] - 0.05 && r[1].V <= e.V[e.V.length - 1]).map(([n, q]) => {
      const i = e.V.reduce((k, v, j) => (Math.abs(v - q.V) < Math.abs(e.V[k] - q.V) ? j : k), 0); return [n, fx(e.V[i], 1), fx(e.P[i]), fx(e.min[i]), fx(e.km[i])]; })), "",
      `*Level flight in still air. Assumed: a ${fx(e.pack.cells)}S battery of ${fx(e.pack.cap)} mAh (${e.pack.known ? "named in the design file" : "estimated from its weight"}), ${fx(A.usable * 100)} % of it used, and ${fx(A.eta * 100)} % of its power turned into thrust by propeller, motor and ` +
      `speed controller. Climbs, video equipment and a badly matched propeller shorten it. \`make propulsion\` computes the drive itself.*`, "");
  }

  // ---- weight
  md.push("### Take-off weight", ""); pic("weight");
  md.push(table(["all-up weight", "wing loading (g/dm²)", "stall (m/s)", "least sink (m/s)", "best glide (m/s)", ...(p.motor ? ["top speed (m/s)", "climb (m/s)"] : [])],
    [0.9, 1, 1.1, 1.2, 1.3, 1.5].map((k) => { const q = atWeight(D, p, sc.AUW * k); return [k === 1 ? `**${fx(q.grams)} g (now)**` : `${fx(q.grams)} g (${minus(sg((k - 1) * 100, 0))} %)`, fx(q.loading, 1), fx(q.stall, 1), fx(q.sink, 2), fx(q.glide, 1), ...(p.motor ? [isFinite(q.top) ? fx(q.top, 1) : "–", fx(q.climb, 1)] : [])]; })), "",
    "*All speeds of the glide grow with the square root of the weight; the best glide ratio stays about the same, only at a higher speed. That is why ballast helps against wind and hurts in weak thermals. The centre of gravity must not move with the added weight.*", "");

  // ---- balance
  const what = battName(sc);
  if (B.free) {
    const cell = (v, d, u = "") => (isFinite(v) ? `${minus(fx(v, d))}${u}` : "–"), near = (x) => Math.abs(x - sc.X_BATT) < 1;
    const rows = [...(near(sc.BAY0) ? [] : [["front end of the bay", B.row(sc.BAY0)]]), ...(near(sc.BAY1) ? [] : [["rear end of the bay", B.row(sc.BAY1)]]), ["**as built**", B.built], ...(B.frontOpen ? [] : [["front limit", B.front]]), ["rear limit", B.rear]].sort((a, b) => a[1].x - b[1].x);
    md.push("### Position of the CG and what it flies at", ""); pic("range");
    md.push(table([what, "X (mm)", "in the bay", "CG X (mm)", "static margin", "flies at CL", "airspeed", "glide ratio"], rows.map(([n, r]) => [n, minus(fx(r.x)), r.inBay ? "yes" : "no", fx(r.cg, 1), `${fx(r.sm, 1)} %`, cell(r.cl, 2), cell(r.v, 1, " m/s"), cell(r.ld, 1)]), ["l", "r", "c", "r", "r", "r", "r", "r"]), "",
      `**Balance between CG X ${fx(B.frontOpen ? B.row(sc.BAY0).cg : B.front.cg)} and ${fx(B.rear.cg)} mm.** ` + (B.behind ? "As built the CG lies behind the rear limit: do not fly it like this." : B.ahead ? "As built the CG lies ahead of the front limit: it dives. Move the weight back." : "As built it lies inside.") + ` 10 mm of travel of the ${what} move the CG by ${fx(10 * B.perMm, 1)} mm.`, "",
      `*Nothing trims this wing in the air: it takes the CL at which its pitching moment is zero, and that depends on the CG. Trim it by hand launches over long grass: if it dives, move the ${what} a little back; if it stalls (nose up, slow, nose down again), a little forward. ` +
      `Rear limit: ${g(A.smAft)} % static margin, or 90 % of the stall's lift. Front limit: ${fx(A.ffCl[0] * 100)} % of the design CL.*`, "");
  } else {
  const el = (v) => (isFinite(v) ? `${minus(sg(v, 1))}°` : "–"), row = (n, r) => [n, minus(fx(r.x)), r.inBay ? "yes" : "no", fx(r.cg, 1), `${fx(r.sm, 1)} %`, el(r.trim), el(r.slow), isFinite(r.ld) ? (Math.abs(r.ld - B.built.ld) < 0.05 ? "0" : minus(sg(r.ld - B.built.ld, 1))) : "–"];
  const near = (x) => Math.abs(x - sc.X_BATT) < 1, at = near(sc.BAY0) ? " (front end of the bay)" : near(sc.BAY1) ? " (rear end of the bay)" : "";
  const rows = [...(near(sc.BAY0) ? [] : [["front end of the bay", B.row(sc.BAY0)]]), ...(near(sc.BAY1) ? [] : [["rear end of the bay", B.row(sc.BAY1)]]), [`**as built${at}**`, B.built], ...(B.frontOpen ? [] : [["front limit", B.front]]), ["rear limit", B.rear], ...(Math.abs(B.target.x - B.built.x) > 1 ? [["design target", B.target]] : [])].sort((a, b) => a[1].x - b[1].x);
  md.push("### Battery position and balance range", ""); pic("range");
  md.push(table(["battery", "X (mm)", "in the bay", "CG X (mm)", "static margin", "elevon, design speed", "elevon, slow flight", "change in glide ratio"], rows.map(([n, r]) => row(n, r)), ["l", "r", "c", "r", "r", "r", "r", "r"]), "",
    `**Balance between CG X ${fx(B.frontOpen ? B.row(sc.BAY0).cg : B.front.cg)} and ${fx(B.rear.cg)} mm.** ` + (B.behind ? "As built the CG lies behind the rear limit: do not fly it like this." : B.ahead ? "As built the CG lies ahead of the front limit: near the stall the raised elevons leave little travel for roll control. Land with some speed, or move the CG back." : "As built it lies inside.") + ` 10 mm of battery travel move the CG by ${fx(10 * B.perMm, 1)} mm.`, "",
    `*Rear limit: ${g(A.smAft)} % static margin. Front limit: at ${fx(A.clUse * 100)} % of the stall's lift the elevons still have ${fx(B.roll)}° of their ±${g(B.thr)}° left for rolling. Elevon: − is trailing edge up; change in glide ratio: against as built, at the design point. ` +
    `The elevon here works at ${fx(A.elevonEff * 100)} % of its ideal effect and the CG is measured from the design neutral point; the trim chart in section 4 is for an ideal elevon, so its angles differ.*`, "");
  }

  // ---- loads
  const w = L.worst, gu = 1 + L.dn(L.vd), gd = 1 - L.dn(L.vd);
  md.push("### Loads and spar strength", ""); pic("loads");
  md.push(table(["load case", "load (g)", "airspeed (m/s)", "bending moment at the root (N m)", "stress in the main rod (N/mm²)", "strength / stress"], L.cases.map((c) => [c.name, minus(sg(c.n, 1)), fx(c.V, 1), minus(fx(c.M, 2)), fx(c.sig), fx(c.factor, 1)])), "",
    `**The carbon rods alone hold the hardest case (${w.name}) with a factor of ${fx(w.factor, 1)}**; at least ${g(A.sf)} is wanted` + (w.factor < A.sf ? ": **too little, choose a stiffer rod.**" : ".") + " The aircraft as a whole carries less: glue joints, the spar joiner and the printed shell usually fail first. Only `make fem` checks those.", "",
    `*V_A = ${fx(L.va, 1)} m/s: below it the wing stalls before a full pull reaches +${g(A.nlim)} g; above it, pull gently. V_D = ${g(A.vd)} m/s is the design's assumed highest speed. A sudden ${g(A.gust)} m/s gust at V_D means ${sg(gu, 1)} / ${minus(sg(gd, 1))} g` +
    (gu > A.nlim || gd < -A.nneg ? `, more than allowed: in turbulence stay below ${fx(Math.min(L.vGust, L.vGustUp))} m/s.` : ", within the allowed range.") +
    ` The stress is that of both rods (${g(sc.main_d)} and ${g(sc.rear_d)} mm) bending together at the root, without any help from the shell; carbon rod: ${g(A.cfrpC)} N/mm² in compression.*`, "");

  // ---- servo
  if (!S) return md.join("\n");
  const kg = (t) => `${fx(t, 3)} N m (${fx(t * 10.197, 1)} kg·cm)`;
  md.push("### Servo torque", ""); pic("servo");
  md.push(table(["surface", "15 m/s", "20 m/s", "25 m/s", `full travel up to, with ${g(A.servo)} N m`], S.list.map((s) => [s.name, ...[15, 20, 25].map((v) => kg(s.need(v))), `${fx(s.vmax(A.servo))} m/s`])), "",
    `*Torque each servo needs for ${g(S.thr)}° of deflection, ${g(A.torqueMargin)} × the estimated hinge moment, with equally long servo and control-surface arms. **Choose a servo rated for at least ${kg(S.worst.max)}.** ` +
    `The design file names no servo rating: ${g(A.servo)} N m is the desktop tools' assumption, compare it with the data sheet of yours (${g(sc.servo_mass)} g each in the weight table).*`, "");
  return md.join("\n");
}
