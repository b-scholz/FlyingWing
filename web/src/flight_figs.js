// =====================================================================
//  The flight and load estimates (flight.js) as pictures: the Summary tab and the report
// =====================================================================
//  circleFig(D, p, E, W), windFig(p, W), enduranceFig(E, W), weightFig(D, p, W), rangeFig(D, E, W), loadsFig(E, W),
//  servoFig(E, W), changeFig(E, W); E: estimates(D, p, ...). Display lists as those of dashboard.js.
// =====================================================================
import { Fig, Axes, mix, C1, C2, C3 } from "./report_charts.js";
import { bar, head, width, minus, max, INK, INK2, MUTED, GRID, SURF, LEVELS } from "./dashboard.js";
import { fx, sg, g, battName } from "./report_data.js";
import { ASSUME, toFly, atWeight } from "./flight.js";

const steps = (a, b, n) => Array.from({ length: n + 1 }, (_, i) => a + (b - a) * i / n);
// hover strips over a plot: tip(x value) -> text or null
function strips(f, a, tip, K = 40) {
  const [x, y, w, h] = a.box, [v0, v1] = a.xlim;
  for (let k = 0; k < K; k++) { const t = tip(v0 + (k + 0.5) / K * (v1 - v0)); if (t) f.hit(x + k * w / K, y, w / K, h, t); }
}
// a legend line above the plot: [[text, color, dash]]
function keys(f, y, items) {
  let x = 8;
  for (const [s, c, dash] of items) { f.line([[x, y - 3], [x + 16, y - 3]], { color: c, w: 2, dash }); f.text(x + 21, y, s, { size: 9 }); x += 34 + width(s, 9); }
}
const inside = (x, s, W, size = 9.5) => Math.max(34 + width(s, size) / 2, Math.min(W - 6 - width(s, size) / 2, x));

export function circleFig(D, p, E, W = 396) {
  const C = E.circling, r1 = Math.max(60, Math.ceil(C.rmin * 4 / 10) * 10), R = steps(C.rmin * 1.01, r1, 90), Q = R.map((r) => C.at(r)), ok = Q.map((q, i) => [R[i], q]).filter((q) => q[1]);
  const deep = Math.min(max(ok.map((q) => q[1].sink)), C.at(r1).sink * 3), f = new Fig(W, 214);
  head(f, "Circling", "least sink rate over the turn radius, and the bank angle for it");
  const a = new Axes(f, [32, 52, W - 46, 122], { xlim: [0, r1], ylim: [-deep * 1.08, 0], xlabel: "turn radius (m)", nx: 6, ny: 4, tick: 8.5 }); a.frame();
  f.text(8, 43, "vertical speed (m/s)", { size: 8.5, color: MUTED });
  a.plot(ok.map((q) => q[0]), ok.map((q) => -q[1].sink), { color: C1 });
  for (const b of [10, 15, 20, 30, 45]) {
    const q = ok.find((r) => r[1].bank <= b); if (!q || q[1].bank < b - 2 || q[1].sink > deep || q[0] > r1 * 0.95) continue;
    f.dot(a.X(q[0]), a.Y(-q[1].sink), 4, C1, SURF, 2); f.text(a.X(q[0]) + 3, a.Y(-q[1].sink) + 15, `${b}°`, { size: 9.5, color: INK });
  }
  strips(f, a, (r) => { const q = C.at(r); return q && `radius ${fx(r)} m\nbank ${fx(q.bank)}°, ${fx(q.V, 1)} m/s\nsink ${fx(q.sink, 2)} m/s\na full circle in ${fx(2 * Math.PI * r / q.V, 1)} s`; });
  return f;
}

export function windFig(p, W = 396) {
  const ws = steps(-5, 10, 60), still = ws.map((w) => Math.max(0, toFly(p, w).glide * 100)), sinks = ws.map((w) => Math.max(0, toFly(p, w, 1).glide * 100)), f = new Fig(W, 214);
  head(f, "Wind", "distance over ground from 100 m of height, at the best speed for it");
  const a = new Axes(f, [38, 56, W - 52, 118], { xlim: [-5, 10], ylim: [0, max(still) * 1.06], xlabel: "← tailwind (m/s)   headwind →", nx: 6, ny: 4, tick: 8.5 }); a.frame();
  keys(f, 43, [["still air (m)", C1], ["air sinking at 1 m/s", C2]]);
  a.plot(ws, sinks, { color: C2 }); a.plot(ws, still, { color: C1 });
  strips(f, a, (w) => { const s = toFly(p, w), t = toFly(p, w, 1); return `${fx(Math.abs(w), 1)} m/s ${w < 0 ? "tailwind" : "headwind"}\nstill air: fly ${fx(s.V, 1)} m/s, ${fx(Math.max(0, s.glide) * 100)} m\nsinking air: fly ${fx(t.V, 1)} m/s, ${fx(Math.max(0, t.glide) * 100)} m`; }, 30);
  return f;
}

export function enduranceFig(E, W = 396) {
  const e = E.endurance; if (!e) return null;
  const f = new Fig(W, 326), n = e.V.length, xl = [e.V[0], e.V[n - 1]];
  head(f, "Flight time and distance", `level flight, ${fx(e.pack.cells)}S ${fx(e.pack.cap)} mAh${e.pack.known ? "" : " (from its weight)"}, ${fx(ASSUME.eta * 100)} % drive efficiency assumed`);
  const one = (y, ys, at, label, name) => {
    const a = new Axes(f, [34, y, W - 48, 96], { xlim: xl, ylim: [0, max(ys) * 1.22], xlabel: "airspeed (m/s)", nx: 6, ny: 4, tick: 8.5 }); a.frame();
    f.text(8, y - 7, name, { size: 8.5, color: MUTED }); a.plot(e.V, ys, { color: C1 });
    f.dot(a.X(at.V), a.Y(max(ys)), 4.5, C1, SURF, 2); const s = `${label} at ${fx(at.V, 1)} m/s`; f.text(inside(a.X(at.V), s, W), a.Y(max(ys)) - 9, s, { size: 9.5, color: INK, bold: true, anchor: "middle" });
    strips(f, a, (v) => { const i = Math.round((v - xl[0]) / (xl[1] - xl[0]) * (n - 1)); return `${fx(e.V[i], 1)} m/s\n${fx(e.min[i])} min\n${fx(e.km[i])} km\n${fx(e.P[i])} W from the battery`; });
  };
  one(50, e.min, e.time, `${fx(e.time.min)} min`, "flight time (min)"); one(194, e.km, e.range, `${fx(e.range.km)} km`, "distance in still air (km)");
  return f;
}

export function weightFig(D, p, W = 396) {
  const m0 = D.sc.AUW, ms = steps(m0 * 0.8, m0 * 1.5, 28), q = ms.map((m) => atWeight(D, p, m)), top = p.motor && isFinite(p.vmax), f = new Fig(W, 214);
  head(f, "Take-off weight", "what another battery, payload or ballast does to the airspeeds (m/s)");
  const ys = [...q.map((r) => r.glide), ...(top ? q.map((r) => r.top).filter(isFinite) : [])];
  const a = new Axes(f, [32, 56, W - 46, 118], { xlim: [ms[0], ms[28]], ylim: [0, max(ys) * 1.1], xlabel: "all-up weight (g)", nx: 6, ny: 5, tick: 8.5 }); a.frame();
  keys(f, 43, [...(top ? [["top speed", C3]] : []), ["best glide", C1], ["stall", C2]]);
  a.vline(m0, { color: INK2, w: 1.2, dash: [4, 2] }); f.text(a.X(m0) + 4, 56 + 118 - 5, `now ${fx(m0)} g`, { size: 9 });
  if (top) { const t = q.filter((r) => isFinite(r.top)); a.plot(t.map((r) => r.grams), t.map((r) => r.top), { color: C3 }); }
  a.plot(ms, q.map((r) => r.glide), { color: C1 }); a.plot(ms, q.map((r) => r.stall), { color: C2 });
  strips(f, a, (m) => { const r = atWeight(D, p, m); return `${fx(m)} g (${sg((m / m0 - 1) * 100, 0)} %), ${fx(r.loading, 1)} g/dm²\nstall ${fx(r.stall, 1)} m/s\nminimum sink ${fx(r.sink, 2)} m/s\nbest glide at ${fx(r.glide, 1)} m/s` + (p.motor ? `\ntop speed ${isFinite(r.top) ? fx(r.top, 1) : "–"} m/s, climb ${fx(r.climb, 1)} m/s` : ""); }, 28);
  return f;
}

export function rangeFig(D, E, W = 396) {
  const sc = D.sc, B = E.balance, pad = Math.max(12, (sc.BAY1 - sc.BAY0) * 0.25), x0 = Math.min(sc.BAY0, sc.X_BATT) - pad, x1 = Math.max(sc.BAY1, sc.X_BATT) + pad, xs = [x0, x1], ym = xs.map((x) => B.row(x).sm);
  const lo = Math.min(0, ...ym), hi = Math.max(20, max(ym), B.front.sm + 3), f = new Fig(W, 236);
  const what = battName(sc); head(f, `Moving the ${what}`, `static margin (%) over the ${what}'s position`);
  const a = new Axes(f, [32, 42, W - 46, 152], { xlim: [x0, x1], ylim: [lo, Math.min(35, hi)], xlabel: `${what} centre X (mm, aft +)`, nx: 6, ny: 6, tick: 8.5 });
  const [bx, by, bw, bh] = a.box, y = (m) => Math.max(by, Math.min(by + bh, a.Y(m))), yr = y(B.rear.sm), yf = y(B.frontOpen ? 99 : B.front.sm);
  f.rect(bx, yf, bw, yr - yf, mix(LEVELS.ok, 0.12)); a.frame();
  f.rect(a.X(sc.BAY0), by + bh - 5, a.X(sc.BAY1) - a.X(sc.BAY0), 5, mix(MUTED, 0.6)); f.text((a.X(sc.BAY0) + a.X(sc.BAY1)) / 2, by + bh - 9, sc.free && !sc.motor ? "ballast bay" : "battery bay", { size: 9, anchor: "middle" });
  f.line([[bx, yr], [bx + bw, yr]], { color: INK2, w: 1, dash: [4, 2] }); f.text(bx + bw - 4, yr + 11, `rear limit ${fx(B.rear.sm)} %`, { size: 9, anchor: "end" });
  if (!B.frontOpen) { f.line([[bx, yf], [bx + bw, yf]], { color: INK2, w: 1, dash: [4, 2] }); f.text(bx + bw - 4, yf + 11, `front limit ${fx(B.front.sm)} %`, { size: 9, anchor: "end" }); }
  a.plot(xs, ym, { color: C1 }); f.dot(a.X(B.built.x), y(B.built.sm), 5, INK, SURF, 2);
  const s = `${B.ahead || B.behind ? "! " : ""}as built ${minus(fx(B.built.sm, 1))} %${B.ahead ? ": nose-heavy" : B.behind ? ": tail-heavy" : ""}`; const fits = a.X(B.built.x) + 13 + width(s, 9.5) < bx + bw; f.text(fits ? a.X(B.built.x) + 9 : bx + bw - 4 - width(s, 9.5), fits ? y(B.built.sm) - 7 : by + 11, s, { size: 9.5, color: B.behind ? LEVELS.fail : B.ahead ? LEVELS.warn : INK, bold: true });
  strips(f, a, (x) => { const r = B.row(x); return `${what} at X ${fx(x)} mm${r.inBay ? "" : " (outside the bay)"}\nCG X ${fx(r.cg, 1)} mm, margin ${fx(r.sm, 1)} %` + (B.free ? (isFinite(r.cl) ? `\nflies by itself at CL ${fx(r.cl, 2)}, ${fx(r.v, 1)} m/s, glide ratio ${fx(r.ld, 1)}` : "") : isFinite(r.trim) ? `\nelevon ${sg(r.trim, 1)}° at the design speed, ${sg(r.slow, 1)}° when slow\nglide ratio ${sg(r.ld - B.built.ld, 1)} against as built` : ""); });
  return f;
}

export function loadsFig(E, W = 396) {
  const L = E.loads, v1 = L.vd * 1.08, V = steps(0, v1, 90), g1 = 1 + L.dn(L.vd), g2 = 1 - L.dn(L.vd), f = new Fig(W, 250);
  head(f, "Load limits", `g over airspeed: +${g(ASSUME.nlim)} / −${g(ASSUME.nneg)} g allowed, and a sudden ${g(ASSUME.gust)} m/s gust`);
  const a = new Axes(f, [32, 56, W - 46, 154], { xlim: [0, v1], ylim: [Math.min(-ASSUME.nneg, g2) - 0.8, Math.max(ASSUME.nlim, g1) + 0.8], xlabel: "airspeed (m/s)", nx: 6, ny: 7, tick: 8.5 });
  const env = V.filter((v) => v <= L.vd).concat(L.vd);
  f.poly([...env.map((v) => a.pt([v, L.npos(v)])), ...[...env].reverse().map((v) => a.pt([v, L.nneg(v)]))], mix(C1, 0.12)); a.frame(); a.hline(0);
  keys(f, 43, [["the wing can pull / is allowed", C1], ["gust", C2, [4, 2]]]);
  a.plot(env, env.map(L.npos), { color: C1 }); a.plot(env, env.map(L.nneg), { color: C1 }); f.line([a.pt([L.vd, L.nneg(L.vd)]), a.pt([L.vd, L.npos(L.vd)])], { color: C1, w: 2 });
  for (const s of [1, -1]) a.plot([0, L.vd], [1, 1 + s * L.dn(L.vd)], { color: C2, w: 1.5, dash: [4, 2] });
  f.dot(a.X(L.va), a.Y(ASSUME.nlim), 4, C1, SURF, 2);
  [`above ${fx(L.va, 1)} m/s`, "pull gently"].forEach((s, i) => f.text(a.X(L.vd) - 6, a.Y(0) - 18 + i * 11, s, { size: 9, color: INK, anchor: "end" }));
  strips(f, a, (v) => (v > L.vd ? null : `${fx(v, 1)} m/s\nlargest pull ${sg(L.npos(v), 1)} g, push ${minus(fx(L.nneg(v), 1))} g\n${g(ASSUME.gust)} m/s gust: ${sg(1 + L.dn(v), 1)} / ${minus(sg(1 - L.dn(v), 1))} g`));
  return f;
}

export function servoFig(E, W = 396) {
  if (!E.servo) return null;
  const S = E.servo, s = S.worst, V = steps(0, ASSUME.vd, 50), top = Math.max(s.max, ASSUME.servo) * 1.12, f = new Fig(W, 214);
  head(f, "Servo torque", `N m the ${s.name}'s servo needs, ${g(ASSUME.torqueMargin)} × the hinge moment`);
  const a = new Axes(f, [38, 56, W - 52, 118], { xlim: [0, ASSUME.vd], ylim: [0, top], xlabel: "airspeed (m/s)", nx: 6, ny: 5, tick: 8.5 }); a.frame();
  keys(f, 43, [[`${g(S.thr)}° deflection`, C1], ["10°", C2]]);
  f.line([a.pt([0, ASSUME.servo]), a.pt([ASSUME.vd, ASSUME.servo])], { color: INK2, w: 1.2, dash: [4, 2] }); f.text(a.X(0) + 5, a.Y(ASSUME.servo) + 11, `assumed servo ${g(ASSUME.servo)} N m`, { size: 9 });
  a.plot(V, V.map((v) => s.need(v, 10)), { color: C2 }); a.plot(V, V.map((v) => s.need(v)), { color: C1 });
  strips(f, a, (v) => `${fx(v, 1)} m/s\n` + S.list.map((q) => `${q.name}: ${fx(q.need(v), 3)} N m at ${g(S.thr)}°, ${fx(q.need(v, 10), 3)} at 10°`).join("\n"), 25);
  return f;
}

// a -> b in its digits, the change as text, and what it is: "better", "worse", "" (neither, or unchanged)
export function change(r) {
  const s = (v) => (isFinite(v) ? minus(fx(v, r.digits)) : "–"), d = r.b - r.a, same = s(r.a) === s(r.b);
  const rel = r.unit === "%" ? NaN : d / Math.abs(r.a) * 100;
  return { a: s(r.a), b: s(r.b), same, rel, text: same ? "unchanged" : !isFinite(d) ? "" : isFinite(rel) && Math.abs(rel) < 1000 ? `${minus(sg(rel, Math.abs(rel) < 10 ? 1 : 0))} %` : `${minus(sg(d, r.digits))}${r.unit === "%" ? " points" : ""}`, verdict: same || !r.better || !isFinite(d) ? "" : d * r.better > 0 ? "better" : "worse" };
}
export function changeFig(E, W = 396) {
  if (!E.changes) return null;
  const rows = E.changes.map((r) => [r, change(r)]), rh = 19, y0 = 46, f = new Fig(W, y0 + rows.length * rh + 8), xb = W - 92, half = 30, m = Math.max(5, max(rows.map((r) => Math.min(100, Math.abs(r[1].rel) || 0))));
  head(f, "Against the starting design", `${E.base} → this design`);
  rows.forEach(([r, c], i) => {
    const y = y0 + (i + 0.5) * rh, l = Math.min(1, Math.abs(c.rel || 0) / m) * half;
    if (i) f.line([[8, y - rh / 2], [W - 8, y - rh / 2]], { color: GRID, w: 0.6 });
    f.text(8, y + 3.3, r.name, { size: 9.5 }); f.text(xb - half - 6, y + 3.3, `${c.a} → ${c.b}${r.unit ? " " + r.unit : ""}`, { size: 9.5, color: INK, anchor: "end" });
    if (!c.same && l > 0.3) c.rel > 0 ? bar(f, xb, y - 4, l, 8, C1) : f.rect(xb - l, y - 4, l, 8, C1);
    f.text(W - 8, y + 3.3, c.same ? "=" : c.text, { size: 9, color: c.same ? MUTED : INK, bold: !c.same, anchor: "end" });
    f.hit(0, y - rh / 2, W, rh, `${r.name}: ${c.a} → ${c.b} ${r.unit}\n${c.text}${c.verdict ? `, ${c.verdict}` : ""}`);
  });
  f.line([[xb, y0], [xb, y0 + rows.length * rh]], { color: "#c2c1bc", w: 1 });
  return f;
}
