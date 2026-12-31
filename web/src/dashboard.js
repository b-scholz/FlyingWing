// =====================================================================
//  The key figures of a design as pictures: the Summary tab and the report's "At a glance"
// =====================================================================
//  Every figure is a display list (report_charts.js Fig) of a given width, so the Summary tab (narrow, with hover
//  texts), the HTML report and the PDF draw the same ones.
//  tiles(D, p), handling(D)            the numbers: [{label, value, unit, sub, level}], [{axis, verdict, level, value, note}]
//  balanceFig, marginFig, speedFig, polarFig, glideFig, stallFig, massFig (D[, p], W), printFitFig(D, lines, W)
//  glance(D, p)                        the report's first figure: tiles and charts on one sheet
//  D, p: reportData / performance (report_data.js). The CG figures use the design neutral point (lifting line + np_shift),
//  the one the static margin is measured from.
// =====================================================================
import { Fig, Axes, mix, C1, C2, C3 } from "./report_charts.js";
import { fx, g, battName } from "./report_data.js";
import { printFit } from "./checks.js";

export const INK = "#0b0b0b", INK2 = "#52514e", MUTED = "#8c8b86", GRID = "#e4e3df", SURF = "#fcfcfb";
export const LEVELS = { ok: "#188038", warn: "#a86200", fail: "#c5221f" };       // (text and marks on light surfaces)
export const max = (a) => a.reduce((m, v) => (v > m ? v : m), -Infinity), min = (a) => a.reduce((m, v) => (v < m ? v : m), Infinity);
export const minus = (s) => String(s).replace(/^-/, "−");
const npDesign = (sc) => sc.NP + (sc.np_shift || 0);
export const width = (s, size) => String(s).length * size * 0.53;                       // (about: the fonts differ)

// a horizontal bar, its data end rounded
export function bar(f, x, y, w, h, fill) {
  const r = Math.min(4, w, h / 2), a = [[x, y]];
  for (let k = 0; k <= 5; k++) { const t = Math.PI / 2 * (k / 5); a.push([x + w - r + r * Math.sin(t), y + r - r * Math.cos(t)]); }
  for (let k = 0; k <= 5; k++) { const t = Math.PI / 2 * (k / 5); a.push([x + w - r + r * Math.cos(t), y + h - r + r * Math.sin(t)]); }
  f.poly([...a, [x, y + h]], fill);
}
export const head = (f, title, sub) => { f.text(8, 15, title, { size: 11, bold: true, color: INK }); if (sub) f.text(8, 28, sub, { size: 9, color: MUTED }); };

// ---------------------------------------------------------------- numbers
const marginLevel = (sm) => (sm < 0 ? "fail" : sm < 5 ? "warn" : "ok");
export function tiles(D, p) {
  const sc = D.sc;
  return [
    { label: "All-up weight", value: fx(sc.AUW), unit: "g", sub: `${fx(sc.AUW / (sc.AREA / 1e4), 1)} g/dm² wing loading` },
    { label: "Glide ratio", value: fx(p.bestld, 1), unit: "", sub: `best, at ${fx(p.v_bestld, 1)} m/s` },
    ...(sc.free ? [{ label: "Flies by itself", value: fx(sc.CL_BUILT > 0.05 ? sc.V * Math.sqrt(sc.cl_design / sc.CL_BUILT) : NaN, 1), unit: "m/s", sub: `at CL ${fx(sc.CL_BUILT, 2)}` }] : []),
    { label: "Static margin", value: minus(fx(sc.SM_BUILT, 1)), unit: "%", sub: `target ${g(sc.target_sm)} %`, level: marginLevel(sc.SM_BUILT) },
    { label: "Stall speed", value: fx(p.v_stall, 1), unit: "m/s", sub: `at CL ${fx(sc.CL_STALL, 2)}` },
    { label: "Minimum sink", value: fx(p.minsink, 2), unit: "m/s", sub: `at ${fx(p.v_minsink, 1)} m/s` },
    ...(sc.free && !p.motor ? [] : [p.motor ? { label: "Top speed", value: isFinite(p.vmax) ? fx(p.vmax, 1) : "–", unit: "m/s", sub: "level, assumed motor" }
      : { label: "Design speed", value: fx(p.v_cruise, 1), unit: "m/s", sub: `at CL ${g(sc.cl_design)}` }]),
  ];
}
// the verdicts of lib/report.scad (pitch, roll, yaw, spiral, stall) with their numbers
export function handling(D) {
  const sc = D.sc, clb = sc.CLB_SW + sc.CLB_DH + sc.CLB_F, cnb = sc.CNB_W + sc.CNB_B + sc.CNB_F;
  return [
    { axis: "Pitch", ...(sc.SM_BUILT > 0 ? sc.SM_BUILT < 5 ? { verdict: "sensitive", level: "warn" } : { verdict: "stable", level: "ok" } : { verdict: "unstable", level: "fail" }), value: `margin ${fx(sc.SM_BUILT, 1)} %`, note: sc.SM_BUILT > 0 ? "CG ahead of the neutral point" : "CG behind the neutral point: do not fly" },
    { axis: "Roll", ...(clb < -0.03 ? { verdict: "stable", level: "ok" } : clb < 0 ? { verdict: "weakly stable", level: "warn" } : { verdict: "unstable", level: "fail" }), value: `Cl_β ${fx(clb, 4)} /rad`, note: clb < 0 ? "a sideslip lifts the leading wing" : "a sideslip rolls it further" },
    { axis: "Yaw", ...(cnb > 0.01 ? { verdict: "stable", level: "ok" } : cnb > 0 ? { verdict: "weakly stable", level: "warn" } : { verdict: "unstable", level: "fail" }), value: `Cn_β ${fx(cnb, 4)} /rad`, note: cnb > 0 ? "the nose turns back into the wind" : "the nose turns away from the wind" },
    ...(sc.free ? [] : [{ axis: "Turn entry", ...(sc.CN_ROLL > 0 ? { verdict: "proverse yaw", level: "ok" } : { verdict: "adverse yaw", level: "warn" }), value: `Cn ${fx(sc.CN_ROLL, 4)} /rad`, note: sc.CN_ROLL > 0 ? "the nose follows the roll" : "the nose first swings out of the turn" }]),
    { axis: "Spiral", ...(sc.SPIRAL > 0 ? { verdict: "stable", level: "ok" } : { verdict: "slowly divergent", level: "warn" }), value: `${fx(sc.SPIRAL * 1e6)}·10⁻⁶`, note: sc.SPIRAL > 0 ? "the wing levels itself" : sc.free ? "by this quick estimate a bank tightens slowly; the vortex lattice of the repair wizard is more precise and warns when it matters" : "a bank tightens slowly unless corrected" },
    { axis: "Stall", ...(sc.ETA_STALL < 0.5 ? { verdict: "inboard first", level: "ok" } : { verdict: "tip stall risk", level: "warn" }), value: `at ${fx(sc.ETA_STALL * 100)} % of the half span`, note: sc.ETA_STALL < 0.5 ? (sc.free ? "the nose drops, the wing recovers by itself" : "the elevons keep working") : "a wing may drop" },
  ];
}

// ---------------------------------------------------------------- balance: the centre section from above, nose to the left
export function balanceFig(D, W = 396) {
  const sc = D.sc, np = npDesign(sc), ym = sc.bw * 1.3, rows = [...D.body, ...D.wing.filter((r) => r[0] <= ym && r[0] > sc.bw)];
  const x0 = sc.X_NOSE, x1 = Math.max(...D.cone.map((r) => r[0]), sc.FIN_XTE || 0, ...rows.map((r) => r[2]));
  const s = Math.min((W - 24) / (x1 - x0), 78 / ym), ox = 12 + (W - 24 - s * (x1 - x0)) / 2, cy = 52 + ym * s, H = cy + ym * s + 40;
  const f = new Fig(W, H), X = (x) => ox + (x - x0) * s, Y = (y) => cy + y * s, body = mix(C1, 0.13), top = cy - ym * s, bot = cy + ym * s;
  head(f, "Balance", "from above, nose left; X in mm from the wing root's front");
  const all = [...rows].reverse().map((r) => [-r[0], r[1], r[2]]).concat(rows.map((r) => [r[0], r[1], r[2]]));
  f.poly([...all.map(([y, a]) => [X(a), Y(y)]), ...[...all].reverse().map(([y, , b]) => [X(b), Y(y)])], body);
  f.poly([...D.cone.map((r) => [X(r[0]), Y(-r[1])]), ...[...D.cone].reverse().map((r) => [X(r[0]), Y(r[1])])], body);
  if (sc.FIN_XLE) f.line([[X(sc.FIN_XLE), cy], [X(sc.FIN_XTE), cy]], { color: INK2, w: 2.5 });
  const bl = sc.batt_l || 60, bh = Math.min(sc.batt_w || 20, 2 * sc.bw) * s, bx0 = X(sc.BAY0 - bl / 2), bx1 = X(sc.BAY1 + bl / 2);
  f.rect(bx0, cy - bh / 2 - 2, bx1 - bx0, bh + 4, mix(MUTED, 0.3)); f.rect(X(sc.X_BATT - bl / 2), cy - bh / 2, bl * s, bh, C1);
  const label = (x, y, str, anchor) => f.text(Math.max(anchor === "end" ? width(str, 9.5) + 4 : 4, Math.min(W - (anchor === "start" ? width(str, 9.5) + 4 : 4), x)), y, str, { size: 9.5, color: INK, anchor });
  const what = battName(sc), bt = `${what} ${fx(sc.m_batt)} g at ${minus(fx(sc.X_BATT))}`, bw = width(bt, 9.5) / 2 + 4, bcx = Math.max(bw, X(sc.X_BATT));
  f.line([[X(sc.X_BATT), cy - bh / 2], [X(sc.X_BATT), top - 6]], { color: INK2, w: 0.8 }); f.text(bcx, top - 9, bt, { size: 9.5, color: INK, anchor: "middle" });
  const cg = X(sc.CG_BUILT), nx = X(np);
  f.line([[cg, cy], [cg, bot + 8]], { color: INK2, w: 0.8 }); f.line([[nx, cy], [nx, bot + 8]], { color: INK2, w: 0.8 });
  f.dot(cg, cy, 6, INK); f.poly([[cg, cy], [cg, cy - 4.4], [cg + 3.1, cy - 3.1], [cg + 4.4, cy]], SURF); f.poly([[cg, cy], [cg, cy + 4.4], [cg - 3.1, cy + 3.1], [cg - 4.4, cy]], SURF);
  f.dot(nx, cy, 5, C2);
  const back = np < sc.CG_BUILT;                       // unstable: the neutral point ahead of the CG
  label(cg + (back ? 2 : -2), bot + 19, `CG ${minus(fx(sc.CG_BUILT))}`, back ? "start" : "end"); label(nx + (back ? -2 : 2), bot + 19, `neutral point ${minus(fx(np))}`, back ? "end" : "start");
  f.rect(8, H - 14, 12, 7, mix(MUTED, 0.3)); f.text(24, H - 7.5, `room for the ${what}: its centre at X ${minus(fx(sc.BAY0))} … ${minus(fx(sc.BAY1))}`, { size: 9 });
  f.hit(bx0, cy - bh / 2 - 4, bx1 - bx0, bh + 8, `${what.charAt(0).toUpperCase() + what.slice(1)} ${fx(sc.m_batt)} g\ncentre at X ${fx(sc.X_BATT)} mm (bay ${fx(sc.BAY0)} … ${fx(sc.BAY1)})\nfor ${g(sc.target_sm)} % margin: X ${fx(sc.X_BATT_TGT)} mm`);
  f.hit(Math.min(cg, nx) - 9, cy - 14, Math.abs(nx - cg) + 18, 28, `CG as built X ${fx(sc.CG_BUILT, 1)} mm\nCG for ${g(sc.target_sm)} % margin X ${fx(sc.CG_TGT, 1)} mm\nneutral point X ${fx(np, 1)} mm`);
  return f;
}

export function marginFig(D, W = 396) {
  const sc = D.sc, sm = sc.SM_BUILT, lo = Math.min(0, Math.floor(sm / 5) * 5), hi = Math.max(20, Math.ceil(sm / 5) * 5, Math.ceil(sc.target_sm / 5) * 5), f = new Fig(W, 104);
  head(f, "Static margin", "distance from the CG back to the neutral point, in % of the mean chord");
  const x0 = 14, w = W - 28, X = (v) => x0 + (v - lo) / (hi - lo) * w, y = 58, h = 12;
  const zones = [[lo, 0, "unstable", mix(LEVELS.fail, 0.22)], [0, 5, "sensitive", mix(LEVELS.warn, 0.2)], [5, 15, "usual range", mix(LEVELS.ok, 0.22)], [15, hi, "nose-heavy", mix(MUTED, 0.25)]];
  for (const [a, b, s, c] of zones) if (b > a) { f.rect(X(a) + 1, y, X(b) - X(a) - 2, h, c); if (X(b) - X(a) > width(s, 9)) f.text((X(a) + X(b)) / 2, y + h + 24, s, { size: 9, anchor: "middle" }); }
  for (let v = lo; v <= hi; v += 5) f.text(X(v), y + h + 11, minus(v), { size: 8.5, color: MUTED, anchor: v === lo ? "start" : v === hi ? "end" : "middle" });
  const t = sc.target_sm, near = Math.abs(X(t) - X(sm)) < 100, left = t <= sm;
  f.line([[X(t), y - 5], [X(t), y + h + 2]], { color: INK2, w: 1.5, dash: [4, 2] });
  const place = (x, s, side, o) => f.text(side === "end" ? Math.max(width(s, 9.5) + 4, x) : side === "start" ? Math.min(W - width(s, 9.5) - 6, x) : x, y - 9, s, { size: 9.5, anchor: side, ...o });
  if (Math.abs(sm - t) < 0.05) place(X(sm) - 4, `as built ${fx(sm, 1)} % (the target)`, X(sm) < W / 2 ? "start" : "end", { color: INK, bold: true });
  else { place(X(t) + (near ? (left ? 3 : -3) : 0), `target ${g(t)} %`, near ? (left ? "end" : "start") : "middle"); place(X(sm) + (near ? (left ? -3 : 3) : 0), `as built ${minus(fx(sm, 1))} %`, near ? (left ? "start" : "end") : "middle", { color: INK, bold: true }); }
  f.dot(X(sm), y + h / 2, 6, INK, SURF, 2);
  f.hit(x0, y - 20, w, h + 40, `Static margin as built ${fx(sm, 1)} %, target ${g(t)} %\nCG ${fx(sc.CG_BUILT, 1)} mm, neutral point ${fx(npDesign(sc), 1)} mm, mean chord ${fx(sc.MAC)} mm`);
  return f;
}

export function speedFig(D, p, W = 396) {
  const sc = D.sc, rows = [["Stall", p.v_stall, `CL ${fx(sc.CL_STALL, 2)}`], ["Minimum sink", p.v_minsink, `sinks ${fx(p.minsink, 2)} m/s`], ["Best glide", p.v_bestld, `L/D ${fx(p.bestld, 1)}, sinks ${fx(p.sink_bestld, 2)} m/s`], ["Design point", p.v_cruise, `CL ${g(sc.cl_design)}, L/D ${fx(sc.LD_BUILT, 1)}`]];
  if (p.motor) { rows.push(["Best climb", p.v_climb, `climbs ${fx(p.climb_max, 1)} m/s (assumed motor)`]); if (isFinite(p.vmax)) rows.push(["Top speed", p.vmax, `level flight, assumed motor${p.vmax_note}`]); }
  const rh = 19, y0 = 38, f = new Fig(W, y0 + rows.length * rh + 20), x0 = 92, x1 = W - 58, hi = max(rows.map((r) => r[1])) * 1.05, X = (v) => x0 + v / hi * (x1 - x0), step = hi > 40 ? 10 : hi > 12 ? 5 : 2;
  head(f, "Airspeeds", sc.free ? "m/s; the design point is the one it flies at by itself" : "m/s, trimmed with the battery as built");
  const yb = y0 + rows.length * rh;
  for (let v = 0; v <= hi; v += step) { f.line([[X(v), y0 - 2], [X(v), yb]], { color: GRID, w: 0.7 }); f.text(X(v), yb + 11, v, { size: 8.5, color: MUTED, anchor: "middle" }); }
  rows.forEach(([n, v, note], i) => {
    const y = y0 + (i + 0.5) * rh;
    f.text(8, y + 3.3, n, { size: 9.5, color: INK2 }); bar(f, X(0), y - 4.5, X(v) - X(0), 9, i === 3 ? C1 : mix(C1, 0.55)); f.text(X(v) + 5, y + 3.3, fx(v, 1), { size: 9.5, color: INK, bold: true });
    f.hit(0, y - rh / 2, W, rh, `${n}: ${fx(v, 1)} m/s\n${note}`);
  });
  return f;
}

export function glideFig(D, p, W = 396) {
  const sc = D.sc, f = new Fig(W, 188), n = p.V.length, top = max(p.LD) * 1.18;
  head(f, "Glide ratio over airspeed", `how far it glides per metre of height; ${fx(sc.AUW)} g, trimmed as built`);
  const box = [32, 42, W - 46, 108], a = new Axes(f, box, { xlim: [p.V[0], p.V[n - 1]], ylim: [0, top], xlabel: "airspeed (m/s)", nx: 6, ny: 4, tick: 8.5 }); a.frame();
  a.plot(p.V, p.LD, { color: C1 });
  const bx = a.X(p.v_bestld), dx = a.X(p.v_cruise), dl = p.LD[p.V.reduce((k, v, i) => (Math.abs(v - p.v_cruise) < Math.abs(p.V[k] - p.v_cruise) ? i : k), 0)];
  const bs = `max L/D ${fx(p.bestld, 1)}`;
  f.dot(bx, a.Y(p.bestld), 4.5, C1, SURF, 2); f.text(Math.max(box[0] + 2 + width(bs, 9.5) / 2, bx), a.Y(p.bestld) - 9, bs, { size: 9.5, color: INK, bold: true, anchor: "middle" });
  if (Math.abs(dx - bx) > 12) { f.dot(dx, a.Y(dl), 4.5, INK2, SURF, 2); f.text(Math.max(box[0] + 50, dx), a.Y(dl) + 26, `design point ${fx(dl, 1)}`, { size: 9.5, anchor: "middle" }); }
  const K = 40;
  for (let k = 0; k < K; k++) { const i = Math.round((k + 0.5) / K * (n - 1)); f.hit(box[0] + k * box[2] / K, box[1], box[2] / K, box[3], `${fx(p.V[i], 1)} m/s\nglide ratio ${fx(p.LD[i], 1)}\nsink ${fx(p.sink[i], 2)} m/s\nCL ${fx(p.CL[i], 2)}`); }
  return f;
}

// the speed polar: sink rate over airspeed; best glide is where the line from the origin touches it
export function polarFig(D, p, W = 396) {
  const f = new Fig(W, 232), n = p.V.length, v1 = Math.min(p.V[n - 1], Math.max(p.v_bestld * 1.9, p.v_cruise * 1.35)), deep = p.V.reduce((m, v, i) => (v <= v1 ? Math.max(m, p.sink[i]) : m), 0);
  head(f, "Speed polar", `sink rate over airspeed, motor off; ${fx(D.sc.AUW)} g, trimmed as built`);
  const box = [32, 52, W - 46, 138], a = new Axes(f, box, { xlim: [0, v1], ylim: [-deep * 1.05, 0], xlabel: "airspeed (m/s)", nx: 6, ny: 5, tick: 8.5 }); a.frame();
  f.text(8, 43, "vertical speed (m/s)", { size: 8.5, color: MUTED });
  const k = Math.min(1.7, v1 / p.v_bestld, deep * 1.05 / p.sink_bestld);
  a.plot([0, p.v_bestld * k], [0, -p.sink_bestld * k], { color: MUTED, w: 1.2, dash: [4, 2] });
  a.plot(p.V, p.sink.map((v) => -v), { color: C1 });
  const mx = a.X(p.v_minsink), my = a.Y(-p.minsink), gx = a.X(p.v_bestld), gy = a.Y(-p.sink_bestld), ly = Math.max(my, gy) + 34;
  // labels under the curve's top, each with a leader to its point
  const s1 = `min sink ${fx(p.minsink, 2)} m/s`, s2 = `max L/D ${fx(p.bestld, 1)}`;
  const x1 = Math.max(box[0] + 4 + width(s1, 9.5), mx - 6), x2 = Math.max(x1 + 14, gx - 8), t2 = ly + 20;
  f.line([[mx, my], [x1 - 14, ly - 9]], { color: MUTED, w: 0.8 }); f.line([[gx, gy], [x2 + 8, t2 - 9]], { color: MUTED, w: 0.8 });
  f.text(x1, ly, s1, { size: 9.5, color: INK, bold: true, anchor: "end" }); f.text(x1, ly + 11, `at ${fx(p.v_minsink, 1)} m/s`, { size: 9, anchor: "end" });
  f.text(x2, t2, s2, { size: 9.5, color: INK, bold: true }); f.text(x2, t2 + 11, `at ${fx(p.v_bestld, 1)} m/s`, { size: 9 });
  f.dot(mx, my, 4.5, C3, SURF, 2); f.dot(gx, gy, 4.5, C1, SURF, 2);
  const K = 40;
  for (let q = 0; q < K; q++) { const v = (q + 0.5) / K * v1, i = p.V.findIndex((u) => u >= v); if (i > 0) f.hit(box[0] + q * box[2] / K, box[1], box[2] / K, box[3], `${fx(p.V[i], 1)} m/s\nsink ${fx(p.sink[i], 2)} m/s\nglide ratio ${fx(p.LD[i], 1)}\nCL ${fx(p.CL[i], 2)}`); }
  return f;
}

export function stallFig(D, W = 396) {
  const sc = D.sc, S = D.span.map((r) => [r[0] / (sc.span / 2), r[5], r[6], r[1]]).sort((a, b) => a[0] - b[0]), f = new Fig(W, 200);
  head(f, "Lift along the wing", `at ${fx(sc.V, 1)} m/s${sc.free ? "" : ", elevons neutral"}; it stalls first where lift reaches its maximum`);
  const box = [32, 58, W - 46, 104], ys = S.flatMap((r) => [r[1], r[2]]), a = new Axes(f, box, { xlim: [0, 1], ylim: [Math.min(0, min(ys) * 1.05), max(ys) * 1.08], xlabel: "root → tip (share of the half span)", nx: 5, ny: 4, tick: 8.5 });
  a.frame(); const x = S.map((r) => r[0]);
  const es = a.X(sc.ETA_STALL); f.line([[es, box[1]], [es, box[1] + box[3]]], { color: INK2, w: 1.2, dash: [4, 2] });
  a.plot(x, S.map((r) => r[2]), { color: C2 }); a.plot(x, S.map((r) => r[1]), { color: C1 });
  f.text(es + (sc.ETA_STALL < 0.6 ? 4 : -4), box[1] + box[3] - 5, "stalls here first", { size: 9, anchor: sc.ETA_STALL < 0.6 ? "start" : "end" });
  [["section lift coefficient", C1], ["its maximum (stall)", C2]].forEach(([s, c], i) => { const lx = 8 + i * 150; f.line([[lx, 43], [lx + 16, 43]], { color: c, w: 2 }); f.text(lx + 21, 46, s, { size: 9 }); });
  S.forEach((r, i) => { const l = i ? (S[i - 1][0] + r[0]) / 2 : 0, q = i < S.length - 1 ? (S[i + 1][0] + r[0]) / 2 : 1; f.hit(a.X(l), box[1], a.X(q) - a.X(l), box[3], `${fx(r[0] * 100)} % of the half span\nlift coefficient ${fx(r[1], 2)}\nmaximum ${fx(r[2], 2)}\nused ${fx(r[1] / r[2] * 100)} %`); });
  return f;
}

export function massFig(D, W = 396, top = 9) {
  const sc = D.sc, all = [...D.items, { name: battName(sc), mass: sc.m_batt, x: sc.X_BATT }].filter((q) => q.mass > 0).sort((a, b) => b.mass - a.mass);
  const it = all.length > top + 1 ? [...all.slice(0, top), { name: `other (${all.length - top} items)`, mass: all.slice(top).reduce((s, q) => s + q.mass, 0), rest: all.slice(top) }] : all;
  const rh = 17, y0 = 36, f = new Fig(W, y0 + it.length * rh + 8), x0 = 152, x1 = W - 40, m1 = max(it.map((q) => q.mass));
  head(f, "Where the weight is", `g; ${fx(sc.AUW)} g ready to fly, ${fx(sc.M_EMPTY)} g without the ${battName(sc)}`);
  it.forEach((q, i) => {
    const y = y0 + (i + 0.5) * rh, w = Math.max(1.5, q.mass / m1 * (x1 - x0)), name = q.name.length > 27 ? q.name.slice(0, 26) + "…" : q.name;
    f.text(x0 - 6, y + 3.2, name, { size: 9.5, anchor: "end" }); bar(f, x0, y - 5.5, w, 11, q.rest ? mix(MUTED, 0.7) : C1); f.text(x0 + w + 4, y + 3.2, fx(q.mass), { size: 9.5, color: INK });
    f.hit(0, y - rh / 2, W, rh, `${q.name}: ${fx(q.mass, 1)} g (${fx(q.mass / sc.AUW * 100, 1)} %)` + (q.rest ? "\n" + q.rest.map((r) => `${r.name} ${fx(r.mass, 1)} g`).join("\n") : `\ncentre of mass at X ${fx(q.x)} mm`));
  });
  f.line([[x0, y0], [x0, y0 + it.length * rh]], { color: "#c2c1bc", w: 1 });
  return f;
}

export function printFitFig(D, lines, W = 396) {
  const it = printFit(lines), z = D.sc.bed_z, rh = 17, y0 = 52, f = new Fig(W, y0 + it.length * rh + 10), x0 = 92, x1 = W - 40, hi = Math.max(z, ...it.map((q) => q.height)) * 1.02, X = (v) => x0 + v / hi * (x1 - x0);
  head(f, "Print height", `mm, wing and fuselage parts standing on the bed (${g(D.sc.bed_x)} × ${g(D.sc.bed_y)} mm)`);
  it.forEach((q, i) => {
    const y = y0 + (i + 0.5) * rh, bad = !q.ok;
    f.text(x0 - 6, y + 3.2, q.part, { size: 9.5, anchor: "end" }); bar(f, x0, y - 5.5, X(q.height) - x0, 11, bad ? LEVELS.fail : C1);
    f.text(X(hi) + 5, y + 3.2, fx(q.height) + (bad ? " !" : ""), { size: 9.5, color: INK, bold: bad });
    f.hit(0, y - rh / 2, W, rh, `${q.part}: ${fx(q.height)} mm high${q.height > z ? ", TOO TALL" : ""}` + (q.footprint ? `\nfootprint ${fx(q.footprint[0])} × ${fx(q.footprint[1])} mm, ${q.note.replace("45deg", "by 45°")}` : ""));
  });
  f.line([[X(z), y0 - 3], [X(z), y0 + it.length * rh]], { color: INK2, w: 1.5, dash: [6, 4] }); f.text(X(z), y0 - 7, `printer ${g(z)}`, { size: 9, anchor: "end" });
  f.line([[x0, y0], [x0, y0 + it.length * rh]], { color: "#c2c1bc", w: 1 });
  return f;
}

// ---------------------------------------------------------------- the report's sheet
export function glance(D, p) {
  const W = 792, M = 6, cw = (W - 3 * M) / 2, T = tiles(D, p), f = new Fig(W, 10), tw = (W - M * (T.length + 1)) / T.length, card = "#ffffff";
  const place = (q, x, y, w, h) => {
    f.rect(x, y, w, h, GRID); f.rect(x + 0.8, y + 0.8, w - 1.6, h - 1.6, card);
    for (const o of q?.ops || []) f.ops.push(o.pts ? { ...o, pts: o.pts.map(([a, b]) => [a + x, b + y]) } : { ...o, x: o.x + x, y: o.y + y });
  };
  T.forEach((t, i) => {
    const x = M + i * (tw + M), v = 21; place(null, x, M, tw, 62);
    f.text(x + 9, M + 16, t.label, { size: 9 }); f.text(x + 9, M + 39, t.value, { size: v, bold: true, color: t.level === "fail" ? LEVELS.fail : INK });
    f.text(x + 12 + [...t.value].reduce((q, c) => q + (/\d/.test(c) ? 0.575 : 0.29), 0) * v, M + 39, t.unit, { size: 10 }); f.text(x + 9, M + 54, t.sub, { size: 8, color: MUTED });
  });
  [[balanceFig(D, cw), marginFig(D, cw), stallFig(D, cw)], [speedFig(D, p, cw), glideFig(D, p, cw), massFig(D, cw)]].forEach((col, i) => {
    let y = 62 + 2 * M;
    for (const q of col) { place(q, M + i * (cw + M), y, cw, q.h); y += q.h + M; }
    f.h = Math.max(f.h, y);
  });
  return f;
}
