// =====================================================================
//  Design report, 2: the charts (as tools/plot_analysis.py and make_report.py draw them), as vector figures
// =====================================================================
//  A figure is a display list in points: lines, polygons, circles, texts. figSvg(fig) -> SVG text (HTML report);
//  the PDF writer (report_doc.js) draws the same list.
//  reportCharts(D, p) -> {"planform.png": fig, "mass.png": ..., "polar.png", "performance.png", "spanwise.png", "stability.png"}
//   "glance.png", "printfit.png" (dashboard.js), "circle.png" ... "changes.png" (flight_figs.js)}   (the names of the images in the report's Markdown)
// =====================================================================
import { fx, sg, g, polarCol, battName, interp } from "./report_data.js";
import { glance, printFitFig } from "./dashboard.js";
import { flightFigs } from "./flight_text.js";
import { printFit } from "./checks.js";

export const C1 = "#2a78d6", C2 = "#eb6834", C3 = "#1baf7a", INK = "#0b0b0b", INK2 = "#52514e", MUTED = "#8c8b86", GRID = "#e4e3df", SURF = "#fcfcfb";
// a colour at opacity a on the chart surface (no transparency in the output: the PDF needs none)
export const mix = (c, a, bg = SURF) => "#" + [1, 3, 5].map((i) => Math.round(parseInt(c.slice(i, i + 2), 16) * a + parseInt(bg.slice(i, i + 2), 16) * (1 - a)).toString(16).padStart(2, "0")).join("");
const minus = (s) => String(s).replace(/^-/, "−");
const max = (a) => a.reduce((m, v) => (v > m ? v : m), -Infinity), min = (a) => a.reduce((m, v) => (v < m ? v : m), Infinity);

export class Fig {
  constructor(w, h, title, note) {
    this.w = w; this.h = h; this.ops = []; this.title = title || "";
    if (title) this.text(8, 17, title, { size: 11, bold: true, color: INK });
    if (note) this.text(8, h - 6, note, { size: 7, color: MUTED });
  }
  line(pts, { color = INK2, w = 1, dash = null } = {}) { if (pts.length > 1) this.ops.push({ t: "line", pts, color, w, dash }); }
  poly(pts, fill) { this.ops.push({ t: "poly", pts, fill }); }
  // a hover target with its text (screen only: the PDF skips it)
  hit(x, y, w, h, tip) { this.ops.push({ t: "hit", x, y, w, h, tip }); }
  rect(x, y, w, h, fill) { this.poly([[x, y], [x + w, y], [x + w, y + h], [x, y + h]], fill); }
  dot(x, y, r, fill, edge = SURF, ew = 1.5) { this.ops.push({ t: "dot", x, y, r, fill, edge, ew }); }
  text(x, y, s, { size = 8, color = INK2, anchor = "start", bold = false, rot = 0 } = {}) { this.ops.push({ t: "text", x, y, s: String(s), size, color, anchor, bold, rot }); }
}

// "nice" ticks inside [a, b], about n of them
function ticks(a, b, n = 6) {
  const raw = (b - a) / n, e = 10 ** Math.floor(Math.log10(raw)), m = raw / e, step = (m < 1.5 ? 1 : m < 3.5 ? 2 : m < 7.5 ? 5 : 10) * e, d = Math.max(0, -Math.floor(Math.log10(step) + 1e-9));
  const out = [];
  for (let k = Math.ceil(a / step - 1e-9); k * step <= b + 1e-9 * step; k++) out.push([k * step, minus((k * step).toFixed(d).replace(/^-(0(\.0*)?)$/, "$1"))]);
  return out;
}
// clip a polyline to y0..y1 / x0..x1 (data units): a list of polylines
function clipLine(pts, x0, x1, y0, y1) {
  const out = []; let cur = [];
  for (let i = 1; i < pts.length; i++) {
    const [ax, ay] = pts[i - 1], [bx, by] = pts[i], dx = bx - ax, dy = by - ay;
    let t0 = 0, t1 = 1, ok = true;
    for (const [p, q] of [[-dx, ax - x0], [dx, x1 - ax], [-dy, ay - y0], [dy, y1 - ay]]) {
      if (p === 0) { if (q < 0) ok = false; } else { const r = q / p; if (p < 0) t0 = Math.max(t0, r); else t1 = Math.min(t1, r); }
    }
    if (!ok || t0 > t1) { if (cur.length) out.push(cur); cur = []; continue; }
    const a = [ax + t0 * dx, ay + t0 * dy], b = [ax + t1 * dx, ay + t1 * dy];
    if (!cur.length || t0 > 0) { if (cur.length) out.push(cur); cur = [a]; }
    cur.push(b);
    if (t1 < 1) { out.push(cur); cur = []; }
  }
  if (cur.length) out.push(cur);
  return out;
}

export class Axes {
  // box: [x, y, w, h] of the plot area in the figure; xlim, ylim in data units (ylim [top-down] when inverted)
  constructor(fig, box, { xlim, ylim, title, xlabel, ylabel, xticks, yticks, gridX = true, gridY = true, nx = 6, ny = 6, tick = 8, spines = true }) {
    Object.assign(this, { fig, box, xlim, ylim });
    const [x, y, w, h] = box;
    this.X = (v) => x + (v - xlim[0]) / (xlim[1] - xlim[0]) * w;
    this.Y = (v) => y + h - (v - ylim[0]) / (ylim[1] - ylim[0]) * h;
    this.late = [];
    const xt = xticks ?? ticks(min(xlim), max(xlim), nx), yt = yticks ?? ticks(min(ylim), max(ylim), ny);
    this.frame = () => {
      if (gridX) for (const [v] of xt) fig.line([[this.X(v), y], [this.X(v), y + h]], { color: GRID, w: 0.6 });
      if (gridY) for (const [v] of yt) fig.line([[x, this.Y(v)], [x + w, this.Y(v)]], { color: GRID, w: 0.6 });
      if (spines) fig.line([[x, y], [x, y + h], [x + w, y + h]], { color: GRID, w: 0.8 });
    };
    for (const [v, s] of xt) fig.text(this.X(v), y + h + tick + 4, s, { size: tick, anchor: "middle" });
    for (const [v, s] of yt) fig.text(x - 5, this.Y(v) + tick * 0.35, s, { size: tick, anchor: "end" });
    if (title) fig.text(x, y - 7, title, { size: tick === 8 ? 11 : 8, bold: tick === 8, color: INK });
    if (xlabel) fig.text(x + w / 2, y + h + 26, xlabel, { size: 9, anchor: "middle" });
    if (ylabel) fig.text(x - 34, y + h / 2, ylabel, { size: 9, anchor: "middle", rot: -90 });
  }
  pt(p) { return [this.X(p[0]), this.Y(p[1])]; }
  shade(a, b, c, al) { const [, y, , h] = this.box, x0 = Math.max(a, min(this.xlim)), x1 = Math.min(b, max(this.xlim)); if (x1 > x0) this.fig.rect(this.X(x0), y, this.X(x1) - this.X(x0), h, mix(c, al)); }
  plot(xs, ys, o) {
    const lo = min(this.ylim), hi = max(this.ylim);
    for (const l of clipLine(xs.map((v, i) => [v, ys[i]]), min(this.xlim), max(this.xlim), lo, hi)) this.fig.line(l.map((p) => this.pt(p)), { w: 2, ...o });
  }
  hline(v, o) { const [x, , w] = this.box; this.fig.line([[x, this.Y(v)], [x + w, this.Y(v)]], { color: INK2, w: 0.8, ...o }); }
  vline(v, o) { const [, y, , h] = this.box; this.fig.line([[this.X(v), y], [this.X(v), y + h]], { color: INK2, w: 1.2, ...o }); }
  mark(x, y, color) { this.fig.dot(this.X(x), this.Y(y), 4, color); }
  note(x, y, s, o = {}, dx = 6, dy = -6) {
    s.split("\n").forEach((l, i) => this.fig.text(this.X(x) + dx, this.Y(y) + dy + i * 10, l, { size: 8, ...o }));
  }
  // items: [[label, {color, w, dash} | {fill}]]; where: "ll", "ul", "ur", "lc"
  legend(items, where) {
    const [x, y, w, h] = this.box, lh = 12, wide = max(items.map(([s]) => s.length)) * 4.1 + 28;
    const lx = where[1] === "l" ? x + 8 : where[1] === "r" ? x + w - wide : x + (w - wide) / 2, ly = where[0] === "u" ? y + 10 : y + h - 6 - lh * (items.length - 1);
    items.forEach(([s, o], i) => {
      const yy = ly + i * lh;
      if (o.fill) this.fig.rect(lx, yy - 6, 18, 6, o.fill); else this.fig.line([[lx, yy - 3], [lx + 18, yy - 3]], { w: 2, ...o });
      this.fig.text(lx + 23, yy, s, { size: 8 });
    });
  }
}

// ---------------------------------------------------------------- the figures
function planform(D) {
  const sc = D.sc, out = [...D.body.map((r) => [r[0], r[1], r[2]]), ...D.wing.map((r) => [r[0], r[1], r[2]])];
  const xs = [...out.flatMap((r) => [r[1], r[2]]), ...D.cone.map((r) => r[0]), sc.FIN_XTE || 0];
  const x0 = min(xs) - 12, x1 = max(xs) + 12, b = sc.span / 2 * 1.1, W = 792, bw = W - 62 - 12, bh = bw * (x1 - x0) / (2 * b);
  const f = new Fig(W, bh + 30 + 88, "", "fuselage and tail cone outline in plan; X measured from the root LE");
  const a = new Axes(f, [62, 28, bw, bh], { xlim: [-b, b], ylim: [x1, x0], xlabel: "Y (mm)", ylabel: "X (mm, aft +)", nx: 7, ny: 7,
    title: `${D.name}: planform, ${fx(sc.span)} mm span, ${fx(sc.AREA / 1e4, 1)} dm², AR ${fx(sc.AR, 2)}, sweep ${g(sc.sweep)}°` });
  for (const s of [1, -1]) {
    f.poly([...out.map((r) => a.pt([s * r[0], r[1]])), ...[...out].reverse().map((r) => a.pt([s * r[0], r[2]]))], mix(C1, 0.1));
    f.poly([...D.cone.map((r) => a.pt([s * r[1], r[0]])), ...[...D.cone].reverse().map((r) => a.pt([0, r[0]]))], mix(C1, 0.1));
  }
  f.rect(a.X(0) - 0.03 * bw, a.Y(sc.BAY0), 0.06 * bw, a.Y(sc.BAY1) - a.Y(sc.BAY0), mix(MUTED, 0.28, mix(C1, 0.1)));
  a.frame();
  const L = { color: C1, w: 1.5 }, el = D.wing.filter((r) => r[4] > 0);
  for (const s of [1, -1]) {
    f.line(out.map((r) => a.pt([s * r[0], r[1]])), L); f.line(out.map((r) => a.pt([s * r[0], r[2]])), L);
    const t = out[out.length - 1]; f.line([a.pt([s * t[0], t[1]]), a.pt([s * t[0], t[2]])], L);
    f.line(el.map((r) => a.pt([s * r[0], r[3]])), { color: C2, w: 1.5 });
    f.line([a.pt([s * sc.bw, D.wing[0][1]]), a.pt([s * sc.bw, D.wing[0][2]])], { color: MUTED, w: 0.8, dash: [1, 2] });
    f.line(D.cone.map((r) => a.pt([s * r[1], r[0]])), L);
  }
  const c = D.cone[D.cone.length - 1]; f.line([a.pt([-c[1], c[0]]), a.pt([c[1], c[0]])], L);
  if (sc.FIN_XLE) f.line([a.pt([0, sc.FIN_XLE]), a.pt([0, sc.FIN_XTE])], { color: INK, w: 3 });
  const ym = sc.span / 2 * 0.42; f.line([a.pt([ym, sc.MAC_X]), a.pt([ym, sc.MAC_X + sc.MAC])], { color: C3, w: 3 });
  const cgs = [[sc.NP + (sc.np_shift || 0), `NP X ${fx(sc.NP + (sc.np_shift || 0))}`, null], [sc.CG_TGT, `CG for SM ${g(sc.target_sm)} %: X ${fx(sc.CG_TGT)}`, [4, 2]], [sc.CG_BUILT, `CG as built: X ${fx(sc.CG_BUILT)} (SM ${fx(sc.SM_BUILT, 1)} %)`, [1, 1.7]]];
  for (const [x, , dash] of cgs) a.hline(x, { w: 1, dash });
  f.text(a.X(0) + 0.03 * bw + 14, a.Y((sc.BAY0 + sc.BAY1) / 2) - 2, "battery", { size: 7.5 }); f.text(a.X(0) + 0.03 * bw + 14, a.Y((sc.BAY0 + sc.BAY1) / 2) + 7, "bay", { size: 7.5 });
  const leg = [...(sc.free ? [] : [["elevon hinge line", { color: C2, w: 1.5 }]]), ...(sc.FIN_XLE ? [[sc.v_tail ? "V-tail (root)" : "fin (root)", { color: INK, w: 3 }]] : []), [`MAC ${fx(sc.MAC)} mm (position indicative)`, { color: C3, w: 3 }], ...cgs.map(([, s, dash]) => [s, { color: INK2, w: 1, dash }])];
  leg.forEach(([s, o], i) => { const x = 190 + Math.floor(i / 2) * 165, y = 28 + bh + 46 + (i % 2) * 12; f.line([[x, y - 3], [x + 18, y - 3]], o); f.text(x + 23, y, s); });
  return f;
}

const quad = (i) => [[52, 48, 330, 200], [446, 48, 330, 200], [52, 310, 330, 200], [446, 310, 330, 200]][i];
const range = (v, pad = 0.05) => { const a = min(v), b = max(v), d = (b - a || 1) * pad; return [a - d, b + d]; };

function spanwise(D) {
  const sc = D.sc, S = D.span.map((r) => [r[0] / (sc.span / 2), ...r]).sort((a, b) => a[0] - b[0]), eta = S.map((r) => r[0]), c = (k) => S.map((r) => r[k + 1]), eb = sc.bw / (sc.span / 2);
  const f = new Fig(792, 560, `${D.name}: spanwise lifting-line solution`, "shaded: fuselage strips; lifting line (Glauert, 20 terms) with the station polars, as lib/estimate.scad");
  const ax = (i, ys, o) => { const a = new Axes(f, quad(i), { xlim: [0, 1], ylim: range(ys), xlabel: "η = 2y/b", ...o }); a.shade(0, eb, MUTED, 0.12); a.frame(); return a; };
  const chord = c(1);
  let a = ax(0, chord, { ylabel: "chord (mm)", title: "Chord" }); a.plot(eta, chord, { color: C1 });
  f.text(a.X(eb / 2), 48 + 200 - 6, "fuselage", { size: 7.5, anchor: "middle" });
  const re = c(7).map((v) => v / 1000), [qx, qy, qw, qh] = quad(0), ib = [qx + qw * 0.57, qy + qh * 0.1, qw * 0.4, qh * 0.34];
  f.rect(ib[0] - 24, ib[1] - 16, ib[2] + 28, ib[3] + 32, SURF);
  const n = new Axes(f, ib, { xlim: [0, 1], ylim: range(re), title: "Re at cruise (×1000)", tick: 7, nx: 5, ny: 3 }); n.frame(); n.plot(eta, re, { color: C1, w: 1.5 });
  const tw = c(2).map((v) => -v), aero = S.map((r) => -(r[3] + r[4]));
  a = ax(1, [...tw, ...aero], { ylabel: "angle (°)", title: `Twist (${g(sc.washout)}° washout)` }); a.plot(eta, tw, { color: C1 }); a.plot(eta, aero, { color: C2 });
  a.legend([["geometric washout (twist, nose-down −)", { color: C1 }], ["aerodynamic (twist + zero-lift angle)", { color: C2 }]], "ll");
  const cl = c(5), clt = c(8), clm = c(6);
  a = ax(2, [...cl, ...clt, ...clm], { ylabel: "section cl", title: `Section lift at ${fx(sc.V, 1)} m/s (stall first at η ${fx(sc.ETA_STALL, 2)}, CL ${fx(sc.CL_STALL, 2)})` });
  a.plot(eta, cl, { color: C1 }); if (!sc.free) a.plot(eta, clt, { color: C3 }); a.plot(eta, clm, { color: C2 });
  a.legend([[sc.free ? `cl at CL ${g(sc.cl_design)}` : `cl, elevon 0 (CL ${g(sc.cl_design)})`, { color: C1 }], ...(sc.free ? [] : [["cl, trimmed as built", { color: C3 }]]), ["cl_max at the cruise Re", { color: C2 }]], "ll");
  const trap = (y) => y.reduce((s, v, i) => (i ? s + (v + y[i - 1]) / 2 * (eta[i] - eta[i - 1]) : 0), 0), load = cl.map((v, i) => v * chord[i]), area = trap(load), nm = max(load);
  const as = (fn) => { const y = eta.map((e) => fn(Math.max(0, 1 - e * e))), k = area / trap(y) / nm; return y.map((v) => v * k); };
  const bell = as((q) => q ** 1.5), ell = as(Math.sqrt), des = load.map((v) => v / nm);
  a = ax(3, [...bell, ...ell, ...des, 0], { ylabel: "cl·c (normalised)", title: "Span loading" }); a.plot(eta, des, { color: C1 }); a.plot(eta, bell, { color: C2, dash: [6, 3] }); a.plot(eta, ell, { color: C3, dash: [2, 3] });
  a.legend([[`design (lifting line, e ${fx(sc.E, 2)})`, { color: C1 }], ["Prandtl bell, same lift", { color: C2, dash: [6, 3] }], ["elliptic, same lift", { color: C3, dash: [2, 3] }]], "ll");
  return f;
}

function polar(D) {
  const sc = D.sc, c = (n) => polarCol(D, n), CL = c("CL"), V = c("V"), LD = c("LD_untrimmed"), LB = c("LD_built"), LT = c("LD_target"), ok = c("cl_clmax").map((v) => v < 1), st = sc.CL_STALL, end = max(CL);
  const f = new Fig(792, 560, `${D.name}: performance (lifting line + station polars)`, `shaded: beyond the first local stall${sc.free ? "" : "; trimmed = root incidence and elevon for CL and zero pitching moment"}`);
  const xl = range(CL), best = (a, s) => a.reduce((k, v, i) => (ok[i] && (k < 0 || s * v > s * a[k]) ? i : k), -1), smT = `trimmed, SM ${g(sc.target_sm)} %`;
  let y = range([...LD, ...LB, ...LT]);
  let a = new Axes(f, quad(0), { xlim: xl, ylim: [y[0], y[1] + (y[1] - y[0]) * 0.05], xlabel: "CL", ylabel: "L/D", title: "Glide ratio" }); a.shade(st, end, MUTED, 0.15); a.frame();
  a.plot(CL, LD, { color: C1 }); a.plot(CL, LB, { color: C2 }); a.plot(CL, LT, { color: C3 });
  const i = best(LB, 1); a.mark(CL[i], LB[i], C2); a.note(CL[i], LB[i], `best ${fx(LB[i], 1)} at CL ${fx(CL[i], 2)}`);
  if (sc.free) a.legend([["at each CL with the CG that trims it", { color: C3 }]], "lc"); else a.legend([["elevon 0 (zero-trim CG)", { color: C1 }], [`trimmed, as built (SM ${fx(sc.SM_BUILT, 1)} %)`, { color: C2 }], [smT, { color: C3 }]], "lc");
  // drag, stacked
  const parts = [[c("CD_base"), sc.v_tail ? "V-tail, tail cone, base" : "fin, tail cone, base", MUTED], [c("CDp"), "profile (strips)", C1], [c("CDi"), "induced", C2]], sum = CL.map(() => 0);
  a = new Axes(f, quad(1), { xlim: xl, ylim: [0, max(CL.map((_, k) => parts.reduce((s, p) => s + p[0][k], 0))) * 1.05], xlabel: "CL", ylabel: "CD", title: sc.free ? "Drag breakdown" : "Drag breakdown (elevon 0)" }); a.shade(st, end, MUTED, 0.15); a.frame();
  for (const [v, , col] of parts) {
    const lo = [...sum]; v.forEach((q, k) => (sum[k] += q));
    f.poly([...CL.map((q, k) => a.pt([q, sum[k]])), ...CL.map((q, k) => a.pt([q, lo[k]])).reverse()], mix(col, 0.85)); a.plot(CL, sum, { color: SURF, w: 1.2 });
  }
  a.vline(st, { color: MUTED, w: 0.8, dash: [2, 2] });
  a.legend([...parts].reverse().map(([, s, col]) => [s, { fill: mix(col, 0.85) }]), "ul");
  // speed polar
  const vo = V.filter((_, k) => ok[k]), sB = V.map((v, k) => v / LB[k]), sT = V.map((v, k) => v / LT[k]), so = sB.filter((_, k) => ok[k]);
  a = new Axes(f, quad(2), { xlim: [min(vo) * 0.9, max(vo) * 1.02], ylim: [-max(so) * 1.15, 0], xlabel: "airspeed (m/s)", ylabel: "vertical speed (m/s)", title: `Speed polar (${fx(sc.AUW)} g)` }); a.frame();
  const pick = (v) => v.filter((_, k) => ok[k]).map((q) => -q);
  a.plot(vo, pick(sB), { color: C2 }); a.plot(vo, pick(sT), { color: C3 });
  const j = best(sB, -1), k = i; a.plot([0, V[k] * 1.6], [0, -sB[k] * 1.6], { color: MUTED, w: 1, dash: [4, 2] });
  a.mark(V[j], -sB[j], C2); a.mark(V[k], -sB[k], C2); a.note(V[j], -sB[j], `min sink ${fx(sB[j], 2)} m/s at ${fx(V[j], 1)} m/s`, {}, 2, 42 > a.Y(-sB[j]) - quad(2)[1] ? -9 : -12);
  const bx = a.X(V[k]) + 6, by = a.Y(-sB[k]) + 50; f.line([[a.X(V[k]), a.Y(-sB[k]) + 5], [bx + 14, by - 9]], { color: MUTED, w: 0.8 }); f.text(bx, by, `best glide ${fx(V[k], 1)} m/s, L/D ${fx(LB[k], 1)}`);
  a.legend(sc.free ? [["each speed with the CG that trims it", { color: C3 }]] : [["trimmed, as built", { color: C2 }], [smT, { color: C3 }]], "ll");
  if (sc.free) {                                           // no elevon: the CL it flies at by itself over the static margin
    const T = D.tables.trim.filter((r) => r[1] > 0.05 && r[1] < 1.2), x = T.map((r) => r[0]), y = T.map((r) => r[1]);
    a = new Axes(f, quad(3), { xlim: range(x), ylim: [0, Math.max(...y, st) * 1.05], xlabel: "static margin (%, CG forward →)", ylabel: "CL", title: "What it flies at by itself" }); a.frame();
    a.hline(st, { dash: [2, 2] }); f.text(quad(3)[0] + quad(3)[2] - 4, a.Y(st) - 4, `stall (CL ${fx(st, 2)})`, { size: 7.5, anchor: "end" }); a.plot(x, y, { color: C2 });
    if (sc.CL_BUILT > 0.05) { a.mark(sc.SM_BUILT, sc.CL_BUILT, C2); a.note(sc.SM_BUILT, sc.CL_BUILT, `as built: CL ${fx(sc.CL_BUILT, 2)}`); }
    return f;
  }
  // elevon trim
  const tb = c("trim_built"), tt = c("trim_target");
  a = new Axes(f, quad(3), { xlim: xl, ylim: range([...tb, ...tt, 0]), xlabel: "CL", ylabel: "elevon (°, + TE down)", title: "Elevon trim" }); a.shade(st, end, MUTED, 0.15); a.frame();
  a.hline(0); a.plot(CL, tb, { color: C2 }); a.plot(CL, tt, { color: C3 });
  f.text(a.X(Math.min(st, end)) - 4, quad(3)[1] + 10, "first strip at", { size: 7.5, anchor: "end" }); f.text(a.X(Math.min(st, end)) - 4, quad(3)[1] + 20, `cl_max (CL ${fx(st, 2)})`, { size: 7.5, anchor: "end" });
  a.legend([["as built", { color: C2 }], [`SM ${g(sc.target_sm)} %`, { color: C3 }]], "ll");
  return f;
}

function mass(D) {
  const sc = D.sc, np = sc.NP + (sc.np_shift || 0), it = [...D.items, { name: battName(sc), mass: sc.m_batt, x: sc.X_BATT }].filter((q) => q.mass > 0).sort((a, b) => a.mass - b.mass), n = it.length;
  const f = new Fig(792, 416, `${D.name}: masses`, "shaded: battery bay; battery shown at its as-built position (clamped to the bay)"), yt = it.map((q, i) => [i, q.name]);
  const b1 = [150, 48, 220, 318], b2 = [530, 48, 246, 318], yl = [-0.6, n - 0.4];
  const m1 = max(it.map((q) => q.mass));
  let a = new Axes(f, b1, { xlim: [0, m1 * 1.08], ylim: yl, yticks: yt, gridY: false, xlabel: "mass (g)", title: `Mass breakdown, AUW ${fx(sc.AUW)} g`, nx: 5 }); a.frame();
  const h = 318 / n * 0.7;
  it.forEach((q, i) => { f.rect(a.X(0), a.Y(i) - h / 2, a.X(q.mass) - a.X(0), h, C1); f.text(a.X(q.mass) + 3, a.Y(i) + 2.7, fx(q.mass), { size: 7.5 }); });
  const xs = [...it.map((q) => q.x), np, sc.CG_TGT, sc.CG_BUILT, sc.BAY0, sc.BAY1];
  a = new Axes(f, b2, { xlim: range(xs, 0.08), ylim: yl, yticks: yt, gridY: false, xlabel: "X of the item's centre of mass (mm, aft +)", title: "Where the mass sits (area ∝ mass)" });
  a.shade(sc.BAY0, sc.BAY1, MUTED, 0.15); a.frame();
  it.forEach((q, i) => f.dot(a.X(q.x), a.Y(i), Math.sqrt(Math.max(q.mass, 5) * 2.5 / Math.PI), mix(C1, 0.55)));
  // CG and NP lie close together: their labels to the left (CGs) and to the right (NP) of the lines
  a.vline(np); a.vline(sc.CG_TGT, { dash: [4, 2] }); a.vline(sc.CG_BUILT, { dash: [1, 1.7] });
  f.text(a.X(np) + 3, 48 + 9, "NP", { size: 7.5 }); f.text(a.X(sc.CG_TGT) - 3, 48 + 9, `CG SM ${g(sc.target_sm)} %`, { size: 7.5, anchor: "end" }); f.text(a.X(sc.CG_BUILT) - 3, 48 + 318 - 4, "CG as built", { size: 7.5, anchor: "end" });
  return f;
}

function stability(D) {
  const sc = D.sc, f = new Fig(792, 306, `${D.name}: lateral-directional stability at CL ${g(sc.cl_design)}`);
  const bars = (box, items, title, good) => {
    const v = [...items, ["total", items.reduce((s, q) => s + q[1], 0)]], lo = min([...v.map((q) => q[1]), 0]), hi = max([...v.map((q) => q[1]), 0]), pad = 0.15 * (hi - lo);
    const a = new Axes(f, box, { xlim: [-0.6, v.length - 0.4], ylim: [lo - pad, hi + pad], xticks: v.map((q, i) => [i, q[0]]), gridX: false, title, ylabel: `per rad (${good})` }); a.frame();
    v.forEach(([, y], i) => {
      const y0 = a.Y(Math.max(y, 0)), y1 = a.Y(Math.min(y, 0)); f.rect(a.X(i - 0.3), y0, a.X(i + 0.3) - a.X(i - 0.3), y1 - y0, i === v.length - 1 ? INK2 : C1);
      f.text(a.X(i), y >= 0 ? y0 - 3 : y1 + 9, minus(sg(y, 4)), { size: 7.5, anchor: "middle" });
    });
    a.hline(0);
  };
  bars([56, 48, 178, 218], [["sweep", sc.CLB_SW], ["dihedral", sc.CLB_DH], [sc.v_tail ? "V-tail" : "fin", sc.CLB_F]], "Roll: Cl_β contributions", "negative = stable");
  bars([300, 48, 178, 218], [["wing", sc.CNB_W], ["fuselage", sc.CNB_B], [sc.v_tail ? "V-tail" : "fin", sc.CNB_F]], "Yaw: Cn_β contributions", "positive = stable");
  f.text(520, 41, "Derivatives (lifting line, strip theory)", { size: 11, bold: true, color: INK });
  [["CL_α (/rad)", sc.CLA], ["Cm_q", sc.CMQ], ["Cl_p", sc.CLP], ["Cl_r", sc.CLR], ["Cn_r", sc.CNR], ["Cn_p", sc.CNP], ...(sc.free ? [] : [["Cl_δa", sc.CLDA], ["Cn_δa", sc.CNDA], ["yaw in roll (+ proverse)", sc.CN_ROLL]]), ["spiral ×1e6 (+ stable)", sc.SPIRAL * 1e6]]
    .forEach(([n, v], k) => { const y = 66 + k * 21; f.text(524, y, n, { size: 9 }); f.text(772, y, minus(Math.abs(v) < 100 ? sg(v, 4) : sg(v, 1)), { size: 9, color: INK, anchor: "end" }); });
  return f;
}

function perf(D, p) {
  const sc = D.sc, sink = p.sink.map((v) => -v);
  if (!p.motor) {
    const f = new Fig(504, 316, `${D.name}: glider performance (${fx(sc.AUW)} g)`);
    const a = new Axes(f, [52, 48, 436, 226], { xlim: [0, max(p.V)], ylim: [-max(p.sink) * 1.05, 0.2], xlabel: "airspeed (m/s)", ylabel: "vertical speed (m/s)", title: "Glide: speed polar" }); a.frame();
    a.plot([0, p.v_bestld * 1.6], [0, -p.sink_bestld * 1.6], { color: MUTED, w: 1, dash: [4, 2] }); a.plot(p.V, sink, { color: C1 });
    a.mark(p.v_minsink, -p.minsink, C3); a.note(p.v_minsink, -p.minsink, `min sink ${fx(p.minsink, 2)} m/s at ${fx(p.v_minsink, 1)} m/s`);
    a.legend([["sink, trimmed as built", { color: C1 }], [`best glide L/D ${fx(p.bestld, 1)}`, { color: MUTED, w: 1, dash: [4, 2] }]], "ll");
    return f;
  }
  const f = new Fig(792, 306, `${D.name}: powered performance (${fx(sc.AUW)} g; motor data assumed, see configuration)`), xl = range(p.V);
  let a = new Axes(f, [52, 48, 330, 218], { xlim: xl, ylim: [0, Math.max(max(p.T), max(p.D)) * 1.3], xlabel: "airspeed (m/s)", ylabel: "force (N)", title: "Level flight: thrust and drag" }); a.frame();
  a.plot(p.V, p.T, { color: C2 }); a.plot(p.V, p.D, { color: C1 });
  if (isFinite(p.vmax)) { f.line([[a.X(p.vmax), 48 + 32], [a.X(p.vmax), 48 + 218]], { color: INK2, w: 1, dash: [4, 2] }); f.text(a.X(p.vmax) - 4, 48 + 218 * 0.45 + 8, `top speed ${fx(p.vmax, 1)} m/s`, { anchor: "end" }); }
  a.legend([[`thrust (assumed ${g(sc.static_thrust)} g static, V_pitch ${fx(p.Vp, 1)} m/s)`, { color: C2 }], ["drag, trimmed as built", { color: C1 }]], "ur");
  const y = range([...p.climb, ...sink], 0.08);
  a = new Axes(f, [446, 48, 330, 218], { xlim: xl, ylim: y, xlabel: "airspeed (m/s)", ylabel: "vertical speed (m/s)", title: "Climb and glide" }); a.frame();
  a.hline(0); a.plot(p.V, p.climb, { color: C3 }); a.plot(p.V, sink, { color: C1 }); a.mark(p.v_climb, p.climb_max, C3);
  a.note(p.v_climb, p.climb_max, `max climb ${fx(p.climb_max, 1)} m/s at ${fx(p.v_climb, 1)} m/s`);
  a.legend([["climb rate (thrust − drag) · V / W", { color: C3 }], ["glide (motor off)", { color: C1 }]], "ll");
  return f;
}

// lines: the design checks (the print heights), est: the estimates (flight.js); without them their figures are left out
export function reportCharts(D, p, lines = [], est = null) {
  return { ...(est ? flightFigs(D, p, est) : {}), "glance.png": glance(D, p), ...(printFit(lines).length ? { "printfit.png": printFitFig(D, lines, 620) } : {}),
     "planform.png": planform(D), "mass.png": mass(D), "polar.png": polar(D), "performance.png": perf(D, p), "spanwise.png": spanwise(D), "stability.png": stability(D) };
}

// ---------------------------------------------------------------- SVG
const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);
const n2 = (v) => +v.toFixed(2), P = (pts) => pts.map(([x, y]) => `${n2(x)},${n2(y)}`).join(" ");
export function figSvg(f, alt = "", { titles = true, maxWidth = Math.round(f.w * 1.31) } = {}) {
  const body = f.ops.map((o) => {
    if (o.t === "line") return `<polyline points="${P(o.pts)}" fill="none" stroke="${o.color}" stroke-width="${o.w}"${o.dash ? ` stroke-dasharray="${o.dash.join(" ")}"` : o.w >= 1.5 && o.pts.length > 2 ? ' stroke-linecap="round" stroke-linejoin="round"' : ""}/>`;
    if (o.t === "poly") return `<polygon points="${P(o.pts)}" fill="${o.fill}"/>`;
    if (o.t === "hit") return `<rect class="hit" x="${n2(o.x)}" y="${n2(o.y)}" width="${n2(o.w)}" height="${n2(o.h)}" fill="#000" fill-opacity="0"${titles ? `><title>${esc(o.tip)}</title></rect>` : ` data-tip="${esc(o.tip)}" tabindex="-1"/>`}`;
    if (o.t === "dot") return `<circle cx="${n2(o.x)}" cy="${n2(o.y)}" r="${n2(o.r)}" fill="${o.fill}" stroke="${o.edge}" stroke-width="${o.ew}"/>`;
    return `<text x="${n2(o.x)}" y="${n2(o.y)}" font-size="${o.size}" fill="${o.color}"${o.anchor === "start" ? "" : ` text-anchor="${o.anchor}"`}${o.bold ? ' font-weight="600"' : ""}${o.rot ? ` transform="rotate(${o.rot} ${n2(o.x)} ${n2(o.y)})"` : ""}>${esc(o.s)}</text>`;
  }).join("");
  return `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${n2(f.w)} ${n2(f.h)}" role="img" aria-label="${esc(alt)}" style="width:100%;max-width:${maxWidth}px;height:auto" ` +
    `font-family="-apple-system, 'Helvetica Neue', 'Segoe UI', Roboto, Arial, sans-serif"><rect width="100%" height="100%" fill="${SURF}"/>${body}</svg>`;
}
