// =====================================================================
//  The design checks (the echo of lib/report.scad) as data: groups, verdicts, rounded numbers
// =====================================================================
//  cleanLines(echo)   the lines without OpenSCAD's ECHO: "..."
//  parseChecks(lines) -> [{ group, title, status: "ok" | "failed" | "warning" | "", details: [text], raw }]
//  printFit(lines)    -> [{ part, height, ok, footprint, fits, note }]: the printed parts' heights and footprints
//  bomRows(lines)     -> [[item, qty, specification, use]]
//  The report (report_data.js), the Summary tab (app.js) and the figures (dashboard.js) show these.
// =====================================================================
export const REPORT_FAIL = /TOO [A-Z]+|DOES NOT FIT|TOUCHES|OVERLAPS|UNSTABLE|\bFAIL/;
export const REPORT_WARN = /OUTSIDE/;

export const cleanLines = (echo) => echo.map((l) => l.replace(/^ECHO: /, "").replace(/^"|"$/g, ""));
export const isFail = (l) => REPORT_FAIL.test(l);
export const isWarn = (l) => REPORT_WARN.test(l) && !REPORT_FAIL.test(l);

// computed decimals to 4 significant digits (1859.97 -> 1860, 33.6767 -> 33.68); whole numbers and names stay
export const roundNumbers = (s) => s.replace(/(?<!\w|\w\.)-?\d+\.\d+(?:e[-+]?\d+)?(?!\.\d|\w)/g, (m) => {
  const v = Number(m);
  if (!isFinite(v)) return m;
  return Math.abs(v) >= 1000 ? String(Math.round(v)) : Math.abs(v) < 1e-9 ? "0" : String(+v.toPrecision(4));
});

const GROUPS = [
  ["Print size", /^[a-z]\w*: .*print height [\d.]+ (ok|TOO TALL)/],
  ["Weights and balance", /^(wing structure|free flight balance|trim ballast|battery|CG marker|payload|drop|ballast)/],
  ["Aerodynamics and stability", /^(free flight|span|planform|Prandtl|load design|airfoils|NP X|stability|trimmed|lifting line|spanwise|pitch|roll|yaw|stall|sweep correction|elastic|winglets? aero)/i],
  ["Servos, control surfaces and hinges", /^(servo|fuselage servo|horn|elevon|flaperon|hinge|cut servo)/],
  ["Spars, ribs and wing joints", /^(main spar|rear spar|sleeve joint|lightening|wing rib|trailing edge|third spar|spar(?! joiner))/],
  ["Fuselage, hatch and tail", /./],
];
export const CHECK_GROUPS = ["Aerodynamics and stability", "Weights and balance", "Spars, ribs and wing joints", "Servos, control surfaces and hinges", "Fuselage, hatch and tail", "Print size"];

// split at a separator outside brackets
function split0(s, sep) {
  const out = []; let d = 0, a = 0;
  for (let i = 0; i < s.length; i++) {
    if ("([".includes(s[i])) d++; else if (")]".includes(s[i])) d = Math.max(0, d - 1);
    else if (!d && s.startsWith(sep, i)) { out.push(s.slice(a, i)); a = i + sep.length; i = a - 1; }
  }
  out.push(s.slice(a));
  return out;
}
const cap = (s) => s.charAt(0).toUpperCase() + s.slice(1);

export function parseChecks(lines) {
  const out = [];
  for (const raw of lines) {
    if (!raw.trim() || /^(BOM\||PARTS \[|=== )/.test(raw)) continue;
    const group = GROUPS.find(([, re]) => re.test(raw))[0], colon = split0(raw, ": ");
    let title, rest;
    if (raw.startsWith("NP X=")) { title = "Neutral point"; rest = raw; }
    else if (colon.length > 1 && colon[0].length < 420) { title = colon[0]; rest = raw.slice(title.length + 2); }
    else {                                     // "span 1860 mm, wing area ...", "main spar hole ... at X=..."
      const m = raw.match(/^(.*?)(?= (?:[A-Z]{1,2} ?=|at |-?\d))(.*)$/);
      title = m ? m[1] : raw; rest = m ? m[2].trim() : "";
    }
    const p = title.indexOf(" ("), extra = p > 0 ? title.slice(p + 1) : "";    // "fin (vase, ...)": the name, its remark with the details
    if (p > 0) title = title.slice(0, p);
    const status = isFail(raw) ? "failed" : isWarn(raw) ? "warning" : /-> OK\b|\bok\b/.test(raw) ? "ok" : "";
    // (a remark that is the whole specification goes first, without its outer brackets)
    const details = [...(extra ? split0(extra.replace(/^\((.*)\)$/, "$1"), "; ") : []), ...split0(rest, "; ")].map((s) => roundNumbers(s.trim())).filter(Boolean);
    out.push({ group, title: group === "Print size" ? title : cap(roundNumbers(title)), status, details: details.map((s) => s.replace(/ -> OK$/, "")).filter(Boolean), raw });
  }
  return out;
}

export function printFit(lines) {
  const out = [];
  for (const l of lines) {
    const m = l.match(/^([a-z]\w*): .*?print height ([\d.]+) (ok|TOO TALL)(?:[^,]*, footprint ([\d.]+) x ([\d.]+) ([^(]*))?/);
    if (m) out.push({ part: m[1], height: +m[2], ok: !isFail(l), footprint: m[4] ? [+m[4], +m[5]] : null, note: (m[6] || "").trim() });
  }
  return out;
}

export const bomRows = (lines) => lines.filter((l) => l.startsWith("BOM|")).map((l) => l.split("|").slice(1, 5));
