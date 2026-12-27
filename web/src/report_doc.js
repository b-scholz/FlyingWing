// =====================================================================
//  The design report as a document: a standalone HTML page and a PDF (no libraries)
// =====================================================================
//  Input (doc): { name, base, title, date, build, image: { dataUrl (PNG, HTML), jpeg (Uint8Array, PDF), w, h } | null,
//    figures: [[group, [[label, value, unit]]]], fails: [line], warns: [line], overrides: [[name, expr]], lines: [line] }
//  lines: the report's echo lines (lib/report.scad), cleaned. A line "topic: text" shows its topic in bold.
//  The PDF: A4, the standard Helvetica fonts (WinAnsi), text wrapped with the Helvetica metrics, the 3D view as a JPEG.
// =====================================================================

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);
const FAIL = /TOO [A-Z]+|DOES NOT FIT|TOUCHES|OVERLAPS|UNSTABLE|\bFAIL/;
const WARN = /OUTSIDE/;
// a line's bold topic: up to the first ": " (short, not a number) or the "=== title ===" heading
export function splitTopic(l) {
  const i = l.indexOf(": ");
  return i > 0 && i <= 48 && !/^[\d\-+.]/.test(l) ? [l.slice(0, i + 1), l.slice(i + 2)] : ["", l];
}
const reportLines = (doc) => doc.lines.filter((l) => !/^PARTS \[/.test(l) && !/^=== .* ===$/.test(l));

// ---------------------------------------------------------------- HTML
export function reportHtml(doc) {
  const fig = doc.figures.map(([g, rows]) => `<table class="fig"><tr><th colspan="3">${esc(g)}</th></tr>` +
    rows.map(([l, v, u]) => `<tr><td>${esc(l)}</td><td class="num">${esc(v)}</td><td class="unit">${esc(u || "")}</td></tr>`).join("") + "</table>").join("");
  const checks = (doc.fails.length ? `<h3 class="bad">${doc.fails.length} failed check${doc.fails.length > 1 ? "s" : ""}</h3>` : `<h3 class="good">All design checks pass</h3>`) +
    doc.fails.map((l) => `<div class="fail">${esc(l)}</div>`).join("") + doc.warns.map((l) => `<div class="warn">${esc(l)}</div>`).join("");
  const ov = doc.overrides.length ? `<h2>Parameters changed from ${esc(doc.base)}</h2><table class="ov">` +
    doc.overrides.map(([n, e]) => `<tr><td><code>${esc(n)}</code></td><td><code>${esc(e)}</code></td></tr>`).join("") + "</table>" : "";
  const lines = reportLines(doc).map((l) => {
    const [t, r] = splitTopic(l), cls = FAIL.test(l) ? ' class="fail"' : WARN.test(l) ? ' class="warn"' : "";
    return `<p${cls}>${t ? `<b>${esc(t)}</b> ` : ""}${esc(r)}</p>`;
  }).join("\n");
  return `<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>${esc(doc.name)} - design report</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
  body { font: 14px/1.45 system-ui, -apple-system, "Segoe UI", Helvetica, Arial, sans-serif; color: #1c2430; max-width: 980px; margin: 24px auto; padding: 0 20px; }
  h1 { font-size: 24px; margin: 0 0 2px; } h2 { font-size: 17px; margin: 26px 0 8px; border-bottom: 1px solid #d5dbe3; padding-bottom: 3px; }
  h3 { font-size: 15px; margin: 6px 0; } .meta { color: #6a7584; font-size: 12px; }
  img.view { width: 100%; max-height: 460px; object-fit: contain; background: #f2f4f7; border-radius: 6px; margin-top: 14px; }
  .figs { display: flex; flex-wrap: wrap; gap: 12px 24px; } table.fig { border-collapse: collapse; min-width: 280px; max-width: 470px; flex: 1; }
  table.fig th { text-align: left; font-size: 13px; padding: 4px 0; border-bottom: 1px solid #d5dbe3; }
  table.fig td { padding: 2px 6px 2px 0; font-size: 13px; } td.num { text-align: right; font-variant-numeric: tabular-nums; } td.unit { color: #6a7584; }
  table.ov td { padding: 1px 14px 1px 0; } code { font: 12px ui-monospace, Menlo, Consolas, monospace; }
  .lines p { margin: 0 0 6px; } .fail { color: #b3261e; } .warn { color: #a05a00; } .good { color: #1e7a3a; } .bad { color: #b3261e; }
  div.fail, div.warn { margin: 2px 0; }
  @media print { body { margin: 0; max-width: none; font-size: 11px; } h2 { break-after: avoid; } img.view { max-height: 320px; } .lines p { break-inside: avoid; } }
</style></head><body>
<h1>${esc(doc.title || doc.name)}</h1>
<div class="meta">${esc(doc.name)} · based on ${esc(doc.base)} · ${esc(doc.date)} · ${esc(doc.build)}</div>
${doc.image ? `<img class="view" src="${doc.image.dataUrl}" alt="3D view">` : ""}
<h2>Key figures</h2><div class="figs">${fig}</div>
<h2>Design checks</h2>${checks}
${ov}
<h2>Report</h2><div class="lines">
${lines}
</div>
</body></html>
`;
}

// ---------------------------------------------------------------- PDF
// Helvetica / Helvetica-Bold advance widths (1/1000 em), ASCII 32..126 (the standard AFM metrics); WinAnsi extras below
const HW = [278, 278, 355, 556, 556, 889, 667, 191, 333, 333, 389, 584, 278, 333, 278, 278, 556, 556, 556, 556, 556, 556, 556, 556,
  556, 556, 278, 278, 584, 584, 584, 556, 1015, 667, 667, 722, 722, 667, 611, 778, 722, 278, 500, 667, 556, 833, 722, 778, 667, 778,
  722, 667, 611, 722, 667, 944, 667, 667, 611, 278, 278, 278, 469, 556, 333, 556, 556, 500, 556, 556, 278, 556, 556, 222, 222, 500,
  222, 833, 556, 556, 556, 556, 333, 500, 278, 556, 500, 722, 500, 500, 500, 334, 260, 334, 584];
const HB = [278, 333, 474, 556, 556, 889, 722, 238, 333, 333, 389, 584, 278, 333, 278, 278, 556, 556, 556, 556, 556, 556, 556, 556,
  556, 556, 333, 333, 584, 584, 584, 611, 975, 722, 722, 722, 722, 667, 611, 778, 722, 278, 556, 722, 611, 833, 722, 778, 667, 778,
  722, 667, 611, 722, 667, 944, 667, 667, 611, 333, 278, 333, 584, 556, 333, 556, 611, 556, 611, 556, 333, 611, 611, 278, 278, 556,
  278, 889, 611, 611, 611, 611, 389, 556, 333, 611, 556, 778, 556, 556, 500, 389, 280, 389, 584];
const WIN = { "°": [0xb0, 400], "²": [0xb2, 333], "³": [0xb3, 333], "·": [0xb7, 278], "–": [0x96, 556], "—": [0x97, 1000], "µ": [0xb5, 556],
  "×": [0xd7, 584], "±": [0xb1, 584], "é": [0xe9, 556], "ä": [0xe4, 556], "ö": [0xf6, 556], "ü": [0xfc, 556], "½": [0xbd, 834] };
const SUB = { "β": "beta", "η": "eta", "α": "alpha", "δ": "delta", "Δ": "Delta", "λ": "lambda", "Γ": "Gamma", "θ": "theta", "ε": "eps",
  "≤": "<=", "≥": ">=", "→": "->", "≈": "~", "…": "...", "’": "'", "‘": "'", "“": '"', "”": '"', "−": "-", "√": "sqrt" };
const norm = (s) => [...String(s)].map((c) => SUB[c] ?? c).join("");
const cw = (c, bold) => { const k = c.charCodeAt(0); return k >= 32 && k <= 126 ? (bold ? HB : HW)[k - 32] : (WIN[c]?.[1] ?? 556)*(bold ? 1.05 : 1); };
const tw = (s, size, bold) => [...s].reduce((a, c) => a + cw(c, bold), 0) * size / 1000;
// PDF string bytes (WinAnsi), escaped
const pstr = (s) => "(" + [...s].map((c) => {
  const k = c.charCodeAt(0);
  if (c === "\\" || c === "(" || c === ")") return "\\" + c;
  if (k >= 32 && k <= 126) return c;
  const w = WIN[c]; return w ? "\\" + w[0].toString(8).padStart(3, "0") : "?";
}).join("") + ")";
// wrap text into lines of at most width w (the first line w - first)
function wrap(s, size, w, first = 0, bold = false) {
  const out = []; let cur = "", lim = w - first;
  for (const word of s.split(/\s+/).filter(Boolean)) {
    const t = cur ? cur + " " + word : word;
    if (tw(t, size, bold) <= lim || !cur) cur = t;
    else { out.push(cur); cur = word; lim = w; }
    while (tw(cur, size, bold) > lim) {           // a word longer than the line: break it
      let n = cur.length; while (n > 1 && tw(cur.slice(0, n), size, bold) > lim) n--;
      out.push(cur.slice(0, n)); cur = cur.slice(n); lim = w;
    }
  }
  if (cur || !out.length) out.push(cur);
  return out;
}

export function reportPdf(doc) {
  const W = 595.28, H = 841.89, M = 50, CW = W - 2*M;
  const pages = []; let ops = [], y = 0;
  const newPage = () => { ops = []; pages.push(ops); y = H - M; };
  const need = (h) => { if (y - h < M + 14) newPage(); };
  const color = (c) => ops.push(`${c[0]} ${c[1]} ${c[2]} rg`);
  const text = (x, yy, s, size, bold = false, c = [0.11, 0.14, 0.19]) => {
    color(c); ops.push(`BT /${bold ? "F2" : "F1"} ${size} Tf ${x.toFixed(2)} ${yy.toFixed(2)} Td ${pstr(s)} Tj ET`);
  };
  const rule = (yy) => ops.push(`0.835 0.859 0.89 RG 0.6 w ${M} ${yy.toFixed(2)} m ${W - M} ${yy.toFixed(2)} l S`);
  const heading = (s) => { need(40); y -= 14; text(M, y - 13, s, 13, true); y -= 18; rule(y); y -= 8; };
  const para = (s, size = 9, c, topic = "") => {
    s = norm(s); topic = norm(topic);
    const tw0 = topic ? tw(topic + " ", size, true) : 0, L = wrap(s, size, CW, tw0), lh = size * 1.32;
    need(L.length * lh);
    L.forEach((l, i) => {
      y -= lh;
      if (i === 0 && topic) { text(M, y, topic, size, true, c); text(M + tw0, y, l, size, false, c); }
      else text(M, y, l, size, false, c);
    });
    y -= size * 0.35;
  };
  newPage();
  // title
  text(M, y - 18, norm(doc.title || doc.name), 18, true); y -= 26;
  for (const l of wrap(norm(`${doc.name} · based on ${doc.base} · ${doc.date} · ${doc.build}`), 8, CW)) { y -= 10; text(M, y, l, 8, false, [0.42, 0.46, 0.52]); }
  y -= 8;
  // the 3D view
  let img = null;
  if (doc.image?.jpeg) {
    const s = Math.min(CW / doc.image.w, 300 / doc.image.h), iw = doc.image.w*s, ih = doc.image.h*s;
    img = doc.image; y -= ih; ops.push(`q ${iw.toFixed(2)} 0 0 ${ih.toFixed(2)} ${(M + (CW - iw)/2).toFixed(2)} ${y.toFixed(2)} cm /Im1 Do Q`); y -= 6;
  }
  // key figures: two columns of groups
  heading("Key figures");
  const colW = (CW - 20)/2, rowH = 12;
  for (let g = 0; g < doc.figures.length; g += 2) {
    const pair = doc.figures.slice(g, g + 2), rows = Math.max(...pair.map(([, r]) => r.length)) + 1;
    need(rows*rowH + 8); const y0 = y;
    pair.forEach(([name, rs], k) => {
      const x = M + k*(colW + 20); let yy = y0 - rowH;
      text(x, yy, norm(name), 9.5, true);
      for (const [l, v, u] of rs) {
        yy -= rowH; text(x, yy, norm(l), 8.5);
        const vs = norm(String(v)); text(x + colW - 52 - tw(vs, 8.5), yy, vs, 8.5);
        text(x + colW - 46, yy, norm(u || ""), 8.5, false, [0.42, 0.46, 0.52]);
      }
    });
    y = y0 - rows*rowH - 8;
  }
  // checks
  heading("Design checks");
  para(doc.fails.length ? `${doc.fails.length} failed check${doc.fails.length > 1 ? "s" : ""}` : "All design checks pass", 10.5,
       doc.fails.length ? [0.7, 0.15, 0.12] : [0.12, 0.48, 0.23]);
  for (const l of doc.fails) para(l, 8.5, [0.7, 0.15, 0.12]);
  for (const l of doc.warns) para(l, 8.5, [0.63, 0.35, 0]);
  // overrides
  if (doc.overrides.length) {
    heading(`Parameters changed from ${doc.base}`);
    for (const [n, e] of doc.overrides) para(e, 8.5, undefined, `${n} =`);
  }
  // report lines
  heading("Report");
  for (const l of reportLines(doc)) {
    const [t, r] = splitTopic(l);
    para(r, 8.5, FAIL.test(l) ? [0.7, 0.15, 0.12] : WARN.test(l) ? [0.63, 0.35, 0] : undefined, t);
  }
  // footers
  pages.forEach((p, i) => {
    const s = norm(`${doc.name} - design report · page ${i + 1} of ${pages.length}`);
    p.push(`0.42 0.46 0.52 rg BT /F1 7.5 Tf ${(W - M - tw(s, 7.5)).toFixed(2)} ${(M - 20).toFixed(2)} Td ${pstr(s)} Tj ET`);
  });
  return pdfFile(pages, W, H, img);
}

// objects: 1 catalog, 2 pages, 3/4 fonts, 5 image, then page + content per page
function pdfFile(pages, W, H, img) {
  const enc = (s) => Uint8Array.from(s, (c) => c.charCodeAt(0) & 255);
  const chunks = [], offs = []; let len = 0;
  const put = (b) => { if (typeof b === "string") b = enc(b); chunks.push(b); len += b.length; };
  const obj = (n, body, stream) => {
    offs[n] = len; put(`${n} 0 obj\n`);
    if (stream) { put(`${body.replace(/>>$/, "")} /Length ${stream.length} >>\nstream\n`); put(stream); put("\nendstream"); }
    else put(body);
    put("\nendobj\n");
  };
  put("%PDF-1.4\n%\xe2\xe3\xcf\xd3\n");
  const first = 6, kids = pages.map((_, i) => `${first + 2*i} 0 R`).join(" ");
  obj(1, "<< /Type /Catalog /Pages 2 0 R >>");
  obj(2, `<< /Type /Pages /Kids [${kids}] /Count ${pages.length} >>`);
  obj(3, "<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>");
  obj(4, "<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold /Encoding /WinAnsiEncoding >>");
  if (img) obj(5, `<< /Type /XObject /Subtype /Image /Width ${img.w} /Height ${img.h} /ColorSpace /DeviceRGB /BitsPerComponent 8 /Filter /DCTDecode >>`, img.jpeg);
  else obj(5, "<< >>");
  const res = `<< /Font << /F1 3 0 R /F2 4 0 R >>${img ? " /XObject << /Im1 5 0 R >>" : ""} >>`;
  pages.forEach((p, i) => {
    obj(first + 2*i, `<< /Type /Page /Parent 2 0 R /MediaBox [0 0 ${W} ${H}] /Resources ${res} /Contents ${first + 2*i + 1} 0 R >>`);
    obj(first + 2*i + 1, "<< >>", enc(p.join("\n")));
  });
  const n = first + 2*pages.length, xref = len;
  put(`xref\n0 ${n}\n0000000000 65535 f \n` + offs.slice(1, n).map((o) => `${String(o).padStart(10, "0")} 00000 n \n`).join(""));
  put(`trailer\n<< /Size ${n} /Root 1 0 R >>\nstartxref\n${xref}\n%%EOF\n`);
  const out = new Uint8Array(len); let o = 0;
  for (const c of chunks) { out.set(c, o); o += c.length; }
  return out;
}
