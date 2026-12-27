// =====================================================================
//  Design report, 3: the document. The report's Markdown (report_data.js) -> a standalone HTML page in the style of
//  `make report` (tools/report.css) and an A4 PDF (no libraries)
// =====================================================================
//  reportHtml(md, figs, {title, name}), reportPdf(md, figs, {name}), reportText(md)
//  figs: image name in the Markdown -> a chart (report_charts.js) or a picture { dataUrl, jpeg (Uint8Array), w, h }
//  Markdown subset: # headings, paragraphs, > notes with * items, | tables |, ![images], ``` blocks, <details>, and inline
//  **bold**, *italic*, `code`, [links](#anchor).
//  The PDF: standard fonts (Helvetica family, Courier, Symbol for Greek and mathematical characters), charts as vectors.
// =====================================================================
import CSS from "../../tools/report.css";
import { figSvg } from "./report_charts.js";

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);

// ---------------------------------------------------------------- Markdown
// inline text -> runs [{s, b, i, c, href}]
export function inline(src) {
  const out = []; let b = false, i = false, cur = "";
  const push = (x = {}) => { if (cur) out.push({ s: cur, b, i, ...x }); cur = ""; };
  for (let k = 0; k < src.length; k++) {
    const ch = src[k];
    if (ch === "\\" && /[|*\\`[\]]/.test(src[k + 1] || "")) { cur += src[++k]; continue; }
    if (ch === "`") { const e = src.indexOf("`", k + 1); if (e > 0) { push(); cur = src.slice(k + 1, e); push({ c: true }); k = e; continue; } }
    if (ch === "[") { const m = src.slice(k).match(/^\[([^\]]+)\]\((#[^)]+)\)/); if (m) { push(); for (const r of inline(m[1])) out.push({ ...r, b: b || r.b, i: i || r.i, href: m[2] }); k += m[0].length - 1; continue; } }
    if (ch === "*") {
      let n = 1; while (src[k + n] === "*") n++;
      const prev = src[k - 1] || " ", next = src[k + n] || " ", open = /\S/.test(next) && !/[\p{L}\p{N}]/u.test(prev), close = /\S/.test(prev) && !/[\p{L}\p{N}]/u.test(next);
      if (n <= 3 && ((n !== 1 && b) || (n !== 2 && i) ? close : open)) { push(); if (n !== 1) b = !b; if (n !== 2) i = !i; k += n - 1; continue; }
      cur += "*".repeat(n); k += n - 1; continue;
    }
    cur += ch;
  }
  push();
  return out;
}
const cells = (l) => l.trim().replace(/^\|/, "").replace(/\|$/, "").split(/(?<!\\)\|/).map((c) => c.trim());
// Markdown -> blocks [{t: "h", n, text, id} | {t: "p", text} | {t: "img", alt, src} | {t: "table", head, align, rows} | {t: "note", title, items} | {t: "pre", lines} | {t: "details", title} | {t: "/details"}]
export function blocks(md) {
  const L = md.split("\n"), out = [];
  for (let k = 0; k < L.length; k++) {
    const l = L[k]; let m;
    if (!l.trim()) continue;
    if ((m = l.match(/^(#{1,4}) (.*)$/))) out.push({ t: "h", n: m[1].length, text: m[2], id: m[2].toLowerCase().replace(/–/g, "-").replace(/[^\p{L}\p{N}\- _]/gu, "").replace(/ /g, "-") });
    else if ((m = l.match(/^!\[([^\]]*)\]\(([^)]+)\)$/))) out.push({ t: "img", alt: m[1], src: m[2] });
    else if (l.startsWith("```")) { const lines = []; while (++k < L.length && !L[k].startsWith("```")) lines.push(L[k]); out.push({ t: "pre", lines }); }
    else if ((m = l.match(/^<details><summary>(.*)<\/summary>/))) out.push({ t: "details", title: m[1] });
    else if (l.startsWith("</details>")) out.push({ t: "/details" });
    else if (l.startsWith("|")) {
      const head = cells(l), align = cells(L[++k]).map((c) => (/^:.*:$/.test(c) ? "center" : /:$/.test(c) ? "right" : "left")), rows = [];
      while (L[k + 1]?.startsWith("|")) rows.push(cells(L[++k]));
      out.push({ t: "table", head, align, rows });
    } else if (l.startsWith(">")) {
      const items = []; let title = "";
      for (; k < L.length && L[k].startsWith(">"); k++) { const s = L[k].slice(1).trim(); if (s.startsWith("* ")) items.push(s.slice(2)); else if (s) title = s; }
      k--; out.push({ t: "note", title, items });
    } else out.push({ t: "p", text: l });
  }
  return out;
}

// ---------------------------------------------------------------- HTML
// the browser's additions to tools/report.css: contents as a bar, explanations as asides, status marks, figures as cards
const WEB_CSS = `
h1 { margin-bottom: 0.15em; } h1 + p { color: var(--muted); font-size: 0.88em; margin-top: 0; }
nav.toc { display: flex; flex-wrap: wrap; gap: 6px; margin: 1em 0 1.4em; }
nav.toc a { padding: 3px 11px; border-radius: 14px; background: #eaf2fc; font-size: 0.86em; }
p.why { margin: 0.8em 0 1.2em; padding: 0.7em 1em; background: #f6f8fb; border-left: 3px solid #a9c8ef; border-radius: 0 6px 6px 0;
        color: var(--ink2); font-size: 0.92em; max-width: 76em; }
p.why em { font-style: normal; } p.why strong { color: var(--ink); }
figure svg, figure img { border-radius: 6px; }
table.wide { display: table; width: 100%; } table.wide td:nth-child(1) { font-weight: 600; white-space: normal; min-width: 11em; } table.wide td:nth-child(2) { white-space: nowrap; }
table.wide ul { margin: 0; padding-left: 1.1em; } table.wide li { margin: 0 0 2px; }
.st { display: inline-block; padding: 0 8px; border-radius: 9px; font-size: 0.92em; font-weight: 600; }
.st.ok { color: #146c2e; background: #e4f5e8; } .st.ok::before { content: "✓ "; }
.st.note { color: #7a4a00; background: #fff1d6; } .st.note::before { content: "! "; }
.st.failed { color: #b3261e; background: #fde8e6; } .st.failed::before { content: "✕ "; }
@media (max-width: 700px) { body { padding: 16px; } table.wide { display: block; } }
@media print { p.why { background: none; } nav.toc a { background: none; padding: 0 6px 0 0; } }
`;
const statusMark = (s) => { const t = s.replace(/\*/g, ""), k = { ok: "ok", note: "note", warning: "note", FAILED: "failed" }[t]; return k ? `<span class="st ${k}">${esc(t.toLowerCase())}</span>` : spans(s); };
// "a; b; c" outside brackets -> a list
const listed = (s) => { const out = [""]; let d = 0; for (const ch of s) { if ("([".includes(ch)) d++; if (")]".includes(ch)) d = Math.max(0, d - 1); if (ch === ";" && !d) out.push(""); else out[out.length - 1] += ch; } return out.length < 2 ? spans(s) : `<ul>${out.map((q) => `<li>${spans(q.trim())}</li>`).join("")}</ul>`; };
const spans = (s) => inline(s).map((r) => {
  let h = esc(r.s);
  if (r.c) h = `<code>${h}</code>`;
  if (r.b) h = `<strong>${h}</strong>`;
  if (r.href) h = `<a href="${esc(r.href)}">${h}</a>`;
  return r.i ? `<em>${h}</em>` : h;
}).join("").replace(/<\/em><em>/g, "");
export function reportHtml(md, figs, { title }) {
  const body = blocks(md).map((q) => {
    if (q.t === "h") return `<h${q.n} id="${esc(q.id)}">${spans(q.text)}</h${q.n}>`;
    if (q.t === "p" && q.text.startsWith("**Contents:**")) return `<nav class="toc">${spans(q.text.replace("**Contents:**", "")).match(/<a [^]*?<\/a>/g).join("")}</nav>`;
    if (q.t === "p") return `<p${/^\*[^*][^]*\*$/.test(q.text) ? ' class="why"' : ""}>${spans(q.text)}</p>`;
    if (q.t === "img") { const f = figs[q.src]; return !f ? `<p><em>(${esc(q.alt)}: not generated)</em></p>` : `<figure>${f.ops ? figSvg(f, q.alt) : `<img src="${f.dataUrl}" alt="${esc(q.alt)}">`}</figure>`; }
    if (q.t === "pre") return `<pre><code>${esc(q.lines.join("\n"))}</code></pre>`;
    if (q.t === "details") return `<details><summary>${esc(q.title)}</summary>`;
    if (q.t === "/details") return "</details>";
    if (q.t === "note") return `<blockquote><p>${spans(q.title)}</p><ul>${q.items.map((i) => `<li>${spans(i)}</li>`).join("")}</ul></blockquote>`;
    const stat = q.head.indexOf("status"), det = q.head.indexOf("details");
    const row = (c, tag) => `<tr>${c.map((s, i) => `<${tag} style="text-align: ${q.align[i]};">${tag === "td" && i === stat ? statusMark(s) : tag === "td" && i === det ? listed(s) : spans(s)}</${tag}>`).join("")}</tr>`;
    return `<table${stat >= 0 ? ' class="wide"' : ""}><thead>${row(q.head, "th")}</thead><tbody>${q.rows.map((r) => row(r, "td")).join("\n")}</tbody></table>`;
  }).join("\n");
  return `<!DOCTYPE html>\n<html lang="en"><head><meta charset="utf-8"><title>${esc(title)}</title>\n<meta name="viewport" content="width=device-width, initial-scale=1">\n<style>\n${CSS}${WEB_CSS}</style></head><body>\n${body}\n</body></html>\n`;
}

// ---------------------------------------------------------------- plain text
// the same document for a terminal or an e-mail: 100 columns, aligned tables, wrapped paragraphs (the pictures left out)
export function reportText(md, W = 100) {
  const plain = (s) => inline(s).map((r) => r.s).join(""), len = (s) => [...s].length, out = [];
  const wrap = (s, w) => { const L = [""]; for (let q of s.split(/\s+/).filter(Boolean)) { if (L[L.length - 1] && len(L[L.length - 1]) + 1 + len(q) > w) L.push(""); while (len(q) > w) { L[L.length - 1] = [...q].slice(0, w).join(""); q = [...q].slice(w).join(""); L.push(""); } L[L.length - 1] += (L[L.length - 1] ? " " : "") + q; } return L; };
  const pad = (s, w, right) => (right ? " ".repeat(Math.max(0, w - len(s))) + s : s + " ".repeat(Math.max(0, w - len(s))));
  const B = blocks(md);
  B.forEach((q, bi) => {
    if (q.t === "h") {
      let e = bi + 1; while (B[e]?.t === "img") e++;
      if (q.n > 2 && e > bi + 1 && (!B[e] || B[e].t === "h")) return;                       // a heading of pictures only
      const s = plain(q.text); if (out.length && out[out.length - 1] !== "") out.push(""); if (q.n <= 2) out.push(...(q.n === 1 ? [] : [""]), q.n === 1 ? s : s.toUpperCase(), (q.n === 1 ? "=" : "-").repeat(q.n === 1 ? len(s) : W), ""); else out.push(q.n === 3 ? `${s}` : `  ${s}`, `${q.n === 3 ? "" : "  "}${"~".repeat(len(s))}`); }
    else if (q.t === "p") { if (!q.text.startsWith("**Contents:**")) out.push(...wrap(plain(q.text), W), ""); }
    else if (q.t === "note") { out.push(plain(q.title).toUpperCase()); for (const i of q.items) out.push(...wrap(plain(i), W - 4).map((l, k) => (k ? "    " : "  * ") + l)); out.push(""); }
    else if (q.t === "pre") out.push(...q.lines.map((l) => "  " + l), "");
    else if (q.t === "table") {
      const rows = [q.head, ...q.rows].map((r) => q.head.map((_, i) => plain(r[i] ?? ""))), n = q.head.length, cols = q.head.map((_, i) => Math.max(1, ...rows.map((r) => len(r[i]))));
      for (let guard = 0; cols.reduce((a, b) => a + b, 0) + 2 * (n - 1) > W && guard < 2000; guard++) cols[cols.indexOf(Math.max(...cols))]--;     // the widest column wraps
      rows.forEach((r, k) => {
        if (!k && r.filter((s) => s.trim()).length < 2) return;
        const L = r.map((s, i) => wrap(s, cols[i])), h = Math.max(...L.map((l) => l.length));
        for (let j = 0; j < h; j++) out.push(L.map((l, i) => pad(l[j] ?? "", cols[i], q.align[i] === "right" && n > 2)).join("  ").trimEnd());
        if (!k) out.push(cols.map((w) => "-".repeat(w)).join("  "));
      });
      out.push("");
    }
  });
  return out.join("\n").replace(/\n{4,}/g, "\n\n\n") + "\n";
}

// ---------------------------------------------------------------- PDF: fonts
// Helvetica / Helvetica-Bold advance widths (1/1000 em), ASCII 32..126 (the standard AFM metrics; the oblique fonts have the same)
const HW = [278, 278, 355, 556, 556, 889, 667, 191, 333, 333, 389, 584, 278, 333, 278, 278, 556, 556, 556, 556, 556, 556, 556, 556,
  556, 556, 278, 278, 584, 584, 584, 556, 1015, 667, 667, 722, 722, 667, 611, 778, 722, 278, 500, 667, 556, 833, 722, 778, 667, 778,
  722, 667, 611, 722, 667, 944, 667, 667, 611, 278, 278, 278, 469, 556, 333, 556, 556, 500, 556, 556, 278, 556, 556, 222, 222, 500,
  222, 833, 556, 556, 556, 556, 333, 500, 278, 556, 500, 722, 500, 500, 500, 334, 260, 334, 584];
const HB = [278, 333, 474, 556, 556, 889, 722, 238, 333, 333, 389, 584, 278, 333, 278, 278, 556, 556, 556, 556, 556, 556, 556, 556,
  556, 556, 333, 333, 584, 584, 584, 611, 975, 722, 722, 722, 722, 667, 611, 778, 722, 278, 556, 722, 611, 833, 722, 778, 667, 778,
  722, 667, 611, 722, 667, 944, 667, 667, 611, 333, 278, 333, 584, 556, 333, 556, 611, 556, 611, 556, 333, 611, 611, 278, 278, 556,
  278, 889, 611, 611, 611, 611, 389, 556, 333, 611, 556, 778, 556, 556, 500, 389, 280, 389, 584];
const WIN = { "°": [0xb0, 400], "²": [0xb2, 333], "³": [0xb3, 333], "¹": [0xb9, 333], "·": [0xb7, 278], "–": [0x96, 556], "—": [0x97, 1000], "µ": [0xb5, 556], "×": [0xd7, 584], "±": [0xb1, 584],
  "é": [0xe9, 556], "ä": [0xe4, 556], "ö": [0xf6, 556], "ü": [0xfc, 556], "ß": [0xdf, 611], "½": [0xbd, 834], "…": [0x85, 1000], "’": [0x92, 222], "‘": [0x91, 222], "“": [0x93, 333], "”": [0x94, 333], "•": [0x95, 350], "−": [0x96, 556] };
// the Symbol font: code, width
const SYM = { "α": [0x61, 631], "β": [0x62, 549], "γ": [0x67, 411], "δ": [0x64, 494], "ε": [0x65, 439], "ζ": [0x7a, 494], "η": [0x68, 603], "θ": [0x71, 521], "λ": [0x6c, 549], "μ": [0x6d, 576], "π": [0x70, 549], "ρ": [0x72, 549],
  "σ": [0x73, 603], "φ": [0x66, 521], "ω": [0x77, 686], "Δ": [0x44, 612], "Γ": [0x47, 603], "Λ": [0x4c, 686], "Ω": [0x57, 768], "≤": [0xa3, 549], "≥": [0xb3, 549], "→": [0xae, 987], "←": [0xac, 987], "↔": [0xab, 1042],
  "∝": [0xb5, 713], "√": [0xd6, 549], "≈": [0xbb, 549], "∞": [0xa5, 713], "≠": [0xb9, 549] };
const SUB = { "⁻": "-", "⁶": "^6", "⁰": "0", "\u00a0": " ", "\t": "  " };
const norm = (s) => String(s).replace(/⁻⁶/g, "^-6").replace(/[⁻⁶⁰\u00a0\t]/g, (c) => SUB[c]);
// font of a run: F1 Helvetica, F2 bold, F3 oblique, F4 bold oblique, F5 Courier, F6 Symbol
const fontOf = (r) => (r.c ? "F5" : r.b ? (r.i ? "F4" : "F2") : r.i ? "F3" : "F1");
const cw = (c, font) => {
  if (SYM[c]) return SYM[c][1];
  if (font === "F5") return 600;
  const k = c.charCodeAt(0), bold = font === "F2" || font === "F4";
  return k >= 32 && k <= 126 ? (bold ? HB : HW)[k - 32] : WIN[c]?.[1] ?? 556;
};
const tw = (s, size, font = "F1") => { let a = 0; for (const c of s) a += cw(c, font); return a * size / 1000; };
const byte = (k) => (k === 40 || k === 41 || k === 92 ? "\\" + String.fromCharCode(k) : k >= 32 && k <= 126 ? String.fromCharCode(k) : "\\" + k.toString(8).padStart(3, "0"));
// text operators for a string: pieces of the font and of Symbol
function showText(s, font, size) {
  const out = []; let cur = "", f = null;
  const flush = () => { if (cur) out.push(`/${f} ${size} Tf (${cur}) Tj`); cur = ""; };
  for (const c of s) {
    const q = SYM[c] ? "F6" : font, k = c.charCodeAt(0);
    if (q !== f) { flush(); f = q; }
    cur += SYM[c] ? byte(SYM[c][0]) : k >= 32 && k <= 126 ? byte(k) : WIN[c] ? byte(WIN[c][0]) : "?";
  }
  flush();
  return out.join(" ");
}
const rgb = (h) => [1, 3, 5].map((i) => (parseInt(h.slice(i, i + 2), 16) / 255).toFixed(3)).join(" ");
const INK = "#1b1b1a", INK2 = "#52514e", MUTED = "#8c8b86", RULE = "#dcdbd6", BAND = "#f4f3ef", ZEBRA = "#fafaf8", ACCENT = "#2a78d6";

// runs -> words [{parts: [{s, font, color}], w, sp (width of the space before)}]
function words(runs, size, color) {
  const out = []; let gap = 0, open = false;
  for (const r of runs) {
    const font = fontOf(r), sz = r.c ? size * 0.92 : size, col = r.href ? ACCENT : r.i ? INK2 : color;
    for (const tok of norm(r.s).split(/( +)/)) {
      if (!tok) continue;
      if (/^ +$/.test(tok)) { gap = tw(" ", size, font) * (r.c ? tok.length * 0.6 : 1); open = false; continue; }
      const part = { s: tok, font, size: sz, color: col, code: r.c, w: tw(tok, sz, font) };
      if (open) { const w = out[out.length - 1]; w.parts.push(part); w.w += part.w; } else out.push({ parts: [part], w: part.w, sp: out.length ? gap : 0 });
      open = true; gap = 0;
    }
  }
  return out;
}
// words -> lines of at most width w (too long words are broken)
function lines(ws, w) {
  const out = []; let cur = [], x = 0;
  const flush = () => { if (cur.length) out.push(cur); cur = []; x = 0; };
  for (const word of ws) {
    let q = word;
    if (cur.length && x + q.sp + q.w > w) flush();
    while (q.w > w + 0.01) {
      const head = [], tail = []; let used = 0, full = false;
      for (const p of q.parts) {
        if (full) { tail.push(p); continue; }
        if (used + p.w <= w) { head.push(p); used += p.w; continue; }
        let n = 0, a = 0; const ch = [...p.s];
        while (n < ch.length) { const d = cw(ch[n], p.font) * p.size / 1000; if (used + a + d > w && (n || head.length)) break; a += d; n++; }
        if (n) head.push({ ...p, s: ch.slice(0, n).join(""), w: a });
        if (n < ch.length) tail.push({ ...p, s: ch.slice(n).join(""), w: p.w - a });
        full = true;
      }
      out.push([{ parts: head, w: used, sp: 0 }]);
      if (!tail.length) { q = null; break; }
      q = { parts: tail, w: tail.reduce((s, p) => s + p.w, 0), sp: 0 };
    }
    if (q) { x += (cur.length ? q.sp : 0) + q.w; cur.push(q); }
  }
  flush();
  return out.length ? out : [[]];
}
const lineW = (l) => l.reduce((s, q, i) => s + q.w + (i ? q.sp : 0), 0);

// ---------------------------------------------------------------- PDF: layout
export function reportPdf(md, figs, { name }) {
  const W = 595.28, H = 841.89, M = 34, TOP = 40, BOT = 46, CW = W - 2 * M;
  const FH = (f) => (f.h > 520 ? 460 : 298);          // the tallest a figure gets (the sheet of key figures more)
  const pages = [], images = []; let ops, y;
  const newPage = () => { ops = []; pages.push(ops); y = H - TOP; };
  const need = (h) => { if (y - h < BOT) newPage(); };
  const fill = (x, yy, w, h, c) => ops.push(`${rgb(c)} rg ${x.toFixed(2)} ${yy.toFixed(2)} ${w.toFixed(2)} ${h.toFixed(2)} re f`);
  const rule = (yy, c = RULE, w = 1, x0 = M, x1 = W - M) => ops.push(`${rgb(c)} RG ${w} w ${x0.toFixed(2)} ${yy.toFixed(2)} m ${x1.toFixed(2)} ${yy.toFixed(2)} l S`);
  const put = (l, x, yy) => {
    for (const [i, q] of l.entries()) {
      if (i) x += q.sp;
      for (const p of q.parts) { ops.push(`BT ${rgb(p.color)} rg 1 0 0 1 ${x.toFixed(2)} ${yy.toFixed(2)} Tm ${showText(p.s, p.font, p.size)} ET`); x += p.w; }
    }
  };
  const para = (text, { size = 9.5, color = INK, x = M, w = CW, gap = 0.7, keep = 2 } = {}) => {
    const L = lines(words(typeof text === "string" ? inline(text) : text, size, color), w), lh = size * 1.42;
    need(Math.min(L.length, keep) * lh);
    for (const l of L) { need(lh); y -= lh; put(l, x, y + size * 0.3); }
    y -= size * gap;
  };
  const table = (q) => {
    const n = q.head.length, size = 7.6, px = 5, py = 2.6, lh = size * 1.32, kv = n === 2;
    const cell = (s, head, i) => words(inline(s).map((r) => (head ? { ...r, b: true } : r)), size, kv && i === 0 && !head ? INK2 : INK);
    const all = [q.head, ...q.rows].map((r, ri) => q.head.map((_, i) => cell(r[i] ?? "", ri === 0, i)));
    const nat = q.head.map((_, i) => Math.max(...all.map((r) => lineW(r[i]))) + 2 * px + 0.5), least = q.head.map((_, i) => Math.min(nat[i], 150, Math.max(...all.map((r) => Math.max(0, ...r[i].map((v) => v.w)))) + 2 * px + 0.5));
    let cols = nat;
    if (nat.reduce((a, b) => a + b, 0) > CW) {           // too wide: every column its longest word, the rest shared by what is missing
      const lo = least.map((v, i) => (q.align[i] === "right" ? nat[i] : v)), miss = nat.map((v, i) => v - lo[i]), rest = Math.max(0, CW - lo.reduce((a, b) => a + b, 0)), sum = miss.reduce((a, b) => a + b, 0) || 1;
      cols = lo.map((v, i) => v + rest * miss[i] / sum);
      const over = CW / cols.reduce((a, b) => a + b, 0); if (over < 1) cols = cols.map((v) => v * over);
    }
    const TW = cols.reduce((a, b) => a + b, 0);
    const draw = (r, ri) => {
      const L = r.map((c, i) => lines(c, cols[i] - 2 * px)), h = Math.max(...L.map((l) => l.length)) * lh + 2 * py;
      if (y - h < BOT) { newPage(); if (ri > 0) draw(all[0], 0); }
      if (ri === 0) fill(M, y - h, TW, h, BAND); else if (ri % 2 === 0) fill(M, y - h, TW, h, ZEBRA);
      let x = M;
      L.forEach((l, i) => {
        l.forEach((ln, k) => { const wl = lineW(ln), right = q.align[i] === "right" && !kv; put(ln, right ? x + cols[i] - px - wl : q.align[i] === "center" ? x + (cols[i] - wl) / 2 : x + px, y - py - lh * k - size * 0.98); });
        x += cols[i];
      });
      y -= h; rule(y, RULE, ri === 0 ? 1.4 : 0.6, M, M + TW);
    };
    y -= 2; need(4 * lh + 8 * py); all.forEach(draw); y -= 9;
  };
  const figure = (f) => {
    const s = Math.min(CW / f.w, FH(f) / f.h), w = f.w * s, h = f.h * s, x0 = M + (CW - w) / 2;
    need(h + 12); y -= h + 4;
    if (!f.ops) { images.push(f); ops.push(`q ${w.toFixed(2)} 0 0 ${h.toFixed(2)} ${x0.toFixed(2)} ${y.toFixed(2)} cm /Im${images.length} Do Q`); y -= 8; return; }
    fill(x0, y, w, h, "#fcfcfb");
    // the chart in its own frame: points, y up from the bottom edge
    ops.push(`q ${s.toFixed(5)} 0 0 ${s.toFixed(5)} ${x0.toFixed(2)} ${y.toFixed(2)} cm`);
    const P = ([x, yy]) => `${x.toFixed(2)} ${(f.h - yy).toFixed(2)}`;
    for (const o of f.ops) {
      if (o.t === "hit") continue;
      if (o.t === "line") ops.push(`${rgb(o.color)} RG ${o.w} w ${o.dash ? "0 J" : o.w >= 1.5 && o.pts.length > 2 ? "1 J 1 j" : "0 J"} [${o.dash ? o.dash.join(" ") : ""}] 0 d ${o.pts.map((p, i) => `${P(p)} ${i ? "l" : "m"}`).join(" ")} S`);
      else if (o.t === "poly") ops.push(`${rgb(o.fill)} rg ${o.pts.map((p, i) => `${P(p)} ${i ? "l" : "m"}`).join(" ")} h f`);
      else if (o.t === "dot") {
        const k = 0.5523 * o.r, { x, y: q, r } = o;
        ops.push(`${rgb(o.fill)} rg ${rgb(o.edge)} RG ${o.ew} w [] 0 d ${P([x + r, q])} m ${P([x + r, q + k])} ${P([x + k, q + r])} ${P([x, q + r])} c ${P([x - k, q + r])} ${P([x - r, q + k])} ${P([x - r, q])} c ` +
          `${P([x - r, q - k])} ${P([x - k, q - r])} ${P([x, q - r])} c ${P([x + k, q - r])} ${P([x + r, q - k])} ${P([x + r, q])} c b`);
      } else {
        const t = norm(o.s), font = o.bold ? "F2" : "F1", wt = tw(t, o.size, font), d = o.anchor === "middle" ? wt / 2 : o.anchor === "end" ? wt : 0;
        ops.push(`BT ${rgb(o.color)} rg ${o.rot ? `0 1 -1 0 ${o.x.toFixed(2)} ${(f.h - o.y - d).toFixed(2)}` : `1 0 0 1 ${(o.x - d).toFixed(2)} ${(f.h - o.y).toFixed(2)}`} Tm ${showText(t, font, o.size)} ET`);
      }
    }
    ops.push("Q"); y -= 8;
  };

  newPage();
  const B = blocks(md);
  B.forEach((q, bi) => {
    if (q.t === "h") {
      const size = [0, 18, 13, 11, 9.5][q.n], nx = B[bi + 1], f = nx?.t === "img" && figs[nx.src];
      const follow = f ? Math.min(CW / f.w, FH(f) / f.h) * f.h + 14 : nx?.t === "h" || nx?.t === "table" ? 90 : 50;     // a heading stays with what follows
      if (q.n > 1 && y < H - TOP - 1) y -= size * 0.9;
      need(size * 1.5 + follow);
      for (const l of lines(words([{ s: q.text.replace(/`/g, ""), b: true }], size, q.n === 4 ? INK2 : INK), CW)) { y -= size * 1.3; put(l, M, y + size * 0.25); }
      if (q.n === 2) { y -= 3; rule(y, RULE, 1.5); }
      y -= q.n === 1 ? 8 : 6;
    } else if (q.t === "p") para(q.text);
    else if (q.t === "table") table(q);
    else if (q.t === "img") { if (figs[q.src]) figure(figs[q.src]); }
    else if (q.t === "details") para([{ s: q.title, b: true }], { size: 9, color: INK2, gap: 0.3 });
    else if (q.t === "pre") for (const l of q.lines) para([{ s: l }], { size: 7.4, gap: 0.12, color: INK2 });
    else if (q.t === "note") {
      const size = 9, w = CW - 30, lh = size * 1.42, its = q.items.map((i) => lines(words(inline(i), size, INK), w)), h = its.reduce((s, l) => s + l.length * lh + 2, 0) + lh + 14;
      need(h + 6); y -= 4;
      fill(M, y - h, CW, h, "#fff7e0"); fill(M, y - h, 3, h, "#e0b84a");
      let yy = y - 7 - lh; put(lines(words(inline(q.title), size, INK), w)[0], M + 12, yy + size * 0.3);
      for (const l of its) { yy -= 2; put(words([{ s: "•" }], size, INK), M + 14, yy - lh + size * 0.3); for (const ln of l) { yy -= lh; put(ln, M + 24, yy + size * 0.3); } }
      y -= h + 6;
    }
  });
  pages.forEach((p, i) => {
    const s = `${i + 1} / ${pages.length}`;
    p.push(`BT ${rgb(MUTED)} rg 1 0 0 1 ${(W - M - tw(s, 8)).toFixed(2)} 24 Tm ${showText(s, "F1", 8)} ET BT 1 0 0 1 ${M} 24 Tm ${showText(norm(`${name}: design report`), "F1", 8)} ET`);
  });
  return pdfFile(pages, W, H, images);
}

// objects: 1 catalog, 2 pages, 3-8 fonts, then the images, then page + content per page
function pdfFile(pages, W, H, images) {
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
  const im0 = 9, first = im0 + images.length, kids = pages.map((_, i) => `${first + 2 * i} 0 R`).join(" ");
  obj(1, "<< /Type /Catalog /Pages 2 0 R >>");
  obj(2, `<< /Type /Pages /Kids [${kids}] /Count ${pages.length} >>`);
  ["Helvetica", "Helvetica-Bold", "Helvetica-Oblique", "Helvetica-BoldOblique", "Courier"].forEach((f, i) => obj(3 + i, `<< /Type /Font /Subtype /Type1 /BaseFont /${f} /Encoding /WinAnsiEncoding >>`));
  obj(8, "<< /Type /Font /Subtype /Type1 /BaseFont /Symbol >>");
  images.forEach((g, i) => obj(im0 + i, `<< /Type /XObject /Subtype /Image /Width ${g.w} /Height ${g.h} /ColorSpace /DeviceRGB /BitsPerComponent 8 /Filter /DCTDecode >>`, g.jpeg));
  const res = `<< /Font << ${[1, 2, 3, 4, 5, 6].map((k) => `/F${k} ${k + 2} 0 R`).join(" ")} >>${images.length ? ` /XObject << ${images.map((_, i) => `/Im${i + 1} ${im0 + i} 0 R`).join(" ")} >>` : ""} >>`;
  pages.forEach((p, i) => {
    obj(first + 2 * i, `<< /Type /Page /Parent 2 0 R /MediaBox [0 0 ${W} ${H}] /Resources ${res} /Contents ${first + 2 * i + 1} 0 R >>`);
    obj(first + 2 * i + 1, "<< >>", enc(p.join("\n")));
  });
  const n = first + 2 * pages.length, xref = len;
  put(`xref\n0 ${n}\n0000000000 65535 f \n` + offs.slice(1, n).map((o) => `${String(o).padStart(10, "0")} 00000 n \n`).join(""));
  put(`trailer\n<< /Size ${n} /Root 1 0 R >>\nstartxref\n${xref}\n%%EOF\n`);
  const out = new Uint8Array(len); let o = 0;
  for (const c of chunks) { out.set(c, o); o += c.length; }
  return out;
}
