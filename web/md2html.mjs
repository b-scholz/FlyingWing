#!/usr/bin/env node
// =====================================================================
//  Markdown report -> HTML page: tools/export_report.py uses it where pandoc is not installed
// =====================================================================
//  usage: node web/md2html.mjs --css report.css --mode html|pdf --title "..." --out page.html a.md [b.md ...]
//  mode html: links to the sibling documents (fem.md) point at their pages (fem.html; README.md: report.html)
//  mode pdf: the documents follow each other in one page, links to them point at their first heading
//  Headings get GitHub's ids, as the reports' contents links expect.
// =====================================================================
import fs from "fs";
import path from "path";
import { Marked } from "marked";

const opt = { mode: "html", title: "", css: "", out: "" }, inputs = [];
for (let a = process.argv.slice(2); a.length;) { const x = a.shift(); if (x.startsWith("--")) opt[x.slice(2)] = a.shift(); else inputs.push(x); }
if (!opt.out || !inputs.length) { console.error("usage: node web/md2html.mjs --css report.css --mode html|pdf --title T --out page.html a.md [b.md ...]"); process.exit(2); }

const seen = new Map(), first = {};                 // first: document -> id of its first heading
const plain = (html) => html.replace(/<[^>]*>/g, "").replace(/&lt;/g, "<").replace(/&gt;/g, ">").replace(/&quot;/g, '"').replace(/&#39;/g, "'").replace(/&amp;/g, "&");
const slug = (t) => { const s = t.toLowerCase().trim().replace(/[^\p{L}\p{N}\p{M}_\- ]/gu, "").replace(/ /g, "-"), n = seen.get(s) ?? 0; seen.set(s, n + 1); return n ? `${s}-${n}` : s; };
let doc = "";
const md = new Marked({ gfm: true, renderer: { heading({ tokens, depth }) {
  const t = this.parser.parseInline(tokens), id = slug(plain(t)); first[doc] ??= id;
  return `<h${depth} id="${id}">${t}</h${depth}>\n`; } } });
const body = inputs.map((f) => { doc = path.basename(f); return md.parse(fs.readFileSync(f, "utf8")); }).join("\n")
  .replace(/href="([\w-]+\.md)(#[^"]*)?"/g, (all, f, frag) => {
    if (opt.mode === "pdf") return first[f] ? `href="${frag || "#" + first[f]}"` : all;
    return fs.existsSync(path.join(path.dirname(inputs[0]), f)) ? `href="${f === "README.md" ? "report" : f.slice(0, -3)}.html${frag || ""}"` : all; });
const esc = (s) => s.replace(/&/g, "&amp;").replace(/</g, "&lt;");
fs.writeFileSync(opt.out, `<!DOCTYPE html>\n<html lang="en">\n<head>\n<meta charset="utf-8">\n<meta name="viewport" content="width=device-width, initial-scale=1">\n<title>${esc(opt.title)}</title>\n<style>\n${opt.css ? fs.readFileSync(opt.css, "utf8") : ""}\n</style>\n</head>\n<body>\n${body}\n</body>\n</html>\n`);
