#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""HTML and PDF versions of a design's report folder (output/<design>/report).

  report.html   the design report (README.md), styled (tools/report.css, embedded), its images next to it
  fem.html      the structural analysis (fem.md), if present
  fc.html       the flight-controller parameters (fc.md), if present
  aeroelastic.html  flutter, divergence and the hinge placement (aeroelastic.md), if present
  flight.html, service.html, spars.html, propulsion.html   the other analyses, if present
  report.pdf    both in one A4 document (design report, then the FEM report on a new page): headless
                Google Chrome / Chromium prints the HTML with the print styles (page numbers, no broken
                table rows or figures, wide tables in a smaller font)

Links between the documents follow the format (README.md <-> fem.md become report.html <-> fem.html, in the PDF
anchors); the contents links use GitHub-style heading ids, as in the markdown.

usage: tools/export_report.py output/<design>/report [--html] [--pdf] [--chrome PATH]
"""
import argparse, os, shutil, subprocess, sys, tempfile
from fwrun import run          # subprocess.run that reports failed commands

HERE = os.path.dirname(os.path.abspath(__file__))
CSS, LUA = os.path.join(HERE, "report.css"), os.path.join(HERE, "report_links.lua")
CHROMES = ["/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
           "/Applications/Chromium.app/Contents/MacOS/Chromium",
           "google-chrome", "chromium", "chromium-browser", "chrome"]


def pandoc(inputs, out, mode, title):
    with tempfile.NamedTemporaryFile("w", suffix=".html", delete=False) as h:
        h.write("<style>\n" + open(CSS).read() + "\n</style>\n")
        head = h.name
    try:
        run(["pandoc", *inputs, "-f", "markdown+gfm_auto_identifiers",
                        "-t", "html5", "--standalone", "--wrap=none", "--lua-filter", LUA,
                        "--metadata", f"link_mode={mode}", "--metadata", f"pagetitle={title}",
                        "--include-in-header", head, "-o", out], check=True)
    finally:
        os.remove(head)


def find_chrome(path):
    for c in ([path] if path else []) + CHROMES:
        p = c if os.path.isabs(c) else shutil.which(c)
        if p and os.path.exists(p):
            return p
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("report_dir"); ap.add_argument("--html", action="store_true"); ap.add_argument("--pdf", action="store_true")
    ap.add_argument("--chrome", default=os.environ.get("CHROME"))
    a = ap.parse_args()
    d = os.path.abspath(a.report_dir)
    if not (a.html or a.pdf):
        a.html = a.pdf = True
    readme, fem = os.path.join(d, "README.md"), os.path.join(d, "fem.md")
    if not os.path.exists(readme):
        sys.exit(f"{readme} missing: make report first")
    name = os.path.basename(os.path.dirname(d))
    ae, pr = os.path.join(d, "aeroelastic.md"), os.path.join(d, "propulsion.md")
    fl, sv, sp = os.path.join(d, "flight.md"), os.path.join(d, "service.md"), os.path.join(d, "spars.md")
    fc, ho = os.path.join(d, "fc.md"), os.path.join(d, "holes.md")
    bg = os.path.join(d, "build.md")
    docs = [readme] + [x for x in (bg, fem, ae, sp, pr, fl, sv, ho, fc) if os.path.exists(x)]
    if a.html:
        pandoc([readme], os.path.join(d, "report.html"), "html", f"{name}: design report")
        if os.path.exists(fem):
            pandoc([fem], os.path.join(d, "fem.html"), "html", f"{name}: structural analysis")
        if os.path.exists(ae):
            pandoc([ae], os.path.join(d, "aeroelastic.html"), "html", f"{name}: aeroelastics and hinges")
        if os.path.exists(pr):
            pandoc([pr], os.path.join(d, "propulsion.html"), "html", f"{name}: propulsion")
        for x, t in ((fl, "flight checks"), (sv, "service loads"), (sp, "spar sizing for flutter"), (ho, "lightening holes"), (fc, "flight-controller parameters"), (bg, "build instructions")):
            if os.path.exists(x):
                pandoc([x], os.path.join(d, os.path.basename(x)[:-3] + ".html"), "html", f"{name}: {t}")
        print(f"html -> {d}/report.html" + (", fem.html" if os.path.exists(fem) else ""))
    if a.pdf:
        chrome = find_chrome(a.chrome)
        if not chrome:
            sys.exit("no Google Chrome / Chromium found for the PDF (set CHROME=/path/to/chrome); the HTML is done")
        tmp = os.path.join(d, ".print.html")                # next to the images (relative paths)
        pandoc(docs, tmp, "pdf", f"{name}: report")
        pdf = os.path.join(d, "report.pdf")
        with tempfile.TemporaryDirectory() as prof:
            r = run([chrome, "--headless=new", "--disable-gpu", "--no-pdf-header-footer", "--no-first-run",
                                f"--user-data-dir={prof}", "--allow-file-access-from-files", "--virtual-time-budget=20000",
                                f"--print-to-pdf={pdf}", "file://" + tmp], capture_output=True, text=True, timeout=300)
        os.remove(tmp)
        if r.returncode != 0 or not os.path.exists(pdf):
            sys.exit(f"PDF failed: {r.stderr[-500:]}")
        print(f"pdf -> {pdf}")


if __name__ == "__main__":
    main()
