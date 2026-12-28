#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""HTML and PDF versions of a design's report folder (output/<design>/report).

  report.html   the design report (README.md), styled (tools/report.css, embedded), its images next to it
  <x>.html      every other document of the folder (fem.md, aeroelastic.md, build.md ...)
  report.pdf    all in one A4 document (design report, then the others, each on a new page): headless
                Google Chrome / Chromium / Edge prints the HTML with the print styles (page numbers, no broken
                table rows or figures, wide tables in a smaller font)

Links between the documents follow the format (README.md <-> fem.md become report.html <-> fem.html, in the PDF
anchors); the contents links use GitHub-style heading ids, as in the markdown.

usage: tools/export_report.py output/<design>/report [--html] [--pdf] [--chrome PATH]
"""
import argparse, os, pathlib, shutil, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
from fwrun import run          # subprocess.run that reports failed commands

HERE = os.path.dirname(os.path.abspath(__file__))
CSS = os.path.join(HERE, "report.css")
CHROMES = ["/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
           "/Applications/Chromium.app/Contents/MacOS/Chromium",
           "/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge",
           "google-chrome", "chromium", "chromium-browser", "chrome", "microsoft-edge"]


def to_html(inputs, out, mode, title):
    web = os.path.join(HERE, "..", "web")
    if not os.path.isdir(os.path.join(web, "node_modules", "marked")):
        run([shutil.which("npm") or "npm", "ci", "--no-audit", "--no-fund", "--loglevel=error"], cwd=web, check=True)
    run([shutil.which("node") or "node", os.path.join(web, "md2html.mjs"), "--css", CSS, "--mode", mode, "--title", title, "--out", out, *inputs], check=True)


def find_chrome(path):
    win = [os.path.join(os.environ[k], *p) for k in ("ProgramFiles", "ProgramFiles(x86)", "LocalAppData") if os.environ.get(k)
           for p in (("Google", "Chrome", "Application", "chrome.exe"), ("Microsoft", "Edge", "Application", "msedge.exe"))]
    for c in ([path] if path else []) + CHROMES + win:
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
        titles = {"README": "design report", "fem": "structural analysis", "aeroelastic": "aeroelastics and hinges", "flight": "flight checks", "service": "service loads",
                  "spars": "spar sizing for flutter", "holes": "lightening holes", "fc": "flight-controller parameters", "build": "build instructions", "loaded": "wing under load"}
        mds = sorted(f[:-3] for f in os.listdir(d) if f.endswith(".md"))
        with ThreadPoolExecutor(4) as ex:
            list(ex.map(lambda x: to_html([os.path.join(d, x + ".md")], os.path.join(d, ("report" if x == "README" else x) + ".html"), "html", f"{name}: {titles.get(x, x)}"), mds))
        print(f"html -> {d}/report.html, " + ", ".join(x + ".html" for x in mds if x != "README"))
    if a.pdf:
        chrome = find_chrome(a.chrome)
        if not chrome:
            sys.exit("no Google Chrome / Chromium / Edge found for the PDF (set CHROME=/path/to/chrome); the HTML is done")
        tmp = os.path.join(d, ".print.html")                # next to the images (relative paths)
        to_html(docs, tmp, "pdf", f"{name}: report")
        pdf = os.path.join(d, "report.pdf")
        with tempfile.TemporaryDirectory() as prof:
            r = run([chrome, "--headless=new", "--disable-gpu", "--no-pdf-header-footer", "--no-first-run",
                                f"--user-data-dir={prof}", "--allow-file-access-from-files", "--virtual-time-budget=20000",
                                f"--print-to-pdf={pdf}", pathlib.Path(tmp).as_uri()], capture_output=True, text=True, timeout=300)
        os.remove(tmp)
        if r.returncode != 0 or not os.path.exists(pdf):
            sys.exit(f"PDF failed: {r.stderr[-500:]}")
        print(f"pdf -> {pdf}")


if __name__ == "__main__":
    main()
