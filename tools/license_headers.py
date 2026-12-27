#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Add the license header (GPL-3.0-or-later, see LICENSE) to every OpenSCAD and Python file of the repository that has
none yet (idempotent; a Python file keeps its shebang first). The airfoil files (airfoils/) carry none: the coordinates
are their authors' data, the polar tables generated from them.

  python3 tools/license_headers.py [--check]       # --check: list the files without a header, exit 1 if any
"""
import argparse
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SPDX = "SPDX-License-Identifier: GPL-3.0-or-later"
OWNER = "Copyright (C) 2026 Bernhard Scholz"
SKIP = ("designs/_", "designs/test.scad", "airfoils/")   # scratch / candidate files, airfoil data


def header(c):
    return f"{c} {SPDX}\n{c} {OWNER}\n"


def text_with_header(path, txt):
    if SPDX in "\n".join(txt.split("\n")[:5]): return None
    if path.endswith(".py"):
        lines = txt.split("\n")
        k = 1 if lines and lines[0].startswith("#!") else 0
        if len(lines) > k and "coding" in lines[k] and lines[k].startswith("#"): k += 1
        return "\n".join(lines[:k]) + ("\n" if k else "") + header("#") + "\n".join(lines[k:])
    return header("//") + txt


def files():
    ls = lambda *o: subprocess.run(["git", "ls-files", *o, "--exclude-standard", "*.scad", "*.py"],
                                   capture_output=True, text=True, cwd=ROOT, check=True).stdout.splitlines()
    # (designs that are not in git are the user's own, e.g. saved from the designer: left as they are)
    out = ls("--cached") + [f for f in ls("--others") if not f.startswith("designs/")]
    return [f for f in out if not f.startswith(SKIP) and os.path.isfile(os.path.join(ROOT, f))]


def write_atomic(p, txt):
    tmp = p + ".lic_tmp"
    with open(tmp, "w") as f: f.write(txt)
    os.chmod(tmp, os.stat(p).st_mode); os.replace(tmp, p)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0]); ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    todo = []
    for f in files():
        p = os.path.join(ROOT, f)
        new = text_with_header(f, open(p, encoding="utf-8").read())
        if new is None: continue
        todo.append(f)
        if not a.check: write_atomic(p, new)
    print(("missing a license header: " if a.check else "license header added: ") + (", ".join(todo) or "none"))
    sys.exit(1 if a.check and todo else 0)


if __name__ == "__main__":
    main()
