#!/usr/bin/env python3
"""Library layering check: every lib/*.scad file may only use names defined in files included BEFORE it
(lib/flyingwing.scad's include order), so the files form layers and can be read top-down.

OpenSCAD itself would accept most forward references (functions and modules resolve at call time; only
top-level variables are evaluated in include order, where a forward reference silently gives undef), so
this is a readability and decoupling rule, enforced here. The few intended late bindings are listed in
ALLOWED with their reason.

usage: tools/check_deps.py [--graph]     (--graph: print each file's dependencies)
"""
import os, re, sys, collections

LIB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "lib")
# (file, name): reason
ALLOWED = {
    ("body.scad", "CG_TGT"): "the CG marker in the fuselage skin sits at the target CG, which needs the mass estimate "
                             "(that needs the fuselage); used only inside the cg_marker() module (resolved at call time)",
}

def strip(s):
    s = re.sub(r'"(?:\\.|[^"\\])*"', '""', s)      # strings
    s = re.sub(r"/\*.*?\*/", "", s, flags=re.S)    # block comments
    return re.sub(r"//.*", "", s)                  # line comments

def main():
    files = re.findall(r"^include <(\w+\.scad)>", open(os.path.join(LIB, "flyingwing.scad")).read(), re.M)
    src = {f: strip(open(os.path.join(LIB, f)).read()) for f in files}
    defs = {}
    for f in files:
        names = set(re.findall(r"^\s*(?:module|function)\s+(\w+)", src[f], re.M)) | set(re.findall(r"^(\w+)\s*=", src[f], re.M))
        for n in names:
            if n in defs and defs[n] != f:
                print(f"duplicate definition: {n} in {defs[n]} and {f}")
            defs.setdefault(n, f)
    order = {f: i for i, f in enumerate(files)}
    bad, graph = [], collections.defaultdict(collections.Counter)
    for f in files:
        for w in re.findall(r"\b[A-Za-z_]\w*\b", src[f]):
            g = defs.get(w)
            if g and g != f:
                graph[f][g] += 1
                if order[g] > order[f] and (f, w) not in ALLOWED:
                    bad.append((f, w, g))
    if "--graph" in sys.argv:
        for f in files:
            print(f"{f:20s} <- " + ", ".join(f"{g[:-5]}({n})" for g, n in sorted(graph[f].items(), key=lambda e: order[e[0]])))
    for f, w, g in sorted(set(bad)):
        print(f"forward reference: {f} uses {w} (defined later in {g})")
    print(f"layering: {'OK' if not bad else 'FAILED'} ({len(files)} files)")
    sys.exit(1 if bad else 0)

if __name__ == "__main__":
    main()
