#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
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
# the alignment rods (alignrods.scad) sit in the joints of body_nose / body_tail / tail cone: their position needs the
# fuselage and the cone sections, while the parts' modules (body.scad, tailcone.scad) cut the channels - used only
# inside modules (resolved at call time, after every top-level variable)
for _f in ("body.scad", "tailcone.scad"):
    for _n in ("AR_L", "ar_bosses", "ar_voids", "ar_end"):
        ALLOWED[(_f, _n)] = "alignment rod channels: used inside the part modules only (resolved at call time)"
ALLOWED.update({
    ("body.scad", "jb_groove"): "the joiner base's floor groove (joiners.scad needs the fuselage cavity); used inside "
                                "the body part modules only (resolved at call time)",
    ("body.scad", "st_sockets"): "the PLA servo cradles' screw sockets (fservo_mount.scad needs the fuselage); used inside "
                                 "the body part modules only",
    ("joiners.scad", "rl_pilots"): "release_mount's screws in the joiner base (release.scad needs the base); used inside the part module only",
    ("body.scad", "br_slits"): "the rib slits (bodyribs.scad keeps them clear of everything in the wall, so it comes after all of it); "
                               "used inside the body part modules only",
    ("tailcone.scad", "cn_slits"): "as br_slits; used inside body_end() only",
    ("body.scad", "fs_bay_webs"): "the webs under that bay's floor (fservo_mount.scad); used only inside body_tail()",
    ("body.scad", "fs_bay"): "the fuselage servos' bay (fservo_mount.scad: its aft end needs the cavity and the skin over it); "
                              "used inside the body part modules only",
    ("body.scad", "fs_seat"): "the wall built up to the fuselage servos' case tops (fservo_mount.scad); used only inside body_tail()",
    ("body.scad", "fs_cw"): "as fs_cav_a, at a height (fservo_mount.scad)",
    ("body.scad", "fs_cav_a"): "the cavity's width with those seats (fservo_mount.scad); used only in functions called from the part modules",
    ("fuselage.scad", "FIN_XE"): "the keel stops beside the fin (tailcone.scad); keel_a() is called only from the keel "
                                  "modules, at call time",
    ("fuselage.scad", "FIN_XTE"): "as FIN_XE",
    ("fuselage.scad", "FIN_XF"): "as FIN_XE",
    ("fuselage.scad", "FIN_XR"): "as FIN_XE",
    ("fuselage.scad", "fg_s"): "as FIN_XE (the keel reaches below the fin's pocket)",
})
for _n in ("FG_X0", "fin_slot", "fin_shell"):
    ALLOWED[("body.scad", _n)] = "the fin's pocket in body_tail (tailcone.scad): used inside the part modules only (resolved at call time)"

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
