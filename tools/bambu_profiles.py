#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""
The printers of the Bambu Studio project (web/src/bambu.js): reads the system presets of an installed Bambu Studio and lets
its command line write a project for each printer with the four filaments of an airframe. The settings of those projects go into
web/src/bambu_profiles.json: complete for the first printer, for the others what differs.

    python tools/bambu_profiles.py [--studio /Applications/BambuStudio.app]

Only needed again when Bambu Lab changes its presets or brings a new printer. The presets are part of Bambu Studio (AGPL-3.0).
"""
import argparse
import glob
import json
import os
import subprocess
import sys
import tempfile
import zipfile
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PRINTERS = ["X1 Carbon", "X1E", "X1", "P1S", "P1P", "P2S", "A1", "A1 mini", "A2L", "H2S", "H2D", "H2C", "X2D"]
FILAMENTS = ["Bambu PLA Aero", "Bambu PLA Basic", "Bambu TPU 95A", "Bambu PETG Basic"]      # (bambu.js: FILAMENT)
META = {"inherits", "include", "instantiation", "type", "from", "setting_id", "name", "description"}


def presets(folder):
    index = {}
    for f in glob.glob(folder + "/**/*.json", recursive=True):
        with open(f, encoding="utf-8") as h:
            d = json.load(h)
        if isinstance(d, dict) and "name" in d:
            index[os.path.relpath(f, folder).split(os.sep)[0], d["name"]] = d
    return index


def flat(index, kind, name):
    """a preset's own values over its included templates over the preset it inherits"""
    d = index[kind, name]
    out = dict(flat(index, kind, d["inherits"])) if d.get("inherits") else {}
    for i in d.get("include", []):
        out.update(flat(index, kind, i))
    out.update({k: v for k, v in d.items() if k not in META})
    return out


def project(studio, index, printer, tmp):
    machine = f"Bambu Lab {printer} 0.4 nozzle"
    todo = [("machine", machine), ("process", flat(index, "machine", machine)["default_print_profile"])]
    for f in FILAMENTS:
        todo.append(("filament", next(n for (k, n), d in sorted(index.items()) if k == "filament" and n.startswith(f + " @") and machine in d.get("compatible_printers", []))))
    out = os.path.join(tmp, printer)
    os.makedirs(out)
    files = []
    for i, (kind, name) in enumerate(todo):
        files.append(os.path.join(out, f"{i}.json"))
        with open(files[-1], "w", encoding="utf-8") as h:
            json.dump({"type": kind, "name": name, "from": "system", "setting_id": index[kind, name].get("setting_id", ""), "instantiation": "true", "inherits": "",
                       **flat(index, kind, name)}, h)
    subprocess.run([studio, "--datadir", os.path.join(out, "data"), "--debug", "1", "--load-settings", ";".join(files[:2]), "--load-filaments", ";".join(files[2:]),
                    "--arrange", "1", "--outputdir", out, "--export-3mf", "p.3mf", os.path.join(tmp, "cube.stl")], check=True, capture_output=True)
    with zipfile.ZipFile(os.path.join(out, "p.3mf")) as z:
        return json.loads(z.read("Metadata/project_settings.config"))


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split("\n\n")[0])
    ap.add_argument("--studio", default="/Applications/BambuStudio.app")
    a = ap.parse_args()
    index = presets(os.path.join(a.studio, "Contents/Resources/profiles/BBL"))
    if not index:
        sys.exit(f"no Bambu Studio at {a.studio}")
    with tempfile.TemporaryDirectory() as tmp:
        v = [(x, y, z) for z in (0, 20) for x, y in ((0, 0), (20, 0), (20, 20), (0, 20))]
        tri = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
        with open(os.path.join(tmp, "cube.stl"), "w", encoding="ascii") as h:
            h.write("solid c\n" + "".join("facet normal 0 0 0\nouter loop\n" + "".join("vertex %g %g %g\n" % v[i] for i in t) + "endloop\nendfacet\n" for t in tri) + "endsolid c\n")
        with ThreadPoolExecutor(4) as e:
            got = list(e.map(lambda p: project(os.path.join(a.studio, "Contents/MacOS/BambuStudio"), index, p, tmp), PRINTERS))
    base = got[0]
    for g in got[1:]:
        assert set(base) - set(g) == set(), "a setting the first printer has is missing"
    out = {"base": base, "printers": {p: {k: x for k, x in g.items() if base.get(k) != x} for p, g in zip(PRINTERS, got)}}
    path = os.path.join(ROOT, "web/src/bambu_profiles.json")
    with open(path, "w", encoding="utf-8") as h:
        json.dump(out, h, ensure_ascii=False, separators=(",", ":"), sort_keys=True)
        h.write("\n")
    print(f"{path}: {len(PRINTERS)} printers, Bambu Studio {base['version']}, {os.path.getsize(path)/1000:.0f} kB")


if __name__ == "__main__":
    main()
