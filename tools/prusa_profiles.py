#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""The printer, print and filament settings of the PrusaSlicer projects (web/src/prusa.js), from PrusaSlicer's own presets.

    python tools/prusa_profiles.py /Applications/PrusaSlicer.app/Contents/Resources/profiles/PrusaResearch.ini

Reads the vendor file (the presets inherit from each other: resolved here) and writes web/src/prusa_profiles.json:
  version    the vendor file's version
  printers   name in the web app -> {bed: [w, d, h], printer, print: preset names, filaments: {material: preset name}}
  presets    the resolved presets by name, each as {base: another preset's name or null, set: {...}, drop: [...]} (differences only: small)
Run it again for a new PrusaSlicer, then make prusa-check.
"""
import json
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# web app's name -> (printer preset, print preset, suffixes of the generic PLA, FLEX and PETG presets: the ones PrusaSlicer offers for the printer,
# --query-print-filament-profiles)
PRINTERS = {
    "MK4S": ("Original Prusa MK4S HF0.4 nozzle", "0.20mm SPEED @MK4S HF0.4", (" @MK4S HF0.4", " @MK4S", " @MK4S HF0.4")),
    "MK4S (0.4 standard nozzle)": ("Original Prusa MK4S 0.4 nozzle", "0.20mm SPEED @MK4S 0.4", (" @MK4S",)*3),
    "MK4": ("Original Prusa MK4 Input Shaper 0.4 nozzle", "0.20mm SPEED @MK4IS 0.4", (" @PGIS", " @MK4", " @PGIS")),
    "MK3.9S": ("Original Prusa MK3.9S 0.4 nozzle", "0.20mm SPEED @MK4S 0.4", (" @MK4S",)*3),
    "MK3.5": ("Original Prusa MK3.5 & MK3.5S 0.4 nozzle", "0.20mm SPEED @MK3.5 0.4", (" @MK3.5", "", " @MK3.5")),
    "MK3S / MK3S+": ("Original Prusa i3 MK3S & MK3S+", "0.20mm QUALITY @MK3", ("",)*3),
    "CORE One": ("Prusa CORE One HF0.4 nozzle", "0.20mm SPEED @COREONE HF0.4", (" @COREONE HF0.4", " @COREONE", " @COREONE HF0.4")),
    "CORE One (0.4 standard nozzle)": ("Prusa CORE One 0.4 nozzle", "0.20mm SPEED @COREONE 0.4", (" @COREONE",)*3),
    "CORE One L": ("Prusa CORE One L HF0.4 nozzle", "0.20mm SPEED @COREONEL HF0.4", (" @COREONE HF0.4", " @COREONE", " @COREONE HF0.4")),
    "XL (one tool)": ("Original Prusa XL Input Shaper 0.4 nozzle", "0.20mm SPEED @XLIS 0.4", (" @XLIS", " @XL", " @XL")),
    "MINI / MINI+": ("Original Prusa MINI & MINI+", "0.20mm QUALITY @MINI", ("", " @MINI", " @MINI")),
}
FILAMENTS = {"PLA": "Generic PLA", "TPU 95A": "Generic FLEX", "PETG": "Generic PETG"}
# not settings of a print, but of the preset list
SKIP = re.compile(r"^(inherits|renamed_from|compatible_.*|default_(print|filament|materials).*|thumbnail|alias)$")


def sections(path):
    out, cur = {}, None
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.rstrip("\r\n")
            if m := re.match(r"\[(.+)\]\s*$", line):
                cur = out.setdefault(m.group(1), {})
            elif cur is not None and (m := re.match(r"([a-z0-9_]+)\s*=\s?(.*)$", line)):
                cur[m.group(1)] = m.group(2).strip()
    return out


def resolve(S, kind, name, seen=()):
    key = f"{kind}:{name}"
    if key not in S:
        raise SystemExit(f"no preset [{key}] in the vendor file")
    if key in seen:
        raise SystemExit(f"[{key}] inherits from itself")
    out = {}
    for parent in filter(None, (p.strip() for p in S[key].get("inherits", "").split(";"))):
        out.update(resolve(S, kind, parent, (*seen, key)))
    out.update({k: v for k, v in S[key].items() if k != "inherits"})
    return out


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    S = sections(sys.argv[1])
    full, printers = {}, {}
    for name, (machine, pr, suffixes) in PRINTERS.items():
        fil = {m: b + x for (m, b), x in zip(FILAMENTS.items(), suffixes)}
        for kind, preset in [("printer", machine), ("print", pr), *(("filament", f) for f in fil.values())]:
            full[f"{kind}:{preset}"] = {k: v for k, v in resolve(S, kind, preset).items() if not SKIP.match(k)}
        m = full["printer:" + machine]
        pts = [tuple(map(float, p.split("x"))) for p in m["bed_shape"].split(",")]
        assert min(p[0] for p in pts) == 0 == min(p[1] for p in pts), f"{name}: the bed does not start at 0,0"
        printers[name] = dict(bed=[max(p[0] for p in pts), max(p[1] for p in pts), float(m["max_print_height"])], printer=machine, print=pr, filaments=fil)
    presets, first = {}, {}
    for key, v in full.items():                                     # (each against the first of its kind)
        kind = key.split(":")[0]
        base = first.setdefault(kind, key)
        b = {} if base == key else full[base]
        presets[key] = dict(base=None if base == key else base, set={k: x for k, x in sorted(v.items()) if b.get(k) != x}, drop=sorted(k for k in b if k not in v))
    out = os.path.join(ROOT, "web", "src", "prusa_profiles.json")
    with open(out, "w", encoding="utf-8") as f:
        json.dump(dict(version=S["vendor"]["config_version"], printers=printers, presets=presets), f, indent=1, ensure_ascii=False)
        f.write("\n")
    print(f"{out}: {len(printers)} printers, {len(presets)} presets, {os.path.getsize(out)/1e3:.0f} kB")
    for n, p in printers.items():
        print(f"  {n:32s}{p['bed']}  {p['filaments']}")


if __name__ == "__main__":
    main()
