# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""The design file as the single source: read values from a design (evaluated by the JS engine, web/cli.mjs, or
desktop OpenSCAD) and write values / generated blocks back into it.

    import design_io as D
    v, echo = D.evaluate("designs/wing1000_fin_motor.scad", {"span": "span", "cg": "CG_TGT"})   # -> {"span": 1000, "cg": 61.3}, [lines]
    argv = D.tool_args("designs/wing1000_fin_motor.scad", "optimize_args") + sys.argv[1:]      # the design's options, then the CLI's
    D.set_values("designs/x.scad", {"sweep": "18", "load_shape": "[-0.3, 0, 0]"}, tag="tools/optimize_wing.py")
    D.set_block("designs/x.scad", "designed airfoils", text)                       # a generated block, replaced on rerun

Values assigned in the design file itself are replaced in place (the first top-level assignment); others are added
at the end of the file, before nothing else - OpenSCAD's last assignment wins, so an added value overrides the
included base design's. Generated blocks sit between "// ==== generated: <name> ====" and "// ==== end: <name> ====".
"""
import json
import os
import re
import shlex
import shutil
import sys
import tempfile

from fwrun import run

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))


def engine_cmd(scad, echo, defs=()):
    """the evaluator command: the JS engine when Node.js is there (FW_ENGINE=openscad forces desktop OpenSCAD)"""
    d = [x for k, v in defs for x in ("-D", f"{k}={v}")]
    if os.environ.get("FW_ENGINE", "js") == "js" and shutil.which("node"):
        return ["node", os.path.join(ROOT, "web", "cli.mjs"), scad, "-o", echo, *d]
    return [os.environ.get("OPENSCAD", "openscad"), "-o", echo, *d, scad]


def evaluate(design, exprs, part="none"):
    """values of OpenSCAD expressions after the design ({key: expr} -> {key: value}) and the echo lines"""
    path = design if os.path.isabs(design) else os.path.join(ROOT, design)
    with tempfile.TemporaryDirectory() as t:
        scad, echo = os.path.join(t, "q.scad"), os.path.join(t, "q.echo")
        kv = ", ".join(f'["{k}", {e}]' for k, e in exprs.items())
        open(scad, "w").write(f'include <{path}>\npart = "{part}";\necho(str("DESIGNJSON ", json_obj([{kv}])));\n')
        run(engine_cmd(scad, echo), capture_output=True, cwd=ROOT, what=f"evaluate {design}")
        txt = open(echo).read() if os.path.exists(echo) else ""
    m = re.search(r'DESIGNJSON (\{.*\})"', txt)
    if not m:
        raise RuntimeError(f"{design}: evaluation failed" + "".join(f"\n  {l}" for l in txt.splitlines() if l.startswith("ERROR")))
    js = re.sub(r"\bnan\b|-?\binf\b|\bundef\b", "null", m.group(1))
    lines = [re.sub(r'^ECHO: "?|"$', "", l) for l in txt.splitlines() if l.startswith("ECHO") and "DESIGNJSON" not in l]
    return json.loads(js), lines


def value_text(design, name):
    """the text of a parameter without evaluating the design: its own last assignment, else that of the design it includes"""
    text = open(design if os.path.isabs(design) or os.path.exists(design) else os.path.join(ROOT, design), encoding="utf-8").read()
    own = re.findall(rf"^{name}\s*=\s*([^;]*);", text, re.M)
    if own:
        return own[-1].strip()
    for f in re.findall(r"^include\s*<([^>/]+\.scad)>", text, re.M):
        p = os.path.join(ROOT, "designs", f)
        if os.path.exists(p) and (v := value_text(p, name)) is not None:
            return v
    return None


def is_free(design):
    """a free-flying design: servo_place = "none", no control surfaces"""
    return (value_text(design, "servo_place") or "").strip('"') == "none"


def need_controls(design):
    """ends a tool that models elevons on a design that has none"""
    if is_free(design):
        sys.exit(f"{os.path.basename(sys.argv[0])}: {os.path.basename(design)} is a free-flying design (servo_place = \"none\"); this tool models its control surfaces. "
                 "The web designer checks and optimises it: Design (Repair wizard) and Optimise.")


def tool_args(design, key):
    """the design's own options for a tool (a string parameter such as optimize_args), split like a shell"""
    try:
        v, _ = evaluate(design, {"a": f'is_undef({key}) ? "" : {key}'})
    except RuntimeError:
        return []
    return shlex.split(v["a"] or "")


def with_design_args(key, argv=None, design_flag="--design", positional=False, lookup=None):
    """argv with the design's options for this tool inserted first (the command line's come after and win);
    lookup(design, key) gives them (default: tool_args, which evaluates the design)"""
    argv = list(sys.argv[1:] if argv is None else argv)
    design = design_of(argv, design_flag, positional)
    if not design or "--no-design-args" in argv:
        return [a for a in argv if a != "--no-design-args"]
    extra = (lookup or tool_args)(design, key)
    if extra:
        print(f"(options from {os.path.basename(design)} {key}: {shlex.join(extra)})", flush=True)
    if positional:
        i = argv.index(design)
        return argv[:i + 1] + extra + argv[i + 1:]
    return extra + argv


def design_of(argv, design_flag="--design", positional=False):
    """the design file named on a command line (--design X, --design=X, or the first *.scad argument)"""
    if positional:
        return next((a for a in argv if a.endswith(".scad")), None)
    design = None
    for i, a in enumerate(argv):
        if a == design_flag and i + 1 < len(argv):
            design = argv[i + 1]
        elif a.startswith(design_flag + "="):
            design = a.split("=", 1)[1]
    return design


def _top_level_span(s, name):
    """(start, end) of the first top-level assignment 'name = ...;' in s (not inside a block comment)"""
    for m in re.finditer(rf"^({re.escape(name)}\s*=\s*)", s, re.M):
        before = s[:m.start()]
        if before.count("/*") > before.count("*/"):
            continue
        depth, i, q = 0, m.end(), False
        while i < len(s):
            c = s[i]
            if q:
                q = c != '"' or s[i - 1] == "\\"
            elif c == '"':
                q = True
            elif c in "([{":
                depth += 1
            elif c in ")]}":
                depth -= 1
            elif c == ";" and depth == 0:
                return m.start(), m.end(), i + 1
            i += 1
    return None


def set_values_text(s, vals, tag=None):
    """the design text with {name: OpenSCAD expression} written in (its own assignment replaced, else appended)"""
    note = f"   // {tag}" if tag else ""
    added = []
    for k, v in vals.items():
        sp = _top_level_span(s, k)
        if sp:
            a, b, e = sp
            s = s[:b] + str(v) + ";" + s[e:]              # (a trailing comment on the line stays)
        else:
            added.append(f"{k} = {v};{note}")
    if added:
        s = s.rstrip("\n") + "\n" + "\n".join(added) + "\n"
    return s


def _block_re(name):
    return re.compile(rf"\n?// ==== generated: {re.escape(name)} ====\n.*?// ==== end: {re.escape(name)} ====\n", re.S)


def set_block_text(s, name, text):
    """the design text with a generated block (functions etc.) in it, replacing an earlier one of the same name"""
    blk = f"\n// ==== generated: {name} ====\n{text.rstrip()}\n// ==== end: {name} ====\n"
    if _block_re(name).search(s):
        return _block_re(name).sub(lambda m: blk, s, count=1)
    return s.rstrip("\n") + "\n" + blk


def remove_includes_text(s, pattern):
    """the text without the include lines matching a regex"""
    return re.sub(rf"^include <{pattern}>\s*\n", "", s, flags=re.M)


def title_of(text):
    """a design's one-line title from its header ('//  Design "name": title' and its continuation lines)"""
    lines = text.splitlines()
    for i, l in enumerate(lines):
        m = re.match(r'\s*//\s*Design "([^"]+)":\s*(.*)', l)
        if m:
            t = [m.group(2).strip()]
            for c in lines[i + 1:]:                     # continuation lines up to the next rule / blank comment
                c = re.sub(r"^\s*//\s?", "", c) if c.lstrip().startswith("//") else None
                if c is None or not c.strip() or c.strip().startswith("==="):
                    break
                t.append(c.strip())
            return " ".join(t)
    return ""


def _edit(path, f, *a):
    s = open(path).read()
    open(path, "w").write(f(s, *a))


def set_values(path, vals, tag=None):
    """write {name: OpenSCAD expression} into the design file (replace its own assignment, else append)"""
    _edit(path, set_values_text, vals, tag)


def set_block(path, name, text, before_values=True):
    """put a generated block (functions etc.) into the design file, replacing an earlier one of the same name"""
    _edit(path, set_block_text, name, text)


def remove_includes(path, pattern):
    """drop include lines matching a regex (e.g. the airfoil files a generated block replaces)"""
    _edit(path, remove_includes_text, pattern)


def design_title(path):
    """the design's one-line title from its header ('//  Design "name": title')"""
    return title_of(open(path).read())