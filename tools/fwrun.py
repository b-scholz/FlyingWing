# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""subprocess.run that reports failures: a command that exits non-zero prints the command line, its exit code and
the tail of its stderr to stderr (the tools capture the output of OpenSCAD / the JS engine / pandoc / ..., so a
failure was silent before and only showed later as a missing echo or a parse error).

    from fwrun import run
    r = run(["openscad", "-o", echo, scad], capture_output=True)     # same arguments and result as subprocess.run

OpenSCAD exits 0 after an error (a failed assert, an undefined module, ...): its stderr and, for an echo export, the
-o echo file (where it writes them) are searched for "ERROR:" lines, which count as a failure (reported; returncode
unchanged). The JS engine (web/cli.mjs) exits 1 and also writes its errors into the echo file: those lines are shown.
quiet=True: no report (failure expected and handled by the caller); check=True raises as subprocess.run does.
FW_VERBOSE=1 prints every command before it runs."""
import os
import shlex
import subprocess
import sys

TAIL = 25          # stderr lines shown


def _text(b):
    if b is None:
        return ""
    return b.decode("utf-8", "replace") if isinstance(b, (bytes, bytearray)) else str(b)


def _echo_errors(cmd):
    """ERROR lines of the -o output file of an OpenSCAD / JS engine run (the JS engine writes its errors there)"""
    if isinstance(cmd, str) or "-o" not in cmd:
        return []
    i = list(cmd).index("-o")
    out = str(cmd[i + 1]) if i + 1 < len(cmd) else ""
    if not out.endswith(".echo") or not os.path.exists(out):
        return []
    return [l.rstrip() for l in open(out, errors="replace") if l.startswith(("ERROR", "TRACE"))]


def _scad_errors(cmd, r):
    return [l for l in _text(r.stderr).splitlines() if l.startswith(("ERROR:", "TRACE:"))] + _echo_errors(cmd)


def report(cmd, r, what=None, code=None):
    """print a failed CompletedProcess r of cmd to stderr"""
    line = cmd if isinstance(cmd, str) else shlex.join(str(c) for c in cmd)
    err = (_text(r.stderr).strip().splitlines() or _text(r.stdout).strip().splitlines() or _echo_errors(cmd))
    head = f"{what}: " if what else ""
    print(f"[fwrun] {head}command failed ({code or f'exit {r.returncode}'}): {line}", file=sys.stderr)
    for l in err[-TAIL:]:
        print(f"[fwrun]   {l}", file=sys.stderr)
    sys.stderr.flush()


def run(cmd, *args, quiet=False, what=None, **kw):
    if os.environ.get("FW_VERBOSE"):
        print(f"[fwrun] {cmd if isinstance(cmd, str) else shlex.join(str(c) for c in cmd)}", file=sys.stderr)
    check = kw.pop("check", False)
    try:
        r = subprocess.run(cmd, *args, **kw)
    except FileNotFoundError as e:
        if not quiet:
            print(f"[fwrun] {what + ': ' if what else ''}cannot run {cmd[0] if not isinstance(cmd, str) else cmd}: {e}",
                  file=sys.stderr)
        raise
    scad = not isinstance(cmd, str) and os.path.basename(str(cmd[0])).lower().startswith("openscad")
    if r.returncode == 0 and scad and _scad_errors(cmd, r):
        if not quiet:
            report(cmd, subprocess.CompletedProcess(r.args, r.returncode, None, "\n".join(_scad_errors(cmd, r))), what,
                   "OpenSCAD reported errors")
    elif r.returncode != 0:
        if not quiet:
            report(cmd, r, what)
        if check:
            raise subprocess.CalledProcessError(r.returncode, cmd, r.stdout, r.stderr)
    return r
