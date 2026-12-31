#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Stop every running FlyingWing server of this user (tools/server.py), whatever its port, version or folder (make shutdown).

    python tools/stop_server.py [--list]        --list: only show them

A server is found by its command line and asked over HTTP (/api/info) whether it is one of ours: another project's tools/server.py is
left alone, and so is one that does not answer. Jobs a server is running are stopped with it. Exit code 1 if a server is still there.
macOS and Linux (standard library only); on Windows close the server's window or press Ctrl-C in it.
"""
import argparse
import json
import os
import re
import signal
import subprocess
import sys
import time
import urllib.request

SCRIPT = re.compile(r"\s(?:-\S+\s+)*(?:/[^;&|'\"]*/)?(?:tools/server\.py|flyingwing-server)(?=\s|$)")


def is_server(program, command):
    """a Python process whose script is the server (not a shell or an editor with that text in its command line)"""
    return re.match(r"python[\d.]*$", os.path.basename(program), re.I) is not None and command.startswith(program) \
        and SCRIPT.match(command[len(program):]) is not None


def ps(column):
    out = subprocess.run(["ps", "-U", str(os.getuid()), "-ww", "-o", f"pid=,{column}="], capture_output=True, text=True).stdout
    return {int(r[0]): r[1].strip() for r in (line.split(None, 1) for line in out.splitlines()) if len(r) == 2}


def processes():
    """{pid: (parent, command)} of this user"""
    parents, commands = ps("ppid"), ps("command")
    return {p: (int(parents[p]), c) for p, c in commands.items() if p in parents}


def program_of(command, name):
    """the command line's program: up to the end of the process's name (Linux gives the name alone, macOS the path)"""
    i = command.find(name)
    return command[:i + len(name)] if i >= 0 and " -c " not in command[:i] else name


def port_of(command):
    m = re.search(r"--port[= ](\d+)", command)
    return int(m.group(1)) if m else 8765


def get(port, path):
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}{path}", timeout=5) as r:
            return json.load(r)
    except (OSError, ValueError):
        return None


def is_ours(port):
    info = get(port, "/api/info")
    return isinstance(info, dict) and "designs" in info and "tasks" in info


def descendants(procs, pid):
    kids = [p for p, (parent, _) in procs.items() if parent == pid]
    return kids + [q for k in kids for q in descendants(procs, k)]


def alive(pid):
    s = subprocess.run(["ps", "-o", "stat=", "-p", str(pid)], capture_output=True, text=True).stdout.strip()
    return bool(s) and not s.startswith("Z")


def end(pids, wait=5.0):
    """SIGTERM, after `wait` seconds SIGKILL; the ones still there"""
    for sig in (signal.SIGTERM, signal.SIGKILL):
        for p in pids:
            try:
                os.kill(p, sig)
            except ProcessLookupError:
                pass
        t = time.time() + wait
        while (pids := [p for p in pids if alive(p)]) and time.time() < t:
            time.sleep(0.1)
        if not pids:
            break
    return pids


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--list", action="store_true", help="show the servers, stop none")
    a = ap.parse_args()
    if os.name == "nt":
        sys.exit("Windows: close the server's window or press Ctrl-C in it")
    procs, names, n, left = processes(), ps("comm"), 0, 0
    for pid, (_, command) in sorted(procs.items()):
        if not is_server(program_of(command, names.get(pid, "?")), command):
            continue
        port = port_of(command)
        if not is_ours(port):
            print(f"left alone: process {pid}, port {port}: no FlyingWing server answers there ({command[-60:]})")
            continue
        n += 1
        if a.list:
            print(f"server on port {port} (process {pid})")
            continue
        jobs = descendants(procs, pid)
        bad = end([pid]) + end([p for p in jobs if alive(p)])
        left += bool(bad)
        print(f"server on port {port} (process {pid}): " + (f"STILL RUNNING {bad}" if bad else "stopped" + (", with its running job" if jobs else "")))
    if not n:
        print("no FlyingWing server is running")
    sys.exit(1 if left else 0)


if __name__ == "__main__":
    main()
