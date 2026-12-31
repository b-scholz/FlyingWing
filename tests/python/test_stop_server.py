# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""make shutdown: which processes count as a server of ours, and that one is stopped with its children."""
import subprocess
import sys

import pytest

import stop_server as T


@pytest.mark.parametrize("name, command, hit", [
    ("python3", "/usr/bin/python3 tools/server.py --port 8771", True),
    ("/opt/Python.app/Contents/MacOS/Python", "/opt/Python.app/Contents/MacOS/Python -u /home/a b/FlyingWing/tools/server.py", True),
    ("python", "/x/.venv/bin/python /x/.venv/bin/flyingwing-server --port 9000", True),
    ("python3", "python3 tools/stop_server.py", False),
    ("vim", "vim tools/server.py", False),
    ("python3", "python3 other/server.py", False),
    ("/bin/zsh", "/bin/zsh -c nohup python3 tools/server.py --port 8771", False),
    ("python3", "python3 -c print('x'); python3 tools/server.py", False),
])
def test_server_command_lines(name, command, hit):
    assert T.is_server(T.program_of(command, name), command) == hit


def test_port():
    assert T.port_of("python tools/server.py") == 8765
    assert T.port_of("python tools/server.py --port 8771") == T.port_of("python tools/server.py --port=8771") == 8771


@pytest.mark.skipif(sys.platform == "win32", reason="ps, signals")
def test_end_and_descendants():
    p = subprocess.Popen([sys.executable, "-c", "import subprocess, sys; q = subprocess.Popen(['sleep', '60']); print(1, flush=True); q.wait()"], stdout=subprocess.PIPE)
    p.stdout.readline()
    kids = T.descendants(T.processes(), p.pid)
    assert len(kids) == 1 and T.alive(kids[0])
    assert T.end([p.pid]) == [] and T.end(kids) == []
    assert p.wait() != 0
