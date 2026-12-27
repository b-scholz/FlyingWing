# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""tools/fwrun.py: the subprocess wrapper reports failures (exit code, stderr tail, OpenSCAD ERROR lines)."""
import subprocess
import sys

import pytest

import fwrun


def test_success_is_silent(capsys):
    r = fwrun.run([sys.executable, "-c", "print('hi')"], capture_output=True, text=True)
    assert r.returncode == 0 and r.stdout == "hi\n"
    assert capsys.readouterr().err == ""


def test_failure_is_reported_with_the_stderr_tail(capsys):
    r = fwrun.run([sys.executable, "-c", "import sys; sys.stderr.write('bad thing\\n'); sys.exit(3)"],
                  capture_output=True, what="probe")
    assert r.returncode == 3
    err = capsys.readouterr().err
    assert "probe: command failed (exit 3)" in err and "bad thing" in err


def test_check_raises(capsys):
    with pytest.raises(subprocess.CalledProcessError):
        fwrun.run([sys.executable, "-c", "raise SystemExit(2)"], capture_output=True, check=True)


def test_quiet_reports_nothing(capsys):
    fwrun.run([sys.executable, "-c", "raise SystemExit(1)"], capture_output=True, quiet=True)
    assert capsys.readouterr().err == ""


def test_missing_program_raises_and_says_so(capsys):
    with pytest.raises(FileNotFoundError):
        fwrun.run(["/nonexistent/program-xyz"], what="probe")
    assert "cannot run /nonexistent/program-xyz" in capsys.readouterr().err


def test_echo_errors_are_read_from_the_output_file(tmp_path):
    echo = tmp_path / "out.echo"
    echo.write_text('ECHO: "fine"\nERROR: Assertion failed\nTRACE: called by x\n')
    assert fwrun._echo_errors(["openscad", "-o", str(echo), "x.scad"]) == ["ERROR: Assertion failed", "TRACE: called by x"]
    assert fwrun._echo_errors(["openscad", "-o", str(tmp_path / "x.stl")]) == []      # (only .echo outputs)
    assert fwrun._echo_errors("openscad -o x.echo") == []


def test_openscad_errors_with_exit_0_are_reported(tmp_path, capsys):
    """OpenSCAD exits 0 after an assertion in some versions: the ERROR lines of its echo file still get reported"""
    echo = tmp_path / "out.echo"; echo.write_text("ERROR: Assertion failed\n")
    fake = tmp_path / "openscad"; fake.write_text("#!/bin/sh\nexit 0\n"); fake.chmod(0o755)
    fwrun.run([str(fake), "-o", str(echo), "x.scad"], what="probe")
    assert "OpenSCAD reported errors" in capsys.readouterr().err
