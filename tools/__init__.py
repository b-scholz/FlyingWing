# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""FlyingWing analysis tools (lifting line / VLM / FEM / print checks / reports).

Each module is also a script (python tools/<name>.py ...; the Makefile runs them so) and imports its siblings by
their plain names (import fem_wing, from fwrun import run). Importing the package puts this directory on sys.path
so the same modules load as tools.<name> too:

    import tools.fem_wing as F            # or: python -m tools.fem_wing designs/wing1000_fin_motor.scad
"""
import os as _os
import sys as _sys

_HERE = _os.path.dirname(_os.path.abspath(__file__))
if _HERE not in _sys.path:
    _sys.path.insert(0, _HERE)
