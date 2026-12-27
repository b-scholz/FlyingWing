#!/bin/sh
# Linux (and macOS in a terminal): sets up .venv on the first run and starts the local server (tools/start.py --help).
cd "$(dirname "$0")" || exit 1
command -v python3 >/dev/null 2>&1 || { echo "Python 3.11 or later is needed: install python3 and python3-venv with your package manager" >&2; exit 1; }
exec python3 tools/start.py "$@"
