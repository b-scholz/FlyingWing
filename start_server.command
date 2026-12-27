#!/bin/sh
# macOS: double-click in the Finder. Sets up .venv on the first run and starts the local server (tools/start.py --help).
cd "$(dirname "$0")" || exit 1
PATH="/opt/homebrew/bin:/usr/local/bin:$PATH"; export PATH
command -v python3 >/dev/null 2>&1 || { echo "Python 3.11 or later is needed: https://www.python.org/downloads/" >&2; exit 1; }
exec python3 tools/start.py "$@"
