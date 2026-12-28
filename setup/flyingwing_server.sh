#!/bin/sh
# FlyingWing local server for macOS and Linux: downloads the repository on the first call, then starts the server.
#   sh flyingwing_server.sh             start (first call: download into ~/FlyingWing and set up)
#   sh flyingwing_server.sh --update    fetch the newest version first (your own designs stay)
# FLYINGWING_DIR=/path chooses another folder. Needs Python 3.11 or later; Node.js is fetched when it is missing.
set -e
DIR="${FLYINGWING_DIR:-$HOME/FlyingWing}"
URL="https://github.com/b-scholz/FlyingWing/archive/refs/heads/main.tar.gz"
PATH="/opt/homebrew/bin:/usr/local/bin:$PATH"; export PATH
PY=""
for p in python3.14 python3.13 python3.12 python3.11 python3; do
  if command -v "$p" >/dev/null 2>&1 && "$p" -c 'import sys; sys.exit(sys.version_info[:2] < (3, 11))' 2>/dev/null; then PY="$p"; break; fi
done
[ -n "$PY" ] || { echo "Python 3.11 or later is needed: https://www.python.org/downloads/ (Linux: your package manager, python3 and python3-venv)" >&2; exit 1; }
UPDATE=""
if [ "$1" = "--update" ]; then UPDATE=1; shift; fi
if [ -n "$UPDATE" ] && [ -e "$DIR/.git" ]; then echo "$DIR is a git checkout: update it with git pull" >&2; exit 1; fi
if [ -n "$UPDATE" ] || [ ! -f "$DIR/tools/start.py" ]; then
  if [ -z "$UPDATE" ] && [ -d "$DIR" ] && [ -n "$(ls -A "$DIR")" ]; then echo "$DIR exists and is not FlyingWing: set FLYINGWING_DIR to another folder" >&2; exit 1; fi
  echo "downloading FlyingWing into $DIR"
  TMP="$(mktemp -d)"; trap 'rm -rf "$TMP"' EXIT
  if command -v curl >/dev/null 2>&1; then curl -fL --progress-bar -o "$TMP/fw.tar.gz" "$URL"; else wget -O "$TMP/fw.tar.gz" "$URL"; fi
  mkdir -p "$DIR"
  tar -xzf "$TMP/fw.tar.gz" -C "$DIR" --strip-components=1
  rm -rf "$TMP"; trap - EXIT
fi
cd "$DIR"
exec "$PY" tools/start.py "$@"
