#!/usr/bin/env bash
# Build Mark Drela's XFOIL 6.99 (GPL) into .tools/xfoil for tools/xfoil.py (polars, tools/xfoil_check.py).
# Needs gfortran and X11 headers/libs (macOS: brew install gcc libx11; Debian/Ubuntu: apt install gfortran libx11-dev).
# Note: XFOIL truncates long file names; tools/xfoil.py runs it inside its temp directory with short relative names.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
URL=${XFOIL_URL:-https://web.mit.edu/drela/Public/web/xfoil/xfoil6.99.tgz}
W=$(mktemp -d); trap 'rm -rf "$W"' EXIT
mkdir -p "$W/src"; curl -fsSL "$URL" -o "$W/xfoil.tgz"; tar -xzf "$W/xfoil.tgz" -C "$W/src"
A=$(ls -d "$W"/src/[Xx]foil* | head -1)
X11=$( [ -d /opt/homebrew/include/X11 ] && echo /opt/homebrew || ([ -d /usr/local/include/X11 ] && echo /usr/local) || echo /usr)
SDKFL=""
if [ "$(uname)" = Darwin ]; then SDK=$(xcrun --show-sdk-path); export SDKROOT=$SDK; SDKFL="-L$SDK/usr/lib"; fi
# plotlib (X11), double precision as the gfortran Makefile expects
( cd "$A/plotlib"; rm -f libPlt*.a; cp config.make.gfortranDP config.make
  CW="-w -I$X11/include -Wno-implicit-function-declaration -Wno-implicit-int -Wno-int-conversion"
  sed -i.bak -e "s|^\(CFLAGS *=.*\)|\1 $CW|" -e "s|^LINKLIB *=.*|LINKLIB = -L$X11/lib -lX11|" -e "s|^FFLAGS *=\(.*\)|FFLAGS =\1 -std=legacy|" config.make
  make -s >/dev/null 2>&1 )
( cd "$A/bin"; cp Makefile_gfortran Makefile; rm -f *.o
  sed -i.bak -e "s|^PLTLIB *=.*|PLTLIB = -L$X11/lib -lX11 $SDKFL|" -e "s|^INSTALLCMD *=.*|INSTALLCMD = true|" \
             -e 's|^FFLAGS = -O \$(CHK) \$(DBL)|FFLAGS = -O2 -std=legacy $(CHK) $(DBL)|' \
             -e 's|^FFLOPT = -O \$(CHK) \$(DBL)|FFLOPT = -O2 -std=legacy $(CHK) $(DBL)|' Makefile
  make -s xfoil >/dev/null 2>&1 )
DEST=${XFOIL_DEST:-$ROOT/.tools/xfoil}; mkdir -p "$(dirname "$DEST")"; cp "$A/bin/xfoil" "$DEST"
printf 'PLOP\nG F\n\nNACA 0012\nOPER\nVISC 200000\nPACC\nt.txt\n\nALFA 4\n\nQUIT\n' | (cd "$(mktemp -d)" && "$DEST" >/dev/null 2>&1 && grep -q "4.000" t.txt) \
  || { echo "XFOIL built but its test run failed" >&2; exit 1; }
echo "XFOIL -> $DEST"
