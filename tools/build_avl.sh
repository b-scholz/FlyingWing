#!/usr/bin/env bash
# Build Mark Drela's AVL 3.40 (GPL) into .tools/avl for tools/avl_check.py.
# Needs gfortran and X11 headers/libs (macOS: brew install gcc libx11; Debian/Ubuntu: apt install gfortran libx11-dev).
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
URL=${AVL_URL:-https://web.mit.edu/drela/Public/web/avl/avl3.40b.tgz}
W=$(mktemp -d); trap 'rm -rf "$W"' EXIT
mkdir -p "$W/src"; curl -fsSL "$URL" -o "$W/avl.tgz"; tar -xzf "$W/avl.tgz" -C "$W/src"
A=$(ls -d "$W"/src/*vl* | head -1)
X11=$( [ -d /opt/homebrew/include/X11 ] && echo /opt/homebrew || ([ -d /usr/local/include/X11 ] && echo /usr/local) || echo /usr)
FL=""; SDKFL=""
if [ "$(uname)" = Darwin ]; then SDK=$(xcrun --show-sdk-path); export SDKROOT=$SDK; SDKFL="-L$SDK/usr/lib"; FL="-framework Accelerate"; fi
# plotlib (X11)
( cd "$A/plotlib"; rm -f libPlt*.a
  CW="-w -I$X11/include -Wno-implicit-function-declaration -Wno-implicit-int -Wno-int-conversion"
  sed -i.bak -e "s|^\(CFLAGS0* *=.*\)|\1 $CW|" -e "s|^LINKLIB *=.*|LINKLIB = -L$X11/lib -lX11|" config.make.gfortran
  make -s gfortran >/dev/null )
PLT=$(ls "$A"/plotlib/libPlt*.a | head -1)
( cd "$A/eispack"; rm -f *.o *.a; gfortran -O2 -std=legacy -c eispack.f; ar rcs libeispack.a eispack.o )
( cd "$A/bin"; cp Makefile.gfortran Makefile; rm -f *.o
  sed -i.bak -e "s|^PLTOBJ *=.*|PLTOBJ = $PLT|" -e "s|^PLTLIB *=.*|PLTLIB = -L$X11/lib -lX11|" \
             -e 's|^FFLAGS *=.*|FFLAGS = -O2 -std=legacy|' -e "s|^MLIBS *=.*|MLIBS = $FL|" Makefile
  make -s avl LFLG="$SDKFL" >/dev/null )
DEST=${AVL_DEST:-$ROOT/.tools/avl}; mkdir -p "$(dirname "$DEST")"; cp "$A/bin/avl" "$DEST"
echo "AVL -> $DEST"
