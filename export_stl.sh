#!/bin/sh
# Export every printable part of a design to output/<design>/stl (or $OUT)
# usage: [DESIGN=designs/<name>.scad] [OUT=dir] ./export_stl.sh [extra openscad -D overrides...]
set -e
cd "$(dirname "$0")"
SCAD="${DESIGN:-designs/default.scad}"
OUT="${OUT:-output/$(basename "$SCAD" .scad)/stl}"
mkdir -p "$OUT"
EXTRA="$*"

# wing_sections: 4 = root mid flap tip (+ elevon, elevon_tip), 2 = root outer (+ elevon)
N=$(sed -n 's/^wing_sections[[:space:]]*=[[:space:]]*\([0-9]*\).*/\1/p' "$SCAD" designs/default.scad | head -n 1)
ER=$(sed -n 's/^elevon_root[[:space:]]*=[[:space:]]*\([a-z]*\).*/\1/p' "$SCAD" designs/default.scad | head -n 1)
SP=$(sed -n 's/^servo_place[[:space:]]*=[[:space:]]*"\([a-z]*\)".*/\1/p' "$SCAD" designs/default.scad | head -n 1)
if [ "$N" = 2 ]; then WING="root outer elevon"; [ "$ER" = true ] && WING="$WING elevon_tip"; else WING="root mid flap elevon elevon_tip tip"; fi
FD=$(sed -n 's/^fservo_drive[[:space:]]*=[[:space:]]*"\([a-z]*\)".*/\1/p' "$SCAD" designs/default.scad | head -n 1)
if [ "$SP" = fuselage ]; then SERVO="servo_cradle"; [ "$FD" = pushrod ] && SERVO="servo_mount"; [ "$FD" = coaxial ] && SERVO="$SERVO servo_coupler"; else SERVO="servo_box servo_cover servo_horn"; fi
WL=$(sed -n 's/^winglet[[:space:]]*=[[:space:]]*\([a-z]*\).*/\1/p' "$SCAD" designs/default.scad | head -n 1)
[ "$WL" = true ] && WING="$WING winglet_root winglet"

RF=$(sed -n 's/^root_flange[[:space:]]*=[[:space:]]*\([0-9.]*\).*/\1/p' "$SCAD" designs/default.scad | head -n 1)
JC=joiner_collar; [ "$RF" = 0 ] && JC=
for p in $WING $SERVO $JC; do
  for s in left right; do
    echo "-> $OUT/${p}_${s}.stl"
    openscad --backend=Manifold -q -o "$OUT/${p}_${s}.stl" -D "part=\"$p\"" -D "side=\"$s\"" $EXTRA "$SCAD"
  done
done
MO=$(sed -n 's/^motor[[:space:]]*=[[:space:]]*\([a-z]*\).*/\1/p' "$SCAD" designs/default.scad | head -n 1)
MOUNT=motor_mount; [ "$MO" = false ] && MOUNT=
FI=$(sed -n 's/^fin[[:space:]]*=[[:space:]]*\([a-z]*\).*/\1/p' "$SCAD" designs/default.scad | head -n 1)
FIN=fin; [ "$FI" = false ] && FIN=
VT=$(sed -n 's/^v_tail[[:space:]]*=[[:space:]]*\([a-z]*\).*/\1/p' "$SCAD" designs/default.scad | head -n 1)
[ "$VT" = true ] && FIN=vtail_mount
for p in hinges body_nose body_tail body_end hatch_nose hatch_tail $MOUNT $FIN joiner; do
  echo "-> $OUT/${p}.stl"
  openscad --backend=Manifold -q -o "$OUT/${p}.stl" -D "part=\"$p\"" $EXTRA "$SCAD"
done
R="${TMPDIR:-/tmp}/flyingwing_report.echo"
openscad -o "$R" -D 'part="report"' $EXTRA "$SCAD" 2>/dev/null
sed 's/^ECHO: //; s/"//g' "$R" | tee "$OUT/report.txt"
