// The design report's words for a free-flying design (servo_place = none), applied to the finished text by report_data.js (freeText) and
// tools/make_report.py (which reads the braces as JSON: double quotes, no comments inside). all, either: [old, new]; glider: also without a
// motor; cut: [from, up to (kept)]. web/test/report_parity.mjs checks that the entries still find their text ("either": one of several texts).
export default {
  "all": [
    ["some induced drag and some of the elevon travel go into trim.", "some induced drag goes into trim."],
    ["The elevons sit on the outer, swept part of the trailing edge, far behind the CG, so they act both as elevator (together) and as ailerons (opposite).", "There are no control surfaces: the washout makes the pitching moment zero at one lift coefficient, and the CG chooses which one; sweep, fin and winglets keep the wing level and straight."],
    ["becomes very sensitive to elevator and gusts", "becomes very sensitive to gusts"],
    ["(first strip at cl_max, elevon neutral; lifting line)", "(first strip at cl_max; lifting line)"],
    ["Trimming costs little here because the bell loading is designed to be self-trimming near the design CL; the trimmed curves differ from the untrimmed one mainly through the elevon's effect on the span loading. The elevon trim chart shows the deflection needed at each CL: positive (trailing edge down) when the CG is aft of the zero-trim CG, as built.", "Nothing trims this wing in the air: every CL of the curves belongs to one position of the CG. The last chart shows which CL the wing flies at by itself for each static margin: further forward it flies faster, further aft slower, until it stalls or loses its stability."],
    ["which makes its short-period mode quick and its response to elevator crisp", "which makes its short-period mode quick"],
    ["is where the CG would sit for zero elevon deflection at the design CL", "is where the CG has to sit for the wing to fly by itself at the design CL"],
    ["(lifting line, trimmed as built)", "(lifting line, each CL with the CG that trims it)"]
  ],
  "either": [
    ["so the tips and the elevons keep flying and the wing drops its nose", "so the tips keep flying and the wing drops its nose"],
    ["a tip stall rolls the wing and takes away the elevon authority (critical)", "a tip stall rolls the wing, and nobody is there to level it (critical)"],
    ["the bank slowly tightens unless corrected, normal and harmless if slow", "a bank slowly tightens, and nobody is there to correct it: more sweep or winglets help"],
    [" g at the tail, elevons, outer wing)", " g at the tail, outer wing)"],
    ["(motor, tail cone, servos)", "(motor, tail cone)"]
  ],
  "glider": [
    ["none (glider); the battery feeds the receiver and the servos", "none (glider); a ballast in the battery bay sets the CG"],
    [" g + battery ", " g + trim ballast "],
    ["| battery | ", "| trim ballast | "],
    ["CG as built (battery at X", "CG as built (ballast at X"],
    ["battery position needed for the target", "ballast position needed for the target"],
    ["| battery bay | ", "| battery bay (for the ballast) | "],
    ["Moving the battery by 1 mm", "Moving the ballast by 1 mm"],
    ["mm of battery travel", "mm of ballast travel"],
    ["the battery and the electronics go as far aft as the balance needs", "the ballast sits as far forward as the balance needs"],
    ["trimmed with the battery as built", "with the ballast as built"]
  ],
  "cut": [["**Cn_δa** (", "The **spiral** criterion"]]
}
