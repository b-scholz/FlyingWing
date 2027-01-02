# The V-tail: less reflex in the wing, and what it gains

A flying wing without a tail holds its own nose up: with reflexed airfoils and a lot of washout. Both cost lift and drag. With `v_tail = true` two small fixed panels on a longer tail cone do that job, and they also replace the fin. The wing can then use airfoils with almost no reflex and about half the washout. The elevons stay the only control surfaces: there are no servos in the tail.

Choose **V-tail** under *Tail* in PlankCraft's *New design* wizard, or start from [`wing1000_vtail_motor`](../designs/wing1000_vtail_motor.scad).

## Result: 1 m motor version, fin against V-tail

`wing1000_fin_motor` and `wing1000_vtail_motor`: the same span, motor and battery, both at 10 % static margin in the VLM, trimmed with the elevons.

![Trimmed L/D over the lift coefficient, fin and V-tail, in the lifting line, the vortex lattice and OpenFOAM](images/v-tail_polars.png)

| | centre fin | V-tail | change |
|---|---:|---:|---:|
| **L/D at CL 0.44**, lifting line | 12.7 | 14.4 | +13 % |
| **L/D at CL 0.44**, vortex lattice (VLM) | 12.3 | 14.0 | +14 % |
| **L/D at CL 0.44**, OpenFOAM | 9.4 | 10.9 | +16 % |
| best L/D, lifting line / VLM / OpenFOAM | 13.0 / 12.3 / 9.8 | 14.6 / 14.1 / 10.9 | +12 / +14 / +12 % |
| least sink (VLM) | 0.72 m/s | 0.67 m/s | -7 % |
| elevon at CL 0.44, VLM / OpenFOAM | -3.8° / -4.4° | -2.1° / -4.7° | |
| neutral point X, VLM / OpenFOAM | 73 / 78 mm | 77 / 82 mm | |
| static margin in OpenFOAM | 14 % | 14 % | |
| Dutch roll damping (browser lattice) | 0.09 | 0.08 | |
| washout | 10.6° | 6° | |
| mass | 279 g | 299 g | +20 g |

**How to read it.** The three methods disagree about the absolute L/D and agree about the difference. OpenFOAM's drag is too high at these Reynolds numbers ([cfd.md](cfd.md#how-much-the-mesh-matters)), and its error is similar for both aircraft. Expect a gain of about 10 to 15 %, not an L/D of exactly 14.

**Is it the tail, or only a better optimised wing?** Both were put through the same optimiser (`tools/optimize_vlm.py`, same margin, limits and lift coefficients). Weighted over three lift coefficients the fin version reached an L/D of 11.8 and the V-tail version 13.1, +11 %. A second fin run that started from the low-reflex airfoils was stopped early: it had not got beyond 11.9, and most of its wings broke a limit.

**Where OpenFOAM differs.** It sees more nose-down moment than the VLM, so the V-tail version needs as much up elevon as the fin version, not half of it. The gain remains, because it comes from the wing's airfoils and lift distribution. The panels and their mount make 6 % of the drag in OpenFOAM and carry a small down force.

**Strength and flutter** of the V-tail version, from `tools/fem_wing.py` and `tools/aeroelastic.py`: limit load +7.4 / -4.7 g (required: +5 / -2.5 g), lowest flutter speed 69 m/s. The panels themselves are not part of the strength calculation.

## What it costs

* **A longer nose.** The tail weighs about 13 g at a long arm; the battery has to balance it. The 1 m version's nose is 80 mm longer (it still prints in one piece, 248 mm). The wizard sets the length, and adds a third fuselage section where the nose gets longer than the printer is high.
* **20 g more**, so the same L/D is flown about 2 % faster.
* **Two more glue joints**, and the panels stand out: they are the first thing to break in a cartwheel.

## How it is built

| parameter | default | |
|---|---|---|
| `v_tail` | `false` | the V-tail in the fin's place (`fin = false`; winglets can stay) |
| `vt_chord` | `[0.056, 0.036] × span` | root and tip chord of a panel |
| `vt_h` | `0.088 × span` | length of a panel |
| `vt_sweep`, `vt_t` | 13°, 0.08 | leading-edge sweep, thickness (NACA 00xx) |
| `vt_dihedral` | 40° | angle of the panels above the horizontal: lower holds the nose better, higher gives more yaw stability |
| `vt_inc` | -4° | incidence: negative holds the nose up |
| `vt_socket` | 8 mm | depth of the sockets in the mount |
| `cone_len` | design | length of the tail cone: the lever arm |

Each panel (`vtail`, the same part left and right) is one vase-mode print. Both are glued into `vtail_mount`, a normally printed PLA or PETG part whose tab fits the pocket in the tail that the fin would use. The mount sets the angle and the incidence. To change the incidence, print another mount.

The design report checks the sockets, the clearance to the propeller, the pocket and the stability, and gives the tail's volume coefficients and downwash.

## Repeat the analysis

```sh
make report DESIGN=designs/wing1000_vtail_motor.scad                           # lifting line and VLM
make cfd DESIGN=designs/wing1000_vtail_motor.scad CFD_ARGS="--level coarse"    # OpenFOAM, about 25 minutes on a 14-core computer
make cfd DESIGN=designs/wing1000_fin_motor.scad CFD_ARGS="--level coarse"      # the fin version
```

## How far to trust it

* The OpenFOAM values are from the coarse mesh (0.3 million cells for one half), and from one mesh only. All points settled.
* OpenFOAM's trimmed polar covers CL 0.25 to 0.47 for the V-tail version and 0.34 to 0.51 for the fin version. The stall was not compared.
* The lifting line and the VLM treat the tail in the wing's downwash, without the fuselage's wake. The propeller is in none of the three.
* Neither aircraft has been measured in flight for this comparison. Test the trim with hand launches over soft ground, as for every new wing.
