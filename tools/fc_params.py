#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Flight-controller parameters of a design (INAV, ArduPilot Plane, PX4) from its analyses.

From the VLM (tools/vlm_wing.py, at the target CG): the trimmed stall speed, the best-L/D and minimum-sink speeds, the
trim angle of attack and elevon reflex at cruise, the roll rate at full aileron and the pitch rate at full elevator
(the elevon mix gives each half the throw), the trimmed polar (ArduPilot's soaring polar). From the other analyses
when present: the structural load factors (fem.json), the dynamic gust result (flight.json: the speed where a design
gust reaches the structural limit), the flutter speed (aeroelastic.json), the propulsion (propulsion.json: climb, top
speed, cruise rpm). Derived: speed limits, bank and pitch limits, rate limits, feed-forward gains (INAV, PX4), level
pitch trim, loiter radius, cruise throttle, TECS / navigation settings, hand-launch settings.

Writes output/<design>/report/fc.md (the values and where each comes from, setup steps), fc_inav.txt (INAV CLI),
fc_ardupilot.param (Mission Planner / QGC parameter file), fc_px4.txt (PX4 console `param set` lines) and fc.json.

Targets: INAV 7 / 8, ArduPilot Plane 4.5+, PX4 1.14+. Only parameters whose names and units are stable in these
versions are set; the rate PIDs (P, I, D) are left at the firmware defaults for its autotune (INAV AUTOTUNE mode,
ArduPilot AUTOTUNE, PX4 fixed-wing autotune).

usage: .venv/bin/python tools/fc_params.py designs/wing1860_fin_motor.scad [--out output/<name>/report]
"""
import argparse, json, math, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vlm_wing as VW                                         # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
G0, RHO = 9.81, 1.225
MIX = 0.5                     # elevon mixing: full roll or full pitch stick gives each elevon half its throw


def load(out, f):
    p = os.path.join(out, f)
    return json.load(open(p)) if os.path.exists(p) else None


def analyse(design, out, vd):
    m = VW.Model(design, 12, 40); sc = m.sc
    xcg = sc["CG_TGT"]; S = sc["AREA"]/1e6; b = sc["span"]/1000; c = sc["MAC"]/1000
    W = m.W; mass = W/G0
    D0 = VW.derivs(m, sc["cl_design"], xcg)
    vs, clmax, env = VW.envelope(m, xcg, D0)
    # polar (trimmed) over CL: best L/D and minimum sink
    pol = []
    for CL in np.linspace(0.25, 0.95*clmax, 16):
        try:
            P = m.perf(CL, xcg)
        except Exception:
            continue
        if VW.flies(P, CL, VW.el_limit(sc)):
            continue
        V = float(m.V(CL)); pol.append(dict(CL=CL, CD=P["CD"], LD=P["LD"], V=V, sink=V/P["LD"], alpha=P["alpha"], de=P["de"]))
    best = max(pol, key=lambda r: r["LD"]); mins = min(pol, key=lambda r: r["sink"])
    # soaring polar CD = CD0 + B CL^2 (least squares)
    A = np.array([[1, r["CL"]**2] for r in pol]); y = np.array([r["CD"] for r in pol])
    cd0, B = np.linalg.lstsq(A, y, rcond=None)[0]
    prop = load(out, "propulsion.json"); own = prop["own"] if prop else None
    motor = bool(sc.get("motor", 1))
    v_cr = float(own["v_cruise"]) if (motor and own and own.get("v_cruise")) else best["V"]
    v_cr = max(v_cr, 1.25*vs)
    CLc = 2*W/(RHO*v_cr**2*S)
    Pc = m.perf(CLc, xcg, V=v_cr)
    Dc = VW.derivs(m, CLc, xcg)
    throw = min(sc["throw"], 20.0)
    # roll: steady pb/2V for the real aileron MIX*throw (the VLM effective deflection about the trim)
    def p_full(V, P, D):
        de = P["de"]; da = MIX*throw
        dv = (m.el.eff(de + da) - m.el.eff(de - da))/2
        ph = -D["CLDA_V"]*math.radians(float(dv))/D["CLP"]
        return ph*2*V/b                                       # rad/s
    pr = p_full(v_cr, Pc, Dc)
    # pitch: elevon per g in a pull at cruise speed (trimmed, with the pull's pitch rate)
    # (a small step: at cruise a 2 g pull may already be past the stall)
    dn = 0.3
    P2 = m.perf((1 + dn)*CLc, xcg, V=v_cr, n=1 + dn, qh=dn*G0/v_cr*c/(2*v_cr))
    dpg = abs(P2["de"] - Pc["de"])/dn                         # real deg per g
    q_per_deg = (G0/v_cr)/max(dpg, 1e-6)                      # rad/s per deg of elevator
    qr = q_per_deg*MIX*throw
    # limits from the other analyses
    fem, fl, ae = load(out, "fem.json"), load(out, "flight.json"), load(out, "aeroelastic.json")
    n_pos = fem["n_pos"] if fem else 5.0
    n_neg = fem["n_neg"] if fem else 2.5
    v_flut = (ae.get("v_flutter") if ae else None) or None
    v_gust = None
    if fl and fl.get("gust") and fem:
        rows = sorted(fl["gust"]["rows"], key=lambda r: r["V"])
        for r0, r1 in zip(rows[:-1], rows[1:]):
            if r0["n_rbm"] <= n_pos < r1["n_rbm"]:
                v_gust = r0["V"] + (n_pos - r0["n_rbm"])/(r1["n_rbm"] - r0["n_rbm"])*(r1["V"] - r0["V"]); break
        if v_gust is None and rows and rows[0]["n_rbm"] > n_pos:
            v_gust = rows[0]["V"]
    return dict(m=m, sc=sc, xcg=xcg, vs=vs, clmax=clmax, pol=pol, best=best, mins=mins, cd0=float(cd0), B=float(B),
                v_cr=v_cr, CLc=CLc, Pc=Pc, pr=pr, qr=qr, dpg=dpg, throw=throw, n_pos=n_pos, n_neg=n_neg, v_flut=v_flut,
                v_gust=v_gust, vd=vd, own=own, motor=motor, mass=mass, S=S, b=b, c=c, W=W, fl=fl, fem=fem,
                fp=bool(sc.get("flaperon")))


def derive(A):
    """the flight-controller quantities (SI / deg), each with its source"""
    vs, v_cr = A["vs"], A["v_cr"]
    own = A["own"]
    v_min = 1.25*vs
    lim = [(0.9*A["vd"], f"0.9 × the design dive speed V_D {A['vd']:g} m/s")]
    if A["v_flut"]:
        lim.append((A["v_flut"]/1.2, f"flutter {A['v_flut']:.0f} m/s / 1.2"))
    if A["motor"] and own and own.get("vtop"):
        lim.append((own["vtop"], f"top speed in level flight {own['vtop']:.0f} m/s"))
    v_max, v_max_src = min(lim)
    v_max = max(v_max, 1.3*v_cr)
    # bank: the load factor the structure allows with margin and the stall at cruise allows
    n_stall = (v_cr/vs)**2
    n_ok = min(A["n_pos"]/1.5, 0.8*n_stall)
    bank = max(25.0, min(60.0, math.degrees(math.acos(min(1.0, 1/max(n_ok, 1.0001))))))
    nav_bank = min(35.0, bank)
    loiter = 1.3*v_cr**2/(G0*math.tan(math.radians(nav_bank)))
    # pitch limits
    if A["motor"] and own and own.get("climb") and own.get("v_climb"):
        gam = math.degrees(math.asin(min(0.9, own["climb"]/own["v_climb"])))
        climb = own["climb"]
    else:
        gam, climb = 0.0, 0.0
    p_up = max(10.0, min(30.0, gam + A["Pc"]["alpha"] + 5))
    p_dn = -20.0
    # rates: 80 % of what full stick gives at cruise, pitch also within the structural load factor at cruise
    p_deg = math.degrees(A["pr"]); q_deg = math.degrees(A["qr"])
    q_struct = math.degrees(G0*(A["n_pos"]/1.5 - 1)/v_cr)
    roll_rate = 0.8*p_deg
    pitch_rate = min(0.8*q_deg, q_struct)
    # throttle at cruise ~ rpm ratio to static full throttle (prop power ~ rpm^3, voltage ~ rpm): a starting value
    thr = None
    if A["motor"] and own and own.get("rpm_cruise") and own.get("rpm0"):
        thr = max(25.0, min(80.0, 100*own["rpm_cruise"]/own["rpm0"]))
    de = A["Pc"]["de"]                                         # elevon reflex at cruise (real deg, + TE down)
    return dict(v_min=v_min, v_max=v_max, v_max_src=v_max_src, bank=bank, nav_bank=nav_bank, loiter=loiter, p_up=p_up, p_dn=p_dn,
                gam=gam, climb=climb, roll_rate=roll_rate, pitch_rate=pitch_rate, p_full=p_deg, q_full=q_deg, q_struct=q_struct,
                thr=thr, trim_pitch=A["Pc"]["alpha"], de=de, pwm_trim=de/A["throw"]*500, n_ok=n_ok,
                sink_min=A["mins"]["sink"], ff_inav_r=31*500/max(p_deg, 1), ff_inav_p=31*500/max(q_deg, 1),
                ff_px4_r=1/max(A["pr"], 1e-3), ff_px4_p=1/max(A["qr"], 1e-3), soar_k=2*A["W"]/(RHO*A["S"]))


def write(A, Dv, out, name):
    sc = A["sc"]; motor = A["motor"]; fp = A["fp"]
    r = lambda x, n=0: round(x, n) if n else int(round(x))
    # ---------------- INAV
    I = [f"# {name}: INAV CLI (INAV 7 / 8) generated by tools/fc_params.py - paste into the CLI, then `save`",
         "# Check every servo direction and endpoint on the bench before flying; the PIDs stay at the defaults: run AUTOTUNE.",
         "set platform_type = FLYING_WING",
         "# mixer: servo 1 left elevon, servo 2 right elevon. Compare with the Configurator's Flying Wing preset for your board (it may",
         "# number the elevon outputs differently) and reverse servos in the Outputs tab until stick and surfaces agree.",
         "mmix reset", *(["mmix 0 1.000 0.000 0.000 0.000"] if motor else []),
         "smix reset",
         f"smix 0 1 0 {r(100*MIX)} 0", f"smix 1 1 1 {r(100*MIX)} 0", f"smix 2 2 0 {r(100*MIX)} 0", f"smix 3 2 1 {-r(100*MIX)} 0"]
    if fp:
        I += ["# flaperons as flaps (FLAPERON mode): S3 left, S4 right (input 14 = FEATURE FLAPS)", "smix 4 3 14 100 0", "smix 5 4 14 -100 0"]
    I += [f"set fw_reference_airspeed = {r(100*A['v_cr'])}",
          f"set nav_fw_cruise_speed = {r(100*A['v_cr'])}",
          f"set fw_level_pitch_trim = {Dv['trim_pitch']:.1f}",
          f"set max_angle_inclination_rll = {r(10*Dv['bank'])}",
          f"set max_angle_inclination_pit = {r(10*max(Dv['p_up'], -Dv['p_dn']))}",
          f"set roll_rate = {max(6, min(180, r(Dv['roll_rate']/10)))}",   # (INAV's minimum is 60 deg/s)
          f"set pitch_rate = {max(6, min(180, r(Dv['pitch_rate']/10)))}",
          f"set fw_ff_roll = {max(5, min(255, r(Dv['ff_inav_r'])))}",
          f"set fw_ff_pitch = {max(5, min(255, r(Dv['ff_inav_p'])))}",
          f"set nav_fw_bank_angle = {r(Dv['nav_bank'])}",
          f"set nav_fw_climb_angle = {r(max(5, min(25, Dv['gam'] if motor else 5)))}",
          f"set nav_fw_dive_angle = {r(min(15, -Dv['p_dn']))}",
          f"set nav_fw_loiter_radius = {r(100*max(30, Dv['loiter']))}"]
    if motor:
        I += [f"set nav_fw_cruise_thr = {r(1000 + 10*Dv['thr'])}" if Dv["thr"] else "",
              f"set nav_fw_launch_climb_angle = {r(max(10, min(20, Dv['gam'])))}",
              "set nav_fw_launch_velocity = 300", "set nav_fw_launch_accel = 1863"]
    I = [x for x in I if x] + ["save"]
    open(os.path.join(out, "fc_inav.txt"), "w").write("\n".join(I) + "\n")
    # ---------------- ArduPilot
    P = [("SERVO1_FUNCTION", 77, "elevon left"), ("SERVO2_FUNCTION", 78, "elevon right"), ("MIXING_GAIN", MIX, "elevon mix")]
    P += [("SERVO3_FUNCTION", 70, "throttle")] if motor else [("THR_MAX", 0, "glider: no motor"), ("SOAR_ENABLE", 1, "thermalling in AUTO / FBWB")]
    if fp:
        P += [("SERVO5_FUNCTION", 2, "flaperon left as flap"), ("SERVO6_FUNCTION", 2, "flaperon right as flap (reverse one)")]
    P += [("AIRSPEED_STALL", r(A["vs"], 1), "trimmed stall (VLM)"), ("AIRSPEED_MIN", r(Dv["v_min"], 1), "1.25 x stall"),
          ("AIRSPEED_CRUISE", r(A["v_cr"], 1), "cruise"), ("AIRSPEED_MAX", r(Dv["v_max"], 1), Dv["v_max_src"]),
          ("SCALING_SPEED", r(A["v_cr"], 1), "gain scaling reference = cruise"),
          ("ROLL_LIMIT_DEG", r(Dv["bank"]), "bank: structure / stall margin"), ("PTCH_LIM_MAX_DEG", r(Dv["p_up"]), "pitch up"),
          ("PTCH_LIM_MIN_DEG", r(Dv["p_dn"]), "pitch down"), ("PTCH_TRIM_DEG", r(Dv["trim_pitch"], 1), "level-flight pitch at cruise (board flat on the joiner plate)"),
          ("RLL2SRV_RMAX", r(Dv["roll_rate"]), "roll rate limit, deg/s"), ("PTCH2SRV_RMAX_UP", r(Dv["pitch_rate"]), "pitch rate limit, deg/s"),
          ("PTCH2SRV_RMAX_DN", r(Dv["pitch_rate"]), "pitch rate limit, deg/s"), ("STALL_PREVENTION", 1, ""),
          ("WP_LOITER_RAD", r(max(30, Dv["loiter"])), "loiter radius m"), ("TECS_SINK_MIN", r(Dv["sink_min"], 2), "minimum sink (VLM polar)"),
          ("TECS_SINK_MAX", r(max(3, 2*Dv["sink_min"]), 1), ""), ("TECS_PITCH_MAX", r(Dv["p_up"]), ""), ("TECS_PITCH_MIN", r(Dv["p_dn"]), "")]
    if motor:
        P += [("TECS_CLMB_MAX", r(max(1.0, 0.7*Dv["climb"]), 1), "0.7 x the climb rate (propulsion)")]
        if Dv["thr"]:
            P += [("TRIM_THROTTLE", r(Dv["thr"]), "cruise throttle %, starting value")]
        P += [("TKOFF_THR_MINACC", 15, "hand launch: throttle on the throw"), ("TKOFF_THR_DELAY", 2, "")]
    P += [("SOAR_POLAR_CD0", r(A["cd0"], 4), "trimmed polar CD = CD0 + B CL^2 (VLM)"), ("SOAR_POLAR_B", r(A["B"], 4), ""),
          ("SOAR_POLAR_K", r(Dv["soar_k"], 1), "2 m g / (rho S)")]
    AP = [f"# {name}: ArduPilot Plane 4.5+ parameters generated by tools/fc_params.py (load in Mission Planner / QGC)",
          "# rate PIDs stay at the defaults: run AUTOTUNE. Check servo directions (SERVOn_REVERSED) and trims on the bench."]
    AP += [f"{k},{v}" + (f"    # {s}" if s else "") for k, v, s in P]
    open(os.path.join(out, "fc_ardupilot.param"), "w").write("\n".join(AP) + "\n")
    # ---------------- PX4
    X = [("FW_AIRSPD_STALL", r(A["vs"], 1)), ("FW_AIRSPD_MIN", r(Dv["v_min"], 1)), ("FW_AIRSPD_TRIM", r(A["v_cr"], 1)),
         ("FW_AIRSPD_MAX", r(Dv["v_max"], 1)), ("FW_R_LIM", r(Dv["bank"])), ("FW_P_LIM_MAX", r(Dv["p_up"])), ("FW_P_LIM_MIN", r(Dv["p_dn"])),
         ("FW_PSP_OFF", r(Dv["trim_pitch"], 1)), ("FW_R_RMAX", r(Dv["roll_rate"])), ("FW_P_RMAX_POS", r(Dv["pitch_rate"])),
         ("FW_P_RMAX_NEG", r(Dv["pitch_rate"])), ("FW_RR_FF", r(Dv["ff_px4_r"], 3)), ("FW_PR_FF", r(Dv["ff_px4_p"], 3)),
         ("FW_T_SINK_MIN", r(Dv["sink_min"], 2)), ("FW_T_SINK_MAX", r(max(3, 2*Dv["sink_min"]), 1)), ("NAV_LOITER_RAD", r(max(30, Dv["loiter"])))]
    if motor:
        X += [("FW_T_CLMB_MAX", r(max(1.0, 0.7*Dv["climb"]), 1))] + ([("FW_THR_TRIM", r(Dv["thr"]/100, 2))] if Dv["thr"] else [])
    PX = [f"# {name}: PX4 1.14+ (fixed wing, airframe 'Generic Flying Wing'); paste into the MAVLink console. Run the FW autotune."]
    PX += [f"param set {k} {v}" for k, v in X]
    open(os.path.join(out, "fc_px4.txt"), "w").write("\n".join(PX) + "\n")
    # ---------------- markdown
    vg = A["v_gust"]
    L = [f"# {name}: flight-controller parameters", "",
         f"Generated by `tools/fc_params.py` from the VLM (target CG X {A['xcg']:.1f}) and the FEM, flight, aeroelastic and propulsion "
         "results. Back to the [design report](README.md).", "",
         "Files: **[fc_inav.txt](fc_inav.txt)** (INAV 7 / 8 CLI), **[fc_ardupilot.param](fc_ardupilot.param)** (ArduPilot Plane 4.5+), "
         "**[fc_px4.txt](fc_px4.txt)** (PX4 1.14+ console). The rate PIDs stay at each firmware's defaults: tune them with its autotune. "
         "The values below are what the analyses support; check servo directions, endpoints and the CG on the bench before the first flight.", "",
         "## Values", "", "| quantity | value | INAV | ArduPilot | PX4 | from |", "|---|---:|---|---|---|---|",
         f"| stall speed (trimmed) | {A['vs']:.1f} m/s | – | AIRSPEED_STALL | FW_AIRSPD_STALL | VLM, CL max {A['clmax']:.2f} |",
         f"| minimum speed | {Dv['v_min']:.1f} m/s | – | AIRSPEED_MIN | FW_AIRSPD_MIN | 1.25 × stall |",
         f"| cruise speed | {A['v_cr']:.1f} m/s | nav_fw_cruise_speed, fw_reference_airspeed | AIRSPEED_CRUISE, SCALING_SPEED | FW_AIRSPD_TRIM | "
         + ("propulsion: cruise" if motor and A["own"] else f"best L/D ({A['best']['LD']:.1f})") + " |",
         f"| maximum speed | {Dv['v_max']:.1f} m/s | – | AIRSPEED_MAX | FW_AIRSPD_MAX | {Dv['v_max_src']} |",
         f"| level pitch at cruise | {Dv['trim_pitch']:+.1f}° | fw_level_pitch_trim | PTCH_TRIM_DEG | FW_PSP_OFF | VLM trim α (the board flat on the joiner plate, X forward) |",
         f"| bank limit | {Dv['bank']:.0f}° | max_angle_inclination_rll | ROLL_LIMIT_DEG | FW_R_LIM | n {Dv['n_ok']:.1f}: structure +{A['n_pos']:.1f} g / 1.5, stall at cruise × 0.8 |",
         f"| navigation bank | {Dv['nav_bank']:.0f}° | nav_fw_bank_angle | – | – | |",
         f"| pitch limits | +{Dv['p_up']:.0f}° / {Dv['p_dn']:.0f}° | max_angle_inclination_pit | PTCH_LIM_MAX_DEG / MIN | FW_P_LIM_MAX / MIN | "
         + (f"climb angle {Dv['gam']:.0f}° + trim α + 5°" if motor else "glider") + " |",
         f"| roll rate at full stick (cruise) | {Dv['p_full']:.0f}°/s → limit {Dv['roll_rate']:.0f}°/s | roll_rate | RLL2SRV_RMAX | FW_R_RMAX | VLM: pb/2V of ±{MIX*A['throw']:.0f}° aileron (mix {MIX:g} of ±{A['throw']:g}°) |",
         f"| pitch rate at full stick (cruise) | {Dv['q_full']:.0f}°/s → limit {Dv['pitch_rate']:.0f}°/s | pitch_rate | PTCH2SRV_RMAX_UP / DN | FW_P_RMAX_POS / NEG | "
         f"VLM: {A['dpg']:.1f}° elevon per g; structure allows {Dv['q_struct']:.0f}°/s |",
         f"| roll / pitch feed-forward | INAV {Dv['ff_inav_r']:.0f} / {Dv['ff_inav_p']:.0f}; PX4 {Dv['ff_px4_r']:.3f} / {Dv['ff_px4_p']:.3f} | fw_ff_roll / pitch | (autotune) | FW_RR_FF / FW_PR_FF | output for the rate at full stick |",
         f"| loiter radius | {max(30, Dv['loiter']):.0f} m | nav_fw_loiter_radius | WP_LOITER_RAD | NAV_LOITER_RAD | 1.3 × the turn radius at {Dv['nav_bank']:.0f}° bank, cruise |",
         f"| minimum sink | {Dv['sink_min']:.2f} m/s at {A['mins']['V']:.1f} m/s | – | TECS_SINK_MIN | FW_T_SINK_MIN | trimmed polar |",
         f"| soaring polar | CD0 {A['cd0']:.4f}, B {A['B']:.4f}, K {Dv['soar_k']:.1f} | – | SOAR_POLAR_CD0 / B / K | – | fit to the trimmed VLM polar |"]
    if motor:
        L += [f"| climb | {Dv['climb']:.1f} m/s ({Dv['gam']:.0f}°) | nav_fw_climb_angle, nav_fw_launch_climb_angle | TECS_CLMB_MAX (70 %) | FW_T_CLMB_MAX | propulsion |"]
        if Dv["thr"]:
            L += [f"| cruise throttle | {Dv['thr']:.0f} % | nav_fw_cruise_thr | TRIM_THROTTLE | FW_THR_TRIM | rpm at cruise / static rpm (a starting value) |"]
    L += ["", "## Setup", "",
          f"1. **Elevon neutral (reflex)**: at cruise the elevons trim at **{Dv['de']:+.1f}°** (+ TE down). Set the servos' centre so both "
          f"elevons sit there with the sticks centred: about **{Dv['pwm_trim']:+.0f} µs** from 1500 for ±{A['throw']:g}° over ±500 µs "
          "(INAV servo `middle`, ArduPilot SERVOn_TRIM, PX4 PWM_MAIN_DISn / CA trim). The integrators then only remove the rest.",
          f"2. **Throws**: ±{A['throw']:g}° mechanical; with the 50 % mix full roll or full pitch uses half of it each, both together all of it.",
          f"3. **CG**: balance at X {A['xcg']:.1f} mm (the target the parameters were computed for; see the design report). A CG further aft "
          "lowers the pitch trim and the stability margin: redo the pitch trim after moving it.",
          "4. **Board**: flat on the joiner plate, arrow forward. The level pitch trim above assumes that.",
          "5. **First flights**: manual / angle mode at the cruise speed, then the firmware's autotune; check the stall speed in flight before "
          "trusting AIRSPEED_MIN / the launch settings."]
    if vg:
        L += [f"6. **Turbulence**: a {A['fl']['gust']['U']:g} m/s gust reaches the structural limit at about **{vg:.0f} m/s** "
              "(flight checks, dynamic gust): keep the speed below that in rough air."]
    if Dv["roll_rate"] < 60:
        L += [f"7. **Roll authority**: full stick rolls only {Dv['p_full']:.0f}°/s at cruise (the elevons' share of the throw for roll is small "
              "against this wing's roll damping). INAV's lowest `roll_rate` is 60°/s, so its angle and rate modes ask for more than the elevons "
              "give in fast rolls: fly the first rolls gently; a larger elevon throw or a larger roll share in the mix raises it."]
    if not motor:
        L += ["", "Glider: no motor output; ArduPilot's soaring (SOAR_ENABLE = 1 with the polar above) uses thermals in AUTO / FBWB."]
    L += ["", "*Aileron differential (against adverse yaw, see the flight checks) is not a parameter of these firmwares for elevons; it "
          "can only be set in the transmitter for manual flight.*", ""]
    open(os.path.join(out, "fc.md"), "w").write("\n".join(L) + "\n")
    json.dump(dict(vs=A["vs"], v_min=Dv["v_min"], v_cruise=A["v_cr"], v_max=Dv["v_max"], bank=Dv["bank"], trim_pitch=Dv["trim_pitch"],
                   reflex=Dv["de"], roll_rate=Dv["roll_rate"], pitch_rate=Dv["pitch_rate"], loiter=max(30, Dv["loiter"]), v_gust=vg,
                   soar=[A["cd0"], A["B"], Dv["soar_k"]]), open(os.path.join(out, "fc.json"), "w"), indent=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design"); ap.add_argument("--out", default=None)
    ap.add_argument("--vd", type=float, default=25.0, help="design dive speed (m/s), as the FEM")
    a = ap.parse_args()
    import design_io; design_io.need_controls(a.design)  # noqa: E702
    name = os.path.splitext(os.path.basename(a.design))[0]
    out = a.out or os.path.join(ROOT, "output", name, "report"); os.makedirs(out, exist_ok=True)
    A = analyse(a.design, out, a.vd)
    Dv = derive(A)
    write(A, Dv, out, name)
    print(f"fc -> {out}/fc.md, fc_inav.txt, fc_ardupilot.param, fc_px4.txt: stall {A['vs']:.1f}, cruise {A['v_cr']:.1f}, "
          f"max {Dv['v_max']:.1f} m/s, bank {Dv['bank']:.0f} deg, pitch trim {Dv['trim_pitch']:+.1f} deg, reflex {Dv['de']:+.1f} deg")


if __name__ == "__main__":
    main()
