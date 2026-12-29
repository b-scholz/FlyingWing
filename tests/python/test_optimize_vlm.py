# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""tools/optimize_vlm.py: the search limits (feasibility, the violation ranking, the Dutch-roll hold / walk) and the
trial generation, on hand-made evaluation results (no VLM run)."""
import pytest

import optimize_vlm as OV


def result(**kw):
    """an evaluation result of tools/vlm_eval.py that meets every limit"""
    r = dict(ld=12.0, points_ok=True, trim=1.0, clst=0.9, etast=0.3, reflex=0.0, yaw_roll=-0.020, robust_ok=True,
             spiral=-0.01, struct=0.5, dr_zeta=0.10, dr_zwn=0.20, dr_zeta_py=0.09, dr_zwn_py=0.18,
             points=[dict(de=1.0, trim_lim=4.0, stall=0.8)])
    r.update(kw)
    return r


def test_a_good_result_is_feasible_and_scores_its_objective():
    L = OV.Limits(result())
    assert L.feasible(result()) == (True, "")
    assert L.score(result(ld=13.5)) == (13.5, "")
    assert L.violation(result()) == 0


@pytest.mark.parametrize("change,name", [
    (dict(trim=5.0), "trim"), (dict(points_ok=False), "trim"), (dict(clst=0.8), "stall"), (dict(etast=0.6), "stall"),
    (dict(reflex=0.2), "reflex rule"), (dict(yaw_roll=-0.03), "yaw"), (dict(robust_ok=False), "robustness"),
    (dict(spiral=0.05), "spiral"), (dict(struct=-0.1), "structure"), (dict(struct=None), "structure"),
])
def test_each_limit_is_named_and_ranked(change, name):
    L = OV.Limits(result())
    ok, why = L.feasible(result(**change))
    assert not ok and name in why.split(",")
    if name not in ("trim",) or "trim" in change:
        assert L.violation(result(**change)) > 0
    assert L.score(result(**change))[0] < 0


def test_violation_grows_with_the_miss():
    L = OV.Limits(result())
    assert L.violation(result(trim=6.0)) > L.violation(result(trim=5.0)) > 0
    assert L.violation(None) == 1e9 and L.feasible(None) == (False, "failed")


def test_yaw_limit_is_relative_to_the_start():
    L = OV.Limits(result(yaw_roll=-0.020), yaw_tol=0.05)
    assert L.yaw_lim == pytest.approx(-0.021)
    assert L.feasible(result(yaw_roll=-0.0205))[0] and not L.feasible(result(yaw_roll=-0.0215))[0]


def test_dutch_roll_judged_on_the_chosen_model():
    r = result(dr_zeta=0.10, dr_zeta_py=0.05, dr_zeta_avl=0.12, dr_zwn_avl=0.3)
    assert OV.Limits(result(), dr_model="vlm").dr_vals(r)[0] == 0.10
    assert OV.Limits(result(), dr_model="py").dr_vals(r)[0] == 0.05
    assert OV.Limits(result(), dr_model="avl").dr_vals(r)[0] == 0.12
    assert OV.Limits(result(dr_zeta_avl=0.1, dr_zwn_avl=0.2), dr_model="avl").dr_vals(result())[0] == 0.10   # missing: plain


def test_dutch_roll_start_below_the_limit_is_held():
    start = result(dr_zeta_py=0.05, dr_zwn_py=0.12)
    L = OV.Limits(start, dr_zeta=0.08, dr_zwn=0.15)
    assert L.dr_held and L.dz_lim == 0.05 and L.dzw_lim == 0.12
    assert L.feasible(result(dr_zeta_py=0.05, dr_zwn_py=0.12))[0]          # no worse than the start: fine
    assert "dutch roll" in L.feasible(result(dr_zeta_py=0.04, dr_zwn_py=0.12))[1]


def test_dutch_roll_walk_demands_the_limit():
    start = result(dr_zeta_py=0.05, dr_zwn_py=0.12)
    L = OV.Limits(start, dr_zeta=0.08, dr_zwn=0.15, dr_walk=True)
    assert not L.dr_held and not L.feasible(start)[0]
    worse, better = result(dr_zeta_py=0.05, dr_zwn_py=0.12), result(dr_zeta_py=0.07, dr_zwn_py=0.14)
    assert L.violation(better) < L.violation(worse)                          # the walk ranks towards the limit
    assert L.feasible(result(dr_zeta_py=0.08, dr_zwn_py=0.15))[0]
    assert not L.feasible(result(dr_zeta_py=-0.01, dr_zwn_py=0.2))[0]       # undamped never passes


def test_structure_and_spiral_held_to_the_start():
    L = OV.Limits(result(struct=-0.16, spiral=0.02))
    assert L.s_lim == -0.16 and L.spiral_lim == 0.02
    assert L.feasible(result(struct=-0.16, spiral=0.02))[0]
    assert not L.feasible(result(struct=-0.2))[0] and not L.feasible(result(spiral=0.03))[0]


def test_battery_within_reach():
    L = OV.Limits(result(batt_miss=0.0))
    assert L.feasible(result(batt_miss=80.0))[0]                             # ahead of its bay: a longer nose follows
    for x in (-20.0, 200.0):                                                 # behind it, or further ahead than any nose
        r = result(batt_miss=x)
        assert L.feasible(r) == (False, "battery") and L.violation(r) > 0
    assert L.violation(result(batt_miss=-40.0)) > L.violation(result(batt_miss=-20.0))
    L = OV.Limits(result(batt_miss=-30.0))                                   # a start that is nose-heavy: no worse
    assert L.feasible(result(batt_miss=-30.0))[0] and not L.feasible(result(batt_miss=-45.0))[0]


def test_tip_margin_only_when_asked():
    r = result(tip_margin=0.05, tip_eta_first=0.5)
    assert OV.Limits(result()).feasible(r)[0]
    L = OV.Limits(result(), tip_margin=0.1)
    assert "tip stall" in L.feasible(r)[1] and L.violation(r) == pytest.approx((0.1 - 0.05)/0.05)
    assert "tip stall" in L.feasible(result(tip_margin=0.2, tip_eta_first=0.8))[1]       # first stall at the tip


# ---------------------------------------------------------------- trials
CUR = {"af": ["MH60", "MH62"], "sweep": 15, "washout": 10, "k1": 0.468, "k2": 0.32, "dih": 0,
       "chord": {"0.5": 1.0}, "ls": [-0.3, 0.0], "extra": {"winglet_toe": 0}}
CAND = {"af": ["MH45", "MH64"], "sweep": [12, 18], "chord": [0.9, 1.1], "tip": [1.1, 1.2], "wl_toe": [-1, 1],
        "fin": [1.0, 2.0], "shape": [(0.5, 0.2)]}


def test_trials_vary_one_variable_and_leave_cur_alone():
    before = repr(CUR)
    t = OV.make_trials("sweep", None, CUR, CAND)
    assert [x["sweep"] for x in t] == [12, 18] and all(x["washout"] == 10 for x in t)
    t = OV.make_trials("chord", "0.5", CUR, CAND)
    assert [x["chord"]["0.5"] for x in t] == [0.9, 1.1]
    t = OV.make_trials("af", 1, CUR, CAND)
    assert [x["af"] for x in t] == [["MH60", "MH45"], ["MH60", "MH64"]]
    assert repr(CUR) == before


def test_tip_airfoil_keeps_the_depth():
    tc = {"MH45": 9.85, "MH64": 8.58}
    t = OV.make_trials("af", 1, CUR, CAND, tip_depth=12.7, airfoil_tc=tc.get)
    assert [x["extra"]["tip_thickness_scale"] for x in t] == [round(12.7/9.85, 3), round(12.7/8.58, 3)]
    t0 = OV.make_trials("af", 0, CUR, CAND, tip_depth=12.7, airfoil_tc=tc.get)
    assert all("tip_thickness_scale" not in x["extra"] for x in t0)         # (only the tip station)


def test_fin_scaled_as_a_whole_and_winglet_keys():
    t = OV.make_trials("fin", None, CUR, CAND, fin0=(39.0, 40.0, 19.0))
    assert [(x["extra"]["fin_h"], x["extra"]["fin_chord"]) for x in t] == [(39.0, "[40, 19]"), (78.0, "[80, 38]")]
    assert all(x["extra"]["winglet_toe"] == 0 for x in t)                    # other extras stay
    t = OV.make_trials("wl_toe", None, CUR, CAND, wl_keys={"wl_toe": "winglet_toe"})
    assert [x["extra"]["winglet_toe"] for x in t] == [-1, 1]


def test_load_steps_stay_within_the_bounds():
    t = OV.make_trials("ls", 0, CUR, CAND, load_bounds=(-1/3, 0.0))
    vals = [x["ls"][0] for x in t]
    assert vals and all(-1/3 - 1e-9 <= v <= 0 for v in vals) and -0.3 not in vals
    assert len(set(vals)) == len(vals)
    t1 = OV.make_trials("ls", 1, CUR, CAND)
    assert sorted(x["ls"][1] for x in t1) == sorted(round(0.5*s, 4) for s in OV.LS_STEPS)   # higher terms: half steps


class TestStartStations:
    """a --start result carries its airfoil stations (they were lost: a 2- or 5-station design came back with the
    default 0, 0.5, 1)"""
    cur = staticmethod(lambda n, u=None: dict(af=["MH60"]*n, **({"u": u} if u else {})))

    def test_saved_stations_win(self):
        assert OV.start_stations(self.cur(2, [0, 1]), None, lambda: [0, 0.5, 1]) == [0.0, 1.0]

    def test_given_stations_win(self):
        assert OV.start_stations(self.cur(2, [0, 1]), [0, 0.7], lambda: None) == [0.0, 0.7]

    def test_design_then_default(self):
        u5 = [0, 0.25, 0.5, 0.75, 1]
        assert OV.start_stations(self.cur(5), None, lambda: u5) == u5
        assert OV.start_stations(self.cur(3), None, lambda: [0, 1]) == [0.0, 0.5, 1.0]

    def test_mismatch_stops(self):
        with pytest.raises(SystemExit):
            OV.start_stations(self.cur(5), None, lambda: [0, 1])
        with pytest.raises(SystemExit):
            OV.start_stations(self.cur(2, [0, 0.5, 1]), None, lambda: None)
