"""Phase P gate — pocket-park remediation + the return-rail gear band.

Scores the two mechanisms landed 2026-08-06 against the measured pocket-park
diagnosis (docs/handoffs/2026-08-06-phase-p-pocket-park-and-rail.md):

  * C_ROLL_T — the traverse (rolling-resistance) coefficient SPLIT: the
    floor-side translational half of traverse resistance takes its own,
    physically much smaller coefficient (~0.005, ordinary hard-plastic
    rolling resistance) instead of inheriting the tip-side spin-drain value
    (0.085). Charging translation at 0.085 was an 833 mm/s^2 Coulomb brake
    that measurably parked every sub-driven top (needle wander, ball coast,
    outer-band orbit) within ~0.5 s.
  * The return rail (roadmap 2c) — a toothed guide band around the inner
    face of the boundary wall meshing with the perimeter gear teeth every
    bit carries. Modeled as the rack-and-pinion no-slip constraint
    g = v_t + rho*w3, relaxed by a capped tangential force whose exact spin
    reaction (tau3 = F_t*rho) makes the pair dissipative by construction —
    the mesh converts spin into travel, which is what breaks the outer-band
    park: a top that arrives at the wall band with spin left gets
    accelerated back into play instead of whirl-parking in the trough.

All criteria run with the staged flag set ON (SLOPE_CONTACT_FRAME,
LOAD_TRANSFER, C_ROLL, D_RIM_MM, SURFACE_CONSTRAINT, K_DRAG_RESID analytic,
C_ROLL_T 0.005) in the roadmap 8.4 reference stadium — with WALL_RIM_SLOPE
raised 6.0 -> 12.0: 6.0 was the pre-rail containment knee, and the rail's
mesh speed at 8000 rpm (rho*w = 4.19 m/s) needs the banked-turn ceiling
sqrt(12*g*r) = 4.5 m/s. Defaults ship all of this OFF; criterion 1 pins the
no-op edges.

KNOWN, DOCUMENTED LIMIT (do not "fix" by widening tolerances): above ~8000
rpm the rail's mesh speed exceeds any banked containment, the dash comes off
the wall-band crest ballistically, and the out-of-bounds check is
height-agnostic while airborne — so the top flies OVER the boundary at 14k+
rpm (and at 3000 rpm via the crest ski-jump). That is the airborne-wall gap:
Phase 4's prerequisite, measured and traced in the 2026-08-06 handoff. This
gate therefore anchors rail behaviour at 8000 rpm (the competitive default)
and gates the rpm RESPONSE on the no-rail configuration, where it is robust.

Criteria:
  1. No-op edges: C_ROLL_T<0 == C_ROLL_T=C_ROLL exactly (legacy resolution),
     and a rail that is never reached leaves the trajectory bit-identical.
  2. Rail mesh physics (clean bench, every other channel severed): the
     mesh constraint g = v_t + rho*w3 closes to within tolerance while the
     body is in the band, dash direction follows spin handedness, and total
     mechanical energy is monotone non-increasing (the mesh converts, never
     manufactures).
  3. Park-break: ball and flat at 8000 rpm in the reference stadium spend
     <= 5% of their spin-alive frames parked (v < 15 mm/s while spin > 2000
     rpm) with the rail, >= 30% without it (the detector sees the disease),
     and both die honest deaths in the owner band.
  4. Needle anchor + rail locality: a needle bit never reaches the band —
     its trajectory is bit-identical with the rail on/off; it parks near the
     centre, never exceeds launch speed, and outlives the window.
  5. Archetype ordering: mobility needle << ball/flat (dash speeds), spin
     life needle > ball/flat, ball/flat lives inside the owner band.
  6. rpm response (no-rail config, where it is unconfounded): flat path at
     8000 rpm >= 3x its 3000 rpm path, both with honest deaths.
  7. Umbrella: score_tipcontact.py (the parity + traverse criteria this
     landing touched) still passes.

Self-tests:
  S1 severed mesh spin reaction (RAIL_SPIN_COUPLE = 0) -> criterion 2's
     energy monotonicity MUST fail (an unpaid dash is free energy).
  S2 rail through the launch spot (RAIL_R_MM = 60) -> criterion 4's
     locality MUST fail (proves the bit-identity check can see engagement).

Usage:
    python sim/score_pocket.py [--params sim/params.py] [--skip-umbrella]

Exits 0 iff all criteria pass; 1 on criteria failure; 2 on scorer
corruption (a self-test's deliberately-severed mechanism went undetected).
"""
import sys
import os
import json
import math
import types
import argparse
import subprocess
import importlib.util

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(SIM_DIR)
sys.path.insert(0, SIM_DIR)

spec = importlib.util.spec_from_file_location("battle", os.path.join(SIM_DIR, "battle.py"))
battle = importlib.util.module_from_spec(spec)
spec.loader.exec_module(battle)

G = 9806.65
RPM = 2.0 * math.pi / 60.0          # rad/s per rpm


def load_params(params_path):
    spec_ = importlib.util.spec_from_file_location("params", params_path)
    mod = importlib.util.module_from_spec(spec_)
    spec_.loader.exec_module(mod)
    return mod


def clone_params(params, **over):
    d = {k: getattr(params, k) for k in dir(params) if not k.startswith("_")
         and isinstance(getattr(params, k), (int, float, str))}
    d.update(over)
    return types.SimpleNamespace(**d)


PROPS = json.load(open(os.path.join(REPO_DIR, "props.json")))

# The staged flag set (the roadmap's ledger) + this landing's split value.
FLAGS = dict(SLOPE_CONTACT_FRAME=1, LOAD_TRANSFER=1, C_ROLL=0.085,
             D_RIM_MM=0.05, SURFACE_CONSTRAINT=1, K_DRAG_RESID=7.0736e-05,
             C_ROLL_T=0.005)

# Roadmap 8.4 reference stadium, WALL_RIM_SLOPE 6 -> 12 (see module doc).
REF = dict(R_BOWL_MM=105.0, BOWL_WALL_SLOPE=0.50, BOWL_PROFILE_EXP=2.5,
           R_WALL_MM=165.0, WALL_LEDGE_SLOPE=-0.12,
           R_OUT_MM=182.5, WALL_RIM_SLOPE=12.0, WALL_PROFILE_EXP=2.0,
           K_WALL=0.0)

RAIL = dict(RAIL_R_MM=170.0)

# Bowl-interior rip (r = 60 mm — launches go INTO the bowl; the old r = 95
# bench launch started practically on the ridge crest of a 105 mm bowl).
RIP = {"x": 56.8, "y": -18.9, "vx": -150.0, "vy": -420.0}

TIPS = {"needle": (0.2, 0.5), "ball": (0.5, 5.0), "flat": (None, None)}

PARK_V_MM_S = 15.0                  # "parked" speed threshold
PARK_SPIN_RAD_S = 2000.0 * RPM      # ...while still carrying real spin


def tip_props(tip):
    props = dict(PROPS)
    rf, rc = TIPS[tip]
    if rf is not None:
        props["tip_r_flat_mm"], props["tip_r_curv_mm"] = rf, rc
    return props


def solo(props, params, launch, t_max):
    return battle.simulate_battle(
        [{"id": "A", "props": props, "launch": launch}], params, t_max=t_max)


def ref_run(base, tip, rpm, t_max, rail=True, **over):
    merged = dict(FLAGS, **REF)
    if rail:
        merged.update(RAIL)
    merged.update(over)
    p = clone_params(base, **merged)
    launch = dict(RIP, spin_rpm=float(rpm), spin_dir=1, t=0.0)
    return solo(tip_props(tip), p, launch, t_max)


def alive(traj):
    return [s for s in traj["steps"] if s["alive"]]


def path_of(steps):
    return sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"])
               for a, b in zip(steps, steps[1:]))


def vmax_of(steps):
    return max(math.hypot(s["vx"], s["vy"]) for s in steps)


def park_frac(steps):
    """Fraction of spin-alive frames spent parked (the whirl-park tell)."""
    spinny = [s for s in steps if abs(s["spin"]) > PARK_SPIN_RAD_S]
    if not spinny:
        return 0.0
    parked = sum(1 for s in spinny
                 if math.hypot(s["vx"], s["vy"]) < PARK_V_MM_S)
    return parked / len(spinny)


def death_of(traj):
    b = traj["bodies"]["A"]
    return b["death_cause"], b["death_t"]


# --------------------------------------------------------------------------
# Criteria
# --------------------------------------------------------------------------
def crit1_noop_edges(base):
    """C_ROLL_T<0 must resolve to the legacy single coefficient EXACTLY, and
    a rail that is never reached must leave the trajectory bit-identical."""
    # (a) legacy resolution: explicit split == C_ROLL when split is negative
    pa = clone_params(base, **dict(FLAGS, C_ROLL_T=-1.0), **REF)
    pb = clone_params(base, **dict(FLAGS, C_ROLL_T=FLAGS["C_ROLL"]), **REF)
    launch = dict(RIP, spin_rpm=8000.0, spin_dir=1, t=0.0)
    sa = json.dumps(solo(tip_props("flat"), pa, launch, 4.0)["steps"])
    sb = json.dumps(solo(tip_props("flat"), pb, launch, 4.0)["steps"])
    legacy_exact = sa == sb
    # (b) covered by crit4's rail-locality bit-identity; repeated here on a
    # short window so this criterion stands alone
    ta = json.dumps(ref_run(base, "needle", 8000, 10.0, rail=True)["steps"])
    tb = json.dumps(ref_run(base, "needle", 8000, 10.0, rail=False)["steps"])
    unreached_exact = ta == tb
    ok = legacy_exact and unreached_exact
    return {"pass": ok, "legacy_exact": legacy_exact,
            "unreached_exact": unreached_exact}


def _mesh_bench_params(base, **over):
    """Clean rail bench: reference dish, flat unbounded outer zone, every
    non-mesh channel severed, boundary far away."""
    sever = dict(MU_TIP_SCALE=0.0, K_DRAG_RESID=0.0, C_ROLL=0.0,
                 C_ROLL_T=-1.0, K_GRV_DAMP=0.0, K_IMP_DAMP=0.0,
                 K_WALL=0.0, K_VKICK=0.0, K_VKICK_WALL=0.0)
    bench = dict(R_BOWL_MM=105.0, BOWL_WALL_SLOPE=0.50, BOWL_PROFILE_EXP=2.5,
                 R_WALL_MM=165.0, WALL_LEDGE_SLOPE=0.0, WALL_RIM_SLOPE=0.0,
                 WALL_PROFILE_EXP=1.0, R_OUT_MM=500.0,
                 SLOPE_CONTACT_FRAME=1, LOAD_TRANSFER=1, SURFACE_CONSTRAINT=1)
    return clone_params(base, **bench, **sever, **RAIL, **over)


def _mesh_run(base, spin_dir, t_max=3.0, **over):
    p = _mesh_bench_params(base, **over)
    # 3000 rpm: the mesh target (rho*w = 1.57 m/s) closes well inside the
    # band — at 8000 the cap-limited closing time matches the unbounded
    # bench body's band-exit time and the constraint only reaches ~80%
    launch = {"x": 169.0, "y": 0.0, "vx": 0.0, "vy": 0.0,
              "spin_rpm": 3000.0, "spin_dir": spin_dir, "t": 0.0}
    return solo(tip_props("ball"), p, launch, t_max)


def _mech_energy(traj):
    """KE_spin + KE_trans per frame (PE constant on the bench's flat outer
    zone; the dish is never entered)."""
    b = traj["bodies"]["A"]
    I = b["I_spin"]
    m = b["total_mass_g"]
    out = []
    for s in alive(traj):
        ke_s = 0.5 * I * s["spin"] * s["spin"]
        ke_t = 0.5 * m * (s["vx"] * s["vx"] + s["vy"] * s["vy"])
        out.append(ke_s + ke_t)
    return out


def crit2_rail_mesh(base, ratio_tol=0.08, e_rise_tol=0.005):
    """The mesh constraint g = v_t + rho*w3 closes to within tolerance while
    the body is in the band (the unbounded bench body eventually spirals off
    — the CONSTRAINT closing is the mesh physics, its terminal orbit is
    not); direction follows spin handedness; energy is monotone
    non-increasing (within integrator wiggle)."""
    rho = 5.0  # RAIL_GEAR_R_MM default
    out = {}
    ok = True
    for sd in (1, -1):
        traj = _mesh_run(base, sd)
        st = alive(traj)
        g0 = rho * 3000.0 * RPM
        best_rel, dir_ok = None, False
        for s in st:
            r = math.hypot(s["x"], s["y"])
            if not (165.0 <= r <= 450.0):
                continue
            v_t = (-s["vx"] * s["y"] + s["vy"] * s["x"]) / max(r, 1e-9)
            rel = abs(v_t + rho * s["spin"]) / g0
            if best_rel is None or rel < best_rel:
                best_rel = rel
                dir_ok = (v_t < 0) == (s["spin"] > 0)
        E = _mech_energy(traj)
        e0 = E[0]
        worst_rise = max((E[i + 1] - E[i]) for i in range(len(E) - 1)) / e0
        net_drop = (e0 - E[-1]) / e0
        ok_sd = best_rel is not None and best_rel <= ratio_tol and dir_ok \
            and worst_rise <= e_rise_tol and net_drop > 0.0
        out[f"sd{sd:+d}"] = {"mesh_rel_err": best_rel and round(float(best_rel), 4),
                             "dir_ok": bool(dir_ok),
                             "worst_e_rise": round(float(worst_rise), 6),
                             "net_e_drop": round(float(net_drop), 4)}
        ok = ok and ok_sd
    out["pass"] = ok
    return out


def crit3_park_break(base, frac_with=0.05, frac_without=0.30,
                     t_lo=10.0, t_hi=45.0):
    out = {}
    ok = True
    for tip in ("ball", "flat"):
        traj = ref_run(base, tip, 8000, 45.0, rail=True)
        pf = park_frac(alive(traj))
        cause, t = death_of(traj)
        honest = cause in ("sleep_out", "topple") and t is not None \
            and t_lo <= t <= t_hi
        out[tip] = {"park_frac": round(pf, 3), "death": cause,
                    "death_t": t and round(t, 1)}
        ok = ok and pf <= frac_with and honest
    # detector arm: without the rail the ball whirl-parks with spin left
    traj0 = ref_run(base, "ball", 8000, 40.0, rail=False)
    pf0 = park_frac(alive(traj0))
    out["ball_no_rail_park_frac"] = round(pf0, 3)
    ok = ok and pf0 >= frac_without
    out["pass"] = ok
    return out


def crit4_needle_anchor(base):
    ta = ref_run(base, "needle", 8000, 50.0, rail=True)
    tb = ref_run(base, "needle", 8000, 50.0, rail=False)
    sa, sb = alive(ta), alive(tb)
    identical = json.dumps(sa) == json.dumps(sb)
    tail = sa[int(len(sa) * 0.75):]
    r_tail = sum(math.hypot(s["x"], s["y"]) for s in tail) / len(tail)
    vmax = vmax_of(sa)
    v0 = math.hypot(RIP["vx"], RIP["vy"])
    survives = sa[-1]["t"] >= 49.5
    ok = identical and r_tail <= 30.0 and vmax <= 1.1 * v0 and survives
    return {"pass": ok, "rail_identical": identical,
            "r_tail": round(r_tail, 1), "vmax": round(vmax, 0),
            "survives_window": survives}


def crit5_ordering(base, t_lo=10.0, t_hi=45.0):
    runs = {tip: ref_run(base, tip, 8000, 50.0, rail=True)
            for tip in ("needle", "ball", "flat")}
    vm = {tip: vmax_of(alive(tr)) for tip, tr in runs.items()}
    deaths = {tip: death_of(tr) for tip, tr in runs.items()}
    needle_alive = deaths["needle"][1] is None
    mobility_ok = vm["needle"] < 0.25 * vm["ball"] and vm["flat"] >= 1500.0
    lives_ok = all(deaths[t][1] is not None and t_lo <= deaths[t][1] <= t_hi
                   for t in ("ball", "flat"))
    ok = mobility_ok and needle_alive and lives_ok
    return {"pass": ok, "vmax": {k: round(v) for k, v in vm.items()},
            "deaths": {k: (c, t and round(t, 1)) for k, (c, t) in deaths.items()},
            "needle_outlives": needle_alive}


def crit6_rpm_response(base, min_ratio=3.0):
    lo = ref_run(base, "flat", 3000, 45.0, rail=False)
    hi = ref_run(base, "flat", 8000, 45.0, rail=False)
    p_lo, p_hi = path_of(alive(lo)), path_of(alive(hi))
    d_lo, d_hi = death_of(lo), death_of(hi)
    honest = all(c in ("sleep_out", "topple") for c, _ in (d_lo, d_hi))
    ratio = p_hi / max(p_lo, 1e-9)
    ok = ratio >= min_ratio and honest
    return {"pass": ok, "path_3000_mm": round(p_lo), "path_8000_mm": round(p_hi),
            "ratio": round(ratio, 2),
            "deaths": [d_lo[0], d_hi[0]]}


def crit7_umbrella(params_path, skip=False):
    if skip:
        return {"pass": True, "skipped": True}
    r = subprocess.run([sys.executable, os.path.join(SIM_DIR, "score_tipcontact.py")],
                       capture_output=True, text=True, cwd=REPO_DIR)
    return {"pass": r.returncode == 0, "returncode": r.returncode}


# --------------------------------------------------------------------------
# Self-tests — a severed mechanism must be DETECTED (criterion fails)
# --------------------------------------------------------------------------
def self_tests(base):
    out = {}
    # S1: unpaid dash -> crit2's energy monotonicity must fail
    battle.RAIL_SPIN_COUPLE = 0.0
    try:
        r = crit2_rail_mesh(base)
        out["S1_unpaid_dash_detected"] = not r["pass"]
    finally:
        battle.RAIL_SPIN_COUPLE = 1.0
    # S2: rail through the launch spot -> crit4's locality must fail
    def ref_run_bad(b_, tip, rpm, t_max, rail=True, **over):
        over = dict(over, RAIL_R_MM=60.0) if rail else over
        return ref_run(b_, tip, rpm, t_max, rail=rail, **over)
    ta = ref_run_bad(base, "needle", 8000, 20.0, rail=True)
    tb = ref_run(base, "needle", 8000, 20.0, rail=False)
    out["S2_centre_rail_detected"] = (json.dumps(alive(ta))
                                      != json.dumps(alive(tb)))
    out["pass"] = all(v for k, v in out.items() if k != "pass")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--params", default=os.path.join(SIM_DIR, "params.py"))
    ap.add_argument("--skip-umbrella", action="store_true")
    args = ap.parse_args()
    base = load_params(args.params)

    crits = [
        ("1. No-op edges (split resolution + unreached rail)",
         crit1_noop_edges(base)),
        ("2. Rail mesh physics (ratio/direction/energy)",
         crit2_rail_mesh(base)),
        ("3. Park-break (ball/flat rail vs whirl-park)",
         crit3_park_break(base)),
        ("4. Needle anchor + rail locality", crit4_needle_anchor(base)),
        ("5. Archetype ordering (mobility/spin life)", crit5_ordering(base)),
        ("6. rpm response, no-rail (8000 vs 3000)", crit6_rpm_response(base)),
        ("7. Umbrella: score_tipcontact",
         crit7_umbrella(args.params, args.skip_umbrella)),
    ]
    st = self_tests(base)

    print()
    print("PHASE P (POCKET PARK + RETURN RAIL) SCORE REPORT")
    print("━" * 74)
    all_ok = True
    for name, r in crits:
        ok = r.get("pass", False)
        all_ok = all_ok and ok
        detail = {k: v for k, v in r.items() if k != "pass"}
        print(f"[{'PASS' if ok else 'FAIL'}] {name}  {detail}")
    print(f"[{'PASS' if st['pass'] else 'FAIL'}] self-tests  "
          f"{ {k: v for k, v in st.items() if k != 'pass'} }")
    print("━" * 74)
    if not st["pass"]:
        print("RESULT: SCORER CORRUPTION (severed mechanism went undetected)")
        return 2
    print(f"RESULT: {'PASS' if all_ok else 'FAIL'}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
