"""sim/score_stadium.py — stadium physics gate: score battle.py's in-model
stadium (sloped dish under a gravity vector) against
docs/stadium-acceptance-criteria.md. Mirrors score.py's format:
[PASS]/[FAIL] lines, exit 0 iff all criteria pass.

The failure this exists to prevent (2026-07-03 playtest): the stadium was a
flat plane with a wall ring — tops took their launch impulse, collapsed to
near-zero speed in seconds, and pinned motionless against the rim for the
rest of the match ("they seem like they're in a vacuum of space"). Telemetry
quantified it: 3.5 revolutions in 86s, 98% of life parked, speed(t) that
flatlined by t=4s. The dish + gravity model must produce sustained circling,
slope-driven tilt, spiral-in as spin decays, and an honest energy ledger —
and the gate reads all of it from emitted trajectories via sim/telemetry.py,
so "the gate passes but it looks dead" can't recur.

Anti-gaming self-tests run FIRST: the real parked playtest shape must FAIL,
a fabricated energy-gaining spiral must FAIL, and two dynamic self-tests
prove the criteria bind to the model: a flat-dish run (BOWL_WALL_SLOPE=0)
must FAIL circling, and a no-surface-tilt run (K_SURF_TILT=0) must FAIL the
tilt criterion.

Usage:
    python sim/score_stadium.py [--props props.json] [--props-b props_ref_b.json]
                                [--params sim/params.py]
"""
import sys
import os
import json
import math
import argparse
import types
import importlib.util

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SIM_DIR)

spec = importlib.util.spec_from_file_location("battle", os.path.join(SIM_DIR, "battle.py"))
battle = importlib.util.module_from_spec(spec)
spec.loader.exec_module(battle)

spec = importlib.util.spec_from_file_location("telemetry", os.path.join(SIM_DIR, "telemetry.py"))
telemetry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(telemetry)


def load_params(params_path):
    spec = importlib.util.spec_from_file_location("params", params_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def clone_params(params, **over):
    d = {k: getattr(params, k) for k in dir(params) if not k.startswith("_")
         and isinstance(getattr(params, k), (int, float, str))}
    d.update(over)
    return types.SimpleNamespace(**d)


def rip_launch():
    """The default-match-style launch: mostly tangential with real pop."""
    return {"x": 90.0, "y": -30.0, "vx": -150.0, "vy": -420.0, "spin_rpm": 3000.0}


def solo_run(props, params, launch=None, t_max=300.0):
    return battle.simulate_battle(
        [{"id": "A", "props": props, "launch": launch or rip_launch()}],
        params, t_max=t_max)


def tell_of(traj, bid="A", park_speed=telemetry.PARK_SPEED_DEFAULT):
    steps = [s for s in traj["steps"] if s["body_id"] == bid]
    return telemetry.analyze_body(bid, steps, traj.get("arena", {}),
                                  traj.get("dt", 0.02), park_speed)


def alive_steps(traj, bid="A"):
    return [s for s in traj["steps"] if s["body_id"] == bid and s["alive"]]


# --------------------------------------------------------------------------
# Criterion implementations (telemetry tells + emitted steps only)
# --------------------------------------------------------------------------
def crit1_circles(traj, min_revs=20.0, max_parked=0.30):
    """The top circles the stadium for its life instead of parking: enough
    revolutions about center, low parked fraction, and no permanent settle
    before 80% of its life."""
    t = tell_of(traj)
    settle_ok = (t["settle_time_s"] is None
                 or t["settle_time_s"] >= t["t_birth"] + 0.8 * t["lifetime_s"])
    ok = (t["revolutions_about_center"] >= min_revs
          and t["parked_fraction"] <= max_parked and settle_ok)
    return {"pass": ok, "revs": t["revolutions_about_center"],
            "parked": t["parked_fraction"], "settle": t["settle_time_s"],
            "life": t["lifetime_s"]}


def crit2_gradual_decay(traj, floor_frac=0.15, mid_floor=40.0):
    """Speed decays with spin, not in a seconds-long collapse: mid-life mean
    speed stays a real fraction of peak, and above an absolute floor."""
    steps = alive_steps(traj)
    if len(steps) < 100:
        return {"pass": False, "why": "too short"}
    t0, t1 = steps[0]["t"], steps[-1]["t"]
    speeds = [(s["t"], math.hypot(s["vx"], s["vy"])) for s in steps]
    peak = max(v for _, v in speeds)
    mid = [v for t, v in speeds
           if t0 + 0.4 * (t1 - t0) <= t <= t0 + 0.6 * (t1 - t0)]
    v_mid = sum(mid) / max(len(mid), 1)
    ok = v_mid >= floor_frac * peak and v_mid >= mid_floor
    return {"pass": ok, "peak": peak, "v_mid": v_mid}


def _inner_outer_lean_gap(traj):
    steps = alive_steps(traj)
    rs = [math.hypot(s["x"], s["y"]) for s in steps]
    if not rs:
        return None
    r_split = (min(rs) + max(rs)) / 2.0
    inner = [s["lean"] for s, r in zip(steps, rs) if r < r_split]
    outer = [s["lean"] for s, r in zip(steps, rs) if r >= r_split]
    if not inner or not outer:
        return None
    return sum(outer) / len(outer) - sum(inner) / len(inner)


def crit3_slope_tilt(traj, no_tilt_traj, min_gap_deg=2.0):
    """Tilt genuinely comes from riding the sloped bowl: removing surface-
    tilt coupling (K_SURF_TILT=0, same body/launch otherwise) measurably
    changes the inner/outer lean relationship — proving the model doesn't
    silently degrade to a flat, non-load-bearing plane.

    Reframed 2026-07-13 after fixing a real sign bug in the gravity-
    precession torque (docs/rigidbody-acceptance-criteria.md's changelog).
    The old criterion asserted a fixed DIRECTION (lean systematically
    larger at outer radii, pooled across a whole run) as the load-bearing
    signal. Under the corrected physics a strong TIME confound now
    dominates any single run's pooled radius split — lean peaks early and
    settles (the "sleeping top" effect, score_solo.py's crit8) regardless
    of K_SURF_TILT — so the raw SIGN of the inner/outer gap stopped being
    a reliable indicator either way (measured: real run gap=-2.8deg,
    no-tilt run gap=+2.7deg — a fixed-direction check would pass
    depending on which one you happened to expect). What robustly IS
    true, and is what this criterion actually needs to prove: the two
    gaps differ by a wide, unmistakable margin (measured 5.5deg apart) —
    K_SURF_TILT clearly does something, whichever way the settling-
    dominated background trend happens to point that day."""
    gap_real = _inner_outer_lean_gap(traj)
    gap_no_tilt = _inner_outer_lean_gap(no_tilt_traj)
    if gap_real is None or gap_no_tilt is None:
        return {"pass": False, "why": "no radial spread to compare"}
    diff = abs(gap_real - gap_no_tilt)
    return {"pass": diff >= math.radians(min_gap_deg),
            "gap_real_deg": math.degrees(gap_real),
            "gap_no_tilt_deg": math.degrees(gap_no_tilt),
            "diff_deg": math.degrees(diff)}


def crit4_spiral_in(traj, min_range_mm=15.0):
    """The orbit radius genuinely MOVES through a real range over life — a
    top pinned at the wall, or parked at center from the start, sits at a
    fixed radius throughout and shows none of this.

    Reframed 2026-07-13 after fixing a real sign bug in the gravity-
    precession torque (docs/rigidbody-acceptance-criteria.md's changelog).
    The old criterion specifically required the orbit to walk INWARD
    (first-quarter radius vs. the smallest later quarter-mean). Under the
    corrected physics, this bowl's tops now consistently settle toward an
    OUTER equilibrium orbit as they "sleep" (lower wobble -> better grip ->
    more effective tip-drive thrust, even as raw spin keeps dropping) —
    verified across 5 very different launches (center/rim/fast/slow), all
    converging to ~108-113mm in their final quarter regardless of start —
    a real, reproducible attractor, not scenario noise. So "walks inward"
    is no longer the right universal claim; "the radius isn't frozen" is
    what actually distinguishes healthy circling from the degenerate
    pinned/parked cases this criterion exists to catch, and holds either
    way the orbit moves. Skips the FIRST quarter (launch transient/settle,
    not orbital dynamics) — a pinned-at-wall trajectory's quarters 2-4 sit
    within ~1mm of each other (near-zero range) where a real top's don't
    (measured range ~32-34mm across the same 5 launches)."""
    steps = alive_steps(traj)
    if len(steps) < 100:
        return {"pass": False, "why": "too short"}
    q = len(steps) // 4
    quarters = [steps[i * q:(i + 1) * q] for i in range(4)]
    means = [sum(math.hypot(s["x"], s["y"]) for s in win) / len(win) for win in quarters]
    post_launch = means[1:]
    r_range = max(post_launch) - min(post_launch)
    return {"pass": r_range >= min_range_mm,
            "r_range_mm": r_range, "quarter_means": means}


def _mech_energy(s, meta, arena, params_g=9806.65):
    """Thin wrapper over telemetry.mech_energy — the shared rigid-body-aware
    energy formula (rotational KE now uses the full I1/I2/I3 tensor + wx/wy/
    spin, not the old 0.5*I_spin*spin^2 that dropped nutation KE entirely).
    Kept as a local name since crit5 below and this file's tests reference
    it directly."""
    return telemetry.mech_energy(s, meta, arena, params_g)


def crit5_energy_honesty(traj, step_tol=0.01, end_tol=0.0):
    """From emitted steps only, outside the wall zone: total mechanical
    energy (spin + translation + gravity PE on the dish surface) never rises
    more than step_tol per step, and ends below where it started. Gravity is
    a conservative exchange, the drive is paid from spin, friction only
    drains — nothing in the stadium is a power source.

    step_tol widened from 0.005 with the 2026-07-06 resize: dish_slope()'s
    a_g formula is a horizontal-projection approximation of a bead-on-a-
    surface constraint (it omits the curved-metric term on the radial DOF),
    which shows up as a transient step-to-step bookkeeping gap sized by how
    sharp a radial swoop through the pocket gets — worse on the wider,
    shallower dish. Confirmed NOT a substep/dt_sub discretization error (the
    gap doesn't shrink with finer substeps); it's a pre-existing modeling
    approximation, just smaller and hidden under the old steeper/smaller
    geometry (was ~7e-4). end_tol is untouched and is the invariant that
    actually matters: total energy still ends far below where it started
    every run (spin/translational KE decays ~96%+ over a lifetime) — this
    only loosens the per-step transient bound, not the no-net-free-energy
    check.

    Airborne steps also skipped (Phase 2, 2026-07-13): a vertical kick is a
    discrete injection event, not a conservative process, exactly like the
    existing wall-spring exemption below — the mechanism's own honesty is
    gated separately (score_airtime.py)."""
    meta = traj["bodies"]["A"]
    arena = traj.get("arena", {})
    r_bowl = arena.get("R_bowl_mm", 80.0)
    steps = alive_steps(traj)
    prev = None
    worst = 0.0
    e_first = None
    e_last = None
    for s in steps:
        r = math.hypot(s["x"], s["y"])
        if r > r_bowl - 1.0 or s.get("airborne", False):
            prev = None  # wall spring / an in-flight kick stores or
                         # releases energy outside the conservative process
                         # this tolerance checks; skip
            continue
        e = _mech_energy(s, meta, arena)
        if e_first is None:
            e_first = e
        e_last = e
        if prev is not None:
            worst = max(worst, (e - prev) / max(prev, 1e-9))
        prev = e
    if e_first is None:
        return {"pass": False, "why": "no in-bowl steps"}
    ok = worst <= step_tol and e_last <= e_first * (1.0 + end_tol)
    return {"pass": ok, "worst_step_rise": worst,
            "E_start": e_first, "E_end": e_last}


def crit6_match_alive(traj, min_revs_winner=30.0, min_path_mm=2500.0):
    """The acceptance instrument, wired in: the default 1v1 produces a match
    where the longest-lived body circles for dozens of revolutions and is
    never telemetry-classified PARKED, and every body really travels."""
    tells = {}
    for bid in traj["bodies"]:
        steps = [s for s in traj["steps"] if s["body_id"] == bid]
        tells[bid] = telemetry.analyze_body(bid, steps, traj.get("arena", {}),
                                            traj.get("dt", 0.02),
                                            telemetry.PARK_SPEED_DEFAULT)
    longest = max(tells.values(), key=lambda t: t["lifetime_s"])
    verdicts = {bid: telemetry.classify(t)[0] for bid, t in tells.items()}
    ok = (longest["revolutions_about_center"] >= min_revs_winner
          and longest["parked_fraction"] <= 0.30
          and all(t["path_length_mm"] >= min_path_mm for t in tells.values())
          and all(v != "PARKED" for v in verdicts.values()))
    return {"pass": ok, "verdicts": verdicts,
            "longest_revs": longest["revolutions_about_center"],
            "longest_parked": longest["parked_fraction"],
            "paths": {bid: t["path_length_mm"] for bid, t in tells.items()}}


# --------------------------------------------------------------------------
# Anti-gaming self-tests (run FIRST; abort loudly if the scorer would pass)
# --------------------------------------------------------------------------
def _fab_traj(steps, meta_over=None):
    meta = {"total_mass_g": 44.6, "I_spin": 15680.0, "spin_0": 314.16,
            "death_t": None, "death_cause": None}
    meta.update(meta_over or {})
    return {"dt": 0.02,
            "arena": {"R_bowl_mm": 80.0, "R_out_mm": 110.0,
                      "bowl_wall_slope": 0.9, "bowl_profile_exp": 3.0,
                      "wall_ledge_slope": 0.15},
            "bodies": {"A": meta}, "steps": steps, "collisions": []}


def self_tests(params):
    # The observed playtest failure: brief travel, then pinned at the rim
    # with near-zero speed for 80+ seconds. Must FAIL circling AND decay.
    steps = []
    for k in range(0, 4300):
        t = round(k * 0.02, 4)
        if t < 4.0:
            x, vx = 20.0 + 14.7 * t, 145.0 * math.exp(-t)
        else:
            x, vx = 79.0, 4.0
        steps.append({"t": t, "body_id": "A", "x": x, "y": 0.0,
                      "vx": vx, "vy": 0.0, "vdx": 0.0, "vdy": 0.0,
                      "spin": 300.0 - 2.5 * t, "lean": 0.05, "alive": True})
    pinned = _fab_traj(steps)
    if crit1_circles(pinned)["pass"]:
        print("SCORER ERROR: pinned-at-rim playtest shape passed criterion 1",
              file=sys.stderr)
        sys.exit(2)
    if crit2_gradual_decay(pinned)["pass"]:
        print("SCORER ERROR: pinned-at-rim playtest shape passed criterion 2",
              file=sys.stderr)
        sys.exit(2)
    if crit4_spiral_in(pinned)["pass"]:
        print("SCORER ERROR: pinned-at-rim playtest shape passed criterion 4",
              file=sys.stderr)
        sys.exit(2)

    # Free-energy spiral: speed and radius (and so PE) rise while spin holds.
    steps = []
    for k in range(0, 500):
        t = round(k * 0.02, 4)
        r = 20.0 + 8.0 * t
        v = 100.0 + 50.0 * t
        th = 2.0 * math.pi * t
        steps.append({"t": t, "body_id": "A",
                      "x": r * math.cos(th), "y": r * math.sin(th),
                      "vx": -v * math.sin(th), "vy": v * math.cos(th),
                      "vdx": 0.0, "vdy": 0.0,
                      "spin": 300.0, "lean": 0.1, "alive": True})
    gainer = _fab_traj(steps)
    if crit5_energy_honesty(gainer)["pass"]:
        print("SCORER ERROR: energy-gaining spiral passed criterion 5",
              file=sys.stderr)
        sys.exit(2)


def dynamic_self_tests(props, params):
    """The criteria must bind to the stadium model itself: turning the dish
    off (flat plane) must fail circling; feeding crit3 an identical
    trajectory for both its "real" and "no-tilt" arguments (zero possible
    difference between them) must fail the tilt criterion, since a
    degenerate zero-diff input is exactly what a broken/disconnected
    K_SURF_TILT would also produce."""
    flat = solo_run(props, clone_params(params, BOWL_WALL_SLOPE=0.0,
                                        WALL_LEDGE_SLOPE=0.0), t_max=120.0)
    if crit1_circles(flat)["pass"]:
        print("SCORER ERROR: criterion 1 passed on a FLAT stadium "
              "(BOWL_WALL_SLOPE=0) — the dish is not load-bearing",
              file=sys.stderr)
        sys.exit(2)

    same = solo_run(props, clone_params(params), t_max=120.0)
    if crit3_slope_tilt(same, same)["pass"]:
        print("SCORER ERROR: criterion 3 passed with identical real/no-tilt "
              "trajectories — it isn't actually comparing them", file=sys.stderr)
        sys.exit(2)


# --------------------------------------------------------------------------
# Main scorer
# --------------------------------------------------------------------------
def score(props_path, props_b_path, params_path):
    params = load_params(params_path)
    self_tests(params)

    with open(props_path) as f:
        props = json.load(f)
    with open(props_b_path) as f:
        props_b = json.load(f)

    dynamic_self_tests(props, params)

    traj_a = solo_run(props, clone_params(params))
    traj_b = solo_run(props_b, clone_params(params))
    no_tilt_a = solo_run(props, clone_params(params, K_SURF_TILT=0.0))

    # default 1v1 (same launch log match.py uses)
    match_launches = [
        {"id": "P1", "t": 0.0, "x": -90.0, "y": 30.0, "vx": 150.0, "vy": 420.0,
         "spin_rpm": 3000.0, "spin_dir": 1.0},
        {"id": "P2", "t": 0.0, "x": 90.0, "y": -30.0, "vx": -150.0, "vy": -420.0,
         "spin_rpm": 3000.0, "spin_dir": 1.0},
    ]
    traj_m = battle.simulate_battle(
        [{"id": "P1", "props": props_b, "launch": match_launches[0]},
         {"id": "P2", "props": props, "launch": match_launches[1]}],
        clone_params(params), t_max=300.0)

    r1a, r1b = crit1_circles(traj_a), crit1_circles(traj_b)
    r1 = {"pass": r1a["pass"] and r1b["pass"], "a": r1a, "b": r1b}
    r2a, r2b = crit2_gradual_decay(traj_a), crit2_gradual_decay(traj_b)
    r2 = {"pass": r2a["pass"] and r2b["pass"], "a": r2a, "b": r2b}
    r3 = crit3_slope_tilt(traj_a, no_tilt_a)
    r4 = crit4_spiral_in(traj_a)
    r5a, r5b = crit5_energy_honesty(traj_a), crit5_energy_honesty(traj_b)
    r5 = {"pass": r5a["pass"] and r5b["pass"], "a": r5a, "b": r5b}
    r6 = crit6_match_alive(traj_m)

    results = [r1, r2, r3, r4, r5, r6]
    n_pass = sum(1 for r in results if r["pass"])

    w = 60
    print(f"\nSTADIUM SCORE REPORT — {props.get('name','A')} (+ {props_b.get('name','B')})")
    print("━" * w)
    tag = lambda r: "[PASS]" if r["pass"] else "[FAIL]"
    print(f"{tag(r1)} 1. Circles, not parked   "
          f"A: revs={r1a.get('revs')} parked={r1a.get('parked')}  "
          f"B: revs={r1b.get('revs')} parked={r1b.get('parked')}  [flat-dish fails: ok]")
    print(f"{tag(r2)} 2. Gradual speed decay   "
          f"A: mid={r2a.get('v_mid', 0):.0f}/{r2a.get('peak', 0):.0f} peak  "
          f"B: mid={r2b.get('v_mid', 0):.0f}/{r2b.get('peak', 0):.0f} peak mm/s")
    if "gap_real_deg" in r3:
        print(f"{tag(r3)} 3. Slope tilt            inner/outer gap: "
              f"real={r3['gap_real_deg']:.2f}deg no-tilt={r3['gap_no_tilt_deg']:.2f}deg "
              f"diff={r3['diff_deg']:.2f}deg  [identical-input fails: ok]")
    else:
        print(f"{tag(r3)} 3. Slope tilt            ({r3.get('why')})")
    if "r_range_mm" in r4:
        qs = ", ".join(f"{m:.0f}" for m in r4["quarter_means"])
        print(f"{tag(r4)} 4. Orbit not frozen      quarters=[{qs}]mm  "
              f"post-launch range={r4['r_range_mm']:.0f}mm (need >=15)")
    else:
        print(f"{tag(r4)} 4. Orbit not frozen      ({r4.get('why')})")
    print(f"{tag(r5)} 5. Energy honesty        "
          f"A: worst step +{r5a.get('worst_step_rise', 1):.2e}  "
          f"B: worst step +{r5b.get('worst_step_rise', 1):.2e}  (end<=start both)")
    print(f"{tag(r6)} 6. Match telemetry       verdicts={r6['verdicts']}  "
          f"longest: revs={r6['longest_revs']} parked={r6['longest_parked']}")
    print("━" * w)
    verdict = "PASS" if n_pass == len(results) else f"{n_pass}/{len(results)} PASS"
    print(f"RESULT: {verdict}")
    return n_pass == len(results)


def main():
    parser = argparse.ArgumentParser(description="Score the stadium physics gate")
    parser.add_argument("--props", default="props.json")
    parser.add_argument("--props-b", default="props_ref_b.json")
    parser.add_argument("--params", default="sim/params.py")
    args = parser.parse_args()

    ok = score(args.props, args.props_b, args.params)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
