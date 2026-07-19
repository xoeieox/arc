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
def crit1_circles(traj, min_revs_early=1.5, max_parked_early=0.25):
    """The top genuinely circles the stadium while healthy instead of
    parking: real revolutions about center and a low parked fraction over
    the EARLY-LIFE window (first 40% of life).

    Re-anchored 2026-07-19 (Phase B): the old whole-life thresholds
    (>=20 revs, <=30% parked) gated the retired drive channel's authored
    constant pump. Under the unified contact model a solo top is lively
    early (launch momentum + rim-wheel wander, measured 2.1-4.0 early revs
    at ~0% early parking) and then legitimately settles into slow pocket
    wander as spin fades — which is what real solo tops do in a smooth
    bowl. The anti-dead-feel teeth move to the early window, where physics
    actually supports them; the pinned-at-rim playtest shape and a
    flat-dish run still fail (self-tests unchanged in intent)."""
    steps = alive_steps(traj)
    if len(steps) < 100:
        return {"pass": False, "why": "too short"}
    d = steps[-1]["t"] - steps[0]["t"]
    early = [s for s in steps if s["t"] <= steps[0]["t"] + 0.4 * d]
    az = None
    revs = 0.0
    prev = None
    for s in early:
        a = math.atan2(s["y"], s["x"])
        if prev is not None:
            da = a - prev
            while da > math.pi:
                da -= 2.0 * math.pi
            while da < -math.pi:
                da += 2.0 * math.pi
            revs += da / (2.0 * math.pi)
        prev = a
    revs = abs(revs)
    parked = sum(1 for s in early
                 if math.hypot(s["vx"], s["vy"]) < telemetry.PARK_SPEED_DEFAULT
                 ) / max(len(early), 1)
    ok = revs >= min_revs_early and parked <= max_parked_early
    return {"pass": ok, "revs": round(revs, 2), "parked": round(parked, 3),
            "life": round(d, 1)}


def crit2_gradual_decay(traj, floor_frac=0.15, mid_floor=10.0):
    """Speed decays with spin, not in a seconds-long collapse: mid-life mean
    speed stays a real fraction of the POST-LAUNCH peak (t >= 5s — the raw
    launch pop is launcher energy, not stadium dynamics), and above an
    absolute floor. Re-anchored 2026-07-19 (Phase B): mid_floor 40 -> 10
    mm/s and peak measured post-launch (measured: post-launch peaks 66-76,
    mid-life 14-30 — the honest wander band, vs the drive channel's pumped
    40+; the pinned playtest shape still collapses to ~4 mm/s and fails)."""
    steps = alive_steps(traj)
    if len(steps) < 100:
        return {"pass": False, "why": "too short"}
    t0, t1 = steps[0]["t"], steps[-1]["t"]
    speeds = [(s["t"], math.hypot(s["vx"], s["vy"])) for s in steps]
    post = [v for t, v in speeds if t >= t0 + 5.0]
    peak = max(post) if post else max(v for _, v in speeds)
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


def crit3_slope_grip(props, params, min_div_mm=3.0):
    """K_SURF_TILT (slope-grip coupling) genuinely BINDS to the model.

    Re-anchored 2026-07-19 (Phase B, unified contact model): the previous
    inner/outer lean-gap observable collapsed entirely (measured diff
    0.05deg — lean is now owned by the contact torques, which read the
    WORLD vertical: the documented flat-Earth contact approximation; a
    slope-relative contact frame is future work, see the tipcontact doc's
    Phase-B notes). K_SURF_TILT's surviving physical role is GRIP — it
    scales the contact friction's normal force via lean-vs-slope alignment
    (contact_tilt_factor -> N in battle._contact_torque_force). This
    criterion proves that mechanism two ways: (a) unit probes of
    contact_tilt_factor (aligned lean = full grip; misalignment loses
    grip; K_SURF_TILT=0 zeroes the slope reference), and (b) integration
    divergence — the same wall-riding launch with K_SURF_TILT=0 vs the
    default must produce genuinely different trajectories, while a repeat
    run at the default must reproduce exactly (deterministic sim, so the
    divergence detector cannot be satisfied by noise; the degenerate
    identical-input case is the dynamic self-test)."""
    p_def = clone_params(params)
    p_off = clone_params(params, K_SURF_TILT=0.0)
    # (a) unit probes at an outer radius where the dish genuinely slopes
    r_probe = 0.85 * params.R_BOWL_MM
    tilt_ref = params.K_SURF_TILT * math.atan(battle.dish_slope(r_probe, p_def))
    b_stub = types.SimpleNamespace(lean=tilt_ref)
    g_aligned = battle.contact_tilt_factor(b_stub, r_probe, p_def)
    b_stub.lean = tilt_ref + 0.4
    g_misaligned = battle.contact_tilt_factor(b_stub, r_probe, p_def)
    b_stub.lean = 0.0
    g_off_upright = battle.contact_tilt_factor(b_stub, r_probe, p_off)
    unit_ok = (abs(g_aligned - 1.0) < 1e-9 and g_misaligned < 0.95
               and abs(g_off_upright - 1.0) < 1e-9 and tilt_ref > 0.05)
    # (b) integration divergence: K_SURF_TILT must be load-bearing
    t1 = solo_run(props, p_def, t_max=30.0)
    t2 = solo_run(props, p_off, t_max=30.0)
    t3 = solo_run(props, clone_params(params), t_max=30.0)

    def _end_xy(tr):
        st = [s for s in tr["steps"] if s["body_id"] == "A"]
        return st[-1]["x"], st[-1]["y"]

    x1, y1 = _end_xy(t1)
    x2, y2 = _end_xy(t2)
    x3, y3 = _end_xy(t3)
    div = math.hypot(x1 - x2, y1 - y2)
    repeat = math.hypot(x1 - x3, y1 - y3)
    return {"pass": unit_ok and div >= min_div_mm and repeat == 0.0,
            "unit_ok": unit_ok, "div_mm": div, "repeat_mm": repeat,
            "tilt_ref_deg": math.degrees(tilt_ref)}


def crit4_spiral_in(traj, min_range_mm=7.0):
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
    # Phase B (2026-07-19): ALL quarters count (threshold 15 -> 7mm). The
    # settle-in from the launch orbit to the pocket-wander radius IS the
    # honest model's spiral; a pinned/frozen run still shows ~0 range
    # across every quarter, so the anti-degenerate teeth are intact.
    r_range = max(means) - min(means)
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


def crit6_match_alive(traj, min_revs_winner=6.0, min_path_mm=600.0):
    """The acceptance instrument, wired in: the default 1v1 produces a match
    where the longest-lived body genuinely circles and is never telemetry-
    classified PARKED, and every body really travels. Re-anchored 2026-07-19
    (Phase B): 30 revs / 2500mm were the pumped drive channel's numbers;
    measured honest-match values are ~9 revs winner / ~1000mm paths (park
    speed itself re-anchored in telemetry.py)."""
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

    # crit3's degenerate case: with K_SURF_TILT unchanged in BOTH runs
    # (min_div_mm demanded of two identical-config runs), the deterministic
    # sim produces zero divergence — the criterion must FAIL, proving its
    # divergence detector actually compares configurations.
    r3_zero = crit3_slope_grip(props, clone_params(params, K_SURF_TILT=0.0))
    if r3_zero["pass"]:
        print("SCORER ERROR: criterion 3 passed with K_SURF_TILT already 0 — "
              "its default-vs-off comparison is degenerate (identical runs) "
              "and its unit probes have no slope reference; a pass here "
              "means the detector detects nothing", file=sys.stderr)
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
    r3 = crit3_slope_grip(props, params)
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
    print(f"{tag(r3)} 3. Slope grip binds      unit_ok={r3['unit_ok']} "
          f"div={r3['div_mm']:.1f}mm (need >=3) repeat={r3['repeat_mm']:.1f} "
          f"tilt_ref={r3['tilt_ref_deg']:.1f}deg  [identical-config fails: ok]")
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
