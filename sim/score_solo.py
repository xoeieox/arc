"""sim/score_solo.py — solo sim mode gate: score arc_pipeline.py's "solo" mode
+ match.py's decide_solo_result against docs/solo-mode-acceptance-criteria.md.
Mirrors score_wall.py's format: [PASS]/[FAIL] lines, exit 0 iff all 10 pass.

The failure this exists to prevent: a one-body "watch it play out" mode with
no opponent has no natural "win/lose" decider — bolting one on carelessly
(e.g. reusing the two-body decide_result, or re-deriving death causes instead
of trusting the engine) risks reporting the wrong terminal state, or silently
diverging from the physics real matches/previews run.

Criteria 1-5 are pipeline plumbing (unaffected by the physics engine).
Criteria 6-10 (added 2026-07-11, Phase 1a of the rigid-body port) re-express
the old Unit-1 heuristic-model behavior contracts (sim/score.py's 5 criteria)
against battle.py's real Euler-equations engine — NOT a straight port, since
two of the old assumptions don't survive real physics (see crit9's docstring
for I_spin/orbit, and crit8's for why topple is now growth-based rather than
an absolute degree threshold). Deliberately excludes a COM-height-topple
criterion: per direct owner clarification, "taller COM topples sooner" is a
BATTLE-perturbation property (destabilization from a collision/wall knock),
not a solo-mode one — a solo top with no perturbation genuinely should spin
longer/more stably the taller/heavier its COM, the opposite direction. That
property belongs in Phase 1b's collision-port gate, once there's an actual
perturbation to test recovery from.

Usage:
    python sim/score_solo.py [--props props.json] [--props-b props_ref_b.json]
        [--params sim/params.py]
"""
import sys
import os
import json
import math
import argparse
import importlib.util

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(SIM_DIR)
sys.path.insert(0, SIM_DIR)


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


battle = _load("battle", os.path.join(SIM_DIR, "battle.py"))
match_mod = _load("match", os.path.join(SIM_DIR, "match.py"))
pipeline = _load("arc_pipeline", os.path.join(SIM_DIR, "arc_pipeline.py"))
telemetry = _load("telemetry", os.path.join(SIM_DIR, "telemetry.py"))

# Standard launch used by all physics criteria (6-10): moderate power, a
# real aim angle (not straight-line) so orbit/drift is exercised, 8000 rpm
# (the competitive-play default — see Main.gd's spin slider default).
STANDARD_AIM_DEG = 20.0
STANDARD_POWER_MM_S = 100.0
STANDARD_SPIN_RPM = 8000.0


# --------------------------------------------------------------------------
# Anti-gaming self-test: decide_solo_result must fail loudly on a trajectory
# that doesn't name the requested player, not silently report a result.
# --------------------------------------------------------------------------
def self_test():
    fab = {"bodies": {"OTHER": {"death_t": None, "death_cause": None}}}
    try:
        match_mod.decide_solo_result(fab, "A")
    except ValueError:
        return
    print("SCORER ERROR: decide_solo_result did not raise on an unnamed player",
          file=sys.stderr)
    sys.exit(2)


# --------------------------------------------------------------------------
# Criterion implementations
# --------------------------------------------------------------------------
def crit1_round_trip(props_path):
    """A one-launch solo request round-trips through the pipeline; zero or
    two launches are rejected loudly."""
    import tempfile
    request = {
        "mode": "solo",
        "tops": {"P1": props_path},
        "launches": [{"player": "P1", "t": 0.0, "x": 0.0, "y": 0.0,
                      "aim_deg": 20.0, "power_mm_s": 150.0,
                      "spin_rpm": 6000.0, "spin_dir": 1.0}],
        "t_max": 20.0,
    }
    with tempfile.TemporaryDirectory() as tmp:
        info = pipeline.run(request, tmp)
        with open(os.path.join(tmp, "solo.json")) as f:
            doc = json.load(f)
        shape_ok = all(k in doc for k in ("result", "telemetry", "trajectory"))

        zero_rejected = False
        try:
            pipeline.run({**request, "launches": []}, tmp)
        except ValueError:
            zero_rejected = True

        two_rejected = False
        try:
            pipeline.run({**request, "launches": request["launches"] * 2}, tmp)
        except ValueError:
            two_rejected = True

    return {"pass": shape_ok and zero_rejected and two_rejected,
            "shape_ok": shape_ok, "zero_rejected": zero_rejected,
            "two_rejected": two_rejected, "artifacts": info.get("artifacts")}


def crit2_terminal_states():
    """All four outcomes map correctly, cross-checked against the engine's
    own death fields on the same fabricated trajectory."""
    cases = [
        ("ring_out", {"death_t": 1.5, "death_cause": "ring_out"}),
        ("sleep_out", {"death_t": 40.0, "death_cause": "sleep_out"}),
        ("topple", {"death_t": 200.0, "death_cause": "topple"}),
        ("unresolved", {"death_t": None, "death_cause": None}),
    ]
    ok = True
    detail = {}
    for label, body in cases:
        traj = {"bodies": {"A": body}}
        r = match_mod.decide_solo_result(traj, "A")
        if label == "unresolved":
            good = r["result"] == "unresolved" and r["cause"] is None and r["t_end"] is None
        else:
            good = (r["result"] == "ended" and r["cause"] == body["death_cause"]
                    and r["t_end"] == body["death_t"])
        detail[label] = good
        ok = ok and good
    return {"pass": ok, "detail": detail}


def crit3_physics_parity(props_path, params_path):
    """A solo run's trajectory is byte-identical to calling
    battle.simulate_battle directly with the same one-element body_specs —
    solo mode adds no hidden physics of its own."""
    import tempfile
    with open(props_path) as f:
        props = json.load(f)
    launch = {"player": "A", "t": 0.0, "x": 0.0, "y": 0.0, "vx": 100.0, "vy": 40.0,
              "spin_rpm": 5000.0, "spin_dir": 1.0}
    request = {
        "mode": "solo",
        "tops": {"A": props_path},
        "launches": [launch],
        "t_max": 15.0,
    }
    with tempfile.TemporaryDirectory() as tmp:
        pipeline.run(request, tmp)
        with open(os.path.join(tmp, "solo.json")) as f:
            via_pipeline = json.load(f)["trajectory"]

    params = match_mod.load_params(params_path)
    direct = battle.simulate_battle(
        [{"id": "A", "props": props, "launch": launch}], params, t_max=15.0)

    same_steps = via_pipeline["steps"] == direct["steps"]
    same_arena = via_pipeline["arena"] == direct["arena"]
    return {"pass": same_steps and same_arena, "same_steps": same_steps,
            "same_arena": same_arena}


def crit4_no_regression(props_path, props_b_path):
    """match/preview modes still produce their expected artifact shape after
    the pipeline changes."""
    import tempfile
    preview_req = {
        "mode": "preview",
        "tops": {"P1": props_path},
        "launches": [{"player": "P1", "t": 0.0, "x": 0.0, "y": 0.0,
                      "vx": 100.0, "vy": 0.0, "spin_rpm": 3000.0, "spin_dir": 1.0}],
        "t_max": 10.0,
    }
    match_req = {
        "mode": "match",
        "tops": {"P1": props_path, "P2": props_b_path},
        "launches": [
            {"player": "P1", "t": 0.0, "x": -40, "y": 0, "vx": 100, "vy": 0,
             "spin_rpm": 3000, "spin_dir": 1.0},
            {"player": "P2", "t": 0.0, "x": 40, "y": 0, "vx": -100, "vy": 0,
             "spin_rpm": 3000, "spin_dir": 1.0},
        ],
        "t_max": 5.0,
    }
    with tempfile.TemporaryDirectory() as tmp:
        p_info = pipeline.run(preview_req, tmp)
        preview_ok = os.path.exists(os.path.join(tmp, "preview_P1.json"))
        m_info = pipeline.run(match_req, tmp)
        match_ok = os.path.exists(os.path.join(tmp, "match.json")) and "result" in m_info
    return {"pass": preview_ok and match_ok, "preview_ok": preview_ok, "match_ok": match_ok}


def crit5_telemetry_integration(props_path):
    """The inline telemetry summary has no exceptions and reports fractions
    inside [0, 1]."""
    import tempfile
    request = {
        "mode": "solo",
        "tops": {"P1": props_path},
        "launches": [{"player": "P1", "t": 0.0, "x": 0.0, "y": 0.0,
                      "aim_deg": -10.0, "power_mm_s": 180.0,
                      "spin_rpm": 8000.0, "spin_dir": 1.0}],
        "t_max": 60.0,
    }
    with tempfile.TemporaryDirectory() as tmp:
        pipeline.run(request, tmp)
        with open(os.path.join(tmp, "solo.json")) as f:
            tell = json.load(f)["telemetry"]
    fracs_ok = (0.0 <= tell["parked_fraction"] <= 1.0
                and 0.0 <= tell["wall_zone_time_fraction"] <= 1.0)
    return {"pass": fracs_ok, "parked_fraction": tell["parked_fraction"],
            "wall_zone_time_fraction": tell["wall_zone_time_fraction"]}


# --------------------------------------------------------------------------
# Physics criteria (6-10) shared helpers
# --------------------------------------------------------------------------
def _run_solo(props, params, i_spin_scale=1.0, t_max=300.0, tip_over=None):
    p = dict(props)
    if i_spin_scale != 1.0:
        p["I_spin"] = p["I_spin"] * i_spin_scale
    if tip_over:
        p.update(tip_over)
    aim = math.radians(STANDARD_AIM_DEG)
    launch = {"x": 0.0, "y": 0.0,
              "vx": STANDARD_POWER_MM_S * math.cos(aim),
              "vy": STANDARD_POWER_MM_S * math.sin(aim),
              "spin_rpm": STANDARD_SPIN_RPM, "spin_dir": 1.0}
    return battle.simulate_battle([{"id": "A", "props": p, "launch": launch}],
                                  params, t_max=t_max)


def _alive_steps(traj):
    return [s for s in traj["steps"] if s["body_id"] == "A" and s["alive"]]


def _t_half(steps):
    """First t at which |spin| has dropped to half its launch value."""
    if not steps:
        return None
    half = abs(steps[0]["spin"]) / 2.0
    for s in steps:
        if abs(s["spin"]) <= half:
            return s["t"]
    return None


def crit6_orbits_drift(props_path, params_path):
    """The top moves; it doesn't sit still. Mirrors the old heuristic
    model's orbit check (sim/score.py's _crit1_orbits) unchanged — mean
    radius and radial spread are geometry facts about "did it travel",
    independent of which engine computed the trajectory."""
    with open(props_path) as f:
        props = json.load(f)
    params = match_mod.load_params(params_path)
    steps = _alive_steps(_run_solo(props, params))
    rs = [math.hypot(s["x"], s["y"]) for s in steps]
    mean_r = sum(rs) / len(rs)
    std_r = (sum((r - mean_r) ** 2 for r in rs) / len(rs)) ** 0.5
    passed = mean_r > 8.0 and std_r > 3.0
    return {"pass": passed, "mean_r": mean_r, "std_r": std_r}


def crit7_spin_decay_bounded(props_path, params_path):
    """Spin decays measurably — neither an instant crash to zero nor frozen
    forever — and the decay completes well before death, not right at the
    boundary. The old heuristic's absolute 10-90s half-life band (sim/
    score.py's _crit2_spin_decay) does NOT carry over: real aerodynamic
    drag torque calibrated so both Tier-0 references die inside T_MAX=300s
    (K_DRAG_RESID=6e-4, params.py) lands t_half around 2-3s — the SAME drag
    coefficient governs decay rate and total lifetime together
    (t_critical ~= 46*t_half is a real constraint for this design, not an
    independent tunable), so a fast half-life alongside a slow death is the
    honest physical result, not a bug. Bound: t_half must be real (>0.1s,
    ruling out a one-step numerical collapse) and complete well within the
    lifetime (<=50% of death_t) rather than lingering to the very end."""
    with open(props_path) as f:
        props = json.load(f)
    params = match_mod.load_params(params_path)
    traj = _run_solo(props, params)
    steps = _alive_steps(traj)
    t_half = _t_half(steps)
    body = traj["bodies"]["A"]
    death_t = body.get("death_t") or params.T_MAX
    passed = t_half is not None and 0.1 <= t_half <= 0.5 * death_t
    return {"pass": passed, "t_half": t_half, "death_t": body.get("death_t")}


def crit8_destabilizes(props_path, params_path):
    """The top eventually dies within T_MAX — it doesn't spin forever — and
    exhibits real, non-frozen dynamics on the way there: lean rises during
    an initial settling transient then genuinely SETTLES (decays from its
    early peak) as spin bleeds off, rather than sitting at a constant
    wobble amplitude the whole time.

    Reframed 2026-07-13 after fixing a real sign bug in the gravity-
    precession torque (see docs/rigidbody-acceptance-criteria.md's
    changelog — found via playtest feedback that orbital/precession
    direction looked wrong, traced to _rotational_torque computing the
    negative of the physically correct torque). The OLD criterion here
    asserted the opposite — that lean GROWS toward death — which was true
    under the buggy (backwards-precessing) physics but is no longer true
    at all under the fix: both Tier-0 references now consistently show
    lean peaking early (~6-8deg by ~10% of life) then monotonically
    settling to a small value (~1.5-2.7deg) by death, always via sleep_out.
    This settle-then-sleep pattern is the textbook "sleeping top" effect —
    a real spinning top becomes MORE gyroscopically stable as nutation
    damps out, before finally toppling once spin can no longer sustain it
    — genuinely better physics than the old (inverted) behavior, not a
    regression. The invariant worth gating is now "does it settle" (peak
    lean occurs early and materially exceeds the late-life value), not
    "does it grow".

    Re-anchored 2026-07-19 (Phase B, unified tip-contact model): settling
    is a TIP-ARCHETYPE behavior, not universal — a point/needle tip
    genuinely sleeps (tiny contact lever, nutation damps, lean decays),
    while a flat tip now rides its facet rim at a sustained working lean
    (~0.35 rad) until it grinds down or topples — the real flat-tip
    behavior the unified model finally produces. So the settle check runs
    on the reference BODY with a point-tip override (the archetype whose
    physics this criterion describes), and the unmodified reference keeps
    the dies-within-T_MAX check."""
    with open(props_path) as f:
        props = json.load(f)
    params = match_mod.load_params(params_path)
    traj_ref = _run_solo(props, params)
    death_ref = traj_ref["bodies"]["A"].get("death_t")

    point = {"bit_tip": "point", "mu_tip": 0.11,
             "tip_r_flat_mm": 0.4, "tip_r_curv_mm": 1.0}
    traj = _run_solo(props, params, tip_over=point)
    body = traj["bodies"]["A"]
    death_t = body.get("death_t")
    steps = _alive_steps(traj)
    if not steps:
        return {"pass": False, "death_t": death_t}
    half = max(len(steps) // 2, 1)
    q = max(len(steps) // 4, 1)
    peak_lean = max(s["lean"] for s in steps[:half])
    lean_last = sum(s["lean"] for s in steps[-q:]) / q
    # "Sleeps" = late-life lean is genuinely SMALL: either halved from the
    # early peak, or under 3 deg absolute (a point tip may never lean past
    # ~4 deg at all, making the ratio test noise-dominated — holding under
    # 3 deg for the last quarter of life IS the sleeping state; the old
    # inverted-physics failure mode this criterion guards against grew
    # lean monotonically toward the 37 deg topple threshold).
    settled = (lean_last < peak_lean * 0.5
               or lean_last < math.radians(3.0))
    passed = (death_t is not None and death_t < params.T_MAX
              and death_ref is not None and death_ref < params.T_MAX
              and settled)
    return {"pass": passed, "death_t": death_t, "death_ref": death_ref,
            "peak_lean_deg": math.degrees(peak_lean),
            "lean_last_deg": math.degrees(lean_last)}


def crit9_ispin_decay_response(props_path, params_path):
    """Higher I_spin makes the top more gyroscopically stable — reframed
    from the old heuristic's "tighter orbit" claim (sim/score.py's
    _crit4_ispin_response), which does NOT hold under real physics: orbit
    radius here is dominated by the bit-tip Coulomb drive (its own scored
    unit, docs/drive-acceptance-criteria.md) converting spin into
    translational travel, not by gyroscopic precession the way the old
    heuristic's `orbit_omega ~ lean/(I*spin)` formula assumed — measured, a
    3x I_spin body's mean orbit radius barely moves (ratio 0.983, nowhere
    near a "tighter" 0.90 threshold). What real physics DOES guarantee
    directly, as a first-order relationship rather than an emergent one:
    k_drag_scale = mass/I_spin multiplies the aero drag torque in
    _rotational_torque, so 3x I_spin is measured as ~3x slower spin decay
    (t_half 1.96s -> 5.92s). Threshold (2x) sits comfortably below the
    measured ~3x for headroom without asserting exact proportionality."""
    with open(props_path) as f:
        props = json.load(f)
    params = match_mod.load_params(params_path)
    t_half_base = _t_half(_alive_steps(_run_solo(props, params)))
    t_half_high = _t_half(_alive_steps(_run_solo(props, params, i_spin_scale=3.0)))
    if t_half_base is None or t_half_high is None:
        return {"pass": False, "t_half_base": t_half_base, "t_half_high": t_half_high}
    passed = t_half_high >= t_half_base * 2.0
    return {"pass": passed, "t_half_base": t_half_base, "t_half_high": t_half_high,
            "ratio": t_half_high / t_half_base}


def crit10_energy_honesty(props_path, params_path):
    """Total mechanical energy never manufactures itself outside the wall
    zone (a conservative spring, excluded same as score_stadium.py's
    crit5): rotational (now the real I1/I2/I3 tensor + wx/wy/spin, via the
    shared telemetry.mech_energy helper both this gate and
    score_stadium.py's crit5 use — one source of truth for what "energy"
    means post rigid-body-port) + translational + gravitational PE on the
    dish. Bounded per-step rise (same step_tol as score_stadium.py's crit5
    — a dish_slope() modeling approximation, not a bug) and net loss over
    the run (end <= start).

    Airborne steps also skipped (Phase 2, 2026-07-13, same reasoning as
    score_stadium.py's crit5): a solo run can still take a wall-strike
    vertical kick (K_VKICK_WALL), a discrete injection event outside this
    conservative-process check."""
    with open(props_path) as f:
        props = json.load(f)
    params = match_mod.load_params(params_path)
    traj = _run_solo(props, params)
    body = traj["bodies"]["A"]
    arena = traj.get("arena", {})
    r_bowl = arena.get("R_bowl_mm", 80.0)
    steps = _alive_steps(traj)
    prev = None
    worst = 0.0
    e_first = e_last = None
    for s in steps:
        r = math.hypot(s["x"], s["y"])
        if r > r_bowl - 1.0 or s.get("airborne", False):
            prev = None
            continue
        e = telemetry.mech_energy(s, body, arena)
        if e_first is None:
            e_first = e
        e_last = e
        if prev is not None:
            worst = max(worst, (e - prev) / max(prev, 1e-9))
        prev = e
    if e_first is None:
        return {"pass": False, "why": "no in-bowl steps"}
    passed = worst <= 0.01 and e_last <= e_first
    return {"pass": passed, "worst_step_rise": worst, "E_start": e_first, "E_end": e_last}


# --------------------------------------------------------------------------
# Main scorer
# --------------------------------------------------------------------------
def score(props_path, props_b_path, params_path):
    self_test()

    r1 = crit1_round_trip(props_path)
    r2 = crit2_terminal_states()
    r3 = crit3_physics_parity(props_path, params_path)
    r4 = crit4_no_regression(props_path, props_b_path)
    r5 = crit5_telemetry_integration(props_path)
    r6 = crit6_orbits_drift(props_path, params_path)
    r7 = crit7_spin_decay_bounded(props_path, params_path)
    r8 = crit8_destabilizes(props_path, params_path)
    r9 = crit9_ispin_decay_response(props_path, params_path)
    r10 = crit10_energy_honesty(props_path, params_path)

    results = [r1, r2, r3, r4, r5, r6, r7, r8, r9, r10]
    n_pass = sum(1 for r in results if r["pass"])
    n_total = len(results)

    w = 56
    print("\nSOLO MODE SCORE REPORT")
    print("━" * w)
    tag = lambda r: "[PASS]" if r["pass"] else "[FAIL]"
    print(f"{tag(r1)} 1. Pipeline round-trip   shape_ok={r1['shape_ok']} "
          f"zero_rejected={r1['zero_rejected']} two_rejected={r1['two_rejected']}")
    print(f"{tag(r2)} 2. Terminal states       {r2['detail']}")
    print(f"{tag(r3)} 3. Physics parity        same_steps={r3['same_steps']} "
          f"same_arena={r3['same_arena']}")
    print(f"{tag(r4)} 4. No regression         preview_ok={r4['preview_ok']} match_ok={r4['match_ok']}")
    print(f"{tag(r5)} 5. Telemetry integration parked={r5['parked_fraction']} "
          f"wall_zone={r5['wall_zone_time_fraction']}")
    print(f"{tag(r6)} 6. Orbits/drift          mean_r={r6['mean_r']:.1f}mm std_r={r6['std_r']:.1f}mm")
    t_half_str = f"{r7['t_half']:.2f}s" if r7['t_half'] is not None else "never"
    print(f"{tag(r7)} 7. Spin decay bounded    t_half={t_half_str} death_t={r7['death_t']}")
    print(f"{tag(r8)} 8. Settles (sleeping-top) peak {r8['peak_lean_deg']:.1f}->{r8['lean_last_deg']:.1f}deg "
          f"death_t={r8['death_t']}")
    r9_str = (f"t_half {r9['t_half_base']:.2f}->{r9['t_half_high']:.2f}s ratio={r9['ratio']:.2f}"
              if r9.get('ratio') is not None else "t_half missing")
    print(f"{tag(r9)} 9. I_spin decay response {r9_str}")
    print(f"{tag(r10)} 10. Energy honesty        worst step +{r10.get('worst_step_rise', 1):.2e} "
          f"(end<=start)")
    print("━" * w)
    verdict = "PASS" if n_pass == n_total else f"{n_pass}/{n_total} PASS"
    print(f"RESULT: {verdict}")
    return n_pass == n_total


def main():
    parser = argparse.ArgumentParser(description="Score the solo sim mode gate")
    parser.add_argument("--props", default="props.json")
    parser.add_argument("--props-b", default="props_ref_b.json")
    parser.add_argument("--params", default="sim/params.py")
    args = parser.parse_args()

    ok = score(args.props, args.props_b, args.params)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
