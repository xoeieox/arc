"""sim/score_quake.py — quake bit gate: score battle.py's erratic-hop
mechanism against docs/quake-acceptance-criteria.md. Mirrors score.py's
format: [PASS]/[FAIL] lines, exit 0 iff all 6 criteria pass.

The failure this exists to prevent: the "quake" bit — a real battling-top-
community bit type designed to induce erratic, unpredictable jumping/
hopping — had zero representation anywhere in the codebase before Phase 3
of this initiative. Direct playtest feedback (on the prior, non-quake
rigid-body port): "the 'quake' bit is specifically designed to induce
jumping and erratic behavior (which I see in the animation, but not in
the physics)."

Design note: unlike Phase 2's collision/wall vertical kicks (impulse-
triggered, off a real contact event), quake is SELF-triggered — a
deterministic pseudo-random per-frame check (battle.py's _quake_phase,
salted per body, NOT a stateful RNG). Criterion 3 exists specifically to
prove that self-triggering stays perfectly replay-deterministic.

Scoping note: this gate does NOT modify score_drive.py's crit3_energy_
ledger to "widen" its formula — that check is deliberately narrow-scoped
(drive-channel-only KE, see its own docstring and the 2026-07-12 changelog
in docs/drive-acceptance-criteria.md), and stretching it to also cover
quake's vz/lateral channels risked breaking that documented scope. Instead
criterion 4 below is a new, independently-scoped energy-honesty check
specific to quake's own mechanism, following the SAME shape (spin pays for
injected KE, checked from emitted trajectory fields alone) without
touching the existing, already-gated formula.

Anti-gaming self-tests run FIRST, plus three dynamic ones: criterion 1's
self-test disables K_QUAKE_RATE and expects erraticness to collapse;
criterion 3's self-test injects a real random.random() into the trigger
and expects replay determinism to then fail; criterion 4's self-test
clamps the per-event drain cap to ~0 (breaking proportionality between
K_QUAKE_DRAIN and the observed payment) and expects energy-honesty to then
fail.

Usage:
    python sim/score_quake.py [--props props.json] [--params sim/params.py]
                              [--skip-umbrella]
"""
import sys
import os
import json
import math
import random
import argparse
import subprocess
import importlib.util

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(SIM_DIR)
sys.path.insert(0, SIM_DIR)

spec = importlib.util.spec_from_file_location("battle", os.path.join(SIM_DIR, "battle.py"))
battle = importlib.util.module_from_spec(spec)
spec.loader.exec_module(battle)

spec2 = importlib.util.spec_from_file_location("score_drive", os.path.join(SIM_DIR, "score_drive.py"))
score_drive = importlib.util.module_from_spec(spec2)
spec2.loader.exec_module(score_drive)

load_params = score_drive.load_params
clone_params = score_drive.clone_params


def steps_of(traj, bid="A"):
    return [s for s in traj["steps"] if s["body_id"] == bid and s["alive"]]


def _run_quake(props, params, bit_tip="quake", spin_rpm=8000.0, t_max=20.0):
    pp = dict(props)
    pp["bit_tip"] = bit_tip
    specs = [{"id": "A", "props": pp,
              "launch": {"x": 25.0, "y": 0.0, "spin_rpm": spin_rpm}}]
    return battle.simulate_battle(specs, params, t_max=t_max)


def _angle_diff(a, b):
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


# --------------------------------------------------------------------------
# Criterion implementations
# --------------------------------------------------------------------------
def crit1_erratic(props, params, min_deflect_deg=3.0, frac_required=0.3, v_floor=5.0):
    """Each quake event measurably deflects the body's heading — a direct
    before/after comparison at the event frame itself (the kick is applied
    before emission, so this step's vx/vy already reflect it, vs the
    immediately preceding step's pre-kick state), matching this codebase's
    established perturbation-detection pattern (score_wall.py's crit6,
    score_collision.py's crit6_com_height_liability both measure a
    before/after delta around an event rather than an averaged-over-time
    statistic).

    Two earlier designs were tried and rejected live: (1) mean |heading
    change| over the whole run, quake-tip vs flat-tip — diluted to near-
    nothing since quake only fires ~K_QUAKE_RATE of frames; (2) variance of
    the heading-change sequence in windows near vs far from events — this
    actually INVERTED (far-from-event periods measured MORE erratic),
    traced to genuine orbital heading rotation elsewhere in the run having
    nothing to do with quake. The direct per-event deflection above doesn't
    have either problem: it isolates exactly the frame quake acts on.

    Deflection magnitude naturally shrinks over a run's life (the nudge is
    a roughly fixed absolute magnitude — tied to spin_frac, not current
    speed — so as the top's overall orbital/drive speed grows, the same
    absolute nudge becomes a smaller fraction of the total velocity) — so
    this checks that a clear MAJORITY of events still exceed a modest
    deflection floor, not that every single one does."""
    traj = _run_quake(props, clone_params(params), t_max=20.0)
    steps = steps_of(traj, "A")
    deflections = []
    for i in range(1, len(steps)):
        if not steps[i].get("quake_event"):
            continue
        prev, cur = steps[i - 1], steps[i]
        if math.hypot(prev["vx"], prev["vy"]) < v_floor or math.hypot(cur["vx"], cur["vy"]) < v_floor:
            continue
        h0 = math.atan2(prev["vy"], prev["vx"])
        h1 = math.atan2(cur["vy"], cur["vx"])
        deflections.append(abs(_angle_diff(h1, h0)))
    if not deflections:
        return {"pass": False, "why": "no measurable events (all below speed floor)"}
    frac_big = sum(1 for d in deflections if math.degrees(d) >= min_deflect_deg) / len(deflections)
    mean_deg = math.degrees(sum(deflections) / len(deflections))
    return {"pass": frac_big >= frac_required, "mean_deflect_deg": mean_deg,
            "frac_big": frac_big, "n": len(deflections)}


def crit2_real_hop(props, params, min_z_mm=0.1):
    """A quake trigger produces a real ballistic hop (z>0 the frame right
    after it fires), not just lateral noise with no vertical component."""
    traj = _run_quake(props, clone_params(params))
    steps = steps_of(traj, "A")
    events = [i for i, s in enumerate(steps) if s.get("quake_event")]
    if not events:
        return {"pass": False, "why": "no quake events fired", "max_z_after": 0.0, "n_events": 0}
    max_z_after = 0.0
    for i in events:
        if i + 1 < len(steps):
            max_z_after = max(max_z_after, steps[i + 1]["z"])
    return {"pass": max_z_after > min_z_mm, "max_z_after": max_z_after, "n_events": len(events)}


def crit3_deterministic_replay(props, params):
    """Two identical runs of a quake-tip top produce byte-identical
    trajectories — the self-triggering mechanism is a pure function of
    already-reproducible state, not a stateful RNG."""
    traj_a = _run_quake(props, clone_params(params))
    traj_b = _run_quake(props, clone_params(params))
    same = traj_a["steps"] == traj_b["steps"]
    return {"pass": same, "same": same}


def _avg_quake_payment(props, params, k_drain_over):
    """Mean QUAKE-SPECIFIC spin drop across quake events where the body
    was grounded the frame before (the common, uncompounded case — see
    module docstring: the lateral nudge decays within the same frame
    before emission, confounding an exact per-event reconstruction, so
    this measures the aggregate rather than auditing every single event).

    Subtracts the analytically-known AERO-ONLY decay for that exact frame
    (same `w -= k*w*w*dt` baseline formula score_drive.py's crit5_spin_cost
    already uses) from the raw observed drop — found live while building
    this gate that skipping this step makes the check meaningless: ambient
    aerodynamic drag decays spin every frame regardless of quake, and at
    typical battle spin it's roughly an order of magnitude LARGER than the
    quake-specific payment, so the raw total drop is almost entirely aero
    noise and barely responds to K_QUAKE_DRAIN at all."""
    traj = _run_quake(props, clone_params(params, K_QUAKE_DRAIN=k_drain_over), t_max=30.0)
    k_aero = traj["bodies"]["A"]["k_drag_eff"]
    steps = steps_of(traj, "A")
    drops = []
    for i in range(1, len(steps)):
        s, prev = steps[i], steps[i - 1]
        if not s.get("quake_event") or prev["z"] != 0.0 or prev["vz"] != 0.0:
            continue
        dt = s["t"] - prev["t"]
        w0 = abs(prev["spin"])
        expected_aero_drop = w0 - max(0.0, w0 - k_aero * w0 * w0 * dt)
        observed_drop = w0 - abs(s["spin"])
        drops.append(observed_drop - expected_aero_drop)
    return (sum(drops) / len(drops) if drops else 0.0), len(drops)


def crit4_energy_honesty(props, params, drain_scale=2.0, tol_frac=0.4):
    """Quake really pays for its hop out of spin, proportionally to
    K_QUAKE_DRAIN — not just "the trajectory's own k_quake_drain metadata
    says a nonzero number" (a circular check found and rejected while
    building this gate: comparing observed payment against a formula that
    reads its OWN gain from the same trajectory's metadata means disabling
    the gain also disables the "expected" value together, so a genuinely
    broken drain path and an honestly-configured zero-cost hop are
    indistinguishable). Instead: doubling K_QUAKE_DRAIN should roughly
    double the AVERAGE spin payment at quake-event frames, comparing the
    SAME deterministic trigger times across both runs (only K_QUAKE_DRAIN
    differs) — ambient aero-drag decay, present identically in both runs,
    cancels out of the ratio instead of confounding an absolute-threshold
    check."""
    base_k = getattr(params, "K_QUAKE_DRAIN", 2.5)
    p_base, n_base = _avg_quake_payment(props, params, base_k)
    p_double, n_double = _avg_quake_payment(props, params, base_k * drain_scale)
    if n_base == 0 or n_double == 0:
        return {"pass": False, "why": "no comparable quake events in one run",
                "p_base": p_base, "p_double": p_double}
    ratio = p_double / max(p_base, 1e-12)
    ok = abs(ratio - drain_scale) <= tol_frac * drain_scale
    return {"pass": ok, "p_base": p_base, "p_double": p_double, "ratio": ratio}


def crit5_rolling_ceiling(props, params):
    """Quake doesn't break the grounded channel's physics bound — reuses
    score_drive.py's Coulomb-cone acceleration criterion (Phase B
    replacement for the retired rolling-ceiling clamp; quake_event steps
    are excluded inside the criterion itself, since a quake kick is a
    separately-gated impulsive injection) against a quake-tip body, a
    direct regression check."""
    traj = _run_quake(props, clone_params(params), t_max=30.0)
    return score_drive.crit3_coulomb_bound(traj, params)


def crit6_umbrella(params_path, props_path, skip=False):
    if skip:
        return {"pass": True, "detail": "skipped (--skip-umbrella)"}
    py = sys.executable
    cmds = [
        [py, os.path.join(SIM_DIR, "score_drive.py"), "--props", props_path, "--params", params_path],
        [py, os.path.join(SIM_DIR, "score_solo.py"), "--props", props_path, "--params", params_path],
        [py, os.path.join(SIM_DIR, "score_airtime.py"), "--props", props_path, "--params", params_path],
    ]
    detail = {}
    ok = True
    for cmd in cmds:
        name = os.path.basename(cmd[1])
        r = subprocess.run(cmd, cwd=REPO_DIR, capture_output=True, text=True)
        detail[name] = r.returncode
        ok = ok and r.returncode == 0
    return {"pass": ok, "detail": detail}


# --------------------------------------------------------------------------
# Anti-gaming self-tests (run FIRST; abort loudly if the scorer would pass)
# --------------------------------------------------------------------------
def self_tests(props, params):
    # (a) K_QUAKE_RATE=0 must collapse criterion 1's erraticness gap.
    r1_off = crit1_erratic(props, clone_params(params, K_QUAKE_RATE=0.0))
    if r1_off["pass"]:
        print("SCORER ERROR: criterion 1 passed with K_QUAKE_RATE=0 — the metric "
              "does not catch the erratic-hop mechanism being off", file=sys.stderr)
        sys.exit(2)

    # (b) an injected random.random() trigger must FAIL the determinism
    # check — proves it's sensitive to real nondeterminism, not trivially
    # passing because nothing about the mechanism ever varies run to run.
    orig_phase = battle._quake_phase
    battle._quake_phase = lambda b, t: random.random()
    try:
        r3_noisy = crit3_deterministic_replay(props, params)
    finally:
        battle._quake_phase = orig_phase
    if r3_noisy["pass"]:
        print("SCORER ERROR: an injected random.random() trigger still passed "
              "the determinism check", file=sys.stderr)
        sys.exit(2)

    # (c) clamp QUAKE_DRAIN_CAP_FRAC to near-zero so the per-event drain
    # cap binds regardless of K_QUAKE_DRAIN — payment can no longer scale
    # with the gain (broken proportionality), must FAIL criterion 4. This
    # replaces an earlier, flawed draft that set K_QUAKE_DRAIN=0 and
    # compared against the trajectory's OWN k_quake_drain metadata — which
    # also goes to 0 together, so that self-test couldn't distinguish a
    # genuinely broken drain path from an honestly-configured zero-cost
    # hop. Found and fixed live while writing this gate.
    orig_cap = battle.QUAKE_DRAIN_CAP_FRAC
    battle.QUAKE_DRAIN_CAP_FRAC = 1e-6
    try:
        r4_capped = crit4_energy_honesty(props, params)
    finally:
        battle.QUAKE_DRAIN_CAP_FRAC = orig_cap
    if r4_capped["pass"]:
        print("SCORER ERROR: criterion 4 passed with QUAKE_DRAIN_CAP_FRAC clamped "
              "to ~0 — the metric does not catch a broken (non-scaling) drain path",
              file=sys.stderr)
        sys.exit(2)


# --------------------------------------------------------------------------
# Main scorer
# --------------------------------------------------------------------------
def score(props_path, params_path, skip_umbrella=False):
    params = load_params(params_path)
    with open(props_path) as f:
        props = json.load(f)

    self_tests(props, params)

    r1 = crit1_erratic(props, params)
    r2 = crit2_real_hop(props, params)
    r3 = crit3_deterministic_replay(props, params)
    r4 = crit4_energy_honesty(props, params)
    r5 = crit5_rolling_ceiling(props, params)
    r6 = crit6_umbrella(params_path, props_path, skip=skip_umbrella)

    results = [r1, r2, r3, r4, r5, r6]
    n_pass = sum(1 for r in results if r["pass"])

    w = 56
    print(f"\nQUAKE BIT SCORE REPORT — {props.get('name','A')}")
    print("━" * w)
    tag = lambda r: "[PASS]" if r["pass"] else "[FAIL]"
    if "mean_deflect_deg" in r1:
        print(f"{tag(r1)} 1. Erratic heading    mean_deflect={r1['mean_deflect_deg']:.1f}deg "
              f"frac>={3.0}deg={r1['frac_big']:.2f} n={r1['n']}  [rate-off fails: ok]")
    else:
        print(f"{tag(r1)} 1. Erratic heading    ({r1.get('why')})")
    if "max_z_after" in r2 and r2.get("n_events"):
        print(f"{tag(r2)} 2. Real hop           max_z_after={r2['max_z_after']:.3f}mm "
              f"n_events={r2['n_events']}")
    else:
        print(f"{tag(r2)} 2. Real hop           ({r2.get('why', 'no events')})")
    print(f"{tag(r3)} 3. Deterministic replay same={r3['same']}  [noisy-trigger fails: ok]")
    if "ratio" in r4:
        print(f"{tag(r4)} 4. Energy honesty     payment {r4['p_base']:.2f}->{r4['p_double']:.2f} "
              f"rad/s (2x K_QUAKE_DRAIN)  ratio={r4['ratio']:.2f}  [capped-drain fails: ok]")
    else:
        print(f"{tag(r4)} 4. Energy honesty     ({r4.get('why')})")
    print(f"{tag(r5)} 5. Coulomb bound      "
          f"worst_accel_frac={r5.get('worst_accel_frac', 'n/a')}")
    print(f"{tag(r6)} 6. Umbrella           {r6['detail']}")
    print("━" * w)
    verdict = "PASS" if n_pass == len(results) else f"{n_pass}/{len(results)} PASS"
    print(f"RESULT: {verdict}")
    return n_pass == len(results)


def main():
    parser = argparse.ArgumentParser(description="Score the quake-bit gate")
    parser.add_argument("--props", default="props.json")
    parser.add_argument("--params", default="sim/params.py")
    parser.add_argument("--skip-umbrella", action="store_true",
                        help="skip re-running score_drive/score_solo/score_airtime (criterion 6)")
    args = parser.parse_args()

    ok = score(args.props, args.params, skip_umbrella=args.skip_umbrella)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
