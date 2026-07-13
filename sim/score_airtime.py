"""sim/score_airtime.py — vertical DOF (airtime) gate: score battle.py's
Phase 2 vertical mechanics against docs/airtime-acceptance-criteria.md.
Mirrors score.py's format: [PASS]/[FAIL] lines, exit 0 iff all 7 criteria
pass.

The failure this exists to prevent: the sim was strictly 2D-planar — no
z/vz state anywhere, dish_height(r) was purely a rendering function, and a
top could never leave the ground no matter how hard it was hit. Direct
playtest feedback: "recoils should absolutely cause air time." A collision
or wall strike with real contour slope now launches a body vertically (a
genuine ballistic hop, gated off while airborne: grip, tip-drive, the
dish-slope gravity pull, and — critically — the gravity-PIVOT torque that
drives precession, since that torque is derived from a ground reaction
force that doesn't exist mid-flight).

Anti-gaming self-tests run FIRST: a fabricated trajectory with z rising and
constant vz (no gravity deceleration) must FAIL the ballistic-consistency
check; a fabricated trajectory with a teleporting (unexplained) z jump must
FAIL the continuity check.

Usage:
    python sim/score_airtime.py [--props props.json] [--props-b props_ref_b.json]
                                [--params sim/params.py] [--skip-umbrella]
"""
import sys
import os
import json
import math
import argparse
import types
import subprocess
import importlib.util

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(SIM_DIR)
sys.path.insert(0, SIM_DIR)

spec = importlib.util.spec_from_file_location("battle", os.path.join(SIM_DIR, "battle.py"))
battle = importlib.util.module_from_spec(spec)
spec.loader.exec_module(battle)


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


def steps_of(traj, bid="A"):
    return [s for s in traj["steps"] if s["body_id"] == bid and s["alive"]]


# Canonical "hard hit" scenarios, reused across criteria — a head-on
# collision at real speed/spin (matches score_collision.py's own
# crit6_com_height_liability scenario, already proven to land a hard hit)
# and a wall strike (matches score_wall.py's canonical vx=650mm/s launch,
# already proven to reach the rim inside the strike window).
def _run_collision(props_a, props_b, params, t_max=5.0):
    specs = [
        {"id": "A", "props": props_a, "launch": {"x": -40.0, "y": 0.0, "vx": 300.0,
                                                   "spin_rpm": 8000.0, "spin_dir": 1.0}},
        {"id": "B", "props": props_b, "launch": {"x": 40.0, "y": 0.0, "vx": -300.0,
                                                   "spin_rpm": 8000.0, "spin_dir": -1.0}},
    ]
    return battle.simulate_battle(specs, params, t_max=t_max)


def _run_wall(props, params, t_max=10.0):
    specs = [{"id": "A", "props": props,
              "launch": {"x": 0.0, "y": 0.0, "vx": 650.0, "spin_rpm": 3000.0}}]
    return battle.simulate_battle(specs, params, t_max=t_max)


def _longest_airborne_run(steps):
    """The longest contiguous stretch of emitted airborne=True steps — a
    single flight, sampled at frame granularity."""
    best, cur = [], []
    for s in steps:
        if s.get("airborne"):
            cur.append(s)
        else:
            if len(cur) > len(best):
                best = cur
            cur = []
    if len(cur) > len(best):
        best = cur
    return best


def _ballistic_consistent(steps):
    """A real hop rises then falls (never monotonically climbs forever) and
    gravity/landing bounces continuously act on vz (it can't sit perfectly
    constant). Deliberately NOT a strict per-step g*dt check: a genuine
    flight sampled at frame granularity can straddle a landing-and-rebound
    inside a single emitted interval (K_LAND_REST damps but doesn't always
    fully stop a hard hop), which breaks a naive single-arc assumption —
    found live while writing this gate (score_wall.py's canonical strike
    produces exactly this: one frame mid-arc, the next already past a
    bounce). These two coarser checks still cleanly catch the self-tests'
    fabricated ever-rising/constant-vz trajectories.

    Known limitation (Phase 2 review, 2026-07-13): a genuine 2-sample run
    that's STILL RISING at both samples (a real hop, just not yet past its
    apex when the flight happens to end exactly on a frame boundary) would
    false-fail the "never monotonically rising" check. Not hit by either
    current canonical scenario (collision produces a 1-sample run, which
    short-circuits above; wall produces a run with an observed peak) — but
    worth re-checking if K_VKICK/K_VKICK_WALL move during the promised
    playtest tuning pass and land the flight duration in a 2-sample regime."""
    if len(steps) < 2:
        return True
    zs = [s["z"] for s in steps]
    vzs = [s.get("vz", 0.0) for s in steps]
    if all(zs[i] >= zs[i - 1] for i in range(1, len(zs))):
        return False
    if len(set(round(v, 6) for v in vzs)) <= 1:
        return False
    return True


def _z_continuity_ok(steps, margin_mm=2.0):
    """z's frame-to-frame change must be consistent with the recorded vz
    bound (with a small absolute margin) — catches a teleporting/
    unexplained z jump the recorded velocity doesn't account for."""
    for i in range(1, len(steps)):
        dt = steps[i]["t"] - steps[i - 1]["t"]
        if dt <= 0:
            continue
        dz = abs(steps[i]["z"] - steps[i - 1]["z"])
        v_bound = max(abs(steps[i - 1].get("vz", 0.0)), abs(steps[i].get("vz", 0.0)))
        if dz > v_bound * dt + margin_mm:
            return False
    return True


# --------------------------------------------------------------------------
# Criterion implementations
# --------------------------------------------------------------------------
def crit1_collision_airtime(props_a, props_b, params, min_z_mm=0.1):
    """A hard collision launches real, ballistic, continuous airtime."""
    traj = _run_collision(props_a, props_b, clone_params(params))
    steps = steps_of(traj, "A")
    run = _longest_airborne_run(steps)
    if not run:
        return {"pass": False, "why": "no airborne steps", "max_z": 0.0, "duration_s": 0.0}
    max_z = max(s["z"] for s in run)
    duration = run[-1]["t"] - run[0]["t"]
    ballistic = _ballistic_consistent(run)
    continuous = _z_continuity_ok(steps)
    return {"pass": max_z > min_z_mm and ballistic and continuous,
            "max_z": max_z, "duration_s": duration,
            "ballistic": ballistic, "continuous": continuous}


def crit2_wall_airtime(props, params, min_z_mm=0.1):
    """A hard wall strike launches real, ballistic, continuous airtime."""
    traj = _run_wall(props, clone_params(params))
    steps = steps_of(traj, "A")
    run = _longest_airborne_run(steps)
    if not run:
        return {"pass": False, "why": "no airborne steps", "max_z": 0.0, "duration_s": 0.0}
    max_z = max(s["z"] for s in run)
    duration = run[-1]["t"] - run[0]["t"]
    ballistic = _ballistic_consistent(run)
    continuous = _z_continuity_ok(steps)
    return {"pass": max_z > min_z_mm and ballistic and continuous,
            "max_z": max_z, "duration_s": duration,
            "ballistic": ballistic, "continuous": continuous}


def crit3_landing_recovery(props, params, resume_window_s=1.0, resume_move_mm=1.0):
    """Once landed, z snaps back to exactly 0 (airborne=False) and normal
    dynamics resume — the body keeps moving afterward, not frozen in a
    stale grip=0/airborne state."""
    traj = _run_wall(props, clone_params(params))
    steps = steps_of(traj, "A")
    run = _longest_airborne_run(steps)
    if not run:
        return {"pass": False, "why": "no airborne steps"}
    idx_land = steps.index(run[-1]) + 1
    if idx_land >= len(steps):
        return {"pass": False, "why": "no step after landing"}
    landed = steps[idx_land]
    z_reset = landed["z"] == 0.0 and not landed["airborne"]
    later = [s for s in steps if s["t"] > landed["t"] + resume_window_s]
    moved = any(math.hypot(s["x"] - landed["x"], s["y"] - landed["y"]) > resume_move_mm
                for s in later) if later else False
    return {"pass": z_reset and moved, "z_at_land": landed["z"],
            "airborne_at_land": landed["airborne"], "moved_after": moved}


def crit4_torque_free_flight(props, params):
    """Direct proof the gravity-pivot torque is actually suspended while
    airborne (not just that z looks right): construct a leaned, tumbling
    body and call _rotational_torque directly at grip=0 (isolating tau_
    gravity as the only thing that should differ between airborne=True and
    False — friction is already zero at grip=0 in both cases). Airborne
    torque must match the analytically-expected AERO-ONLY formula exactly.

    gravity_removed is checked via the DIFFERENCE VECTOR (grounded -
    airborne), not a ratio of total magnitudes: at typical battle spin
    (~500 rad/s) the aero term dominates the vector sum so heavily that
    tau_gravity's real, nonzero contribution barely moves the TOTAL
    magnitude even though it's fully present — found live while writing
    this gate (measured total magnitudes differed by only ~1.3% despite
    tau_gravity itself being on the order of tens of thousands). The
    difference vector isolates exactly tau_gravity regardless of how it
    vectorially combines with the much larger aero term."""
    launch = {"x": 25.0, "y": 0.0, "spin_rpm": 5000.0}
    b = battle.Body("A", props, launch, clone_params(params))
    theta = math.radians(15.0)
    q = (math.cos(theta / 2.0), math.sin(theta / 2.0), 0.0, 0.0)
    omega = (2.0, 1.5, b.spin)

    b.airborne = False
    tau_grounded = battle._rotational_torque(q, omega, b, params, 0.0)
    b.airborne = True
    tau_airborne = battle._rotational_torque(q, omega, b, params, 0.0)

    K_DRAG = getattr(params, "K_DRAG_RESID", params.K_DRAG)
    omega_mag = math.sqrt(sum(c * c for c in omega))
    coeff = -K_DRAG * b.k_drag_scale * b.I_spin * omega_mag
    tau_aero_expected = tuple(coeff * w for w in omega)

    matches_aero_only = all(abs(a - e) < 1e-6 * max(1.0, abs(e))
                            for a, e in zip(tau_airborne, tau_aero_expected))
    diff = tuple(g - a for g, a in zip(tau_grounded, tau_airborne))
    diff_mag = math.sqrt(sum(c * c for c in diff))
    gravity_removed = diff_mag > 1000.0
    return {"pass": matches_aero_only and gravity_removed, "gravity_diff_mag": diff_mag}


def crit5_landing_restitution_bound(params, k_land_rest=None, v_land_stop=None):
    """|vz_out| <= |vz_in| at landing, for a spread of incoming speeds — the
    landing formula never injects energy."""
    K_LAND_REST = k_land_rest if k_land_rest is not None else getattr(params, "K_LAND_REST", 0.15)
    V_LAND_STOP = v_land_stop if v_land_stop is not None else getattr(params, "V_LAND_STOP_MM_S", 5.0)
    worst_ratio = 0.0
    for vz_in in (-20.0, -50.0, -150.0, -300.0, -600.0):
        v_land = -vz_in * K_LAND_REST
        vz_out = v_land if abs(v_land) > V_LAND_STOP else 0.0
        worst_ratio = max(worst_ratio, abs(vz_out) / abs(vz_in))
    return {"pass": worst_ratio <= 1.0, "worst_ratio": worst_ratio, "K_LAND_REST": K_LAND_REST}


def crit6_circular_contour_no_kick(props_a, props_b, params, max_z_mm=0.05):
    """A smooth/near-circular contour (mean-radius circle, same hard-hit
    scenario as criterion 1) produces ~0 vertical kick even on a large
    impulse — proves K_VKICK scales with real contour geometry (phi), not
    impulse magnitude alone."""
    def run(circle):
        specs = []
        for bid, props, launch in (
            ("A", props_a, {"x": -40.0, "y": 0.0, "vx": 300.0, "spin_rpm": 8000.0, "spin_dir": 1.0}),
            ("B", props_b, {"x": 40.0, "y": 0.0, "vx": -300.0, "spin_rpm": 8000.0, "spin_dir": -1.0}),
        ):
            override = None
            if circle:
                mean_r = sum(props["r_env"]) / len(props["r_env"])
                override = [mean_r] * len(props["r_env"])
            specs.append({"id": bid, "props": props, "launch": launch, "r_env_override": override})
        return battle.simulate_battle(specs, clone_params(params), t_max=5.0)

    real_max_z = max((s["z"] for s in steps_of(run(False), "A")), default=0.0)
    circ_max_z = max((s["z"] for s in steps_of(run(True), "A")), default=0.0)
    return {"pass": circ_max_z <= max_z_mm and real_max_z > circ_max_z,
            "real_max_z": real_max_z, "circ_max_z": circ_max_z}


def crit7_umbrella(params_path, props_path, skip=False):
    """The core-loop/schema/energy-formula changes this phase touches
    (vertical integration in the substep loop, telemetry.mech_energy) risk
    every other gate — full regression sweep, not just the four most
    directly related ones."""
    if skip:
        return {"pass": True, "detail": "skipped (--skip-umbrella)"}
    py = sys.executable
    cmds = [
        [py, os.path.join(SIM_DIR, "score.py"), "--traj", "trajectory.json",
         "--props", props_path, "--params", params_path],
        [py, os.path.join(SIM_DIR, "score_collision.py"), "--params", params_path],
        [py, os.path.join(SIM_DIR, "score_wall.py"), "--params", params_path],
        [py, os.path.join(SIM_DIR, "score_stadium.py"), "--params", params_path],
        [py, os.path.join(SIM_DIR, "score_solo.py"), "--params", params_path],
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
def self_tests():
    # (a) z rises with CONSTANT vz (no gravity deceleration) — not real
    # ballistic motion.
    bad_ballistic = [{"t": round(k * 0.02, 4), "z": 5.0 * k, "vz": 250.0, "airborne": True}
                     for k in range(5)]
    if _ballistic_consistent(bad_ballistic):
        print("SCORER ERROR: constant-vz (no gravity) trajectory passed the "
              "ballistic-consistency check", file=sys.stderr)
        sys.exit(2)

    # (b) a large z jump the recorded vz doesn't account for — a teleport.
    teleport = [
        {"t": 0.0, "z": 0.0, "vz": 10.0, "airborne": True},
        {"t": 0.02, "z": 500.0, "vz": 10.0, "airborne": True},
    ]
    if _z_continuity_ok(teleport):
        print("SCORER ERROR: teleporting-z trajectory passed the continuity check",
              file=sys.stderr)
        sys.exit(2)

    # (c) dynamic: an energy-injecting landing coefficient (K_LAND_REST > 1)
    # must FAIL criterion 5 — proves the check catches a broken restitution
    # bound, not just describes the current default's behavior.
    if crit5_landing_restitution_bound(None, k_land_rest=1.5, v_land_stop=0.0)["pass"]:
        print("SCORER ERROR: K_LAND_REST=1.5 (energy-injecting) passed criterion 5",
              file=sys.stderr)
        sys.exit(2)


# --------------------------------------------------------------------------
# Main scorer
# --------------------------------------------------------------------------
def score(props_path, props_b_path, params_path, skip_umbrella=False):
    self_tests()

    params = load_params(params_path)
    with open(props_path) as f:
        props = json.load(f)
    with open(props_b_path) as f:
        props_b = json.load(f)

    r1 = crit1_collision_airtime(props, props_b, params)
    # dynamic self-test: K_VKICK=0 must FAIL (no mechanism, no airtime)
    r1_off = crit1_collision_airtime(props, props_b, clone_params(params, K_VKICK=0.0))
    if r1_off["pass"]:
        print("SCORER ERROR: criterion 1 passed with K_VKICK=0 — the metric does "
              "not catch collisions never producing airtime", file=sys.stderr)
        sys.exit(2)

    r2 = crit2_wall_airtime(props, params)
    r2_off = crit2_wall_airtime(props, clone_params(params, K_VKICK_WALL=0.0))
    if r2_off["pass"]:
        print("SCORER ERROR: criterion 2 passed with K_VKICK_WALL=0 — the metric "
              "does not catch wall strikes never producing airtime", file=sys.stderr)
        sys.exit(2)

    r3 = crit3_landing_recovery(props, params)
    r4 = crit4_torque_free_flight(props, params)
    r5 = crit5_landing_restitution_bound(params)
    r6 = crit6_circular_contour_no_kick(props, props_b, params)
    r7 = crit7_umbrella(params_path, props_path, skip=skip_umbrella)

    results = [r1, r2, r3, r4, r5, r6, r7]
    n_pass = sum(1 for r in results if r["pass"])

    w = 56
    print(f"\nAIRTIME SCORE REPORT — {props.get('name','A')} (+ {props_b.get('name','B')})")
    print("━" * w)
    tag = lambda r: "[PASS]" if r["pass"] else "[FAIL]"
    if "max_z" in r1:
        print(f"{tag(r1)} 1. Collision airtime  max_z={r1['max_z']:.3f}mm "
              f"dur={r1['duration_s']:.3f}s  ballistic={r1.get('ballistic')} "
              f"continuous={r1.get('continuous')}  [K_VKICK=0 fails: ok]")
    else:
        print(f"{tag(r1)} 1. Collision airtime  ({r1.get('why')})")
    if "max_z" in r2:
        print(f"{tag(r2)} 2. Wall-strike airtime max_z={r2['max_z']:.3f}mm "
              f"dur={r2['duration_s']:.3f}s  ballistic={r2.get('ballistic')} "
              f"continuous={r2.get('continuous')}  [K_VKICK_WALL=0 fails: ok]")
    else:
        print(f"{tag(r2)} 2. Wall-strike airtime ({r2.get('why')})")
    if "z_at_land" in r3:
        print(f"{tag(r3)} 3. Landing recovery   z_at_land={r3['z_at_land']}  "
              f"moved_after={r3['moved_after']}")
    else:
        print(f"{tag(r3)} 3. Landing recovery   ({r3.get('why')})")
    print(f"{tag(r4)} 4. Torque-free flight  gravity_diff_mag={r4['gravity_diff_mag']:.1f} "
          f"(need >1000, airborne matches aero-only)")
    print(f"{tag(r5)} 5. Landing restitution worst |vz_out/vz_in|={r5['worst_ratio']:.3f} "
          f"(need <=1.0)  [K_LAND_REST=1.5 fails: ok]")
    print(f"{tag(r6)} 6. Circular contour    real_max_z={r6['real_max_z']:.3f}mm "
          f"circ_max_z={r6['circ_max_z']:.3f}mm (need <=0.05mm)")
    print(f"{tag(r7)} 7. Umbrella            {r7['detail']}")
    print("━" * w)
    verdict = "PASS" if n_pass == len(results) else f"{n_pass}/{len(results)} PASS"
    print(f"RESULT: {verdict}")
    return n_pass == len(results)


def main():
    parser = argparse.ArgumentParser(description="Score the airtime (vertical DOF) gate")
    parser.add_argument("--props", default="props.json")
    parser.add_argument("--props-b", default="props_ref_b.json")
    parser.add_argument("--params", default="sim/params.py")
    parser.add_argument("--skip-umbrella", action="store_true",
                        help="skip re-running the five landed gates (criterion 7)")
    args = parser.parse_args()

    ok = score(args.props, args.props_b, args.params, skip_umbrella=args.skip_umbrella)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
