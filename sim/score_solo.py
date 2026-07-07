"""sim/score_solo.py — solo sim mode gate: score arc_pipeline.py's "solo" mode
+ match.py's decide_solo_result against docs/solo-mode-acceptance-criteria.md.
Mirrors score_wall.py's format: [PASS]/[FAIL] lines, exit 0 iff all 5 pass.

The failure this exists to prevent: a one-body "watch it play out" mode with
no opponent has no natural "win/lose" decider — bolting one on carelessly
(e.g. reusing the two-body decide_result, or re-deriving death causes instead
of trusting the engine) risks reporting the wrong terminal state, or silently
diverging from the physics real matches/previews run.

Usage:
    python sim/score_solo.py [--props props.json] [--props-b props_ref_b.json]
        [--params sim/params.py]
"""
import sys
import os
import json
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
# Main scorer
# --------------------------------------------------------------------------
def score(props_path, props_b_path, params_path):
    self_test()

    r1 = crit1_round_trip(props_path)
    r2 = crit2_terminal_states()
    r3 = crit3_physics_parity(props_path, params_path)
    r4 = crit4_no_regression(props_path, props_b_path)
    r5 = crit5_telemetry_integration(props_path)

    results = [r1, r2, r3, r4, r5]
    n_pass = sum(1 for r in results if r["pass"])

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
    print("━" * w)
    verdict = "PASS" if n_pass == 5 else f"{n_pass}/5 PASS"
    print(f"RESULT: {verdict}")
    return n_pass == 5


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
