"""sim/score_match.py — Unit 3 gate: win conditions + load->battle->result loop,
per docs/unit-3-acceptance-criteria.md. Mirrors score.py/score_collision.py:
[PASS]/[FAIL] lines, exit 0 iff all criteria pass.

Anti-gaming self-tests run FIRST (never-triggers, simultaneous-death,
bundled-default); any violation aborts loudly with SCORER ERROR (exit 2).

Usage:
    python sim/score_match.py [--props-a props.json] [--props-b props_ref_b.json]
                              [--params sim/params.py]
"""
import sys
import os
import json
import math
import argparse
import importlib.util

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SIM_DIR)

spec = importlib.util.spec_from_file_location("match", os.path.join(SIM_DIR, "match.py"))
match_mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(match_mod)


def load_params(params_path):
    spec = importlib.util.spec_from_file_location("params", params_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


R_OUT = 110.0
SPIN_TOPPLE = 100.0 * 2.0 * math.pi / 60.0  # placeholder; replaced from params in main


def fab_steps(body_id, series):
    """series: list of (t, r, spin, lean, alive) -> fabricated step dicts."""
    return [{"t": t, "body_id": body_id, "x": r, "y": 0.0, "vx": 0.0, "vy": 0.0,
             "spin": spin, "rot": 0.0, "lean": lean, "lean_az": 0.0, "alive": alive}
            for (t, r, spin, lean, alive) in series]


def fab_traj(*step_lists):
    steps = sorted([s for sl in step_lists for s in sl], key=lambda s: (s["t"], s["body_id"]))
    return {"schema": 2, "dt": 0.02, "t_start": 0.0, "steps": steps,
            "bodies": {}, "collisions": []}


def alive_series(t0, t1, r=30.0, spin=300.0, lean=0.05, dt=0.02):
    n = int(round((t1 - t0) / dt))
    return [(round(t0 + k * dt, 4), r, spin, lean, True) for k in range(n + 1)]


# --------------------------------------------------------------------------
# Anti-gaming self-tests (run first)
# --------------------------------------------------------------------------
def self_tests(spin_topple_rad):
    # Never-triggers: neither r > R_out nor spin < spin_topple -> unresolved,
    # NOT a fabricated winner picked from noise.
    a = fab_steps("A", alive_series(0, 10, r=30.0, spin=spin_topple_rad * 3.0))
    b = fab_steps("B", alive_series(0, 10, r=40.0, spin=spin_topple_rad * 1.2))
    res = match_mod.decide_result(fab_traj(a, b), R_OUT, spin_topple_rad)
    if res["result"] != "unresolved" or res["winner"] is not None:
        print(f"SCORER ERROR: never-triggers case produced {res!r} instead of "
              f"unresolved/no-winner", file=sys.stderr)
        sys.exit(2)

    # Simultaneous-death: both cross their condition on the same step ->
    # documented tie-break (higher remaining |spin| wins), not a crash and not
    # an arbitrary pick.
    sa = alive_series(0, 1.0, r=30.0, spin=200.0) + [(1.02, R_OUT + 10.0, 200.0, 0.05, True)]
    sb = alive_series(0, 1.0, r=30.0, spin=150.0) + [(1.02, 30.0, spin_topple_rad * 0.5, 0.05, True)]
    try:
        res = match_mod.decide_result(fab_traj(fab_steps("A", sa), fab_steps("B", sb)),
                                      R_OUT, spin_topple_rad)
    except Exception as e:
        print(f"SCORER ERROR: simultaneous-death case crashed: {e}", file=sys.stderr)
        sys.exit(2)
    if not (res["result"] == "win" and res["tie_break"] and res["winner"] == "A"):
        print(f"SCORER ERROR: simultaneous-death case returned {res!r}, expected "
              f"documented tie-break win for A (higher remaining spin)", file=sys.stderr)
        sys.exit(2)

    # Bundled-default: loading with no path (or an invalid one) must error and
    # must NOT silently proceed with any STL found in the repo.
    for bad in (None, "", "/nonexistent/combo/folder"):
        try:
            match_mod.load_top(bad)
        except match_mod.LoadError:
            continue
        print(f"SCORER ERROR: load_top({bad!r}) did not error — a silent "
              f"fallback would reintroduce a shipped default design", file=sys.stderr)
        sys.exit(2)
    try:
        match_mod.run_match({"P1": "props.json"})  # P2 path missing entirely
        print("SCORER ERROR: run_match proceeded with a missing player path",
              file=sys.stderr)
        sys.exit(2)
    except match_mod.LoadError:
        pass


# --------------------------------------------------------------------------
# Criteria
# --------------------------------------------------------------------------
def crit1_ring_out_geometry(spin_topple_rad):
    """Ring-out fires exactly at the R_out crossing regardless of spin/lean,
    and never for a body still inside R_out however low its spin... without
    leaking into sleep-out's trigger (independence both ways)."""
    # (a) high spin, tiny lean, crosses R_out at t=0.50 exactly
    s = alive_series(0, 0.48, r=100.0, spin=500.0, lean=0.01) + \
        [(0.50, R_OUT + 0.1, 500.0, 0.01, True), (0.52, R_OUT + 5.0, 500.0, 0.01, True)]
    t, cause = match_mod._first_out(fab_steps("A", s), R_OUT, spin_topple_rad)
    fires_at_crossing = (t == 0.50 and cause == "ring_out")

    # (b) inside R_out with huge lean and near-threshold spin: NO ring-out
    s = alive_series(0, 2.0, r=R_OUT - 1.0, spin=spin_topple_rad * 1.01, lean=1.5)
    t, cause = match_mod._first_out(fab_steps("A", s), R_OUT, spin_topple_rad)
    no_false_ring = (cause != "ring_out")

    # (c) sleep-out inside the arena is classified sleep, not ring
    s = alive_series(0, 1.0, r=30.0, spin=spin_topple_rad * 2.0) + \
        [(1.02, 30.0, spin_topple_rad * 0.5, 0.05, True)]
    t, cause = match_mod._first_out(fab_steps("A", s), R_OUT, spin_topple_rad)
    sleep_stays_sleep = (cause == "sleep_out")

    ok = fires_at_crossing and no_false_ring and sleep_stays_sleep
    return {"pass": ok, "fires_at_crossing": fires_at_crossing,
            "no_false_ring": no_false_ring, "sleep_stays_sleep": sleep_stays_sleep}


def crit2_sleep_out_threshold(spin_topple_rad, params):
    """Sleep-out fires iff |spin| < SPIN_TOPPLE (Unit 1's constant) — at the
    exact crossing step, not earlier (== threshold must NOT fire) or later."""
    # decider threshold must literally be Unit 1's constant
    same_constant = abs(spin_topple_rad - params.SPIN_TOPPLE_RPM * 2 * math.pi / 60.0) < 1e-12

    s = [(0.00, 30.0, spin_topple_rad * 1.5, 0.05, True),
         (0.02, 30.0, spin_topple_rad, 0.05, True),          # == threshold: no fire
         (0.04, 30.0, spin_topple_rad * 0.999, 0.05, True),  # < threshold: fire HERE
         (0.06, 30.0, spin_topple_rad * 0.5, 0.05, True)]
    t, cause = match_mod._first_out(fab_steps("A", s), R_OUT, spin_topple_rad)
    exact = (t == 0.04 and cause == "sleep_out")
    return {"pass": same_constant and exact, "same_constant": same_constant,
            "fired_at": t, "cause": cause}


def crit3_terminal_mapping(spin_topple_rad):
    """Every reachable terminal state maps to exactly one documented result."""
    live = lambda spin=300.0: alive_series(0, 4.0, r=30.0, spin=spin)
    cases = []

    # one body ring-outs
    ring = alive_series(0, 1.0, r=30.0, spin=300.0) + [(1.02, R_OUT + 2, 300.0, 0.05, True)] \
        + [(round(1.04 + k * 0.02, 4), R_OUT + 2, 300.0, 0.05, False) for k in range(4)]
    res = match_mod.decide_result(fab_traj(fab_steps("A", ring), fab_steps("B", live())),
                                  R_OUT, spin_topple_rad)
    cases.append(("ring-out", res["result"] == "win" and res["winner"] == "B"
                  and res["cause"] == "ring_out"))

    # one body sleep-outs
    sleep = alive_series(0, 1.0, r=30.0, spin=300.0) + [(1.02, 30.0, spin_topple_rad * 0.5, 0.05, True)]
    res = match_mod.decide_result(fab_traj(fab_steps("A", live()), fab_steps("B", sleep)),
                                  R_OUT, spin_topple_rad)
    cases.append(("sleep-out", res["result"] == "win" and res["winner"] == "A"
                  and res["cause"] == "sleep_out"))

    # engine topple (alive flips false, spin still above threshold) is a
    # documented loss in the same spun-out family
    topple = alive_series(0, 1.0, r=30.0, spin=300.0) + \
        [(round(1.02 + k * 0.02, 4), 30.0, 300.0, 0.7, False) for k in range(4)]
    res = match_mod.decide_result(fab_traj(fab_steps("A", live()), fab_steps("B", topple)),
                                  R_OUT, spin_topple_rad)
    cases.append(("topple", res["result"] == "win" and res["winner"] == "A"
                  and res["cause"] == "topple"))

    # simultaneous, unequal spin -> tie-break win
    sa = alive_series(0, 1.0, r=30.0, spin=250.0) + [(1.02, R_OUT + 1, 250.0, 0.05, True)]
    sb = alive_series(0, 1.0, r=30.0, spin=150.0) + [(1.02, 30.0, spin_topple_rad * 0.9, 0.05, True)]
    res = match_mod.decide_result(fab_traj(fab_steps("A", sa), fab_steps("B", sb)),
                                  R_OUT, spin_topple_rad)
    cases.append(("simultaneous-unequal", res["result"] == "win" and res["winner"] == "A"
                  and res["tie_break"]))

    # simultaneous, equal spin -> draw
    sa = alive_series(0, 1.0, r=30.0, spin=200.0) + [(1.02, R_OUT + 1, 200.0, 0.05, True)]
    sb = alive_series(0, 1.0, r=30.0, spin=200.0) + [(1.02, R_OUT + 1, 200.0, 0.05, True)]
    res = match_mod.decide_result(fab_traj(fab_steps("A", sa), fab_steps("B", sb)),
                                  R_OUT, spin_topple_rad)
    cases.append(("simultaneous-equal", res["result"] == "draw"))

    # timeout -> unresolved
    res = match_mod.decide_result(fab_traj(fab_steps("A", live()), fab_steps("B", live(spin=250.0))),
                                  R_OUT, spin_topple_rad)
    cases.append(("timeout", res["result"] == "unresolved" and res["winner"] is None))

    return {"pass": all(ok for _, ok in cases), "cases": cases}


def crit4_replay_determinism(props_a_path, props_b_path, params_path):
    """Same designs + same launch log + same seed -> same terminal result and
    same steps, twice, on this machine."""
    spec_ = match_mod.default_match_spec()
    spec_["t_max"] = 60.0
    runs = []
    for _ in range(2):
        m = match_mod.run_match({"P1": props_a_path, "P2": props_b_path},
                                json.loads(json.dumps(spec_)),
                                load_params(params_path))
        runs.append(m)
    r0, r1 = runs[0]["result"], runs[1]["result"]
    same_result = r0 == r1
    same_steps = json.dumps(runs[0]["trajectory"]["steps"]) == json.dumps(runs[1]["trajectory"]["steps"])
    return {"pass": same_result and same_steps, "same_result": same_result,
            "same_steps": same_steps, "result": r0}


def crit5_byo_contract(props_a_path):
    """Load path requires an explicit design for every top and fails loudly;
    no default top exists. (The bundled-default self-test already ran; this
    re-checks via the public entry points and, dev-time only, confirms the
    corpus produces distinct props per folder.)"""
    checks = []
    try:
        match_mod.load_top(None)
        checks.append(("no-path errors", False))
    except match_mod.LoadError:
        checks.append(("no-path errors", True))
    try:
        match_mod.load_top(os.path.join(os.path.dirname(SIM_DIR), "does-not-exist"))
        checks.append(("bad-path errors", False))
    except match_mod.LoadError:
        checks.append(("bad-path errors", True))
    try:
        match_mod.run_match({"P1": props_a_path})
        checks.append(("missing-player errors", False))
    except match_mod.LoadError:
        checks.append(("missing-player errors", True))

    # dev-time corpus variety (skipped cleanly if the gitignored corpus is
    # absent). Folders the loader REJECTS for assembly validation are the
    # loader working as intended (designer-quirk pairings can be impossible) —
    # use the first two that load cleanly.
    corpus = os.path.join(os.path.dirname(SIM_DIR), "Community Designs", "Leftburst")
    if os.path.isdir(corpus):
        loaded = []
        for d in sorted(os.listdir(corpus)):
            fp = os.path.join(corpus, d)
            if not os.path.isdir(fp):
                continue
            try:
                loaded.append(match_mod.load_top(fp))
            except match_mod.LoadError:
                continue
            if len(loaded) == 2:
                break
        if len(loaded) == 2:
            p1, p2 = loaded
            distinct = (p1["total_mass_g"] != p2["total_mass_g"]
                        or p1["I_spin"] != p2["I_spin"])
            checks.append(("corpus folders -> distinct props", distinct))
    return {"pass": all(ok for _, ok in checks), "checks": checks}


# --------------------------------------------------------------------------
def score(props_a_path, props_b_path, params_path):
    params = load_params(params_path)
    spin_topple_rad = params.SPIN_TOPPLE_RPM * 2.0 * math.pi / 60.0
    global R_OUT
    R_OUT = getattr(params, "R_OUT_MM", 110.0)

    self_tests(spin_topple_rad)

    r1 = crit1_ring_out_geometry(spin_topple_rad)
    r2 = crit2_sleep_out_threshold(spin_topple_rad, params)
    r3 = crit3_terminal_mapping(spin_topple_rad)
    r4 = crit4_replay_determinism(props_a_path, props_b_path, params_path)
    r5 = crit5_byo_contract(props_a_path)

    results = [r1, r2, r3, r4, r5]
    n_pass = sum(1 for r in results if r["pass"])

    w = 56
    tag = lambda r: "[PASS]" if r["pass"] else "[FAIL]"
    print(f"\nMATCH SCORE REPORT")
    print("━" * w)
    print(f"{tag(r1)} 1. Ring-out on geometry alone   "
          f"crossing={r1['fires_at_crossing']} no_false={r1['no_false_ring']} "
          f"independent={r1['sleep_stays_sleep']}")
    print(f"{tag(r2)} 2. Sleep-out exact threshold    fired_at={r2['fired_at']} "
          f"(same constant as Unit 1: {r2['same_constant']})")
    detail = " ".join(f"{name}:{'ok' if ok else 'BAD'}" for name, ok in r3["cases"])
    print(f"{tag(r3)} 3. Terminal-state mapping       {detail}")
    res = r4.get("result", {})
    print(f"{tag(r4)} 4. Replay determinism           same_result={r4['same_result']} "
          f"same_steps={r4['same_steps']} "
          f"(result: {res.get('result')} winner={res.get('winner')} cause={res.get('cause')})")
    detail = " ".join(f"{name}:{'ok' if ok else 'BAD'}" for name, ok in r5["checks"])
    print(f"{tag(r5)} 5. BYO load contract            {detail}")
    print("━" * w)
    verdict = "PASS" if n_pass == 5 else f"{n_pass}/5 PASS"
    print(f"RESULT: {verdict}")
    return n_pass == 5


def main():
    parser = argparse.ArgumentParser(description="Score Unit 3 match gate")
    parser.add_argument("--props-a", default="props.json")
    parser.add_argument("--props-b", default="props_ref_b.json")
    parser.add_argument("--params", default="sim/params.py")
    args = parser.parse_args()
    ok = score(args.props_a, args.props_b, args.params)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
