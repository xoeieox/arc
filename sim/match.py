"""sim/match.py — Unit 3: load -> battle -> result (single local 1v1 match)

Match structure per docs/collider-design-brief.md §7: a match is a sequence of
piecewise-deterministic segments driven by an ordered launch-event log; the
default Arc 1v1 is the simplest case — both tops launch simultaneously at t=0
in one segment. (Sequential multi-top launches are the deferred Conquest-mode
shape; battle.py's t_birth injection already supports them.)

Win conditions per docs/unit-3-acceptance-criteria.md:
  - ring-out:  a body's center crosses R_OUT_MM (geometry alone)
  - sleep-out: a body's |spin| drops below SPIN_TOPPLE_RPM (Unit 1's constant)
  - topple:    Unit 1's lean-topple trigger also ends a top (documented third
               loss state, same "spun out" family as sleep-out)
Terminal-state mapping (criterion 3, all documented):
  - exactly one body out first          -> {"result": "win", winner, cause}
  - both out on the same step           -> tie-break: higher remaining |spin|
                                           at the tie step wins ("win", tie_break=true);
                                           equal |spin| -> {"result": "draw"}
  - neither out within the match window -> {"result": "unresolved", winner: None}

BYO-assets load contract (criterion 5): every top entering a match REQUIRES an
explicit path — a combo folder of STLs or a precomputed props JSON. A missing
or invalid path is a loud error. There is no default top and no repo fallback.

Usage:
    python sim/match.py --top P1=<combo_folder_or_props.json> \
                        --top P2=<combo_folder_or_props.json> \
                        [--spec match_spec.json] [--out match.json] \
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

spec = importlib.util.spec_from_file_location("battle", os.path.join(SIM_DIR, "battle.py"))
battle = importlib.util.module_from_spec(spec)
spec.loader.exec_module(battle)


class LoadError(Exception):
    pass


def load_params(params_path="sim/params.py"):
    spec = importlib.util.spec_from_file_location("params", params_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# --------------------------------------------------------------------------
# BYO load contract — explicit path, loud failure, no bundled default. Ever.
# --------------------------------------------------------------------------
REQUIRED_PROPS = ("total_mass_g", "I_spin", "com_height_ratio", "r_env")


def load_top(path):
    """Load a top from an explicit path: a combo folder (STL parts -> derived
    props via the analyzer) or a precomputed props JSON. Raises LoadError on a
    missing/empty/invalid path. NEVER falls back to any bundled design."""
    if path is None or str(path).strip() == "":
        raise LoadError("no design path given — every top entering a match "
                        "requires an explicit combo-folder or props-JSON path "
                        "(Arc ships with zero bundled top designs)")
    path = os.path.expanduser(str(path))
    if os.path.isdir(path):
        from precompute import precompute  # local import: needs numpy/trimesh
        import io, contextlib
        with contextlib.redirect_stdout(io.StringIO()):
            try:
                props = precompute(path, out_path=os.devnull)
            except SystemExit:
                raise LoadError(f"combo folder has no loadable STL parts: {path}")
    elif os.path.isfile(path):
        try:
            with open(path) as f:
                props = json.load(f)
        except (json.JSONDecodeError, OSError) as e:
            raise LoadError(f"not a readable props JSON: {path} ({e})")
    else:
        raise LoadError(f"design path does not exist: {path}")

    missing = [k for k in REQUIRED_PROPS if k not in props]
    if missing:
        raise LoadError(f"invalid props from {path}: missing {missing}")
    if not props["r_env"] or float(props["total_mass_g"]) <= 0:
        raise LoadError(f"degenerate props from {path} (empty r_env or non-positive mass)")
    vals = [float(props["total_mass_g"]), float(props["I_spin"]),
            float(props["com_height_ratio"])] + [float(v) for v in props["r_env"]]
    if not all(math.isfinite(v) for v in vals):
        raise LoadError(f"non-finite props from {path} — bad geometry must not "
                        f"reach the simulator")
    if props.get("warnings"):
        raise LoadError(f"design at {path} failed assembly validation: "
                        + "; ".join(props["warnings"])
                        + " (designer-quirk pairings can be impossible — pick "
                          "parts that share a CAD origin)")
    return props


# --------------------------------------------------------------------------
# Win-condition decider — reads ONLY the trajectory (no new physics, §7)
# --------------------------------------------------------------------------
def _first_out(steps, r_out, spin_topple_rad):
    """Earliest 'out' moment for one body's step series.
    Returns (t, cause) or (None, None).
    - ring-out: first step whose center radius exceeds r_out (geometry only —
      independent of spin/lean state, criterion 1)
    - sleep-out: first step with |spin| < spin_topple (exact threshold,
      criterion 2), or the engine-declared death step (sleep_out/topple)
    """
    ring_t = None
    sleep_t = None
    sleep_cause = None
    prev_alive = True
    for s in steps:
        if ring_t is None and math.hypot(s["x"], s["y"]) > r_out:
            ring_t = s["t"]
        if sleep_t is None and abs(s["spin"]) < spin_topple_rad:
            sleep_t = s["t"]
            sleep_cause = "sleep_out"
        if sleep_t is None and prev_alive and not s["alive"]:
            sleep_t = s["t"]
            sleep_cause = "topple"
        prev_alive = s["alive"]
    # a body that ring-outs is marked dead by the engine too; ring-out takes
    # the earlier timestamp and its own cause
    candidates = [(t, c) for t, c in ((ring_t, "ring_out"), (sleep_t, sleep_cause)) if t is not None]
    if not candidates:
        return None, None
    return min(candidates, key=lambda tc: tc[0])


def decide_result(traj, r_out, spin_topple_rad):
    """Map a two-body trajectory to exactly one documented result value."""
    by_body = {}
    for s in traj["steps"]:
        by_body.setdefault(s["body_id"], []).append(s)
    ids = sorted(by_body.keys())
    if len(ids) != 2:
        raise ValueError(f"decide_result needs exactly 2 bodies, got {ids}")
    a, b = ids

    # engine ring-out death beats step-derived times if it's earlier (the body
    # may die between emitted steps); merge both sources
    outs = {}
    for bid in ids:
        t, cause = _first_out(by_body[bid], r_out, spin_topple_rad)
        eng = traj.get("bodies", {}).get(bid, {})
        if eng.get("death_t") is not None and (t is None or eng["death_t"] < t):
            t, cause = eng["death_t"], eng.get("death_cause") or cause
        outs[bid] = (t, cause)

    ta, ca = outs[a]
    tb, cb = outs[b]

    if ta is None and tb is None:
        return {"result": "unresolved", "winner": None, "loser": None,
                "cause": None, "t_end": None, "tie_break": False}
    if ta is not None and tb is not None and abs(ta - tb) < 1e-9:
        # simultaneous: documented tie-break — higher remaining |spin| at the
        # tie step wins; equal -> draw
        def spin_at(bid, t):
            best = by_body[bid][0]
            for s in by_body[bid]:
                if s["t"] <= t + 1e-9:
                    best = s
                else:
                    break
            return abs(best["spin"])
        sa, sb = spin_at(a, ta), spin_at(b, tb)
        if abs(sa - sb) < 1e-9:
            return {"result": "draw", "winner": None, "loser": None,
                    "cause": "simultaneous", "t_end": ta, "tie_break": True}
        w, l = (a, b) if sa > sb else (b, a)
        return {"result": "win", "winner": w, "loser": l,
                "cause": outs[l][1], "t_end": ta, "tie_break": True}
    if tb is None or (ta is not None and ta < tb):
        w, l, t_end, cause = b, a, ta, ca
    else:
        w, l, t_end, cause = a, b, tb, cb
    return {"result": "win", "winner": w, "loser": l, "cause": cause,
            "t_end": t_end, "tie_break": False}


def decide_solo_result(traj, player):
    """Terminal state for a one-body run: no opponent, so no win/lose — just
    whether and how the top went out. Reads the engine's own death fields
    (traj["bodies"][player]) rather than recomputing geometry (unlike
    decide_result/_first_out above, this is correct for ANY stadium shape:
    simulate_battle's own wall_probe-based death detection already handles
    bowl and box alike — there's nothing shape-specific left to recompute)."""
    body = traj.get("bodies", {}).get(player)
    if body is None:
        raise ValueError(f"decide_solo_result: no body {player!r} in trajectory")
    if body.get("death_t") is None:
        return {"result": "unresolved", "cause": None, "t_end": None}
    return {"result": "ended", "cause": body.get("death_cause"),
            "t_end": body["death_t"]}


# --------------------------------------------------------------------------
# Match runner — segments from an ordered launch log (replayable)
# --------------------------------------------------------------------------
def default_match_spec():
    """Arc default 1v1: simultaneous launch at t=0, mirrored positions.
    Launch velocities are mostly tangential (clockwise, the direction the
    tip-drive rolls for spin_dir=+1) with an inward bias — a real rip sends
    the top circling the dish, not sliding straight at the middle."""
    return {
        "seed": 0,
        "t_max": 300.0,  # long enough for stamina losses to resolve naturally
        "launches": [
            {"player": "P1", "t": 0.0, "x": -90.0, "y": 30.0, "vx": 150.0, "vy": 420.0,
             "spin_rpm": 3000.0, "spin_dir": 1.0},
            {"player": "P2", "t": 0.0, "x": 90.0, "y": -30.0, "vx": -150.0, "vy": -420.0,
             "spin_rpm": 3000.0, "spin_dir": 1.0},
        ],
    }


def run_match(top_paths, match_spec=None, params=None, out_path=None,
              stream_path=None, stream_interval_s=battle.STREAM_INTERVAL_S):
    """top_paths: {"P1": path, "P2": path} — explicit, required, no defaults.
    Returns {"result": ..., "trajectory": ...}; the match is reproducible from
    (top designs + launch log + seed): re-running the same inputs replays it.

    stream_path, if given, is passed straight through to
    battle.simulate_battle() so a renderer can follow the match live — see
    that function's docstring. decide_result below still needs the complete
    trajectory (simultaneous-death tie-break), so streaming only affects when
    the battle *animation* becomes visible, not when the result is decided.
    """
    if params is None:
        params = load_params(os.path.join(SIM_DIR, "params.py"))
    spec_ = match_spec or default_match_spec()

    players = [l["player"] for l in spec_["launches"]]
    for p in set(players):
        if p not in top_paths:
            raise LoadError(f"launch log names player {p!r} but no design path "
                            f"was provided for them")

    props = {p: load_top(top_paths[p]) for p in sorted(set(players))}

    body_specs = [{"id": l["player"], "props": props[l["player"]], "launch": l}
                  for l in spec_["launches"]]
    traj = battle.simulate_battle(body_specs, params, t_max=spec_.get("t_max"),
                                  stream_path=stream_path,
                                  stream_interval_s=stream_interval_s)

    spin_topple_rad = params.SPIN_TOPPLE_RPM * 2.0 * math.pi / 60.0
    r_out = getattr(params, "R_OUT_MM", 110.0)
    result = decide_result(traj, r_out, spin_topple_rad)

    match = {
        "spec": spec_,
        "tops": {p: props[p].get("name", p) for p in props},
        "result": result,
        "trajectory": traj,
    }
    if out_path:
        with open(out_path, "w") as f:
            json.dump(match, f)
        print(f"match: wrote {out_path}")
    return match


def main():
    parser = argparse.ArgumentParser(description="Run a local 1v1 match (BYO designs)")
    parser.add_argument("--top", action="append", default=[],
                        metavar="PLAYER=PATH",
                        help="explicit design path per player, e.g. P1=/path/to/combo")
    parser.add_argument("--spec", default=None, help="match spec JSON (launch log)")
    parser.add_argument("--params", default=os.path.join(SIM_DIR, "params.py"))
    parser.add_argument("--tuning", default=None,
                        help="tuning config JSON overriding params constants "
                             "(catalog: python sim/tuning.py --spec)")
    parser.add_argument("--out", default="match.json")
    args = parser.parse_args()

    top_paths = {}
    for kv in args.top:
        if "=" not in kv:
            print(f"ERROR: --top expects PLAYER=PATH, got {kv!r}", file=sys.stderr)
            sys.exit(1)
        k, v = kv.split("=", 1)
        top_paths[k] = v

    spec_ = None
    if args.spec:
        with open(args.spec) as f:
            spec_ = json.load(f)

    params = load_params(args.params)
    if args.tuning:
        tuning_spec = importlib.util.spec_from_file_location(
            "tuning", os.path.join(SIM_DIR, "tuning.py"))
        tuning = importlib.util.module_from_spec(tuning_spec)
        tuning_spec.loader.exec_module(tuning)
        applied = tuning.apply_tuning(params, tuning.load_tuning_file(args.tuning))
        print(f"tuning: {len(applied)} overrides from {args.tuning}")

    try:
        match = run_match(top_paths, spec_, params, out_path=args.out)
    except LoadError as e:
        print(f"ERROR: {e}", file=sys.stderr)
        sys.exit(1)

    r = match["result"]
    print(f"result   : {r['result']}")
    if r["winner"]:
        print(f"winner   : {r['winner']} ({match['tops'][r['winner']]})")
        print(f"loser    : {r['loser']} ({match['tops'][r['loser']]}) by {r['cause']}"
              + (" [tie-break]" if r["tie_break"] else ""))
        print(f"t_end    : {r['t_end']:.2f}s")


if __name__ == "__main__":
    main()
