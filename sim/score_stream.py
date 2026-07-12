"""sim/score_stream.py — streaming battle playback gate: score battle.py's
stream_path/stream_interval_s side-channel against
docs/streaming-acceptance-criteria.md. Mirrors score_solo.py's format:
[PASS]/[FAIL] lines, exit 0 iff all five criteria pass.

The failure this exists to prevent: a growing-timeline feature that only
LOOKS like it streams (one flush at the very end, same as before) is worse
than useless — it adds a new code path and a new file format with none of the
benefit. This gate proves the stream file genuinely grows mid-run, that its
content reconstructs byte-for-byte to the authoritative trajectory, and that
the 14 pre-existing simulate_battle/run_match callers are completely
unaffected by the new optional parameters.

Usage:
    python sim/score_stream.py [--props props.json] [--props-b props_ref_b.json]
        [--params sim/params.py]
"""
import sys
import os
import json
import time
import threading
import tempfile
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
# Shared fixture helpers
# --------------------------------------------------------------------------
def _two_body_specs(props_a, props_b, scen):
    return [{"id": "A", "props": props_a, "launch": scen["launches"][0]},
            {"id": "B", "props": props_b, "launch": scen["launches"][1]}]


def _fast_scenario():
    """A cheap two-body scenario for checks that don't need genuine collision
    load — same launches as battle.default_scenario(), much shorter t_max."""
    scen = dict(battle.default_scenario())
    scen["t_max"] = 3.0
    return scen


def _read_ndjson(path):
    """Every complete line in a stream file, parsed."""
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


# --------------------------------------------------------------------------
# Anti-corruption self-test: every complete (\n-terminated) line in the
# stream file must parse as valid JSON at every point during a run, even
# while a concurrent reader races the writer.
# --------------------------------------------------------------------------
def self_test(props_path, props_b_path, params_path):
    with open(props_path) as f:
        props_a = json.load(f)
    with open(props_b_path) as f:
        props_b = json.load(f)
    params = match_mod.load_params(params_path)
    scen = battle.default_scenario()
    specs = _two_body_specs(props_a, props_b, scen)

    with tempfile.TemporaryDirectory() as tmp:
        stream_path = os.path.join(tmp, "stream.jsonl")
        errors = []

        def _run():
            battle.simulate_battle(specs, params, t_max=scen["t_max"],
                                   stream_path=stream_path, stream_interval_s=0.01)

        th = threading.Thread(target=_run)
        th.start()
        samples = 0
        while th.is_alive():
            if os.path.exists(stream_path):
                with open(stream_path) as f:
                    text = f.read()
                lines = text.split("\n")
                for line in lines[:-1]:  # last element may be an in-flight write
                    line = line.strip()
                    if not line:
                        continue
                    samples += 1
                    try:
                        json.loads(line)
                    except json.JSONDecodeError:
                        errors.append(line)
            time.sleep(0.005)
        th.join()

    if errors:
        print(f"SCORER ERROR: {len(errors)} corrupted stream line(s) read mid-write",
              file=sys.stderr)
        sys.exit(2)
    if samples == 0:
        print("SCORER ERROR: self_test never observed a stream line to check "
              "(polling too coarse, or streaming silently disabled)", file=sys.stderr)
        sys.exit(2)


# --------------------------------------------------------------------------
# Criterion implementations
# --------------------------------------------------------------------------
def crit1_incremental_growth(props_path, props_b_path, params_path):
    """The stream file grows over wall-clock time DURING the run — the
    actual point of the feature — not just once at the end."""
    with open(props_path) as f:
        props_a = json.load(f)
    with open(props_b_path) as f:
        props_b = json.load(f)
    params = match_mod.load_params(params_path)
    scen = battle.default_scenario()
    specs = _two_body_specs(props_a, props_b, scen)

    with tempfile.TemporaryDirectory() as tmp:
        stream_path = os.path.join(tmp, "stream.jsonl")

        def _run():
            battle.simulate_battle(specs, params, t_max=scen["t_max"],
                                   stream_path=stream_path, stream_interval_s=0.05)

        th = threading.Thread(target=_run)
        th.start()
        sizes = []
        while th.is_alive():
            if os.path.exists(stream_path):
                sizes.append(os.path.getsize(stream_path))
            time.sleep(0.02)
        th.join()
        final_size = os.path.getsize(stream_path)

    grew_before_done = any(0 < s < final_size for s in sizes)
    saw_multiple_sizes = len({s for s in sizes if s > 0}) >= 2
    return {"pass": grew_before_done and saw_multiple_sizes,
            "samples": len(sizes), "grew_before_done": grew_before_done,
            "distinct_nonzero_sizes": len({s for s in sizes if s > 0})}


def crit2_content_parity(props_path, props_b_path, params_path):
    """Concatenating all 'batch' lines' steps/collisions/wall_strikes must
    reconstruct byte-for-byte the same content as an authoritative,
    non-streamed run with identical inputs (determinism guarantees this)."""
    with open(props_path) as f:
        props_a = json.load(f)
    with open(props_b_path) as f:
        props_b = json.load(f)
    scen = battle.default_scenario()
    specs_ref = _two_body_specs(props_a, props_b, scen)
    specs_stream = _two_body_specs(props_a, props_b, scen)

    reference = battle.simulate_battle(
        specs_ref, match_mod.load_params(params_path), t_max=scen["t_max"])

    with tempfile.TemporaryDirectory() as tmp:
        stream_path = os.path.join(tmp, "stream.jsonl")
        streamed = battle.simulate_battle(
            specs_stream, match_mod.load_params(params_path), t_max=scen["t_max"],
            stream_path=stream_path, stream_interval_s=0.05)
        records = _read_ndjson(stream_path)

    kinds = [r["kind"] for r in records]
    header_seen = "stream_header" in kinds
    done_seen = kinds[-1] == "done" if kinds else False

    steps, collisions, wall_strikes = [], [], []
    for r in records:
        if r["kind"] == "batch":
            steps.extend(r["steps"])
            collisions.extend(r["collisions"])
            wall_strikes.extend(r["wall_strikes"])

    same_steps = steps == reference["steps"] == streamed["steps"]
    same_collisions = collisions == reference["collisions"] == streamed["collisions"]
    same_ws = wall_strikes == reference["wall_strikes"] == streamed["wall_strikes"]
    ok = header_seen and done_seen and same_steps and same_collisions and same_ws
    return {"pass": ok, "header_seen": header_seen, "done_seen": done_seen,
            "same_steps": same_steps, "same_collisions": same_collisions,
            "same_wall_strikes": same_ws}


def crit3_default_noop(props_path, props_b_path, params_path):
    """stream_path=None (the default, omittable entirely) must be a complete
    no-op: byte-identical return dict, and no new files written — protecting
    all 14 pre-existing call sites."""
    with open(props_path) as f:
        props_a = json.load(f)
    with open(props_b_path) as f:
        props_b = json.load(f)
    scen = _fast_scenario()
    specs_a = _two_body_specs(props_a, props_b, scen)
    specs_b = _two_body_specs(props_a, props_b, scen)
    params_abs = os.path.abspath(params_path)

    with tempfile.TemporaryDirectory() as tmp:
        cwd = os.getcwd()
        os.chdir(tmp)
        try:
            traj_omitted = battle.simulate_battle(
                specs_a, match_mod.load_params(params_abs), t_max=scen["t_max"])
            traj_explicit_none = battle.simulate_battle(
                specs_b, match_mod.load_params(params_abs), t_max=scen["t_max"],
                stream_path=None)
        finally:
            os.chdir(cwd)
        no_new_files = os.listdir(tmp) == []

    identical = traj_omitted == traj_explicit_none
    return {"pass": no_new_files and identical,
            "no_new_files": no_new_files, "identical": identical}


def crit4_graceful_degradation(props_path, props_b_path, params_path):
    """An unwritable/nonexistent stream_path directory must not raise — the
    sim still returns the correct, complete trajectory."""
    with open(props_path) as f:
        props_a = json.load(f)
    with open(props_b_path) as f:
        props_b = json.load(f)
    params = match_mod.load_params(params_path)
    scen = _fast_scenario()
    specs = _two_body_specs(props_a, props_b, scen)

    bad_path = "/nonexistent_dir_xyz_zippy_penguin/stream.jsonl"
    raised = False
    traj = None
    try:
        traj = battle.simulate_battle(specs, params, t_max=scen["t_max"],
                                      stream_path=bad_path)
    except Exception:
        raised = True

    complete = (traj is not None and len(traj.get("steps", [])) > 0
                and set(traj.get("bodies", {}).keys()) == {"A", "B"})
    return {"pass": (not raised) and complete, "raised": raised, "complete": complete}


def crit5_pipeline_integration(props_path, props_b_path):
    """match/solo modes both produce a well-formed stream file ending in
    {"kind":"done"}, and re-running into the same out_dir doesn't leave
    stale/doubled content (the delete-before-run guard)."""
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
    solo_req = {
        "mode": "solo",
        "tops": {"P1": props_path},
        "launches": [{"player": "P1", "t": 0.0, "x": 0.0, "y": 0.0,
                      "aim_deg": 10.0, "power_mm_s": 150.0,
                      "spin_rpm": 5000.0, "spin_dir": 1.0}],
        "t_max": 5.0,
    }

    with tempfile.TemporaryDirectory() as tmp:
        pipeline.run(match_req, tmp)
        match_stream = os.path.join(tmp, "stream_match.jsonl")
        match_exists = os.path.exists(match_stream)
        records1 = _read_ndjson(match_stream) if match_exists else []

        pipeline.run(match_req, tmp)  # second run, same out_dir
        records2 = _read_ndjson(match_stream) if match_exists else []

    with tempfile.TemporaryDirectory() as tmp2:
        pipeline.run(solo_req, tmp2)
        solo_stream = os.path.join(tmp2, "stream_solo.jsonl")
        solo_exists = os.path.exists(solo_stream)
        solo_records = _read_ndjson(solo_stream) if solo_exists else []

    both_done = (bool(records1) and records1[-1]["kind"] == "done"
                and bool(solo_records) and solo_records[-1]["kind"] == "done")
    no_stale_doubling = bool(records2) and len(records2) == len(records1)
    ok = match_exists and solo_exists and both_done and no_stale_doubling
    return {"pass": ok, "match_exists": match_exists, "solo_exists": solo_exists,
            "both_done": both_done, "no_stale_doubling": no_stale_doubling,
            "line_count_run1": len(records1), "line_count_run2": len(records2)}


# --------------------------------------------------------------------------
# Main scorer
# --------------------------------------------------------------------------
def score(props_path, props_b_path, params_path):
    self_test(props_path, props_b_path, params_path)

    r1 = crit1_incremental_growth(props_path, props_b_path, params_path)
    r2 = crit2_content_parity(props_path, props_b_path, params_path)
    r3 = crit3_default_noop(props_path, props_b_path, params_path)
    r4 = crit4_graceful_degradation(props_path, props_b_path, params_path)
    r5 = crit5_pipeline_integration(props_path, props_b_path)

    results = [r1, r2, r3, r4, r5]
    n_pass = sum(1 for r in results if r["pass"])

    w = 56
    print("\nSTREAMING PLAYBACK SCORE REPORT")
    print("━" * w)
    tag = lambda r: "[PASS]" if r["pass"] else "[FAIL]"
    print(f"{tag(r1)} 1. Incremental growth    samples={r1['samples']} "
          f"grew_before_done={r1['grew_before_done']} "
          f"distinct_sizes={r1['distinct_nonzero_sizes']}")
    print(f"{tag(r2)} 2. Content parity        same_steps={r2['same_steps']} "
          f"same_collisions={r2['same_collisions']} "
          f"same_wall_strikes={r2['same_wall_strikes']}")
    print(f"{tag(r3)} 3. Default no-op         no_new_files={r3['no_new_files']} "
          f"identical={r3['identical']}")
    print(f"{tag(r4)} 4. Graceful degradation  raised={r4['raised']} "
          f"complete={r4['complete']}")
    print(f"{tag(r5)} 5. Pipeline integration  both_done={r5['both_done']} "
          f"no_stale_doubling={r5['no_stale_doubling']} "
          f"lines={r5['line_count_run1']}->{r5['line_count_run2']}")
    print("━" * w)
    verdict = "PASS" if n_pass == 5 else f"{n_pass}/5 PASS"
    print(f"RESULT: {verdict}")
    return n_pass == 5


def main():
    parser = argparse.ArgumentParser(description="Score the streaming battle playback gate")
    parser.add_argument("--props", default="props.json")
    parser.add_argument("--props-b", default="props_ref_b.json")
    parser.add_argument("--params", default="sim/params.py")
    args = parser.parse_args()

    ok = score(args.props, args.props_b, args.params)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
