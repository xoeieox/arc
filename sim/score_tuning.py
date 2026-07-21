"""sim/score_tuning.py — physics-tuning gate: score sim/tuning.py's override
surface against docs/tuning-acceptance-criteria.md. Mirrors score.py's format:
[PASS]/[FAIL] lines, exit 0 iff all 5 criteria pass.

The failure this exists to prevent: a settings panel that LOOKS like it tunes
the sim but doesn't — sliders wired to nothing (an override that never reaches
battle.py), silent typo'd config keys, a "default" config that isn't actually
the shipped physics, or exposure of solver-stability knobs whose misuse reads
as physics changes. The two effect criteria are the owner's motivating
complaints, encoded directionally: more restitution must land measurably
harder recoil, and less tip damping must keep a driven top travelling.

Anti-gaming self-tests run FIRST: the effect detectors must NOT fire on two
identical-config runs (determinism guard), and the catalog checker must flag
a poisoned spec entry (a blocklisted solver constant smuggled in).

Usage:
    python sim/score_tuning.py [--props-a props.json] [--props-b props_ref_b.json]
"""
import sys
import os
import json
import math
import argparse
import importlib.util

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SIM_DIR)


def _load(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(SIM_DIR, f"{name}.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


battle = _load("battle")
tuning = _load("tuning")


def fresh_params(overrides=None):
    p = tuning.load_params()
    tuning.apply_tuning(p, overrides or {})
    return p


def run_pair(props_a, props_b, params, t_max=12.0):
    scen = battle.default_scenario()
    props_by_id = {"A": props_a, "B": props_b}
    specs = [{"id": l["id"], "props": props_by_id[l["id"]], "launch": l}
             for l in scen["launches"]]
    return battle.simulate_battle(specs, params, t_max=t_max)


def run_solo(props, params, t_max=12.0):
    # Tangential pop (Phase B, 2026-07-19): the glide dials preserve launch
    # momentum, so the probe launch must carry some — a quiet drop gave the
    # damping dials nothing to act on (measured 45 vs 48mm, under the 1.10x
    # authority floor, purely because the scenario was momentum-free).
    launch = {"x": 25.0, "y": 0.0, "vx": 0.0, "vy": 250.0,
              "spin_rpm": 4000.0, "spin_dir": 1.0}
    return battle.simulate_battle([{"id": "A", "props": props, "launch": launch}],
                                  params, t_max=t_max)


def steps_of(traj, bid):
    return [s for s in traj["steps"] if s["body_id"] == bid]


def first_collision_kick(traj):
    """Sum over both bodies of |velocity change| across the first collision
    event — the emitted-step measure of how hard the hit landed."""
    evs = traj.get("collisions", [])
    if not evs:
        return None
    t_ev = evs[0]["t"]
    kick = 0.0
    for bid in traj["bodies"]:
        ss = steps_of(traj, bid)
        before = None
        after = None
        for s in ss:
            if s["t"] < t_ev - 1e-9:
                before = s
            elif s["t"] > t_ev + 1e-9 and after is None:
                after = s
        if before is None or after is None:
            return None
        kick += math.hypot(after["vx"] - before["vx"], after["vy"] - before["vy"])
    return kick


def path_length(traj, bid="A", t_lo=0.0, t_hi=1e9):
    ss = [s for s in steps_of(traj, bid) if t_lo <= s["t"] <= t_hi]
    return sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"])
               for a, b in zip(ss, ss[1:]))


def steps_identical(traj_a, traj_b):
    sa, sb = traj_a["steps"], traj_b["steps"]
    if len(sa) != len(sb):
        return False
    return all(a["x"] == b["x"] and a["y"] == b["y"] and a["spin"] == b["spin"]
               and a["lean"] == b["lean"] for a, b in zip(sa, sb))


# --------------------------------------------------------------------------
# Criterion implementations
# --------------------------------------------------------------------------
MUST_EXPOSE = {
    # the panel is pointless without these on it
    "E_RESTITUTION", "K_LOBE_SPIN", "K_LOBE_REST", "K_IMP_DAMP",
    "K_STEAL_LEVER_MM", "MU_CONTACT",
    "A_PATCH_MAX_MM", "MU_TIP_SCALE", "MU_TIP_DEFAULT",
    "WALL_RESTITUTION", "WALL_SPIN_SCRUB",
    "BOWL_WALL_SLOPE", "K_GRV_DAMP",
    "SPIN_TOPPLE_RPM", "K_WOBBLE",
}


def crit1_catalog(spec_payload, params_mod, specs=None):
    """Catalog integrity: every entry names a real numeric params constant,
    default in [min,max], non-empty description, known group, no solver/
    frozen-model constant exposed, and the must-expose set is covered."""
    specs = specs if specs is not None else spec_payload["params"]
    names = {s["name"] for s in specs}
    problems = []
    for s in specs:
        if not hasattr(params_mod, s["name"]):
            problems.append(f"{s['name']}: not in params.py")
            continue
        if not isinstance(getattr(params_mod, s["name"]), (int, float)):
            problems.append(f"{s['name']}: not numeric in params.py")
        if not (s["min"] <= s["default"] <= s["max"]):
            problems.append(f"{s['name']}: default {s['default']} outside "
                            f"[{s['min']}, {s['max']}]")
        if not str(s.get("desc", "")).strip():
            problems.append(f"{s['name']}: empty description")
        if s["group"] not in spec_payload["groups"]:
            problems.append(f"{s['name']}: unknown group {s['group']!r}")
        if s["name"] in tuning.BLOCKLIST:
            problems.append(f"{s['name']}: blocklisted (solver/frozen-model "
                            f"constant exposed as physics)")
    missing = MUST_EXPOSE - names
    if missing:
        problems.append(f"must-expose params absent: {sorted(missing)}")
    return {"pass": not problems, "n_params": len(specs),
            "problems": problems[:6]}


def crit2_identity(base, empty_over, snapshot_over):
    """Defaults are untouched: an empty override AND a full snapshot of the
    defaults (what the panel saves as a config) both reproduce the baseline
    trajectory bit-for-bit."""
    same_empty = steps_identical(base, empty_over)
    same_snap = steps_identical(base, snapshot_over)
    return {"pass": same_empty and same_snap,
            "empty_identical": same_empty, "snapshot_identical": same_snap}


def crit3_recoil_authority(base, hot):
    """The recoil dials genuinely reach the collision: raising restitution +
    gear-tooth gain and dropping knockback decay lands a strictly harder
    first-collision kick than the defaults."""
    k_base = first_collision_kick(base)
    k_hot = first_collision_kick(hot)
    if k_base is None or k_hot is None:
        return {"pass": False, "why": "no collision in one of the runs"}
    return {"pass": k_hot > k_base * 1.10, "kick_default": k_base,
            "kick_tuned": k_hot,
            "gain": k_hot / k_base if k_base > 0 else float("inf")}


def crit4_movement_authority(base, glide):
    """The movement dials genuinely reach the tip drive: dropping rolling
    resistance + raising drive gain makes a solo top travel strictly farther,
    including late in life (it keeps moving instead of parking)."""
    d_base = path_length(base)
    d_glide = path_length(glide)
    late_base = path_length(base, t_lo=6.0)
    late_glide = path_length(glide, t_lo=6.0)
    return {"pass": d_glide > d_base * 1.10 and late_glide > late_base,
            "dist_default": d_base, "dist_tuned": d_glide,
            "late_default": late_base, "late_tuned": late_glide}


def crit5_loud_contract(props_a, props_b):
    """Bad configs fail loudly (unknown key, non-number, non-finite, broken
    geometry), and a config round-tripped through a file replays the inline
    result exactly."""
    bad_cases = [
        ({"NOT_A_PARAM": 1.0}, "unknown key"),
        ({"E_RESTITUTION": "high"}, "non-number"),
        ({"E_RESTITUTION": float("nan")}, "non-finite"),
        ({"R_OUT_MM": 100.0, "R_BOWL_MM": 150.0}, "R_OUT <= R_BOWL"),
    ]
    silent = []
    for over, label in bad_cases:
        try:
            tuning.apply_tuning(tuning.load_params(), over)
            silent.append(label)
        except ValueError:
            pass

    # Persisted overlays (the panel's autosaved _active.json, shared configs)
    # legitimately drift when a dial is retired — drop_unknown=True must DROP an
    # unknown/retired name (not raise) while still applying valid keys, and bad
    # VALUES must still raise even in lenient mode. Guards the game-launch path
    # so a stale config can't brick it (see the K_TIP_BITE regression).
    lenient = tuning.apply_tuning(tuning.load_params(),
                                  {"NOT_A_PARAM": 1.0, "E_RESTITUTION": 0.9},
                                  drop_unknown=True)
    lenient_ok = lenient == {"E_RESTITUTION": 0.9}
    try:
        tuning.apply_tuning(tuning.load_params(),
                            {"E_RESTITUTION": float("nan")}, drop_unknown=True)
        lenient_ok = False   # a non-finite value must raise even when lenient
    except ValueError:
        pass

    over = {"E_RESTITUTION": 0.9, "K_GRV_DAMP": 0.05, "WALL_RESTITUTION": 0.8}
    import tempfile
    with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as f:
        json.dump({"format": tuning.SPEC_FORMAT, "name": "gate-roundtrip",
                   "tuning": over}, f)
        cfg_path = f.name
    try:
        t_inline = run_pair(props_a, props_b, fresh_params(over), t_max=8.0)
        t_file = run_pair(props_a, props_b,
                          fresh_params(tuning.load_tuning_file(cfg_path)), t_max=8.0)
    finally:
        os.unlink(cfg_path)
    roundtrip = steps_identical(t_inline, t_file)
    return {"pass": not silent and roundtrip and lenient_ok,
            "silent_failures": silent, "roundtrip_identical": roundtrip,
            "lenient_drop_ok": lenient_ok}


# --------------------------------------------------------------------------
# Anti-gaming self-tests
# --------------------------------------------------------------------------
def self_tests(props_a, props_b):
    # Determinism guard: the effect detectors must not fire between two runs
    # of the SAME config — otherwise "tuned beats default" could be noise.
    params = fresh_params()
    a = run_pair(props_a, props_b, params, t_max=8.0)
    b = run_pair(props_a, props_b, fresh_params(), t_max=8.0)
    if crit3_recoil_authority(a, b)["pass"]:
        print("SCORER ERROR: recoil detector fired on identical configs",
              file=sys.stderr)
        sys.exit(2)
    s_a = run_solo(props_a, fresh_params(), t_max=8.0)
    s_b = run_solo(props_a, fresh_params(), t_max=8.0)
    if crit4_movement_authority(s_a, s_b)["pass"]:
        print("SCORER ERROR: movement detector fired on identical configs",
              file=sys.stderr)
        sys.exit(2)

    # Catalog checker must flag a poisoned entry (blocklisted constant).
    payload = tuning.spec_payload()
    poisoned = payload["params"] + [{
        "name": "DT_SUB", "group": payload["groups"][0], "min": 0.0, "max": 1.0,
        "default": 0.004, "step": 0.01, "desc": "smuggled solver knob"}]
    if crit1_catalog(payload, tuning.load_params(), specs=poisoned)["pass"]:
        print("SCORER ERROR: catalog checker accepted a blocklisted constant",
              file=sys.stderr)
        sys.exit(2)


# --------------------------------------------------------------------------
# Main scorer
# --------------------------------------------------------------------------
RECOIL_CONFIG = {"E_RESTITUTION": 0.95, "K_LOBE_SPIN": 0.012, "K_IMP_DAMP": 0.1}
# Phase B (2026-07-19): the glide levers are the physical ones now — a
# slicker floor (MU_TIP_SCALE, the global tip-x-floor friction pair) and
# less aero drag. Measured: mu x0.5 alone takes the probe launch 405 ->
# 700mm with 3.4x the late-life travel — "flat tips should travel without
# decelerating" is literally the slick-floor dial, the exact complaint the
# tuning surface was built for. (The retired K_TIP_DAMP/K_TIP_DRIVE pair
# died with the drive channel.)
GLIDE_CONFIG = {"MU_TIP_SCALE": 0.5, "K_DRAG_RESID": 3.0e-4}


def score(props_a_path, props_b_path):
    with open(props_a_path) as f:
        props_a = json.load(f)
    with open(props_b_path) as f:
        props_b = json.load(f)

    self_tests(props_a, props_b)

    payload = tuning.spec_payload()
    r1 = crit1_catalog(payload, tuning.load_params())

    base_pair = run_pair(props_a, props_b, fresh_params())
    empty_pair = run_pair(props_a, props_b, fresh_params({}))
    snapshot = {s["name"]: s["default"] for s in payload["params"]}
    snap_pair = run_pair(props_a, props_b, fresh_params(snapshot))
    r2 = crit2_identity(base_pair, empty_pair, snap_pair)

    hot_pair = run_pair(props_a, props_b, fresh_params(RECOIL_CONFIG))
    r3 = crit3_recoil_authority(base_pair, hot_pair)

    base_solo = run_solo(props_a, fresh_params())
    glide_solo = run_solo(props_a, fresh_params(GLIDE_CONFIG))
    r4 = crit4_movement_authority(base_solo, glide_solo)

    r5 = crit5_loud_contract(props_a, props_b)

    results = [r1, r2, r3, r4, r5]
    n_pass = sum(1 for r in results if r["pass"])

    w = 56
    print(f"\nTUNING SCORE REPORT")
    print("━" * w)
    tag = lambda r: "[PASS]" if r["pass"] else "[FAIL]"
    print(f"{tag(r1)} 1. Catalog integrity  {r1['n_params']} params exposed"
          + (f"  problems={r1['problems']}" if r1["problems"] else ""))
    print(f"{tag(r2)} 2. Default identity   empty={r2['empty_identical']} "
          f"snapshot={r2['snapshot_identical']}")
    if "kick_default" in r3:
        print(f"{tag(r3)} 3. Recoil authority   first-hit kick "
              f"{r3['kick_default']:.1f} -> {r3['kick_tuned']:.1f} mm/s "
              f"(x{r3['gain']:.2f}, floor x1.10)")
    else:
        print(f"{tag(r3)} 3. Recoil authority   ({r3.get('why')})")
    print(f"{tag(r4)} 4. Movement authority travel {r4['dist_default']:.0f} -> "
          f"{r4['dist_tuned']:.0f} mm (floor x1.10); late-life "
          f"{r4['late_default']:.0f} -> {r4['late_tuned']:.0f} mm")
    print(f"{tag(r5)} 5. Loud contract      silent={r5['silent_failures']} "
          f"file-roundtrip={r5['roundtrip_identical']}")
    print("━" * w)
    verdict = "PASS" if n_pass == 5 else f"{n_pass}/5 PASS"
    print(f"RESULT: {verdict}")
    return n_pass == 5


def main():
    parser = argparse.ArgumentParser(description="Score the physics-tuning gate")
    parser.add_argument("--props-a", default="props.json")
    parser.add_argument("--props-b", default="props_ref_b.json")
    args = parser.parse_args()
    ok = score(args.props_a, args.props_b)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
