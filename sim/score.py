"""sim/score.py — score trajectory.json against 5 feels-real criteria

Usage:
    python sim/score.py [--traj trajectory.json] [--props props.json] [--params sim/params.py]

Exits 0 iff all 5 criteria pass.
"""
import sys
import os
import json
import math
import argparse
import importlib.util


def load_params(params_path="sim/params.py"):
    spec = importlib.util.spec_from_file_location("params", params_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# --------------------------------------------------------------------------
# Zombie anti-gaming self-test (runs BEFORE criteria 1-5)
# --------------------------------------------------------------------------
def _zombie_self_test(spin_0):
    """Construct a degenerate zombie trajectory and verify it fails the right criteria."""
    # Fake 300s of data at 0.1s intervals - spin never decays, no movement, no wobble
    steps = []
    for i in range(3001):
        t = round(i * 0.1, 1)
        steps.append({
            "t": t,
            "x": 0.0,
            "y": 0.0,
            "spin": spin_0,
            "lean": 0.01,
            "alive": True,
        })

    zombie_traj = {
        "spin_0": spin_0,
        "alive_duration_s": 300.0,
        "steps": steps,
    }

    c1 = _crit1_orbits(zombie_traj)
    c2 = _crit2_spin_decay(zombie_traj)
    c3 = _crit3_topple(zombie_traj)

    if c1["pass"]:
        print(f"SCORER ERROR: zombie trajectory passed criterion 1", file=sys.stderr)
        sys.exit(2)
    if c2["pass"]:
        print(f"SCORER ERROR: zombie trajectory passed criterion 2", file=sys.stderr)
        sys.exit(2)
    if c3["pass"]:
        print(f"SCORER ERROR: zombie trajectory passed criterion 3", file=sys.stderr)
        sys.exit(2)


# --------------------------------------------------------------------------
# Criterion implementations
# --------------------------------------------------------------------------
def _crit1_orbits(traj):
    alive_steps = [s for s in traj["steps"] if s["alive"]]
    if not alive_steps:
        return {"pass": False, "mean_r": 0.0, "std_r": 0.0}
    rs = [math.sqrt(s["x"] ** 2 + s["y"] ** 2) for s in alive_steps]
    mean_r = sum(rs) / len(rs)
    std_r = math.sqrt(sum((r - mean_r) ** 2 for r in rs) / len(rs))
    passed = mean_r > 8.0 and std_r > 3.0
    return {"pass": passed, "mean_r": mean_r, "std_r": std_r}


def _crit2_spin_decay(traj):
    spin_0 = traj["spin_0"]
    half = spin_0 / 2.0
    t_half = None
    for s in traj["steps"]:
        if s["spin"] <= half:
            t_half = s["t"]
            break
    if t_half is None:
        return {"pass": False, "t_half": None}
    passed = 10.0 <= t_half <= 90.0
    return {"pass": passed, "t_half": t_half}


def _crit3_topple(traj):
    alive_dur = traj.get("alive_duration_s", 300.0)
    t_max = traj.get("params", {}).get("T_MAX", 300.0) if "params" in traj else 300.0
    if alive_dur >= t_max:
        return {"pass": False, "alive_duration_s": alive_dur, "mean_lean_last2s": 0.0}

    # Mean lean in last 2s before death
    death_t = alive_dur
    window_steps = [s for s in traj["steps"] if (death_t - 2.0) <= s["t"] <= death_t]
    if not window_steps:
        window_steps = [traj["steps"][-1]]
    mean_lean = sum(s["lean"] for s in window_steps) / len(window_steps)
    passed = mean_lean > 0.35
    return {"pass": passed, "alive_duration_s": alive_dur, "mean_lean_last2s": mean_lean}


def _run_sub_sim(base_props, base_params, i_spin_scale=1.0, k_drag_scale=1.0,
                 com_height_scale=1.0, k_wobble_scale=1.0):
    """Run a modified simulation inline (no subprocess) and return the trajectory dict."""
    # Import simulate inline to avoid circular issues
    sim_path = os.path.join(os.path.dirname(__file__), "simulate.py")
    spec = importlib.util.spec_from_file_location("simulate", sim_path)
    sim_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sim_mod)

    # Build modified props and params objects
    import types
    mod_props = dict(base_props)
    mod_props["I_spin"] = base_props.get("I_spin", 1.0) * i_spin_scale
    mod_props["com_height_ratio"] = base_props.get("com_height_ratio", 0.25) * com_height_scale

    mod_params = types.SimpleNamespace(**{k: getattr(base_params, k) for k in dir(base_params) if not k.startswith("_")})
    mod_params.K_DRAG = base_params.K_DRAG * k_drag_scale
    mod_params.K_WOBBLE = base_params.K_WOBBLE * k_wobble_scale

    import tempfile, os as _os
    with tempfile.NamedTemporaryFile(mode="w", suffix=".json", delete=False) as tf:
        tmp_out = tf.name

    try:
        traj = sim_mod.simulate(mod_props, mod_params, out_path=tmp_out)
    finally:
        if _os.path.exists(tmp_out):
            _os.unlink(tmp_out)

    return traj


def _crit4_ispin_response(traj, props, params):
    # High I_spin sub-sim: 3x I_spin, K_DRAG scaled by 0.7
    alive_steps = [s for s in traj["steps"] if s["alive"]]
    if not alive_steps:
        mean_r_base = 0.0
    else:
        rs = [math.sqrt(s["x"] ** 2 + s["y"] ** 2) for s in alive_steps]
        mean_r_base = sum(rs) / len(rs)

    sub_traj = _run_sub_sim(props, params, i_spin_scale=3.0, k_drag_scale=0.7)
    sub_alive = [s for s in sub_traj["steps"] if s["alive"]]
    if not sub_alive:
        mean_r_high = 0.0
    else:
        rs_high = [math.sqrt(s["x"] ** 2 + s["y"] ** 2) for s in sub_alive]
        mean_r_high = sum(rs_high) / len(rs_high)

    if mean_r_base == 0:
        return {"pass": False, "r_ratio": None, "mean_r_base": 0.0, "mean_r_high": 0.0}

    r_ratio = mean_r_high / mean_r_base
    passed = mean_r_high < mean_r_base * 0.90
    return {"pass": passed, "r_ratio": r_ratio, "mean_r_base": mean_r_base, "mean_r_high": mean_r_high}


def _crit5_com_stability(traj, props, params):
    t_base = traj.get("alive_duration_s", params.T_MAX)
    com_hr = props.get("com_height_ratio", 0.25)

    # High COM sub-sim: 1.5x com_height_ratio, K_WOBBLE scaled accordingly
    k_wobble_scale = (1.5 * com_hr) / com_hr  # = 1.5
    sub_traj = _run_sub_sim(props, params, com_height_scale=1.5, k_wobble_scale=k_wobble_scale)
    t_high_com = sub_traj.get("alive_duration_s", params.T_MAX)

    topple_ratio = t_high_com / t_base if t_base > 0 else 1.0
    passed = t_high_com < t_base * 0.88
    return {"pass": passed, "topple_ratio": topple_ratio, "t_base": t_base, "t_high_com": t_high_com}


# --------------------------------------------------------------------------
# Main scorer
# --------------------------------------------------------------------------
def score(traj_path="trajectory.json", props_path=None, params_path="sim/params.py"):
    with open(traj_path) as f:
        traj = json.load(f)

    spin_0 = traj["spin_0"]
    name = traj.get("props", {}).get("name", "unknown")

    # Zombie anti-gaming test
    _zombie_self_test(spin_0)

    # Load props and params for sub-simulations
    props = traj.get("props", {})
    if props_path and os.path.exists(props_path):
        with open(props_path) as f:
            props = json.load(f)

    params = load_params(params_path)

    # Run all 5 criteria
    r1 = _crit1_orbits(traj)
    r2 = _crit2_spin_decay(traj)
    r3 = _crit3_topple(traj)
    r4 = _crit4_ispin_response(traj, props, params)
    r5 = _crit5_com_stability(traj, props, params)

    results = [r1, r2, r3, r4, r5]
    n_pass = sum(1 for r in results if r["pass"])

    # Print report
    w = 44
    print(f"\nSCORE REPORT — {name}")
    print("━" * w)

    tag1 = "[PASS]" if r1["pass"] else "[FAIL]"
    print(f"{tag1} 1. Orbits/drifts    mean_r={r1['mean_r']:.1f}mm  std_r={r1['std_r']:.1f}mm")

    tag2 = "[PASS]" if r2["pass"] else "[FAIL]"
    t_half_str = f"{r2['t_half']:.1f}s" if r2["t_half"] is not None else "never"
    print(f"{tag2} 2. Spin decay        t_half={t_half_str}  (need 10-90s)")

    tag3 = "[PASS]" if r3["pass"] else "[FAIL]"
    lean_deg = math.degrees(r3["mean_lean_last2s"])
    print(f"{tag3} 3. Topple            lean_at_death={lean_deg:.1f}°  alive={r3['alive_duration_s']:.1f}s")

    tag4 = "[PASS]" if r4["pass"] else "[FAIL]"
    r_ratio_str = f"{r4['r_ratio']:.2f}" if r4["r_ratio"] is not None else "N/A"
    print(f"{tag4} 4. I_spin response   r_ratio={r_ratio_str}  (high-I_spin orbit tighter)")

    tag5 = "[PASS]" if r5["pass"] else "[FAIL]"
    print(f"{tag5} 5. COM stability     topple_ratio={r5['topple_ratio']:.2f}  (high-COM dies sooner)")

    print("━" * w)
    verdict = "PASS" if n_pass == 5 else f"{n_pass}/5 PASS"
    print(f"RESULT: {verdict}")

    return n_pass == 5


def main():
    parser = argparse.ArgumentParser(description="Score a trajectory against 5 feels-real criteria")
    parser.add_argument("--traj", default="trajectory.json")
    parser.add_argument("--props", default=None)
    parser.add_argument("--params", default="sim/params.py")
    args = parser.parse_args()

    ok = score(args.traj, args.props, args.params)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
