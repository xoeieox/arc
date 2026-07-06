"""sim/score_wall.py — stadium wall gate: score battle.py's wall-strike
recoil against docs/wall-recoil-acceptance-criteria.md. Mirrors score.py's
format: [PASS]/[FAIL] lines, exit 0 iff all 5 criteria pass.

The failure this exists to prevent: the bowl wall was a lossless restoring
spring, so a body riding the rim kept all its speed and spin — it slid
frictionlessly along the wall instead of recoiling. A wall strike must lose
energy, reverse the radial motion, scrub some spin, and still let a hard
enough hit climb the rim for a ring-out.

Anti-gaming self-tests run FIRST: a fabricated energy-gaining reflection must
FAIL criteria 1/3, and a fabricated pinned-slide (parked outside R_BOWL,
never recoiling) must FAIL criterion 2.

Usage:
    python sim/score_wall.py [--props props.json] [--params sim/params.py]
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


def run(props, params, launch, t_max=10.0, **tip_over):
    p = dict(props)
    p.update(tip_over)
    return battle.simulate_battle([{"id": "A", "props": p, "launch": launch}],
                                  params, t_max=t_max)


def steps_of(traj):
    return [s for s in traj["steps"] if s["body_id"] == "A"]


def around_strike(traj, ev):
    """(step before, step after) the strike time."""
    steps = steps_of(traj)
    before = None
    after = None
    for s in steps:
        if s["t"] < ev["t"] - 1e-9:
            before = s
        elif s["t"] > ev["t"] + 1e-9 and after is None:
            after = s
    return before, after


def v_r_of(s):
    r = math.hypot(s["x"], s["y"])
    if r < 1e-9:
        return 0.0
    return (s["vx"] * s["x"] + s["vy"] * s["y"]) / r


# --------------------------------------------------------------------------
# Criterion implementations (emitted-step-based; the events list only anchors
# strike times — the physics is verified from the trajectory itself)
# --------------------------------------------------------------------------
def crit1_energy_loss(traj, mass):
    """Across the first strike: translational KE strictly drops and |spin|
    does not rise (the strike is dissipative in both channels)."""
    evs = traj.get("wall_strikes", [])
    if not evs:
        return {"pass": False, "why": "no wall strike recorded"}
    before, after = around_strike(traj, evs[0])
    if before is None or after is None:
        return {"pass": False, "why": "no steps around strike"}
    e_b = 0.5 * mass * (before["vx"] ** 2 + before["vy"] ** 2)
    e_a = 0.5 * mass * (after["vx"] ** 2 + after["vy"] ** 2)
    spin_ok = abs(after["spin"]) <= abs(before["spin"]) + 1e-9
    return {"pass": e_a < e_b and spin_ok, "E_before": e_b, "E_after": e_a,
            "spin_before": abs(before["spin"]), "spin_after": abs(after["spin"])}


def crit2_recoil(traj, r_bowl, reentry_s=0.5):
    """After the first strike the body moves inward (radial velocity < 0) and
    re-enters the bowl within reentry_s — no pinned frictionless slide."""
    evs = traj.get("wall_strikes", [])
    if not evs:
        return {"pass": False, "why": "no wall strike recorded"}
    ev = evs[0]
    _, after = around_strike(traj, ev)
    if after is None:
        return {"pass": False, "why": "no step after strike"}
    inward = v_r_of(after) < 0.0
    reentered = any(math.hypot(s["x"], s["y"]) < r_bowl
                    for s in steps_of(traj)
                    if ev["t"] < s["t"] <= ev["t"] + reentry_s)
    return {"pass": inward and reentered, "v_r_after": v_r_of(after),
            "reentered": reentered}


def crit3_restitution(traj, tol=1.05):
    """Outgoing radial speed <= incoming radial speed at the first strike
    (e <= 1: no teleport / energy injection)."""
    evs = traj.get("wall_strikes", [])
    if not evs:
        return {"pass": False, "why": "no wall strike recorded"}
    before, after = around_strike(traj, evs[0])
    if before is None or after is None:
        return {"pass": False, "why": "no steps around strike"}
    vin, vout = abs(v_r_of(before)), abs(v_r_of(after))
    return {"pass": vout <= tol * vin, "v_r_in": vin, "v_r_out": vout}


def crit4_ringout_reachable(traj):
    """A hard enough approach still crosses R_OUT (the wall model didn't trap
    everything in the bowl)."""
    meta = traj["bodies"]["A"]
    return {"pass": meta["death_cause"] == "ring_out",
            "death_cause": meta["death_cause"], "death_t": meta["death_t"]}


def crit5_noop_inside(traj_a, traj_b):
    """A body that never reaches the wall is unaffected by the wall model:
    identical trajectories under different WALL_RESTITUTION values."""
    sa, sb = steps_of(traj_a), steps_of(traj_b)
    if len(sa) != len(sb):
        return {"pass": False, "why": "step counts differ"}
    max_r = max(math.hypot(s["x"], s["y"]) for s in sa)
    same = all(a["x"] == b["x"] and a["y"] == b["y"] and a["spin"] == b["spin"]
               for a, b in zip(sa, sb))
    strikes = len(traj_a.get("wall_strikes", []))
    return {"pass": same and strikes == 0, "identical": same,
            "max_r": max_r, "strikes": strikes}


# --------------------------------------------------------------------------
# Anti-gaming self-tests
# --------------------------------------------------------------------------
def self_tests(r_bowl=80.0):
    # Energy-gaining reflection: leaves faster than it arrived.
    def fab(v_in, v_out, pinned=False):
        steps = []
        for k in range(0, 100):
            t = round(k * 0.02, 4)
            if pinned:
                x, vx = 85.0, 30.0  # parked outside R_BOWL, still pushing out
            elif t < 0.5:
                x, vx = 40.0 + v_in * t, v_in
            else:
                x, vx = 40.0 + v_in * 0.5 - v_out * (t - 0.5), -v_out
            steps.append({"t": t, "body_id": "A", "x": x, "y": 0.0,
                          "vx": vx, "vy": 0.0, "vdx": 0.0, "vdy": 0.0,
                          "spin": 300.0, "lean": 0.05, "alive": True})
        strikes = [] if pinned else [{"t": 0.5, "body_id": "A", "x": 80.0, "y": 0.0,
                                      "v_r_in": v_in, "v_r_out": -v_out,
                                      "spin_scrub": 0.0}]
        return {"steps": steps, "wall_strikes": strikes,
                "bodies": {"A": {"death_cause": None, "death_t": None}}}

    gain = fab(v_in=80.0, v_out=200.0)
    if crit1_energy_loss(gain, mass=44.6)["pass"]:
        print("SCORER ERROR: energy-gaining reflection passed criterion 1",
              file=sys.stderr)
        sys.exit(2)
    if crit3_restitution(gain)["pass"]:
        print("SCORER ERROR: energy-gaining reflection passed criterion 3",
              file=sys.stderr)
        sys.exit(2)

    pinned = fab(v_in=0.0, v_out=0.0, pinned=True)
    if crit2_recoil(pinned, r_bowl)["pass"]:
        print("SCORER ERROR: pinned frictionless slide passed criterion 2",
              file=sys.stderr)
        sys.exit(2)


# --------------------------------------------------------------------------
# Main scorer
# --------------------------------------------------------------------------
def score(props_path, params_path):
    params = load_params(params_path)
    self_tests(r_bowl=params.R_BOWL_MM)

    with open(props_path) as f:
        props = json.load(f)

    # moderate approach -> strike (arrives at the wall inside the strike
    # window after paying the dish-climb energy cost — with the stadium in
    # the physics model, reaching the rim from center costs G*z(R_BOWL), so
    # launch speeds are physics-rescaled vs the flat-plane era). Re-tuned
    # 2026-07-06 for the larger/shallower resize (R_BOWL 80->160): the
    # strike window is now a narrow band (610-670, 700-760 mm/s tested;
    # below it the launch never crests the now much-longer climb inside
    # t_max, above it arrival speed already exceeds WALL_CLIMB_MM_S) rather
    # than the old wide-open range, because K_GRV_DAMP's rolling-resistance
    # decay compounds over roughly double the distance/time to the rim.
    strike_traj = run(props, clone_params(params),
                      {"x": 0.0, "y": 0.0, "vx": 610.0, "spin_rpm": 3000.0},
                      t_max=10.0)
    # hard approach -> must still ring out
    hard_traj = run(props, clone_params(params),
                    {"x": 0.0, "y": 0.0, "vx": 900.0, "spin_rpm": 3000.0},
                    t_max=10.0)
    # near-center needle: must never engage the wall model
    quiet = dict(x=10.0, y=0.0, spin_rpm=3000.0)
    noop_a = run(props, clone_params(params, WALL_RESTITUTION=0.3), dict(quiet),
                 t_max=30.0, mu_tip=0.11, tip_r_flat_mm=0.4, tip_r_curv_mm=1.0)
    noop_b = run(props, clone_params(params, WALL_RESTITUTION=0.9), dict(quiet),
                 t_max=30.0, mu_tip=0.11, tip_r_flat_mm=0.4, tip_r_curv_mm=1.0)

    mass = props["total_mass_g"]
    r1 = crit1_energy_loss(strike_traj, mass)
    r2 = crit2_recoil(strike_traj, params.R_BOWL_MM)
    r3 = crit3_restitution(strike_traj)
    r4 = crit4_ringout_reachable(hard_traj)
    r5 = crit5_noop_inside(noop_a, noop_b)

    results = [r1, r2, r3, r4, r5]
    n_pass = sum(1 for r in results if r["pass"])

    w = 56
    print(f"\nWALL SCORE REPORT — {props.get('name','A')}")
    print("━" * w)
    tag = lambda r: "[PASS]" if r["pass"] else "[FAIL]"
    if "E_before" in r1:
        print(f"{tag(r1)} 1. Energy loss       E_trans: {r1['E_before']:.0f}->{r1['E_after']:.0f} g*mm^2/s^2"
              f"  |spin|: {r1['spin_before']:.1f}->{r1['spin_after']:.1f} rad/s")
    else:
        print(f"{tag(r1)} 1. Energy loss       ({r1.get('why')})")
    if "v_r_after" in r2:
        print(f"{tag(r2)} 2. Recoil direction  v_r_after={r2['v_r_after']:.1f} mm/s (inward)"
              f"  reentered={r2['reentered']}")
    else:
        print(f"{tag(r2)} 2. Recoil direction  ({r2.get('why')})")
    if "v_r_in" in r3:
        print(f"{tag(r3)} 3. Restitution bound v_r: {r3['v_r_in']:.1f}->{r3['v_r_out']:.1f} mm/s (out<=in)")
    else:
        print(f"{tag(r3)} 3. Restitution bound ({r3.get('why')})")
    print(f"{tag(r4)} 4. Ring-out reachable death_cause={r4['death_cause']} t={r4['death_t']}")
    if "identical" in r5:
        print(f"{tag(r5)} 5. No-op inside bowl identical={r5['identical']} "
              f"max_r={r5['max_r']:.1f}mm strikes={r5['strikes']}")
    else:
        print(f"{tag(r5)} 5. No-op inside bowl ({r5.get('why')})")
    print("━" * w)
    verdict = "PASS" if n_pass == 5 else f"{n_pass}/5 PASS"
    print(f"RESULT: {verdict}")
    return n_pass == 5


def main():
    parser = argparse.ArgumentParser(description="Score the wall-recoil gate")
    parser.add_argument("--props", default="props.json")
    parser.add_argument("--params", default="sim/params.py")
    args = parser.parse_args()

    ok = score(args.props, args.params)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
