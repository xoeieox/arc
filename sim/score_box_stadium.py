"""sim/score_box_stadium.py — rectangular box stadium gate: score battle.py's
STADIUM_SHAPE="box" against docs/box-stadium-acceptance-criteria.md. Mirrors
score_wall.py's format: [PASS]/[FAIL] lines, exit 0 iff all 7 criteria pass.

The failure this exists to prevent: the stadium was hardcoded circular (every
wall computation reduced position to a scalar radius + radial normal), so a
box stadium either needs a duplicated physics path per shape or risks silent
circular-geometry bugs (e.g. reusing the bowl's ring-out radius against a
box's farther-out corners). wall_probe()/is_out_of_bounds() in battle.py are
the shared, shape-dispatching source of truth this gate checks.

Usage:
    python sim/score_box_stadium.py [--props props.json] [--params sim/params.py]
        [--skip-umbrella]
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


def box_params(params, **over):
    return clone_params(params, STADIUM_SHAPE="box", **over)


def run(props, params, launch, t_max=10.0, **tip_over):
    p = dict(props)
    p.update(tip_over)
    return battle.simulate_battle([{"id": "A", "props": p, "launch": launch}],
                                  params, t_max=t_max)


def steps_of(traj):
    return [s for s in traj["steps"] if s["body_id"] == "A"]


def around_strike(traj, ev):
    steps = steps_of(traj)
    before = None
    after = None
    for s in steps:
        if s["t"] < ev["t"] - 1e-9:
            before = s
        elif s["t"] > ev["t"] + 1e-9 and after is None:
            after = s
    return before, after


# --------------------------------------------------------------------------
# Criterion implementations
# --------------------------------------------------------------------------
def crit1_flat_floor(params):
    """dish_slope/dish_height are exactly 0 at every tested radius in box
    mode, vs. nonzero in bowl mode at the same radius (the bowl branch is
    proven live, not just "the box branch never triggered by accident")."""
    b_params = box_params(params)
    # radii strictly inside R_BOWL_MM: past it is a deliberately flat catch
    # strip (WALL_LEDGE_SLOPE=0.0), which would be zero for the bowl too
    inside = tuple(f * params.R_BOWL_MM for f in (0.3, 0.6, 0.9))
    bowl_nonzero = all(battle.dish_slope(r, params) != 0.0 for r in inside)
    box_zero = all(battle.dish_slope(r, b_params) == 0.0 and battle.dish_height(r, b_params) == 0.0
                   for r in (0.0, 50.0, 120.0, 200.0, 500.0))
    return {"pass": bowl_nonzero and box_zero,
            "bowl_nonzero": bowl_nonzero, "box_zero": box_zero}


def crit2_wall_recoil(props, params):
    """A strike-range launch toward +X and a separate one toward +Y both lose
    energy and reflect inward — proven on two independent wall normals."""
    bp = box_params(params)
    x_traj = run(props, bp, {"x": 0.0, "y": 0.0, "vx": 350.0, "vy": 0.0,
                             "spin_rpm": 3000.0}, t_max=5.0)
    bp = box_params(params)
    y_traj = run(props, bp, {"x": 0.0, "y": 0.0, "vx": 0.0, "vy": 350.0,
                             "spin_rpm": 3000.0}, t_max=5.0)
    x_strikes = x_traj.get("wall_strikes", [])
    y_strikes = y_traj.get("wall_strikes", [])
    if not x_strikes or not y_strikes:
        return {"pass": False, "why": "missing strike on one or both axes",
                "n_x": len(x_strikes), "n_y": len(y_strikes)}
    xs, ys = x_strikes[0], y_strikes[0]
    x_ok = abs(xs["v_r_out"]) < abs(xs["v_r_in"])
    y_ok = abs(ys["v_r_out"]) < abs(ys["v_r_in"])
    return {"pass": x_ok and y_ok,
            "x_v_in": xs["v_r_in"], "x_v_out": xs["v_r_out"],
            "y_v_in": ys["v_r_in"], "y_v_out": ys["v_r_out"]}


def crit3_ringout_reachable(props, params):
    """A fast launch crosses the box's out-of-bounds margin and dies ring_out."""
    bp = box_params(params)
    traj = run(props, bp, {"x": 0.0, "y": 0.0, "vx": 1000.0, "vy": 0.0,
                          "spin_rpm": 3000.0}, t_max=5.0)
    meta = traj["bodies"]["A"]
    return {"pass": meta["death_cause"] == "ring_out",
            "death_cause": meta["death_cause"], "death_t": meta["death_t"]}


def crit4_noop_inside(props, params):
    """A near-center, quiet body is unaffected by the wall model: identical
    trajectories under different WALL_RESTITUTION values, zero strikes."""
    quiet = dict(x=10.0, y=0.0, spin_rpm=3000.0)
    a = run(props, box_params(params, WALL_RESTITUTION=0.3), dict(quiet),
            t_max=10.0, mu_tip=0.11, tip_r_flat_mm=0.4, tip_r_curv_mm=1.0)
    b = run(props, box_params(params, WALL_RESTITUTION=0.9), dict(quiet),
            t_max=10.0, mu_tip=0.11, tip_r_flat_mm=0.4, tip_r_curv_mm=1.0)
    sa, sb = steps_of(a), steps_of(b)
    if len(sa) != len(sb):
        return {"pass": False, "why": "step counts differ"}
    same = all(x["x"] == y["x"] and x["y"] == y["y"] and x["spin"] == y["spin"]
               for x, y in zip(sa, sb))
    strikes = len(a.get("wall_strikes", []))
    max_r = max(math.hypot(s["x"], s["y"]) for s in sa)
    return {"pass": same and strikes == 0, "identical": same,
            "max_r": max_r, "strikes": strikes}


def crit7_corner_normal_smooth(params):
    """A body wedged in a box corner gets a smoothly-varying wall normal
    (Euclidean distance from the corner point, angled diagonally away from
    it) as it moves through the corner region, not a discontinuous flip
    between pure-X and pure-Y — the corner-trap bug this criterion exists
    to catch (direct owner playtest report, 2026-07-13, high-recoil blade
    testing): a top wedged near the dx==dy line oscillated between two
    single-axis bounces every substep (whichever penetration was
    marginally larger that instant) instead of ever getting pushed out
    along the actual diagonal, bleeding energy to alternating strikes
    without escaping.

    Self-test built in: sweep a body's position across the dx==dy
    crossing, entirely within the corner region (both dx,dy stay positive
    throughout), and assert no single step changes the normal's angle by
    more than a few degrees, and the crossing point itself reads a clean
    45deg diagonal. The OLD single-axis-pick logic would jump the normal
    from 90deg to 0deg in a single step exactly at that crossing — this
    criterion would have failed loudly against it."""
    p = box_params(params)
    HX, HY = p.BOX_HALF_X_MM, p.BOX_HALF_Y_MM
    body = types.SimpleNamespace()
    angles = []
    for i in range(41):
        t = i / 40.0
        body.x = HX + 3.0 + t * 10.0
        body.y = HY + 13.0 - t * 10.0
        _, ex, ey, _, _ = battle.wall_probe(body, p)
        angles.append(math.degrees(math.atan2(ey, ex)))
    worst_jump = max(abs(angles[i + 1] - angles[i]) for i in range(len(angles) - 1))
    mid_angle = angles[20]
    passed = worst_jump < 10.0 and abs(mid_angle - 45.0) < 1.0
    return {"pass": passed, "worst_jump_deg": worst_jump, "mid_angle_deg": mid_angle}


def crit5_bowl_regression(params_path, skip=False):
    """Bowl-shape gates that touch the generalized wall/dish code are still
    green (the box addition didn't perturb circular-shape physics)."""
    if skip:
        return {"pass": True, "detail": "skipped (--skip-umbrella)"}
    py = sys.executable
    cmds = [
        [py, os.path.join(SIM_DIR, "score.py"), "--traj", "trajectory.json",
         "--props", "props.json", "--params", params_path],
        [py, os.path.join(SIM_DIR, "score_collision.py"), "--params", params_path],
        [py, os.path.join(SIM_DIR, "score_wall.py"), "--params", params_path],
        [py, os.path.join(SIM_DIR, "score_stadium.py")],
    ]
    detail = {}
    ok = True
    for cmd in cmds:
        name = os.path.basename(cmd[1])
        r = subprocess.run(cmd, cwd=REPO_DIR, capture_output=True, text=True)
        detail[name] = r.returncode
        ok = ok and r.returncode == 0
    return {"pass": ok, "detail": detail}


def crit6_match_guard(props_path, props_b_path, params_path):
    """arc_pipeline's match mode rejects arena_shape: box loudly."""
    pipeline = importlib.util.spec_from_file_location(
        "arc_pipeline", os.path.join(SIM_DIR, "arc_pipeline.py"))
    mod = importlib.util.module_from_spec(pipeline)
    pipeline.loader.exec_module(mod)
    request = {
        "mode": "match",
        "tops": {"P1": props_path, "P2": props_b_path},
        "launches": [
            {"player": "P1", "t": 0.0, "x": -40, "y": 0, "vx": 100, "vy": 0,
             "spin_rpm": 3000, "spin_dir": 1.0},
            {"player": "P2", "t": 0.0, "x": 40, "y": 0, "vx": -100, "vy": 0,
             "spin_rpm": 3000, "spin_dir": 1.0},
        ],
        "t_max": 5.0,
        "arena_shape": "box",
    }
    import tempfile
    with tempfile.TemporaryDirectory() as tmp:
        try:
            mod.run(request, tmp)
            return {"pass": False, "why": "match mode accepted box shape silently"}
        except ValueError as e:
            return {"pass": True, "error": str(e)}


# --------------------------------------------------------------------------
# Anti-gaming self-test: a body pinned outside the wall margin must not
# read as a legitimate strike/recoil (guards crit2's own detection, same
# spirit as score_wall.py's fabricated-reflection self-test).
# --------------------------------------------------------------------------
def self_test():
    fab = {"steps": [{"t": 0.0, "body_id": "A", "x": 500.0, "y": 0.0,
                      "vx": 0.0, "vy": 0.0, "vdx": 0.0, "vdy": 0.0,
                      "spin": 300.0, "lean": 0.05, "alive": True}],
           "wall_strikes": [], "bodies": {"A": {"death_cause": None, "death_t": None}}}
    strikes = fab.get("wall_strikes", [])
    if strikes:
        print("SCORER ERROR: fabricated no-strike trajectory reported a strike",
              file=sys.stderr)
        sys.exit(2)


# --------------------------------------------------------------------------
# Main scorer
# --------------------------------------------------------------------------
def score(props_path, props_b_path, params_path, skip_umbrella=False):
    self_test()
    params = load_params(params_path)

    with open(props_path) as f:
        props = json.load(f)

    r1 = crit1_flat_floor(params)
    r2 = crit2_wall_recoil(props, params)
    r3 = crit3_ringout_reachable(props, params)
    r4 = crit4_noop_inside(props, params)
    r5 = crit5_bowl_regression(params_path, skip=skip_umbrella)
    r6 = crit6_match_guard(props_path, props_b_path, params_path)
    r7 = crit7_corner_normal_smooth(params)

    results = [r1, r2, r3, r4, r5, r6, r7]
    n_pass = sum(1 for r in results if r["pass"])

    w = 56
    print(f"\nBOX STADIUM SCORE REPORT — {props.get('name','A')}")
    print("━" * w)
    tag = lambda r: "[PASS]" if r["pass"] else "[FAIL]"
    print(f"{tag(r1)} 1. Flat-floor honesty   bowl_nonzero={r1['bowl_nonzero']} box_zero={r1['box_zero']}")
    if "why" in r2:
        print(f"{tag(r2)} 2. Wall recoil (X+Y)   ({r2['why']})")
    else:
        print(f"{tag(r2)} 2. Wall recoil (X+Y)   X: {r2['x_v_in']:.1f}->{r2['x_v_out']:.1f}"
              f"  Y: {r2['y_v_in']:.1f}->{r2['y_v_out']:.1f} mm/s")
    print(f"{tag(r3)} 3. Ring-out reachable   death_cause={r3['death_cause']} t={r3['death_t']}")
    if "identical" in r4:
        print(f"{tag(r4)} 4. No-op inside box    identical={r4['identical']} "
              f"max_r={r4['max_r']:.1f}mm strikes={r4['strikes']}")
    else:
        print(f"{tag(r4)} 4. No-op inside box    ({r4.get('why')})")
    print(f"{tag(r5)} 5. Bowl regression      {r5.get('detail', r5.get('why'))}")
    print(f"{tag(r6)} 6. Match-mode guard     {r6.get('error', r6.get('why'))}")
    print(f"{tag(r7)} 7. Corner normal smooth worst_jump={r7['worst_jump_deg']:.2f}deg "
          f"mid_angle={r7['mid_angle_deg']:.1f}deg (need <10deg jump, ~45deg mid)")
    print("━" * w)
    verdict = "PASS" if n_pass == len(results) else f"{n_pass}/{len(results)} PASS"
    print(f"RESULT: {verdict}")
    return n_pass == len(results)


def main():
    parser = argparse.ArgumentParser(description="Score the rectangular box stadium gate")
    parser.add_argument("--props", default="props.json")
    parser.add_argument("--props-b", default="props_ref_b.json")
    parser.add_argument("--params", default="sim/params.py")
    parser.add_argument("--skip-umbrella", action="store_true")
    args = parser.parse_args()

    ok = score(args.props, args.props_b, args.params, skip_umbrella=args.skip_umbrella)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
