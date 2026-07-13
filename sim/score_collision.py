"""sim/score_collision.py — Unit 2 gate: score a two-body collision against
docs/unit-2-acceptance-criteria.md. Mirrors score.py's report format:
[PASS]/[FAIL] lines, exit 0 iff all 5 criteria pass.

Runs its anti-gaming self-tests FIRST (teleport case, free-energy case) and
aborts loudly with SCORER ERROR if the scorer itself would pass either.

Usage:
    python sim/score_collision.py [--props-a props.json] [--props-b props_ref_b.json]
                                  [--params sim/params.py] [--traj-out battle.json]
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


# --------------------------------------------------------------------------
# Shared helpers
# --------------------------------------------------------------------------
def steps_by_body(traj):
    out = {}
    for s in traj["steps"]:
        out.setdefault(s["body_id"], []).append(s)
    return out


def step_at(steps, t, side):
    """Last step with step.t < t (side='before') or first with step.t > t ('after')."""
    if side == "before":
        prev = None
        for s in steps:
            if s["t"] < t - 1e-9:
                prev = s
            else:
                break
        return prev
    for s in steps:
        if s["t"] > t + 1e-9:
            return s
    return None


def contour_sep(s1, s2, r_env1, r_env2):
    """Surface separation between two emitted steps using r_env contours."""
    dx, dy = s2["x"] - s1["x"], s2["y"] - s1["y"]
    d = math.hypot(dx, dy)
    ang = math.atan2(dy, dx)
    n = len(r_env1)

    def r_at(r_env, rot, world_angle):
        a = (world_angle - rot) % (2.0 * math.pi)
        return r_env[int(a / (2.0 * math.pi) * len(r_env)) % len(r_env)]

    return d - (r_at(r_env1, s1.get("rot", 0.0), ang) + r_at(r_env2, s2.get("rot", 0.0), ang + math.pi))


# --------------------------------------------------------------------------
# Criterion implementations (each returns dict with "pass")
# --------------------------------------------------------------------------
def crit1_momentum(traj, masses):
    """Momentum sanity along the contact normal + no energy created by contact.
    |sum(m_i v_n_i)| after <= 1.05x before, AND the relative normal speed after
    <= 1.05x before (restitution <= 1; catches fabricated free-energy states
    that happen to conserve the momentum sum)."""
    evs = traj["collisions"]
    if not evs:
        return {"pass": False, "why": "no collision event"}
    ev = evs[0]
    nx, ny = ev["nx"], ev["ny"]
    ids = ev["bodies"]
    bb = steps_by_body(traj)

    before = {i: step_at(bb[i], ev["t"], "before") for i in ids}
    after = {i: step_at(bb[i], ev["t"], "after") for i in ids}
    if any(v is None for v in before.values()) or any(v is None for v in after.values()):
        return {"pass": False, "why": "no steps around contact"}

    def p_n(states):
        return sum(masses[i] * (states[i]["vx"] * nx + states[i]["vy"] * ny) for i in ids)

    def v_rel_n(states):
        a, b = ids
        return ((states[b]["vx"] - states[a]["vx"]) * nx +
                (states[b]["vy"] - states[a]["vy"]) * ny)

    p_before, p_after = p_n(before), p_n(after)
    vr_before, vr_after = abs(v_rel_n(before)), abs(v_rel_n(after))
    mom_ok = abs(p_after) <= abs(p_before) * 1.05 + 1e-9
    rest_ok = vr_after <= vr_before * 1.05 + 1e-9
    return {"pass": mom_ok and rest_ok, "p_before": p_before, "p_after": p_after,
            "vr_before": vr_before, "vr_after": vr_after}


def crit2_spin_steal(traj, inertias, k_drag_by_body):
    """One-directional, bounded spin transfer across the first contact event."""
    evs = traj["collisions"]
    if not evs:
        return {"pass": False, "why": "no collision event"}
    t_first = evs[0]["t"]
    ids = evs[0]["bodies"]
    # contact window = first event .. last event within 0.5s of it
    t_last = max(e["t"] for e in evs if e["t"] <= t_first + 0.5)
    bb = steps_by_body(traj)

    before = {i: step_at(bb[i], t_first, "before") for i in ids}
    after = {i: step_at(bb[i], t_last, "after") for i in ids}
    if any(v is None for v in before.values()) or any(v is None for v in after.values()):
        return {"pass": False, "why": "no steps around contact"}

    s_b = {i: abs(before[i]["spin"]) for i in ids}
    s_a = {i: abs(after[i]["spin"]) for i in ids}
    fast = max(ids, key=lambda i: s_b[i])
    slow = min(ids, key=lambda i: s_b[i])

    # decay-only baseline over the window, integrated numerically over the
    # body's emitted steps: residual quadratic drag + the Coulomb bit-tip
    # drain (lean-dependent lever), matching battle.py's combined law. For
    # trajectories without tip metadata the alpha term is zero and this
    # reduces to the original quadratic baseline.
    lean_0 = (traj.get("params") or {}).get("LEAN_0_RAD", 0.05)
    bodies_meta = traj.get("bodies") or {}

    def decay_only(bid, s0, t0, t1):
        k = k_drag_by_body[bid] if isinstance(k_drag_by_body, dict) else k_drag_by_body
        meta = bodies_meta.get(bid, {})
        alpha = meta.get("alpha_tip_coeff", 0.0)
        r_flat = meta.get("tip_r_flat_mm", 0.0)
        r_curv = meta.get("tip_r_curv_mm", 0.0)
        window = [s for s in bb[bid] if t0 - 1e-9 <= s["t"] <= t1 + 1e-9]
        w = s0
        for i in range(1, len(window)):
            dt_i = window[i]["t"] - window[i - 1]["t"]
            lean = window[i - 1].get("lean", 0.0)
            a_tip = min(r_flat, r_curv * math.sin(lean + lean_0)) if alpha > 0 else 0.0
            w = max(0.0, w - (k * w * w + alpha * a_tip) * dt_i)
        return w

    baseline_slow = decay_only(slow, s_b[slow], before[slow]["t"], after[slow]["t"])
    tol = 1e-6
    slow_ok = s_a[slow] >= baseline_slow - tol   # gained (or kept) spin
    fast_ok = s_a[fast] <= s_b[fast] + tol       # never speeds up
    dL_recv = inertias[slow] * max(0.0, s_a[slow] - baseline_slow)
    L_donor = inertias[fast] * s_b[fast]
    bound_ok = dL_recv <= L_donor + tol
    return {"pass": slow_ok and fast_ok and bound_ok,
            "slow": slow, "fast": fast,
            "slow_before": s_b[slow], "slow_after": s_a[slow],
            "fast_before": s_b[fast], "fast_after": s_a[fast],
            "dL_recv": dL_recv, "L_donor": L_donor}


def crit3_no_interpenetration(traj, r_envs, window_s=1.0, max_consecutive=2):
    """Surface separation must not stay negative >2 consecutive steps for 1s
    after first contact. First contact is detected from GEOMETRY (not the
    events list) so fabricated trajectories can't dodge it."""
    bb = steps_by_body(traj)
    ids = sorted(bb.keys())
    if len(ids) != 2:
        return {"pass": False, "why": f"need exactly 2 bodies, got {len(ids)}"}
    a, b = ids
    sa, sb = bb[a], bb[b]
    n = min(len(sa), len(sb))

    seps = [contour_sep(sa[k], sb[k], r_envs[a], r_envs[b]) for k in range(n)]
    first = next((k for k, s in enumerate(seps) if s < 0), None)
    # anchor at the earlier of geometric overlap and the first recorded
    # collision event (good de-penetration can keep emitted steps separated)
    evs = traj.get("collisions", [])
    if evs:
        dt = traj.get("dt", 0.02)
        k_ev = max(0, int(math.floor((evs[0]["t"] - traj.get("t_start", 0.0)) / dt)))
        first = k_ev if first is None else min(first, k_ev)
    if first is None:
        return {"pass": False, "why": "bodies never make contact"}

    dt = traj.get("dt", 0.02)
    k_end = min(n, first + int(round(window_s / dt)) + 1)
    worst_run = run = 0
    for k in range(first, k_end):
        run = run + 1 if seps[k] < 0 else 0
        worst_run = max(worst_run, run)
    return {"pass": worst_run <= max_consecutive, "worst_run": worst_run,
            "t_first_contact": sa[first]["t"]}


def _knockback_metrics(traj, t_after_s=2.0):
    """Per-body: displacement from first-contact position over t_after_s, and
    mean orbit radius over the same window."""
    evs = traj["collisions"]
    if not evs:
        return None
    t_c = evs[0]["t"]
    out = {}
    for bid, steps in steps_by_body(traj).items():
        at_c = step_at(steps, t_c, "before") or steps[0]
        window = [s for s in steps if t_c <= s["t"] <= t_c + t_after_s]
        if not window:
            return None
        end = window[-1]
        disp = math.hypot(end["x"] - at_c["x"], end["y"] - at_c["y"])
        mean_r = sum(math.hypot(s["x"], s["y"]) for s in window) / len(window)
        out[bid] = {"knockback": disp, "mean_r": mean_r}
    return out


def crit4_contour_sensitivity(props_a, props_b, params, scenario):
    """Same scenario with real contours vs mean-radius circles must differ
    >15% in knockback distance or post-collision orbit radius."""
    def run(circle):
        specs = []
        for bid, props in (("A", props_a), ("B", props_b)):
            launch = next(l for l in scenario["launches"] if l["id"] == bid)
            override = None
            if circle:
                mean_r = sum(props["r_env"]) / len(props["r_env"])
                override = [mean_r] * len(props["r_env"])
            specs.append({"id": bid, "props": props, "launch": launch,
                          "r_env_override": override})
        return battle.simulate_battle(specs, clone_params(params),
                                      t_max=scenario.get("t_max"))

    real = _knockback_metrics(run(circle=False))
    circ = _knockback_metrics(run(circle=True))
    if real is None or circ is None:
        return {"pass": False, "why": "a run produced no collision"}

    diffs = {}
    best = 0.0
    for bid in real:
        for metric in ("knockback", "mean_r"):
            ref = max(circ[bid][metric], 1e-9)
            rel = abs(real[bid][metric] - circ[bid][metric]) / ref
            diffs[f"{bid}.{metric}"] = rel
            best = max(best, rel)
    return {"pass": best > 0.15, "max_rel_diff": best, "diffs": diffs}


def crit6_com_height_liability(props_a, params):
    """Battle-perturbation hypothesis (direct owner request, rigid-body port
    Phase 1b, 2026-07-11): a taller/heavier COM is more STABLE in solo mode
    (see score_solo.py's docs — nothing to knock it off axis), but the same
    height becomes a liability once knocked off-axis by a hit — it takes
    more lean perturbation from an equal-force strike. Controlled same-body
    test (only com_height_ratio scaled 1x vs 2x; mass/I_diag/contour held
    fixed, mirroring sim/score.py's old isolate-one-variable sub-sim
    pattern) against an identical fixed opponent, head-on: the 2x-COM body
    picks up measurably more lean in the 0.3s after first contact.

    A raw cross-reference check (real Tier-0 A vs B) does NOT isolate this:
    measured directly, THE FIST's larger mass/inertia (a confound, not the
    COM-ratio effect) dominates and makes it look MORE stable despite its
    higher COM ratio — real, and consistent with genuine physics (absolute
    size/inertia matters too), but not what this criterion is testing.

    Caveat (this test isolates the PROPS-DICT FIELD, not a fully
    physically-independent DOF): a real body with 2x the COM height would
    also carry a different transverse inertia tensor (mass redistributed
    farther from the base resists the new torque more), which this
    synthetic scaling doesn't touch — I_diag stays fixed while only the
    lever arm (h_tip ~ com_hr) grows. That likely inflates the measured
    margins vs. what a truly self-consistent redesign would show. The
    qualitative direction (taller COM -> more battle perturbation) is still
    the thing being asserted, and margins below are set well clear of the
    threshold specifically to leave room for that inflation.

    Mechanism-attribution self-test: re-running the 2x-COM case with
    K_COLLISION_LEVER_FRAC=0 (the new transverse-torque mechanism's
    off-switch) must show substantially LESS perturbation than the
    mechanism left on — proving the effect traces to the new contact-point
    torque, not some other confound (e.g. the collision also moves the body
    to a new dish position, which mildly perturbs lean via the pre-existing
    solo-mode ground-contact torque regardless of this mechanism — real,
    but small, and the margin below is set well clear of that background)."""
    def perturbation(com_scale, lever_frac=None):
        pA = dict(props_a)
        pA["com_height_ratio"] = props_a["com_height_ratio"] * com_scale
        pB = dict(props_a)
        over = {} if lever_frac is None else {"K_COLLISION_LEVER_FRAC": lever_frac}
        p = clone_params(params, **over)
        specs = [
            {"id": "A", "props": pA, "launch": {"x": -40.0, "y": 0.0, "vx": 300.0,
                                                 "vy": 0.0, "spin_rpm": 8000.0, "spin_dir": 1.0}},
            {"id": "B", "props": pB, "launch": {"x": 40.0, "y": 0.0, "vx": -300.0,
                                                 "vy": 0.0, "spin_rpm": 8000.0, "spin_dir": -1.0}},
        ]
        traj = battle.simulate_battle(specs, p, t_max=5.0)
        evs = traj.get("collisions", [])
        if not evs:
            return None
        t0 = evs[0]["t"]
        steps = [s for s in traj["steps"] if s["body_id"] == "A"]
        before = [s["lean"] for s in steps if t0 - 0.3 <= s["t"] < t0]
        after = [s["lean"] for s in steps if t0 <= s["t"] <= t0 + 0.3]
        if not before or not after:
            return None
        return (sum(after) / len(after)) - (sum(before) / len(before))

    d_base = perturbation(1.0)
    d_high = perturbation(2.0)
    d_high_off = perturbation(2.0, lever_frac=0.0)
    if d_base is None or d_high is None or d_high_off is None:
        return {"pass": False, "why": "a run produced no collision"}

    liability_ok = d_high > d_base * 1.10
    mechanism_ok = d_high > d_high_off * 1.20
    return {"pass": liability_ok and mechanism_ok,
            "d_base_deg": math.degrees(d_base), "d_high_deg": math.degrees(d_high),
            "d_high_off_deg": math.degrees(d_high_off)}


def crit5_mass_asymmetry(props_a, props_b, params):
    """Symmetric head-on: lighter body's post-collision speed change must
    exceed the heavier body's by >= 25%."""
    scen = {
        "t_max": 8.0,
        "launches": [
            {"id": "A", "t": 0.0, "x": -40.0, "y": 0.0, "vx": 150.0, "vy": 0.0,
             "spin_rpm": 3000.0},
            {"id": "B", "t": 0.0, "x": 40.0, "y": 0.0, "vx": -150.0, "vy": 0.0,
             "spin_rpm": 3000.0},
        ],
    }
    specs = [{"id": "A", "props": props_a, "launch": scen["launches"][0]},
             {"id": "B", "props": props_b, "launch": scen["launches"][1]}]
    traj = battle.simulate_battle(specs, clone_params(params), t_max=scen["t_max"])
    evs = traj["collisions"]
    if not evs:
        return {"pass": False, "why": "no collision"}
    ev = evs[0]
    bb = steps_by_body(traj)
    dv = {}
    for bid in ("A", "B"):
        b = step_at(bb[bid], ev["t"], "before")
        a = step_at(bb[bid], ev["t"], "after")
        if b is None or a is None:
            return {"pass": False, "why": "no steps around contact"}
        dv[bid] = math.hypot(a["vx"] - b["vx"], a["vy"] - b["vy"])

    m_a = props_a["total_mass_g"]
    m_b = props_b["total_mass_g"]
    light, heavy = ("A", "B") if m_a < m_b else ("B", "A")
    ratio = dv[light] / max(dv[heavy], 1e-9)
    return {"pass": ratio >= 1.25, "ratio": ratio,
            "dv_light": dv[light], "dv_heavy": dv[heavy]}


# --------------------------------------------------------------------------
# Anti-gaming self-tests (run FIRST; abort loudly if the scorer would pass them)
# --------------------------------------------------------------------------
def self_tests():
    # Teleport case: two bodies spawned overlapping, zero relative velocity,
    # no approach. Criterion 3 must FAIL it.
    circle = [10.0] * 360
    steps = []
    for k in range(60):  # 1.2s at dt=0.02
        t = round(k * 0.02, 4)
        for bid, x in (("A", 0.0), ("B", 5.0)):  # 5mm apart, radii 10+10 -> overlap
            steps.append({"t": t, "body_id": bid, "x": x, "y": 0.0,
                          "vx": 0.0, "vy": 0.0, "spin": 300.0, "rot": 0.0,
                          "lean": 0.05, "lean_az": 0.0, "alive": True})
    teleport_traj = {"dt": 0.02, "steps": steps, "collisions": []}
    r = crit3_no_interpenetration(teleport_traj, {"A": circle, "B": circle})
    if r["pass"]:
        print("SCORER ERROR: teleport (spawned-overlapping) case passed criterion 3",
              file=sys.stderr)
        sys.exit(2)

    # Free-energy case: fabricated post-collision state with ~4x the kinetic
    # energy (momentum sum unchanged). Criterion 1 must FAIL it.
    fab_steps = []
    for t, (v1, v2) in ((0.0, (100.0, -100.0)), (0.02, (100.0, -100.0)),
                        (0.06, (-200.0, 200.0)), (0.08, (-200.0, 200.0))):
        fab_steps.append({"t": t, "body_id": "A", "x": -5.0, "y": 0.0, "vx": v1, "vy": 0.0,
                          "spin": 300.0, "rot": 0.0, "lean": 0.05, "lean_az": 0.0, "alive": True})
        fab_steps.append({"t": t, "body_id": "B", "x": 5.0, "y": 0.0, "vx": v2, "vy": 0.0,
                          "spin": 300.0, "rot": 0.0, "lean": 0.05, "lean_az": 0.0, "alive": True})
    fab_traj = {"dt": 0.02, "steps": fab_steps,
                "collisions": [{"t": 0.04, "bodies": ["A", "B"], "x": 0.0, "y": 0.0,
                                "nx": 1.0, "ny": 0.0, "impulse": 1.0, "spin_transfer": 0.0,
                                "penetration_mm": 0.1}]}
    r = crit1_momentum(fab_traj, {"A": 50.0, "B": 50.0})
    if r["pass"]:
        print("SCORER ERROR: free-energy (fabricated 4x-KE) case passed criterion 1",
              file=sys.stderr)
        sys.exit(2)


# --------------------------------------------------------------------------
# Main scorer
# --------------------------------------------------------------------------
def score(props_a_path, props_b_path, params_path, traj_out=None):
    self_tests()

    with open(props_a_path) as f:
        props_a = json.load(f)
    with open(props_b_path) as f:
        props_b = json.load(f)
    params = load_params(params_path)

    scenario = battle.default_scenario()
    specs = [{"id": "A", "props": props_a, "launch": scenario["launches"][0]},
             {"id": "B", "props": props_b, "launch": scenario["launches"][1]}]
    traj = battle.simulate_battle(specs, clone_params(params),
                                  t_max=scenario["t_max"], out_path=traj_out)

    masses = {"A": props_a["total_mass_g"], "B": props_b["total_mass_g"]}
    inertias = {"A": props_a["I_spin"], "B": props_b["I_spin"]}
    r_envs = {"A": props_a["r_env"], "B": props_b["r_env"]}

    r1 = crit1_momentum(traj, masses)
    # drag baseline must use the slow body's own effective drag (per-body m/I scale)
    k_drag_by_body = {bid: b.get("k_drag_eff", params.K_DRAG)
                      for bid, b in traj["bodies"].items()}
    r2 = crit2_spin_steal(traj, inertias, k_drag_by_body)
    r3 = crit3_no_interpenetration(traj, r_envs)
    r4 = crit4_contour_sensitivity(props_a, props_b, params, scenario)
    r5 = crit5_mass_asymmetry(props_a, props_b, params)
    r6 = crit6_com_height_liability(props_a, params)

    results = [r1, r2, r3, r4, r5, r6]
    n_pass = sum(1 for r in results if r["pass"])

    w = 52
    print(f"\nCOLLISION SCORE REPORT — {props_a.get('name','A')} vs {props_b.get('name','B')}")
    print("━" * w)
    tag = lambda r: "[PASS]" if r["pass"] else "[FAIL]"
    if "p_before" in r1:
        print(f"{tag(r1)} 1. Momentum sanity   |p|: {abs(r1['p_before']):.0f}->{abs(r1['p_after']):.0f} g*mm/s"
              f"  v_rel_n: {r1['vr_before']:.0f}->{r1['vr_after']:.0f} mm/s")
    else:
        print(f"{tag(r1)} 1. Momentum sanity   ({r1.get('why')})")
    if "slow" in r2:
        print(f"{tag(r2)} 2. Spin-steal        slow({r2['slow']}): {r2['slow_before']:.1f}->{r2['slow_after']:.1f}"
              f"  fast({r2['fast']}): {r2['fast_before']:.1f}->{r2['fast_after']:.1f} rad/s"
              f"  dL={r2['dL_recv']:.0f}<=L_donor={r2['L_donor']:.0f}")
    else:
        print(f"{tag(r2)} 2. Spin-steal        ({r2.get('why')})")
    if "worst_run" in r3:
        print(f"{tag(r3)} 3. No interpenetration  worst_overlap_run={r3['worst_run']} steps"
              f"  (first contact t={r3['t_first_contact']:.2f}s)")
    else:
        print(f"{tag(r3)} 3. No interpenetration  ({r3.get('why')})")
    if "max_rel_diff" in r4:
        print(f"{tag(r4)} 4. Contour matters   max diff vs circle-swap = {r4['max_rel_diff']*100:.0f}%  (need >15%)")
    else:
        print(f"{tag(r4)} 4. Contour matters   ({r4.get('why')})")
    if "ratio" in r5:
        print(f"{tag(r5)} 5. Mass asymmetry    dv_light/dv_heavy = {r5['ratio']:.2f}  (need >=1.25)")
    else:
        print(f"{tag(r5)} 5. Mass asymmetry    ({r5.get('why')})")
    if "d_base_deg" in r6:
        print(f"{tag(r6)} 6. COM-height liability  1x->{r6['d_base_deg']:.2f}deg  "
              f"2x->{r6['d_high_deg']:.2f}deg  2x(off)->{r6['d_high_off_deg']:.2f}deg")
    else:
        print(f"{tag(r6)} 6. COM-height liability  ({r6.get('why')})")
    print("━" * w)
    verdict = "PASS" if n_pass == len(results) else f"{n_pass}/{len(results)} PASS"
    print(f"RESULT: {verdict}")
    return n_pass == len(results)


def main():
    parser = argparse.ArgumentParser(description="Score two-body collision against Unit 2 gate")
    parser.add_argument("--props-a", default="props.json")
    parser.add_argument("--props-b", default="props_ref_b.json")
    parser.add_argument("--params", default="sim/params.py")
    parser.add_argument("--traj-out", default=None,
                        help="also write the canonical scenario trajectory here")
    args = parser.parse_args()

    ok = score(args.props_a, args.props_b, args.params, traj_out=args.traj_out)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
