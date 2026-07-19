"""sim/score_drive.py — tip-contact drive gate: score battle.py's unified
tip-contact propulsion against docs/drive-acceptance-criteria.md. Mirrors
score.py's format: [PASS]/[FAIL] lines, exit 0 iff all criteria pass.

REWRITTEN 2026-07-19 (Phase B): the heuristic drive channel (K_TIP_DRIVE,
TIP_SAT_*, rolling-ceiling clamp) is retired — translation now comes from the
same Coulomb friction force whose torque drives rotation (Contensou-coupled,
sim/tipcontact.py, parity-gated by score_tipcontact). This gate's criteria
were re-anchored accordingly; docs/drive-acceptance-criteria.md's changelog
records every re-anchor with its measured basis.

The criteria still exist because of the original observed failure mode: tops
translated for a few seconds after launch, then sat still spinning in place.
The canonical scenario now launches with a tangential push (x=-60, vy=300 —
a real launcher always imparts translation; a top placed dead-still at the
pocket legitimately settles, in the sim as in reality).

Anti-gaming self-tests run FIRST (fabricated parked / free-energy cases must
FAIL the right criteria), plus dynamic ones: criteria 1 and 4 re-run the sim
with battle.K_TIP_COUPLE = 0 (friction torque kept, force->COM coupling
severed — exactly the pre-Phase-B split model) and must FAIL, and criteria
2/7 must fail with tip fixtures swapped.

Usage:
    python sim/score_drive.py [--props props.json] [--props-b props_ref_b.json]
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


def solo_run(props, params, spin_rpm=3000.0, t_max=300.0, launch=None,
             **tip_over):
    """One body, canonical launch: rim-side spawn with a tangential push."""
    p = dict(props)
    p.update(tip_over)
    l = {"x": -60.0, "y": 0.0, "vx": 0.0, "vy": 300.0, "spin_rpm": spin_rpm}
    if launch:
        l.update(launch)
    specs = [{"id": "A", "props": p, "launch": l}]
    return battle.simulate_battle(specs, params, t_max=t_max)


def body_steps(traj, bid="A"):
    return [s for s in traj["steps"] if s["body_id"] == bid and s["alive"]]


def death_t(traj, bid="A", t_max=300.0):
    d = traj["bodies"][bid]["death_t"]
    return d if d is not None else t_max


def mid_speed(traj, t_max=300.0):
    d = death_t(traj, t_max=t_max)
    steps = [s for s in body_steps(traj) if 0.25 * d <= s["t"] <= 0.75 * d]
    return sum(math.hypot(s["vx"], s["vy"]) for s in steps) / max(len(steps), 1)


# --------------------------------------------------------------------------
# Criterion implementations
# --------------------------------------------------------------------------
def crit1_sustained(traj, t_max=300.0, v_floor=5.0, v_peak=12.0):
    """Never parks: every 10s window of [5s, 0.9*death] keeps mean |v| >=
    v_floor, at least one window reaches v_peak, and no 3s stretch sits
    within a 5mm radius while spin is still healthy (>2x the sleep-out
    floor). v_peak re-anchored 20 -> 12 (Phase B): the old drive channel's
    pumped speeds are gone; measured healthy wander is 12-15 mm/s mid-life
    windows (see the acceptance doc's changelog)."""
    steps = body_steps(traj)
    if not steps:
        return {"pass": False, "why": "no alive steps"}
    dt_end = 0.9 * death_t(traj, t_max=t_max)
    if dt_end < 20.0:
        return {"pass": False, "why": f"died too fast to judge ({dt_end:.0f}s)"}
    windows = []
    w0 = 5.0
    while w0 + 10.0 <= dt_end:
        win = [s for s in steps if w0 <= s["t"] < w0 + 10.0]
        if win:
            windows.append(sum(math.hypot(s["vx"], s["vy"]) for s in win) / len(win))
        w0 += 10.0
    if not windows:
        return {"pass": False, "why": "no windows"}
    speed_ok = min(windows) >= v_floor
    peak_ok = max(windows) >= v_peak

    spin_floor = 2.0 * traj["params"]["SPIN_TOPPLE_RPM"] * 2.0 * math.pi / 60.0
    parked = False
    w0 = 5.0
    while w0 + 3.0 <= dt_end:
        win = [s for s in steps if w0 <= s["t"] < w0 + 3.0]
        if win and abs(win[0]["spin"]) > spin_floor:
            mx = sum(s["x"] for s in win) / len(win)
            my = sum(s["y"] for s in win) / len(win)
            rms = math.sqrt(sum((s["x"] - mx) ** 2 + (s["y"] - my) ** 2 for s in win) / len(win))
            if rms < 5.0:
                parked = True
                break
        w0 += 3.0
    return {"pass": speed_ok and peak_ok and not parked,
            "min_win": min(windows), "max_win": max(windows), "parked": parked}


# Tip fixtures (Phase B): r_curv values are now PHYSICAL under the exact
# facet+cap contact solve — the old fixtures' huge r_curv (50/40mm) put the
# curvature center far ABOVE the COM, i.e. a literal tippe-top that flips
# itself (real physics, wrong fixture). A sharp-edged flat's zone curvature
# is its edge radius (r_curv = r_flat).
TIPS = {
    "point": {"bit_tip": "point", "mu_tip": 0.11,
              "tip_r_flat_mm": 0.4, "tip_r_curv_mm": 1.0},
    "flat": {"bit_tip": "flat", "mu_tip": 0.135,
             "tip_r_flat_mm": 2.0, "tip_r_curv_mm": 2.0},
    "rubber": {"bit_tip": "rubber", "mu_tip": 0.20,
               "tip_r_flat_mm": 3.1, "tip_r_curv_mm": 3.1},
}


def crit2_tip_ordering(props, params, tips):
    """Same body, same launch, tips differ: mid-life TOTAL speed must order
    point << flat <= rubber (point anchors: flat and rubber each >= 2x
    point), and lifetime must strictly order point > flat > rubber with
    rubber <= 0.85x point (higher mu buys drive up to Contensou saturation;
    the surplus mostly costs life — the measured flat-vs-rubber speed gap is
    only a few %, so speed alone no longer separates them; see doc
    changelog). Metric re-scoped from the drive channel (vdx/vdy) back to
    total velocity: under the unified model the grounded channel carries
    dish-orbit motion too, so no emitted channel isolates 'tip drive' —
    total travel IS the observable claim."""
    out = {}
    for name, tip in tips.items():
        traj = solo_run(props, clone_params(params), **tip)
        out[name] = {"speed": mid_speed(traj), "life": death_t(traj)}
    sp = [out[n]["speed"] for n in ("point", "flat", "rubber")]
    lf = [out[n]["life"] for n in ("point", "flat", "rubber")]
    speed_ok = sp[1] >= 2.0 * sp[0] and sp[2] >= 2.0 * sp[0]
    life_ok = lf[0] > lf[1] > lf[2] and lf[2] <= 0.85 * lf[0]
    return {"pass": speed_ok and life_ok, "detail": out}


def crit3_coulomb_bound(traj, params, tol_factor=1.10):
    """From emitted steps only: the grounded channel's speed never grows
    faster than physics allows — per step, d|v_drv|/dt <= tol_factor *
    (mu*G*grip_max + G*dish_pull(r)) — the Coulomb friction cone plus the
    dish's in-plane gravity are the ONLY accelerations that channel
    receives. Replaces the old alpha_tip_coeff drain-budget ledger (the
    K_TIP_TORQUE proxy is retired). Wall-zone, airborne, and quake-event
    steps are excluded (impulsive exchanges live on the impulse channel or
    are separately gated)."""
    meta = traj["bodies"]["A"]
    mu = meta["mu_tip"]
    G = params.G_MM_S2
    r_bowl = params.R_BOWL_MM
    steps = body_steps(traj)
    worst = 0.0
    prev = None
    for s in steps:
        r = math.hypot(s["x"], s["y"])
        if (r > r_bowl - 1.0 or s.get("airborne") or s.get("quake_event")):
            prev = None
            continue
        v = math.hypot(s["vdx"], s["vdy"])
        if prev is not None:
            v_prev, s_prev, r_prev = prev
            dt = s["t"] - s_prev["t"]
            if dt > 0:
                zp = battle.dish_slope(max(r, r_prev), params)
                bound = mu * G + G * zp / (1.0 + zp * zp)
                worst = max(worst, (v - v_prev) / dt / bound)
        prev = (v, s, r)
    return {"pass": worst <= tol_factor, "worst_accel_frac": worst}


def crit4_braking(props, params, k_couple=None):
    """Friction really brakes translation (the physical replacement for the
    old hard rolling-ceiling clamp): box stadium (no dish forces), flat-tip
    fixture, 1000 rpm, launched at 420 mm/s — |v| must fall below 0.25 * v0
    within 1.0 s and stay below it through 3.0 s, and the deceleration must
    never exceed the Coulomb cone + impulse-decay bound. With the
    force->COM coupling severed (battle.K_TIP_COUPLE=0, the pre-Phase-B
    model) only K_IMP_DAMP acts and the speed at 1 s is ~90% of launch —
    the dynamic self-test."""
    v0 = 420.0
    p = clone_params(params, STADIUM_SHAPE="box")
    old = battle.K_TIP_COUPLE
    if k_couple is not None:
        battle.K_TIP_COUPLE = k_couple
    try:
        traj = solo_run(props, p, spin_rpm=1000.0, t_max=4.0,
                        launch={"x": 0.0, "y": 0.0, "vx": v0, "vy": 0.0},
                        **TIPS["flat"])
    finally:
        battle.K_TIP_COUPLE = old
    steps = body_steps(traj)
    mu = traj["bodies"]["A"]["mu_tip"]
    G = params.G_MM_S2
    kimp = params.K_IMP_DAMP
    v_at_1 = None
    ok_band = True
    worst_dec = 0.0
    prev = None
    for s in steps:
        v = math.hypot(s["vx"], s["vy"])
        if v_at_1 is None and s["t"] >= 1.0:
            v_at_1 = v
        if 1.0 <= s["t"] <= 3.0 and v > 0.25 * v0:
            ok_band = False
        if prev is not None:
            v_prev, t_prev = prev
            dt = s["t"] - t_prev
            if dt > 0 and v < v_prev:
                bound = 1.10 * (mu * G + kimp * v_prev)
                worst_dec = max(worst_dec, (v_prev - v) / dt / bound)
        prev = (v, s["t"])
    fell = v_at_1 is not None and v_at_1 <= 0.25 * v0
    return {"pass": fell and ok_band and worst_dec <= 1.0,
            "v_at_1s": v_at_1, "band_ok": ok_band, "worst_dec_frac": worst_dec}


def crit5_spin_cost(traj_a, traj_b, tol=1e-6):
    """The drain is really there: driven |spin(t)| never exceeds the
    residual-quadratic-only (aero) baseline; both fixtures' t_half in
    (1, 20)s. Unchanged from the pre-Phase-B gate: the unified model's tip
    drain (sliding lever + drilling) only ADDS to aero, so the baseline
    stays a valid upper envelope, and measured t_half (3-7 s) sits inside
    the existing band."""
    results = {}
    for label, traj in (("A", traj_a), ("B", traj_b)):
        meta = traj["bodies"]["A"]
        k = meta["k_drag_eff"]
        steps = body_steps(traj)
        w = abs(steps[0]["spin"])
        above = False
        t_half = None
        prev_t = steps[0]["t"]
        for s in steps:
            dt = s["t"] - prev_t
            w = max(0.0, w - k * w * w * dt)
            prev_t = s["t"]
            if abs(s["spin"]) > w + max(tol * w, 1e-3):
                above = True
            if t_half is None and abs(s["spin"]) <= abs(steps[0]["spin"]) / 2.0:
                t_half = s["t"]
        results[label] = {"above_baseline": above, "t_half": t_half}
    ok = all(not r["above_baseline"] and r["t_half"] is not None
             and 1.0 < r["t_half"] < 20.0 for r in results.values())
    return {"pass": ok, "detail": results}


def crit6_umbrella(params_path, skip=False):
    """The four landed gates still pass end-to-end."""
    if skip:
        return {"pass": True, "detail": "skipped (--skip-umbrella)"}
    py = sys.executable
    cmds = [
        [py, os.path.join(SIM_DIR, "score.py"), "--traj", "trajectory.json",
         "--props", "props.json", "--params", params_path],
        [py, os.path.join(SIM_DIR, "score_collision.py"), "--params", params_path],
        [py, os.path.join(SIM_DIR, "score_match.py")],
        [py, os.path.join(SIM_DIR, "score_stats.py")],
    ]
    detail = {}
    ok = True
    for cmd in cmds:
        name = os.path.basename(cmd[1])
        r = subprocess.run(cmd, cwd=REPO_DIR, capture_output=True, text=True)
        detail[name] = r.returncode
        ok = ok and r.returncode == 0
    return {"pass": ok, "detail": detail}


def crit7_point_anchoring(props, params, tips=None, tol_ratio=0.35,
                          life_ratio=2.0):
    """A true point/needle tip should mostly ANCHOR, not travel: on the SAME
    body and launch, its mid-life speed must be <= tol_ratio of a flat
    tip's AND it must outlive the flat by >= life_ratio. Threshold
    re-anchored 0.015 -> 0.35 (Phase B): the old ratio was manufactured by
    the retired TIP_SAT_MM_BY_TYPE/TIP_SAT_EXP suppressors on an isolated
    drive channel; the new ratio is pure geometry (measured ~0.28 speed,
    ~2.2x life — see doc changelog). The paired life bound keeps the claim
    strong: anchoring is 'holds its ground AND outlasts', not just
    'slightly slower'."""
    tips = tips or TIPS
    traj_p = solo_run(props, clone_params(params), **tips["point"])
    traj_f = solo_run(props, clone_params(params), **tips["flat"])
    v_p, v_f = mid_speed(traj_p), mid_speed(traj_f)
    l_p, l_f = death_t(traj_p), death_t(traj_f)
    ratio = v_p / max(v_f, 1e-9)
    lr = l_p / max(l_f, 1e-9)
    return {"pass": ratio <= tol_ratio and lr >= life_ratio,
            "point_speed": v_p, "flat_speed": v_f, "ratio": ratio,
            "life_ratio": lr}


# --------------------------------------------------------------------------
# Anti-gaming self-tests (run FIRST; abort loudly if the scorer would pass)
# --------------------------------------------------------------------------
def _fab_traj(steps, meta_over=None):
    meta = {"total_mass_g": 44.6, "I_spin": 15680.0, "spin_0": 314.16,
            "k_drag_eff": 1.5e-5, "alpha_tip_coeff": 0.0, "mu_tip": 0.135,
            "tip_r_flat_mm": 1.5, "tip_r_curv_mm": 8.0,
            "death_t": None, "death_cause": None}
    meta.update(meta_over or {})
    return {"params": {"SPIN_TOPPLE_RPM": 100.0},
            "bodies": {"A": meta}, "steps": steps}


def self_tests(params):
    # Parked case: translates 5s then sits still spinning (the original bug).
    steps = []
    for k in range(0, 3000):
        t = round(k * 0.1, 2)
        x = min(t, 5.0) * 8.0
        steps.append({"t": t, "body_id": "A", "x": x, "y": 0.0,
                      "vx": 8.0 if t < 5.0 else 0.0, "vy": 0.0,
                      "vdx": 0.0, "vdy": 0.0,
                      "spin": 300.0 - t * 0.9, "lean": 0.05, "alive": True})
    parked = _fab_traj(steps, {"death_t": 290.0})
    if crit1_sustained(parked)["pass"]:
        print("SCORER ERROR: parked (translate-then-sit) case passed criterion 1",
              file=sys.stderr)
        sys.exit(2)

    # Free-energy case: the grounded channel accelerates at 3000 mm/s^2 —
    # far outside the Coulomb cone (mu*G ~ 1324) + max dish pull.
    steps = []
    for k in range(0, 100):
        t = round(k * 0.1, 2)
        v = 5.0 + t * 3000.0
        steps.append({"t": t, "body_id": "A", "x": 0.0, "y": 0.0,
                      "vx": v, "vy": 0.0, "vdx": v, "vdy": 0.0,
                      "spin": 300.0, "lean": 0.05, "alive": True})
    free = _fab_traj(steps)
    if crit3_coulomb_bound(free, params)["pass"]:
        print("SCORER ERROR: free-energy (super-Coulomb acceleration) case "
              "passed criterion 3", file=sys.stderr)
        sys.exit(2)


# --------------------------------------------------------------------------
# Main scorer
# --------------------------------------------------------------------------
def score(props_path, props_b_path, params_path, skip_umbrella=False):
    params = load_params(params_path)
    self_tests(params)

    with open(props_path) as f:
        props = json.load(f)
    with open(props_b_path) as f:
        props_b = json.load(f)

    traj_a = solo_run(props, clone_params(params))
    traj_b = solo_run(props_b, clone_params(params))

    r1 = crit1_sustained(traj_a)
    # dynamic self-test: a REAL parked trajectory must fail the same metric.
    # A quiet drop at the box stadium's dead center is the model's genuine
    # parked state (no dish pull, no launch push, friction has nothing to
    # drive) — if crit1 passes it, the detector isn't detecting. (Severing
    # K_TIP_COUPLE can't produce parking under the unified model — the
    # dish then sloshes the body around for free — so the coupling's own
    # dynamic self-test lives in criterion 4's braking scenario instead.)
    parked_run = solo_run(props, clone_params(params, STADIUM_SHAPE="box"),
                          launch={"x": 0.0, "y": 0.0, "vx": 0.0, "vy": 0.0})
    r1_park = crit1_sustained(parked_run)
    if r1_park["pass"]:
        print("SCORER ERROR: criterion 1 passed a genuinely parked "
              "(box-center quiet drop) run — the detector isn't detecting",
              file=sys.stderr)
        sys.exit(2)

    r2 = crit2_tip_ordering(props, params, TIPS)
    swapped = {"point": TIPS["rubber"], "flat": TIPS["flat"], "rubber": TIPS["point"]}
    r2_swap = crit2_tip_ordering(props, params, swapped)
    if r2_swap["pass"]:
        print("SCORER ERROR: criterion 2 passed with point/rubber tips swapped",
              file=sys.stderr)
        sys.exit(2)

    r3 = crit3_coulomb_bound(traj_a, params)
    r4 = crit4_braking(props, params)
    r4_off = crit4_braking(props, params, k_couple=0.0)
    if r4_off["pass"]:
        print("SCORER ERROR: criterion 4 passed with K_TIP_COUPLE=0 — the "
              "braking metric does not require the friction force",
              file=sys.stderr)
        sys.exit(2)
    r5 = crit5_spin_cost(traj_a, traj_b)
    r6 = crit6_umbrella(params_path, skip=skip_umbrella)

    r7 = crit7_point_anchoring(props, params)
    # geometry-swap self-test: give the point fixture the flat's tip
    # geometry (keeping its name/mu label) — anchoring must FAIL, proving
    # the criterion reads measured geometry, not the bit_tip label.
    swapped_tips = dict(TIPS)
    swapped_tips["point"] = dict(TIPS["flat"], bit_tip="point", mu_tip=0.11)
    r7_off = crit7_point_anchoring(props, params, tips=swapped_tips)
    if r7_off["pass"]:
        print("SCORER ERROR: criterion 7 passed with the point fixture given "
              "flat tip geometry — anchoring is not geometry-driven",
              file=sys.stderr)
        sys.exit(2)

    results = [r1, r2, r3, r4, r5, r6, r7]
    n_pass = sum(1 for r in results if r["pass"])

    w = 62
    print(f"\nDRIVE SCORE REPORT — {props.get('name','A')} (+ {props_b.get('name','B')})")
    print("━" * w)
    tag = lambda r: "[PASS]" if r["pass"] else "[FAIL]"
    if "min_win" in r1:
        print(f"{tag(r1)} 1. Sustained travel  min_win={r1['min_win']:.1f} "
              f"max_win={r1['max_win']:.1f} mm/s  parked={r1['parked']}  [parked-run fails: ok]")
    else:
        print(f"{tag(r1)} 1. Sustained travel  ({r1.get('why')})")
    if "detail" in r2:
        d = r2["detail"]
        print(f"{tag(r2)} 2. Tip ordering      speed p/f/r = "
              f"{d['point']['speed']:.1f}/{d['flat']['speed']:.1f}/{d['rubber']['speed']:.1f} mm/s"
              f"  life = {d['point']['life']:.0f}/{d['flat']['life']:.0f}/{d['rubber']['life']:.0f}s"
              f"  [swap fails: ok]")
    else:
        print(f"{tag(r2)} 2. Tip ordering      ({r2.get('why')})")
    print(f"{tag(r3)} 3. Coulomb bound     worst_accel_frac={r3['worst_accel_frac']:.3f} "
          f"(need <=1.10)")
    print(f"{tag(r4)} 4. Friction braking  v(1s)={r4['v_at_1s'] and round(r4['v_at_1s'],1)} "
          f"(need <=105) band_ok={r4['band_ok']} dec_frac={r4['worst_dec_frac']:.2f} "
          f"[couple-off fails: ok]")
    if "detail" in r5:
        ths = {k: v["t_half"] for k, v in r5["detail"].items()}
        print(f"{tag(r5)} 5. Spin cost         t_half A={ths['A']}s B={ths['B']}s "
              f"(need 1-20); never above drag-only baseline")
    print(f"{tag(r6)} 6. Umbrella          {r6['detail']}")
    print(f"{tag(r7)} 7. Point anchoring   speed_ratio={r7['ratio']:.3f} (<=0.35)  "
          f"life_ratio={r7['life_ratio']:.2f} (>=2.0)  [geom-swap fails: ok]")
    print("━" * w)
    verdict = "PASS" if n_pass == len(results) else f"{n_pass}/{len(results)} PASS"
    print(f"RESULT: {verdict}")
    return n_pass == len(results)


def main():
    parser = argparse.ArgumentParser(description="Score the tip-contact drive gate")
    parser.add_argument("--props", default="props.json")
    parser.add_argument("--props-b", default="props_ref_b.json")
    parser.add_argument("--params", default="sim/params.py")
    parser.add_argument("--skip-umbrella", action="store_true",
                        help="skip re-running the four landed gates (criterion 6)")
    args = parser.parse_args()

    ok = score(args.props, args.props_b, args.params, skip_umbrella=args.skip_umbrella)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
