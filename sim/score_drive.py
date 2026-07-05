"""sim/score_drive.py — bit-tip drive gate: score battle.py's tip-contact
propulsion against docs/drive-acceptance-criteria.md. Mirrors score.py's
format: [PASS]/[FAIL] lines, exit 0 iff all criteria pass.

The criteria exist because of one observed failure mode: tops translated for
a few seconds after launch, then sat still spinning in place. The drive model
(Coulomb friction at the tip's offset contact point) must produce sustained,
tip-shape-dependent travel, paid for out of spin — and must be auditable from
the emitted trajectory alone, never by trusting sim internals.

Anti-gaming self-tests run FIRST (fabricated parked / free-energy / ceiling-
violating trajectories must FAIL the right criteria), plus a dynamic one:
criterion 1 re-runs the sim with K_TIP_DRIVE=0 and must FAIL, proving the
metric actually catches the original translate-then-park behavior.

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


def solo_run(props, params, spin_rpm=3000.0, t_max=300.0, **tip_over):
    """One body, default quiet launch (the sit-still reproduction case)."""
    p = dict(props)
    p.update(tip_over)
    specs = [{"id": "A", "props": p,
              "launch": {"x": 25.0, "y": 0.0, "spin_rpm": spin_rpm}}]
    return battle.simulate_battle(specs, params, t_max=t_max)


def body_steps(traj, bid="A"):
    return [s for s in traj["steps"] if s["body_id"] == bid and s["alive"]]


def death_t(traj, bid="A", t_max=300.0):
    d = traj["bodies"][bid]["death_t"]
    return d if d is not None else t_max


def a_tip_from(meta, lean, lean_0):
    return min(meta["tip_r_flat_mm"], meta["tip_r_curv_mm"] * math.sin(lean + lean_0))


# --------------------------------------------------------------------------
# Criterion implementations
# --------------------------------------------------------------------------
def crit1_sustained(traj, t_max=300.0, v_floor=5.0, v_peak=20.0):
    """Never parks: every 10s window of [5s, 0.9*death] keeps mean |v| >= v_floor,
    at least one window reaches v_peak, and no 3s stretch sits within a 5mm
    radius while spin is still healthy (>2x the sleep-out floor)."""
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

    # parking detector: 3s windows, RMS displacement about the window mean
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


def crit2_tip_ordering(props, params, tips):
    """Mid-life speed strictly increases point->flat->rubber (>=10% steps);
    lifetime strictly decreases; rubber >=25% shorter-lived than point."""
    out = {}
    for name, tip in tips.items():
        traj = solo_run(props, clone_params(params), **tip)
        d = death_t(traj)
        steps = body_steps(traj)
        mid = [s for s in steps if 0.25 * d <= s["t"] <= 0.75 * d]
        v = sum(math.hypot(s["vx"], s["vy"]) for s in mid) / max(len(mid), 1)
        out[name] = {"speed": v, "life": d}
    sp = [out[n]["speed"] for n in ("point", "flat", "rubber")]
    lf = [out[n]["life"] for n in ("point", "flat", "rubber")]
    speed_ok = sp[1] >= 1.10 * sp[0] and sp[2] >= 1.10 * sp[1]
    life_ok = lf[0] > lf[1] > lf[2] and lf[2] <= 0.75 * lf[0]
    return {"pass": speed_ok and life_ok, "detail": out}


def crit3_energy_ledger(traj, r_bowl, lean_0, tol=1e-6):
    """From emitted steps only, outside wall contact: total KE (spin + drive
    channel) never increases, and each step's drive-KE gain is covered by the
    tip drain budget alpha*a_tip*I*|spin|*dt."""
    meta = traj["bodies"]["A"]
    m, I = meta["total_mass_g"], meta["I_spin"]
    alpha = meta.get("alpha_tip_coeff", 0.0)
    steps = body_steps(traj)
    prev = None
    worst_rise = 0.0
    budget_ok = True
    for s in steps:
        r = math.hypot(s["x"], s["y"])
        if r > r_bowl - 1.0:
            prev = None  # wall spring exchanges energy; skip these windows
            continue
        e = 0.5 * I * s["spin"] ** 2 + 0.5 * m * (s["vdx"] ** 2 + s["vdy"] ** 2)
        if prev is not None:
            e_prev, s_prev = prev
            worst_rise = max(worst_rise, (e - e_prev) / max(e_prev, 1e-9))
            dke_drv = 0.5 * m * ((s["vdx"] ** 2 + s["vdy"] ** 2)
                                 - (s_prev["vdx"] ** 2 + s_prev["vdy"] ** 2))
            dt = s["t"] - s_prev["t"]
            a_tip = a_tip_from(meta, s_prev["lean"], lean_0)
            if dke_drv > 1.001 * alpha * a_tip * I * abs(s_prev["spin"]) * dt + tol:
                budget_ok = False
        prev = (e, s)
    return {"pass": worst_rise <= tol and budget_ok,
            "worst_rise": worst_rise, "budget_ok": budget_ok}


def crit4_rolling_ceiling(traj, lean_0, tol=1.05):
    """|v_drv| <= tol * |spin| * a_tip at every emitted step (a_tip rebuilt by
    the scorer from emitted lean + body tip metadata; adjacent-step lean max
    absorbs the one-substep lag between ceiling enforcement and emission)."""
    meta = traj["bodies"]["A"]
    steps = body_steps(traj)
    worst = 0.0
    prev_lean = None
    for s in steps:
        lean = s["lean"] if prev_lean is None else max(s["lean"], prev_lean)
        bound = abs(s["spin"]) * a_tip_from(meta, lean, lean_0)
        v = math.hypot(s["vdx"], s["vdy"])
        if bound > 1e-9:
            worst = max(worst, v / bound)
        elif v > 1e-6:
            worst = max(worst, float("inf"))
        prev_lean = s["lean"]
    return {"pass": worst <= tol, "worst_ratio": worst}


def crit5_spin_cost(traj_a, traj_b, tol=1e-6):
    """The drain is really there: driven |spin(t)| never exceeds the
    residual-quadratic-only baseline; both fixtures' t_half in (10, 90)s."""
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
            w = max(0.0, w - k * w * w * dt)  # baseline WITHOUT tip drain
            prev_t = s["t"]
            if abs(s["spin"]) > w + max(tol * w, 1e-3):
                above = True
            if t_half is None and abs(s["spin"]) <= abs(steps[0]["spin"]) / 2.0:
                t_half = s["t"]
        results[label] = {"above_baseline": above, "t_half": t_half}
    ok = all(not r["above_baseline"] and r["t_half"] is not None
             and 10.0 < r["t_half"] < 90.0 for r in results.values())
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


# --------------------------------------------------------------------------
# Anti-gaming self-tests (run FIRST; abort loudly if the scorer would pass)
# --------------------------------------------------------------------------
def _fab_traj(steps, meta_over=None):
    meta = {"total_mass_g": 44.6, "I_spin": 15680.0, "spin_0": 314.16,
            "k_drag_eff": 1.5e-5, "alpha_tip_coeff": 1.0,
            "tip_r_flat_mm": 1.5, "tip_r_curv_mm": 25.0, "mu_tip": 0.135,
            "death_t": None, "death_cause": None}
    meta.update(meta_over or {})
    return {"params": {"SPIN_TOPPLE_RPM": 100.0, "LEAN_0_RAD": 0.05},
            "bodies": {"A": meta}, "steps": steps}


def self_tests(lean_0=0.05, r_bowl=80.0):
    # Parked case: translates 5s then sits still spinning (the original bug).
    steps = []
    for k in range(0, 3000):
        t = round(k * 0.1, 2)
        x = min(t, 5.0) * 8.0  # moves to 40mm by t=5s, then parks
        steps.append({"t": t, "body_id": "A", "x": x, "y": 0.0,
                      "vx": 8.0 if t < 5.0 else 0.0, "vy": 0.0,
                      "vdx": 0.0, "vdy": 0.0,
                      "spin": 300.0 - t * 0.9, "lean": 0.05, "alive": True})
    parked = _fab_traj(steps, {"death_t": 290.0})
    if crit1_sustained(parked)["pass"]:
        print("SCORER ERROR: parked (translate-then-sit) case passed criterion 1",
              file=sys.stderr)
        sys.exit(2)

    # Free-energy case: drive KE rises while spin holds constant.
    steps = []
    for k in range(0, 100):
        t = round(k * 0.1, 2)
        v = 5.0 + t * 20.0
        steps.append({"t": t, "body_id": "A", "x": 0.0, "y": 0.0,
                      "vx": v, "vy": 0.0, "vdx": v, "vdy": 0.0,
                      "spin": 300.0, "lean": 0.05, "alive": True})
    free = _fab_traj(steps)
    if crit3_energy_ledger(free, r_bowl, lean_0)["pass"]:
        print("SCORER ERROR: free-energy (rising drive KE, constant spin) case "
              "passed criterion 3", file=sys.stderr)
        sys.exit(2)

    # Ceiling violation: |v_drv| = 2x the rolling ceiling.
    steps = []
    for k in range(0, 10):
        t = round(k * 0.1, 2)
        spin = 300.0
        v = 2.0 * spin * 1.5  # 2x ceiling for tip_r_flat=1.5 at large lean
        steps.append({"t": t, "body_id": "A", "x": 0.0, "y": 0.0,
                      "vx": v, "vy": 0.0, "vdx": v, "vdy": 0.0,
                      "spin": spin, "lean": 1.0, "alive": True})
    fast = _fab_traj(steps)
    if crit4_rolling_ceiling(fast, lean_0)["pass"]:
        print("SCORER ERROR: rolling-ceiling-violating case passed criterion 4",
              file=sys.stderr)
        sys.exit(2)


# --------------------------------------------------------------------------
# Main scorer
# --------------------------------------------------------------------------
def score(props_path, props_b_path, params_path, skip_umbrella=False):
    params = load_params(params_path)
    lean_0 = params.LEAN_0_RAD
    self_tests(lean_0=lean_0, r_bowl=params.R_BOWL_MM)

    with open(props_path) as f:
        props = json.load(f)
    with open(props_b_path) as f:
        props_b = json.load(f)

    traj_a = solo_run(props, clone_params(params))
    traj_b = solo_run(props_b, clone_params(params))

    r1 = crit1_sustained(traj_a)
    # dynamic self-test: the same metric must FAIL with BOTH drive terms
    # disabled (proves it catches the original translate-then-park
    # behavior) — K_TIP_BITE is a second, independent contact-force term
    # (radial climb/bite) added alongside the original tangential
    # K_TIP_DRIVE, so both must be off for a true sit-still baseline.
    no_drive = solo_run(props, clone_params(params, K_TIP_DRIVE=0.0, K_TIP_BITE=0.0))
    r1_off = crit1_sustained(no_drive)
    if r1_off["pass"]:
        print("SCORER ERROR: criterion 1 passed with K_TIP_DRIVE=0/K_TIP_BITE=0 — "
              "the metric does not catch the sit-still behavior", file=sys.stderr)
        sys.exit(2)

    tips = {
        "point": {"mu_tip": 0.11, "tip_r_flat_mm": 0.4, "tip_r_curv_mm": 1.0},
        "flat": {"mu_tip": 0.135, "tip_r_flat_mm": 2.0, "tip_r_curv_mm": 50.0},
        "rubber": {"mu_tip": 0.20, "tip_r_flat_mm": 3.1, "tip_r_curv_mm": 40.0},
    }
    r2 = crit2_tip_ordering(props, params, tips)
    # swap self-test: exchanging point and rubber tip fields must swap the
    # measured ordering (the metric reads its inputs, not a hardcoded ranking)
    swapped = {"point": tips["rubber"], "flat": tips["flat"], "rubber": tips["point"]}
    r2_swap = crit2_tip_ordering(props, params, swapped)
    if r2_swap["pass"]:
        print("SCORER ERROR: criterion 2 passed with point/rubber tips swapped",
              file=sys.stderr)
        sys.exit(2)

    r3 = crit3_energy_ledger(traj_a, params.R_BOWL_MM, lean_0)
    r4 = crit4_rolling_ceiling(traj_a, lean_0)
    r5 = crit5_spin_cost(traj_a, traj_b)
    r6 = crit6_umbrella(params_path, skip=skip_umbrella)

    results = [r1, r2, r3, r4, r5, r6]
    n_pass = sum(1 for r in results if r["pass"])

    w = 56
    print(f"\nDRIVE SCORE REPORT — {props.get('name','A')} (+ {props_b.get('name','B')})")
    print("━" * w)
    tag = lambda r: "[PASS]" if r["pass"] else "[FAIL]"
    if "min_win" in r1:
        print(f"{tag(r1)} 1. Sustained travel  min_win={r1['min_win']:.1f} "
              f"max_win={r1['max_win']:.1f} mm/s  parked={r1['parked']}  [drive-off fails: ok]")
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
    print(f"{tag(r3)} 3. Energy ledger     worst_rise={r3['worst_rise']:.2e}  "
          f"budget_ok={r3['budget_ok']}")
    print(f"{tag(r4)} 4. Rolling ceiling   worst |v_drv|/(spin*a_tip) = {r4['worst_ratio']:.3f}")
    if "detail" in r5:
        ths = {k: v["t_half"] for k, v in r5["detail"].items()}
        print(f"{tag(r5)} 5. Spin cost         t_half A={ths['A']}s B={ths['B']}s "
              f"(need 10-90); never above drag-only baseline")
    print(f"{tag(r6)} 6. Umbrella          {r6['detail']}")
    print("━" * w)
    verdict = "PASS" if n_pass == len(results) else f"{n_pass}/{len(results)} PASS"
    print(f"RESULT: {verdict}")
    return n_pass == len(results)


def main():
    parser = argparse.ArgumentParser(description="Score the bit-tip drive gate")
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
