"""score_stadium_geometry.py — gate for the exact surface constraint and the
boundary wall as real geometry.

Implements docs/stadium-geometry-acceptance-criteria.md. Phase 2 of the
2026-08-05 roadmap: "Stadium as geometry, not a spring".

What was handwaved
------------------
Two things, and the first is why the second could never work.

1. `battle.py` integrates position in the FLAT horizontal plane, so
   everything the stadium surface does to in-plane motion has to arrive as an
   in-plane acceleration. The model supplied exactly one term — gravity's
   along-slope component, projected horizontally, `a_r = -g*z'/(1+z'^2)`.
   That is the right FORCE. But a constraint is not only a force: working the
   Lagrangian for a particle on the surface of revolution z = h(r) gives

       rddot = [v_phi^2/r - g*h' - h'*h''*rdot^2] / (1 + h'^2)

   so TWO terms were missing, both constraint effects rather than forces —
   the (1+h'^2) effective mass on radial motion, and the wall-curvature choke
   -h'*h''*rdot^2. Both vanish identically on flat ground and are worth ~20%
   on the shallow centre dish. On a steep wall they decide everything.

2. The arena boundary was not a surface at all. It was `K_WALL*depth` (a
   spring), plus a restitution bounce, plus a `WALL_CLIMB_MM_S` threshold
   above which the bounce is skipped so ring-out stays reachable, plus a spin
   scrub — four phenomenological terms standing in for "there is a wall
   here". `WALL_LEDGE_SLOPE = 0` made everything past the dish a flat strip
   ending in a cliff at R_OUT.

The consequence, and why this is the phase that unblocks the stadium
---------------------------------------------------------------------
Under the old model the circular-orbit balance was v^2/r = g*sin(b)cos(b),
whose maximum over ALL slopes is g/2. That produced the load-bearing
conclusion in both predecessor handoffs — that no dish geometry can contain
the tip drive's 3.6 m/s rolling ceiling under ~1.9 m of arena, so containment
is a drive-model problem rather than a stadium one
(docs/handoffs/2026-08-05-slope-contact-frame-measurements.md §3,
docs/handoffs/2026-08-05-phase-1-normal-force-and-alignment.md §4).

**That ceiling is an artefact of the dropped constraint factor.** With the
constraint integrated exactly the balance is v^2/r = g*tan(beta) — the
textbook banked turn — which is unbounded. Criterion 4 measures it: the old
model's containment PEAKS at 968 mm/s near 45 degrees and then FALLS as the
wall steepens, while the exact model climbs monotonically past 4000 mm/s. A
near-vertical wall is a wall of death and holds any speed. Containment is a
geometry problem after all, which is exactly what Phase 2 set out to build.

Criterion 3 is the cross-check that keeps this honest: Phase 1's
`surface_load_factor` was derived independently, from a different equation,
in a different session — and on the banked orbit it returns load = 1 + z'^2,
i.e. N = m*g/cos(beta), the textbook banked-turn normal force. Two formulas,
one classical result, neither fitted to the other.

Everything ships DEFAULT-OFF (`SURFACE_CONSTRAINT = 0`, and `WALL_RIM_SLOPE`
equal to `WALL_LEDGE_SLOPE` so the wall band collapses to the old flat
strip). Criterion 6 gates that as byte-identity against an inline
re-implementation of the pre-Phase-2 surface and dynamics.

Usage:
    python sim/score_stadium_geometry.py [--params sim/params.py]
                                         [--skip-umbrella]

Exits 0 iff all 7 criteria pass; 1 on criteria failure; 2 on scorer
corruption (a self-test's deliberately-severed mechanism went undetected).
"""
import sys
import os
import json
import math
import types
import argparse
import subprocess
import importlib.util

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(SIM_DIR)
sys.path.insert(0, SIM_DIR)

spec = importlib.util.spec_from_file_location("battle", os.path.join(SIM_DIR, "battle.py"))
battle = importlib.util.module_from_spec(spec)
spec.loader.exec_module(battle)

G = 9806.65


# --------------------------------------------------------------------------
# Harness
# --------------------------------------------------------------------------
def load_params(params_path):
    spec_ = importlib.util.spec_from_file_location("params", params_path)
    mod = importlib.util.module_from_spec(spec_)
    spec_.loader.exec_module(mod)
    return mod


def clone_params(params, **over):
    d = {k: getattr(params, k) for k in dir(params) if not k.startswith("_")
         and isinstance(getattr(params, k), (int, float, str))}
    d.update(over)
    return types.SimpleNamespace(**d)


def solo(props, params, launch, t_max):
    return battle.simulate_battle(
        [{"id": "A", "props": props, "launch": launch}], params, t_max=t_max)


def alive(traj):
    return [s for s in traj["steps"] if s["alive"]]


def radii(traj):
    return [math.hypot(s["x"], s["y"]) for s in alive(traj)]


# The INERTIAL bench. Every dissipative and driving channel is severed, so the
# only thing acting in-plane is the surface constraint itself — which is the
# only way to measure a constraint against closed-form physics without the tip
# model's friction, traverse resistance and impulse damping in the way. The
# wall spring is severed too (K_WALL = 0), so containment in criteria 4 and 5
# can ONLY come from geometry.
INERTIAL = dict(MU_TIP_SCALE=0.0, K_DRAG_RESID=0.0, K_GRV_DAMP=0.0,
                C_ROLL=0.0, K_IMP_DAMP=0.0, K_VKICK=0.0, K_VKICK_WALL=0.0,
                K_WALL=0.0)

# A "wall of death" stadium: shallow centre dish, a short apron, then a band
# out to R_OUT whose steepness WALL_RIM_SLOPE sets. Sized near the shipping
# stadium (R_OUT 180 -> 200) so criterion 4's headline number is a statement
# about an arena the game could actually use.
WOD = dict(R_BOWL_MM=140.0, BOWL_WALL_SLOPE=0.4, BOWL_PROFILE_EXP=2.5,
           WALL_LEDGE_SLOPE=0.4, R_WALL_MM=150.0, R_OUT_MM=200.0,
           WALL_PROFILE_EXP=1.0)

R_PROBE = 175.0          # a radius inside the wall band
LAUNCH_RPM = 8000        # the competitive-play spin the roadmap quotes


def wod_params(base, rim, constraint=1, **over):
    return clone_params(base, SURFACE_CONSTRAINT=constraint,
                        WALL_RIM_SLOPE=rim, **WOD, **INERTIAL, **over)


def circular(r, v, rpm=LAUNCH_RPM):
    return {"x": r, "y": 0.0, "vx": 0.0, "vy": v,
            "spin_rpm": rpm, "spin_dir": 1, "t": 0.0}


def held(traj, t_want):
    """Did the body stay in the arena for the whole window?"""
    st = alive(traj)
    return bool(st) and st[-1]["t"] >= t_want - 0.05


def max_held_speed(params, r, t_want, lo=100.0, hi=6000.0, iters=9):
    """Binary search: the fastest circular launch at radius r that stays in.
    9 iterations resolves 5900 mm/s to ~12 mm/s, far finer than any bound
    here needs, and this runs 100+ times per gate pass."""
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        if held(solo(PROPS, params, circular(r, mid), t_want), t_want):
            lo = mid
        else:
            hi = mid
    return lo


# --------------------------------------------------------------------------
# An INDEPENDENT integrator for the constrained problem (criterion 1)
# --------------------------------------------------------------------------
def lagrangian_orbit(params, r0, rdot0, vphi0, t_end, dt=2.0e-5):
    """RK4 on the polar Lagrangian EOM for a point mass on z = dish_height(r):

        (1+h'^2)*rddot + h'*h''*rdot^2 - r*phidot^2 + g*h' = 0

    Written from the Lagrangian, not from battle.py's expression — the two
    share only `dish_slope`/`dish_curvature` (the surface itself, which is
    the thing both are entitled to agree on). Angular momentum L = r*v_phi is
    an exact integral of the phi equation and is used as such.

    Returns {t: r} sampled every 20 ms, matching the engine's output step."""
    L = r0 * vphi0

    def deriv(s):
        r, rd = s
        h1 = battle.dish_slope(r, params)
        h2 = battle.dish_curvature(r, params)
        vphi = L / max(r, 1e-9)
        rdd = (vphi * vphi / max(r, 1e-9) - G * h1 - h1 * h2 * rd * rd) \
            / (1.0 + h1 * h1)
        return (rd, rdd)

    s = (r0, rdot0)
    out = {0.0: r0}
    n = int(round(t_end / dt))
    every = max(1, int(round(0.02 / dt)))
    for i in range(1, n + 1):
        k1 = deriv(s)
        k2 = deriv((s[0] + 0.5 * dt * k1[0], s[1] + 0.5 * dt * k1[1]))
        k3 = deriv((s[0] + 0.5 * dt * k2[0], s[1] + 0.5 * dt * k2[1]))
        k4 = deriv((s[0] + dt * k3[0], s[1] + dt * k3[1]))
        s = (s[0] + dt / 6.0 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]),
             s[1] + dt / 6.0 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]))
        if i % every == 0:
            out[round(i * dt, 5)] = s[0]
    return out


def constraint_energy(params, r, rdot, vphi):
    """Mechanical energy per unit mass of a body on the constraint surface:
    1/2*[(1+h'^2)*rdot^2 + v_phi^2] + g*h(r). Exactly conserved by the
    Lagrangian EOM (the wall-curvature term is what makes it so — sever that
    term and this drifts, which is criterion 5's self-test)."""
    h1 = battle.dish_slope(r, params)
    return 0.5 * ((1.0 + h1 * h1) * rdot * rdot + vphi * vphi) \
        + G * battle.dish_height(r, params)


def polar_state(step):
    r = math.hypot(step["x"], step["y"])
    if r <= 1e-9:
        return 0.0, 0.0, 0.0
    ex, ey = step["x"] / r, step["y"] / r
    return r, step["vx"] * ex + step["vy"] * ey, -step["vx"] * ey + step["vy"] * ex


# --------------------------------------------------------------------------
# Criteria
# --------------------------------------------------------------------------
def crit1_matches_lagrangian(params, max_rel_err=0.02):
    """The engine's radial motion IS the constrained motion.

    battle.py integrates in Cartesian x/y with an in-plane radial
    acceleration; `lagrangian_orbit` integrates the polar EOM straight off
    the Lagrangian. Neither is derived from the other. Run from the same
    eccentric initial condition on the inertial bench and the radius traces
    have to agree.

    Checked on an ECCENTRIC orbit (rdot0 != 0) on purpose: a circular one
    would leave the wall-curvature term multiplied by zero and pass without
    ever exercising it."""
    p = wod_params(params, 5.0)
    r0, rdot0, vphi0 = 120.0, 250.0, 900.0
    t_end = 3.0
    ex, ey = 1.0, 0.0
    traj = solo(PROPS, p, {"x": r0 * ex, "y": r0 * ey,
                           "vx": rdot0 * ex - vphi0 * ey,
                           "vy": rdot0 * ey + vphi0 * ex,
                           "spin_rpm": LAUNCH_RPM, "spin_dir": 1, "t": 0.0},
                t_end)
    ref = lagrangian_orbit(p, r0, rdot0, vphi0, t_end)
    worst, worst_t, n = 0.0, 0.0, 0
    for s in alive(traj):
        key = round(s["t"], 5)
        if key not in ref:
            continue
        r_sim = math.hypot(s["x"], s["y"])
        rel = abs(r_sim - ref[key]) / max(ref[key], 1.0)
        n += 1
        if rel > worst:
            worst, worst_t = rel, key
    return {"pass": n >= 100 and worst <= max_rel_err,
            "worst_rel_err": worst, "worst_t": worst_t, "n_samples": n,
            "bound": max_rel_err}


def crit2_banked_turn(params, max_drift_mm=1.5, min_old_drift_mm=5.0):
    """A circular orbit launched at the BANKED-TURN speed v^2 = g*r*tan(beta)
    holds its radius — and the old model's own balance speed, sqrt(g*sin*cos*r),
    does not.

    Both halves matter. The first says the exact model's equilibrium is the
    textbook one. The second says the difference is not a rounding detail:
    at a steep enough wall the old balance is wrong by enough to spiral the
    top well off its launch radius."""
    rows = []
    ok = True
    for rim in (2.0, 5.0, 10.0):
        p = wod_params(params, rim)
        zp = battle.dish_slope(R_PROBE, p)
        v_bank = math.sqrt(G * zp * R_PROBE)
        v_naive = math.sqrt(G * zp / (1.0 + zp * zp) * R_PROBE)
        rr_b = radii(solo(PROPS, p, circular(R_PROBE, v_bank), 4.0))
        rr_n = radii(solo(PROPS, p, circular(R_PROBE, v_naive), 4.0))
        d_bank = max(rr_b) - min(rr_b)
        d_naive = max(rr_n) - min(rr_n)
        rows.append({"rim": rim, "slope_at_probe": round(zp, 3),
                     "v_banked": round(v_bank, 1), "drift_banked_mm": round(d_bank, 2),
                     "v_naive": round(v_naive, 1), "drift_naive_mm": round(d_naive, 2)})
        ok = ok and d_bank <= max_drift_mm and d_naive >= min_old_drift_mm
    return {"pass": ok, "rows": rows, "bound_mm": max_drift_mm,
            "old_min_drift_mm": min_old_drift_mm}


def crit3_banked_normal_force(params, tol=1e-9):
    """Cross-check against Phase 1: on the banked orbit, N = m*g/cos(beta).

    `surface_load_factor` (Phase 1, score_alignment.py criteria 1-3) was
    derived from Newton projected on the surface normal. The banked balance
    v_phi^2/r = g*z' comes from the Lagrangian. Substituting one into the
    other predicts load = 1 + z'^2 exactly, hence N = m*g*n_z*load =
    m*g*sqrt(1+z'^2) = m*g/cos(beta) — the textbook banked-turn normal force.
    Neither formula was fitted to the other, so agreement to machine
    precision is real evidence and not a tautology."""
    rows = []
    ok = True
    for zp in (0.3, 0.5, 1.0, 2.0, 5.0):
        p = clone_params(params, SURFACE_CONSTRAINT=1, LOAD_TRANSFER=1,
                         R_BOWL_MM=200.0, BOWL_WALL_SLOPE=zp,
                         BOWL_PROFILE_EXP=0.0, WALL_LEDGE_SLOPE=zp,
                         WALL_RIM_SLOPE=zp, R_WALL_MM=900.0, R_OUT_MM=900.0)
        body = types.SimpleNamespace(x=R_PROBE, y=0.0)
        v = math.sqrt(G * zp * R_PROBE)
        got = battle.surface_load_factor(body, p, 0.0, v)
        want = 1.0 + zp * zp
        n_over_mg = got / math.sqrt(1.0 + zp * zp)
        err = abs(got - want) / want
        rows.append({"slope": zp, "load": round(got, 9), "want": round(want, 9),
                     "N_over_mg": round(n_over_mg, 6),
                     "one_over_cos": round(math.sqrt(1.0 + zp * zp), 6),
                     "rel_err": err})
        ok = ok and err <= tol
    return {"pass": ok, "rows": rows, "tol": tol}


CONTAIN_WINDOW_S = 3.0   # a body launched over the ceiling leaves in well
                         # under a second at these speeds; 3 s is generous
                         # and this window is paid for ~100 times per pass


def drive_ceiling():
    """The tip drive's own rolling ceiling, a_c*omega, at LAUNCH_RPM — the
    speed at which the rim contact stops slipping and the wheel drive stops
    pushing (docs/handoffs/2026-08-05-slope-contact-frame-measurements.md §3).
    Read from the props' MEASURED facet rather than hardcoded, so re-deriving
    tip geometry moves this gate's target instead of silently invalidating
    it. PagodaCalm: 4.3432 mm at 8000 rpm = 3639 mm/s."""
    return PROPS["tip_r_flat_mm"] * LAUNCH_RPM * 2.0 * math.pi / 60.0


def crit4_containment_ceiling(params, min_ratio=3.0, drive_ceiling_mm_s=None,
                              rims=(0.4, 2.0, 5.0, 10.0)):
    """The g/2 containment ceiling is an ARTEFACT, and a steep wall holds the
    drive.

    Three things are gated, all from one speed sweep at r = 175 mm:

      a. Under the exact constraint, the fastest sustainable orbit grows
         MONOTONICALLY with wall steepness (v_max^2 = g*r*tan(beta), unbounded).
      b. Under the old model it is NON-monotone — it peaks near 45 degrees
         and falls away, because sin(b)cos(b) <= 1/2. That is the measurement
         behind "containing 3.6 m/s needs a 1.9 m stadium" in both
         predecessor handoffs, and it is now shown to be a property of the
         dropped constraint factor rather than of any stadium.
      c. The headline: a near-vertical wall in a 200 mm arena holds the tip
         drive's own rolling ceiling, a_c*omega = 3639 mm/s at 8000 rpm for
         PagodaCalm's measured 4.343 mm facet. That number is what Phase 2
         had to clear for the wall to be a real answer rather than a
         threshold."""
    if drive_ceiling_mm_s is None:
        drive_ceiling_mm_s = drive_ceiling()
    exact, old = [], []
    for rim in rims:
        exact.append(max_held_speed(wod_params(params, rim, 1), R_PROBE,
                                    CONTAIN_WINDOW_S))
        old.append(max_held_speed(wod_params(params, rim, 0), R_PROBE,
                                  CONTAIN_WINDOW_S))
    monotone = all(exact[i + 1] > exact[i] for i in range(len(exact) - 1))
    old_falls = old[-1] < max(old)
    ratio = exact[-1] / max(old[-1], 1e-9)
    holds_drive = exact[-1] >= drive_ceiling_mm_s
    return {"pass": monotone and old_falls and ratio >= min_ratio and holds_drive,
            "rims": list(rims),
            "exact_mm_s": [round(v) for v in exact],
            "old_mm_s": [round(v) for v in old],
            "exact_monotone": monotone, "old_peaks_then_falls": old_falls,
            "old_peak_mm_s": round(max(old)), "ratio_at_steepest": round(ratio, 2),
            "drive_ceiling_mm_s": drive_ceiling_mm_s, "holds_drive": holds_drive,
            "min_ratio": min_ratio}


def crit5_emergent_ringout(params, energy_tol=0.03, thresh_tol=0.10):
    """Ring-out is overshoot, not a threshold — and the surface conserves
    energy while turning a top around.

    With K_WALL = 0 there is no spring anywhere, and `WALL_CLIMB_MM_S` only
    ever gates a strike's restitution, so the ONLY thing that can contain a
    body here is the shape of the ground. Two halves:

      a. Energy honesty. On the inertial bench the constrained mechanical
         energy 1/2*[(1+h'^2)*rdot^2 + v_phi^2] + g*h is conserved. The
         wall-curvature term is exactly what makes this true — dropping it
         makes the engine do spurious work on radial motion, which is the
         self-test.

         The 3% bound is the measured floor, not a target. This is a
         deliberately extreme bench (an 83deg wall band), the constraint
         terms are velocity-dependent so semi-implicit Euler is not
         symplectic on them, and the surface substep gate
         (SURF_CURV_MAX_PER_SUB, battle.frame_n_sub) already refines 2.3x
         here: 14.2% ungated -> 5.8% at 0.003 -> 2.1% at 0.001, and 0.0005
         does not improve on it. The error is always a LOSS — the integrator
         dissipates, it never manufactures energy — and the shipping dish
         measures 4e-4 over the same window.
      b. The escape threshold IS the energy budget. A purely radial launch
         (zero angular momentum, so it climbs straight up the wall) escapes
         iff its kinetic energy clears the climb to R_OUT:
             v_esc = sqrt(2*g*dh / (1 + h'(r0)^2))
         Binary-searched against that closed form."""
    p = wod_params(params, 8.0)
    r0 = 120.0

    # (a) energy conservation along an eccentric bench orbit
    traj = solo(PROPS, p, {"x": r0, "y": 0.0, "vx": 900.0, "vy": 700.0,
                           "spin_rpm": LAUNCH_RPM, "spin_dir": 1, "t": 0.0}, 4.0)
    st = alive(traj)
    es = [constraint_energy(p, *polar_state(s)) for s in st]
    e0 = es[0]
    worst_drift = max(abs(e - e0) / e0 for e in es) if es else 1.0

    # (b) escape threshold vs the closed-form energy budget
    dh = battle.dish_height(WOD["R_OUT_MM"], p) - battle.dish_height(r0, p)
    h1 = battle.dish_slope(r0, p)
    v_pred = math.sqrt(2.0 * G * dh / (1.0 + h1 * h1))
    lo, hi = 100.0, 5000.0
    for _ in range(10):
        mid = 0.5 * (lo + hi)
        t = solo(PROPS, p, {"x": r0, "y": 0.0, "vx": mid, "vy": 0.0,
                            "spin_rpm": LAUNCH_RPM, "spin_dir": 1, "t": 0.0}, 4.0)
        if held(t, 4.0):
            lo = mid
        else:
            hi = mid
    v_meas = 0.5 * (lo + hi)
    rel = abs(v_meas - v_pred) / v_pred
    return {"pass": worst_drift <= energy_tol and rel <= thresh_tol,
            "worst_energy_drift": worst_drift, "energy_tol": energy_tol,
            "climb_mm": round(dh, 1),
            "v_escape_predicted": round(v_pred), "v_escape_measured": round(v_meas),
            "rel_err": round(rel, 4), "thresh_tol": thresh_tol}


# --- the pre-Phase-2 surface and dynamics, re-implemented inline -----------
def _old_dish_slope(r, params):
    if getattr(params, "STADIUM_SHAPE", "bowl") == "box":
        return 0.0
    R_BOWL = params.R_BOWL_MM
    if r <= R_BOWL:
        return params.BOWL_WALL_SLOPE * (r / R_BOWL) ** params.BOWL_PROFILE_EXP
    return params.WALL_LEDGE_SLOPE


def _old_dish_height(r, params):
    if getattr(params, "STADIUM_SHAPE", "bowl") == "box":
        return 0.0
    R_BOWL = params.R_BOWL_MM
    z_rim = params.BOWL_WALL_SLOPE * R_BOWL / (params.BOWL_PROFILE_EXP + 1.0)
    if r <= R_BOWL:
        return z_rim * (r / R_BOWL) ** (params.BOWL_PROFILE_EXP + 1.0)
    return z_rim + (r - R_BOWL) * params.WALL_LEDGE_SLOPE


def _old_dish_curvature(r, params):
    if getattr(params, "STADIUM_SHAPE", "bowl") == "box":
        return 0.0
    if r > params.R_BOWL_MM:
        return 0.0
    p = params.BOWL_PROFILE_EXP
    if p == 0.0:
        return 0.0
    return params.BOWL_WALL_SLOPE * p \
        * (max(r, 1e-9) / params.R_BOWL_MM) ** (p - 1.0) / params.R_BOWL_MM


def _old_radial_accel(r, params):
    zp = _old_dish_slope(r, params)
    return -G * zp / (1.0 + zp * zp) if zp else 0.0


def crit6_default_is_noop(params, n_probe=4000):
    """At its defaults, Phase 2 is a strict no-op.

    Not "close" — the same arithmetic. Both new dials default to the
    collapsing value (`SURFACE_CONSTRAINT = 0`, `WALL_RIM_SLOPE ==
    WALL_LEDGE_SLOPE`), so `dish_slope`/`dish_height`/`dish_curvature` and
    the step-2c acceleration must all equal an inline re-implementation of
    the pre-Phase-2 versions, exactly, at every radius across all three
    zones and out past the boundary — and for the box shape, where every one
    of them is identically zero.

    This is what lets the 18 pre-existing gates stand as the regression
    evidence for this landing (criterion 7 runs the three closest ones)."""
    base = clone_params(params)
    if getattr(base, "WALL_RIM_SLOPE", 0.0) != getattr(base, "WALL_LEDGE_SLOPE", 0.0):
        return {"pass": False, "why": "shipped WALL_RIM_SLOPE != WALL_LEDGE_SLOPE"}
    if getattr(base, "SURFACE_CONSTRAINT", 0):
        return {"pass": False, "why": "shipped SURFACE_CONSTRAINT != 0"}
    worst = {"slope": 0.0, "height": 0.0, "curv": 0.0, "accel": 0.0}
    configs = [
        clone_params(base),
        clone_params(base, WALL_LEDGE_SLOPE=0.15, WALL_RIM_SLOPE=0.15,
                     R_WALL_MM=base.R_BOWL_MM + 20.0),
        clone_params(base, STADIUM_SHAPE="box"),
    ]
    for p in configs:
        r_hi = getattr(p, "R_OUT_MM", 180.0) * 1.5
        for i in range(n_probe + 1):
            r = r_hi * i / n_probe
            for key, new, old in (
                    ("slope", battle.dish_slope(r, p), _old_dish_slope(r, p)),
                    ("height", battle.dish_height(r, p), _old_dish_height(r, p)),
                    ("curv", battle.dish_curvature(r, p), _old_dish_curvature(r, p)),
                    ("accel", battle.surface_radial_accel(r, 400.0, 900.0, p),
                     _old_radial_accel(r, p))):
                worst[key] = max(worst[key], abs(new - old))
    return {"pass": all(v == 0.0 for v in worst.values()),
            "worst_abs_diff": worst, "n_probe": n_probe,
            "configs": ["shipped", "sloped apron", "box"]}


def crit7_umbrella(params_path, skip=False):
    """`dish_slope`/`dish_height`/`dish_curvature` and step 2c are read by
    every mode in the engine, so the three stadium-shaped gates run in full.
    Criterion 6 is the argument that this can't fail; this is the check that
    the argument is true."""
    if skip:
        return {"pass": True, "detail": "skipped (--skip-umbrella)"}
    py = sys.executable
    cmds = [
        [py, os.path.join(SIM_DIR, "score_stadium.py"), "--params", params_path],
        [py, os.path.join(SIM_DIR, "score_wall.py"), "--params", params_path],
        [py, os.path.join(SIM_DIR, "score_box_stadium.py"), "--params", params_path],
    ]
    detail, ok = {}, True
    for cmd in cmds:
        r = subprocess.run(cmd, cwd=REPO_DIR, capture_output=True, text=True)
        detail[os.path.basename(cmd[1])] = r.returncode
        ok = ok and r.returncode == 0
    return {"pass": ok, "detail": detail}


# --------------------------------------------------------------------------
# Anti-gaming self-tests (run FIRST; abort loudly if the scorer would pass)
# --------------------------------------------------------------------------
def self_tests(params):
    """Each severs ONE mechanism this gate is supposed to be measuring and
    asserts the relevant criterion goes red. A criterion that passes with its
    own mechanism removed is measuring nothing."""
    failures = []
    real = battle.surface_radial_accel

    # S1 — sever the radial EFFECTIVE MASS. Keep gravity and the curvature
    # choke; drop only the (1+z'^2) division and the z'^2*v_phi^2/r term, so
    # the banked balance reverts to sin*cos. Criterion 2 must go red.
    def no_eff_mass(r, rdot, v_phi, params_):
        if not getattr(params_, "SURFACE_CONSTRAINT", 0):
            return real(r, rdot, v_phi, params_)
        zp = battle.dish_slope(r, params_)
        if zp == 0.0:
            return 0.0
        zpp = battle.dish_curvature(r, params_)
        return -(zp * (G + zpp * rdot * rdot)) / (1.0 + zp * zp)

    battle.surface_radial_accel = no_eff_mass
    try:
        if crit2_banked_turn(params)["pass"]:
            failures.append("S1: crit2 passed with the radial effective mass severed")
    finally:
        battle.surface_radial_accel = real

    # S2 — sever the WALL-CURVATURE choke, -z'*z''*rdot^2. It is exactly the
    # term that makes the constrained energy an integral of the motion, so
    # criterion 5's energy half must go red.
    def no_curvature(r, rdot, v_phi, params_):
        if not getattr(params_, "SURFACE_CONSTRAINT", 0):
            return real(r, rdot, v_phi, params_)
        zp = battle.dish_slope(r, params_)
        if zp == 0.0:
            return 0.0
        return -(zp * G + zp * zp * v_phi * v_phi / max(r, 1e-9)) / (1.0 + zp * zp)

    battle.surface_radial_accel = no_curvature
    try:
        if crit5_emergent_ringout(params)["pass"]:
            failures.append("S2: crit5 passed with the wall-curvature term severed")
    finally:
        battle.surface_radial_accel = real

    # S3 — sever the WALL BAND itself: force every config back to the flat
    # constant-slope strip. Criterion 4's containment ceiling then cannot
    # grow with WALL_RIM_SLOPE, because the surface stops depending on it.
    real_slope, real_height, real_curv = (battle.dish_slope, battle.dish_height,
                                          battle.dish_curvature)

    def _past_dish(r, params_):
        return (r > getattr(params_, "R_BOWL_MM", 160.0)
                and getattr(params_, "STADIUM_SHAPE", "bowl") != "box")

    def flat_slope(r, params_):
        return (getattr(params_, "WALL_LEDGE_SLOPE", 0.0) if _past_dish(r, params_)
                else real_slope(r, params_))

    def flat_height(r, params_):
        if not _past_dish(r, params_):
            return real_height(r, params_)
        R_BOWL = params_.R_BOWL_MM
        return real_height(R_BOWL, params_) \
            + (r - R_BOWL) * getattr(params_, "WALL_LEDGE_SLOPE", 0.0)

    def flat_curv(r, params_):
        return 0.0 if _past_dish(r, params_) else real_curv(r, params_)

    battle.dish_slope, battle.dish_height, battle.dish_curvature = (
        flat_slope, flat_height, flat_curv)
    try:
        # Two rims is enough to kill monotonicity, and this severing test is
        # the most expensive thing in the gate.
        if crit4_containment_ceiling(params, rims=(0.4, 10.0))["pass"]:
            failures.append("S3: crit4 passed with the wall band severed")
    finally:
        battle.dish_slope, battle.dish_height, battle.dish_curvature = (
            real_slope, real_height, real_curv)

    # S4 — anti-gaming on the no-op check: give the wall band a non-collapsing
    # default and confirm criterion 6 notices. Without this, crit6 could be
    # passing because it compares two copies of the same broken thing.
    poisoned = clone_params(params, WALL_RIM_SLOPE=getattr(params, "WALL_LEDGE_SLOPE", 0.0) + 3.0,
                            R_WALL_MM=getattr(params, "R_BOWL_MM", 160.0) + 10.0)
    if crit6_default_is_noop(poisoned, n_probe=400)["pass"]:
        failures.append("S4: crit6 passed against a deliberately non-collapsing wall band")

    return failures


# --------------------------------------------------------------------------
# Report
# --------------------------------------------------------------------------
def score(props_path, params_path, skip_umbrella=False):
    global PROPS
    PROPS = json.load(open(os.path.join(REPO_DIR, props_path)
                           if not os.path.isabs(props_path) else props_path))
    params = load_params(params_path)

    fails = self_tests(params)
    if fails:
        print("SCORER CORRUPTION — severed mechanisms went undetected:")
        for f in fails:
            print(f"  {f}")
        sys.exit(2)

    r1 = crit1_matches_lagrangian(params)
    r2 = crit2_banked_turn(params)
    r3 = crit3_banked_normal_force(params)
    r4 = crit4_containment_ceiling(params)
    r5 = crit5_emergent_ringout(params)
    r6 = crit6_default_is_noop(params)
    r7 = crit7_umbrella(params_path, skip=skip_umbrella)

    results = [r1, r2, r3, r4, r5, r6, r7]
    n_pass = sum(1 for r in results if r["pass"])
    tag = lambda r: "[PASS]" if r["pass"] else "[FAIL]"
    w = 74

    print(f"\nSTADIUM GEOMETRY SCORE REPORT — {PROPS.get('name', 'A')}")
    print("=" * w)
    print(f"{tag(r1)} 1. Matches the Lagrangian   worst rel err "
          f"{r1['worst_rel_err']:.2e} over {r1['n_samples']} samples "
          f"(bound {r1['bound']:.0%})")
    print(f"{tag(r2)} 2. Banked-turn balance      "
          + "; ".join(f"rim {row['rim']:.0f}: banked v={row['v_banked']:.0f} "
                      f"drift {row['drift_banked_mm']:.1f}mm vs old-balance "
                      f"drift {row['drift_naive_mm']:.1f}mm"
                      for row in r2["rows"]))
    print(f"{tag(r3)} 3. N = m*g/cos(beta)        "
          + "; ".join(f"z'={row['slope']}: N/mg={row['N_over_mg']:.4f} "
                      f"(1/cos={row['one_over_cos']:.4f})" for row in r3["rows"][:3])
          + f"  worst rel err {max(row['rel_err'] for row in r3['rows']):.1e}")
    print(f"{tag(r4)} 4. Containment ceiling      "
          f"rims {r4['rims']}")
    print(f"                                exact {r4['exact_mm_s']} mm/s (monotone="
          f"{r4['exact_monotone']})")
    print(f"                                old   {r4['old_mm_s']} mm/s (peaks at "
          f"{r4['old_peak_mm_s']} then falls={r4['old_peaks_then_falls']})")
    print(f"                                holds the {r4['drive_ceiling_mm_s']:.0f} mm/s "
          f"drive ceiling: {r4['holds_drive']}  ({r4['ratio_at_steepest']}x the old model)")
    print(f"{tag(r5)} 5. Emergent ring-out        climb {r5['climb_mm']}mm -> "
          f"v_escape predicted {r5['v_escape_predicted']} measured "
          f"{r5['v_escape_measured']} mm/s ({r5['rel_err']:.1%}); "
          f"energy drift {r5['worst_energy_drift']:.2e}")
    if "worst_abs_diff" in r6:
        print(f"{tag(r6)} 6. Default is a strict no-op  worst abs diff "
              f"{r6['worst_abs_diff']} over {r6['n_probe']} radii x "
              f"{len(r6['configs'])} configs")
    else:
        print(f"{tag(r6)} 6. Default is a strict no-op  ({r6.get('why')})")
    print(f"{tag(r7)} 7. No regression            {r7['detail']}")
    print("=" * w)
    verdict = "PASS" if n_pass == len(results) else f"{n_pass}/{len(results)} PASS"
    print(f"RESULT: {verdict}")
    return n_pass == len(results)


def main():
    ap = argparse.ArgumentParser(description="Score the stadium geometry gate")
    ap.add_argument("--props", default="props.json")
    ap.add_argument("--params", default="sim/params.py")
    ap.add_argument("--skip-umbrella", action="store_true",
                    help="skip the regression sweep (criterion 7)")
    args = ap.parse_args()
    sys.exit(0 if score(args.props, args.params, args.skip_umbrella) else 1)


if __name__ == "__main__":
    main()
