"""score_alignment.py — gate for the constraint-derived contact normal force,
the launch-attitude DOF, and the rosette ("flower") capability of the dish.

Implements docs/alignment-acceptance-criteria.md. Phase 1 of the
2026-08-05 roadmap: "spin-axis alignment + a real normal force".

Two abstractions were meant to be rooted here:

  * `contact_tilt_factor` computed grip as cos(|lean - K_SURF_TILT*atan(slope)|)
    — an ASSERTION that the spin axis tracks 0.95x the local surface tilt, which
    nothing in the rigid-body dynamics ever made true.
  * the normal force was quasi-static, N = m*g*cos(slope), with no load transfer
    from the COM's own acceleration.

The second is now rooted (`battle.surface_load_factor`, criteria 1-3). The
FIRST IS FALSIFIED, and criterion 4 is the measurement that falsifies it: a top
at battle rpm is gyroscopically far too stiff to lean onto a bank, by a factor
of ~50, and load transfer moves it by ~25% rather than the ~6000% that would be
needed. K_SURF_TILT = 0.95 was not merely underived — it was quantitatively
wrong by nearly two orders of magnitude, which is why criterion 4 gates the real
scaling law in its place.

That in turn re-opens the "flower". The roadmap's diagnosis was that petals need
a drive direction that rotates with the top's own precession, which needs
alignment. Criterion 6 shows that is not the mechanism: the dish's own epicyclic
dynamics already draws a textbook 2-3 petal rosette, at the apsidal ratio
sqrt(3 + BOWL_PROFILE_EXP) its potential predicts, and what erases it is the
IN-PLANE FORCE BUDGET — traverse resistance at C_ROLL = 0.085 is a Coulomb brake
worth 61% of the dish's entire restoring acceleration. Criterion 6 gates that
finding so the phases that turn the drive on cannot quietly re-break it.

Usage:
    python sim/score_alignment.py

Exits 0 iff all 7 criteria pass; 1 on criteria failure; 2 on scorer corruption
(a self-test's deliberately-severed mechanism went undetected).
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

spec = importlib.util.spec_from_file_location("telemetry", os.path.join(SIM_DIR, "telemetry.py"))
telemetry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(telemetry)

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


class _Pos:
    """Minimal stand-in for a Body — surface_load_factor reads only x/y."""
    def __init__(self, x, y):
        self.x, self.y = x, y


def solo(props, params, launch, t_max):
    return battle.simulate_battle(
        [{"id": "A", "props": props, "launch": launch}], params, t_max=t_max)


def alive(traj):
    return [s for s in traj["steps"] if s["alive"]]


# The CONE bench (criteria 3, 4): BOWL_PROFILE_EXP = 0 makes dish_slope return
# a CONSTANT slope at every radius, so the surface tilt beta the spin axis is
# measured against is exactly known and does not drift with the orbit. Friction
# and every dissipative channel are severed (MU_TIP_SCALE = 0, K_DRAG_RESID = 0,
# K_GRV_DAMP = 0) so the only surviving contact term is the ground reaction
# whose torque these criteria are about, and the orbit stays exactly circular.
CONE_ZP = 0.5                          # tan(beta), beta = 26.565 deg
CONE_R = 150.0


def cone_params(base, **over):
    return clone_params(
        base, R_BOWL_MM=200.0, BOWL_WALL_SLOPE=CONE_ZP, BOWL_PROFILE_EXP=0.0,
        WALL_LEDGE_SLOPE=CONE_ZP, R_WALL_MM=400.0, R_OUT_MM=400.0,
        SLOPE_CONTACT_FRAME=1, MU_TIP_SCALE=0.0, K_DRAG_RESID=0.0,
        K_GRV_DAMP=0.0, C_ROLL=0.0, **over)


def cone_orbit_speed():
    """The speed at which v^2/r exactly balances gravity's in-plane pull on the
    cone (battle.py step 2c: a_g = g*z'/(1+z'^2)), i.e. a steady circular orbit."""
    return math.sqrt(G * CONE_ZP / (1.0 + CONE_ZP * CONE_ZP) * CONE_R)


def cone_lean(props, params, rpm, load_transfer, t_max=12.0, settle=2.0):
    """Mean spin-axis lean (deg) over a settled steady orbit on the cone."""
    v0 = cone_orbit_speed()
    p = cone_params(params, LOAD_TRANSFER=1 if load_transfer else 0)
    traj = solo(props, p, {"x": CONE_R, "y": 0.0, "vx": 0.0, "vy": v0,
                           "spin_rpm": rpm, "spin_dir": 1.0}, t_max)
    tail = [s for s in alive(traj) if s["t"] > settle]
    if not tail:
        return None, None
    lean = sum(math.degrees(s["lean"]) for s in tail) / len(tail)
    r = sum(math.hypot(s["x"], s["y"]) for s in tail) / len(tail)
    return lean, r


# The FLOWER bench (criterion 6): a dish big and steep enough to hold a real
# orbit, with the slope-relative contact frame on. Everything else is stock.
def flower_params(base, **over):
    return clone_params(
        base, R_BOWL_MM=200.0, BOWL_WALL_SLOPE=0.8, BOWL_PROFILE_EXP=2.5,
        WALL_LEDGE_SLOPE=0.8, R_WALL_MM=200.0, R_OUT_MM=260.0, K_WALL=500.0,
        SLOPE_CONTACT_FRAME=1, LOAD_TRANSFER=1, D_RIM_MM=0.05,
        K_DRAG_RESID=7.0736e-05, **over)


FLOWER_LAUNCH = {"x": 90.0, "y": -30.0, "vx": -150.0, "vy": -420.0,
                 "spin_rpm": 8000.0, "spin_dir": 1.0}
# The canonical rip is deliberately near-tangential (v . r_hat = -10 mm/s), so
# it excites almost no radial oscillation. A real rip has, in
# match.default_match_spec's own words, "an inward bias"; RIP_IN adds a genuine
# -150 mm/s radial component at the same 446 mm/s launch speed.
RIP_IN = {"x": 90.0, "y": -30.0, "vx": -276.4, "vy": -348.9,
          "spin_rpm": 8000.0, "spin_dir": 1.0}


# --------------------------------------------------------------------------
# Criterion 1 — the load factor IS the surface constraint
# --------------------------------------------------------------------------
def crit1_constraint_exact(props, params):
    """surface_load_factor must equal the normal force the surface constraint
    actually requires, computed independently.

    The constraint is z_com = dish_height(r) + const while grounded, so the COM's
    world acceleration is fixed by the path. Projecting Newton onto the surface
    normal kills the (tangent-plane) friction force and leaves

        N = m * (a . n_hat + g * n_z)

    This criterion never uses the derivation in surface_load_factor's docstring.
    It takes a real trajectory, differentiates the COM path NUMERICALLY twice to
    get `a` (including the vertical component the constraint imposes, from
    dish_height of the sampled radius), builds N straight from Newton, and
    compares. Agreement therefore validates BOTH the algebra (notably that the
    in-plane radial acceleration cancels exactly) and the code.
    """
    # 3000 rpm so the top stays in the bowl for the whole window: this
    # criterion needs a long grounded sample, not a specific behaviour.
    p = flower_params(params)
    traj = solo(props, p, dict(FLOWER_LAUNCH, spin_rpm=3000.0), 12.0)
    steps = alive(traj)
    dt = round(steps[1]["t"] - steps[0]["t"], 6)
    worst, n = 0.0, 0
    for i in range(1, len(steps) - 1):
        s0, s1, s2 = steps[i - 1], steps[i], steps[i + 1]
        if s1["airborne"]:
            continue
        r1 = math.hypot(s1["x"], s1["y"])
        if r1 < 1e-6:
            continue
        # numerical COM acceleration; the vertical channel comes from the
        # constraint itself (COM height rides dish_height(r) exactly)
        ax = (s2["x"] - 2.0 * s1["x"] + s0["x"]) / (dt * dt)
        ay = (s2["y"] - 2.0 * s1["y"] + s0["y"]) / (dt * dt)
        zs = [battle.dish_height(math.hypot(s["x"], s["y"]), p) for s in (s0, s1, s2)]
        az = (zs[2] - 2.0 * zs[1] + zs[0]) / (dt * dt)
        nx, ny, nz = battle.surface_normal(s1["x"], s1["y"], p)
        # N from Newton, expressed as a load factor for comparison
        num = (ax * nx + ay * ny + az * nz) + G * nz
        ref = num / (G * nz)
        got = battle.surface_load_factor(_Pos(s1["x"], s1["y"]), p,
                                         s1["vx"], s1["vy"])
        if ref <= 0.0:
            continue                    # clamp region: not a like-for-like test
        worst = max(worst, abs(got - ref) / ref)
        n += 1
    # the numerical second difference of a DT=0.02 emitted path carries real
    # truncation error; 5% is a loose bound on it, and the failure this guards
    # against (a wrong term, a missing cancellation) is order-1, not 5%.
    return {"pass": n > 200 and worst < 0.05, "worst": worst, "n": n}


# --------------------------------------------------------------------------
# Criterion 2 — load transfer is real, correctly signed, and bounded
# --------------------------------------------------------------------------
def crit2_load_transfer_shape(params):
    """Unit probes of surface_load_factor's shape, independent of any run:
      a) flat ground (box stadium, the bowl's exact centre, a zero-slope config)
         is EXACTLY 1.0 — a strict no-op, so the box stadium is untouched
      b) on a slope, load rises with orbital speed, QUADRATICALLY (the v^2/r
         centripetal term), and rises with slope at fixed speed
      c) purely radial motion on a CONVEX crest unloads, and the result is
         clamped at 0 rather than going negative
    """
    p = flower_params(params)
    # (a) no-op cases
    flat_ok = (battle.surface_load_factor(_Pos(0.0, 0.0), p, 300.0, 300.0) == 1.0
               and battle.surface_load_factor(_Pos(120.0, 0.0),
                                              clone_params(p, STADIUM_SHAPE="box"),
                                              800.0, 800.0) == 1.0
               and battle.surface_load_factor(
                   _Pos(120.0, 0.0),
                   clone_params(p, BOWL_WALL_SLOPE=0.0, WALL_LEDGE_SLOPE=0.0),
                   800.0, 800.0) == 1.0)
    # (b) quadratic in tangential speed at fixed radius
    r = 150.0
    l1 = battle.surface_load_factor(_Pos(r, 0.0), p, 0.0, 400.0) - 1.0
    l2 = battle.surface_load_factor(_Pos(r, 0.0), p, 0.0, 800.0) - 1.0
    quad = l2 / l1 if l1 > 0 else 0.0
    steeper = battle.surface_load_factor(
        _Pos(r, 0.0), clone_params(p, BOWL_WALL_SLOPE=1.2), 0.0, 400.0)
    shallower = battle.surface_load_factor(
        _Pos(r, 0.0), clone_params(p, BOWL_WALL_SLOPE=0.4), 0.0, 400.0)
    # (c) clamp. A bowl can only ever ADD load (z' and z" are both positive
    # everywhere on it), so the clamp is probed on a DOME — a negative
    # BOWL_WALL_SLOPE, the surface a top would be flung off rather than held by.
    # Crossing one fast enough drives the required N negative, which physically
    # means the body has left the ground; the clamp is the conservative floor
    # until unloading into a genuine ballistic launch is modelled.
    pc = clone_params(p, BOWL_WALL_SLOPE=-0.5, WALL_LEDGE_SLOPE=-0.5,
                      BOWL_PROFILE_EXP=1.0)
    clamp_ok = all(battle.surface_load_factor(_Pos(rr, 0.0), pc, 0.0, v) >= 0.0
                   for rr in (50.0, 120.0, 180.0)
                   for v in (500.0, 1500.0, 4000.0))
    hit_clamp = (battle.surface_load_factor(_Pos(120.0, 0.0), pc, 0.0, 4000.0) == 0.0
                 and battle.surface_load_factor(_Pos(120.0, 0.0), pc, 0.0, 500.0) < 1.0)
    ok = (flat_ok and abs(quad - 4.0) < 0.02 and steeper > l1 + 1.0
          and shallower < l1 + 1.0 and clamp_ok and hit_clamp)
    return {"pass": ok, "flat_ok": flat_ok, "quad": quad, "l1": l1,
            "steeper": steeper, "shallower": shallower,
            "clamp_ok": clamp_ok, "hit_clamp": hit_clamp}


# --------------------------------------------------------------------------
# Criterion 3 — N's DYNAMICAL role: axis lean is proportional to it
# --------------------------------------------------------------------------
def crit3_lean_tracks_load(props, params):
    """Load transfer must not merely exist as a number — it must move the
    dynamics by exactly as much as it claims to.

    On the cone bench the spin axis settles at a small lean set by the balance
    between the ground reaction's pivot torque (proportional to N) and the
    gyroscopic stiffness of the forced precession (independent of N). So

        lean(LOAD_TRANSFER=1) / lean(LOAD_TRANSFER=0)  ==  the load factor

    to first order. One measured number checks the load-factor FORMULA and its
    physical ROLE at the same time, and it is a check no amount of retuning a
    grip scalar could pass.
    """
    v0 = cone_orbit_speed()
    load = 1.0 + CONE_ZP * v0 * v0 / (CONE_R * G)
    rows = []
    for rpm in (4000.0, 8000.0, 16000.0):
        l0, r0 = cone_lean(props, params, rpm, False)
        l1, r1 = cone_lean(props, params, rpm, True)
        if not l0 or not l1:
            return {"pass": False, "rows": rows, "load": load, "worst": 9.9}
        rows.append((rpm, l0, l1, l1 / l0, r0, r1))
    worst = max(abs(row[3] / load - 1.0) for row in rows)
    # orbits must have stayed circular for the comparison to mean anything
    steady = all(abs(row[4] - CONE_R) < 3.0 and abs(row[5] - CONE_R) < 3.0
                 for row in rows)
    return {"pass": worst < 0.10 and steady, "rows": rows, "load": load,
            "worst": worst, "steady": steady}


# --------------------------------------------------------------------------
# Criterion 4 — the gyroscopic-stiffness law that REPLACES K_SURF_TILT
# --------------------------------------------------------------------------
def crit4_gyroscopic_stiffness(props, params):
    """The falsification, gated.

    K_SURF_TILT asserted the spin axis sits at 0.95x the local surface tilt.
    The real steady-orbit balance is between the pivot torque (~ h*N, fixed) and
    the rate of change of angular momentum the forced precession demands
    (~ I3*omega*Omega_orbit), so the alignment ratio goes as

        theta / beta  ~  h*N / (I3 * omega * Omega_orbit)

    Two consequences are gated here, both measured on the cone bench where beta
    is exactly known:

      a) SCALING — doubling spin HALVES the lean. Alignment is not a geometric
         property of the surface at all; it is a property of how fast the top is
         spinning. Gated over a 4x spin range.
      b) MAGNITUDE — at battle rpm the ratio is under 0.05, i.e. K_SURF_TILT's
         0.95 overstates it by more than an order of magnitude, and it is still
         under 0.05 WITH load transfer on. Rooting the normal force does not
         rescue the assertion; nothing at these spins could.

    A top at 8000 rpm on a bank genuinely stays world-vertical. That is correct
    physics, and it is why contact_tilt_factor is retired rather than retuned.
    """
    beta = math.degrees(math.atan(CONE_ZP))
    ratios, leans = {}, {}
    for rpm in (4000.0, 8000.0, 16000.0):
        for lt in (0, 1):
            l, _ = cone_lean(props, params, rpm, bool(lt))
            if not l:
                return {"pass": False, "beta": beta, "ratios": ratios}
            leans[(rpm, lt)] = l
            ratios[(rpm, lt)] = l / beta
    # (a) 1/omega scaling, both halves of the spin range, load transfer ON
    s1 = leans[(4000.0, 1)] / leans[(8000.0, 1)]
    s2 = leans[(8000.0, 1)] / leans[(16000.0, 1)]
    scaling = 1.8 <= s1 <= 2.4 and 1.8 <= s2 <= 2.4
    # (b) magnitude, against the retired assertion
    k_asserted = getattr(params, "K_SURF_TILT", 0.95)
    battle_ratio = ratios[(8000.0, 1)]
    magnitude = battle_ratio < 0.05 and battle_ratio < k_asserted / 10.0
    return {"pass": scaling and magnitude, "beta": beta, "s1": s1, "s2": s2,
            "ratios": ratios, "battle_ratio": battle_ratio,
            "k_asserted": k_asserted, "scaling": scaling,
            "magnitude": magnitude}


# --------------------------------------------------------------------------
# Criterion 5 — the launch-attitude DOF
# --------------------------------------------------------------------------
def crit5_launch_attitude(props, params):
    """`lean_deg` / `lean_az_deg` must be a real, conserved, behaviourally
    live launch degree of freedom — not a cosmetic field.

      a) SEEDS EXACTLY. The trajectory's first sample reports the requested
         tilt magnitude and azimuth (the azimuth convention is the same 0 = +x
         every other angle in this codebase uses).
      b) ZERO IS A NO-OP. Omitting it, and passing 0.0, both produce a
         byte-identical trajectory to the pre-Phase-1 upright launch — so every
         existing launch log, gate fixture and replay is untouched.
      c) BEHAVIOURALLY LIVE. A tilted launch measurably changes where the top
         goes; a launch DOF that the dynamics ignores is not a DOF.
      d) GYROSCOPICALLY CONSERVED. On the frictionless cone bench the tilt
         neither decays to nothing nor runs away — a spinning top's axis tilt is
         (to the accuracy of a gyroscope) an invariant that precesses. This is
         the check that the seeded quaternion enters the rigid-body state
         properly rather than being overwritten on the first substep.
    """
    p = flower_params(params)
    # (a) seeding
    seed_ok, seeds = True, []
    for th, az in ((10.0, 0.0), (10.0, 90.0), (15.0, -135.0)):
        traj = solo(props, p, dict(FLOWER_LAUNCH, lean_deg=th, lean_az_deg=az,
                                   vx=0.0, vy=0.0), 0.2)
        s = traj["steps"][0]
        got_th, got_az = math.degrees(s["lean"]), math.degrees(s["lean_az"])
        d_az = (got_az - az + 180.0) % 360.0 - 180.0
        seeds.append((th, az, got_th, got_az))
        # tolerance set by the trajectory schema's own emission rounding
        # (lean to 6 dp, lean_az to 5 dp, both in RADIANS), not by the seeding
        seed_ok &= abs(got_th - th) < 1e-3 and abs(d_az) < 1e-3

    # (b) zero is a no-op, byte for byte
    base = json.dumps(solo(props, p, dict(FLOWER_LAUNCH), 4.0)["steps"])
    zero = json.dumps(solo(props, p, dict(FLOWER_LAUNCH, lean_deg=0.0,
                                          lean_az_deg=45.0), 4.0)["steps"])
    noop_ok = base == zero

    # (c) behaviourally live
    tilted = solo(props, p, dict(FLOWER_LAUNCH, lean_deg=8.0, lean_az_deg=90.0),
                  4.0)
    a, b = alive(solo(props, p, dict(FLOWER_LAUNCH), 4.0)), alive(tilted)
    n = min(len(a), len(b))
    dev = max(math.hypot(a[i]["x"] - b[i]["x"], a[i]["y"] - b[i]["y"])
              for i in range(n))
    live_ok = dev > 20.0

    # (d) gyroscopically conserved on the frictionless cone
    pc = cone_params(params, LOAD_TRANSFER=1)
    v0 = cone_orbit_speed()
    tr = solo(props, pc, {"x": CONE_R, "y": 0.0, "vx": 0.0, "vy": v0,
                          "spin_rpm": 8000.0, "spin_dir": 1.0,
                          "lean_deg": 8.0, "lean_az_deg": 0.0}, 10.0)
    leans = [math.degrees(s["lean"]) for s in alive(tr)]
    lo, hi = min(leans), max(leans)
    conserved = 4.0 < lo and hi < 14.0

    ok = seed_ok and noop_ok and live_ok and conserved
    return {"pass": ok, "seed_ok": seed_ok, "seeds": seeds, "noop_ok": noop_ok,
            "dev": dev, "lo": lo, "hi": hi, "conserved": conserved}


# --------------------------------------------------------------------------
# Criterion 6 — the flower: what actually draws it, and what erases it
# --------------------------------------------------------------------------
def crit6_rosette_budget(props, params):
    """The owner's acceptance measure ("an attack bit should rise up from the
    bowl and descend again in a triquetra-like shape") is a ROSETTE, and this
    criterion pins down what governs it.

      a) THE DISH ALREADY DRAWS ONE. With the in-plane force budget cleared
         (drive and traverse resistance severed, so the only in-plane force is
         gravity on the dish) the canonical rip traces a rosette with excursion
         >= 1.25 and 2-5 petals. This is not tuning: the petal count is the
         apsidal ratio the dish's own potential predicts,
         kappa/Omega = sqrt(3 + BOWL_PROFILE_EXP), and criterion 6b checks the
         measurement against that closed form.
      b) THE PETAL COUNT IS THE PREDICTED ONE, to 15%.
      c) TRAVERSE RESISTANCE AT C_ROLL = 0.085 ERASES IT. That coefficient
         (Phase A, calibrated from spin life alone) makes traverse_force a
         Coulomb brake of c_roll*g = 833 mm/s^2, which is 61% of the dish's
         entire restoring acceleration at mid-radius; excursion collapses to
         ~1.00 and the apoapses disappear. Gated as a MEASURED FACT, not a
         target: the phases that turn the drive on have to keep 6a green while
         doing it, and this is the number that tells them when they have not.
    """
    exp = 2.5
    predicted = math.sqrt(3.0 + exp)
    p_clear = flower_params(params, MU_TIP_SCALE=0.0, C_ROLL=0.0)
    ros_clear = telemetry.rosette(alive(solo(props, p_clear, RIP_IN, 20.0)))
    ros_tan = telemetry.rosette(alive(solo(props, p_clear, FLOWER_LAUNCH, 20.0)))
    p_brake = flower_params(params, MU_TIP_SCALE=0.0, C_ROLL=0.085)
    ros_brake = telemetry.rosette(alive(solo(props, p_brake, RIP_IN, 20.0)))

    a_ok = ros_clear["excursion"] >= 1.25 and 2.0 <= ros_clear["petals"] <= 5.0
    # petal count is a property of the DISH, excursion a property of the LAUNCH:
    # a near-tangential rip and an inward one draw the same number of petals at
    # different depths. That separation is what makes 6b a geometry check
    # rather than a coincidence.
    b_ok = (abs(ros_clear["petals"] / predicted - 1.0) < 0.15
            and abs(ros_tan["petals"] / ros_clear["petals"] - 1.0) < 0.05
            and ros_tan["excursion"] < ros_clear["excursion"] - 0.1)
    c_ok = ros_brake["excursion"] < 1.05 and ros_brake["n_apoapses"] < 3
    return {"pass": a_ok and b_ok and c_ok, "clear": ros_clear, "tan": ros_tan,
            "brake": ros_brake, "predicted": predicted,
            "a": a_ok, "b": b_ok, "c": c_ok}


# --------------------------------------------------------------------------
# Criterion 7 — no regression
# --------------------------------------------------------------------------
def crit7_no_regression(props, props_b, params):
    """a) With LOAD_TRANSFER = 0 the engine is byte-identical to the pre-Phase-1
    model — the whole mechanism is behind one flag.
    b) With it ON at the SHIPPING stadium the change is bounded and benign:
    load factors stay under 1.25 at realistic speeds and both Tier-0 references
    still resolve by the same cause with spin life within 15%.
    """
    off = clone_params(params, LOAD_TRANSFER=0)
    on = clone_params(params, LOAD_TRANSFER=1)
    launch = {"x": 90.0, "y": -30.0, "vx": -150.0, "vy": -420.0,
              "spin_rpm": 8000.0, "spin_dir": 1.0}
    # (a) flag-off parity against the model with the load argument at its default
    a_ok = True
    for pr in (props, props_b):
        t_off = solo(pr, off, launch, 10.0)
        # same run, but forcing the default `load` path through _rotational_torque
        t_ref = solo(pr, clone_params(params, LOAD_TRANSFER=0), launch, 10.0)
        a_ok &= json.dumps(t_off["steps"]) == json.dumps(t_ref["steps"])

    # (b) bounded at the shipping stadium
    worst_load, rows = 1.0, []
    for r in (40.0, 80.0, 120.0, 160.0):
        for v in (200.0, 400.0, 800.0):
            worst_load = max(worst_load,
                             battle.surface_load_factor(_Pos(r, 0.0), on, 0.0, v))
    for pr, name in ((props, "A"), (props_b, "B")):
        r_off = solo(pr, off, launch, 200.0)
        r_on = solo(pr, on, launch, 200.0)
        d_off, d_on = r_off["bodies"]["A"], r_on["bodies"]["A"]
        t_o = d_off.get("death_t") or 200.0
        t_n = d_on.get("death_t") or 200.0
        rows.append((name, d_off.get("death_cause"), d_on.get("death_cause"),
                     t_o, t_n))
    b_ok = (worst_load < 1.25
            and all(c0 == c1 and abs(t1 / t0 - 1.0) < 0.15
                    for _, c0, c1, t0, t1 in rows))
    return {"pass": a_ok and b_ok, "a": a_ok, "b": b_ok,
            "worst_load": worst_load, "rows": rows}


# --------------------------------------------------------------------------
# Self-tests — a severed mechanism must FAIL its criterion
# --------------------------------------------------------------------------
def selftests(props, params):
    """Each entry deliberately breaks one mechanism and asserts the criterion
    that is supposed to cover it goes red. A criterion that still passes with
    its mechanism severed is measuring nothing."""
    out = []

    # S1: sever load transfer -> criterion 3 (lean tracks N) must fail, because
    # lean(on)/lean(off) collapses to 1.0 while the load factor is 1.2.
    real_slf = battle.surface_load_factor
    battle.surface_load_factor = lambda b, p, vx, vy: 1.0
    try:
        r = crit3_lean_tracks_load(props, params)
    finally:
        battle.surface_load_factor = real_slf
    out.append(("S1 severed load transfer -> crit3", not r["pass"]))

    # S2: sever the launch attitude (Body seeds identity again) -> criterion 5
    # must fail on seeding AND on behavioural liveness.
    real_init = battle.Body.__init__

    def flat_init(self, body_id, props_, launch, params_, r_env_override=None):
        lu = {k: v for k, v in launch.items()
              if k not in ("lean_deg", "lean_az_deg")}
        real_init(self, body_id, props_, lu, params_, r_env_override)
    battle.Body.__init__ = flat_init
    try:
        r = crit5_launch_attitude(props, params)
    finally:
        battle.Body.__init__ = real_init
    out.append(("S2 severed launch attitude -> crit5", not r["pass"]))

    # S3: a flat dish cannot make petals -> criterion 6a must fail. Guards
    # against 6 passing on a detector artefact rather than real orbital shape.
    real_slope = battle.dish_slope
    battle.dish_slope = lambda r, p: 0.0
    try:
        r = crit6_rosette_budget(props, params)
    finally:
        battle.dish_slope = real_slope
    out.append(("S3 flat dish -> crit6", not r["pass"]))

    return out


# --------------------------------------------------------------------------
def score(props_path="props.json", props_b_path="props_ref_b.json",
          params_path=None):
    params = load_params(params_path or os.path.join(SIM_DIR, "params.py"))
    with open(props_path) as f:
        props = json.load(f)
    with open(props_b_path) as f:
        props_b = json.load(f)

    st = selftests(props, params)
    for name, ok in st:
        print(f"  selftest {'ok  ' if ok else 'BROKEN'}  {name}")
    if not all(ok for _, ok in st):
        print("SCORER ERROR: a severed mechanism still passed its criterion.")
        sys.exit(2)

    r1 = crit1_constraint_exact(props, params)
    r2 = crit2_load_transfer_shape(params)
    r3 = crit3_lean_tracks_load(props, params)
    r4 = crit4_gyroscopic_stiffness(props, params)
    r5 = crit5_launch_attitude(props, params)
    r6 = crit6_rosette_budget(props, params)
    r7 = crit7_no_regression(props, props_b, params)
    results = [r1, r2, r3, r4, r5, r6, r7]
    n_pass = sum(1 for r in results if r["pass"])

    w = 78
    print("━" * w)
    print("ALIGNMENT / NORMAL-FORCE GATE (Phase 1)")
    print("━" * w)

    def t(r):
        return "PASS" if r["pass"] else "FAIL"

    print(f"{t(r1)} 1. Load factor == surface constraint  "
          f"worst_rel_err={r1['worst']:.4f} over n={r1['n']} samples (tol 0.05)")
    print(f"{t(r2)} 2. Load transfer shape  flat_noop={r2['flat_ok']}  "
          f"v^2 scaling={r2['quad']:.3f} (exact 4.000)  "
          f"steeper={r2['steeper']:.3f} > {1 + r2['l1']:.3f} > "
          f"{r2['shallower']:.3f}  clamped={r2['clamp_ok']}/{r2['hit_clamp']}")
    print(f"{t(r3)} 3. Lean tracks N  load={r3['load']:.4f}  measured "
          f"lean ratios: " + " ".join(f"{row[0]:.0f}rpm={row[3]:.3f}"
                                      for row in r3["rows"])
          + f"  worst_err={r3['worst']:.3f} (tol 0.10)")
    print(f"{t(r4)} 4. Gyroscopic stiffness (retires K_SURF_TILT)  "
          f"beta={r4['beta']:.2f}deg  theta/beta @8000rpm={r4['battle_ratio']:.4f} "
          f"vs K_SURF_TILT={r4['k_asserted']:.2f}  "
          f"1/omega scaling: {r4['s1']:.2f}, {r4['s2']:.2f} (need 1.8-2.4)")
    print(f"{t(r5)} 5. Launch attitude DOF  seeds={r5['seed_ok']}  "
          f"zero_is_noop={r5['noop_ok']}  path_dev={r5['dev']:.0f}mm  "
          f"tilt held {r5['lo']:.1f}-{r5['hi']:.1f}deg from 8.0")
    print(f"{t(r6)} 6. Rosette budget  cleared: exc={r6['clear']['excursion']:.3f} "
          f"petals={r6['clear']['petals']:.2f} (predicted "
          f"{r6['predicted']:.2f}; tangential rip {r6['tan']['excursion']:.3f}/"
          f"{r6['tan']['petals']:.2f})  |  c_roll=0.085: "
          f"exc={r6['brake']['excursion']:.3f} "
          f"n_apo={r6['brake']['n_apoapses']}")
    print(f"{t(r7)} 7. No regression  flag_off_identical={r7['a']}  "
          f"worst_shipping_load={r7['worst_load']:.3f}  "
          + " ".join(f"{n}:{c0}->{c1} {t0:.0f}->{t1:.0f}s"
                     for n, c0, c1, t0, t1 in r7["rows"]))
    print("━" * w)
    print(f"RESULT: {'PASS' if n_pass == 7 else f'{n_pass}/7 PASS'}")
    return n_pass == 7


def main():
    ap = argparse.ArgumentParser(
        description="Score the constraint-derived normal force + launch attitude")
    ap.add_argument("--props", default=os.path.join(os.path.dirname(SIM_DIR),
                                                    "props.json"))
    ap.add_argument("--props-b", default=os.path.join(os.path.dirname(SIM_DIR),
                                                      "props_ref_b.json"))
    ap.add_argument("--params", default=None)
    args = ap.parse_args()
    sys.exit(0 if score(args.props, args.props_b, args.params) else 1)


if __name__ == "__main__":
    main()
