"""score_tipcontact.py — gate for the unified tip-contact model.

Implements docs/tipcontact-acceptance-criteria.md: 7 criteria anchored to
closed-form sphere/rolling/precession physics, plus 4 anti-gaming self-tests
(S1 fabricated energy, S2 mu=0 never rolls, S3 severed COM coupling — i.e.
exactly today's battle.py torque-only behavior, S4 severed drilling) that run
FIRST and exit 2 if a broken mechanism would still pass. All runs integrate
sim/tipcontact.py's force law through sim/rigidbody.py's full-state rk4_step —
the same composition battle.py's Phase-B swap will use.

Usage:
    python sim/score_tipcontact.py

Exits 0 iff all 7 criteria pass; 1 on criteria failure; 2 on scorer
corruption (a self-test's deliberately-broken mechanism went undetected).
No game code, no params.py, no stadium — flat plane, synthetic geometry only.
"""
import argparse
import math
import sys

import numpy as np

try:
    import rigidbody as rb
    import tipcontact as tc
except ImportError:                                    # pragma: no cover
    from sim import rigidbody as rb
    from sim import tipcontact as tc

G = tc.G_MM_S2
LAM = 5.0                      # slip regularization, mm/s (battle.py's value)

# Sphere ladder (criteria 2, 3): closed-form-friendly uniform sphere.
SPH_R, SPH_M, SPH_MU = 10.0, 10.0, 0.3
SPH_I = (2.0 / 5.0) * SPH_M * SPH_R * SPH_R            # exactly 400 g*mm^2
SPH_I_DIAG = (SPH_I, SPH_I, SPH_I)
SPH_DT = 2e-4     # set by regularized-stick stiffness (~2060 1/s), not accuracy
SPH_T = 0.3

# Leaned-top runs (criteria 4, 5, 6): Tier-0-scale synthetic body.
TOP_M = 44.6
TOP_I = (8500.0, 8500.0, 15680.0)
TOP_MU = 0.135
COM_H = 8.0
SPIN = 300.0
LEAN = 0.15

NEEDLE = tc.make_tip(0.5, 0.2, COM_H)
BALL = tc.make_tip(5.0, 0.5, COM_H)
FLAT = tc.make_tip(4.0, 4.0, COM_H)    # sharp-edged flat: alpha_f = pi/2


# --------------------------------------------------------------------------
# Simulation helpers
# --------------------------------------------------------------------------
def _lean_quat(theta):
    return np.array([math.cos(theta / 2.0), math.sin(theta / 2.0), 0.0, 0.0])


def _simulate(state, geom, mu, I_diag, mass, dt, t_end, wrap=None):
    """Integrate through rigidbody.rk4_step; returns every state (incl. t=0).
    `wrap` optionally wraps the model's torque_force_fn (self-tests only —
    the model itself has no test hooks)."""
    fn = tc.make_torque_force_fn(geom, mu, LAM)
    if wrap is not None:
        fn = wrap(fn)
    states = [state.copy()]
    for _ in range(int(round(t_end / dt))):
        state = rb.rk4_step(state, dt, I_diag, mass, fn)
        states.append(state.copy())
    return states


def _spin_release_state(omega_world):
    """Sphere at rest, spinning about a (generally tilted) world axis."""
    return rb.make_state(omega_body=omega_world)       # q = identity: body==world


def _top_state(geom, lean, spin, precess=0.0):
    """Leaned top spinning about its own axis, optionally seeded at a steady
    precession rate about world z (fast-top consistent seeding)."""
    q = _lean_quat(lean)
    R = rb.quat_to_rotmatrix(q)
    omega_world = np.array([0.0, 0.0, precess]) + \
        (spin - precess * math.cos(lean)) * R[:, 2]
    return rb.make_state(q=q, omega_body=R.T @ omega_world)


def _path_length(states, n=None):
    pos = np.array([rb.pos_of(s) for s in states[:n]])
    return float(np.sum(np.linalg.norm(np.diff(pos, axis=0), axis=1)))


def _fit_rate(series, dt):
    """Slope of an unwrapped angle series (rad/s)."""
    t = np.arange(len(series)) * dt
    return float(np.polyfit(t, np.unwrap(series), 1)[0])


# --------------------------------------------------------------------------
# Shared checks (used by both criteria and self-tests — the score_rigidbody
# _conservation_check sharing pattern)
# --------------------------------------------------------------------------
def _rolling_check(states, dt, omega0_h_vec):
    """Criterion 2a's core: final velocity vs (2/7) R (omega_h x z_up),
    magnitude AND direction, plus lambda-aware time-to-roll."""
    pred_vec = (2.0 / 7.0) * SPH_R * np.cross(
        [omega0_h_vec[0], omega0_h_vec[1], 0.0], [0.0, 0.0, 1.0])[:2]
    pred_mag = float(np.linalg.norm(pred_vec))
    vf = np.array(rb.vel_of(states[-1]))
    vf_mag = float(np.linalg.norm(vf))
    mag_err = abs(vf_mag - pred_mag) / pred_mag if pred_mag > 0 else vf_mag
    cosine = (float(np.dot(vf, pred_vec)) / (vf_mag * pred_mag)
              if vf_mag > 1e-9 and pred_mag > 0 else -1.0)

    sph = tc.sphere_tip(SPH_R)
    slip = [float(np.linalg.norm(tc.contact_slip_world(s, sph)))
            for s in states]
    t_roll = next((i * dt for i, sm in enumerate(slip) if sm < LAM / 2.0), None)
    omega_h = float(np.linalg.norm(omega0_h_vec))
    t_pred = 2.0 * omega_h * SPH_R / (7.0 * SPH_MU * G) if omega_h > 0 else 0.0
    t_err = (abs(t_roll - t_pred) / t_pred
             if (t_roll is not None and t_pred > 0) else float("inf"))
    return {"pass": mag_err < 0.01 and cosine > 0.999 and t_err < 0.03,
            "v_f": vf_mag, "pred": pred_mag, "mag_err": mag_err,
            "cosine": cosine, "t_roll": t_roll, "t_pred": t_pred,
            "t_err": t_err}


def _energy_band_check(E, band_frac):
    """Criterion 7's band core: no between-samples energy increase beyond
    band_frac * E0."""
    rises = np.diff(np.asarray(E))
    worst = float(np.max(rises)) if len(rises) else 0.0
    return {"pass": worst <= band_frac * E[0], "worst_rise_frac": worst / E[0]}


def _energy_series(states, geom, mu, I_diag, mass):
    E = [tc.mechanical_energy(s, I_diag, mass, geom) for s in states]
    P = [tc.dissipation_power(s, I_diag, mass, geom, mu, LAM) for s in states]
    return np.array(E), np.array(P)


# --------------------------------------------------------------------------
# Criteria
# --------------------------------------------------------------------------
def crit1_geometry():
    """Sphere degeneracy, facet/cap continuity, contact-on-plane."""
    rng = np.random.default_rng(20260719)
    sph = tc.sphere_tip(SPH_R)
    worst_sphere = 0.0
    for _ in range(100):
        q = rb.quat_normalize(rng.normal(size=4))
        p_w = rb.quat_to_rotmatrix(q) @ tc.contact_point_body(q, sph)
        worst_sphere = max(worst_sphere, float(np.linalg.norm(
            p_w - np.array([0.0, 0.0, -SPH_R]))))

    geom = tc.make_tip(5.0, 2.0, COM_H)
    af = tc.facet_half_angle(geom)
    eps = 1e-9
    qa, qb = _lean_quat(af - eps), _lean_quat(af + eps)
    pa = rb.quat_to_rotmatrix(qa) @ tc.contact_point_body(qa, geom)
    pb = rb.quat_to_rotmatrix(qb) @ tc.contact_point_body(qb, geom)
    p_jump = float(np.linalg.norm(pa - pb))
    h_jump = abs(tc.com_height(af - eps, geom) - tc.com_height(af + eps, geom))
    # analytic one-sided dh/dtheta at alpha_f (equal iff the lever geometry
    # is right; both forms derived in the acceptance doc)
    hp_facet = -geom.com_h * math.sin(af) + geom.r_flat * math.cos(af)
    hp_cap = (geom.r_curv * math.cos(af) - geom.com_h) * math.sin(af)
    hp_gap = abs(hp_facet - hp_cap)

    # contact lies ON the ground plane in both regimes; flat rim behavior
    on_plane = 0.0
    for th in (0.02, af - 1e-3, af + 1e-3, 0.5, 1.2):
        q = _lean_quat(th)
        pz = float((rb.quat_to_rotmatrix(q) @ tc.contact_point_body(q, geom))[2])
        on_plane = max(on_plane, abs(pz + tc.com_height(th, geom)))
    q = _lean_quat(LEAN)
    p_flat = tc.contact_point_body(q, FLAT)
    rim_err = abs(math.hypot(p_flat[0], p_flat[1]) - FLAT.r_flat)
    h0_err = abs(tc.com_height(0.0, FLAT) - FLAT.com_h)

    return {"pass": (worst_sphere < 1e-9 and p_jump < 1e-6 and h_jump < 1e-6
                     and hp_gap < 1e-6 and on_plane < 1e-9
                     and rim_err < 1e-9 and h0_err < 1e-12),
            "sphere_err": worst_sphere, "p_jump": p_jump, "h_jump": h_jump,
            "hp_gap": hp_gap, "on_plane": on_plane, "rim_err": rim_err}


def crit2_rolling(wrap=None, mu=SPH_MU):
    """Sliding->rolling sphere: (a) spin-release v_f=(2/7)w0*R,
    (b) slide-no-spin v_f=(5/7)v0 — the v_com slip-term kill case."""
    sph = tc.sphere_tip(SPH_R)
    w0 = np.array([100.0, 0.0, 0.0])
    states = _simulate(_spin_release_state(w0), sph, mu, SPH_I_DIAG, SPH_M,
                       SPH_DT, SPH_T, wrap=wrap)
    a = _rolling_check(states, SPH_DT, w0)

    st0 = rb.make_state(vx=1000.0)
    states_b = _simulate(st0, sph, mu, SPH_I_DIAG, SPH_M, SPH_DT, SPH_T,
                         wrap=wrap)
    vf = np.array(rb.vel_of(states_b[-1]))
    pred = (5.0 / 7.0) * 1000.0
    b_mag_err = abs(float(np.linalg.norm(vf)) - pred) / pred
    wf = rb.quat_to_rotmatrix(rb.q_of(states_b[-1])) @ rb.omega_of(states_b[-1])
    axis_pred = np.array([0.0, 1.0, 0.0])              # z_hat x v0_hat(=x)
    wf_n = float(np.linalg.norm(wf))
    b_cos = float(np.dot(wf, axis_pred)) / wf_n if wf_n > 1e-9 else -1.0
    b_pass = b_mag_err < 0.01 and b_cos > 0.999

    return {"pass": a["pass"] and b_pass, "a": a,
            "b_mag_err": b_mag_err, "b_cos": b_cos, "b_pass": b_pass,
            "states_a": states}


def crit3_tilt_sweep():
    """v_f(theta) = (2/7) w0 R sin(theta) — exact for a uniform sphere."""
    sph = tc.sphere_tip(SPH_R)
    full = (2.0 / 7.0) * 100.0 * SPH_R
    rows, ok, vs = [], True, []
    for deg in (90, 75, 60, 45, 30, 15, 5, 0):
        th = math.radians(deg)
        w0 = np.array([100.0 * math.sin(th), 0.0, 100.0 * math.cos(th)])
        states = _simulate(_spin_release_state(w0), sph, SPH_MU, SPH_I_DIAG,
                           SPH_M, SPH_DT, SPH_T)
        vf = np.array(rb.vel_of(states[-1]))
        vmag = float(np.linalg.norm(vf))
        pred = full * math.sin(th)
        err = abs(vmag - pred)
        tol = max(0.01 * pred, 0.005 * full)
        row_ok = err < tol
        if deg > 0:
            pred_dir = np.cross([w0[0], w0[1], 0.0], [0.0, 0.0, 1.0])[:2]
            cosine = float(np.dot(vf, pred_dir)) / (
                vmag * float(np.linalg.norm(pred_dir))) if vmag > 1e-9 else -1.0
            row_ok = row_ok and cosine > 0.999
        # vertical spin component conserved (no drilling patch, no coupling)
        wz_end = float((rb.quat_to_rotmatrix(rb.q_of(states[-1]))
                        @ rb.omega_of(states[-1]))[2])
        if abs(w0[2]) > 1e-9:
            row_ok = row_ok and abs(wz_end - w0[2]) / abs(w0[2]) < 1e-3
        ok = ok and row_ok
        vs.append(vmag)
        rows.append((deg, vmag, pred, err, row_ok))
    monotone = all(vs[i] > vs[i + 1] for i in range(len(vs) - 1))
    worst = max(r[3] / max(0.01 * r[2], 0.005 * full) for r in rows)
    return {"pass": ok and monotone, "rows": rows, "monotone": monotone,
            "worst_tol_frac": worst}


def crit4_drilling(wrap=None):
    """(a) ideal point: exact equilibrium; (b) upright flat: exact linear
    spin-down ramp gating the (2/3) patch factor; (c) real needle facet:
    ~20x slower drain by geometry alone."""
    point = tc.make_tip(0.5, 0.0, COM_H)
    states = _simulate(_top_state(point, 0.0, SPIN), point, TOP_MU, TOP_I,
                       TOP_M, 1e-3, 10.0)
    disp = float(np.linalg.norm(rb.pos_of(states[-1])))
    loss_a = abs(states[-1][6] - SPIN) / SPIN
    a_pass = disp < 1e-6 and loss_a < 1e-9

    states = _simulate(_top_state(FLAT, 0.0, SPIN), FLAT, TOP_MU, TOP_I,
                       TOP_M, 1e-3, 2.0, wrap=wrap)
    wdot = (states[-1][6] - SPIN) / 2.0
    wdot_pred = -(2.0 / 3.0) * TOP_MU * TOP_M * G * FLAT.r_flat / TOP_I[2]
    b_err = abs(wdot - wdot_pred) / abs(wdot_pred)
    b_disp = float(np.linalg.norm(rb.pos_of(states[-1])))
    b_pass = b_err < 0.01 and b_disp < 1e-9

    states = _simulate(_top_state(NEEDLE, 0.0, SPIN), NEEDLE, TOP_MU, TOP_I,
                       TOP_M, 1e-3, 10.0)
    loss_c = SPIN - states[-1][6]
    bound = (2.0 / 3.0) * TOP_MU * TOP_M * G * NEEDLE.r_flat / TOP_I[2] * 10.0
    c_frac = loss_c / bound
    c_pass = 0.90 <= c_frac <= 1.05

    return {"pass": a_pass and b_pass and c_pass, "a_disp": disp,
            "a_loss": loss_a, "wdot": wdot, "wdot_pred": wdot_pred,
            "b_err": b_err, "c_frac": c_frac, "b_pass": b_pass}


def crit5_precession():
    """(a) mu=0 precession rate vs m g r_eff/(I3 w3) with r_eff = com_h -
    r_curv cos(alpha_f), sign == sign(spin), both polarities; (b) mu>0
    walking: velocity direction rotates at ~the precession rate, same sign."""
    geom = tc.make_tip(2.0, 0.0, COM_H)
    r_eff = COM_H - geom.r_curv * math.cos(tc.facet_half_angle(geom))
    dt = 1e-3
    worst, sign_ok = 0.0, True
    for spin in (SPIN, -SPIN):
        om_pred = TOP_M * G * r_eff / (TOP_I[2] * spin)
        states = _simulate(_top_state(geom, LEAN, spin, precess=om_pred),
                           geom, 0.0, TOP_I, TOP_M, dt, 8.0)
        az = [math.atan2(rb.quat_to_rotmatrix(rb.q_of(s))[1, 2],
                         rb.quat_to_rotmatrix(rb.q_of(s))[0, 2])
              for s in states]
        rate = _fit_rate(az, dt)
        worst = max(worst, abs(rate - om_pred) / abs(om_pred))
        sign_ok = sign_ok and (rate > 0) == (spin > 0)
    a_pass = worst < 0.05 and sign_ok

    om_walk = TOP_M * G * r_eff / (TOP_I[2] * SPIN)
    states = _simulate(_top_state(geom, LEAN, SPIN, precess=om_walk),
                       geom, TOP_MU, TOP_I, TOP_M, dt, 8.0)
    v = np.array([rb.vel_of(s) for s in states])
    mask = np.linalg.norm(v, axis=1) > 1.0
    vaz = np.arctan2(v[mask, 1], v[mask, 0])
    vrate = _fit_rate(vaz, dt)
    b_err = abs(vrate - om_walk) / om_walk
    b_pass = (vrate > 0) == (SPIN > 0) and b_err < 0.25

    return {"pass": a_pass and b_pass, "worst_rate_err": worst,
            "sign_ok": sign_ok, "vrate": vrate, "om_pred": om_walk,
            "b_err": b_err, "states_b": states}


def crit6_shapes():
    """Identical body, mu, launch — needle/ball/flat differentiate from
    geometry alone: early path needle < ball < flat (>=1.5x neighbors);
    flat's spin drain >=10x each rounded tip, rounded tips < 2%."""
    dt = 5e-4
    out = {}
    for name, geom in (("needle", NEEDLE), ("ball", BALL), ("flat", FLAT)):
        states = _simulate(_top_state(geom, LEAN, SPIN), geom, TOP_MU, TOP_I,
                           TOP_M, dt, 5.0)
        out[name] = {
            "path2": _path_length(states, n=int(2.0 / dt)),
            "loss": (SPIN - states[-1][6]) / SPIN,
            "states": states, "geom": geom,
        }
    p = [out[k]["path2"] for k in ("needle", "ball", "flat")]
    order_ok = p[1] >= 1.5 * p[0] and p[2] >= 1.5 * p[1]
    losses = {k: out[k]["loss"] for k in out}
    drain_ok = (losses["flat"] >= 10.0 * losses["needle"]
                and losses["flat"] >= 10.0 * losses["ball"]
                and losses["needle"] < 0.02 and losses["ball"] < 0.02)
    return {"pass": order_ok and drain_ok, "paths2s": p, "losses": losses,
            "runs": out}


def crit7_energy(r2, r5, r6):
    """Band + ledger closure on already-run trajectories (2a, 5b, 6x3)."""
    checks = []
    runs = [("sphere-2a", r2["states_a"], tc.sphere_tip(SPH_R), SPH_MU,
             SPH_I_DIAG, SPH_M, SPH_DT, 1e-5, 1e-3),
            ("walk-5b", r5["states_b"], tc.make_tip(2.0, 0.0, COM_H), TOP_MU,
             TOP_I, TOP_M, 1e-3, 1e-4, 1e-2)]
    for name in ("needle", "ball", "flat"):
        runs.append((f"shape-{name}", r6["runs"][name]["states"],
                     r6["runs"][name]["geom"], TOP_MU, TOP_I, TOP_M, 5e-4,
                     1e-4, 1e-2))
    worst_band, worst_ledger = 0.0, 0.0
    ok = True
    for name, states, geom, mu, I_diag, mass, dt, band, led_tol in runs:
        E, P = _energy_series(states, geom, mu, I_diag, mass)
        band_res = _energy_band_check(E, band)
        ledger = abs((E[-1] - E[0]) - float(np.trapezoid(P, dx=dt))) / E[0]
        ok = ok and band_res["pass"] and ledger <= led_tol
        worst_band = max(worst_band, band_res["worst_rise_frac"] / band)
        worst_ledger = max(worst_ledger, ledger / led_tol)
        checks.append((name, band_res["worst_rise_frac"], ledger))
    return {"pass": ok, "checks": checks, "worst_band_frac": worst_band,
            "worst_ledger_frac": worst_ledger}


def convergence_note(r2):
    """Report-only: crit2a at dt/2 must barely move v_f."""
    sph = tc.sphere_tip(SPH_R)
    w0 = np.array([100.0, 0.0, 0.0])
    states = _simulate(_spin_release_state(w0), sph, SPH_MU, SPH_I_DIAG,
                       SPH_M, SPH_DT / 2.0, SPH_T)
    v_half = float(np.linalg.norm(rb.vel_of(states[-1])))
    return abs(v_half - r2["a"]["v_f"])


# --------------------------------------------------------------------------
# Self-tests (run FIRST; exit 2 = scorer corruption)
# --------------------------------------------------------------------------
def _sever_force(fn):
    def wrapped(state, I_diag, mass):
        tau, F = fn(state, I_diag, mass)
        return tau, np.zeros(2)
    return wrapped


def _sever_drilling(fn):
    """Subtract an independently-recomputed drilling torque (world z) from
    the model's output — proves crit4b actually detects a missing drilling
    mechanism without adding test hooks to the model."""
    def wrapped(state, I_diag, mass):
        tau_body, F = fn(state, I_diag, mass)
        q = rb.q_of(state)
        R = rb.quat_to_rotmatrix(q)
        a_eff = tc.patch_radius(tc.lean_of(q), FLAT)
        wz = float((R @ rb.omega_of(state))[2])
        aw = a_eff * wz
        drill = -(2.0 / 3.0) * TOP_MU * mass * G * a_eff * aw / math.sqrt(
            aw * aw + LAM * LAM)
        return tau_body - R.T @ np.array([0.0, 0.0, drill]), F
    return wrapped


def self_tests():
    # S1: fabricated energy series with a mid-run rise must fail the band
    E = np.linspace(100.0, 90.0, 50)
    E[25] += 0.5
    if _energy_band_check(E, 1e-4)["pass"]:
        print("SCORER ERROR: fabricated energy rise passed the band check",
              file=sys.stderr)
        sys.exit(2)

    # S2: mu=0 -> the sphere never rolls; crit2 must fail
    if crit2_rolling(mu=0.0)["pass"]:
        print("SCORER ERROR: frictionless sphere passed the rolling check",
              file=sys.stderr)
        sys.exit(2)

    # S3: severed COM coupling (today's battle.py: friction as torque only)
    r = crit2_rolling(wrap=_sever_force)
    if r["a"]["pass"] or r["b_pass"]:
        print("SCORER ERROR: torque-only (severed COM coupling) model passed "
              "the rolling criteria", file=sys.stderr)
        sys.exit(2)

    # S4: severed drilling must fail crit4b's ramp
    if crit4_drilling(wrap=_sever_drilling)["b_pass"]:
        print("SCORER ERROR: drilling-severed model passed the spin-down ramp",
              file=sys.stderr)
        sys.exit(2)


# --------------------------------------------------------------------------
# Main scorer
# --------------------------------------------------------------------------
def score():
    self_tests()

    r1 = crit1_geometry()
    r2 = crit2_rolling()
    r3 = crit3_tilt_sweep()
    r4 = crit4_drilling()
    r5 = crit5_precession()
    r6 = crit6_shapes()
    r7 = crit7_energy(r2, r5, r6)
    dv = convergence_note(r2)

    results = [r1, r2, r3, r4, r5, r6, r7]
    n_pass = sum(1 for r in results if r["pass"])

    w = 74
    print("\nTIP-CONTACT MODEL SCORE REPORT")
    print("━" * w)
    t = lambda r: "[PASS]" if r["pass"] else "[FAIL]"
    print(f"{t(r1)} 1. Geometry exact/continuous  sphere={r1['sphere_err']:.1e}"
          f"  jump={r1['p_jump']:.1e}  h'gap={r1['hp_gap']:.1e}")
    print(f"{t(r2)} 2. Sliding->rolling sphere  "
          f"a: v_err={r2['a']['mag_err']:.2e} cos={r2['a']['cosine']:.4f} "
          f"t_err={r2['a']['t_err']:.3f}  b: v_err={r2['b_mag_err']:.2e} "
          f"cos={r2['b_cos']:.4f}")
    print(f"{t(r3)} 3. Tilt sweep (owner's experiment)  "
          f"worst_tol_frac={r3['worst_tol_frac']:.2f}  "
          f"monotone={r3['monotone']}")
    print(f"{t(r4)} 4. Spin-in-place/drilling  a_disp={r4['a_disp']:.1e}  "
          f"ramp_err={r4['b_err']:.2e}  needle_frac={r4['c_frac']:.3f}")
    print(f"{t(r5)} 5. Precession+walking  rate_err={r5['worst_rate_err']:.3f} "
          f"sign_ok={r5['sign_ok']}  walk_err={r5['b_err']:.3f}")
    p = r6["paths2s"]
    print(f"{t(r6)} 6. Shape differentiation  path2s N/B/F="
          f"{p[0]:.0f}/{p[1]:.0f}/{p[2]:.0f}mm  "
          f"loss N/B/F={r6['losses']['needle']*100:.2f}/"
          f"{r6['losses']['ball']*100:.2f}/{r6['losses']['flat']*100:.1f}%")
    print(f"{t(r7)} 7. Energy honesty  worst_band={r7['worst_band_frac']:.2f} "
          f"worst_ledger={r7['worst_ledger_frac']:.2f}  (fractions of tol)")
    print(f"  note: crit2a dt/2 convergence shift = {dv:.3f} mm/s "
          f"(tol/4 = {0.01 * r2['a']['pred'] / 4:.3f})")
    print("━" * w)
    verdict = "PASS" if n_pass == 7 else f"{n_pass}/7 PASS"
    print(f"RESULT: {verdict}")
    return n_pass == 7


def main():
    argparse.ArgumentParser(
        description="Score sim/tipcontact.py against its acceptance criteria"
    ).parse_args()
    sys.exit(0 if score() else 1)


if __name__ == "__main__":
    main()
