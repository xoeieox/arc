"""score_tipcontact.py — gate for the unified tip-contact model.

Implements docs/tipcontact-acceptance-criteria.md: 12 criteria anchored to
closed-form sphere/rolling/precession physics, plus 6 anti-gaming self-tests
(S1 fabricated energy, S2 mu=0 never rolls, S3 severed COM coupling — i.e.
exactly the pre-Phase-B battle.py torque-only behavior, S4 severed drilling,
S5 severed traverse torque, S6 severed traverse force) that run FIRST and
exit 2 if a broken
mechanism would still pass. All runs integrate
sim/tipcontact.py's force law through sim/rigidbody.py's full-state rk4_step —
the same composition battle.py's Phase-B swap will use.

Usage:
    python sim/score_tipcontact.py

Exits 0 iff all 12 criteria pass; 1 on criteria failure; 2 on scorer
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


def _patch_integral(v_over_aw, n_r=120, n_t=240):
    """Exact uniform-pressure spinning-patch Coulomb integral (deterministic
    polar quadrature, a=1, w=1): returns (F_along_v / muN, tau_z / (muN*a))
    for a patch translating at v while spinning — the ground truth the
    Contensou-coupled Pade forms are pinned against."""
    r = (np.arange(n_r) + 0.5) / n_r
    t = (np.arange(n_t) + 0.5) * (2.0 * math.pi / n_t)
    R, T = np.meshgrid(r, t)
    x, y = R * np.cos(T), R * np.sin(T)
    w = R  # polar area weight (r dr dtheta)
    sx, sy = v_over_aw - y, x
    m = np.hypot(sx, sy)
    m[m < 1e-12] = 1e-12
    wsum = np.sum(w)
    fx = -np.sum(w * sx / m) / wsum
    tau = np.sum(w * (-x * sy + y * sx) / m) / wsum
    return fx, tau


def crit9_coupling():
    """Contensou coupling: the model's coupled Pade forms must match the
    exact patch integral's asymptotes (small-slip lubrication slope, pure-
    slide Coulomb limit, upright drilling magnitude) tightly and its
    mid-range within 25% — and a_eff=0 must reduce exactly to the plain
    point-Coulomb law (the sphere ladder's coupling-invariance)."""
    geom = tc.make_tip(4.0, 4.0, COM_H)     # upright flat: a_eff = r_flat
    a, wz = geom.r_flat, 300.0
    aw = a * wz
    mu, m = TOP_MU, TOP_M
    muN = mu * m * G

    # asymptotes (upright: lean=0 -> axis contact and w x r_c = 0, so the
    # contact slip is exactly the imposed vx — clean 1D probes)
    slope_model = (-tc.tip_torque_force(
        rb.make_state(omega_body=(0, 0, wz), vx=0.02 * aw),
        TOP_I, m, geom, mu, LAM)[1][0] / muN) / 0.02
    fx_e, _ = _patch_integral(0.02)
    slope_exact = -fx_e / 0.02
    slope_err = abs(slope_model - slope_exact) / slope_exact

    F_big = -tc.tip_torque_force(
        rb.make_state(omega_body=(0, 0, wz), vx=50.0 * aw),
        TOP_I, m, geom, mu, LAM)[1][0] / muN
    big_err = abs(F_big - 1.0)

    tau_up = -tc.tip_torque_force(
        rb.make_state(omega_body=(0, 0, wz)),
        TOP_I, m, geom, mu, LAM)[0][2] / (muN * a)
    up_err = abs(tau_up - 2.0 / 3.0) / (2.0 / 3.0)

    # mid-range band vs exact integral
    worst_mid = 0.0
    for ratio in (0.2, 0.4, 0.7, 1.0, 1.5, 2.0):
        v = ratio * aw
        st = rb.make_state(omega_body=(0, 0, wz), vx=v)
        tau, F = tc.tip_torque_force(st, TOP_I, m, geom, mu, LAM)
        fx_e, tau_e = _patch_integral(ratio)
        worst_mid = max(worst_mid,
                        abs((-F[0] / muN) - (-fx_e)) / max(-fx_e, 0.05),
                        abs((-tau[2] / (muN * a)) - (-tau_e))
                        / max(-tau_e, 0.05))

    # a_eff = 0 reduces to plain point Coulomb (sphere invariance)
    sph = tc.sphere_tip(SPH_R)
    st = rb.make_state(omega_body=(0, 0, 200.0), vx=30.0)
    _, F = tc.tip_torque_force(st, SPH_I_DIAG, SPH_M, sph, SPH_MU, LAM)
    F_plain = -SPH_MU * SPH_M * G * 30.0 / math.sqrt(30.0 ** 2 + LAM ** 2)
    point_err = abs(F[0] - F_plain) / abs(F_plain)

    return {"pass": (slope_err < 0.05 and big_err < 0.01 and up_err < 0.01
                     and worst_mid < 0.20 and point_err < 1e-12),
            "slope_err": slope_err, "big_err": big_err, "up_err": up_err,
            "worst_mid": worst_mid, "point_err": point_err}


def crit8_battle_parity():
    """battle.py's scalar hot-path port (_contact_torque_force) must match
    this module's gated numpy reference (tip_torque_force) to floating-point
    noise — the rigidbody.py "direct scalar port" convention, now gated so
    the two can never drift apart silently. Compared with aero drag off and
    grip=1 on random states; plus battle's one documented deviation (grip
    scales the traction normal force N but NOT the gravity-pivot term) must
    be an exact linear N-scaling, nothing else.

    2026-08-05 (step 3): the sweep now runs every (c_roll, d_rim) corner —
    both mechanisms off (the pre-step-3 model), traverse alone, compliant
    rim alone, and both together — so the ported traverse torque and the
    compliant-rim patch branch are held to the same parity bar as the rest
    of the law, in both the flat-facet and rounded-cap regimes. Probed at
    the arena ORIGIN, where battle's slope-relative contact frame (step 2)
    reduces exactly to this module's flat-ground solve; that frame transform
    is battle.py's own concern and is gated by score_stadium."""
    try:
        import battle
    except ImportError:                                # pragma: no cover
        from sim import battle

    class _P:                       # minimal params stub: aero off
        G_MM_S2 = G
        LAMBDA_REG_MM_S = LAM
        K_DRAG_RESID = 0.0
        K_DRAG = 0.0
        SPIN_0_RPM = 3000.0         # Body launch default (unused here)
        A_PATCH_MAX_MM = 2.5        # non-default on purpose: proves battle
                                    # threads the elastic-patch cap through
        C_ROLL = 0.0                # overwritten per sweep corner below
        D_RIM_MM = 0.0

    r_max, com_hr = 40.0, 0.2       # com_h = com_hr * r_max = 8.0 mm
    tips = [(2.0, 0.0), (5.0, 0.5), (4.0, 4.0), (0.5, 0.2)]
    corners = [(0.0, 0.0), (0.085, 0.0), (0.0, 0.05), (0.085, 0.05)]
    rng = np.random.default_rng(20260719)
    worst_tau, worst_f, worst_grip = 0.0, 0.0, 0.0
    for c_roll, d_rim in corners:
        _P.C_ROLL, _P.D_RIM_MM = c_roll, d_rim
        for r_curv, r_flat in tips:
            props = {"total_mass_g": TOP_M, "I_spin": TOP_I[2],
                     "com_height_ratio": com_hr,
                     "r_env": [r_max] * 360,
                     "tip_r_flat_mm": r_flat, "tip_r_curv_mm": r_curv,
                     "mu_tip": TOP_MU}
            body = battle.Body("A", props, {}, _P)
            geom = tc.make_tip(r_curv, r_flat, com_hr * r_max)
            for _ in range(50):
                lean = rng.uniform(0.0, 0.6)
                az = rng.uniform(0.0, 2.0 * math.pi)
                q = np.array([math.cos(lean / 2.0),
                              math.sin(lean / 2.0) * math.cos(az),
                              math.sin(lean / 2.0) * math.sin(az), 0.0])
                q = rb.quat_normalize(q)
                omega = rng.uniform(-400.0, 400.0, size=3)
                vx, vy = rng.uniform(-500.0, 500.0, size=2)

                state = rb.make_state(q=q, omega_body=omega, vx=vx, vy=vy)
                tau_ref, f_ref = tc.tip_torque_force(
                    state, TOP_I, TOP_M, geom, TOP_MU, LAM,
                    a_patch_max=_P.A_PATCH_MAX_MM, c_roll=c_roll,
                    d_rim=d_rim)

                tau_b, fx, fy, _slip = battle._contact_torque_force(
                    tuple(q), tuple(omega), body, _P, 1.0, vx, vy)
                scale_t = max(float(np.max(np.abs(tau_ref))), 1.0)
                worst_tau = max(worst_tau, float(np.max(np.abs(
                    np.array(tau_b) - tau_ref))) / scale_t)
                scale_f = max(float(np.max(np.abs(f_ref))), 1.0)
                worst_f = max(worst_f, max(abs(fx - f_ref[0]),
                                           abs(fy - f_ref[1])) / scale_f)

                # grip deviation: friction+drilling+traverse scale linearly with
                # grip; the gravity-pivot term (grip-independent by design) is
                # tau at grip=0 with zero velocity coupling
                tau_g0, f0x, f0y, _ = battle._contact_torque_force(
                    tuple(q), tuple(omega), body, _P, 0.0, vx, vy)
                tau_h, hx, hy, _ = battle._contact_torque_force(
                    tuple(q), tuple(omega), body, _P, 0.5, vx, vy)
                pred = tuple(g0 + 0.5 * (t1 - g0)
                             for g0, t1 in zip(tau_g0, tau_b))
                worst_grip = max(
                    worst_grip,
                    max(abs(a - p) for a, p in zip(tau_h, pred)) / scale_t,
                    abs(hx - 0.5 * fx) / scale_f, abs(hy - 0.5 * fy) / scale_f,
                    abs(f0x) / scale_f, abs(f0y) / scale_f)
    return {"pass": worst_tau < 1e-9 and worst_f < 1e-9 and worst_grip < 1e-9,
            "worst_tau": worst_tau, "worst_f": worst_f,
            "worst_grip": worst_grip}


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
def crit10_traverse(sever=False):
    """Traverse (rolling) resistance — the drain that survives at rolling.

    (a) Closed form: a top held on its rim loses body-axis spin at exactly
        dw3/dt = -c_roll*N*a_c/I3, a CONSTANT rate (linear spin-down, the
        shape real decay has) — measured within 2%.
    (b) Default-off: c_roll=0 must reproduce the un-instrumented torque
        bit-for-bit, so every other criterion and the battle.py parity
        check stay valid.
    (c) The a_c lever makes bit choice load-bearing: an on-axis contact
        (needle, a_c ~ r_flat) drains far slower than a wide rim at the
        same c_roll, mu and load.
    (d) Strictly dissipative for BOTH spin polarities: torque opposes w3
        and dissipation_power stays <= 0. A sign error here would be a
        free-energy source that no closed form above would catch, since
        every other term dissipates through slip.
    """
    C_ROLL = 0.085
    geom = tc.make_tip(8.563, 4.343, 6.214)       # Tier-0-scale wide flat tip
    N = TOP_M * G
    dt, t_end = 1e-3, 4.0

    def sim(c_roll, g, spin=SPIN, lean=0.35):
        st = _top_state(g, lean, spin)
        fn = tc.make_torque_force_fn(g, TOP_MU, LAM, c_roll=c_roll)
        # This criterion is about the ROTATIONAL half only. Traverse
        # resistance's translational half (traverse_force, crit12) also
        # changes the trajectory, and through it the slip that feeds the
        # sliding/drilling spin drain — so leaving it on would make the
        # differencing below measure both halves at once (measured: it
        # roughly doubles the apparent rate). Sever it in the c_roll runs so
        # the two runs differ by exactly one mechanism.
        fn = _sever_traverse_force(fn, c_roll)
        if sever:
            fn = _sever_traverse(fn, g, c_roll)
        out = [st.copy()]
        for _ in range(int(round(t_end / dt))):
            st = rb.rk4_step(st, dt, TOP_I, TOP_M, fn)
            out.append(st.copy())
        return out

    # (a) The claim has two halves, checked separately because trajectory
    # differencing alone CANNOT isolate this term: adding traverse changes
    # spin, which changes slip, which changes the sliding/drilling terms —
    # the difference of two runs is not the traverse contribution.
    #   a1: the torque itself equals the closed form exactly.
    #   a2: the resulting spin-down is a CONSTANT rate (linear, which is the
    #       physically load-bearing claim) of the right magnitude.
    base = sim(0.0, geom)
    with_roll = sim(C_ROLL, geom)
    a_c = tc.contact_offset_body(rb.q_of(base[0]), geom)
    pred = -C_ROLL * N * a_c / TOP_I[2]

    a1_err = 0.0
    for lean in (0.05, 0.2, 0.35, 0.5):
        for spin in (SPIN, 0.5 * SPIN):
            s = _top_state(geom, lean, spin)
            w3 = rb.omega_of(s)[2]
            ac = tc.contact_offset_body(rb.q_of(s), geom)
            want = -C_ROLL * N * ac * w3 / math.sqrt(
                w3 * w3 + tc.OMEGA_ROLL_REG ** 2)
            got = tc.traverse_torque(rb.q_of(s), rb.omega_of(s), geom, N,
                                     C_ROLL)
            a1_err = max(a1_err, abs(got - want) / abs(want))
    a1_pass = a1_err < 1e-12

    # a2: constant-rate (linear) spin-down, magnitude vs closed form. The
    # 10% band absorbs the slip/drilling coupling the differencing cannot
    # remove; the linearity check is the tight one (an w^2 law would show a
    # first-half/second-half ratio far from 1).
    def seg(run, i0, i1):
        return (run[i1][6] - run[i0][6]) / ((i1 - i0) * dt)
    n = len(base) - 1
    d1 = seg(with_roll, 0, n // 2) - seg(base, 0, n // 2)
    d2 = seg(with_roll, n // 2, n) - seg(base, n // 2, n)
    obs = (d1 + d2) / 2.0
    lin = abs(d1 / d2) if d2 else float("inf")
    a_err = abs(obs - pred) / abs(pred)
    a2_pass = a_err < 0.10 and 0.9 < lin < 1.1
    a_pass = a1_pass and a2_pass

    # (b) default-off invariance: identical torque with c_roll omitted
    st = _top_state(geom, 0.35, SPIN)
    t0, f0 = tc.tip_torque_force(st, TOP_I, TOP_M, geom, TOP_MU, LAM)
    t1, f1 = tc.tip_torque_force(st, TOP_I, TOP_M, geom, TOP_MU, LAM,
                                 c_roll=0.0)
    b_pass = bool(np.array_equal(t0, t1) and np.array_equal(f0, f1))

    # (c) bit dependence through the a_c lever
    needle = tc.make_tip(0.5, 0.2, 6.214)
    n_run, n_base = sim(C_ROLL, needle), sim(0.0, needle)
    n_rate = ((n_run[-1][6] - n_run[0][6])
              - (n_base[-1][6] - n_base[0][6])) / t_end
    ratio = abs(obs) / abs(n_rate) if n_rate else float("inf")
    c_pass = ratio > 5.0

    # (d) dissipative for both polarities
    d_pass, worst_p = True, 0.0
    for spin in (SPIN, -SPIN):
        for lean in (0.05, 0.35):
            s = _top_state(geom, lean, spin)
            tau = tc.traverse_torque(rb.q_of(s), rb.omega_of(s), geom, N,
                                     C_ROLL)
            p = tc.dissipation_power(s, TOP_I, TOP_M, geom, TOP_MU, LAM,
                                     c_roll=C_ROLL)
            worst_p = max(worst_p, p)
            if tau * rb.omega_of(s)[2] > 0.0 or p > 1e-9:
                d_pass = False

    return {"pass": a_pass and b_pass and c_pass and d_pass, "a_err": a_err,
            "obs": obs, "pred": pred, "b_pass": b_pass, "ratio": ratio,
            "d_pass": d_pass, "worst_p": worst_p, "a_pass": a_pass,
            "a1_err": a1_err, "lin": lin}


def crit11_compliant_rim():
    """Compliant rim patch (d_rim) — the patch must not vanish when the tip
    leans onto its rim.

    (a) d_rim=0 reproduces the rigid flush-facet form exactly (default-off).
    (b) With d_rim>0 the patch is continuous across the DERIVED flush angle
        sin(th_f)=d_rim/r_flat — no jump, unlike the rigid form's step to 0.
    (c) At a realistic settled lean (20 deg) the rigid form gives a_eff=0
        while the compliant form keeps a finite patch that thins like
        1/sin(lean) — this is the regression guard on the 2026-08-05 bug,
        where a zero patch left the model with no dissipation at all on the
        rim and no Contensou coupling to produce high-rpm burnout.
    """
    geom = tc.make_tip(8.563, 4.343, 6.214)
    a_pass = all(
        tc.patch_radius(l, geom, d_rim=0.0) == tc.patch_radius(l, geom)
        for l in (0.0, 0.01, 0.029, 0.03, 0.2, 0.5))

    # Continuity across the DERIVED flush angle. The compliant branch has a
    # steep but finite slope there (da/dtheta = -d_rim*cos/sin^2, ~-47 mm/rad
    # for these numbers), so a fixed epsilon-jump tolerance would measure the
    # derivative, not a discontinuity — compare against the analytic slope.
    D = 0.4
    th_f = math.asin(D / geom.r_flat)
    eps = 1e-6
    lo = tc.patch_radius(th_f - eps, geom, d_rim=D)
    hi = tc.patch_radius(th_f + eps, geom, d_rim=D)
    b_jump = abs(hi - lo)
    slope = D * math.cos(th_f) / (math.sin(th_f) ** 2)
    b_pass = b_jump < 3.0 * slope * eps and abs(lo - geom.r_flat) < 1e-6

    lean20 = math.radians(20.0)
    rigid = tc.patch_radius(lean20, geom)
    comp = tc.patch_radius(lean20, geom, d_rim=D)
    exact = D / math.sin(lean20)
    c_pass = (rigid == 0.0 and comp > 0.0
              and abs(comp - exact) < 1e-9
              and tc.patch_radius(math.radians(40.0), geom, d_rim=D) < comp)

    return {"pass": a_pass and b_pass and c_pass, "a_pass": a_pass,
            "jump": b_jump, "rigid20": rigid, "comp20": comp}


def crit12_traverse_force(sever=False):
    """Traverse resistance's TRANSLATIONAL half — the counterpart that keeps
    the rim-contact wheel drive bounded.

    traverse_torque charges hysteresis for the contact sweeping around the
    tip's own contact circle; the contact also sweeps across the FLOOR
    whenever the body translates, and the same loading/unloading cycle costs
    the same energy per unit of contact travel. Charging only the rotational
    half is not conservative — it leaves the Coulomb force at a rim contact
    as an unopposed wheel drive (measured 2026-08-05: a body accelerates to
    slip-zero at v = a_c*omega, ~3.6 m/s for a 4.34 mm facet at 8000 rpm).

    (a) Closed form: a body coasting on its tip with no spin decelerates at
        exactly c_roll*g, a CONSTANT rate, independent of speed.
    (b) Default-off: c_roll=0 leaves the force bit-identical (also covered by
        crit10b, repeated here because this is a different code path).
    (c) Balance: with the drive and the resistance both active the travel
        speed converges to the closed-form equilibrium
        v = a_c*w*(1 - k/sqrt(1-k^2)), k = c_roll/mu — i.e. the mechanism
        actually BOUNDS the wheel drive rather than merely slowing it.
    (d) Strictly dissipative in every travel direction, and dissipation_power
        accounts for it (a sign error would be a free-energy source).
    """
    C_ROLL = 0.085
    geom = tc.make_tip(8.563, 4.343, 6.214)       # Tier-0-scale wide flat tip
    N = TOP_M * G

    # (a) pure translation, zero spin: the only horizontal force is traverse
    # resistance, so the deceleration is exactly c_roll*g.
    dt, t_end = 1e-3, 0.5
    st = rb.make_state(q=np.array([1.0, 0.0, 0.0, 0.0]),
                       omega_body=np.zeros(3), vx=800.0, vy=0.0)
    fn = tc.make_torque_force_fn(geom, 0.0, LAM, c_roll=C_ROLL)  # mu=0
    if sever:
        fn = _sever_traverse_force(fn)
    v0 = 800.0
    for _ in range(int(round(t_end / dt))):
        st = rb.rk4_step(st, dt, TOP_I, TOP_M, fn)
    v1 = float(np.hypot(*rb.vel_of(st)))
    obs_dec = (v0 - v1) / t_end
    pred_dec = C_ROLL * G
    a_err = abs(obs_dec - pred_dec) / pred_dec
    a_pass = a_err < 0.02

    # (b) default-off
    s = _top_state(geom, 0.35, SPIN)
    _, f0 = tc.tip_torque_force(s, TOP_I, TOP_M, geom, TOP_MU, LAM)
    _, f1 = tc.tip_torque_force(s, TOP_I, TOP_M, geom, TOP_MU, LAM,
                                c_roll=0.0)
    b_pass = bool(np.array_equal(f0, f1))

    # (c) the wheel-drive balance. A body held at a fixed rim contact by the
    # d_rim patch, spinning, free to translate: without the translational
    # half it runs away to a_c*w; with it, it converges to the closed form.
    a_c = tc.contact_offset_body(rb.q_of(_top_state(geom, 0.2, SPIN)), geom)
    k = C_ROLL / TOP_MU
    v_pred = a_c * SPIN * (1.0 - k / math.sqrt(1.0 - k * k))
    st = _top_state(geom, 0.2, SPIN)
    fn = tc.make_torque_force_fn(geom, TOP_MU, LAM, c_roll=C_ROLL,
                                 d_rim=0.05)
    dt2 = 2e-4
    vmax = 0.0
    for _ in range(int(round(1.5 / dt2))):
        st = rb.rk4_step(st, dt2, TOP_I, TOP_M, fn)
        vmax = max(vmax, float(np.hypot(*rb.vel_of(st))))
    ceiling = a_c * SPIN
    # bounded well below the unopposed rolling ceiling, and in the same
    # ballpark as the closed-form equilibrium (the exact value drifts with
    # lean/spin over the window, hence the wide band on the prediction)
    c_pass = vmax < 0.6 * ceiling and vmax > 0.2 * v_pred

    # (d) dissipative in every direction + accounted in dissipation_power
    d_pass, worst_p = True, 0.0
    for ang in (0.0, 1.1, 2.4, 4.0, 5.6):
        s = rb.make_state(q=np.array([1.0, 0.0, 0.0, 0.0]),
                          omega_body=np.array([0.0, 0.0, SPIN]),
                          vx=300.0 * math.cos(ang), vy=300.0 * math.sin(ang))
        f = tc.traverse_force(s, N, C_ROLL)
        vx, vy = rb.vel_of(s)
        if f[0] * vx + f[1] * vy >= 0.0:
            d_pass = False
        p = tc.dissipation_power(s, TOP_I, TOP_M, geom, TOP_MU, LAM,
                                 c_roll=C_ROLL)
        worst_p = max(worst_p, p)
        if p > 1e-9:
            d_pass = False

    return {"pass": a_pass and b_pass and c_pass and d_pass,
            "a_err": a_err, "obs_dec": obs_dec, "pred_dec": pred_dec,
            "b_pass": b_pass, "vmax": vmax, "ceiling": ceiling,
            "v_pred": v_pred, "c_pass": c_pass, "d_pass": d_pass,
            "worst_p": worst_p, "a_pass": a_pass}


def _sever_traverse_force(fn, c_roll=0.085):
    """Subtract an independently-recomputed traverse FORCE — proves crit12a
    detects the missing translational half, and lets crit10 isolate the
    rotational half from it."""
    def wrapped(state, I_diag, mass):
        tau, F = fn(state, I_diag, mass)
        return tau, F - tc.traverse_force(state, mass * G, c_roll)
    return wrapped


def _sever_traverse(fn, geom, c_roll):
    """Subtract an independently-recomputed traverse torque — proves crit10a
    detects a missing mechanism without adding test hooks to the model."""
    def wrapped(state, I_diag, mass):
        tau, F = fn(state, I_diag, mass)
        tau = tau.copy()
        tau[2] -= tc.traverse_torque(rb.q_of(state), rb.omega_of(state), geom,
                                     mass * G, c_roll)
        return tau, F
    return wrapped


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

    # S5: severed traverse resistance must fail crit10's closed-form rate
    if crit10_traverse(sever=True)["a_pass"]:
        print("SCORER ERROR: traverse-severed model passed the rolling-"
              "resistance rate check", file=sys.stderr)
        sys.exit(2)

    # S6: severed translational traverse must fail crit12's closed-form
    # deceleration
    if crit12_traverse_force(sever=True)["a_pass"]:
        print("SCORER ERROR: model with the translational traverse half "
              "severed passed the coast-down rate check", file=sys.stderr)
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
    r8 = crit8_battle_parity()
    r9 = crit9_coupling()
    r10 = crit10_traverse()
    r11 = crit11_compliant_rim()
    r12 = crit12_traverse_force()
    dv = convergence_note(r2)

    results = [r1, r2, r3, r4, r5, r6, r7, r8, r9, r10, r11, r12]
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
    print(f"{t(r8)} 8. battle.py scalar-port parity  tau={r8['worst_tau']:.1e} "
          f"F={r8['worst_f']:.1e} grip={r8['worst_grip']:.1e}  (need <1e-9)")
    print(f"{t(r9)} 9. Contensou coupling vs patch integral  "
          f"slope={r9['slope_err']:.3f} big={r9['big_err']:.3f} "
          f"up={r9['up_err']:.1e} mid={r9['worst_mid']:.2f} (mid tol 0.20)")
    print(f"{t(r10)} 10. Traverse (rolling) resistance  "
          f"tau_err={r10['a1_err']:.1e} rate={r10['obs']:.2f} vs "
          f"{r10['pred']:.2f} rad/s^2 lin={r10['lin']:.3f}  "
          f"off_exact={r10['b_pass']} flat/needle={r10['ratio']:.1f}x  "
          f"dissipative={r10['d_pass']}")
    print(f"{t(r11)} 11. Compliant rim patch  off_exact={r11['a_pass']} "
          f"jump={r11['jump']:.1e}  a_eff@20deg rigid={r11['rigid20']:.3f} "
          f"-> compliant={r11['comp20']:.3f} mm")
    print(f"{t(r12)} 12. Traverse resistance (travel) "
          f" decel={r12['obs_dec']:.1f} vs {r12['pred_dec']:.1f} mm/s^2"
          f"  off_exact={r12['b_pass']}  v_bounded={r12['vmax']:.0f} of "
          f"{r12['ceiling']:.0f} mm/s ceiling  dissipative={r12['d_pass']}")
    print(f"  note: crit2a dt/2 convergence shift = {dv:.3f} mm/s "
          f"(tol/4 = {0.01 * r2['a']['pred'] / 4:.3f})")
    print("━" * w)
    verdict = "PASS" if n_pass == 12 else f"{n_pass}/12 PASS"
    print(f"RESULT: {verdict}")
    return n_pass == 12


def main():
    argparse.ArgumentParser(
        description="Score sim/tipcontact.py against its acceptance criteria"
    ).parse_args()
    sys.exit(0 if score() else 1)


if __name__ == "__main__":
    main()
