"""sim/score_rigidbody.py — score sim/rigidbody.py against
docs/rigidbody-acceptance-criteria.md.

Gates the rigid-body integrator in complete isolation from Arc's game logic —
synthetic inertia tensors only, no bowls/tips/friction. Exits 0 iff all 4
criteria pass.

Usage:
    python sim/score_rigidbody.py [--params sim/params.py]
"""
import sys
import os
import math
import argparse
import importlib.util

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rigidbody as rb

G_MM_S2 = 9806.65
RPM_20K = 20000.0 * 2 * math.pi / 60.0


def load_params(params_path="sim/params.py"):
    spec = importlib.util.spec_from_file_location("params", params_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _zero_torque(state, I, mass):
    return np.zeros(3), np.zeros(2)


def _run_torque_free(I_diag, omega0, duration, dt, rot_max_rad, n_sub_max):
    state = rb.make_state(omega_body=omega0)
    E0 = rb.rotational_ke(rb.omega_of(state), I_diag)
    L0 = rb.angular_momentum_world(state, I_diag)
    n_frames = int(round(duration / dt))
    q_norms = []
    for i in range(n_frames):
        state = rb.integrate_step(state, dt, I_diag, 1.0, _zero_torque,
                                   rot_max_rad, n_sub_max)
        if i % 10 == 0:
            q_norms.append(float(np.linalg.norm(rb.q_of(state))))
    E1 = rb.rotational_ke(rb.omega_of(state), I_diag)
    L1 = rb.angular_momentum_world(state, I_diag)
    return state, E0, E1, np.linalg.norm(L0), np.linalg.norm(L1), q_norms


# --------------------------------------------------------------------------
# Criterion implementations
# --------------------------------------------------------------------------
def _conservation_check(E0, E1, L0, L1):
    """Shared pass/fail logic for criterion 1 — also called directly by the
    anti-gaming self-test below on a fabricated (E,L) pair, so the two can't
    drift out of sync the way a duplicated threshold check could."""
    e_drift = abs(E1 - E0) / E0
    l_drift = abs(L1 - L0) / L0
    passed = e_drift < 1e-4 and l_drift < 1e-4
    return {"pass": passed, "e_drift": e_drift, "l_drift": l_drift}


def _crit1_conservation(params):
    I_diag = (1.0e4, 1.3e4, 1.8e4)  # genuinely asymmetric, synthetic
    omega0 = (0.3, 0.2, RPM_20K)
    dt = params.DT
    rot_max_rad = math.radians(params.SPIN_ROT_MAX_DEG_SINGLE)
    n_sub_max = params.N_SUB_SPIN_MAX

    _, E0, E1, L0, L1, _ = _run_torque_free(I_diag, omega0, 20.0, dt,
                                             rot_max_rad, n_sub_max)
    return _conservation_check(E0, E1, L0, L1)


def _crit2_precession_limit(params):
    """Fast-spin steady precession: rate matches the classical
    Omega ~= m*g*r_com/(I_spin*omega_spin) limit AND its SIGN matches the
    real gyroscopic result — a spinning top precesses in the SAME
    rotational sense it spins, for either sign of spin (verified
    analytically: torque about COM comes from the ground's normal
    reaction at the offset contact point, F_normal ~= -F_gravity, so
    tau = r_contact x F_normal = -(r_contact x Fg) — see
    battle.py::_rotational_torque's tau_gravity for the same derivation).

    Checking direction here closes a real gap found 2026-07-13: this
    criterion originally compared abs(precession rate) to theory only,
    which is blind to sign — a torque-sign bug (tau_gravity computed
    without the negation above) passed this gate for the entire session
    it was introduced in, only surfacing via playtest feedback that
    precession/orbital-travel direction looked wrong in Godot."""
    I_t, I_spin = 8500.0, 15680.0  # symmetric transverse pair, PagodaCalm-scale
    I_diag = (I_t, I_t, I_spin)
    mass = 44.6
    r_com = 8.0
    theta = 0.08  # rad lean, small-angle regime

    worst_rel_err = 0.0
    checked = []
    for spin in (150.0, 300.0, -150.0, -300.0):
        def gravity_pivot_torque(state, I, m, _r_com=r_com):
            q = rb.q_of(state)
            r_contact_body = np.array([0.0, 0.0, -_r_com])
            Fg_world = np.array([0.0, 0.0, -m * G_MM_S2])
            Fg_body = rb.quat_rotate_vector_inv(q, Fg_world)
            return -np.cross(r_contact_body, Fg_body), np.zeros(2)

        q0 = np.array([math.cos(theta / 2), math.sin(theta / 2), 0.0, 0.0])
        state = rb.make_state(q=q0, omega_body=(0.0, 0.0, spin))
        dt = 0.001
        n_steps = int(20.0 / dt)
        azimuths, times = [], []
        for i in range(n_steps):
            state = rb.rk4_step(state, dt, I_diag, mass, gravity_pivot_torque)
            if i % 50 == 0:
                R = rb.quat_to_rotmatrix(rb.q_of(state))
                axis_world = R @ np.array([0.0, 0.0, 1.0])
                azimuths.append(math.atan2(axis_world[1], axis_world[0]))
                times.append((i + 1) * dt)

        az = np.unwrap(np.array(azimuths))
        t = np.array(times)
        n = len(t)
        sl = slice(n // 2, n)  # skip early nutation transient
        omega_measured = np.polyfit(t[sl], az[sl], 1)[0]
        omega_theory = mass * G_MM_S2 * r_com / (I_spin * spin)
        rel_err = abs(abs(omega_measured) - abs(omega_theory)) / abs(omega_theory)
        same_sign = (omega_measured > 0) == (spin > 0)
        worst_rel_err = max(worst_rel_err, rel_err)
        checked.append((spin, omega_measured, omega_theory, rel_err, same_sign))

    passed = worst_rel_err < 0.05 and all(c[4] for c in checked)
    return {"pass": passed, "worst_rel_err": worst_rel_err, "checked": checked}


def _crit3_quat_normalization(params):
    I_diag = (1.0e4, 1.3e4, 1.8e4)
    omega0 = (0.3, 0.2, RPM_20K)
    dt = params.DT
    rot_max_rad = math.radians(params.SPIN_ROT_MAX_DEG_SINGLE)
    n_sub_max = params.N_SUB_SPIN_MAX
    _, _, _, _, _, q_norms = _run_torque_free(I_diag, omega0, 20.0, dt,
                                               rot_max_rad, n_sub_max)
    max_dev = max(abs(n - 1.0) for n in q_norms)
    passed = max_dev < 1e-8
    return {"pass": passed, "max_dev": max_dev}


def _crit4_torque_ramp():
    I_diag = (1.0e4, 1.3e4, 1.8e4)
    tau1 = 5000.0  # g*mm^2/s^2, arbitrary constant torque about axis 1

    def const_torque(state, I, mass):
        return np.array([tau1, 0.0, 0.0]), np.zeros(2)

    state = rb.make_state(omega_body=(0.0, 0.0, 0.0))
    dt = 0.001
    duration = 5.0
    n_steps = int(duration / dt)
    for _ in range(n_steps):
        state = rb.rk4_step(state, dt, I_diag, 1.0, const_torque)

    w1, w2, w3 = rb.omega_of(state)
    w1_theory = tau1 * duration / I_diag[0]
    rel_err_w1 = abs(w1 - w1_theory) / w1_theory
    passed = rel_err_w1 < 1e-6 and abs(w2) < 1e-9 and abs(w3) < 1e-9
    return {"pass": passed, "w1": w1, "w1_theory": w1_theory,
            "rel_err_w1": rel_err_w1, "w2": w2, "w3": w3}


# --------------------------------------------------------------------------
# Anti-gaming self-test (runs BEFORE criteria 1-4)
# --------------------------------------------------------------------------
def _anti_gaming_self_test():
    """A fabricated state sequence with angular momentum quietly growing
    under zero applied torque must fail the conservation check — if it
    doesn't, the checker isn't gating anything."""
    I_diag = (1.0e4, 1.3e4, 1.8e4)
    state = rb.make_state(omega_body=(0.3, 0.2, RPM_20K))
    L0 = np.linalg.norm(rb.angular_momentum_world(state, I_diag))
    E0 = rb.rotational_ke(rb.omega_of(state), I_diag)

    # Fabricate: omega quietly inflated 5% with zero applied torque —
    # a scorer that only checks the state shape (not conservation) would
    # miss this.
    state[4:7] *= 1.05
    L1 = np.linalg.norm(rb.angular_momentum_world(state, I_diag))
    E1 = rb.rotational_ke(rb.omega_of(state), I_diag)

    if _conservation_check(E0, E1, L0, L1)["pass"]:
        print("SCORER ERROR: fabricated free-energy trajectory passed "
              "criterion 1 conservation check", file=sys.stderr)
        sys.exit(2)


# --------------------------------------------------------------------------
# Main scorer
# --------------------------------------------------------------------------
def score(params_path="sim/params.py"):
    params = load_params(params_path)

    _anti_gaming_self_test()

    r1 = _crit1_conservation(params)
    r2 = _crit2_precession_limit(params)
    r3 = _crit3_quat_normalization(params)
    r4 = _crit4_torque_ramp()

    results = [r1, r2, r3, r4]
    n_pass = sum(1 for r in results if r["pass"])

    w = 44
    print("\nRIGID-BODY ENGINE SCORE REPORT")
    print("━" * w)

    tag1 = "[PASS]" if r1["pass"] else "[FAIL]"
    print(f"{tag1} 1. Torque-free conservation  "
          f"E_drift={r1['e_drift']:.2e}  L_drift={r1['l_drift']:.2e}  (need <1e-4)")

    tag2 = "[PASS]" if r2["pass"] else "[FAIL]"
    print(f"{tag2} 2. Fast-spin precession limit  "
          f"worst_rel_err={r2['worst_rel_err']:.3f}  (need <0.05)")

    tag3 = "[PASS]" if r3["pass"] else "[FAIL]"
    print(f"{tag3} 3. Quaternion normalization  "
          f"max|q|-1={r3['max_dev']:.2e}  (need <1e-8)")

    tag4 = "[PASS]" if r4["pass"] else "[FAIL]"
    print(f"{tag4} 4. Torque-injection ramp  "
          f"rel_err={r4['rel_err_w1']:.2e}  w2={r4['w2']:.2e}  w3={r4['w3']:.2e}")

    print("━" * w)
    verdict = "PASS" if n_pass == 4 else f"{n_pass}/4 PASS"
    print(f"RESULT: {verdict}")

    return n_pass == 4


def main():
    parser = argparse.ArgumentParser(
        description="Score sim/rigidbody.py against its acceptance criteria")
    parser.add_argument("--params", default="sim/params.py")
    args = parser.parse_args()

    ok = score(args.params)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
