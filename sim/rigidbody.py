"""sim/rigidbody.py — generic rigid-body integrator.

Quaternion orientation + body-frame angular velocity, driven by Euler's
rigid-body equations, integrated via RK4 with quaternion renormalization and
a spin-gated adaptive substep. This module knows nothing about bowls, tips,
friction, or any other Arc-specific physics — callers supply a torque/force
function each step; see sim/battle.py for the actual contact model built on
top of this engine (gravity torque + contact friction at the tip).

State vector (11 floats): [qw,qx,qy,qz, wx,wy,wz, x,y,vx,vy]
  q          - unit quaternion, body -> world orientation (w,x,y,z order)
  omega_body - angular velocity in the BODY (principal-inertia) frame, rad/s
  x,y        - COM position, world frame, mm
  vx,vy      - COM translational velocity, world frame, mm/s

Inertia is a 3-tuple (I1,I2,I3) of principal moments (ascending order is the
convention used elsewhere in sim/, but this module only requires them to be
paired with the SAME principal-axis frame the body-frame state is expressed
in — see sim/analyze.py's `principal_axes` export).

Caller-supplied torque/force function signature:
    torque_force_fn(state, I_diag, mass) -> (torque_body[3], force_world[2])
"""
import math
import numpy as np

STATE_LEN = 11


def make_state(q=(1.0, 0.0, 0.0, 0.0), omega_body=(0.0, 0.0, 0.0),
                x=0.0, y=0.0, vx=0.0, vy=0.0):
    return np.array([*q, *omega_body, x, y, vx, vy], dtype=float)


def q_of(state):
    return state[0:4]


def omega_of(state):
    return state[4:7]


def pos_of(state):
    return state[7:9]


def vel_of(state):
    return state[9:11]


def quat_normalize(q):
    n = np.linalg.norm(q)
    return q / n if n > 1e-12 else np.array([1.0, 0.0, 0.0, 0.0])


def quat_multiply(a, b):
    """Hamilton product a (x) b, (w,x,y,z) order."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def quat_to_rotmatrix(q):
    """Body -> world rotation matrix R(q); R @ v_body = v_world."""
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def quat_rotate_vector(q, v_body):
    """Rotate a body-frame vector into world frame."""
    return quat_to_rotmatrix(q) @ np.asarray(v_body, dtype=float)


def quat_rotate_vector_inv(q, v_world):
    """Rotate a world-frame vector into body frame (R(q) transpose)."""
    return quat_to_rotmatrix(q).T @ np.asarray(v_world, dtype=float)


def quat_derivative(q, omega_body):
    """dq/dt = 0.5 * q (x) (0, omega_body)."""
    om = np.array([0.0, omega_body[0], omega_body[1], omega_body[2]])
    return 0.5 * quat_multiply(q, om)


def euler_omega_dot(omega, I_diag, torque_body):
    """I . domega/dt = torque_body - omega x (I . omega), in the body
    (principal-inertia) frame where I is diagonal — Euler's rigid-body
    equations. Works unmodified for a fully asymmetric tensor (I1 != I2 !=
    I3); no special-casing for the axisymmetric case."""
    I1, I2, I3 = I_diag
    w1, w2, w3 = omega
    t1, t2, t3 = torque_body
    return np.array([
        (t1 + (I2 - I3) * w2 * w3) / I1,
        (t2 + (I3 - I1) * w3 * w1) / I2,
        (t3 + (I1 - I2) * w1 * w2) / I3,
    ])


def state_derivative(state, I_diag, mass, torque_force_fn):
    q = q_of(state)
    omega = omega_of(state)
    vx, vy = vel_of(state)

    torque_body, force_world = torque_force_fn(state, I_diag, mass)

    dq = quat_derivative(q, omega)
    domega = euler_omega_dot(omega, I_diag, torque_body)
    dpos = np.array([vx, vy])
    dvel = np.asarray(force_world, dtype=float) / mass

    return np.concatenate([dq, domega, dpos, dvel])


def rk4_step(state, dt, I_diag, mass, torque_force_fn):
    """One fixed-step RK4 update, quaternion renormalized at the end (RK4
    does not preserve |q|=1 exactly)."""
    k1 = state_derivative(state, I_diag, mass, torque_force_fn)
    k2 = state_derivative(state + 0.5 * dt * k1, I_diag, mass, torque_force_fn)
    k3 = state_derivative(state + 0.5 * dt * k2, I_diag, mass, torque_force_fn)
    k4 = state_derivative(state + dt * k3, I_diag, mass, torque_force_fn)
    new_state = state + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)
    new_state[0:4] = quat_normalize(new_state[0:4])
    return new_state


def spin_gated_substeps(state, dt, rot_max_rad, n_sub_max, n_sub_base=1):
    """How many RK4 substeps this frame needs, gated on spin magnitude alone
    (independent of any contact-proximity gate a caller may layer on top) —
    generalizes battle.py's existing contact-gated substep pattern to the
    isolated-body case, which today gets zero refinement regardless of RPM."""
    omega = omega_of(state)
    spin_max = float(np.max(np.abs(omega)))
    if spin_max <= 0.0 or rot_max_rad <= 0.0:
        return n_sub_base
    n_fine = int(np.ceil(dt * spin_max / rot_max_rad))
    return max(n_sub_base, min(n_fine, n_sub_max))


def integrate_step(state, dt, I_diag, mass, torque_force_fn,
                    rot_max_rad, n_sub_max, n_sub_base=1):
    """Advance one frame of `dt`, subdividing into finer RK4 substeps when
    spin rate demands it. Callers integrating multiple bodies with their own
    additional contact-proximity gate should take max(this, their gate) and
    call rk4_step directly per substep instead of this convenience wrapper."""
    n_sub = spin_gated_substeps(state, dt, rot_max_rad, n_sub_max, n_sub_base)
    sub_dt = dt / n_sub
    for _ in range(n_sub):
        state = rk4_step(state, sub_dt, I_diag, mass, torque_force_fn)
    return state


def rotational_ke(omega, I_diag):
    return 0.5 * float(np.dot(np.asarray(I_diag), np.square(omega)))


def translational_ke(vel, mass):
    v = np.asarray(vel, dtype=float)
    return 0.5 * mass * float(np.dot(v, v))


def angular_momentum_world(state, I_diag):
    """World-frame angular momentum vector L = R(q) . (I . omega_body).
    Magnitude (not the body-frame components) is what's conserved for
    torque-free motion."""
    q = q_of(state)
    omega = omega_of(state)
    L_body = np.asarray(I_diag) * omega
    return quat_to_rotmatrix(q) @ L_body


# --------------------------------------------------------------------------
# Scalar (tuple-based) rotation-only fast path — mathematically identical to
# feeding a state with x=y=vx=vy=0 and zero force into rk4_step/
# state_derivative above, for callers (battle.py's per-substep hot loop)
# that never use rk4_step's translational DOF. Exists purely for
# performance: at this array size (4-7 elements), numpy's per-call
# dispatch overhead dominates over its vectorization benefit, and this path
# runs up to 4x per substep, tens of thousands of times per battle —
# measured ~10x faster than the numpy path for equivalent work. Every
# function here is a direct scalar port of its numpy counterpart above
# (same formulas, same operation order), not an independent derivation.
# --------------------------------------------------------------------------
def quat_multiply_s(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quat_normalize_s(q):
    n = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if n > 1e-12:
        return (q[0] / n, q[1] / n, q[2] / n, q[3] / n)
    return (1.0, 0.0, 0.0, 0.0)


def quat_rotate_vector_s(q, v):
    """Rotate a body-frame vector into world frame (scalar port of
    quat_to_rotmatrix(q) @ v)."""
    w, x, y, z = q
    vx, vy, vz = v
    return (
        (1 - 2 * (y * y + z * z)) * vx + 2 * (x * y - z * w) * vy + 2 * (x * z + y * w) * vz,
        2 * (x * y + z * w) * vx + (1 - 2 * (x * x + z * z)) * vy + 2 * (y * z - x * w) * vz,
        2 * (x * z - y * w) * vx + 2 * (y * z + x * w) * vy + (1 - 2 * (x * x + y * y)) * vz,
    )


def quat_rotate_vector_inv_s(q, v):
    """Rotate a world-frame vector into body frame (scalar port of
    quat_to_rotmatrix(q).T @ v)."""
    w, x, y, z = q
    vx, vy, vz = v
    return (
        (1 - 2 * (y * y + z * z)) * vx + 2 * (x * y + z * w) * vy + 2 * (x * z - y * w) * vz,
        2 * (x * y - z * w) * vx + (1 - 2 * (x * x + z * z)) * vy + 2 * (y * z + x * w) * vz,
        2 * (x * z + y * w) * vx + 2 * (y * z - x * w) * vy + (1 - 2 * (x * x + y * y)) * vz,
    )


def cross3_s(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def norm3_s(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def euler_omega_dot_s(omega, I_diag, torque_body):
    I1, I2, I3 = I_diag
    w1, w2, w3 = omega
    t1, t2, t3 = torque_body
    return (
        (t1 + (I2 - I3) * w2 * w3) / I1,
        (t2 + (I3 - I1) * w3 * w1) / I2,
        (t3 + (I1 - I2) * w1 * w2) / I3,
    )


def rk4_step_rotation(q, omega, dt, I_diag, torque_fn):
    """One fixed-step RK4 update of the rotational sub-state (q, omega_body)
    ONLY, scalar tuples throughout. torque_fn(q, omega) -> torque_body
    tuple (body frame). Quaternion renormalized at the end, same as
    rk4_step."""
    def deriv(q_, w_):
        dqw, dqx, dqy, dqz = quat_multiply_s(q_, (0.0, w_[0], w_[1], w_[2]))
        dq = (0.5 * dqw, 0.5 * dqx, 0.5 * dqy, 0.5 * dqz)
        dw = euler_omega_dot_s(w_, I_diag, torque_fn(q_, w_))
        return dq, dw

    def add_s(q_, w_, dq, dw, s):
        return (
            (q_[0] + s * dq[0], q_[1] + s * dq[1], q_[2] + s * dq[2], q_[3] + s * dq[3]),
            (w_[0] + s * dw[0], w_[1] + s * dw[1], w_[2] + s * dw[2]),
        )

    k1q, k1w = deriv(q, omega)
    q2, w2 = add_s(q, omega, k1q, k1w, 0.5 * dt)
    k2q, k2w = deriv(q2, w2)
    q3, w3 = add_s(q, omega, k2q, k2w, 0.5 * dt)
    k3q, k3w = deriv(q3, w3)
    q4, w4 = add_s(q, omega, k3q, k3w, dt)
    k4q, k4w = deriv(q4, w4)
    nq = tuple(q[i] + (dt / 6.0) * (k1q[i] + 2 * k2q[i] + 2 * k3q[i] + k4q[i]) for i in range(4))
    nw = tuple(omega[i] + (dt / 6.0) * (k1w[i] + 2 * k2w[i] + 2 * k3w[i] + k4w[i]) for i in range(3))
    return quat_normalize_s(nq), nw
