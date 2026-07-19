"""tipcontact_lab.py — run the tip-contact model's experiments and look at them.

The owner's experiment ladder, made runnable: spin a sphere about a tilted
axis and watch travel vary with tilt; swap the tip shape and watch
needle/ball/flat differentiate. Writes trajectory JSON + PNG plots to
runtime/tipcontact/ (gitignored). The gate (sim/score_tipcontact.py) does NOT
depend on this file — it exists purely so a human can eyeball the physics.

Usage:
    python sim/tipcontact_lab.py tilt-sweep            # sphere, 0-90 deg
    python sim/tipcontact_lab.py shapes                # needle vs ball vs flat
    python sim/tipcontact_lab.py single --r-curv 5 --r-flat 0.5 \\
        --spin 300 --lean 0.15 --mu 0.135 --t 5
"""
import argparse
import json
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

try:
    import rigidbody as rb
    import tipcontact as tc
except ImportError:                                    # pragma: no cover
    from sim import rigidbody as rb
    from sim import tipcontact as tc

OUT_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                       "runtime", "tipcontact")
LAM = 5.0


def _run(state, geom, mu, I_diag, mass, dt, t_end, sample_every=10):
    fn = tc.make_torque_force_fn(geom, mu, LAM)
    rows = []
    n = int(round(t_end / dt))
    for i in range(n + 1):
        if i % sample_every == 0:
            q = rb.q_of(state)
            R = rb.quat_to_rotmatrix(q)
            w_w = R @ rb.omega_of(state)
            x, y = rb.pos_of(state)
            vx, vy = rb.vel_of(state)
            rows.append({
                "t": i * dt, "x": x, "y": y, "vx": vx, "vy": vy,
                "lean": tc.lean_of(q), "wz_world": float(w_w[2]),
                "spin_body": float(rb.omega_of(state)[2]),
                "E": tc.mechanical_energy(state, I_diag, mass, geom),
                "slip": float(np.linalg.norm(tc.contact_slip_world(state, geom))),
            })
        if i < n:
            state = rb.rk4_step(state, dt, I_diag, mass, fn)
        if tc.lean_of(rb.q_of(state)) >= geom.lean_max:
            rows.append({**rows[-1], "toppled": True})
            break
    return rows


def _save(name, payload, fig):
    os.makedirs(OUT_DIR, exist_ok=True)
    jpath = os.path.join(OUT_DIR, f"{name}.json")
    ppath = os.path.join(OUT_DIR, f"{name}.png")
    with open(jpath, "w") as f:
        json.dump(payload, f, indent=1)
    fig.savefig(ppath, dpi=110, bbox_inches="tight")
    plt.close(fig)
    print(f"wrote {jpath}\nwrote {ppath}")


def cmd_tilt_sweep(args):
    """Uniform sphere, spin axis tilted 0..90 deg from vertical: travel
    should track (2/7) w0 R sin(theta) exactly."""
    R_mm, m, mu = args.radius, 10.0, args.mu
    I = (2.0 / 5.0) * m * R_mm * R_mm
    sph = tc.sphere_tip(R_mm)
    degs = [90, 75, 60, 45, 30, 15, 5, 0]
    full = (2.0 / 7.0) * args.omega * R_mm
    runs = {}
    for deg in degs:
        th = math.radians(deg)
        w0 = (args.omega * math.sin(th), 0.0, args.omega * math.cos(th))
        st = rb.make_state(omega_body=w0)
        runs[deg] = _run(st, sph, mu, (I, I, I), m, 2e-4, 0.3, sample_every=25)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.5))
    ths = np.linspace(0, 90, 200)
    ax1.plot(ths, full * np.sin(np.radians(ths)), "k--", lw=1,
             label="(2/7)·w0·R·sin(t)  (closed form)")
    ax1.plot(degs, [math.hypot(r[-1]["vx"], r[-1]["vy"]) for r in
                    (runs[d] for d in degs)], "o", label="simulated")
    ax1.set_xlabel("spin-axis tilt from vertical (deg)")
    ax1.set_ylabel("final speed (mm/s)")
    ax1.set_title("wheel -> top: travel vs axis tilt")
    ax1.legend()
    for deg in degs:
        r = runs[deg]
        ax2.plot([s["x"] for s in r], [s["y"] for s in r], label=f"{deg}°")
    ax2.set_title("top-down paths (0.3 s)")
    ax2.set_xlabel("x (mm)")
    ax2.set_ylabel("y (mm)")
    ax2.axis("equal")
    ax2.legend(fontsize=7)
    fig.suptitle(f"sphere R={R_mm}mm  w0={args.omega} rad/s  mu={mu}")
    _save("tilt_sweep", {str(d): runs[d] for d in degs}, fig)


TIPS = {"needle": (0.5, 0.2), "ball": (5.0, 0.5), "flat": (4.0, 4.0)}


def cmd_shapes(args):
    """Same body, same mu, same launch — only the tip geometry differs."""
    m, I = 44.6, (8500.0, 8500.0, 15680.0)
    runs = {}
    for name, (rc, rf) in TIPS.items():
        geom = tc.make_tip(rc, rf, 8.0)
        q = np.array([math.cos(args.lean / 2), math.sin(args.lean / 2), 0, 0])
        Rm = rb.quat_to_rotmatrix(q)
        st = rb.make_state(q=q, omega_body=Rm.T @ (args.spin * Rm[:, 2]))
        runs[name] = _run(st, geom, args.mu, I, m, 5e-4, args.t)

    fig, axes = plt.subplots(2, 2, figsize=(11, 8))
    for name, r in runs.items():
        t = [s["t"] for s in r]
        axes[0][0].plot([s["x"] for s in r], [s["y"] for s in r], label=name)
        axes[0][1].plot(t, [s["spin_body"] for s in r], label=name)
        axes[1][0].plot(t, [math.degrees(s["lean"]) for s in r], label=name)
        axes[1][1].plot(t, [s["E"] / r[0]["E"] for s in r], label=name)
    axes[0][0].set_title("top-down path")
    axes[0][0].axis("equal")
    axes[0][1].set_title("spin (rad/s)")
    axes[1][0].set_title("lean (deg)")
    axes[1][1].set_title("mech. energy (frac of start)")
    for ax in fig.axes:
        ax.legend()
        ax.set_xlabel("t (s)" if ax is not axes[0][0] else "x (mm)")
    fig.suptitle(f"identical body/launch/mu={args.mu} — geometry alone "
                 f"differentiates  (spin={args.spin} rad/s, lean={args.lean})")
    _save("shapes", runs, fig)


def cmd_single(args):
    m, I = args.mass, (8500.0, 8500.0, 15680.0)
    geom = tc.make_tip(args.r_curv, args.r_flat, args.com_h)
    q = np.array([math.cos(args.lean / 2), math.sin(args.lean / 2), 0, 0])
    Rm = rb.quat_to_rotmatrix(q)
    st = rb.make_state(q=q, omega_body=Rm.T @ (args.spin * Rm[:, 2]))
    r = _run(st, geom, args.mu, I, m, 5e-4, args.t)

    fig, axes = plt.subplots(2, 2, figsize=(11, 8))
    t = [s["t"] for s in r]
    axes[0][0].plot([s["x"] for s in r], [s["y"] for s in r])
    axes[0][0].set_title("top-down path")
    axes[0][0].axis("equal")
    axes[0][1].plot(t, [s["spin_body"] for s in r])
    axes[0][1].set_title("spin (rad/s)")
    axes[1][0].plot(t, [math.degrees(s["lean"]) for s in r])
    axes[1][0].set_title("lean (deg)")
    axes[1][1].plot(t, [s["slip"] for s in r])
    axes[1][1].set_title("tip slip speed (mm/s)")
    fig.suptitle(f"r_curv={args.r_curv} r_flat={args.r_flat} "
                 f"com_h={args.com_h} mu={args.mu} spin={args.spin}")
    _save("single", r, fig)


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = p.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("tilt-sweep", help="sphere: travel vs spin-axis tilt")
    s.add_argument("--radius", type=float, default=10.0)
    s.add_argument("--omega", type=float, default=100.0)
    s.add_argument("--mu", type=float, default=0.3)
    s.set_defaults(fn=cmd_tilt_sweep)

    s = sub.add_parser("shapes", help="needle vs ball vs flat, same launch")
    s.add_argument("--spin", type=float, default=300.0)
    s.add_argument("--lean", type=float, default=0.15)
    s.add_argument("--mu", type=float, default=0.135)
    s.add_argument("--t", type=float, default=5.0)
    s.set_defaults(fn=cmd_shapes)

    s = sub.add_parser("single", help="one custom tip, full diagnostics")
    s.add_argument("--r-curv", type=float, required=True)
    s.add_argument("--r-flat", type=float, default=0.0)
    s.add_argument("--com-h", type=float, default=8.0)
    s.add_argument("--mass", type=float, default=44.6)
    s.add_argument("--mu", type=float, default=0.135)
    s.add_argument("--spin", type=float, default=300.0)
    s.add_argument("--lean", type=float, default=0.15)
    s.add_argument("--t", type=float, default=5.0)
    s.set_defaults(fn=cmd_single)

    args = p.parse_args()
    args.fn(args)


if __name__ == "__main__":
    main()
