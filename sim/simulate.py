"""sim/simulate.py — ODE integration of battling top in a bowl

Orbit model: orbit_r and orbit_angle (polar), not x/y/vx/vy.
  - orbit_r grows with lean amplitude (wobble → instability → wider orbit)
  - orbit_r is damped back by bowl friction
  - orbit angular velocity = K_PREC * lean / (I_spin_factor * spin) [physical precession rate]
  - Higher I_spin → slower precession AND smaller equilibrium orbit radius

Usage:
    python sim/simulate.py [--props props.json] [--params sim/params.py] [--out trajectory.json]
"""
import sys
import os
import json
import math
import argparse
import importlib.util

I_SPIN_REF = 15680.0  # PagodaCalm reference moment of inertia (g*mm^2)


def load_params(params_path="sim/params.py"):
    spec = importlib.util.spec_from_file_location("params", params_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def simulate(props, params, out_path="trajectory.json"):
    SPIN_0_RPM = params.SPIN_0_RPM
    K_DRAG = params.K_DRAG
    K_PREC = params.K_PREC
    K_PREC_ANG = params.K_PREC_ANG
    K_WOBBLE = params.K_WOBBLE
    SPIN_TOPPLE_RPM = params.SPIN_TOPPLE_RPM
    LEAN_TOPPLE_RAD = getattr(params, "LEAN_TOPPLE_RAD", 1.2)
    K_ORBIT_DAMP = getattr(params, "K_ORBIT_DAMP", 0.005)
    R_BOWL_MM = params.R_BOWL_MM
    DT = params.DT
    T_MAX = params.T_MAX
    X0_MM = params.X0_MM
    LEAN_0_RAD = params.LEAN_0_RAD
    WOBBLE_FREQ_HZ = params.WOBBLE_FREQ_HZ

    spin_0 = SPIN_0_RPM * 2 * math.pi / 60.0
    SPIN_TOPPLE = SPIN_TOPPLE_RPM * 2 * math.pi / 60.0
    # Physical gyroscope: precession rate ∝ 1/(I_spin * spin).
    # Normalise so PagodaCalm I_spin = 1.0; subs-sims with higher I_spin orbit tighter.
    i_spin_factor = props.get("I_spin", I_SPIN_REF) / I_SPIN_REF

    # Polar orbit state
    orbit_r = float(X0_MM)
    orbit_angle = 0.0

    spin = spin_0
    wobble_phase = 0.0

    steps = []
    alive = True
    alive_duration_s = T_MAX

    emit_every = 5  # emit every 5th step (~0.1s)
    step_count = 0
    t = 0.0

    while t <= T_MAX:
        x = orbit_r * math.cos(orbit_angle)
        y = orbit_r * math.sin(orbit_angle)

        # Wobble amplitude grows as spin decays (gyroscope instability)
        wobble_amp = LEAN_0_RAD + K_WOBBLE * max(0.0, 1.0 - spin / spin_0) ** 2
        lean_angle = wobble_amp * abs(math.sin(2 * math.pi * WOBBLE_FREQ_HZ * t + wobble_phase))

        if step_count % emit_every == 0 or not alive:
            steps.append({
                "t": round(t, 4),
                "x": round(x, 4),
                "y": round(y, 4),
                "spin": round(spin, 4),
                "lean": round(lean_angle, 6),
                "alive": alive,
            })

        if not alive:
            break

        # 1. Spin decay (quadratic drag, analytically calibrated)
        dspin = -K_DRAG * spin * spin * DT
        spin = max(spin + dspin, 0.0)

        # 2. Orbit angular velocity: physical gyroscope precession ∝ lean/(I_spin*spin)
        #    High I_spin or high spin → slower precession → tighter orbit (correct physics)
        #    K_PREC_ANG is a separate scale from K_PREC (radius growth below) because
        #    spin is expressed in rad/s (100s) while lean is a small radian value —
        #    reusing K_PREC here produced angular velocities too small to ever sweep
        #    a visible arc within the top's lifetime.
        orbit_omega = K_PREC_ANG * lean_angle / (i_spin_factor * max(spin, 1.0))
        orbit_angle += orbit_omega * DT

        # 3. Orbit radius dynamics
        #    Lean amplitude drives orbit outward; bowl friction damps it back.
        #    r_equilibrium = K_PREC * lean / (i_spin_factor * K_ORBIT_DAMP)
        #    Higher I_spin → smaller r_eq → tighter orbit (satisfies criterion 4)
        dr = (K_PREC * lean_angle / i_spin_factor - K_ORBIT_DAMP * orbit_r) * DT
        orbit_r = max(0.0, min(orbit_r + dr, R_BOWL_MM))

        # 4. Topple: lean amplitude exceeds critical angle (primary) or spin floor (backup)
        if wobble_amp > LEAN_TOPPLE_RAD or spin < SPIN_TOPPLE:
            alive_duration_s = t
            alive = False

        t = round(t + DT, 6)
        step_count += 1

    if alive:
        alive_duration_s = T_MAX

    params_dict = {
        "SPIN_0_RPM": SPIN_0_RPM,
        "K_DRAG": K_DRAG,
        "K_PREC": K_PREC,
        "K_PREC_ANG": K_PREC_ANG,
        "K_WOBBLE": K_WOBBLE,
        "SPIN_TOPPLE_RPM": SPIN_TOPPLE_RPM,
        "R_BOWL_MM": R_BOWL_MM,
        "K_ORBIT_DAMP": K_ORBIT_DAMP,
        "DT": DT,
        "T_MAX": T_MAX,
        "X0_MM": X0_MM,
        "LEAN_0_RAD": LEAN_0_RAD,
        "WOBBLE_FREQ_HZ": WOBBLE_FREQ_HZ,
    }

    traj = {
        "props": {
            "name": props.get("name", "unknown"),
            "I_spin": props.get("I_spin", 0.0),
            "com_height_ratio": props.get("com_height_ratio", 0.0),
            "total_mass_g": props.get("total_mass_g", 0.0),
        },
        "params": params_dict,
        "dt": DT,
        "spin_0": spin_0,
        "alive_duration_s": alive_duration_s,
        "steps": steps,
    }

    with open(out_path, "w") as f:
        json.dump(traj, f, indent=2)

    print(f"simulate: wrote {out_path}")
    print(f"  alive_duration_s : {alive_duration_s:.1f}s")
    print(f"  steps emitted    : {len(steps)}")

    return traj


def main():
    parser = argparse.ArgumentParser(description="Simulate top trajectory")
    parser.add_argument("--props", default="props.json")
    parser.add_argument("--params", default="sim/params.py")
    parser.add_argument("--out", default="trajectory.json")
    args = parser.parse_args()

    if not os.path.exists(args.props):
        print(f"ERROR: props file not found: {args.props}", file=sys.stderr)
        sys.exit(1)

    with open(args.props) as f:
        props = json.load(f)

    params = load_params(args.params)
    simulate(props, params, args.out)


if __name__ == "__main__":
    main()
