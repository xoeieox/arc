"""sim/battle.py — multi-body battle simulation (Unit 2+)

Two (or more) tops sharing one arena. Each body follows the validated Unit 1
single-top dynamics expressed as a velocity field (identical solo behavior),
plus an additive impulse-velocity component that collisions push on and floor
friction decays. Contact uses the per-angle r_env contour, not a circle.

Trajectory schema v2 (design brief §5): every step carries a body_id, output is
a seeded segment (not "starts at rest at t=0"), lean azimuth is emitted, and
discrete collision events are recorded for renderers/replay cameras.

Usage:
    python sim/battle.py --props-a props.json --props-b props_ref_b.json \
        [--params sim/params.py] [--out battle.json] [--scenario scenario.json]

With no --scenario, runs a default head-on approach in the bowl.
"""
import sys
import os
import json
import math
import argparse
import importlib.util

I_SPIN_REF = 15680.0  # PagodaCalm reference moment of inertia (g*mm^2)
MASS_REF_G = 44.6     # PagodaCalm reference mass (g)


def load_params(params_path="sim/params.py"):
    spec = importlib.util.spec_from_file_location("params", params_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _param(params, name, default):
    return getattr(params, name, default)


class Body:
    def __init__(self, body_id, props, launch, params, r_env_override=None):
        self.id = body_id
        self.props = props
        self.mass = float(props.get("total_mass_g", 50.0))
        self.I_spin = float(props.get("I_spin", I_SPIN_REF))
        self.i_f = self.I_spin / I_SPIN_REF
        self.com_hr = float(props.get("com_height_ratio", 0.25))
        # Per-body drag: friction torque ~ mass, deceleration ~ torque/I_spin,
        # so relative spin decay scales with (m/I) — geometry-derived stamina
        # (heavy high-I attackers genuinely outlast light tops), never authored.
        # Normalized so Reference A (PagodaCalm) keeps exactly K_DRAG.
        self.k_drag_scale = (self.mass / self.I_spin) / (MASS_REF_G / I_SPIN_REF)

        # Bit-tip contact geometry (geometry-derived in analyze.py; documented
        # defaults when the combo has no measurable bit mesh — defaults, not
        # zero, so an unknown bit still drives instead of sitting still)
        self.tip_r_flat = float(props.get("tip_r_flat_mm")
                                or _param(params, "TIP_R_FLAT_DEFAULT_MM", 1.5))
        self.tip_r_curv = float(props.get("tip_r_curv_mm")
                                or _param(params, "TIP_R_CURV_DEFAULT_MM", 25.0))
        self.mu_tip = float(props.get("mu_tip")
                            or _param(params, "MU_TIP_DEFAULT", 0.135))
        self.vx_drv = 0.0   # tip-drive velocity channel (separate from vx_imp
        self.vy_drv = 0.0   #  so the rolling ceiling never eats knockback)
        self.in_wall_zone = False  # last-substep wall contact (strike = crossing in)

        r_env = r_env_override if r_env_override is not None else props.get("r_env")
        if not r_env:
            raise ValueError(f"body {body_id}: props has no r_env contour")
        self.r_env = [float(v) for v in r_env]
        self.n_env = len(self.r_env)

        # Seed state (segment semantics: any state, not necessarily at-rest t=0)
        self.x = float(launch.get("x", 0.0))
        self.y = float(launch.get("y", 0.0))
        self.vx_imp = float(launch.get("vx", 0.0))
        self.vy_imp = float(launch.get("vy", 0.0))
        spin_rpm = float(launch.get("spin_rpm", params.SPIN_0_RPM))
        self.spin = spin_rpm * 2.0 * math.pi / 60.0 * float(launch.get("spin_dir", 1.0))
        self.spin_0 = abs(self.spin) if abs(self.spin) > 0 else 1.0
        self.rot = float(launch.get("rot", 0.0))
        self.wobble_phase = float(launch.get("wobble_phase", 0.0))
        self.t_birth = float(launch.get("t", 0.0))
        self.alive = True
        self.death_t = None
        self.death_cause = None
        self.lean = 0.0
        self.lean_az = 0.0

    def r_at(self, world_angle):
        """Contact radius toward a world-frame direction, given current rotation."""
        a = (world_angle - self.rot) % (2.0 * math.pi)
        i = int(a / (2.0 * math.pi) * self.n_env) % self.n_env
        return self.r_env[i]

    def slope_at(self, world_angle):
        """d(r)/d(theta) at the contact angle (central difference, body frame)."""
        a = (world_angle - self.rot) % (2.0 * math.pi)
        i = int(a / (2.0 * math.pi) * self.n_env) % self.n_env
        dtheta = 2.0 * math.pi / self.n_env
        return (self.r_env[(i + 1) % self.n_env] - self.r_env[(i - 1) % self.n_env]) / (2.0 * dtheta)


def _field_velocity(b, t, params):
    """Unit 1 polar dynamics as a Cartesian velocity field for body b."""
    K_PREC = params.K_PREC
    K_PREC_ANG = params.K_PREC_ANG
    K_ORBIT_DAMP = _param(params, "K_ORBIT_DAMP", 0.005)
    K_WOBBLE = params.K_WOBBLE
    LEAN_0_RAD = params.LEAN_0_RAD
    WOBBLE_FREQ_HZ = params.WOBBLE_FREQ_HZ

    r = math.hypot(b.x, b.y)
    spin_abs = abs(b.spin)

    # Wobble amplitude grows as spin decays (same law as simulate.py)
    wobble_amp = LEAN_0_RAD + K_WOBBLE * max(0.0, 1.0 - spin_abs / b.spin_0) ** 2
    lean = wobble_amp * abs(math.sin(2.0 * math.pi * WOBBLE_FREQ_HZ * (t - b.t_birth) + b.wobble_phase))
    b.lean = lean
    b.wobble_amp = wobble_amp

    if r > 1e-9:
        e_rx, e_ry = b.x / r, b.y / r
    else:
        e_rx, e_ry = 1.0, 0.0
    # tangential direction follows spin sense (precession sweeps with the spin)
    s = 1.0 if b.spin >= 0 else -1.0
    e_tx, e_ty = -e_ry * s, e_rx * s

    v_rad = K_PREC * lean / b.i_f - K_ORBIT_DAMP * r
    omega = K_PREC_ANG * lean / (b.i_f * max(spin_abs, 1.0))
    v_tan = omega * r

    # lean azimuth: a precessing top leans outward-of-turn; use radial direction
    b.lean_az = math.atan2(e_ry, e_rx)

    return v_rad * e_rx + v_tan * e_tx, v_rad * e_ry + v_tan * e_ty


def _resolve_contact(b1, b2, t, params, events, contact_budget):
    """Contour-based contact: detect, impulse (ADD to velocity), de-penetrate,
    tangential friction, budgeted spin-steal. Returns surface separation (mm)."""
    E_REST = _param(params, "E_RESTITUTION", 0.55)
    K_LOBE_REST = _param(params, "K_LOBE_REST", 1.2)
    MU = _param(params, "MU_CONTACT", 0.25)
    LAMBDA = _param(params, "LAMBDA_REG_MM_S", 5.0)
    K_STEAL = _param(params, "K_STEAL", 0.6)
    STEAL_EFF = _param(params, "K_STEAL_EFF", 0.8)
    BETA_DEPEN = _param(params, "BETA_DEPEN", 0.4)

    dx, dy = b2.x - b1.x, b2.y - b1.y
    d = math.hypot(dx, dy)
    if d < 1e-9:
        d, dx = 1e-9, 1e-9
    nx, ny = dx / d, dy / d
    ang12 = math.atan2(dy, dx)             # direction body1 -> body2
    r1 = b1.r_at(ang12)
    r2 = b2.r_at(ang12 + math.pi)
    sep = d - (r1 + r2)
    if sep >= 0.0:
        contact_budget.pop(frozenset((b1.id, b2.id)), None)
        return sep

    # --- surface normal: center normal tilted by local contour slope ---
    # (a circle has zero slope -> pure center-to-center; lobes deflect)
    phi1 = math.atan2(b1.slope_at(ang12), max(r1, 1e-6))
    phi2 = math.atan2(b2.slope_at(ang12 + math.pi), max(r2, 1e-6))
    phi = 0.5 * (phi1 - phi2)
    cphi, sphi = math.cos(phi), math.sin(phi)
    snx, sny = nx * cphi - ny * sphi, nx * sphi + ny * cphi

    # --- restitution impulse along the surface normal (ADD, never overwrite) ---
    rvx = b2.vx_imp - b1.vx_imp
    rvy = b2.vy_imp - b1.vy_imp
    v_rel_n = rvx * snx + rvy * sny
    J = 0.0
    if v_rel_n < 0.0:  # closing
        # lobed/spiky contact hits harder: restitution grows with local contour
        # slope (a circle has zero slope -> baseline), capped below 1 so no
        # energy is created (criterion 1)
        e_eff = min(0.95, E_REST * (1.0 + K_LOBE_REST * abs(math.sin(phi))))
        m_eff = 1.0 / (1.0 / b1.mass + 1.0 / b2.mass)
        J = -(1.0 + e_eff) * v_rel_n * m_eff
        b1.vx_imp -= J * snx / b1.mass
        b1.vy_imp -= J * sny / b1.mass
        b2.vx_imp += J * snx / b2.mass
        b2.vy_imp += J * sny / b2.mass

        # tangential friction (regularized Coulomb, brief §6):
        # relative surface slip = translational tangential + rim speeds
        tx, ty = -sny, snx
        slip = (rvx * tx + rvy * ty) + (b2.spin * r2 + b1.spin * r1)
        Jt = -MU * J * slip / math.sqrt(slip * slip + LAMBDA * LAMBDA)
        b1.vx_imp -= Jt * tx / b1.mass
        b1.vy_imp -= Jt * ty / b1.mass
        b2.vx_imp += Jt * tx / b2.mass
        b2.vy_imp += Jt * ty / b2.mass

    # --- positional de-penetration, split by inverse mass ---
    corr = -sep * BETA_DEPEN
    w1 = (1.0 / b1.mass) / (1.0 / b1.mass + 1.0 / b2.mass)
    b1.x -= corr * nx * w1
    b1.y -= corr * ny * w1
    b2.x += corr * nx * (1.0 - w1)
    b2.y += corr * ny * (1.0 - w1)

    # --- gear-mesh spin-steal: faster |spin| donates to slower, capped by the
    # donor's pre-contact angular momentum for this contact event ---
    key = frozenset((b1.id, b2.id))
    fast, slow = (b1, b2) if abs(b1.spin) >= abs(b2.spin) else (b2, b1)
    if key not in contact_budget:
        contact_budget[key] = {"donor": fast.id, "L_pre": fast.I_spin * abs(fast.spin),
                               "transferred": 0.0}
    budget = contact_budget[key]
    dL = 0.0
    if budget["donor"] == fast.id and abs(fast.spin) > abs(slow.spin):
        DT_SUB = _param(params, "DT_SUB", params.DT)
        dL = K_STEAL * (abs(fast.spin) - abs(slow.spin)) * min(fast.I_spin, slow.I_spin) * DT_SUB
        dL = min(dL, budget["L_pre"] - budget["transferred"])
        if dL > 0.0:
            budget["transferred"] += dL
            fast.spin -= math.copysign(dL / fast.I_spin, fast.spin)
            # receiver gains |spin| in its own direction (never reverses)
            slow_dir = 1.0 if slow.spin >= 0 else -1.0
            slow.spin += slow_dir * (dL * STEAL_EFF / slow.I_spin)

    if J > 0.0:
        cx = b1.x + (r1 + sep * 0.5) * nx
        cy = b1.y + (r1 + sep * 0.5) * ny
        events.append({
            "t": round(t, 5),
            "bodies": sorted([b1.id, b2.id]),
            "x": round(cx, 3), "y": round(cy, 3),
            "nx": round(snx, 4), "ny": round(sny, 4),
            "impulse": round(J, 3),
            "spin_transfer": round(dL, 3),
            "penetration_mm": round(-sep, 4),
        })
    return sep


def simulate_battle(body_specs, params, t_max=None, out_path=None, t_start=0.0):
    """Simulate a multi-body segment.

    body_specs: list of {"id", "props", "launch": {t,x,y,vx,vy,spin_rpm,spin_dir,...},
                          optional "r_env_override"}
    Bodies whose launch t is after t_start inject mid-segment (design brief §7).
    Returns the trajectory dict (schema v2).
    """
    DT = params.DT
    DT_SUB = _param(params, "DT_SUB", 0.004)
    n_sub = max(1, int(round(DT / DT_SUB)))
    dt_sub = DT / n_sub
    params.DT_SUB = dt_sub

    T_MAX = t_max if t_max is not None else params.T_MAX
    # Decay split (battle.py only): the Coulomb tip term carries most of the
    # spin decay; K_DRAG_RESID is the residual quadratic (aero) remainder.
    # simulate.py keeps the original single K_DRAG law (frozen Unit-1 gate).
    K_DRAG_RESID = _param(params, "K_DRAG_RESID", params.K_DRAG)
    K_TIP_TORQUE = _param(params, "K_TIP_TORQUE", 0.6)
    K_TIP_DRIVE = _param(params, "K_TIP_DRIVE", 4.0)
    K_TIP_DAMP = _param(params, "K_TIP_DAMP", 1.0)
    TIP_BIAS = _param(params, "TIP_DRIVE_BIAS_RAD", 0.25)
    G = _param(params, "G_MM_S2", 9806.65)
    LEAN_0 = params.LEAN_0_RAD
    K_IMP_DAMP = _param(params, "K_IMP_DAMP", 1.5)
    K_WALL = _param(params, "K_WALL", 400.0)
    R_BOWL = params.R_BOWL_MM
    LEAN_TOPPLE = _param(params, "LEAN_TOPPLE_RAD", 0.65)
    SPIN_TOPPLE = params.SPIN_TOPPLE_RPM * 2.0 * math.pi / 60.0

    bodies = [Body(s["id"], s["props"], s.get("launch", {}), params,
                   r_env_override=s.get("r_env_override")) for s in body_specs]

    steps = []
    events = []
    wall_strikes = []
    contact_budget = {}
    imp_decay = math.exp(-K_IMP_DAMP * dt_sub)
    drv_decay = math.exp(-K_TIP_DAMP * dt_sub)

    def a_tip_of(b):
        """Effective contact lever [mm]: a flat rides its rim at any lean; a
        curved tip's contact walks out as r_curv*sin(lean); a needle stays
        near-axis. LEAN_0 keeps a resting top on a small physical patch."""
        return min(b.tip_r_flat, b.tip_r_curv * math.sin(b.lean + LEAN_0))

    t = t_start
    n_steps = int(round((T_MAX - t_start) / DT))
    for istep in range(n_steps + 1):
        active = [b for b in bodies if b.t_birth <= t + 1e-9]

        # emit
        for b in active:
            vfx, vfy = (0.0, 0.0)
            if b.alive:
                vfx, vfy = _field_velocity(b, t, params)
            steps.append({
                "t": round(t, 4),
                "body_id": b.id,
                "x": round(b.x, 4), "y": round(b.y, 4),
                "vx": round(vfx + b.vx_imp + b.vx_drv, 4),
                "vy": round(vfy + b.vy_imp + b.vy_drv, 4),
                "vdx": round(b.vx_drv, 4), "vdy": round(b.vy_drv, 4),
                "spin": round(b.spin, 4),
                "rot": round(b.rot % (2.0 * math.pi), 5),
                "lean": round(b.lean, 6),
                "lean_az": round(b.lean_az, 5),
                "alive": b.alive,
            })
        if istep == n_steps:
            break

        for _ in range(n_sub):
            live = [b for b in active if b.alive]
            for b in live:
                # 1. spin decay: residual quadratic (aero, per-body m/I scale)
                #    + Coulomb tip friction tau/I (the drain side of the tip
                #    drive; unthrottled — a real tip always slips at the spin
                #    term). a_tip uses last substep's lean (deterministic,
                #    one-substep lag). Drain never flips the spin sign.
                alpha_tip = K_TIP_TORQUE * b.mu_tip * b.mass * G * a_tip_of(b) / b.I_spin
                dsp = (K_DRAG_RESID * b.k_drag_scale * b.spin * abs(b.spin)
                       + math.copysign(alpha_tip, b.spin)) * dt_sub
                b.spin = 0.0 if abs(dsp) >= abs(b.spin) else b.spin - dsp

                # 2. velocity field (updates lean/lean_az for this substep)
                vfx, vfy = _field_velocity(b, t, params)

                # 2b. bit-tip drive: friction at the contact point (offset
                #     a_tip from the axis) opposes tip slip omega x r — it
                #     accelerates the top along s*(sin psi, -cos psi) with a
                #     small outward bias, fading to zero at the rolling
                #     ceiling |v_drv| = |spin|*a_tip (pure rolling: no slip,
                #     no force). This is what keeps a healthy top travelling
                #     for its whole life instead of parking after launch.
                a_tip = a_tip_of(b)
                a_cmd = K_TIP_DRIVE * (b.mu_tip * b.mass * G * a_tip / b.I_spin) * a_tip
                s = 1.0 if b.spin >= 0 else -1.0
                psi = b.lean_az
                edx, edy = s * math.sin(psi), -s * math.cos(psi)
                cb, sbi = math.cos(TIP_BIAS), math.sin(TIP_BIAS)
                ex = cb * edx + sbi * math.cos(psi)
                ey = cb * edy + sbi * math.sin(psi)
                v_roll = abs(b.spin) * a_tip
                v_d = b.vx_drv * ex + b.vy_drv * ey
                a_eff = a_cmd * min(max(1.0 - v_d / max(v_roll, 1e-9), 0.0), 1.0)
                b.vx_drv = (b.vx_drv + a_eff * ex * dt_sub) * drv_decay
                b.vy_drv = (b.vy_drv + a_eff * ey * dt_sub) * drv_decay
                v_mag = math.hypot(b.vx_drv, b.vy_drv)
                if v_mag > v_roll:  # hard ceiling (exactly gateable)
                    scale = v_roll / v_mag
                    b.vx_drv *= scale
                    b.vy_drv *= scale

                # 2c. all three channels -> position
                b.x += (vfx + b.vx_imp + b.vx_drv) * dt_sub
                b.y += (vfy + b.vy_imp + b.vy_drv) * dt_sub

                # 3. impulse velocity decays (floor friction)
                b.vx_imp *= imp_decay
                b.vy_imp *= imp_decay

                # 4. bowl wall. A body CROSSING into the wall zone with real
                #    outward speed takes an inelastic radial reflection
                #    (recoil: energy lost, direction reversed) + a budgeted
                #    spin scrub — a hard rim strike is no longer a lossless
                #    slide. Slow contact rests on the soft spring (rolling
                #    along the ridge), and hits above WALL_CLIMB skip the
                #    reflection so knockback can still climb the rim and
                #    ring-out (Unit 3 semantics unchanged). Applies only
                #    inside R_OUT: past the arena boundary the body has left
                #    the bowl and must not be shoved back in.
                r = math.hypot(b.x, b.y)
                R_OUT = _param(params, "R_OUT_MM", 110.0)
                if R_BOWL < r <= R_OUT:
                    e_rx, e_ry = b.x / r, b.y / r
                    v_r = ((b.vx_imp + b.vx_drv) * e_rx
                           + (b.vy_imp + b.vy_drv) * e_ry)
                    W_E = _param(params, "WALL_RESTITUTION", 0.45)
                    if (not b.in_wall_zone
                            and _param(params, "WALL_STRIKE_MIN_MM_S", 20.0)
                            <= v_r <= _param(params, "WALL_CLIMB_MM_S", 300.0)):
                        # strike: drive's radial part dies against the wall;
                        # the reflected radial momentum rides the impulse
                        # channel (combined radial velocity -> -e * v_r)
                        vdr = b.vx_drv * e_rx + b.vy_drv * e_ry
                        b.vx_drv -= vdr * e_rx
                        b.vy_drv -= vdr * e_ry
                        vir = b.vx_imp * e_rx + b.vy_imp * e_ry
                        b.vx_imp += (-W_E * v_r - vir) * e_rx
                        b.vy_imp += (-W_E * v_r - vir) * e_ry
                        # budgeted spin scrub: the blade contour catches the
                        # wall; angular impulse ~ scrub * J_wall * r_blade,
                        # capped per strike, never flips the spin sign
                        J_wall = b.mass * (1.0 + W_E) * v_r
                        r_blade = b.r_at(math.atan2(e_ry, e_rx))
                        dspin = (_param(params, "WALL_SPIN_SCRUB", 0.2)
                                 * J_wall * r_blade / b.I_spin)
                        dspin = min(dspin,
                                    _param(params, "WALL_SCRUB_CAP", 0.05) * abs(b.spin))
                        b.spin -= math.copysign(dspin, b.spin)
                        wall_strikes.append({
                            "t": round(t, 5), "body_id": b.id,
                            "x": round(b.x, 3), "y": round(b.y, 3),
                            "v_r_in": round(v_r, 3),
                            "v_r_out": round(-W_E * v_r, 3),
                            "spin_scrub": round(dspin, 4),
                        })
                    else:
                        # resting/climbing contact: soft restoring spring
                        a_wall = K_WALL * (r - R_BOWL)
                        b.vx_imp -= a_wall * e_rx * dt_sub
                        b.vy_imp -= a_wall * e_ry * dt_sub
                    b.in_wall_zone = True
                elif r > R_OUT:
                    # ring-out: geometry alone (center crossed R_OUT), Unit 3
                    b.alive = False
                    b.death_t = t
                    b.death_cause = "ring_out"
                else:
                    b.in_wall_zone = False

                # 5. rotation accumulates (drives contour orientation)
                b.rot += b.spin * dt_sub

            # 6. contour contact for each live pair
            for i in range(len(live)):
                for j in range(i + 1, len(live)):
                    _resolve_contact(live[i], live[j], t, params, events, contact_budget)

            # 7. topple check (same triggers as simulate.py)
            for b in live:
                if not b.alive:
                    continue  # already ring-out'd this substep
                if b.wobble_amp is not None and (b.wobble_amp > LEAN_TOPPLE or abs(b.spin) < SPIN_TOPPLE):
                    b.alive = False
                    b.death_t = t
                    b.death_cause = "sleep_out" if abs(b.spin) < SPIN_TOPPLE else "topple"

            t += dt_sub
        t = round(t_start + (istep + 1) * DT, 6)

    traj = {
        "schema": 2,
        "t_start": t_start,
        "dt": DT,
        "arena": {"R_bowl_mm": R_BOWL, "R_out_mm": _param(params, "R_OUT_MM", 110.0)},
        "bodies": {
            b.id: {
                "name": b.props.get("name", b.id),
                "total_mass_g": b.mass,
                "I_spin": b.I_spin,
                "com_height_ratio": b.com_hr,
                "spin_0": b.spin_0,
                "k_drag_eff": K_DRAG_RESID * b.k_drag_scale,
                # Coulomb drain per mm of contact lever [rad/s^2 per mm]:
                # scorers rebuild the decay baseline as
                #   k_drag_eff*w^2 + alpha_tip_coeff*a_tip(lean)
                "alpha_tip_coeff": K_TIP_TORQUE * b.mu_tip * b.mass * G / b.I_spin,
                "tip_r_flat_mm": b.tip_r_flat,
                "tip_r_curv_mm": b.tip_r_curv,
                "mu_tip": b.mu_tip,
                "t_birth": b.t_birth,
                "death_t": b.death_t,
                "death_cause": b.death_cause,
            } for b in bodies
        },
        "params": {k: getattr(params, k) for k in dir(params)
                   if not k.startswith("_") and isinstance(getattr(params, k), (int, float, str))},
        "steps": steps,
        "collisions": events,
        "wall_strikes": wall_strikes,
    }

    if out_path:
        with open(out_path, "w") as f:
            json.dump(traj, f)
        print(f"battle: wrote {out_path}")
        print(f"  bodies     : {', '.join(traj['bodies'])}")
        print(f"  steps      : {len(steps)}")
        print(f"  collisions : {len(events)}")

    return traj


def default_scenario():
    """Head-on approach: two tops launched at opposite sides, pushed inward."""
    return {
        "t_max": 20.0,
        "launches": [
            {"id": "A", "t": 0.0, "x": -40.0, "y": 0.0, "vx": 120.0, "vy": 0.0,
             "spin_rpm": 3000.0, "spin_dir": 1.0},
            {"id": "B", "t": 0.0, "x": 40.0, "y": 0.0, "vx": -120.0, "vy": 0.0,
             "spin_rpm": 2400.0, "spin_dir": 1.0},
        ],
    }


def main():
    parser = argparse.ArgumentParser(description="Multi-body battle simulation")
    parser.add_argument("--props-a", default="props.json")
    parser.add_argument("--props-b", default="props_ref_b.json")
    parser.add_argument("--params", default="sim/params.py")
    parser.add_argument("--scenario", default=None, help="scenario JSON path")
    parser.add_argument("--out", default="battle.json")
    args = parser.parse_args()

    params = load_params(args.params)
    with open(args.props_a) as f:
        props_a = json.load(f)
    with open(args.props_b) as f:
        props_b = json.load(f)

    scen = default_scenario()
    if args.scenario:
        with open(args.scenario) as f:
            scen = json.load(f)

    props_by_id = {"A": props_a, "B": props_b}
    body_specs = [{"id": l["id"], "props": props_by_id[l["id"]], "launch": l}
                  for l in scen["launches"]]

    simulate_battle(body_specs, params, t_max=scen.get("t_max"), out_path=args.out)


if __name__ == "__main__":
    main()
